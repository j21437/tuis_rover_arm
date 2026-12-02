#!/usr/bin/env python3
"""シミュレータでアプリの動作をまとめて確認するテスト (実機・ESP32 不要)

  cd pc
  python tests/test_sim.py

app.py をシミュレータ(SIM)接続で別ポート(8123)に起動し、WebSocket から操作して
各機能の動きを確認する。最後に PASS / FAIL の一覧を表示し、アプリを終了する。
※ テスト中の結果CSVは pc/tests/_logs/ に作られ、終了時に消す (本番の logs/ には触らない)
"""
import asyncio
import json
import math
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

import aiohttp

PC_DIR = Path(__file__).resolve().parent.parent
PORT = 8123
URL = f"http://127.0.0.1:{PORT}"
results = []


def check(name, ok, detail=""):
    results.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}  {detail}")


class Client:
    def __init__(self, ws):
        self.ws = ws
        self.last = {}
        self.logs = []

    async def send(self, **msg):
        await self.ws.send_json(msg)

    async def read(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            try:
                m = json.loads((await self.ws.receive(timeout=2)).data)
            except asyncio.TimeoutError:
                continue
            if m.get("type") == "tel":
                self.last.update(m)
                self.logs += [l["text"] for l in m["logs"]]

    def pos_deg(self):
        p = self.last.get("pos")
        return None if p is None else math.degrees(p)

    def rpm(self):
        return self.last.get("rpm_mv") or 0.0


LT_BASE = dict(arm_len=0.4, arm_mass=0.2, rest_deg=-60, up_deg=45, lo_deg=-30, hi_deg=30,
               cycles=2, rpm=5, acc=20, hold_s=1.5, tol_deg=3, temp_max=90, note="test")


async def wait_lt(c, timeout=90):
    await c.read(0.5)
    t_end = time.monotonic() + timeout
    while c.last.get("lt", {}).get("active") and time.monotonic() < t_end:
        await c.read(0.3)
    return c.last["lt"]["results"][-1] if c.last["lt"]["results"] else None


async def run_tests():
    async with aiohttp.ClientSession() as s:
        async with s.ws_connect(f"{URL}/ws") as ws:
            c = Client(ws)
            await c.read(1.0)
            check("接続(SIM)", c.last.get("connected") and c.last.get("port") == "SIM")

            print("\n[速度モード]")
            await c.send(cmd="start", mode="speed", rpm=30, acc=100, cur=3)
            await c.read(1.5)
            check("30rpm で回る", abs(c.rpm() - 30) < 3, f"{c.rpm():.1f} rpm")
            await c.send(cmd="stop")
            await c.read(1.0)
            check("停止で 0rpm", abs(c.rpm()) < 2, f"{c.rpm():.1f} rpm")
            await c.send(cmd="estop")
            await c.read(2.5)

            print("\n[位置モード PP / CSP / MIT]")
            p0 = c.pos_deg()
            await c.send(cmd="start", mode="pp", pos_deg=p0 + 90, vmax_rpm=20, pacc=50, cur=3)
            await c.read(2.5)
            check("PP で +90°", abs(c.pos_deg() - (p0 + 90)) < 3, f"{c.pos_deg():.1f}° (目標 {p0 + 90:.1f})")
            await c.send(cmd="start", mode="csp", pos_deg=p0, vmax_rpm=30, cur=3)
            await c.read(2.0)
            check("CSP で元の角度へ", abs(c.pos_deg() - p0) < 3, f"{c.pos_deg():.1f}°")
            await c.send(cmd="start", mode="mit", pos_deg=p0 + 45, kp=30, kd=0.5, mit_vel_rpm=0, tff=0)
            await c.read(2.0)
            check("MIT で +45°", abs(c.pos_deg() - (p0 + 45)) < 5, f"{c.pos_deg():.1f}°")

            print("\n[電流モード]")
            await c.send(cmd="start", mode="current", iq=0.5, cur=3, guard_rpm=15)
            await c.read(3.0)
            check("速度監視を超えたら自動で即停止", not c.last.get("running")
                  and any("速度監視" in l or "上限" in l for l in c.logs[-20:]))

            print("\n[キー操作]")
            await c.send(cmd="jog", dir=1, rpm=20, acc=50, cur=3)
            for _ in range(10):                    # 押している間は 0.1 秒ごとに通知
                await c.read(0.1)
                await c.send(cmd="jog", dir=1, rpm=20, acc=50, cur=3)
            check("D(右)で +20rpm", abs(c.rpm() - 20) < 3, f"{c.rpm():.1f} rpm")
            await c.read(1.5)                      # 通知を止める = 通信途切れ
            check("通知が途切れたら停止", abs(c.rpm()) < 2
                  and any("途切れた" in l for l in c.logs[-20:]), f"{c.rpm():.1f} rpm")
            await c.send(cmd="estop")
            await c.read(2.5)

            print("\n[負荷試験]")
            await c.send(cmd="lt_start", pattern="A", step="T-A-1kg", mass=1, cur=8, **LT_BASE)
            r = await wait_lt(c)
            check("A 1kg 成功", r and r["verdict"] == "成功", f"理論 {r and r['t_th']} / 実測 {r and r['t_meas']} N·m")
            check("A 理論と実測の差 10%以内", r and r["t_meas"] and abs(r["t_meas"] - r["t_th"]) / r["t_th"] < 0.1)
            check("kt 実測が出る", r and r["kt"], f"{r and r['kt']}")
            for pat in ("B", "C", "D"):
                await c.send(cmd="lt_start", pattern=pat, step=f"T-{pat}-1kg", mass=1, cur=8, **LT_BASE)
                r = await wait_lt(c)
                check(f"{pat} 1kg 成功", r and r["verdict"] == "成功", f"実測 {r and r['t_meas']} N·m")

            await c.send(cmd="lt_start", pattern="A", step="T-A-5kg", mass=5, cur=5, **LT_BASE)
            r = await wait_lt(c)
            check("電流不足(5kg/5A)は失敗と判定", r and r["verdict"] == "失敗", r and r["note"])
            check("失敗してもその場で保持(出力は切らない)", c.last.get("running"))

            await c.send(cmd="lt_start", pattern="A", step="T-abort", mass=1, cur=8, **LT_BASE)
            t_end = time.monotonic() + 20
            while "持ち上げ" not in c.last.get("lt", {}).get("phase", "") and time.monotonic() < t_end:
                await c.read(0.2)
            await c.read(0.8)
            await c.send(cmd="stop")               # Space と同じ
            await c.read(0.8)
            a = c.pos_deg()
            await c.read(2.0)
            b = c.pos_deg()
            check("試験中の Space/中止 でその場に保持", abs(b - a) < 2 and abs(c.rpm()) < 2,
                  f"{a:.1f}° → {b:.1f}°")
            await c.send(cmd="estop")
            await c.read(0.5)


def main():
    os.chdir(PC_DIR)
    test_logs = PC_DIR / "tests" / "_logs"
    env = dict(os.environ, RS04_LOG_DIR=str(test_logs))
    print(f"app.py を SIM で起動 ({URL}) ...")
    proc = subprocess.Popen([sys.executable, "app.py", "--serial", "SIM", "--no-browser", "--port", str(PORT)],
                            env=env, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    try:
        time.sleep(2.5)
        if proc.poll() is not None:
            print("app.py が起動できませんでした:\n" + proc.stderr.read().decode(errors="replace"))
            sys.exit(1)
        asyncio.run(run_tests())
    finally:
        proc.terminate()
        try:
            proc.wait(5)
        except subprocess.TimeoutExpired:
            proc.kill()
        shutil.rmtree(test_logs, ignore_errors=True)
    ng = [r for r in results if not r[1]]
    print(f"\n結果: {len(results) - len(ng)} / {len(results)} PASS")
    for name, _, detail in ng:
        print(f"  FAIL: {name} {detail}")
    sys.exit(1 if ng else 0)


if __name__ == "__main__":
    main()
