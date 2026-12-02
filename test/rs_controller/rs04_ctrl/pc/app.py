#!/usr/bin/env python3
"""RS04 コントローラ (PC側 Webアプリ)

  pip install -r requirements.txt
  python app.py              → ブラウザで http://127.0.0.1:8000 が開く
  python app.py --serial COM5   起動時に自動接続

制御モード
  speed   : 速度モード   (run_mode=2)  spd_ref / acc_rad / limit_cur
  pp      : 位置モード PP (run_mode=1)  loc_ref / vel_max / acc_set / limit_cur   台形速度で移動
  csp     : 位置モード CSP(run_mode=5)  loc_ref / limit_spd / limit_cur             目標へ直接追従
  current : 電流モード   (run_mode=3)  iq_ref                                      速度制限なし → ソフトで監視
  mit     : 運控モード   (run_mode=0)  型1フレーム (位置,速度,Kp,Kd,トルク)
"""
import argparse
import asyncio
import csv
import json
import math
import os
import re
import time
import webbrowser
from datetime import datetime
from pathlib import Path

from aiohttp import WSMsgType, web

import rs04
from loadtest import LoadTest
from transport import SerialTransport, SimTransport, list_ports

BASE = Path(__file__).resolve().parent
LOG_DIR = Path(os.environ.get("RS04_LOG_DIR", BASE / "logs"))   # テスト時は別フォルダに
RPM2RADS = 2 * math.pi / 60.0
MAX_RPM = rs04.V_MAX / RPM2RADS          # RS04: 15 rad/s ≈ 143.2 rpm
MAX_DEG = math.degrees(rs04.P_MAX)        # ±720°
POLL_HZ = 50                              # 指令の再送・読み出し・CSV記録の周期
TEL_HZ = 20                               # ブラウザへの送信周期
POLLED = {"mechVel", "iqf", "VBUS", "mechPos", "run_mode"}
DIAG_PARAMS = ["run_mode", "limit_cur", "limit_spd", "limit_torque", "spd_kp", "spd_ki",
               "loc_kp", "acc_rad", "vel_max", "acc_set", "cur_kp", "cur_ki", "VBUS"]

RUN_MODE = {"mit": 0, "pp": 1, "speed": 2, "current": 3, "csp": 5}
MODE_NAMES = {"speed": "速度", "pp": "位置PP", "csp": "位置CSP", "current": "電流", "mit": "MIT"}

# ブラウザから来る指令の既定値 (単位は画面と同じ: rpm, rpm/s, deg, A, Nm)
DEFAULT_CMD = {
    "rpm": 0.0, "acc": 50.0, "cur": 3.0,               # 速度
    "pos_deg": 0.0, "vmax_rpm": 20.0, "pacc": 50.0,    # 位置 (PP/CSP共通の目標角度)
    "iq": 0.0, "guard_rpm": 60.0,                      # 電流
    "mit_vel_rpm": 0.0, "kp": 30.0, "kd": 0.5, "tff": 0.0,   # MIT
    "use_gains": False, "spd_kp": 2.0, "spd_ki": 0.5,  # 速度ゲイン
}


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


class Recorder:
    """CSV ログ (状態を POLL_HZ で1行ずつ / オプションで生CANフレームも)"""

    HEADER = ["time_s", "wall_clock", "ctrl_mode", "cmd_rpm", "cmd_pos_rad", "cmd_iq_A",
              "rpm_type2", "rpm_mechVel", "torque_Nm", "iq_A", "pos_rad", "temp_C", "vbus_V",
              "mode", "run_mode", "fault_type2", "fault_type21", "can_state", "tec", "rec", "enq_fail"]

    def __init__(self):
        self.f = self.w = self.rf = self.rw = None
        self.name = ""
        self.rows = 0

    @property
    def active(self):
        return self.w is not None

    def start(self, raw, note=""):
        self.stop()
        LOG_DIR.mkdir(exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        note = re.sub(r"[^\w\-]+", "_", note).strip("_")[:30]
        base = f"rs04_{stamp}" + (f"_{note}" if note else "")
        self.name = base + ".csv"
        self.f = open(LOG_DIR / self.name, "w", newline="", encoding="utf-8-sig")
        self.w = csv.writer(self.f)
        self.w.writerow(self.HEADER)
        self.rows = 0
        if raw:
            self.rf = open(LOG_DIR / (base + "_can.csv"), "w", newline="", encoding="utf-8-sig")
            self.rw = csv.writer(self.rf)
            self.rw.writerow(["time_s", "dir", "id_hex", "type", "motor_id", "dlc", "data_hex"])
        return self.name

    def row(self, values):
        if self.w:
            self.w.writerow(values)
            self.rows += 1
            if self.rows % POLL_HZ == 0:
                self.f.flush()

    def frame(self, t, direction, can_id, data):
        if self.rw:
            self.rw.writerow([f"{t:.4f}", direction, f"{can_id:08X}", (can_id >> 24) & 0x1F,
                              can_id & 0xFF if direction == "TX" else (can_id >> 8) & 0xFF,
                              len(data), data.hex().upper()])

    def stop(self):
        for f in (self.f, self.rf):
            if f:
                f.close()
        self.f = self.w = self.rf = self.rw = None


class Controller:
    def __init__(self):
        self.loop = None
        self.tr = None
        self.port = ""
        self.clients = set()
        self.motor_id = 0x7F
        self.host_id = 0xFD
        self.active_report = False     # RS04の型24は形式が不明なので既定OFF。型2は指令の返信で得る
        self.raw_view = False
        self.t0 = time.monotonic()
        self.mode = "speed"            # 選択中の制御モード
        self.running = False           # このアプリがモーターを有効化して制御中か
        self.testing = False
        self.start_t = 0.0
        self.cmd = dict(DEFAULT_CMD)
        self.target = dict(rpm=0.0, pos=None, iq=0.0)   # 実際に送っている指令 (rpm, rad, A)
        self.jog_dir = 0               # キー操作: -1=左(A) 0=停止 +1=右(D)
        self.jog_t = 0.0               # 最後にキー操作の通知を受けた時刻 (途切れたら停止)
        self.rec = Recorder()
        self.bridge = ""
        self.tick = 0
        self.logs = []
        self.diag_pending = set()
        self.lt = LoadTest(self, LOG_DIR)
        self.reset_state()

    def reset_state(self):
        self.s = dict(rpm_fb=None, rpm_mv=None, torque=None, iq=None, pos=None, pos_fb=None,
                      temp=None, vbus=None, mode=None, run_mode=None, fault=0, fault21=0, warn21=0,
                      last_rx=None, last_mp=-1.0)
        self.can = dict(state="-", tec=0, rec=0, txq=0, txfail=0, rxmiss=0, buserr=0,
                        arblost=0, enqfail=0, rx=0, tx=0)

    def now(self):
        return time.monotonic() - self.t0

    def log(self, text, level="info"):
        stamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        self.logs.append({"t": stamp, "level": level, "text": text})
        if level != "raw":
            print(f"[{stamp}] {text}")
        if len(self.logs) > 400:
            self.logs = self.logs[-400:]

    # ---------- 送信 ----------
    def send(self, frame, quiet=False):
        if not self.tr:
            return
        can_id, data = frame
        try:
            self.tr.send_frame(can_id, data)
        except Exception as e:
            self.log(f"送信エラー: {e}", "error")
            return
        self.rec.frame(self.now(), "TX", can_id, data)
        if not quiet:
            self.log("TX " + rs04.describe(can_id, data), "tx")
        elif self.raw_view:
            self.log(f"TX {can_id:08X} {data.hex(' ').upper()}", "raw")

    def wp(self, name, value, quiet=True):
        self.send(rs04.write_param(self.motor_id, self.host_id, name, value), quiet)

    # ---------- 受信 (イベントループ上で呼ばれる) ----------
    def on_line(self, line):
        c = line[0]
        try:
            if c == "F":
                can_id, dlc = int(line[1:9], 16), int(line[9])
                self.on_frame(can_id, bytes.fromhex(line[10:10 + 2 * dlc]))
            elif c == "f":
                can_id, dlc = int(line[1:4], 16), int(line[4])
                self.log(f"標準IDフレーム受信 0x{can_id:03X} {line[5:5 + 2 * dlc]}", "warn")
            elif line.startswith("S,"):
                p = line.split(",")
                keys = ["state", "tec", "rec", "txq", "txfail", "rxmiss", "buserr", "arblost",
                        "enqfail", "rx", "tx"]
                self.can = {k: (p[i + 1] if i == 0 else int(p[i + 1])) for i, k in enumerate(keys)}
            elif line.startswith("V,"):
                self.bridge = line[2:]
                self.log(f"ブリッジ応答: {self.bridge}")
            elif line.startswith("E,"):
                self.log(f"ESP: {line[2:]}", "warn")
            else:
                self.log(f"ESP> {line[:100]}", "raw")
        except (ValueError, IndexError):
            self.log(f"解釈できない行: {line[:60]}", "warn")

    def on_frame(self, can_id, data):
        self.rec.frame(self.now(), "RX", can_id, data)
        if self.raw_view:
            self.log(f"RX {can_id:08X} {data.hex(' ').upper()}", "raw")
        m = rs04.parse(can_id, data)
        if not m:
            self.log("RX 未対応 " + rs04.describe(can_id, data), "warn")
            return
        if m["kind"] == "ignore":
            return
        if m["kind"] == "id":
            self.log(f"応答あり: モーターID 0x{m['motor']:02X}  UID {m['uid']}", "ok")
            return
        if m["motor"] != self.motor_id:
            if self.tick % 50 == 0:
                self.log(f"別ID(0x{m['motor']:02X})からの受信。モーターID設定を確認", "warn")
            return
        s = self.s
        t = self.now()
        s["last_rx"] = t
        if m["kind"] == "fb":
            s["rpm_fb"] = m["vel"] / RPM2RADS
            s["torque"] = m["torque"]
            s["pos_fb"] = m["pos"]
            if t - s["last_mp"] > 0.5:      # mechPos が読めていない時だけ型2の位置を使う
                s["pos"] = m["pos"]
            s["temp"] = m["temp"]
            if m["fault"] and m["fault"] != s["fault"]:
                self.log("故障: " + rs04.bits_text(m["fault"], rs04.FB_FAULT_BITS), "error")
            s["fault"] = m["fault"]
            if s["mode"] is not None and m["mode"] != s["mode"]:
                self.log(f"状態変化: {rs04.MODE_STATE_NAMES.get(m['mode'], m['mode'])}")
            s["mode"] = m["mode"]
            # 始動直後の古いフレームで誤判定しないよう 0.3 秒待つ
            if m["mode"] != 2 and self.running and not self.testing and t - self.start_t > 0.3:
                self.running = False
                self.log("モーターが運転状態でなくなりました", "warn")
        elif m["kind"] == "param":
            n, v = m["name"], m["value"]
            if n == "mechVel":
                s["rpm_mv"] = v / RPM2RADS
            elif n == "iqf":
                s["iq"] = v
            elif n == "VBUS":
                s["vbus"] = v
            elif n == "mechPos":
                s["pos"] = v
                s["last_mp"] = t
            elif n == "run_mode":
                s["run_mode"] = int(v)
            show = n not in POLLED
            if n in self.diag_pending:
                self.diag_pending.discard(n)
                show = True
            if show:
                self.log(f"読み出し {n} = {v:.4g}" if isinstance(v, float) else f"読み出し {n} = {v}", "ok")
        elif m["kind"] == "fault":
            s["fault21"], s["warn21"] = m["fault"], m["warn"]
            if m["fault"]:
                txt = rs04.bits_text(m["fault"], rs04.FAULT21_BITS, overload_mask=0xFF00)
                self.log(f"故障通知 0x{m['fault']:08X}: {txt}", "error")

    def on_transport_error(self, msg):
        self.log(f"シリアル切断: {msg}", "error")
        self.close_transport()

    # ---------- 接続 ----------
    def open(self, port, baud):
        self.close_transport()
        cb = lambda line: self.loop.call_soon_threadsafe(self.on_line, line)
        eb = lambda msg: self.loop.call_soon_threadsafe(self.on_transport_error, msg)
        try:
            self.tr = SimTransport(cb) if port == "SIM" else SerialTransport(port, baud, cb, eb)
        except Exception as e:
            self.tr = None
            self.log(f"{port} を開けません: {e}", "error")
            return
        self.port = port
        self.reset_state()
        self.log(f"{port} に接続")
        if port != "SIM":
            self.tr.send_raw("V")
            self.tr.send_raw("X")
            self.tr.send_raw("Z")
        self.send(rs04.stop(self.motor_id, self.host_id))
        self.send(rs04.active_report(self.motor_id, self.host_id, self.active_report))
        self.send(rs04.get_id(self.motor_id, self.host_id))

    def close_transport(self):
        if self.tr:
            try:
                self.tr.close()
            except Exception:
                pass
        self.tr = None
        self.port = ""
        self.running = False

    # ---------- モーター操作 ----------
    def set_cmd(self, msg):
        for k, d in DEFAULT_CMD.items():
            if k in msg:
                self.cmd[k] = bool(msg[k]) if isinstance(d, bool) else float(msg[k])

    async def start(self, mode, msg):
        if not self.tr:
            self.log("未接続です", "warn")
            return
        if mode not in RUN_MODE:
            self.log(f"不明なモード: {mode}", "error")
            return
        self.set_cmd(msg)
        if not self.running or mode != self.mode:
            self.running = False
            self.testing = True        # 切替中は周期処理から停止フレームを送らせない
            self.mode = mode
            self.log(f"{MODE_NAMES[mode]}モードで始動", "ok")
            self.send(rs04.stop(self.motor_id, self.host_id))
            await asyncio.sleep(0.01)
            self.wp("run_mode", RUN_MODE[mode], quiet=False)
            await asyncio.sleep(0.01)
            self.send(rs04.enable(self.motor_id, self.host_id))
            await asyncio.sleep(0.01)
            if mode == "speed" and self.cmd["use_gains"]:
                self.wp("limit_spd", rs04.V_MAX, quiet=False)
                self.wp("spd_kp", self.cmd["spd_kp"], quiet=False)
                self.wp("spd_ki", self.cmd["spd_ki"], quiet=False)
                await asyncio.sleep(0.01)
            self.running = True
            self.testing = False
            self.start_t = self.now()
        self.apply(quiet=False)

    def apply(self, quiet=True):
        """選択中モードの指令をモーターに書き込む"""
        c, mode = self.cmd, self.mode
        cur = clamp(c["cur"], 0.0, rs04.IQ_MAX)
        pos = math.radians(clamp(c["pos_deg"], -MAX_DEG, MAX_DEG))
        if mode == "speed":
            rpm = clamp(c["rpm"], -MAX_RPM, MAX_RPM)
            self.wp("limit_cur", cur, quiet)
            self.wp("acc_rad", max(0.1, c["acc"]) * RPM2RADS, quiet)
            self.wp("spd_ref", rpm * RPM2RADS, quiet)
            self.target.update(rpm=rpm, pos=None, iq=None)
        elif mode == "pp":
            self.wp("limit_cur", cur, quiet)
            self.wp("vel_max", clamp(c["vmax_rpm"], 0.1, MAX_RPM) * RPM2RADS, quiet)
            self.wp("acc_set", max(0.1, c["pacc"]) * RPM2RADS, quiet)
            self.wp("loc_ref", pos, quiet)
            self.target.update(rpm=None, pos=pos, iq=None)
        elif mode == "csp":
            self.wp("limit_cur", cur, quiet)
            self.wp("limit_spd", clamp(c["vmax_rpm"], 0.1, MAX_RPM) * RPM2RADS, quiet)
            self.wp("loc_ref", pos, quiet)
            self.target.update(rpm=None, pos=pos, iq=None)
        elif mode == "current":
            iq = clamp(c["iq"], -cur, cur)        # 電流モードでも「電流制限」で上限をかける
            self.wp("iq_ref", iq, quiet)
            self.target.update(rpm=None, pos=None, iq=iq)
        elif mode == "mit":
            vel = clamp(c["mit_vel_rpm"], -MAX_RPM, MAX_RPM)
            self.send(rs04.mit(self.motor_id, pos, vel * RPM2RADS, c["kp"], c["kd"], c["tff"]), quiet)
            self.target.update(rpm=vel, pos=pos, iq=None)

    def heartbeat(self):
        """運転中は毎周期指令を送り直す。返信の型2でトルク/温度が得られ、通信断の検出にもなる"""
        m, h = self.motor_id, self.host_id
        if self.mode == "speed":
            self.wp("spd_ref", (self.target["rpm"] or 0.0) * RPM2RADS)
        elif self.mode == "csp":
            self.wp("loc_ref", self.target["pos"] or 0.0)
        elif self.mode == "pp":
            # PPは loc_ref を再送すると軌道が引き直される可能性があるので、無害な vel_max を再送
            self.wp("vel_max", clamp(self.cmd["vmax_rpm"], 0.1, MAX_RPM) * RPM2RADS)
        elif self.mode == "current":
            self.wp("iq_ref", self.target["iq"] or 0.0)
        elif self.mode == "mit":
            c = self.cmd
            self.send(rs04.mit(m, self.target["pos"] or 0.0, (self.target["rpm"] or 0.0) * RPM2RADS,
                               c["kp"], c["kd"], c["tff"]), quiet=True)

    def soft_stop(self):
        """停止(Space): 速度→0rpmへ減速 / 位置・MIT→今の位置で保持 / 電流→0A"""
        pos_deg = math.degrees(self.s["pos"]) if self.s["pos"] is not None else self.cmd["pos_deg"]
        if self.mode == "speed":
            self.cmd["rpm"] = 0.0
        elif self.mode in ("pp", "csp"):
            self.cmd["pos_deg"] = pos_deg
        elif self.mode == "current":
            self.cmd["iq"] = 0.0
        elif self.mode == "mit":
            self.cmd.update(pos_deg=pos_deg, mit_vel_rpm=0.0, tff=0.0)
        if self.running:
            self.apply(quiet=False)
        return pos_deg

    async def jog(self, msg):
        """キー操作: 押している間だけ ±rpm で回し、離したら 0rpm (速度モード)。
        ブラウザは押している間 100ms ごとに通知してくる。0.35秒途切れたら止める"""
        d = max(-1, min(1, int(msg.get("dir", 0))))
        self.jog_t = self.now()
        if d == self.jog_dir and not msg.get("force"):
            return
        self.jog_dir = d
        rpm = clamp(abs(float(msg.get("rpm", 20.0))), 0.0, MAX_RPM)
        self.cmd["rpm"] = rpm * d
        for k in ("acc", "cur"):
            if k in msg:
                self.cmd[k] = float(msg[k])
        self.log({-1: "キー操作: ← 左", 0: "キー操作: 停止", 1: "キー操作: → 右"}[d])
        if d != 0 and (not self.running or self.mode != "speed"):
            await self.start("speed", {})          # 速度モードで有効化してから回す
        elif self.running and self.mode == "speed":
            self.apply()

    def estop(self, reason=""):
        if self.tr:
            self.send(rs04.stop(self.motor_id, self.host_id))
        self.running = False
        self.jog_dir = 0
        self.target.update(rpm=0.0, iq=0.0)
        if reason:
            self.log(f"即停止: {reason}", "warn")

    async def current_test(self, iq, secs):
        """電流モード(run_mode=3)で一定電流を流す診断。速度制限が効かないので小電流で"""
        if not self.tr:
            self.log("未接続です", "warn")
            return
        m, h = self.motor_id, self.host_id
        iq = clamp(iq, -3.0, 3.0)
        secs = clamp(secs, 0.2, 3.0)
        self.testing = True
        self.running = False
        self.log(f"電流モードテスト: iq={iq:.2f}A を {secs:.1f}秒", "warn")
        self.send(rs04.stop(m, h))
        await asyncio.sleep(0.01)
        self.wp("run_mode", 3, quiet=False)
        await asyncio.sleep(0.01)
        self.send(rs04.enable(m, h))
        await asyncio.sleep(0.01)
        self.wp("iq_ref", iq, quiet=False)
        p0 = self.s["pos"]
        await asyncio.sleep(secs)
        self.wp("iq_ref", 0.0, quiet=False)
        await asyncio.sleep(0.02)
        self.send(rs04.stop(m, h))
        self.testing = False
        await asyncio.sleep(0.1)
        p1 = self.s["pos"]
        if p0 is not None and p1 is not None:
            self.log(f"電流モードテスト終了: 位置変化 {p1 - p0:+.3f} rad ({math.degrees(p1 - p0):+.0f}°)", "ok")

    async def handle(self, msg):
        c = msg.get("cmd")
        m, h = self.motor_id, self.host_id
        if c == "ports":
            return {"type": "ports", "ports": list_ports()}
        if c == "connect":
            self.open(msg.get("port", ""), int(msg.get("baud", 921600)))
        elif c == "disconnect":
            self.estop()
            await asyncio.sleep(0.05)
            self.close_transport()
            self.log("切断")
        elif c == "config":
            try:
                self.motor_id = int(str(msg["motor_id"]), 0) & 0xFF
                self.host_id = int(str(msg["host_id"]), 0) & 0xFF
                self.log(f"モーターID=0x{self.motor_id:02X} ホストID=0x{self.host_id:02X}")
            except (KeyError, ValueError):
                self.log("IDの形式が不正です (例: 127 / 0x7F)", "warn")
        elif c == "start":
            await self.start(msg.get("mode", "speed"), msg)
        elif c == "update":
            self.set_cmd(msg)
            if self.running and msg.get("mode", self.mode) == self.mode:
                self.apply()
        elif c == "jog":
            if self.lt.active:
                return None             # 負荷試験中はキー操作を無視
            await self.jog(msg)
        elif c == "lt_start":
            self.lt.start(msg)
        elif c == "lt_abort":
            self.lt.abort()
        elif c == "lt_clear":
            self.lt.results.clear()
            self.log("結果の表示をクリアしました(logs/loadtest_results.csv は残っています)")
        elif c == "stop" and self.lt.active:
            self.lt.abort("停止ボタン")
        elif c == "stop":
            self.jog_dir = 0
            pos_deg = self.soft_stop()
            return {"type": "hold", "pos_deg": pos_deg}
        elif c == "estop":
            self.lt.abort("即停止")
            self.estop()
        elif c == "clear_fault":
            self.send(rs04.stop(m, h, clear_fault=True))
            self.running = False
            self.s["fault"] = self.s["fault21"] = 0
        elif c == "set_zero":
            if self.running:
                self.log("運転中はゼロ点設定できません。先に即停止してください", "warn")
            else:
                self.send(rs04.set_zero(m, h))
        elif c == "ping":
            self.send(rs04.get_id(m, h))
        elif c == "read_params":
            self.log("--- パラメータ確認 ---")
            self.diag_pending = set(DIAG_PARAMS)
            for name in DIAG_PARAMS:
                self.send(rs04.read_param(m, h, name), quiet=True)
                await asyncio.sleep(0.02)
        elif c == "current_test":
            await self.current_test(float(msg.get("iq", 0.3)), float(msg.get("secs", 1.0)))
        elif c == "active_report":
            self.active_report = bool(msg.get("on"))
            self.send(rs04.active_report(m, h, self.active_report))
        elif c == "raw_view":
            self.raw_view = bool(msg.get("on"))
        elif c == "rec_start":
            name = self.rec.start(bool(msg.get("raw")), msg.get("note", ""))
            self.log(f"記録開始: logs/{name}", "ok")
        elif c == "rec_stop":
            if self.rec.active:
                self.rec.stop()
                self.log(f"記録停止: logs/{self.rec.name} ({self.rec.rows}行)", "ok")
            return {"type": "files", "files": log_files()}
        elif c == "files":
            return {"type": "files", "files": log_files()}
        return None

    # ---------- 周期処理 ----------
    async def poll_loop(self):
        period = 1.0 / POLL_HZ
        nxt = time.monotonic()
        while True:
            nxt += period
            await asyncio.sleep(max(0.0, nxt - time.monotonic()))
            if time.monotonic() - nxt > 0.5:
                nxt = time.monotonic()
            self.tick += 1
            if self.jog_dir and self.now() - self.jog_t > 0.35:
                self.jog_dir = 0
                self.cmd["rpm"] = 0.0
                if self.running and self.mode == "speed":
                    self.apply()
                self.log("キー操作の通知が途切れたので停止しました", "warn")
            if self.tr:
                m, h = self.motor_id, self.host_id
                if self.running and not self.testing:
                    self.heartbeat()
                    # 電流モードは速度制限が効かないので、ソフトで監視して超えたら即停止
                    if self.mode == "current" and self.s["rpm_mv"] is not None \
                            and abs(self.s["rpm_mv"]) > self.cmd["guard_rpm"]:
                        self.estop(f"電流モードで速度 {self.s['rpm_mv']:.0f}rpm が上限 "
                                   f"{self.cmd['guard_rpm']:.0f}rpm を超えた")
                elif not self.testing and self.tick % 25 == 0:
                    self.send(rs04.stop(m, h), quiet=True)   # 停止中: 返信の型2で温度を更新
                self.send(rs04.read_param(m, h, "mechVel"), quiet=True)
                self.send(rs04.read_param(m, h, "iqf"), quiet=True)
                if self.tick % 2 == 0:
                    self.send(rs04.read_param(m, h, "mechPos"), quiet=True)
                # 負荷試験中は回生による電圧上昇を見逃さないよう 25Hz で読む
                if self.tick % (2 if self.lt.active else 10) == 0:
                    self.send(rs04.read_param(m, h, "VBUS"), quiet=True)
                if self.tick % 25 == 5:
                    self.send(rs04.read_param(m, h, "run_mode"), quiet=True)
            if self.rec.active:
                s, cn, tg = self.s, self.can, self.target
                f = lambda v, n=4: "" if v is None else round(v, n)
                self.rec.row([f"{self.now():.4f}", datetime.now().isoformat(timespec="milliseconds"),
                              self.mode if self.running else "off",
                              f(tg["rpm"] if self.running else 0.0, 3), f(tg["pos"]), f(tg["iq"]),
                              f(s["rpm_fb"]), f(s["rpm_mv"]), f(s["torque"]), f(s["iq"]), f(s["pos"]),
                              f(s["temp"], 1), f(s["vbus"], 2),
                              "" if s["mode"] is None else s["mode"],
                              "" if s["run_mode"] is None else s["run_mode"],
                              f"0x{s['fault']:02X}", f"0x{s['fault21']:08X}",
                              cn["state"], cn["tec"], cn["rec"], cn["enqfail"]])

    def telemetry(self):
        s = self.s
        t = self.now()
        stale = self.tr is not None and (s["last_rx"] is None or t - s["last_rx"] > 1.0)
        fault_txt = rs04.bits_text(s["fault"], rs04.FB_FAULT_BITS)
        if s["fault21"]:
            fault_txt = "、".join(x for x in [fault_txt, rs04.bits_text(
                s["fault21"], rs04.FAULT21_BITS, overload_mask=0xFF00)] if x)
        logs, self.logs = self.logs, []
        tg = self.target
        on = self.running and self.tr is not None
        return {
            "type": "tel", "t": round(t, 3), "connected": self.tr is not None, "port": self.port,
            "bridge": self.bridge, "running": self.running, "ctrl_mode": self.mode, "stale": stale,
            "jog": self.jog_dir, "lt": self.lt.status(),
            "cmd_rpm": tg["rpm"] if on else (0.0 if self.tr else None),
            "cmd_pos": tg["pos"] if on else None,
            "cmd_iq": tg["iq"] if on else None,
            **{k: v for k, v in s.items() if k not in ("last_rx", "last_mp")},
            "mode_txt": rs04.MODE_STATE_NAMES.get(s["mode"], "-") if s["mode"] is not None else "-",
            "run_mode_txt": rs04.RUN_MODE_NAMES.get(s["run_mode"], "-") if s["run_mode"] is not None else "-",
            "fault_txt": fault_txt, "can": self.can,
            "rec": {"active": self.rec.active, "name": self.rec.name, "rows": self.rec.rows},
            "logs": logs,
        }

    async def tel_loop(self):
        while True:
            await asyncio.sleep(1.0 / TEL_HZ)
            if not self.clients:
                self.logs.clear()
                continue
            text = json.dumps(self.telemetry(), ensure_ascii=False)
            for ws in list(self.clients):
                try:
                    await ws.send_str(text)
                except Exception:
                    self.clients.discard(ws)


def log_files():
    if not LOG_DIR.exists():
        return []
    files = sorted(LOG_DIR.glob("*.csv"), key=lambda p: p.stat().st_mtime, reverse=True)
    return [{"name": p.name, "size": p.stat().st_size} for p in files[:30]]


# ---------------- HTTP / WebSocket ----------------
ctl = Controller()


async def ws_handler(request):
    ws = web.WebSocketResponse(heartbeat=5)
    await ws.prepare(request)
    ctl.clients.add(ws)
    await ws.send_str(json.dumps({
        "type": "hello", "max_rpm": MAX_RPM, "max_deg": MAX_DEG, "iq_max": rs04.IQ_MAX,
        "kp_max": rs04.KP_MAX, "kd_max": rs04.KD_MAX, "t_max": rs04.T_MAX,
        "ports": list_ports(), "motor_id": ctl.motor_id, "host_id": ctl.host_id,
        "active_report": ctl.active_report, "files": log_files(), "connected_port": ctl.port,
        "cmd": ctl.cmd, "mode": ctl.mode,
    }, ensure_ascii=False))
    try:
        async for msg in ws:
            if msg.type == WSMsgType.TEXT:
                try:
                    reply = await ctl.handle(json.loads(msg.data))
                except Exception as e:
                    ctl.log(f"コマンド処理エラー: {e!r}", "error")
                    reply = None
                if reply:
                    await ws.send_str(json.dumps(reply, ensure_ascii=False))
    finally:
        ctl.clients.discard(ws)
        # 安全のため: 画面が全部閉じたら止める
        if not ctl.clients and ctl.lt.active:
            # 負荷試験中は出力を切るとおもりが落ちるので、即停止せずその場で保持
            ctl.lt.abort("ブラウザが切断されたため(その場で保持)")
        elif not ctl.clients and ctl.running:
            ctl.estop("ブラウザが切断されたため")
    return ws


async def index(request):
    return web.FileResponse(BASE / "static" / "index.html")


async def download(request):
    name = request.match_info["name"]
    p = (LOG_DIR / name).resolve()
    if p.parent != LOG_DIR.resolve() or not p.exists() or p.suffix != ".csv":
        raise web.HTTPNotFound()
    return web.FileResponse(p, headers={"Content-Disposition": f'attachment; filename="{name}"'})


async def on_startup(app):
    ctl.loop = asyncio.get_running_loop()
    app["tasks"] = [asyncio.create_task(ctl.poll_loop()), asyncio.create_task(ctl.tel_loop())]
    if app["auto_port"]:
        ctl.open(app["auto_port"], app["baud"])


async def on_cleanup(app):
    ctl.estop()
    await asyncio.sleep(0.05)
    ctl.rec.stop()
    ctl.close_transport()
    for t in app["tasks"]:
        t.cancel()


def main():
    ap = argparse.ArgumentParser(description="RS04 コントローラ")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8000, help="Webサーバのポート")
    ap.add_argument("--serial", default="", help="起動時に接続するシリアルポート (例: COM5, SIM)")
    ap.add_argument("--baud", type=int, default=921600, help="UART接続時のボーレート")
    ap.add_argument("--no-browser", action="store_true")
    a = ap.parse_args()

    app = web.Application()
    app["auto_port"], app["baud"] = a.serial, a.baud
    app.router.add_get("/", index)
    app.router.add_get("/ws", ws_handler)
    app.router.add_get("/logs/{name}", download)
    app.on_startup.append(on_startup)
    app.on_cleanup.append(on_cleanup)
    url = f"http://{a.host}:{a.port}"
    print(f"RS04 コントローラ: {url}  (Ctrl+C で終了)")
    if not a.no_browser:
        webbrowser.open(url)
    web.run_app(app, host=a.host, port=a.port, print=None)


if __name__ == "__main__":
    main()
