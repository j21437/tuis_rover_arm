"""RS04 負荷試験 (パターン A/B/C/D)

試験台の想定
  モーター出力軸に腕(レバー)を付け、先端におもりを固定する。
  ★ 機械ゼロ点は「腕が水平」の位置で設定しておく (重力トルクが最大になる角度 = 0°)
  ★ 持ち上げ方向が + になる向きで使う (逆なら角度の符号を全部逆にする)

パターン (位置モードCSPで、アプリが台形の軌道を 50Hz で送って動かす。
          中止すると軌道の生成を止めるので、その場ですぐ止まる。出力は切らない = おもりを落とさない)
  A 水平で保持      : 待機角 → 0°(水平) → 保持 → 待機角
  B 水平から持ち上げ : 待機角 → 0° で静止 → 上限角へ持ち上げ(ここがピーク) → 待機角
  C 往復            : 待機角 → 下限角 ↔ 上限角 を N 往復 → 待機角   (温度上昇を見る)
  D 下ろし(回生)    : 待機角 → 上限角 → 待機角へ下ろす              (電源電圧の上昇を見る)
"""
import asyncio
import csv
import math
from datetime import datetime

G = 9.81
RATED_TORQUE = 40.0    # RS04 定格トルク [Nm]
PEAK_TORQUE = 120.0    # RS04 ピークトルク [Nm]
PATTERNS = {"A": "水平で保持", "B": "水平から持ち上げ", "C": "往復", "D": "下ろし(回生)"}

# 結果CSVの列 (実験シートの列名に合わせてある)
FIELDS = [
    ("step", "手順"), ("time", "日時"), ("pattern", "パターン"), ("mass", "おもり[kg]"),
    ("verdict", "判定"), ("t_th", "理論トルク[N·m]"), ("t_meas", "実測トルク[N·m]"),
    ("t_hold", "保持トルク平均[N·m]"), ("t_peak", "ピークトルク[N·m]"), ("cur", "電流制限[A]"),
    ("iq_max", "最大iq[A]"), ("iq_hold", "保持iq平均[A]"), ("kt", "kt実測[N·m/A]"),
    ("acc", "加速度[rpm/s]"), ("rpm", "速度[rpm]"), ("temp0", "温度 開始[℃]"), ("temp1", "温度 終了[℃]"),
    ("dtemp", "温度上昇[℃]"), ("vbus_min", "最低電圧[V]"), ("vbus_max", "最高電圧[V]"),
    ("vbus_before", "下ろす前の電圧[V]"), ("vbus_rise", "電圧上昇[V]"), ("hold_err", "保持中最大誤差[deg]"),
    ("cycles", "往復回数"), ("arm_len", "腕長[m]"), ("arm_mass", "腕質量[kg]"), ("csv", "詳細CSV"),
    ("note", "備考"),
]
RESULT_FILE = "loadtest_results.csv"


class TestFail(Exception):
    pass


def inertia(p):
    """腕+おもりの慣性モーメント [kg·m²] (腕は一様な棒とみなす)"""
    r = p["arm_len"]
    return p["mass"] * r * r + p["arm_mass"] * r * r / 3.0


def gravity_torque(p, angle_deg):
    """腕水平=0° のときの重力トルク [Nm]"""
    arm = p["mass"] * p["arm_len"] + p["arm_mass"] * p["arm_len"] / 2.0
    return G * arm * math.cos(math.radians(angle_deg))


def max_gravity(p, a, b):
    a0, a1 = sorted((a, b))
    angles = [a0, a1] + [k * 180.0 for k in range(-4, 5) if a0 <= k * 180.0 <= a1]
    return max(abs(gravity_torque(p, x)) for x in angles)


def theory(p):
    """パターンごとの理論トルク [Nm] (加速させる分 J·α を含む。A は静止なので含まない)"""
    ja = inertia(p) * p["acc"] * 2 * math.pi / 60.0
    pat = p["pattern"]
    if pat == "A":
        return abs(gravity_torque(p, 0.0))
    if pat == "B":
        return abs(gravity_torque(p, 0.0)) + ja
    if pat == "C":
        return max_gravity(p, p["lo_deg"], p["hi_deg"]) + ja
    return max_gravity(p, p["up_deg"], p["rest_deg"]) + ja      # D


def new_stats():
    return dict(tq=[], iq=[], tq_max=0.0, iq_max=0.0, vbus_min=None, vbus_max=None, err_max=0.0)


class LoadTest:
    def __init__(self, ctl, log_dir):
        self.ctl = ctl
        self.log_dir = log_dir
        self.task = None
        self.phase = "待機中"
        self.results = []
        self.params = None
        self.sp = 0.0
        self.sv = 0.0
        self._load_saved()

    @property
    def active(self):
        return self.task is not None and not self.task.done()

    def status(self):
        return {"active": self.active, "phase": self.phase, "results": self.results[-60:]}

    # ---------- 保存済み結果の読み込み (アプリ再起動しても計画の進み具合が残るように) ----------
    def _load_saved(self):
        path = self.log_dir / RESULT_FILE
        if not path.exists():
            return
        try:
            with open(path, newline="", encoding="utf-8-sig") as f:
                rows = list(csv.reader(f))
        except OSError:
            return
        if not rows or rows[0] != [h for _, h in FIELDS]:
            # 古い形式のファイルは退避して新しく作る
            old = path.with_name(f"loadtest_results_old_{datetime.now():%Y%m%d_%H%M%S}.csv")
            path.rename(old)
            return
        for row in rows[1:]:
            r = {}
            for (k, _), v in zip(FIELDS, row):
                try:
                    r[k] = float(v) if v not in ("", None) and k not in ("step", "time", "pattern", "verdict", "csv", "note") else (v or None)
                except ValueError:
                    r[k] = v
            self.results.append(r)

    # ---------- 開始 / 中止 ----------
    def start(self, msg):
        c = self.ctl
        if self.active:
            c.log("負荷試験は実行中です", "warn")
            return
        if not c.tr:
            c.log("未接続です", "warn")
            return
        keys = ("mass", "arm_len", "arm_mass", "rest_deg", "up_deg", "lo_deg", "hi_deg", "cycles",
                "rpm", "acc", "cur", "hold_s", "tol_deg", "temp_max")
        try:
            p = {k: float(msg[k]) for k in keys}
        except (KeyError, ValueError) as e:
            c.log(f"負荷試験の入力が不正です: {e}", "error")
            return
        p["pattern"] = str(msg.get("pattern", "A"))
        if p["pattern"] not in PATTERNS:
            c.log(f"不明なパターン: {p['pattern']}", "error")
            return
        p["cycles"] = max(1, int(p["cycles"]))
        p["step"] = str(msg.get("step", ""))[:20]
        p["note"] = str(msg.get("note", ""))[:80]
        self.params = p
        self.task = asyncio.create_task(self._run(p))

    def abort(self, reason="中止ボタン"):
        if self.active:
            self.task.cancel()
            self.ctl.log(f"負荷試験を中止: {reason}", "warn")

    # ---------- 本体 ----------
    async def _run(self, p):
        c = self.ctl
        st_all, st_hold, st_main = new_stats(), new_stats(), new_stats()
        info = dict(temp0=c.s["temp"], vbus_before=None, csv="")
        t_th = theory(p)
        rec_started = False
        name = f"{p['pattern']} {PATTERNS[p['pattern']]}"
        try:
            c.log(f"--- 負荷試験 {name}: {p['mass']:g}kg × {p['arm_len']:g}m "
                  f"(理論 {t_th:.1f} N·m / 電流制限 {p['cur']:g}A) ---", "ok")
            if t_th > PEAK_TORQUE:
                raise TestFail(f"理論トルク {t_th:.0f}N·m がピーク {PEAK_TORQUE:.0f}N·m を超えるので実行しません")
            if c.s["pos"] is None:
                raise TestFail("位置が読めていません")
            if not c.rec.active:
                info["csv"] = c.rec.start(False, f"{p['pattern']}_{p['mass']:g}kg")
                rec_started = True
            else:
                info["csv"] = c.rec.name
            if hasattr(c.tr, "set_load"):          # シミュレータには重力負荷を設定
                c.tr.set_load(G * (p["mass"] * p["arm_len"] + p["arm_mass"] * p["arm_len"] / 2.0))

            # 待機角へ (ここからPPモード)
            self.phase = f"{name}: 待機角 {p['rest_deg']:g}° へ移動"
            self.sp = math.degrees(c.s["pos"])        # 軌道の現在の目標角 [deg]
            self.sv = 0.0                              # 軌道の現在の速度 [deg/s]
            # CSPの速度制限は安全のための上限 (軌道の速度より少し上)
            await c.start("csp", {"pos_deg": self.sp, "vmax_rpm": p["rpm"] * 1.5 + 2.0, "cur": p["cur"]})
            await asyncio.sleep(0.2)
            await self._goto(p, p["rest_deg"], [st_all], "待機角")
            info["temp0"] = c.s["temp"]
            await asyncio.sleep(0.5)

            pat = p["pattern"]
            if pat == "A":
                self.phase = f"{name}: 水平(0°)へ持ち上げ"
                await self._goto(p, 0.0, [st_all], "水平")
                self.phase = f"{name}: 水平で保持 ({p['hold_s']:g}秒)"
                await self._hold(p, 0.0, p["hold_s"], [st_all, st_hold])
            elif pat == "B":
                self.phase = f"{name}: 水平(0°)へ移動して静止"
                await self._goto(p, 0.0, [st_all], "水平")
                await self._hold(p, 0.0, 1.0, [st_all, st_hold])
                self.phase = f"{name}: 水平から {p['up_deg']:g}° へ持ち上げ"
                await self._goto(p, p["up_deg"], [st_all, st_main], "上限角")
                await self._hold(p, p["up_deg"], 1.0, [st_all])
            elif pat == "C":
                await self._goto(p, p["lo_deg"], [st_all], "下限角")
                for i in range(p["cycles"]):
                    self.phase = f"{name}: {i + 1}/{p['cycles']} 往復"
                    await self._goto(p, p["hi_deg"], [st_all, st_main], "上限角")
                    await self._goto(p, p["lo_deg"], [st_all, st_main], "下限角")
            elif pat == "D":
                self.phase = f"{name}: 上限角 {p['up_deg']:g}° へ持ち上げ"
                await self._goto(p, p["up_deg"], [st_all], "上限角")
                await asyncio.sleep(1.0)
                info["vbus_before"] = c.s["vbus"]
                self.phase = f"{name}: 待機角へ下ろす(電圧を監視)"
                await self._goto(p, p["rest_deg"], [st_all, st_main], "待機角")

            if pat in ("A", "B", "C"):
                self.phase = f"{name}: 待機角へ戻す"
                await self._goto(p, p["rest_deg"], [st_all], "待機角")
            verdict = "成功"
            if pat == "A" and st_hold["err_max"] > p["tol_deg"] * 2:
                verdict = "保持できず"
            self._finish(p, t_th, verdict, "", st_all, st_hold, st_main, info)
        except asyncio.CancelledError:
            self._hold_here()
            self._finish(p, t_th, "中止", "", st_all, st_hold, st_main, info)
            raise
        except TestFail as e:
            c.log(f"負荷試験 失敗: {e}", "error")
            self._hold_here()
            self._finish(p, t_th, "失敗", str(e), st_all, st_hold, st_main, info)
        finally:
            if rec_started:
                c.rec.stop()
                c.log(f"記録停止: logs/{c.rec.name}", "ok")
            self.phase = "待機中"

    def _set_sp(self, deg):
        """CSPの目標角を更新 (周期処理の heartbeat が 50Hz で loc_ref として送る)"""
        c = self.ctl
        self.sp = deg
        c.cmd["pos_deg"] = deg
        c.target["pos"] = math.radians(deg)

    async def _goto(self, p, target_deg, stats, label):
        """台形速度の軌道で目標角へ。到達(誤差内かつほぼ停止が0.2秒)しなければ TestFail"""
        c = self.ctl
        dt = 0.02
        vmax = p["rpm"] * 6.0            # rpm → deg/s
        amax = p["acc"] * 6.0            # rpm/s → deg/s²
        # 1. 軌道を動かす
        while True:
            err = target_deg - self.sp
            if abs(err) < 1e-3 and abs(self.sv) < 1e-3:
                break
            # 残り距離で止まれる速度を超えないように減速
            v_stop = math.sqrt(2 * amax * abs(err))
            v_goal = math.copysign(min(vmax, v_stop), err)
            dv = max(-amax * dt, min(amax * dt, v_goal - self.sv))
            self.sv += dv
            step = self.sv * dt
            if abs(step) >= abs(err):
                self.sv, step = 0.0, err
            self._set_sp(self.sp + step)
            await asyncio.sleep(dt)
            self._sample(stats, None)
            self._check(p)
        # 2. 実際の角度が追いつくのを待つ
        t_end = c.now() + 4.0
        settled = 0
        while c.now() < t_end:
            await asyncio.sleep(dt)
            self._sample(stats, None)
            self._check(p)
            err = abs(math.degrees(c.s["pos"]) - target_deg)
            vel = abs(c.s["rpm_mv"] or 0.0)
            settled = settled + 1 if (err <= p["tol_deg"] and vel < 1.0) else 0
            if settled >= 10:
                return
        raise TestFail(f"{label} {target_deg:g}° に到達できません(電流制限が低い / おもりが重すぎる可能性)")

    async def _hold(self, p, target_deg, secs, stats):
        c = self.ctl
        t_end = c.now() + secs
        while c.now() < t_end:
            await asyncio.sleep(0.02)
            self._sample(stats, target_deg)
            self._check(p)

    def _sample(self, stats, target_deg):
        s = self.ctl.s
        for st in stats:
            if s["torque"] is not None:
                st["tq"].append(abs(s["torque"]))
                st["tq_max"] = max(st["tq_max"], abs(s["torque"]))
            if s["iq"] is not None:
                st["iq"].append(abs(s["iq"]))
                st["iq_max"] = max(st["iq_max"], abs(s["iq"]))
            if s["vbus"] is not None:
                st["vbus_min"] = s["vbus"] if st["vbus_min"] is None else min(st["vbus_min"], s["vbus"])
                st["vbus_max"] = s["vbus"] if st["vbus_max"] is None else max(st["vbus_max"], s["vbus"])
            if target_deg is not None and s["pos"] is not None:
                st["err_max"] = max(st["err_max"], abs(math.degrees(s["pos"]) - target_deg))

    def _check(self, p):
        c = self.ctl
        if c.s["fault"] or c.s["fault21"]:
            raise TestFail("モーター故障が発生")
        if not c.running:
            raise TestFail("モーターが運転状態でなくなりました")
        if c.s["temp"] is not None and c.s["temp"] > p["temp_max"]:
            raise TestFail(f"温度 {c.s['temp']:.0f}℃ が上限 {p['temp_max']:.0f}℃ を超えた")
        if c.s["vbus"] is not None and c.s["vbus"] > 55.0:
            raise TestFail(f"電源電圧 {c.s['vbus']:.1f}V が高すぎる(回生)。下ろす速度を下げてください")

    def _hold_here(self):
        """中止・失敗時: 出力は切らずに今の位置で保持 (おもりを落とさない)。
        保持できずに回り続ける場合は 1.5 秒で出力OFF (ストッパーで受ける)"""
        c = self.ctl
        self.sv = 0.0
        if c.running and c.mode in ("csp", "pp") and c.s["pos"] is not None:
            here = math.degrees(c.s["pos"])
            self._set_sp(here)
            if c.mode == "csp":
                c.wp("loc_ref", math.radians(here), quiet=False)
            else:
                c.apply(quiet=False)
            c.log("今の位置で保持しています。おもりを支えてから即停止(Esc)してください", "warn")
            asyncio.get_running_loop().create_task(self._hold_watchdog())
        elif c.running:
            c.log("位置が読めないため保持できません。出力OFFします", "error")
            c.estop("保持できないため")

    async def _hold_watchdog(self):
        c = self.ctl
        moving = 0.0
        t_end = c.now() + 3.0
        while c.now() < t_end and c.running:
            await asyncio.sleep(0.05)
            if abs(c.s["rpm_mv"] or 0.0) > 5.0:
                moving += 0.05
                if moving >= 1.5:
                    c.estop("保持しようとしても回り続けたため")
                    c.log("保持できなかったので出力OFFしました。原因を調べるためログを保存してください", "error")
                    return
            else:
                moving = 0.0

    def _finish(self, p, t_th, verdict, note, st_all, st_hold, st_main, info):
        c = self.ctl
        mean = lambda xs: round(sum(xs) / len(xs), 2) if xs else None
        rnd = lambda v, n=2: None if v is None else round(v, n)
        t_hold, iq_hold = mean(st_hold["tq"]), mean(st_hold["iq"])
        t_peak = round(st_main["tq_max"], 2) if st_main["tq"] else None
        pat = p["pattern"]
        t_meas = {"A": t_hold, "B": t_peak, "C": round(st_all["tq_max"], 2) if st_all["tq"] else None,
                  "D": t_peak}[pat]
        temp1 = c.s["temp"]
        vb_max = st_main["vbus_max"] if pat == "D" else st_all["vbus_max"]
        r = {
            "step": p["step"], "time": datetime.now().strftime("%m/%d %H:%M:%S"), "pattern": pat,
            "mass": p["mass"], "verdict": verdict, "t_th": round(t_th, 2), "t_meas": t_meas,
            "t_hold": t_hold, "t_peak": t_peak, "cur": p["cur"],
            "iq_max": round(st_all["iq_max"], 2) if st_all["iq"] else None, "iq_hold": iq_hold,
            "kt": round(t_hold / iq_hold, 3) if t_hold and iq_hold and iq_hold > 0.3 else None,
            "acc": p["acc"], "rpm": p["rpm"], "temp0": rnd(info["temp0"], 1), "temp1": rnd(temp1, 1),
            "dtemp": rnd(temp1 - info["temp0"], 1) if temp1 is not None and info["temp0"] is not None else None,
            "vbus_min": rnd(st_all["vbus_min"], 1), "vbus_max": rnd(vb_max, 1),
            "vbus_before": rnd(info["vbus_before"], 1),
            "vbus_rise": rnd(vb_max - info["vbus_before"], 1) if pat == "D" and vb_max and info["vbus_before"] else None,
            "hold_err": rnd(st_hold["err_max"]) if st_hold["tq"] else None,
            "cycles": p["cycles"] if pat == "C" else None,
            "arm_len": p["arm_len"], "arm_mass": p["arm_mass"], "csv": info["csv"],
            "note": " ".join(x for x in (note, p["note"]) if x),
        }
        self.results.append(r)
        n = lambda v: "-" if v is None else v
        c.log(f"結果 [{p['step'] or pat}] {verdict}: 理論 {r['t_th']} / 実測 {n(t_meas)} N·m, "
              f"最大iq {n(r['iq_max'])}A, 温度上昇 {n(r['dtemp'])}℃"
              + (f", 電圧上昇 {n(r['vbus_rise'])}V" if pat == "D" else ""),
              "ok" if verdict == "成功" else "warn")
        self._save(r)

    def _save(self, r):
        self.log_dir.mkdir(exist_ok=True)
        path = self.log_dir / RESULT_FILE
        new = not path.exists()
        with open(path, "a", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            if new:
                w.writerow([h for _, h in FIELDS])
            w.writerow(["" if r.get(k) is None else r.get(k) for k, _ in FIELDS])
