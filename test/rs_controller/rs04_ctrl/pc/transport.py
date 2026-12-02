"""ESP32-S3 ブリッジとの通信 (シリアル) と、実機なしで試すためのシミュレータ"""
import math
import random
import struct
import threading
import time

import rs04


def list_ports():
    ports = []
    try:
        from serial.tools import list_ports as lp
        for p in lp.comports():
            ports.append({"device": p.device, "desc": p.description or ""})
    except Exception:
        pass
    ports.append({"device": "SIM", "desc": "シミュレータ (実機なしで動作確認)"})
    return ports


def frame_line(can_id, data, ext=True):
    if ext:
        return f"T{can_id & 0x1FFFFFFF:08X}{len(data)}{data.hex().upper()}"
    return f"t{can_id & 0x7FF:03X}{len(data)}{data.hex().upper()}"


class SerialTransport:
    """ESP32-S3 ブリッジ (USB シリアル)"""

    def __init__(self, port, baud, on_line, on_error):
        import serial
        s = serial.Serial()
        s.port = port
        s.baudrate = baud
        s.timeout = 0.05
        s.write_timeout = 0.5
        # DevKit の UART 端子は DTR/RTS が EN/IO0 に繋がっているので、
        # 開いた瞬間にリセット/ダウンロードモードにならないよう両方 False にしておく
        s.dtr = False
        s.rts = False
        s.open()
        self.ser = s
        self.on_line = on_line
        self.on_error = on_error
        self._lock = threading.Lock()
        self._run = True
        self._th = threading.Thread(target=self._reader, daemon=True)
        self._th.start()

    def _reader(self):
        buf = b""
        while self._run:
            try:
                chunk = self.ser.read(self.ser.in_waiting or 1)
            except Exception as e:  # USB抜けなど
                if self._run:
                    self.on_error(str(e))
                return
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode("ascii", "replace").strip()
                if text:
                    self.on_line(text)
            if len(buf) > 4096:
                buf = b""

    def send_raw(self, text):
        with self._lock:
            self.ser.write((text + "\n").encode("ascii"))

    def send_frame(self, can_id, data, ext=True):
        self.send_raw(frame_line(can_id, data, ext))

    def set_load(self, grav_nm):
        with self._lock:
            self.grav = float(grav_nm)

    def close(self):
        self._run = False
        try:
            self.ser.close()
        except Exception:
            pass


class SimTransport:
    """ESP32-S3 + RS04 をまとめて模擬する (速度モード中心の簡易モデル)"""

    def __init__(self, on_line, on_error=None):
        self.on_line = on_line
        self._lock = threading.Lock()
        self._run = True
        self.en = False
        self.run_mode = 0
        self.spd_ref = 0.0
        self.iq_ref = 0.0
        self.lim_spd = 15.0
        self.loc_ref = 0.0
        self.vel_max = 2.0
        self.acc_set = 5.0
        self.mit_cmd = (0.0, 0.0, 0.0, 0.0, 0.0)   # pos, vel, kp, kd, torque
        self.grav = 0.0      # 重力トルク振幅 [Nm] (腕水平=位置0 で最大)
        self.kt = 1.4        # トルク定数(模擬) [Nm/A]
        self.acc = 20.0
        self.lim = 5.0
        self.vel = 0.0
        self.pos = 0.0
        self.iq = 0.0
        self.temp = 28.0
        self.vbus = 48.0
        self.active = False
        self.fault = 0
        self.motor = 0x7F
        self.host = 0xFD
        self.rx_count = 0
        self.tx_count = 0
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()
        self.on_line("V,simulator,1.0")

    # ---- PC -> "ESP" ----
    def send_raw(self, text):
        if text == "V":
            self.on_line("V,simulator,1.0")
        elif text.startswith("T"):
            can_id = int(text[1:9], 16)
            dlc = int(text[9])
            self.send_frame(can_id, bytes.fromhex(text[10:10 + dlc * 2]))

    def send_frame(self, can_id, data, ext=True):
        with self._lock:
            self.tx_count += 1
            cmd = (can_id >> 24) & 0x1F
            self.motor = can_id & 0xFF
            if cmd != rs04.MOTION:          # 型1は bit15-8 がトルクなのでホストIDではない
                self.host = (can_id >> 8) & 0xFF
            if cmd == rs04.ENABLE:
                self.en = True
                self._emit_fb()
            elif cmd == rs04.STOP:
                self.en = False
                if data[:1] == b"\x01":
                    self.fault = 0
                self._emit_fb()
            elif cmd == rs04.MOTION:
                p, v, kp, kd = struct.unpack(">HHHH", data[:8])
                u = rs04._u16_to_f
                self.mit_cmd = (u(p, rs04.P_MIN, rs04.P_MAX), u(v, rs04.V_MIN, rs04.V_MAX),
                                kp * rs04.KP_MAX / 65535, kd * rs04.KD_MAX / 65535,
                                u((can_id >> 8) & 0xFFFF, rs04.T_MIN, rs04.T_MAX))
                self._emit_fb()
            elif cmd == rs04.SET_ZERO:
                self.pos = 0.0
                self._emit_fb()
            elif cmd == rs04.ACTIVE_REPORT:
                self.active = bool(data[6])
            elif cmd == rs04.GET_ID:
                self._emit((self.motor << 8) | 0xFE, bytes.fromhex("53494D5253303421"))
            elif cmd == rs04.READ_PARAM:
                idx = struct.unpack("<H", data[:2])[0]
                name, fmt = rs04.PARAM_BY_INDEX.get(idx, (None, "f"))
                val = {
                    "mechVel": self.vel, "iqf": self.iq, "VBUS": self.vbus,
                    "mechPos": self.pos, "run_mode": self.run_mode, "spd_ref": self.spd_ref,
                    "limit_cur": self.lim, "acc_rad": self.acc, "limit_spd": self.lim_spd,
                    "spd_kp": 2.0, "spd_ki": 0.5, "limit_torque": 120.0, "cur_kp": 0.17, "cur_ki": 0.012,
                }.get(name, 0.0)
                payload = (struct.pack("<HHB3x", idx, 0, int(val)) if fmt == "B"
                           else struct.pack("<HHf", idx, 0, val))
                self._emit(rs04.make_id(rs04.READ_PARAM, self.motor, self.host), payload)
            elif cmd == rs04.WRITE_PARAM:
                idx = struct.unpack("<H", data[:2])[0]
                name, fmt = rs04.PARAM_BY_INDEX.get(idx, (None, "f"))
                val = data[4] if fmt == "B" else struct.unpack("<f", data[4:8])[0]
                if name == "run_mode" and not self.en:
                    self.run_mode = int(val)
                elif name == "spd_ref":
                    self.spd_ref = max(rs04.V_MIN, min(rs04.V_MAX, val))
                elif name == "acc_rad":
                    self.acc = max(0.01, val)
                elif name == "loc_ref":
                    self.loc_ref = float(val)
                elif name == "vel_max":
                    self.vel_max = abs(float(val))
                elif name == "acc_set":
                    self.acc_set = max(0.01, abs(float(val)))
                elif name == "iq_ref":
                    self.iq_ref = float(val)
                elif name == "limit_spd":
                    self.lim_spd = abs(float(val))
                elif name == "limit_cur":
                    self.lim = max(0.0, min(rs04.IQ_MAX, val))
                self._emit_fb()

    # ---- "ESP" -> PC ----
    def _emit(self, can_id, data):
        self.rx_count += 1
        self.on_line("F" + frame_line(can_id, data)[1:])

    def _emit_fb(self):
        def u16(x, lo, hi):
            x = max(lo, min(hi, x))
            return int((x - lo) * 65535.0 / (hi - lo))
        mode = 2 if self.en else 0
        can_id = (rs04.FEEDBACK << 24) | (mode << 22) | (self.fault << 16) | (self.motor << 8) | self.host
        data = struct.pack(">HHHH",
                           u16(self.pos, rs04.P_MIN, rs04.P_MAX),
                           u16(self.vel, rs04.V_MIN, rs04.V_MAX),
                           u16(self.iq * self.kt, rs04.T_MIN, rs04.T_MAX),
                           int(self.temp * 10))
        self._emit(can_id, data)

    def _loop(self):
        dt = 0.002
        last_fb = last_st = time.monotonic()
        while self._run:
            time.sleep(dt)
            now = time.monotonic()
            with self._lock:
                if self.en and self.run_mode == 2:
                    dv = max(-self.acc * dt, min(self.acc * dt, self.spd_ref - self.vel))
                    a = dv / dt
                    iq = 0.4 * math.copysign(1, self.vel) * (abs(self.vel) > 0.01) + 0.08 * self.vel + 0.05 * a
                    self.iq = max(-self.lim, min(self.lim, iq + random.gauss(0, 0.03)))
                    self.vel += dv
                elif self.en and self.run_mode in (1, 5):
                    # 位置: PPは vel_max/acc_set の台形、CSPは limit_spd で追従。重力負荷あり
                    vlim = self.vel_max if self.run_mode == 1 else self.lim_spd
                    amax = self.acc_set if self.run_mode == 1 else 50.0
                    err = self.loc_ref - self.pos
                    v_target = max(-vlim, min(vlim, 4.0 * err))
                    lim_v = math.sqrt(2 * amax * abs(err))
                    v_target = max(-lim_v, min(lim_v, v_target))
                    a_des = max(-amax, min(amax, (v_target - self.vel) / 0.05))
                    J = 0.02 + self.grav / 9.81 * 0.3          # 腕+おもりの慣性(概算)
                    tg = self.grav * math.cos(self.pos)
                    need = J * a_des + tg + 0.3 * self.vel
                    self.iq = max(-self.lim, min(self.lim, need / self.kt)) + random.gauss(0, 0.02)
                    acc = (self.iq * self.kt - tg - 0.3 * self.vel) / J
                    self.vel = max(-15.0, min(15.0, self.vel + acc * dt))
                elif self.en and self.run_mode == 0:
                    p, v, kp, kd, tff = self.mit_cmd
                    tq = kp * (p - self.pos) + kd * (v - self.vel) + tff
                    self.iq = max(-rs04.IQ_MAX, min(rs04.IQ_MAX, tq / 1.4))
                    self.vel += (tq * 8.0 - self.vel * 0.5) * dt
                    self.vel = max(rs04.V_MIN, min(rs04.V_MAX, self.vel))
                elif self.en and self.run_mode == 3:
                    self.iq = self.iq_ref
                    self.vel += (self.iq * 20.0 - self.vel * 2.0) * dt
                    self.vel = max(-self.lim_spd, min(self.lim_spd, self.vel))
                else:
                    if self.grav:
                        J = 0.02 + self.grav / 9.81 * 0.3
                        self.vel += (-self.grav * math.cos(self.pos) - 2.0 * self.vel) / J * dt
                    else:
                        self.vel *= math.exp(-dt * 1.5)
                    self.iq = 0.0
                self.pos += self.vel * dt
                if self.pos > rs04.P_MAX:
                    self.pos -= 2 * rs04.P_MAX
                if self.pos < rs04.P_MIN:
                    self.pos -= 2 * rs04.P_MIN
                self.temp += (self.iq ** 2 * 0.02 - (self.temp - 28.0) * 0.01) * dt
                self.vbus = 48.0 - 0.05 * abs(self.iq) + random.gauss(0, 0.02)
                if self.active and now - last_fb >= 0.01:
                    last_fb = now
                    self._emit_fb()
            if now - last_st >= 0.2:
                last_st = now
                self.on_line(f"S,RUNNING,0,0,0,0,0,0,0,0,{self.rx_count},{self.tx_count}")

    def set_load(self, grav_nm):
        with self._lock:
            self.grav = float(grav_nm)

    def close(self):
        self._run = False
