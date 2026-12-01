"""RobStride RS04 プライベートCANプロトコル (拡張29bit ID, 1Mbps)

29bit ID の構成
  bit28-24 : 通信タイプ
  bit23-8  : データ領域2 (送信時は多くの場合 bit15-8 にホストID)
  bit7-0   : 宛先ID (モーターID)

※ 数値範囲・パラメータ番号は RS04 マニュアルの値。ファームの版で違う場合はここを直す。
"""
import math
import struct

# ---- RS04 の物理量レンジ (型2フィードバック/型1の変換に使う) ----
P_MIN, P_MAX = -4 * math.pi, 4 * math.pi     # rad
V_MIN, V_MAX = -15.0, 15.0                   # rad/s
T_MIN, T_MAX = -120.0, 120.0                 # Nm
IQ_MAX = 90.0                                # A
KP_MAX = 5000.0                              # MIT Kp [Nm/rad]
KD_MAX = 100.0                               # MIT Kd [Nm/(rad/s)]

# ---- 通信タイプ ----
GET_ID = 0
MOTION = 1          # 運控モード(MIT)
FEEDBACK = 2
ENABLE = 3
STOP = 4
SET_ZERO = 6
SET_ID = 7
READ_PARAM = 17
WRITE_PARAM = 18
FAULT = 21
SAVE = 22
BAUD = 23
ACTIVE_REPORT = 24

TYPE_NAMES = {
    GET_ID: "GET_ID", MOTION: "MOTION", FEEDBACK: "FB", ENABLE: "ENABLE", STOP: "STOP",
    SET_ZERO: "SET_ZERO", SET_ID: "SET_ID", READ_PARAM: "READ", WRITE_PARAM: "WRITE",
    FAULT: "FAULT", SAVE: "SAVE", BAUD: "BAUD", ACTIVE_REPORT: "ACTIVE_REPORT",
}

# ---- パラメータ (index, 型) 'f'=float32, 'B'=uint8 ----
PARAMS = {
    "run_mode":     (0x7005, "B"),   # 0:運控 1:位置PP 2:速度 3:電流 5:位置CSP
    "iq_ref":       (0x7006, "f"),
    "spd_ref":      (0x700A, "f"),   # rad/s
    "limit_torque": (0x700B, "f"),
    "cur_kp":       (0x7010, "f"),
    "cur_ki":       (0x7011, "f"),
    "cur_filt_gain": (0x7014, "f"),
    "loc_ref":      (0x7016, "f"),
    "limit_spd":    (0x7017, "f"),
    "limit_cur":    (0x7018, "f"),   # A (速度モードの電流制限)
    "mechPos":      (0x7019, "f"),   # rad (読み出し専用)
    "iqf":          (0x701A, "f"),   # A   (読み出し専用)
    "mechVel":      (0x701B, "f"),   # rad/s (読み出し専用)
    "VBUS":         (0x701C, "f"),   # V   (読み出し専用)
    "loc_kp":       (0x701E, "f"),
    "spd_kp":       (0x701F, "f"),
    "spd_ki":       (0x7020, "f"),
    "spd_filt_gain": (0x7021, "f"),
    "acc_rad":      (0x7022, "f"),   # rad/s^2 (速度モードの加速度)
    "vel_max":      (0x7024, "f"),
    "acc_set":      (0x7025, "f"),
}
PARAM_BY_INDEX = {idx: (name, fmt) for name, (idx, fmt) in PARAMS.items()}

RUN_MODE_NAMES = {0: "運控(MIT)", 1: "位置PP", 2: "速度", 3: "電流", 5: "位置CSP"}
MODE_STATE_NAMES = {0: "Reset(停止)", 1: "Cali", 2: "Motor(運転)"}

# 型2フィードバック ID bit16-21 の故障ビット
FB_FAULT_BITS = {
    0: "欠電圧", 1: "駆動故障/過電流", 2: "過温度",
    3: "磁気エンコーダ異常", 4: "過負荷/ストール", 5: "未キャリブレーション",
}
# 型21 故障フレーム data[0:4] のビット
FAULT21_BITS = {
    0: "過温度", 1: "ドライバIC故障", 2: "欠電圧", 3: "過電圧",
    4: "B相過電流", 5: "C相過電流", 7: "未キャリブレーション", 16: "A相過電流",
}


def bits_text(value, table, overload_mask=0):
    names = [n for b, n in table.items() if value & (1 << b)]
    if value & overload_mask:
        names.append("過負荷")
    return "、".join(names)


# ---------------- フレーム生成 ----------------
def make_id(cmd, data2, motor_id):
    return ((cmd & 0x1F) << 24) | ((data2 & 0xFFFF) << 8) | (motor_id & 0xFF)


def get_id(motor, host):
    return make_id(GET_ID, host, motor), bytes(8)


def enable(motor, host):
    return make_id(ENABLE, host, motor), bytes(8)


def stop(motor, host, clear_fault=False):
    return make_id(STOP, host, motor), bytes([1 if clear_fault else 0]) + bytes(7)


def set_zero(motor, host):
    return make_id(SET_ZERO, host, motor), bytes([1]) + bytes(7)


def active_report(motor, host, on):
    return make_id(ACTIVE_REPORT, host, motor), bytes([1, 2, 3, 4, 5, 6, 1 if on else 0, 0])


def read_param(motor, host, name):
    idx, _ = PARAMS[name]
    return make_id(READ_PARAM, host, motor), struct.pack("<HHI", idx, 0, 0)


def write_param(motor, host, name, value):
    idx, fmt = PARAMS[name]
    if fmt == "B":
        data = struct.pack("<HHB3x", idx, 0, int(value) & 0xFF)
    else:
        data = struct.pack("<HHf", idx, 0, float(value))
    return make_id(WRITE_PARAM, host, motor), data


def _f_to_u16(x, lo, hi):
    x = max(lo, min(hi, float(x)))
    return int(round((x - lo) * 65535.0 / (hi - lo)))


def mit(motor, pos, vel, kp, kd, torque):
    """運控モード(MIT, 型1): トルクはIDのbit23-8、data = 位置,速度,Kp,Kd (各uint16, ビッグエンディアン)"""
    t = _f_to_u16(torque, T_MIN, T_MAX)
    data = struct.pack(">HHHH",
                       _f_to_u16(pos, P_MIN, P_MAX),
                       _f_to_u16(vel, V_MIN, V_MAX),
                       _f_to_u16(kp, 0.0, KP_MAX),
                       _f_to_u16(kd, 0.0, KD_MAX))
    return make_id(MOTION, t, motor), data


def _u16_to_f(x, lo, hi):
    return x * (hi - lo) / 65535.0 + lo


# ---------------- 受信フレーム解析 ----------------
def parse(can_id, data):
    """受信フレームを dict にする。対象外なら None"""
    cmd = (can_id >> 24) & 0x1F
    if cmd == ACTIVE_REPORT:
        # RS04 実機の型24フレームは型2と並びが違った(速度が一定値・トルク0になる)ので使わない
        return {"kind": "ignore"}
    if cmd == FEEDBACK and len(data) >= 8:
        a, v, t, temp = struct.unpack(">HHHH", data[:8])
        return {
            "kind": "fb",
            "motor": (can_id >> 8) & 0xFF,
            "fault": (can_id >> 16) & 0x3F,
            "mode": (can_id >> 22) & 0x03,
            "pos": _u16_to_f(a, P_MIN, P_MAX),
            "vel": _u16_to_f(v, V_MIN, V_MAX),
            "torque": _u16_to_f(t, T_MIN, T_MAX),
            "temp": temp / 10.0,
        }
    if cmd == READ_PARAM and len(data) >= 8:
        idx = struct.unpack("<H", data[:2])[0]
        name, fmt = PARAM_BY_INDEX.get(idx, (f"0x{idx:04X}", "f"))
        value = data[4] if fmt == "B" else struct.unpack("<f", data[4:8])[0]
        return {
            "kind": "param",
            "motor": (can_id >> 8) & 0xFF,
            "ok": ((can_id >> 16) & 0xFF) == 0,
            "index": idx, "name": name, "value": value,
        }
    if cmd == FAULT and len(data) >= 8:
        fault, warn = struct.unpack("<II", data[:8])
        return {"kind": "fault", "motor": (can_id >> 8) & 0xFF, "fault": fault, "warn": warn}
    if cmd == GET_ID:
        return {"kind": "id", "motor": (can_id >> 8) & 0xFF, "uid": data.hex().upper()}
    return None


def describe(can_id, data):
    """ログ表示用の短い説明"""
    cmd = (can_id >> 24) & 0x1F
    motor = can_id & 0xFF
    name = TYPE_NAMES.get(cmd, f"type{cmd}")
    s = f"{name}(type={cmd}) id=0x{motor:02X}"
    if cmd in (READ_PARAM, WRITE_PARAM) and len(data) >= 8:
        idx = struct.unpack("<H", data[:2])[0]
        pname, fmt = PARAM_BY_INDEX.get(idx, (f"0x{idx:04X}", "f"))
        if cmd == READ_PARAM:
            s += f" {pname}"
        else:
            val = data[4] if fmt == "B" else round(struct.unpack('<f', data[4:8])[0], 4)
            s += f" {pname}={val}"
    elif cmd == STOP and data[:1] == b"\x01":
        s += " (故障クリア)"
    elif cmd == MOTION and len(data) >= 8:
        p, v, kp, kd = struct.unpack(">HHHH", data[:8])
        s += (f" pos={_u16_to_f(p, P_MIN, P_MAX):.3f} vel={_u16_to_f(v, V_MIN, V_MAX):.2f}"
              f" kp={kp * KP_MAX / 65535:.1f} kd={kd * KD_MAX / 65535:.2f}"
              f" t={_u16_to_f((can_id >> 8) & 0xFFFF, T_MIN, T_MAX):.2f}")
    elif cmd == ACTIVE_REPORT and len(data) >= 7:
        s += " ON" if data[6] else " OFF"
    return s
