# ESP32-S3 控制端。主循环先检查超时，再处理电机反馈和 Orin 的串口消息。
# 俯仰电机通过 CAN 闭环控制，GPIO6 仅向舵机发送 PWM，无法读回舵机位置。
import supervisor
supervisor.status_bar.console = False
supervisor.runtime.autoreload = False  # 防止 USB 写文件时控制程序意外重启
import time
import json
import struct
import usb_cdc
import canio
import pwmio
from microcontroller import pin

link = usb_cdc.console
link.timeout = 0
link.write_timeout = 0.010


def report(msg):
    # 限制 USB 写入等待时间。即使上位机不读回包，也要继续检查电机超时。
    try:
        link.write((json.dumps(msg) + "\n").encode())
    except OSError:
        pass

# ---- 电机 CAN 总线：GPIO4 接收，GPIO5 发送，速率 1 Mbps，允许主动发帧 ----
can = None
listener = None


def open_can():
    global can, listener
    # 总线故障恢复时，先释放旧监听器，再重建控制器和非阻塞监听器。
    if listener is not None:
        listener.deinit()
        listener = None
    if can is not None:
        can.deinit()
        can = None
    can = canio.CAN(tx=pin.GPIO5, rx=pin.GPIO4, baudrate=1000000, silent=False)
    listener = can.listen(timeout=0)


def clock_ms():
    # 用单调时钟的整数毫秒值，避免长时间运行后浮点精度影响 5 ms 控制周期。
    return time.monotonic_ns() // 1000000

# ---- GPIO6 舵机输出，50 Hz，每周期 20 ms ----
# 复位脉冲也可能引起转动。这里以零占空比启动，等手动模式下 SW7 变化。
pwm = pwmio.PWMOut(pin.GPIO6, frequency=50, duty_cycle=0)

# ---- 达妙 DM 电机协议，参考官方 dm_ctrl h7 fdcan v1.1 SDK ----
MIT_MODE = 0x000
KP_MIN, KP_MAX = 0.0, 500.0
KD_MIN, KD_MAX = 0.0, 5.0

# 寄存器号对应参数名和数据类型。True 按无符号 32 位整数解码，False 按浮点数解码。
RID = {
    0: ("uv", False), 1: ("kt", False), 2: ("ot", False), 3: ("oc", False),
    4: ("acc", False), 5: ("dec", False), 6: ("max_spd", False),
    7: ("mst_id", True), 8: ("esc_id", True), 9: ("timeout", True),
    10: ("cmode", True), 11: ("damp", False), 12: ("inertia", False),
    13: ("hw_ver", True), 14: ("sw_ver", True), 15: ("sn", True),
    16: ("npp", True), 17: ("rs", False), 18: ("ls", False), 19: ("flux", False),
    20: ("gr", False), 21: ("pmax", False), 22: ("vmax", False), 23: ("tmax", False),
    24: ("i_bw", False), 25: ("kp_asr", False), 26: ("ki_asr", False),
    27: ("kp_apr", False), 28: ("ki_apr", False), 29: ("ov", False),
    30: ("gref", False), 31: ("deta", False), 32: ("v_bw", False),
    33: ("iq_cl", False), 34: ("vl_cl", False), 35: ("can_br", True),
    36: ("sub_ver", True), 50: ("u_off", False), 51: ("v_off", False),
    52: ("k1", False), 53: ("k2", False), 54: ("m_off", False),
    55: ("dir", False), 80: ("p_m", False), 81: ("x_out", False),
}

# ---- 电机默认地址和量程，可由 dm_set 修改或由 dm_read_all 读回更新 ----
motor_id = 0x01
p_max = 12.5
v_max = 10.0
t_max = 28.0

# 位置统一用弧度。此机构越往上，位置数值越小。
# 手动目标范围、反馈越界停机阈值和自动回位点分别设置。
MANUAL_UPPER = 1.6580627893946132  # 手动上限 95°
MANUAL_LOWER = 2.4085543677521746  # 手动下限 138°
pos_upper = 1.5447963267948965  # 上侧越界阈值约 88.51°
pos_lower = 2.617994   # 下侧越界阈值约 150°
margin = 0.026         # 在两端阈值内各预留约 1.5°
stick_sign = 1.0       # +1 表示上推摇杆（ry > 0）时向上运动，-1 反向

# MIT 模式的位置和速度增益。反馈控制项为 kp × 位置误差 + kd × 速度误差。
kp = 500.0
kd = 5.0

# 摇杆偏移决定目标位置的变化速率，回中后保持上一次目标。
rate_scale = 0.6       # 摇杆推满时的目标变化速率，单位 rad/s
deadzone = 5           # |ry| 不超过此值时不更新目标位置

# 自动回位点由 home() 单独定义。越界起步恢复仅适用于能自由转动的空载轴。
HOME_RETREAT_RAD = 0.026179938779914945  # 相对最小回位误差允许反向偏离约 1.5°
HOME_RATE = 0.18         # rad/s
HOME_ACCEL = 0.50        # rad/s^2
HOME_KP, HOME_KD = 200.0, 2.0
HOME_BAND = 0.02094      # 距回位点约 1.2° 以内才可能判定到位
SETTLE_MS = 250
HOME_LEAD = 0.035        # 限制回位目标相对实测位置的最大偏差，单位 rad
CENTER_MS = 600
RC_GAP_MS = 120          # 遥控帧间隔，影响舵机锁定、摇杆回中和使能回位
FB_TIMEOUT_MS = 120     # 独立检查电机反馈是否过期
ENABLE_TIMEOUT_MS = 250
MASTER_ID = 0
# 正常流程：offline → wait_center → enabling → homing → ready → manual。
# offline 会定时重试。fault 锁定故障，即使总线恢复也不会自动重新使能。
phase = "offline"
next_probe = 0
needs_disable = False
repairs = 0
last_seq = None
stop_reason = None
center_start = None
center_frames = 0
last_fb = None
start_pos = None
best_error = None
captured = False
settle_start = None
home_deadline = 0.0
enable_time = 0.0
ramp_ms = 0.0
step_speed = 0.0
home_side = 0
enabled = False
target_pos = None
current_pos = None     # 电机最近一次反馈的位置，单位 rad
last_rc = None
last_send = 0
RC_TIMEOUT_MS = 2000   # 手动模式下俯仰电机的遥控失联阈值，与舵机的 120 ms 分开
last_fb_log = 0

# ---- 舵机配置与状态 ----
# 这组角度和方向只用于 servo_angle 的线性换算，不能据此推断真实机械行程。
PULSE_MIN = 500.0
PULSE_MAX = 2500.0
ANGLE_MIN = 0.0
ANGLE_MAX = 360.0
DIR = -1.0

# SW7 对应遥控帧中的 swc，直接使用脉宽，不经过角度换算。
TRIG_ON_US = 2500.0   # 动作脉宽，单位 μs
TRIG_HOME_US = 500.0  # 动作结束后的复位脉宽，单位 μs
TRIG_HOLD_MS = 100

# last_swc 为 None 时下一帧只建立档位基准。解锁后，只有定时动作期间 trig_active 才为真。
last_swc = None
servo_unlocked = False
trig_active = False
trig_deadline = 0.0

# 遥控帧校验字段和 CAN 监控计数
switches = ("swa", "swb", "swc", "swd")
axes = ("lx", "ly", "rx", "ry", "knob_l", "knob_r")
count = 0
last_id = None
last_send_err = None


def float_to_uint(x, xmin, xmax, bits):
    v = int((x - xmin) * ((1 << bits) - 1) / (xmax - xmin))
    if v < 0:
        v = 0
    if v > (1 << bits) - 1:
        v = (1 << bits) - 1
    return v


def uint_to_float(x, xmin, xmax, bits):
    return x * (xmax - xmin) / ((1 << bits) - 1) + xmin


def disable_servo():
    # 同时取消复位计时，防止关闭后被旧定时器重新写入脉冲。零占空比不会切断电源。
    global servo_unlocked, trig_active, trig_deadline
    servo_unlocked = False
    trig_active = False
    trig_deadline = 0.0
    pwm.duty_cycle = 0


def set_pulse(us):
    # 先限制脉宽，再按 20 000 μs 周期换算为 CircuitPython 的 16 位占空比。
    us = max(500, min(3000, us))
    pwm.duty_cycle = int(us / 20000.0 * 65535)
    return us


def set_angle(deg):
    frac = (deg - ANGLE_MIN) / (ANGLE_MAX - ANGLE_MIN)
    frac = max(0.0, min(1.0, frac))
    if DIR > 0:
        us = PULSE_MIN + frac * (PULSE_MAX - PULSE_MIN)
    else:
        us = PULSE_MAX - frac * (PULSE_MAX - PULSE_MIN)
    return set_pulse(us)


def send_mit(pos, vel, kp_, kd_, tor=0.0):
    # 8 字节依次承载 16 位位置和各 12 位的速度、kp、kd、力矩，部分字段跨字节。
    pos_t = float_to_uint(pos, -p_max, p_max, 16)
    vel_t = float_to_uint(vel, -v_max, v_max, 12)
    kp_t = float_to_uint(kp_, KP_MIN, KP_MAX, 12)
    kd_t = float_to_uint(kd_, KD_MIN, KD_MAX, 12)
    tor_t = float_to_uint(tor, -t_max, t_max, 12)
    d = bytearray(8)
    d[0] = (pos_t >> 8) & 0xFF
    d[1] = pos_t & 0xFF
    d[2] = (vel_t >> 4) & 0xFF
    d[3] = ((vel_t & 0xF) << 4) | ((kp_t >> 8) & 0xF)
    d[4] = kp_t & 0xFF
    d[5] = (kd_t >> 4) & 0xFF
    d[6] = ((kd_t & 0xF) << 4) | ((tor_t >> 8) & 0xF)
    d[7] = tor_t & 0xFF
    try:
        can.send(canio.Message(id=motor_id + MIT_MODE, data=bytes(d)))
        return True
    except Exception:
        return False


def send_enable():
    try:
        can.send(canio.Message(id=motor_id + MIT_MODE, data=bytes([0xFF] * 7 + [0xFC])))
        return True
    except Exception:
        return False


def send_disable():
    try:
        can.send(canio.Message(id=motor_id + MIT_MODE, data=bytes([0xFF] * 7 + [0xFD])))
        return True
    except Exception:
        return False


def send_read(rid):
    global last_send_err
    try:
        can.send(canio.Message(id=0x7FF, data=bytes([motor_id & 0xFF, motor_id >> 8, 0x33, rid])))
        return True
    except Exception as e:
        last_send_err = repr(e)
        return False


def read_register(rid, timeout_ms=80):
    # 只接受指定电机和寄存器的 0x33 回包，避免把普通运动反馈当成参数值。
    if not send_read(rid):
        return None, None
    deadline = clock_ms() + timeout_ms
    while clock_ms() < deadline:
        if listener.in_waiting():
            f = listener.receive()
            if (isinstance(f, canio.Message) and f.id == MASTER_ID and not f.extended
                    and len(f.data) == 8 and f.data[0] == (motor_id & 255)
                    and f.data[1] == motor_id >> 8 and f.data[2] == 0x33 and f.data[3] == rid):
                raw = bytes(f.data[4:8])
                return raw, list(raw)
    return None, None


def parse_feedback(data):
    # 首字节高四位为电机状态，低四位为电机 ID。后续位置、速度和力矩按量程还原。
    p_int = (data[1] << 8) | data[2]
    v_int = (data[3] << 4) | (data[4] >> 4)
    t_int = ((data[4] & 0xF) << 8) | data[5]
    return {
        "id": data[0] & 0x0F,
        "state": (data[0] >> 4) & 0x0F,
        "pos": uint_to_float(p_int, -p_max, p_max, 16),
        "vel": uint_to_float(v_int, -v_max, v_max, 12),
        "tor": uint_to_float(t_int, -t_max, t_max, 12),
        "tmos": data[6],
        "tcoil": data[7],
    }


def do_read_all():
    global motor_id, p_max, v_max, t_max
    order = [8, 7, 10, 9, 21, 22, 23, 35, 16, 20, 55, 81]
    params = {}
    for rid in order:
        name, is_u32 = RID[rid]
        raw, _ = read_register(rid, 60)
        if raw is None:
            params[name] = None
            continue
        params[name] = int.from_bytes(raw, "little") if is_u32 else struct.unpack("<f", raw)[0]
    if isinstance(params.get("esc_id"), int):
        motor_id = params["esc_id"]
    if isinstance(params.get("pmax"), (int, float)):
        p_max = float(params["pmax"])
    if isinstance(params.get("vmax"), (int, float)):
        v_max = float(params["vmax"])
    if isinstance(params.get("tmax"), (int, float)):
        t_max = float(params["tmax"])
    return params


def clamp_target(t):
    # 取手动范围与留出机械余量后范围的交集。这里限制的是目标，实测越界由 on_feedback 处理。
    lo = max(MANUAL_UPPER, pos_upper + margin)
    hi = min(MANUAL_LOWER, pos_lower - margin)
    if t < lo:
        t = lo
    if t > hi:
        t = hi
    return t


def reset_center():
    global center_start, center_frames
    center_start = None
    center_frames = 0


def neutral(msg):
    # 回中只检查两根摇杆的四个轴，不要求旋钮或拨杆处于特定位置。
    return all(abs(msg[k]) <= deadzone for k in ("lx", "ly", "rx", "ry"))


def home():
    return 1.753183  # 俯仰电机的独立回位点，约 100.45°，与舵机复位无关


def stop_motor(reason, dest="fault"):
    global enabled, phase, stop_reason, target_pos, current_pos, last_fb, last_swc
    global last_send, next_probe, needs_disable, last_rc, start_pos, last_seq
    running = enabled or phase == "enabling"
    enabled = False
    target_pos = current_pos = start_pos = last_fb = last_rc = last_swc = None
    last_send = 0
    last_seq = None
    phase = dest
    stop_reason = reason
    reset_center()
    disable_servo()
    if running or reason == "dm_stop":
        # 帧进入发送队列不能证明电机已经失能。恢复通信后由 probe 核实实际状态。
        needs_disable = True
        send_mit(0.0, 0.0, 0.0, 0.0, 0.0)
        send_disable()
    next_probe = clock_ms() + 1000
    report({"type": "limit_stop", "reason": reason})


def read_value(rid):
    raw, _ = read_register(rid, 45)
    if raw is None:
        return None
    return struct.unpack("<I" if RID[rid][1] else "<f", raw)[0]


def request_state():
    # 该电机失能时也支持 0xCC 状态查询。重新发起请求，避免沿用断连前保存的位置。
    try:
        can.send(canio.Message(id=0x7ff, data=bytes([motor_id, 0, 0xcc, 0, 0, 0, 0, 0])))
        deadline = clock_ms() + 45
        while clock_ms() < deadline:
            if listener.in_waiting():
                f = listener.receive()
                if (isinstance(f, canio.Message) and f.id == MASTER_ID and not f.extended
                        and len(f.data) == 8 and (f.data[0] & 15) == motor_id
                        and not (f.data[0] == motor_id and f.data[1] == 0 and f.data[2] == 0x33)):
                    return parse_feedback(f.data)
    except Exception:
        pass
    return None


def can_ok():
    try:
        return (can is not None and listener is not None
                and can.state == canio.BusState.ERROR_ACTIVE)
    except Exception:
        return False


def probe(now):
    global phase, next_probe, repairs, stop_reason, needs_disable, last_send_err
    # 仅在停止控制时探测。S3 发生 BUS_OFF 后重建 CAN，再用寄存器和状态回包确认链路。
    next_probe = now + 1000
    latched = phase == "fault"
    try:
        if latched or phase == "offline" or not can_ok():
            open_can()
            repairs += 1
        if read_value(8) != motor_id or not can_ok():
            raise ValueError("no_motor_reply")
        state = request_state()
        if not state:
            raise ValueError("no_status_reply")
        if state["state"] == 1:
            # ESP32 单独重启时电机可能仍在保持旧目标。无需等待遥控器，先请求失能。
            needs_disable = True
            reset_center()
            if not send_disable():
                raise ValueError("disable_tx")
            time.sleep(0.008)
            # 先用寄存器读操作消耗失能回包，再主动查询状态确认结果。
            if read_value(8) != motor_id:
                raise ValueError("disable_check")
            state = request_state()
            if not state or state["state"] != 0 or not can_ok():
                raise ValueError("disable_link")
        if state["state"] != 0:
            if not latched:
                stop_motor("motor_fault_" + str(state["state"]))
            return
        needs_disable = False
        if phase == "offline":
            phase = "wait_center"
            reset_center()
            last_send_err = None
    except Exception as exc:
        last_send_err = repr(exc)
        if not latched:
            phase = "offline"
            stop_reason = "can_offline"
        reset_center()


def begin_enable(now):
    global phase, start_pos, enable_time, last_send, stop_reason, last_send_err
    # 使能前核对电机 ID、模式、三项量程和当前位置，避免按错误量程解释控制指令。
    values = [read_value(r) for r in (8, 10, 21, 22, 23, 80)]
    if None in values or not can_ok():
        stop_motor("preflight_no_reply", "offline")
        return
    mid, mode, pm, vm, tm, pos = values
    if not (mid == motor_id and mode == 1 and abs(pm - p_max) < 0.001
            and abs(vm - v_max) < 0.001 and abs(tm - t_max) < 0.001
            and -p_max < pos < p_max and -p_max < pos_upper < pos_upper + margin < home()
            < pos_lower - margin < pos_lower < p_max and kp > 0 and kd > 0):
        stop_motor("check_motor_config")
        return
    # 读寄存器会占用时间。检查过久时，原来用于判断摇杆回中的遥控帧可能已过期。
    if clock_ms() - now >= RC_GAP_MS:
        reset_center()
        return
    fresh = request_state()
    if not fresh:
        stop_motor("preflight_no_status", "offline")
        return
    if fresh["state"] == 1:
        # 若电机在本次使能前已经运行，先撤销旧使能，再从离线探测开始。
        send_disable()
        stop_motor("unexpected_enabled", "offline")
        return
    if fresh["state"] != 0:
        stop_motor("motor_fault_" + str(fresh["state"]))
        return
    if abs(fresh["vel"]) > 0.06 or abs(fresh["pos"] - pos) > 0.02 or clock_ms() - now >= RC_GAP_MS:
        reset_center()
        return
    start_pos = fresh["pos"]
    phase = "enabling"
    stop_reason = last_send_err = None
    enable_time = clock_ms()
    last_send = enable_time
    reset_center()
    if not send_enable():
        stop_motor("enable_tx", "offline")


def start_home(now, fb):
    global phase, enabled, target_pos, home_side, home_deadline, last_send
    global captured, best_error, settle_start, step_speed
    pos = fb["pos"]
    # 用使能后的首帧核对起始位置和转速。初始目标跟随实测位置，之后由 tick 逐步推进。
    if abs(pos - start_pos) > 0.08 or abs(fb["vel"]) > 0.3:
        stop_motor("unstable_start")
        return
    enabled = True
    phase = "homing"
    target_pos = pos
    last_send = now
    home_side = -1 if pos < pos_upper else (1 if pos > pos_lower else 0)
    step_speed = 0.0
    best_error = abs(pos - home())
    captured = False
    home_deadline = now + 5000 + int(2000 * best_error / HOME_RATE)
    settle_start = None
    if not send_mit(pos, 0.0, HOME_KP, HOME_KD):
        stop_motor("home_tx", "offline")


def on_feedback(now, fb):
    global current_pos, last_fb, phase, home_side, target_pos, last_fb_log
    global captured, best_error, settle_start
    if phase != "enabling" and not enabled:
        return
    if fb["state"] != 1:
        if phase == "enabling" and fb["state"] == 0:
            return
        stop_motor("motor_fault_" + str(fb["state"]) if fb["state"] else "motor_disabled",
                   "fault" if fb["state"] else "offline")
        return
    last_fb = now
    current_pos = pos = fb["pos"]
    if phase == "enabling":
        start_home(now, fb)
        return
    if phase in ("homing", "ready"):
        # 只容许从起步时已越界的那一侧返回。一旦回到范围内，再次越界就停机。
        if pos_upper <= pos <= pos_lower:
            home_side = 0
        if ((pos < pos_upper and home_side != -1)
                or (pos > pos_lower and home_side != 1)):
            stop_motor("home_limit")
            return
        err = abs(pos - home())
        # 记录离回位点最近的一次距离，检测缓慢累积的反向偏离。
        best_error = min(best_error, err)
        if err > best_error + HOME_RETREAT_RAD or abs(fb["vel"]) > 0.8:
            last_target = target_pos
            stop_motor("home_direction_or_speed")
            report({"type": "home_trip", "ms": now, "pos_rad": pos,
                    "target_rad": last_target, "vel_rad_s": fb["vel"],
                    "tor_nm": fb["tor"], "retreat_rad": err - best_error,
                    "retreat_trip": err > best_error + HOME_RETREAT_RAD,
                    "speed_trip": abs(fb["vel"]) > 0.8, "captured": captured})
            return
        # 目标已到回位点、实测误差和速度都足够小，且持续稳定一段时间，才进入 ready。
        # 负载可能需要位置误差来抵抗重力，所以到位后保留原目标，不用实测值覆盖。
        captured = (target_pos == home() and err <= HOME_BAND
                    and abs(fb["vel"]) < 0.06)
        if captured:
            if settle_start is None:
                settle_start = now
            if phase == "homing" and now - settle_start >= SETTLE_MS:
                phase = "ready"
                reset_center()
        else:
            settle_start = None
            if phase == "ready":
                phase = "homing"
                reset_center()
    elif pos < pos_upper or pos > pos_lower:
        stop_motor("pos_below_upper" if pos < pos_upper else "pos_above_lower")
        return
    if now - last_fb_log >= 1000:
        fb["type"], fb["phase"] = "fb", phase
        report(fb)
        last_fb_log = now


def on_rc(now, msg):
    global phase, last_rc, center_start, center_frames, target_pos, ramp_ms
    global last_seq, last_swc, servo_unlocked, trig_active, trig_deadline
    gap = (now - last_rc) if last_rc is not None else None
    # 跨越通信间断时无法判断拨杆何时变化，丢弃旧档位和累计的回中时间。
    if gap is None or gap > RC_GAP_MS:
        if servo_unlocked:
            disable_servo()
        last_swc = None
        reset_center()
    seq = msg.get("seq")
    # 重复帧不能刷新遥控超时。序号回退仅在停机等待且长时间失联后才允许。
    if isinstance(seq, int) and last_seq is not None and seq <= last_seq:
        if seq == last_seq or phase not in ("wait_center", "offline") or gap is None or gap <= RC_TIMEOUT_MS:
            return
    last_seq = seq if isinstance(seq, int) else None
    last_rc = now
    swc = msg["swc"]
    # 首帧只记录档位。手动模式下双向拨动都触发，保持不变不会重复动作。
    # 在复位之前再次拨动会改写截止时间，从最近一次变化重新计时。
    if phase == "manual" and last_swc is not None and swc != last_swc:
        servo_unlocked = True
        set_pulse(TRIG_ON_US)
        trig_active = True
        trig_deadline = now + TRIG_HOLD_MS
    last_swc = swc

    # 两次回中都要求持续时间和有效帧数达标。第一次允许使能，回位后第二次才交给手动控制。
    if phase in ("wait_center", "ready"):
        if not neutral(msg):
            reset_center()
            return
        if center_start is None:
            center_start = now
        center_frames += 1
        if phase == "wait_center" and now - center_start >= CENTER_MS and center_frames >= 10:
            begin_enable(now)
        elif phase == "ready" and now - center_start >= 200 and center_frames >= 5:
            phase = "manual"
            ramp_ms = 0
    elif phase == "enabling" and not neutral(msg):
        stop_motor("stick_before_ack", "offline")
    elif phase == "manual" and gap is not None and 0 < gap <= RC_GAP_MS:
        ry = msg["ry"]
        if abs(ry) > deadzone:
            rate = -stick_sign * (ry / 100.0) * rate_scale
            # 限制单帧积分时间，避免通信抖动造成目标位置突跳。
            step = rate * min(gap, 40) / 1000.0
            target_pos = clamp_target(target_pos + step)


def tick_servo(now):
    global trig_active
    # 失联或退出手动模式时优先关闭 PWM，即使复位计时也刚好到期。
    if not servo_unlocked:
        return
    if phase != "manual" or last_rc is None or now - last_rc > RC_GAP_MS:
        disable_servo()
    elif trig_active and now >= trig_deadline:
        # 到时切换到持续的复位脉冲。计时结束只表示已下发指令，无法确认舵机实际到位。
        set_pulse(TRIG_HOME_US)
        trig_active = False


def tick(now):
    global phase, last_send, target_pos, step_speed, ramp_ms
    # 故障锁定期间只允许核实失能状态，不进入常规控制流程。
    if phase == "fault":
        if needs_disable and now >= next_probe:
            probe(now)
        return
    if phase in ("offline", "wait_center"):
        if now >= next_probe:
            probe(now)
        return
    if last_rc is None or now - last_rc > RC_TIMEOUT_MS:
        stop_motor("rc_timeout", "offline")
        return
    if phase in ("enabling", "homing") and now - last_rc > RC_GAP_MS:
        stop_motor("rc_gap_during_home", "offline")
        return
    if not can_ok():
        stop_motor("can_fault", "offline")
        return
    if phase == "enabling":
        if now - enable_time > ENABLE_TIMEOUT_MS:
            stop_motor("enable_timeout", "offline")
        elif now - last_send >= 20:
            # 等待使能确认时以零位置增益请求反馈，避免给出位置阶跃。
            if not send_mit(start_pos, 0.0, 0.0, 0.8):
                stop_motor("enable_query_tx", "offline")
            last_send = now
        return
    if last_fb is None or now - last_fb > FB_TIMEOUT_MS:
        stop_motor("feedback_timeout", "offline")
        return
    dt_ms = now - last_send
    if dt_ms < 5:
        return
    if phase == "homing":
        if now > home_deadline:
            stop_motor("home_timeout")
            return
        dt = min(dt_ms, 20) / 1000.0
        delta = home() - target_pos
        # 速度同时受回位限速、加速上限和剩余距离所允许的制动速度约束。
        step_speed = min(HOME_RATE, step_speed + HOME_ACCEL * dt,
                         (2.0 * HOME_ACCEL * abs(delta)) ** 0.5)
        step = max(0.0001, step_speed * dt)
        candidate = home() if abs(delta) <= step else target_pos + (step if delta > 0 else -step)
        # 实测位置没有跟上时暂停推进目标。
        if abs(candidate - current_pos) <= HOME_LEAD:
            target_pos = candidate
    # 手动接管时用 900 ms 平滑过渡增益，峰值斜率与原 600 ms 线性过渡相同。
    # 单次最多推进 10 ms，避免循环延迟时增益突变。过渡本身不改变位置目标。
    blend = 0.0
    if phase == "manual":
        ramp_ms = min(900, ramp_ms + min(dt_ms, 10))
        u = ramp_ms / 900.0
        blend = u * u * (3.0 - 2.0 * u)
    if not send_mit(target_pos, 0.0, HOME_KP + (kp - HOME_KP) * blend,
                    HOME_KD + (kd - HOME_KD) * blend):
        stop_motor("control_tx", "offline")
        return
    last_send = now


def process(line):
    # 串口每行一个 JSON 对象。seq 用于 Orin 匹配应答，遥控帧还用它过滤重复消息。
    global enabled, target_pos, current_pos, last_rc, last_send, kp, kd
    global motor_id, p_max, v_max, t_max, count, last_id
    global pos_upper, pos_lower, margin, stick_sign, rate_scale, deadzone
    global PULSE_MIN, PULSE_MAX, ANGLE_MIN, ANGLE_MAX, DIR
    global TRIG_ON_US, TRIG_HOME_US, TRIG_HOLD_MS
    try:
        msg = json.loads(line.decode())
    except (ValueError, UnicodeError):
        return
    if not isinstance(msg, dict):
        return
    seq = msg.get("seq")
    t = msg.get("type")

    if t == "mark1_rc":
        if not all(type(msg.get(k)) is int and 0 <= msg[k] <= 3 for k in switches):
            return
        if not all(type(msg.get(k)) is int and -100 <= msg[k] <= 100 for k in axes):
            return
        on_rc(clock_ms(), msg)
        swc, ry = msg["swc"], msg["ry"]
        # ACK 的 trig 表示动作计时是否进行中，enabled 表示俯仰电机使能状态。
        reply = {"type": "mark1_rc_ack", "seq": seq, "swc": swc, "trig": trig_active,
                 "ry": ry, "target": target_pos, "enabled": enabled, "phase": phase}

    elif t == "can_status":
        reply = {"type": "can_status", "seq": seq, "silent": False, "bitrate": 1000000,
                 "frames": count, "last_id": last_id, "motor_id": motor_id,
                 "pmax": p_max, "vmax": v_max, "tmax": t_max,
                 "enabled": enabled, "target": target_pos,
                 "pos_upper": pos_upper, "pos_lower": pos_lower, "kp": kp, "kd": kd,
                 "rate_scale": rate_scale, "deadzone": deadzone,
                 "send_err": last_send_err, "phase": phase, "reason": stop_reason,
                 "home": home(), "last_pos": current_pos, "can_opens": repairs,
                 "disable_pending": needs_disable, "bus_ok": can_ok(),
                 "feedback_age_ms": None if last_fb is None else clock_ms() - last_fb}
    elif t in ("dm_read_all", "dm_set") and phase in ("enabling","homing","ready","manual"):
        reply = {"type": t, "ok": False, "reason": "motor_busy"}
    elif t == "dm_read_all":
        reset_center()
        params = do_read_all()
        reply = {"type": "dm_read_all", "seq": seq,
                 "ok": all(v is not None for v in params.values()), "params": params}
    elif t == "dm_stop":
        stop_motor("dm_stop")
        reply = {"type": "dm_stop", "seq": seq, "ok": True}
    elif t == "dm_set":
        reset_center()
        if isinstance(msg.get("id"), int):
            motor_id = msg["id"]
        if isinstance(msg.get("pmax"), (int, float)):
            p_max = float(msg["pmax"])
        if isinstance(msg.get("vmax"), (int, float)):
            v_max = float(msg["vmax"])
        if isinstance(msg.get("tmax"), (int, float)):
            t_max = float(msg["tmax"])
        if isinstance(msg.get("pos_upper"), (int, float)):
            pos_upper = float(msg["pos_upper"])
        if isinstance(msg.get("pos_lower"), (int, float)):
            pos_lower = float(msg["pos_lower"])
        if isinstance(msg.get("margin"), (int, float)):
            margin = float(msg["margin"])
        if isinstance(msg.get("stick_sign"), (int, float)):
            stick_sign = float(msg["stick_sign"])
        if isinstance(msg.get("kp"), (int, float)):
            kp = float(msg["kp"])
        if isinstance(msg.get("kd"), (int, float)):
            kd = float(msg["kd"])
        if isinstance(msg.get("rate_scale"), (int, float)):
            rate_scale = float(msg["rate_scale"])
        if isinstance(msg.get("deadzone"), (int, float)):
            deadzone = float(msg["deadzone"])
        reply = {"type": "dm_set", "seq": seq, "ok": True,
                 "motor_id": motor_id, "pos_upper": pos_upper, "pos_lower": pos_lower,
                 "kp": kp, "kd": kd, "rate_scale": rate_scale, "deadzone": deadzone}
    # 串口直接控制也受 SW7 解锁条件约束，配置命令 servo_cfg 只更新内存中的参数。
    elif t in ("servo_pwm", "servo_angle") and not servo_unlocked:
        reply = {"type": t, "ok": False, "reason": "waiting_for_sw7"}
    elif t == "servo_pwm":
        us = msg.get("us", 1500)
        if isinstance(us, (int, float)):
            us = set_pulse(us)
            reply = {"type": "servo_pwm", "seq": seq, "ok": True, "us": us}
        else:
            reply = {"type": "servo_pwm", "seq": seq, "ok": False}
    elif t == "servo_angle":
        deg = msg.get("deg", 135)
        if isinstance(deg, (int, float)):
            us = set_angle(deg)
            reply = {"type": "servo_angle", "seq": seq, "ok": True, "deg": deg, "us": us}
        else:
            reply = {"type": "servo_angle", "seq": seq, "ok": False}
    elif t == "servo_off":
        disable_servo()
        reply = {"type": "servo_off", "seq": seq, "ok": True}
    elif t == "servo_cfg":
        if isinstance(msg.get("pulse_min"), (int, float)):
            PULSE_MIN = float(msg["pulse_min"])
        if isinstance(msg.get("pulse_max"), (int, float)):
            PULSE_MAX = float(msg["pulse_max"])
        if isinstance(msg.get("angle_min"), (int, float)):
            ANGLE_MIN = float(msg["angle_min"])
        if isinstance(msg.get("angle_max"), (int, float)):
            ANGLE_MAX = float(msg["angle_max"])
        if isinstance(msg.get("dir"), (int, float)):
            DIR = float(msg["dir"])
        if isinstance(msg.get("trig_on_us"), (int, float)):
            TRIG_ON_US = float(msg["trig_on_us"])
        if isinstance(msg.get("trig_home_us"), (int, float)):
            TRIG_HOME_US = float(msg["trig_home_us"])
        if isinstance(msg.get("trig_hold_ms"), (int, float)):
            TRIG_HOLD_MS = float(msg["trig_hold_ms"])
        reply = {"type": "servo_cfg", "seq": seq, "ok": True,
                 "dir": DIR, "trig_on_us": TRIG_ON_US,
                 "trig_home_us": TRIG_HOME_US, "trig_hold_ms": TRIG_HOLD_MS}
    else:
        return
    reply["seq"] = msg.get("seq")
    report(reply)


buf = bytearray()
while True:
    now = clock_ms()
    # 先执行超时保护，再处理排队的数据，避免旧帧掩盖一次通信中断。
    tick(now)
    tick_servo(now)
    if listener is not None and phase not in ("offline", "fault"):
        try:
            # 每轮最多处理 8 帧，让串口读取和下一次超时检查有机会运行。
            for _ in range(8):
                if not listener.in_waiting():
                    break
                f = listener.receive()
                if not isinstance(f, canio.Message):
                    continue
                count += 1
                last_id = f.id
                if f.extended or f.id != MASTER_ID or len(f.data) != 8:
                    continue
                if (f.data[0] & 15) != motor_id:
                    continue
                # 位置低字节也可能是 0x33，须结合前两个字节识别寄存器回复。
                if f.data[0] == motor_id and f.data[1] == 0 and f.data[2] == 0x33:
                    continue
                on_feedback(clock_ms(), parse_feedback(f.data))
                if phase in ("fault", "offline"):
                    break
        except Exception as exc:
            last_send_err = repr(exc)
            stop_motor("receive_error", "offline")

    # 分块读取，跨循环保留未结束的行，收到换行符后再交给 process。
    data = link.read(128)
    if data:
        for b in data:
            if b == 10:
                try:
                    process(buf)
                except Exception as exc:
                    last_send_err = repr(exc)
                    stop_motor("serial_error")
                buf = bytearray()
            elif len(buf) < 512:
                buf.append(b)
    else:
        time.sleep(0.001)
