"""Exercise the controller on CPython with a virtual clock and no hardware."""

import ast
import json
import sys
import unittest
from io import BytesIO
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch


SOURCE = Path(__file__).resolve().parents[1] / "CIRCUITPY" / "code.py"
# 将源码拆成初始化和主循环两部分。每块模拟板只初始化一次，每次 step 执行一轮或多轮循环。
module = ast.parse(SOURCE.read_bytes(), filename=str(SOURCE))
loop = module.body.pop()
if not isinstance(loop, ast.While):
    raise RuntimeError("Expected a final controller loop in code.py")
STARTUP = compile(module, str(SOURCE), "exec")
STEP = compile(ast.Module(body=loop.body, type_ignores=[]), str(SOURCE), "exec")


class PWM:
    # 保存每次占空比写入，防止只检查最终值而漏掉短暂的启动脉冲。
    def __init__(self, pin, frequency, duty_cycle):
        self.frequency = frequency
        self.history = []
        self.duty_cycle = duty_cycle

    @property
    def duty_cycle(self):
        return self.history[-1]

    @duty_cycle.setter
    def duty_cycle(self, value):
        self.history.append(value)

    @property
    def pulse_us(self):
        return round(self.duty_cycle * 1_000_000 / (65535 * self.frequency))


class Board:
    def __init__(self):
        self.now = 0
        self.replies = []
        self.usb = SimpleNamespace(write=lambda data: self.replies.append(json.loads(data)))
        modules = {
            "supervisor": SimpleNamespace(status_bar=SimpleNamespace(), runtime=SimpleNamespace()),
            "time": SimpleNamespace(monotonic_ns=lambda: self.now * 1_000_000, sleep=lambda _: None),
            "usb_cdc": SimpleNamespace(console=self.usb),
            "canio": SimpleNamespace(),
            "pwmio": SimpleNamespace(PWMOut=PWM),
            "microcontroller": SimpleNamespace(pin=SimpleNamespace(GPIO6=6)),
        }
        self.state = {}
        with patch.dict(sys.modules, modules):
            exec(STARTUP, self.state)
        self.pwm = self.state["pwm"]
        # 隔离俯仰电机控制，使用源码中的遥控解析、舵机定时和停机逻辑。
        self.state.update(tick=lambda now: None, send_disable=lambda: True,
                          send_mit=lambda *args: True)

    def step(self, ms, **command):
        # 虚拟时钟只前进一次。若一行 JSON 超过单次读取长度，在同一时刻继续读取。
        self.now += ms
        data = json.dumps(command).encode() + b"\n" if command else b""
        stream = BytesIO(data)
        self.usb.read = stream.read
        self.replies.clear()
        exec(STEP, self.state)
        while stream.tell() < len(data):
            exec(STEP, self.state)
        return self.replies[-1] if self.replies else None

    def rc(self, swc, ms=20, seq=None):
        frame = dict.fromkeys(self.state["switches"] + self.state["axes"], 0)
        frame.update(type="mark1_rc", swc=swc, seq=self.now + ms if seq is None else seq)
        return self.step(ms, **frame)

    def manual(self, swc=0):
        # 从 ready 开始，每 20 ms 一帧。首帧开始计时，第 11 帧恰好满足 200 ms 回中条件。
        self.state.update(phase="ready", enabled=True)
        for _ in range(11):
            reply = self.rc(swc)
        return reply["phase"]


class ServoTests(unittest.TestCase):
    def test_boot_to_manual_stays_silent_in_all_positions(self):
        for swc in range(4):
            with self.subTest(swc=swc):
                board = Board()
                board.rc(swc)
                self.assertEqual(board.manual(swc), "manual")
                board.rc(swc)
                self.assertFalse(any(board.pwm.history))

    def test_changes_before_manual_do_not_trigger(self):
        board = Board()
        for phase, swc in (("wait_center", 0), ("enabling", 1), ("homing", 2)):
            board.state["phase"] = phase
            board.rc(swc)
        self.assertEqual(board.manual(3), "manual")
        self.assertFalse(any(board.pwm.history))

    def test_both_edges_and_return_after_100_ms(self):
        board = Board()
        board.manual()
        for swc in (1, 0):
            board.rc(swc)
            self.assertEqual(board.pwm.pulse_us, 2500)
            board.rc(swc, ms=99)
            self.assertEqual(board.pwm.pulse_us, 2500)
            board.step(1)
            self.assertEqual(board.pwm.pulse_us, 500)

    def test_gap_disables_pwm_and_reconnect_only_sets_baseline(self):
        board = Board()
        board.manual()
        board.rc(1)
        board.step(100)
        board.step(21)
        self.assertEqual(board.pwm.pulse_us, 0)
        board.rc(0)
        self.assertEqual(board.pwm.pulse_us, 0)
        board.rc(1)
        self.assertEqual(board.pwm.pulse_us, 2500)

    def test_gap_boundary_is_strictly_over_120_ms(self):
        # 120 ms 仍是连续帧，121 ms 必须重新建立 SW7 档位基准。
        for delay, expected in ((120, 2500), (121, 0)):
            with self.subTest(delay=delay):
                board = Board()
                board.manual()
                board.rc(1, ms=delay)
                self.assertEqual(board.pwm.pulse_us, expected)

    def test_gap_cancels_long_return_timer(self):
        board = Board()
        board.manual()
        board.step(1, type="servo_cfg", trig_hold_ms=300)
        board.rc(1)
        board.step(121)
        self.assertEqual(board.pwm.pulse_us, 0)
        board.rc(1)
        board.rc(1, ms=100)
        board.step(60)
        self.assertEqual(board.pwm.pulse_us, 0)

    def test_second_change_restarts_hold_timer(self):
        board = Board()
        board.manual()
        board.rc(1)
        board.rc(0, ms=60)
        board.step(40)
        self.assertEqual(board.pwm.pulse_us, 2500)
        board.step(60)
        self.assertEqual(board.pwm.pulse_us, 500)

    def test_config_does_not_unlock_or_move_servo(self):
        board = Board()
        board.manual()
        reply = board.step(1, type="servo_cfg", trig_home_us=800)
        self.assertTrue(reply["ok"])
        self.assertFalse(board.step(1, type="servo_angle", deg=90)["ok"])
        self.assertFalse(any(board.pwm.history))
        board.rc(1)
        board.step(100)
        self.assertEqual(board.pwm.pulse_us, 800)

    def test_stop_cancels_pending_return_and_relocks(self):
        for command in ("servo_off", "dm_stop"):
            with self.subTest(command=command):
                board = Board()
                board.manual()
                board.rc(1)
                self.assertTrue(board.step(10, type=command)["ok"])
                self.assertEqual(board.pwm.pulse_us, 0)
                board.step(90)
                self.assertEqual(board.pwm.pulse_us, 0)
                self.assertFalse(board.step(1, type="servo_pwm", us=1500)["ok"])

    def test_serial_cannot_bypass_switch(self):
        board = Board()
        board.manual()
        for command in ("servo_pwm", "servo_angle"):
            reply = board.step(1, type=command)
            self.assertFalse(reply["ok"])
            self.assertEqual(reply["reason"], "waiting_for_sw7")
        self.assertFalse(any(board.pwm.history))

    def test_duplicate_and_invalid_frames_cannot_unlock(self):
        board = Board()
        board.manual()
        board.rc(1, seq=board.now)
        board.rc(4)
        self.assertFalse(any(board.pwm.history))
