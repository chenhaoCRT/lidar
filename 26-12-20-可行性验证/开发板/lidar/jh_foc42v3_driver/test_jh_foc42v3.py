# -*- coding: utf-8 -*-
"""jh_foc42v3 的单元测试：不需要硬件，也不需要 pyserial。

运行::

    python -m unittest test_jh_foc42v3 -v

FakeSerial 按厂商固件的行为模拟驱动器（依据：开源固件 connecting.c / usbd_cdc_if.c，
以及出厂固件 F103_CAN_USB.hex 的反汇编）：

  * 每个 USB 包就是一条指令，接收缓冲先清零再拷贝，靠 NUL 结尾；
  * '+' 分段，每段最多 12 个字符；关键字用 strncmp 定长比较，长度含结尾 NUL；
  * 应答以 '\\n' 结尾。出厂固件 RPos 受理时不应答、到位后发 RPos Success!；
    开源固件受理时回 RPos Started!。

时间用假时钟推进，所以测试瞬间跑完。最后一项用 TCP 伺服模拟固件，让驱动走一遍真实的
pyserial 对象（真实时钟、真实收发）。
"""
import contextlib
import io
import math
import os
import re
import shutil
import socket
import struct
import sys
import tempfile
import threading
import time
import types
import unittest
from decimal import Decimal
from unittest import mock

import jh_foc42v3 as jh
from jh_foc42v3 import (
    FIRMWARE_DEFAULT_PROFILE, MODE_ANGLE, MODE_IDLE, MODE_POS, MODE_SPEED,
    GimbalError, GimbalStepper, JhFoc42V3, JhFocError, JhFocLimit, JhFocPortError,
    JhFocProtecting, JhFocTimeout)

try:
    import serial as _pyserial
    _HAVE_PYSERIAL = True
except ImportError:      # 没有 pyserial 时只跳过集成测试
    _pyserial = None
    _HAVE_PYSERIAL = False

MOVE_TIME_5DEG = 2.0 * math.sqrt(5.0 / (FIRMWARE_DEFAULT_PROFILE[1] * 6.0))   # 5 度三角曲线 ≈ 91 ms


# --------------------------------------------------------------------------- 假时钟
class FakeClock:
    """sleep()/advance() 推进时间，每 0.5 ms 触发一次钩子（相当于定时中断一直在跑）。"""

    STEP = 0.0005
    LIMIT = 3600.0          # 模拟时间超过 1 小时说明测试里的循环跑飞了

    def __init__(self, t=0.0):
        self.t = float(t)
        self.sleeps = []
        self._hooks = []

    def __call__(self):
        return self.t

    def hook(self, fn):
        self._hooks.append(fn)

    def advance(self, seconds):
        if seconds <= 0:
            return
        end = self.t + float(seconds)
        if end <= self.t:
            end = self.t + self.STEP
        while self.t < end - 1e-12:
            self.t = min(self.t + self.STEP, end)
            if self.t > self.LIMIT:
                raise RuntimeError("fake clock runaway")
            for fn in self._hooks:
                fn()

    def sleep(self, seconds):
        self.sleeps.append(float(seconds))
        self.advance(seconds)


# --------------------------------------------------------------------------- 模拟固件
def cstrncmp(s: bytes, lit: bytes, n: int) -> bool:
    """C 语言 strncmp(s, lit, n) == 0，lit 是带结尾 NUL 的字符串字面量。"""
    a = s + b"\0" * (n + 1)
    b = lit + b"\0" * (n + 1)
    for i in range(n):
        if a[i] != b[i]:
            return False
        if a[i] == 0:
            return True
    return True


_ATOF = re.compile(rb"\s*[+-]?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?")


def atof(s: bytes) -> float:
    m = _ATOF.match(s)
    return float(m.group()) if m else 0.0


def f32(x: float) -> float:
    return struct.unpack("<f", struct.pack("<f", x))[0]


class FakeSerial:
    """模拟驱动器：对主机而言它是 pyserial 的 Serial，内部按固件逻辑处理每条指令。"""

    def __init__(self, clock: FakeClock, variant: str = "factory", encoder: bool = True):
        assert variant in ("factory", "opensrc")
        self.clock = clock
        self.variant = variant
        self.encoder_ok = encoder
        self.timeout = 0
        self.port = "FAKE"
        self.tx = bytearray()
        self.writes = []                  # 主机发来的每个 USB 包（原始字节）
        self.sent_at = []                 # 每个 USB 包到达的模拟时刻
        self.closed = False

        # 驱动器状态
        self.mode = MODE_IDLE
        self.drive_current = 0.0
        self.max_current = 2.0
        self.profile = list(FIRMWARE_DEFAULT_PROFILE)
        self.pos = 0.0                    # 电机端多圈位置，度
        self.target = 0.0
        self.pending = None               # 'RPos' / 'APos'：到位后要通知的运动
        self.limit_pos = False            # 正方向限位
        self.limit_neg = False            # 反方向限位
        self.temperature = 33.3
        self.voltage = 24.0
        self.iq = 0.0
        self.enc = 1234
        self.rpos_count = 0

        self._move = None
        self._speed = 0.0                 # 度/秒

        # 故障注入
        self.stall = False                # 电机堵转：目标照加，位置不动
        self.drop_plan = {}               # {查询关键字: 还要丢几次应答}
        self.on_rpos = {}                 # {第几条 RPos: 回调(fake)}，处理该条指令之前调用
        self.silent = False               # 完全不应答
        clock.hook(self._tick)

    # -- pyserial 接口 -------------------------------------------------------
    def write(self, data):
        data = bytes(data)
        if len(self.writes) > 200000:
            raise RuntimeError("simulated device got too many commands: busy loop in the driver?")
        self._tick()
        self.writes.append(data)
        self.sent_at.append(self.clock())
        if not self.silent:
            self._process(data)
        return len(data)

    def read(self, n=1):
        self._tick()
        if self.tx:
            out = bytes(self.tx[:n])
            del self.tx[:n]
            return out
        if self.timeout and self.timeout > 0:
            end = self.clock.t + self.timeout          # 阻塞等数据，最多等到超时
            while self.clock.t < end - 1e-12 and not self.tx:
                self.clock.advance(min(FakeClock.STEP, end - self.clock.t))
            if self.tx:
                out = bytes(self.tx[:n])
                del self.tx[:n]
                return out
        return b""

    @property
    def in_waiting(self):
        self._tick()
        return len(self.tx)

    def close(self):
        self.closed = True

    # -- 固件模型 -----------------------------------------------------------
    def _reply(self, text):
        self.tx += (text + "\n").encode("ascii")

    def _query(self, key, text):
        if self.drop_plan.get(key, 0) > 0:
            self.drop_plan[key] -= 1
            return
        self._reply(text)

    def _process(self, pkt: bytes):
        # CDC_Receive_FS: memset(my_usb_buf, 0, 64); memcpy(my_usb_buf, Buf, Len)
        s = pkt[:64] + b"\0" * 64
        # split_buf(s, message_rx[10][10], '+')
        flat = bytearray(100)
        i = j = num = 0
        while i < 64 and s[i] != 0:
            c = s[i]
            if c != 0x2B:
                flat[num * 10 + j] = c
                j += 1
                if j > 11:
                    break
            else:
                num += 1
                j = 0
                if num >= 10:
                    return
            i += 1
        f = [bytes(flat[k * 10:]).split(b"\0", 1)[0] for k in range(10)]

        if not cstrncmp(f[0], b"JH0", 3):
            return
        kw = f[1]
        # 关键字与比较长度同固件 connecting.c 的 usb_task()
        if cstrncmp(kw, b"Mode", 4):
            self._h_mode(f)
        elif cstrncmp(kw, b"SetCurr", 7):
            self.drive_current = atof(f[2])
            self.max_current = min(abs(self.drive_current), 3.0)
            self._reply("SetCurrent Success!")
        elif cstrncmp(kw, b"Speed", 7):
            self._reply("SetSpeed Success!" if self.mode == MODE_SPEED else "Mode Error!")
        elif cstrncmp(kw, b"SAcc", 4):
            self._reply("SetSAcc Success!" if self.mode == MODE_SPEED else "Mode Error!")
        elif cstrncmp(kw, b"Posinit", 7):
            self._h_posinit(f)
        elif cstrncmp(kw, b"RPos", 4):
            self._h_rpos(f)
        elif cstrncmp(kw, b"APos", 4):
            self._reply("Mode Error!" if self.mode != MODE_POS else "APos Started!")
        elif cstrncmp(kw, b"PZero", 5):
            self._reply("Mode Error!" if self.mode != MODE_POS else "PZero Success!")
        elif cstrncmp(kw, b"Reset", 5) or cstrncmp(kw, b"Angle", 5) or cstrncmp(kw, b"AZero", 5) \
                or cstrncmp(kw, b"Adjust", 6):
            pass
        elif cstrncmp(kw, b"STOP", 4):
            self._move = None
            self._speed = 0.0
            self.pending = None
            self.target = self.pos
            self._reply("STOP Success!")
        elif cstrncmp(kw, b"RESETMCU", 8):
            self.reboot()
        elif cstrncmp(kw, b"PIDfactor", 9) or cstrncmp(kw, b"RSTDir", 6) \
                or cstrncmp(kw, b"ConfigSTS", 9) or cstrncmp(kw, b"ConfigSTP", 9) \
                or cstrncmp(kw, b"ConfigWK", 8) or cstrncmp(kw, b"Saveparam", 9):
            self._reply("Saveparam Success!")
        elif cstrncmp(kw, b"Gmode", 6):
            self._query("Gmode", "mode%d" % self.mode)
        elif cstrncmp(kw, b"Gspeed", 6):
            self._query("Gspeed", "speed%.3f" % (self._speed / 6.0))
        elif cstrncmp(kw, b"Gpos", 4):
            self._query("Gpos", "pos%.3f" % self.pos)
        elif cstrncmp(kw, b"Gtemp", 5):
            self._query("Gtemp", "temp%.3f" % self.temperature)
        elif cstrncmp(kw, b"Gangle", 6):
            self._query("Gangle", "angle%.3f" % (((self.pos + 180.0) % 360.0) - 180.0))
        elif cstrncmp(kw, b"Gvol", 4):
            self._query("Gvol", "vol%.3f" % self.voltage)
        elif cstrncmp(kw, b"Gtorque", 7):
            self._query("Gtorque", "torque%.3f" % self.iq)
        elif cstrncmp(kw, b"StartRD", 7) or cstrncmp(kw, b"StopRD", 6):
            pass
        elif cstrncmp(kw, b"Gencoder", 8):
            self._query("Gencoder", "encoder%d" % self.enc)
        elif cstrncmp(kw, b"Gcanid", 6):
            self._query("Gcanid", "0200")
        elif cstrncmp(kw, b"GcanBR", 6):
            self._query("GcanBR", "Can Rate 500kbps")

    def _h_mode(self, f):
        sub = f[2]
        switchable = self.mode != 1 or self.drive_current == 0.0
        if cstrncmp(sub, b"IDLE", 4):
            self.mode = MODE_IDLE
            self._move = None
            self._speed = 0.0
            self.pending = None
            self.target = self.pos
            self._reply("SetMode Success!")
        elif cstrncmp(sub, b"Current", 7) and self.mode != 1:
            self._reply("SetMode Success!" if self._enter(1) else "NotFind encoder!")
        elif cstrncmp(sub, b"Speed", 5) and switchable:
            if not self.encoder_ok:
                self._reply("NotFind encoder!")
            elif self.mode == MODE_SPEED and self.variant == "factory":
                self._reply("SetMode Success!")          # 出厂固件：已是该模式则原样应答
            else:
                self._reply("SetMode Success!" if self._enter(MODE_SPEED) else "NotFind encoder!")
        elif cstrncmp(sub, b"Pos", 3) and switchable:
            if not self.encoder_ok:
                self._reply("NotFind encoder!")
            elif self.mode == MODE_POS:
                if self.variant == "factory":
                    self._reply("SetMode Success!")      # 出厂固件幂等；开源固件静默
            else:
                self._reply("SetMode Success!" if self._enter(MODE_POS) else "NotFind encoder!")
        elif cstrncmp(sub, b"Angle", 5) and switchable:
            self._reply("SetMode Success!" if self._enter(MODE_ANGLE) else "NotFind encoder!")

    def _enter(self, mode):
        self.mode = mode
        self.target = self.pos
        self._move = None
        self._speed = 0.0
        self.pending = None
        return True

    def _h_posinit(self, f):
        if self.mode != MODE_POS:
            self._reply("Mode Error!")
            return
        speed = min(abs(atof(f[2])), 3000.0)
        accel = min(abs(atof(f[3])), 200000.0)
        decel = min(abs(atof(f[4])), 10000.0)
        self.profile = [max(speed, 1.0), max(accel, 1.0), max(decel, 1.0)]
        self._reply("InitPos Success!")

    def _h_rpos(self, f):
        self.rpos_count += 1
        hook = self.on_rpos.get(self.rpos_count)
        if hook is not None:
            hook(self)
        if self.mode != MODE_POS:
            self._reply("Mode Error!")
            return
        value = f32(atof(f[2]))
        if (self.limit_pos and value > 0) or (self.limit_neg and value < 0):
            self._reply("Limit now!")
            return
        self.target = f32(self.target + value)
        self.pending = None
        if self.variant == "factory":
            self.pending = "RPos"          # 受理时不应答，到位后由“定时中断”发 RPos Success!
        else:
            self._reply("RPos Started!")
        self._start_move()

    # -- 运动模型：三角/梯形速度曲线 ------------------------------------------
    def _start_move(self):
        d = self.target - self.pos
        if abs(d) < 1e-9:
            self._move = None
            self._speed = 0.0
            self._finish_move()
            return
        if self.stall:
            self._move = None
            return
        v = self.profile[0] * 6.0
        a = self.profile[1] * 6.0
        t1 = v / a
        if abs(d) < v * v / a:
            t1, tc, vp = math.sqrt(abs(d) / a), 0.0, math.sqrt(abs(d) * a)
        else:
            tc, vp = (abs(d) - v * v / a) / v, v
        self._move = {"x0": self.pos, "d": d, "t0": self.clock(), "t1": t1, "tc": tc, "v": vp, "a": a}

    def _pos_at(self, dt):
        m = self._move
        if dt <= 0:
            return m["x0"], 0.0
        s = 1.0 if m["d"] > 0 else -1.0
        a, v, t1, tc = m["a"], m["v"], m["t1"], m["tc"]
        if dt >= 2 * t1 + tc:
            return m["x0"] + m["d"], 0.0
        if dt < t1:
            return m["x0"] + s * 0.5 * a * dt * dt, s * a * dt
        x1 = 0.5 * a * t1 * t1
        if dt < t1 + tc:
            return m["x0"] + s * (x1 + v * (dt - t1)), s * v
        u = dt - t1 - tc
        return m["x0"] + s * (x1 + v * tc + v * u - 0.5 * a * u * u), s * a * (t1 - u)

    def _tick(self):
        if self._move is None:
            return
        x, v = self._pos_at(self.clock() - self._move["t0"])
        self.pos, self._speed = x, v
        if abs(x - self._move["x0"] - self._move["d"]) < 1e-9:
            self._move = None
            self._finish_move()

    def _finish_move(self):
        if self.pending is None:
            return
        kind = self.pending
        self.pending = None
        self._reply("RPos Success!" if kind == "RPos" else "APos Success!")

    # -- 故障注入 -------------------------------------------------------------
    def reboot(self):
        """模拟驱动器重新上电：回到空闲模式，位置环目标复位，曲线参数恢复默认。"""
        self.mode = MODE_IDLE
        self.pending = None
        self._move = None
        self._speed = 0.0
        self.target = self.pos
        self.profile = list(FIRMWARE_DEFAULT_PROFILE)
        self.max_current = 2.0
        self.drive_current = 0.0

    def protect(self):
        """模拟过流/过温/欠压保护：固件切到空闲并发一次 Protecting!。"""
        self.mode = MODE_IDLE
        self.pending = None
        self._move = None
        self._speed = 0.0
        self.target = self.pos
        self._reply("Protecting!")


# --------------------------------------------------------------------------- 测试工具
def make(variant="factory", **stepper_kw):
    """返回 (clock, fake, dev, gimbal)。encoder=False 模拟没接编码器。"""
    clock = FakeClock()
    fs = FakeSerial(clock, variant=variant, encoder=stepper_kw.pop("encoder", True))
    dev = JhFoc42V3(fs, clock=clock, sleep=clock.sleep)
    g = GimbalStepper(dev, sleep=clock.sleep, **stepper_kw)
    return clock, fs, dev, g


def ready(**kw):
    """已经 setup() 好的系统。"""
    clock, fs, dev, g = make(**kw)
    g.setup()
    return clock, fs, dev, g


def rpos_cmds(fs):
    return [w.decode("ascii") for w in fs.writes if w.startswith(b"JH0+RPos+")]


def rpos_times(fs):
    return [t for w, t in zip(fs.writes, fs.sent_at) if w.startswith(b"JH0+RPos+")]


def all_cmds(fs):
    return [w.decode("ascii") for w in fs.writes]


class TestCase(unittest.TestCase):
    def assertAngle(self, value, expected, places=6):
        self.assertAlmostEqual(float(value), float(expected), places=places)


# --------------------------------------------------------------------------- 指令格式
class FrameTests(TestCase):
    def test_command_is_one_packet_without_terminator(self):
        _, fs, dev, _ = make()
        self.assertEqual(dev.get_mode(), MODE_IDLE)
        self.assertEqual(fs.writes, [b"JH0+Gmode"])          # 不带 \n / \r

    def test_why_no_terminator_firmware_cmp_includes_nul(self):
        # 固件用 strncmp(字段, "Gmode", 6) 比较：带了换行，第 6 个字节是 '\n' 而不是 NUL，指令不被识别
        _, fs, dev, _ = make()
        fs.write(b"JH0+Gmode\n")
        self.assertEqual(bytes(fs.tx), b"")
        fs.tx.clear()
        fs.write(b"JH0+Gmode")
        self.assertEqual(bytes(fs.tx), b"mode0\n")

    def test_step_frame_is_five_degrees_default(self):
        _, fs, _, g = ready()
        g.step()
        self.assertEqual(rpos_cmds(fs), ["JH0+RPos+5"])

    def test_step_frame_for_one_degree_gimbal(self):
        _, fs, _, g = ready(step_deg="1")
        g.step()
        self.assertEqual(rpos_cmds(fs), ["JH0+RPos+50"])

    def test_bad_fields_rejected_before_touching_port(self):
        _, fs, dev, _ = make()
        for bad in ("5\n", "5\r", "a+b", " 5", "5 ", "", "9" * 70):
            with self.assertRaises(JhFocError):
                dev.send("RPos", bad)
        self.assertEqual(fs.writes, [])

    def test_fmt_num(self):
        cases = {
            "5.0000": "5", Decimal("0.1") * 50: "5", 2.5: "2.5", "-0.3330": "-0.333",
            120.0: "120", "0.00001": "0", "-0.00001": "0", "100.0100": "100.01",
            "1e-5": "0", 123456.789: "123456.789", Decimal("7") / 2: "3.5",
        }
        for value, want in cases.items():
            self.assertEqual(jh.fmt_num(value), want, repr(value))

    def test_step_math(self):
        _, _, _, g = ready()
        self.assertEqual(g.motor_step_deg, Decimal("5"))
        self.assertEqual(g.gimbal_step_deg, Decimal("0.1"))
        _, _, _, g = make(gear_ratio="30", step_deg="0.05")
        self.assertEqual(g.motor_step_deg, Decimal("1.5"))
        _, _, _, g = make(direction=-1)
        self.assertEqual(g.motor_step_deg, Decimal("-5"))
        self.assertEqual(g.gimbal_step_deg, Decimal("-0.1"))

    def test_defaults_are_one_tenth_of_a_degree_every_tenth_of_a_second(self):
        _, _, _, g = make()
        self.assertEqual((g.period_s, g.step_deg, g.ratio), (0.1, Decimal("0.1"), Decimal("50")))

    def test_bad_config(self):
        for kw in ({"gear_ratio": 0}, {"step_deg": "-0.1"}, {"period_s": 0}, {"step_deg": "0.000001"}):
            with self.assertRaises(GimbalError):
                make(**kw)


# --------------------------------------------------------------------------- 协议层
class ProtocolTests(TestCase):
    def test_status_reads_everything(self):
        _, fs, dev, _ = make()
        fs.voltage = 23.5
        st = dev.status()
        self.assertEqual(st, {"mode": MODE_IDLE, "position": 0.0, "speed": 0.0, "angle": 0.0,
                              "torque": 0.0, "temperature": 33.3, "voltage": 23.5, "encoder": 1234})
        self.assertIn("JH0+Gencoder", all_cmds(fs))

    def test_set_mode_and_verify(self):
        _, fs, dev, _ = make()
        dev.set_mode(MODE_POS)
        self.assertEqual(fs.mode, MODE_POS)
        self.assertEqual(all_cmds(fs), ["JH0+Mode+Pos", "JH0+Gmode"])

    def test_set_mode_twice_factory_is_idempotent(self):
        _, fs, dev, _ = make(variant="factory")
        dev.set_mode(MODE_POS)
        dev.set_mode(MODE_POS)          # 出厂固件：原样应答
        self.assertEqual(all_cmds(fs).count("JH0+Mode+Pos"), 2)

    def test_set_mode_twice_opensrc_is_silent_but_verified(self):
        _, fs, dev, _ = make(variant="opensrc")
        dev.set_mode(MODE_POS)
        fs.writes.clear()
        dev.set_mode(MODE_POS)          # 开源固件：静默，靠 Gmode 核实
        self.assertEqual(all_cmds(fs), ["JH0+Mode+Pos", "JH0+Gmode"])

    def test_mode_error_raises_while_waiting(self):
        _, fs, dev, _ = make()
        dev.move_relative(5)            # 空闲模式下发运动指令
        with self.assertRaises(jh.JhFocModeError):
            dev.get_mode()
        self.assertEqual(fs.target, 0.0)

    def test_read_lines_returns_lines_without_raising(self):
        _, fs, dev, _ = make()
        fs.protect()                    # 异步的 Protecting!
        self.assertEqual(dev.read_lines(), ["Protecting!"])
        dev.move_relative(5)
        self.assertEqual(dev.read_lines(0.05), ["Mode Error!"])   # 错误行原样返回，由上层决定怎么办

    def test_limit_raises(self):
        _, fs, dev, _ = make()
        dev.set_mode(MODE_POS)
        fs.limit_pos = True
        dev.move_relative(5)
        with self.assertRaises(JhFocLimit):
            dev.get_mode()
        self.assertEqual(fs.target, 0.0)

    def test_protecting_raises(self):
        _, fs, dev, _ = make()
        fs.protect()
        with self.assertRaises(JhFocProtecting):
            dev.get_mode()

    def test_no_encoder(self):
        _, _, dev, _ = make(encoder=False)
        with self.assertRaises(jh.JhFocNoEncoder):
            dev.set_mode(MODE_POS)

    def test_timeout_when_device_silent(self):
        clock, fs, dev, _ = make()
        fs.silent = True
        with self.assertRaises(JhFocTimeout):
            dev.get_mode()
        self.assertEqual(all_cmds(fs), ["JH0+Gmode", "JH0+Gmode"])     # 查询幂等，重发一次
        self.assertAlmostEqual(clock.t, 1.0, places=2)                # 2 x 0.5 s 超时

    def test_dropped_reply_is_retried_for_queries(self):
        _, fs, dev, _ = make()
        fs.drop_plan["Gpos"] = 1
        self.assertEqual(dev.get_position(), 0.0)
        self.assertEqual(all_cmds(fs), ["JH0+Gpos", "JH0+Gpos"])
        fs.writes.clear()
        fs.drop_plan["Gpos"] = 1
        with self.assertRaises(JhFocTimeout):
            dev.get_position(retries=0)                                # 可以关掉重试
        self.assertEqual(all_cmds(fs), ["JH0+Gpos"])

    def test_lost_reply_of_setting_command_is_resent(self):
        # 真机：电机使能时固件偶尔丢应答。设置类指令是幂等的，重发一次就行
        class DropOnce(FakeSerial):
            def _reply(self, text):
                if text.startswith("InitPos") and not getattr(self, "_dropped", False):
                    self._dropped = True
                    return
                super()._reply(text)
        clock = FakeClock()
        fs = DropOnce(clock)
        dev = JhFoc42V3(fs, clock=clock, sleep=clock.sleep)
        dev.set_mode(MODE_POS)
        dev.set_position_profile(60, 200, 250)
        self.assertEqual(fs.profile, [60.0, 200.0, 250.0])
        self.assertEqual(all_cmds(fs).count("JH0+Posinit+60+200+250"), 2)

    def test_position_profile_and_current(self):
        _, fs, dev, _ = make()
        dev.set_mode(MODE_POS)
        dev.set_position_profile(60, 200, 250)
        dev.set_max_current(1.5)
        self.assertEqual(fs.profile, [60.0, 200.0, 250.0])
        self.assertEqual(fs.max_current, 1.5)
        self.assertIn("JH0+Posinit+60+200+250", all_cmds(fs))
        self.assertIn("JH0+SetCurr+1.5", all_cmds(fs))
        with self.assertRaises(JhFocError):
            dev.set_max_current(4.0)

    def test_profile_needs_position_mode(self):
        _, fs, dev, _ = make()
        with self.assertRaises(jh.JhFocModeError):
            dev.set_position_profile(60, 200, 200)

    def test_stop(self):
        _, fs, dev, _ = make()
        dev.stop()
        self.assertEqual(all_cmds(fs), ["JH0+STOP"])

    def test_raw_returns_error_lines_without_raising(self):
        _, fs, dev, _ = make()
        self.assertEqual(dev.raw("JH0+RPos+5"), ["Mode Error!"])
        self.assertEqual(dev.raw("JH0+Gencoder"), ["encoder1234"])
        with self.assertRaises(JhFocError):
            dev.raw("Gencoder")

    def test_commands_are_spaced_in_time(self):
        clock, fs, dev, _ = make()
        dev.set_mode(MODE_POS)
        self.assertFalse([s for s in clock.sleeps if s > 0])        # 每条都有应答，不需要额外间隔
        clock.sleeps.clear()
        dev.move_relative(5)                                        # 出厂固件受理时不应答
        dev.get_position()                                          # 紧接着的查询必须隔开 tx_gap_s
        self.assertAlmostEqual(clock.sleeps[0], dev.tx_gap_s, places=6)   # 固件主循环要先消费上一包


# --------------------------------------------------------------------------- 串口
class PortTests(TestCase):
    def test_resolve_port(self):
        orig = jh.find_ports
        try:
            jh.find_ports = lambda: [("COM9", False, "other"), ("COM7", True, "USB 串行设备")]
            self.assertEqual(jh.resolve_port("auto"), "COM7")
            self.assertEqual(jh.resolve_port("COM3"), "COM3")          # 指定了就原样用
            jh.find_ports = lambda: []
            with self.assertRaises(JhFocPortError):
                jh.resolve_port()
            jh.find_ports = lambda: [("COM7", True, ""), ("COM8", True, "")]
            with self.assertRaises(JhFocPortError):
                jh.resolve_port("auto")
        finally:
            jh.find_ports = orig

    def test_usb_identity(self):
        self.assertEqual((jh.USB_VID, jh.USB_PID), (0x0483, 0x5740))    # 固件 usbd_desc.c

    def test_default_port_is_the_fixed_alias(self):
        # 车上 udev 规则 70-tank-usb.rules 按 USB 设备号给这块板建的别名。Linux 上默认只用它，
        # 不回退到扫描出来的 /dev/ttyACMN（那是 chassisd 等节点同样的约定）；Windows 上才默认 auto
        self.assertEqual(jh.PORT_ALIAS, "/dev/ttyLIDARMOTOR")
        self.assertEqual(jh.DEFAULT_PORT, "auto" if sys.platform == "win32" else "/dev/ttyLIDARMOTOR")
        self.assertEqual(jh.resolve_port(jh.PORT_ALIAS), jh.PORT_ALIAS)   # 不扫描，原样用

    @unittest.skipIf(sys.platform == "win32", "Linux 的提示语")
    def test_not_found_hint_on_linux(self):
        with mock.patch.object(jh, "find_ports", lambda: [("COM9", False, "other")]):
            with self.assertRaises(JhFocPortError) as cm:
                jh.resolve_port("auto")
        self.assertNotIn("COM 口", str(cm.exception))
        self.assertIn("dialout", str(cm.exception))

    def test_open_error_is_translated_into_a_hint(self):
        missing = RuntimeError("could not open port 'COM9': FileNotFoundError(2, '系统找不到指定的文件。')")
        busy = RuntimeError("could not open port 'COM9': PermissionError(13, '拒绝访问。')")
        self.assertIn("不存在", jh._open_error_text("COM9", missing))
        self.assertIn("占用", jh._open_error_text("COM9", busy))
        self.assertIn("无法打开串口", jh._open_error_text("COM9", RuntimeError("boom")))

    def test_open_error_hints_on_linux(self):
        # pyserial 在 Linux 上的原文：could not open port <名字>: [Errno N] <原因>: '<名字>'
        missing = RuntimeError("could not open port /dev/ttyACM0: "
                               "[Errno 2] No such file or directory: '/dev/ttyACM0'")
        denied = RuntimeError("could not open port /dev/ttyACM0: "
                              "[Errno 13] Permission denied: '/dev/ttyACM0'")
        self.assertIn("不存在", jh._open_error_text("/dev/ttyACM0", missing))
        self.assertIn("dialout", jh._open_error_text("/dev/ttyACM0", denied))   # 不在 dialout 组
        # 默认别名没建出来：说明是驱动板没接或 udev 规则没装，并给出按设备号找的办法
        text = jh._open_error_text(jh.PORT_ALIAS, RuntimeError(
            "could not open port /dev/ttyLIDARMOTOR: [Errno 2] No such file or directory: "
            "'/dev/ttyLIDARMOTOR'"))
        self.assertIn("udev", text)
        self.assertIn("--port auto", text)

    def _fake_pyserial(self, outcomes):
        """装一个假的 pyserial：outcomes 依次是每次 serial_for_url 的结果（抛出的异常文本，或 'ok'）。"""
        class FakeSerialException(Exception):
            pass

        clock = FakeClock()
        good = FakeSerial(clock)
        calls = []

        def serial_for_url(name, **kw):
            calls.append(dict(kw, port=name))
            outcome = outcomes[min(len(calls), len(outcomes)) - 1]
            if outcome == "ok":
                return good
            raise FakeSerialException(str(outcome))
        module = types.SimpleNamespace(PARITY_NONE="N", SerialException=FakeSerialException,
                                       serial_for_url=serial_for_url)
        return module, calls, good, clock

    @contextlib.contextmanager
    def _with_fake_pyserial(self, module):
        saved = (jh.serial, jh.list_ports, jh.OPEN_RETRY_DELAY)
        jh.serial, jh.list_ports = module, []
        jh.OPEN_RETRY_DELAY = 0                      # 重试之间不真的睡
        try:
            yield
        finally:
            jh.serial, jh.list_ports, jh.OPEN_RETRY_DELAY = saved

    TRANSIENT = ("Cannot configure port, something went wrong. Original message: "
                 "PermissionError(13, '连到系统上的设备没有发挥作用。', None, 31)")

    def test_open_retries_the_transient_configure_failure(self):
        # 真机实测：电机使能时打开串口，这一次配置约一半概率立刻失败，重试即可
        module, calls, good, clock = self._fake_pyserial([self.TRANSIENT, self.TRANSIENT, "ok"])
        with self._with_fake_pyserial(module):
            dev = JhFoc42V3.open("COM7", clock=clock, sleep=clock.sleep)
        self.assertEqual(len(calls), 3)                                 # 失败两次，第三次成功
        self.assertEqual(calls[0]["timeout"], 0.002)                    # 读超时在打开时一次定好
        self.assertEqual(good.timeout, 0.002)
        self.assertEqual(dev.get_mode(), MODE_IDLE)                     # 打开之后读超时不再变

    def test_open_gives_up_after_attempts_and_says_so(self):
        module, calls, _, clock = self._fake_pyserial([self.TRANSIENT])
        with self._with_fake_pyserial(module), self.assertRaises(jh.JhFocLinkError) as cm:
            JhFoc42V3.open("COM7", attempts=4, clock=clock)
        self.assertEqual(len(calls), 4)
        self.assertIn("连续 4 次都配置失败", str(cm.exception))

    def test_open_does_not_retry_missing_or_busy_port(self):
        for text, hint in (("could not open port 'COM9': FileNotFoundError(2, '系统找不到对应的文件。')", "不存在"),
                           ("could not open port 'COM9': PermissionError(13, '拒绝访问。', None, 5)", "占用")):
            module, calls, _, clock = self._fake_pyserial([text])
            with self._with_fake_pyserial(module), self.assertRaises(jh.JhFocLinkError) as cm:
                JhFoc42V3.open("COM9", clock=clock)
            self.assertEqual(len(calls), 1, text)                       # 不值得重试
            self.assertIn(hint, str(cm.exception))

    def test_read_timeout_is_set_once_and_never_touched_again(self):
        # 真机实测：这块板在电机使能时，约 40% 的“重新配置串口”会失败（个别卡 30 秒）。
        # 所以读超时只在打开时设一次，之后不管等多久都靠循环读。
        class Counting(FakeSerial):
            def __init__(self, *args, **kwargs):
                self._timeout = None
                self.timeout_sets = 0
                super().__init__(*args, **kwargs)

            @property
            def timeout(self):
                return self._timeout

            @timeout.setter
            def timeout(self, value):
                self.timeout_sets += 1
                self._timeout = value

        clock = FakeClock()
        fs = Counting(clock)
        dev = JhFoc42V3(fs, clock=clock, sleep=clock.sleep)
        self.assertEqual((fs.timeout_sets, fs.timeout), (2, dev.poll_s))   # 0（模拟器初值）-> poll_s
        g = GimbalStepper(dev, sleep=clock.sleep, period_s=0.01)
        g.setup()
        dev.status()
        g.run(count=30)
        g.settled_position()
        t0 = clock.t
        fs.silent = True                                   # 逼出各种长度的超时等待
        self.assertEqual(dev.raw("JH0+Gpos", listen_s=0.137), [])
        with self.assertRaises(JhFocTimeout):
            dev.get_mode()
        self.assertAlmostEqual(clock.t - t0, 0.137 + 1.0, delta=0.02)    # 该等多久还是等多久
        self.assertEqual(fs.timeout_sets, 2)

    @unittest.skipUnless(_HAVE_PYSERIAL, "需要 pyserial")
    def test_opening_a_missing_port_raises_link_error(self):
        with self.assertRaises(jh.JhFocLinkError) as cm:
            JhFoc42V3.open("COM_JH_FOC_TEST_NO_SUCH_PORT")
        self.assertIn("不存在", str(cm.exception))

    @unittest.skipIf(sys.platform == "win32", "Windows 上默认才是 auto 扫描")
    def test_open_defaults_to_the_fixed_alias(self):
        # 当库用：不传 port 打开的也是 /dev/ttyLIDARMOTOR，和命令行一致。
        # 假的 list_ports 是 []：一旦去按设备号扫描就会出错，所以这里同时证明没有回退
        module, calls, _, clock = self._fake_pyserial(["ok"])
        with self._with_fake_pyserial(module):
            JhFoc42V3.open(clock=clock, sleep=clock.sleep)
        self.assertEqual(calls[0]["port"], "/dev/ttyLIDARMOTOR")


# --------------------------------------------------------------------------- 云台步进
class StepperTests(TestCase):
    def test_setup_sequence(self):
        _, fs, _, g = make()
        start = g.setup()
        cmds = all_cmds(fs)
        self.assertEqual(start, 0.0)
        self.assertEqual(cmds[0], "JH0+Gmode")
        self.assertEqual(cmds[1], "JH0+Mode+Pos")                # 上电是空闲模式：直接进位置环
        self.assertEqual(cmds[2], "JH0+Gmode")
        self.assertIn("JH0+Posinit+120+400+400", cmds)          # 固件默认曲线，显式下发保证确定
        self.assertEqual(cmds[-1], "JH0+Gpos")
        self.assertEqual(fs.mode, MODE_POS)

    def test_setup_reenters_position_mode_from_any_state(self):
        _, fs, _, g = make()
        fs.mode = MODE_SPEED                                  # 上次被别的程序留在了速度模式
        g.setup()
        self.assertIn("JH0+Mode+Pos", all_cmds(fs))
        self.assertEqual(fs.mode, MODE_POS)

    def test_setup_without_profile(self):
        _, fs, _, g = make(profile=None, max_current=1.2)
        g.setup()
        cmds = all_cmds(fs)
        self.assertFalse([c for c in cmds if c.startswith("JH0+Posinit")])
        self.assertIn("JH0+SetCurr+1.2", cmds)

    def test_step_before_setup_is_refused(self):
        _, _, _, g = make()
        with self.assertRaises(GimbalError):
            g.step()

    def test_run_default_five_steps(self):
        clock, fs, dev, g = make()
        seen = []
        s = g.run(count=5, on_step=lambda i, c: seen.append((i, c)))
        self.assertEqual(rpos_cmds(fs), ["JH0+RPos+5"] * 5)
        self.assertEqual(seen, [(i, "JH0+RPos+5") for i in range(1, 6)])
        times = rpos_times(fs)
        base = times[0]
        for k, t in enumerate(times):
            self.assertAlmostEqual(t - base, k * 0.1, places=6)   # 0.1 s 一条，不漂移
        self.assertEqual((s["sent"], g.sent), (5, 5))
        self.assertEqual(g.gimbal_total_deg, Decimal("0.5"))
        clock.advance(0.5)                                      # 最后一步走完
        self.assertAlmostEqual(fs.pos, 25.0, places=3)          # 电机 5 x 5 度
        self.assertAngle(g.gimbal_moved_deg(fs.pos), 0.5)
        # 纯发指令：整个运行过程中不回读位置（只有 setup 时读的那一次）
        self.assertEqual(all_cmds(fs).count("JH0+Gpos"), 1)

    def test_default_full_turn_is_3600_commands(self):
        # 默认参数（0.1° / 0.1 s）转一圈：3600 条 JH0+RPos+5，用时 359.9 s，电机端正好 50 圈
        clock, fs, _, g = make()
        g.setup()
        s = g.run(count=3600)
        times = rpos_times(fs)
        self.assertEqual(len(times), 3600)
        self.assertEqual(set(rpos_cmds(fs)), {"JH0+RPos+5"})
        self.assertAlmostEqual(times[-1] - times[0], 359.9, places=6)
        self.assertEqual(s["gimbal_total_deg"], Decimal("360.0"))
        pos, still = g.settled_position()
        self.assertTrue(still)
        self.assertAlmostEqual(pos, 18000.0, places=2)
        self.assertAngle(g.gimbal_moved_deg(pos), 360)

    def test_full_turn_one_degree_every_tenth_of_a_second(self):
        # 曲线给得足够快，让模拟器能在一个周期内走完一步（真机上用不用这个曲线是另一回事）
        clock, fs, _, g = make(step_deg="1", period_s=0.1, profile=(300, 4000, 4000))
        g.setup()
        g_start = clock.t
        s = g.run(count=360)
        times = rpos_times(fs)
        self.assertEqual(len(times), 360)
        self.assertEqual(set(rpos_cmds(fs)), {"JH0+RPos+50"})
        base = times[0]
        self.assertAlmostEqual(base - g_start, 0.0, places=6)   # setup 一完成就开始发
        self.assertAlmostEqual(times[-1] - base, 35.9, places=6)
        for k in range(1, 360):
            self.assertAlmostEqual(times[k] - times[k - 1], 0.1, places=6)
        self.assertEqual(s["gimbal_total_deg"], Decimal("360"))
        pos, still = g.settled_position()
        self.assertTrue(still)
        self.assertAlmostEqual(pos, 18000.0, places=2)          # 电机端正好 50 圈
        self.assertAngle(g.gimbal_moved_deg(pos), 360)

    def test_commands_overlap_when_motor_is_slower_than_period(self):
        # 单步 91 ms 比周期 50 ms 长：指令照发，固件按累计目标走，最终角度不变
        clock, fs, _, g = make(period_s=0.05)
        g.setup()
        g.run(count=40)
        self.assertEqual(len(rpos_cmds(fs)), 40)
        self.assertAlmostEqual(fs.target, 200.0, places=6)
        pos, still = g.settled_position()
        self.assertTrue(still)
        self.assertAlmostEqual(pos, 200.0, places=2)            # 停稳后到位
        self.assertAngle(g.gimbal_moved_deg(pos), 4.0)

    def test_stalled_motor_does_not_stop_the_commands(self):
        # 纯发指令：电机堵转也照发（固件会自己报 Protecting! / 限位，那才停）
        _, fs, _, g = ready()
        fs.stall = True
        g.run(count=5)
        self.assertEqual(len(rpos_cmds(fs)), 5)
        self.assertAlmostEqual(fs.target, 25.0, places=6)
        self.assertEqual(g.settled_position(max_wait_s=0.5), (0.0, True))

    def test_direction_negative(self):
        _, fs, _, g = ready(direction=-1)
        g.run(count=4)
        self.assertEqual(rpos_cmds(fs), ["JH0+RPos+-5"] * 4)
        self.assertAlmostEqual(fs.target, -20.0, places=6)

    def test_other_ratio_and_step(self):
        _, fs, _, g = ready(gear_ratio=30, step_deg="0.05")
        g.run(count=2)
        self.assertEqual(rpos_cmds(fs), ["JH0+RPos+1.5"] * 2)
        self.assertEqual(g.gimbal_total_deg, Decimal("0.1"))

    def test_explicit_angle_and_zero_rejected(self):
        _, fs, _, g = ready()
        self.assertEqual(g.step("0.05"), "JH0+RPos+2.5")
        with self.assertRaises(GimbalError):
            g.step(0)

    def test_stop_fn_ends_run(self):
        _, fs, _, g = make()
        calls = []

        def stop_fn():
            calls.append(1)
            return len(calls) >= 3
        g.run(stop_fn=stop_fn)
        self.assertEqual(len(rpos_cmds(fs)), 2)

    def test_arrival_notifications_are_collected(self):
        clock, fs, _, g = ready()
        g.run(count=3)
        clock.advance(0.5)                                       # 最后一步走完
        # 固件到位后主动发的通知，顺手读走
        self.assertEqual(list(g.replies) + g.poll(), ["RPos Success!"] * 3)

    def test_mode_error_mid_run_reenters_position_mode_and_continues(self):
        clock, fs, _, g = ready()
        fs.on_rpos[3] = lambda fake: setattr(fake, "mode", MODE_IDLE)   # 第 3 条被拒：不在位置模式
        logs = []
        g.log = logs.append
        g.run(count=5)
        clock.advance(0.5)                                       # 让最后一步走完
        self.assertEqual(g.sent, 5)                              # 照发 5 条，不中断
        self.assertEqual(fs.mode, MODE_POS)
        self.assertAlmostEqual(fs.pos, 20.0, places=3)           # 被拒的那条没有补（纯发指令）
        self.assertIn("驱动器不在位置模式，已重新进入位置环", logs)

    def test_repeated_mode_error_gives_up(self):
        def to_idle(fake):
            fake.mode = MODE_IDLE
        _, fs, _, g = ready()
        for i in range(1, 30):
            fs.on_rpos[i] = to_idle                              # 每一条都被拒
        with self.assertRaises(jh.JhFocModeError):
            g.run(count=50)
        self.assertLessEqual(g.sent, GimbalStepper.MAX_REENTERS + 2)

    def test_limit_mid_run_stops(self):
        _, fs, _, g = ready()
        fs.on_rpos[3] = lambda fake: setattr(fake, "limit_pos", True)
        with self.assertRaises(JhFocLimit):
            g.run(count=10)
        self.assertEqual(len(rpos_cmds(fs)), 3)                 # 第 3 条被限位拒掉，后面不再发

    def test_protecting_mid_run_stops(self):
        _, fs, _, g = ready()
        fs.on_rpos[3] = lambda fake: fake.protect()
        with self.assertRaises(JhFocProtecting):
            g.run(count=10)
        self.assertEqual(len(rpos_cmds(fs)), 3)

    def test_settled_position_waits_for_standstill(self):
        clock, fs, _, g = ready(period_s=0.02)
        g.run(count=3)                                          # 最后一条发出时电机还在走
        t0 = clock.t
        pos, still = g.settled_position()
        self.assertTrue(still)
        self.assertAlmostEqual(pos, 15.0, places=3)
        self.assertLess(clock.t - t0, 1.0)
        self.assertEqual(g.settled_position(), (15.0, True))    # 已经停稳：很快返回

    def test_settled_position_gives_up_after_max_wait(self):
        # 曲线给得很慢（5 rpm）：一步要走 0.58 s，等 0.3 s 等不到停稳，就返回最后一次读数
        clock, fs, _, g = ready(profile=(5, 10, 10))
        g.step()
        t0 = clock.t
        pos, still = g.settled_position(max_wait_s=0.3)
        self.assertFalse(still)
        self.assertGreaterEqual(clock.t - t0, 0.3)
        self.assertTrue(0.0 < pos < 5.0)


# --------------------------------------------------------------------------- 真 pyserial 集成
class RealClock:
    """给 FakeSerial 用的真实时钟。"""

    t = 0.0

    def __call__(self):
        return time.monotonic()

    def hook(self, fn):
        pass


class DeviceServer(threading.Thread):
    """用 TCP 伺服一个模拟驱动器；驱动那一端是货真价实的 pyserial 对象（socket://）。

    每个 TCP 段当成一个 USB 包交给固件模型，固件模型的应答原样发回去。
    """

    def __init__(self, fs):
        super().__init__(daemon=True)
        self.fs = fs
        self.done = threading.Event()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.listen(1)
        self.port = self.sock.getsockname()[1]

    def run(self):
        self.sock.settimeout(5.0)
        try:
            conn, _ = self.sock.accept()
        except OSError:
            return
        conn.settimeout(0.001)
        fs = self.fs
        try:
            while not self.done.is_set():
                try:
                    data = conn.recv(4096)
                    if not data:
                        break
                    fs.writes.append(bytes(data))
                    fs.sent_at.append(fs.clock())
                    fs._process(bytes(data))
                except socket.timeout:
                    pass
                fs._tick()                      # 相当于定时中断：每约 1 ms 一次
                if fs.tx:
                    conn.sendall(bytes(fs.tx))
                    del fs.tx[:]
        except OSError:
            pass
        finally:
            conn.close()
            self.sock.close()

    def stop(self):
        self.done.set()
        self.join(2.0)


@unittest.skipUnless(_HAVE_PYSERIAL, "需要 pyserial")
class PyserialIntegrationTests(TestCase):
    def test_commands_go_through_a_real_pyserial_port(self):
        fs = FakeSerial(RealClock())
        server = DeviceServer(fs)
        server.start()
        ser = _pyserial.serial_for_url("socket://127.0.0.1:%d" % server.port, timeout=0.002, write_timeout=1.0)
        dev = JhFoc42V3(ser)                    # 真实时钟、真实 sleep、真实 pyserial 收发路径
        g = GimbalStepper(dev, period_s=0.05)
        try:
            g.setup()
            g.run(count=20)
            pos, still = g.settled_position()
        finally:
            dev.close()
            server.stop()
        times = [t for w, t in zip(fs.writes, fs.sent_at) if w.startswith(b"JH0+RPos+")]
        self.assertEqual(len(times), 20)
        # 真实时钟下的节拍只做粗略检查（Windows 的 sleep 精度约 16 ms，伺服线程也有调度抖动）；
        # 精确的节拍由假时钟测试覆盖
        gaps = [b - a for a, b in zip(times, times[1:])]
        self.assertTrue(all(0.02 < g < 0.15 for g in gaps), ["%.3f" % g for g in gaps])
        self.assertAlmostEqual((times[-1] - times[0]) / 19.0, 0.05, delta=0.012)
        self.assertTrue(still)
        self.assertAlmostEqual(pos, 100.0, places=2)
        self.assertLess(abs(float(g.gimbal_moved_deg(pos)) - 2.0), 1e-6)


# --------------------------------------------------------------------------- 命令行
class CliTests(TestCase):
    def run_cli(self, argv, variant="factory", prepare=None):
        """用模拟驱动器替换 JhFoc42V3.open，跑一遍命令行。返回 (退出码, 标准输出, 标准错误)。"""
        clock = FakeClock()
        fs = FakeSerial(clock, variant=variant)
        self.fs = fs
        saved = jh.JhFoc42V3.__dict__["open"]

        def fake_open(port="auto", baudrate=115200, **kw):
            self.opened_port = port                   # 命令行实际拿来打开的串口名
            if prepare is not None:
                prepare(fs)
            return JhFoc42V3(fs, clock=clock, sleep=clock.sleep, **kw)
        jh.JhFoc42V3.open = fake_open
        out, err = io.StringIO(), io.StringIO()
        try:
            with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
                code = jh.main(argv)
        finally:
            jh.JhFoc42V3.open = saved
        return code, out.getvalue(), err.getvalue()

    def test_dry_run(self):
        code, out, err = self.run_cli(["--dry-run", "--count", "2"])
        self.assertEqual(code, 0)
        self.assertIn("JH0+RPos+5", out)
        self.assertIn("JH0+Mode+Pos", out)
        self.assertIn("JH0+Posinit+120+400+400", out)
        self.assertNotIn("%", out)

    def test_dry_run_full_turn(self):
        code, out, err = self.run_cli(["--dry-run", "--step", "1", "--period", "0.1", "--count", "1"])
        self.assertEqual(code, 0)
        self.assertIn("云台 1° x 减速比 50 = 电机 50°", out)
        self.assertIn("JH0+RPos+50", out)

    def test_dry_run_needs_no_port(self):
        saved = jh.JhFoc42V3.__dict__["open"]
        try:
            jh.JhFoc42V3.open = None          # dry-run 绝不能去开串口
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                code = jh.main(["--dry-run", "--count", "1"])
        finally:
            jh.JhFoc42V3.open = saved
        self.assertEqual(code, 0)

    def test_run_count(self):
        code, out, err = self.run_cli(["--count", "3"])
        self.assertEqual((code, err), (0, ""))
        self.assertEqual(rpos_cmds(self.fs), ["JH0+RPos+5"] * 3)
        self.assertIn("发送 3 条", out)
        self.assertIn("云台实际转了 +0.3000°", out)             # 结束时读一次实际位置
        self.assertEqual(self.fs.closed, True)

    def test_run_full_turn_progress_once_a_second(self):
        code, out, err = self.run_cli(["--step", "1", "--period", "0.1", "--count", "360",
                                       "--max-speed", "300", "--accel", "4000", "--decel", "4000"])
        self.assertEqual((code, err), (0, ""))
        self.assertEqual(len(rpos_cmds(self.fs)), 360)
        progress = [line for line in out.splitlines() if line.startswith("#")]
        self.assertEqual(len(progress), 36)                   # 10 条/秒 -> 每秒一行
        self.assertIn("云台指令累计 +360.0000°", out)
        self.assertIn("云台实际转了 +360.0000°", out)

    def test_run_quiet_and_verbose(self):
        code, out, err = self.run_cli(["--count", "3", "--quiet"])
        self.assertEqual(code, 0)
        self.assertNotIn("#", out)
        code, out, err = self.run_cli(["--count", "1", "--verbose"])
        self.assertRegex(out, r"\[\s*\d+\.\d{3}s\] \[TX\] JH0\+RPos\+5\n")
        self.assertIn("[RX] RPos Success!", out)

    def test_run_until_keyboard_interrupt(self):
        code, out, err = self.run_cli(
            [], prepare=lambda fs: fs.on_rpos.__setitem__(
                3, lambda fake: (_ for _ in ()).throw(KeyboardInterrupt())))
        self.assertEqual((code, err), (0, ""))
        self.assertIn("Ctrl+C", out)
        self.assertIn("共发送 2 条", out)

    def test_run_idle_on_exit(self):
        code, out, err = self.run_cli(["--count", "1", "--idle-on-exit"])
        self.assertEqual(code, 0)
        self.assertEqual(self.fs.writes[-1], b"JH0+Mode+IDLE")
        self.assertEqual(self.fs.mode, MODE_IDLE)

    def test_run_holds_position_on_exit_by_default(self):
        code, out, err = self.run_cli(["--count", "1"])
        self.assertEqual(code, 0)
        self.assertEqual(self.fs.mode, MODE_POS)

    def test_limit_reports_error(self):
        code, out, err = self.run_cli(["--count", "5"], prepare=lambda fs: setattr(fs, "limit_pos", True))
        self.assertEqual(code, 2)
        self.assertIn("Limit now!", err)
        self.assertEqual(len(rpos_cmds(self.fs)), 1)

    def test_status_is_read_only(self):
        code, out, err = self.run_cli(["status"])
        self.assertEqual(code, 0)
        self.assertIn("mode0", out)
        self.assertIn("24.00 V", out)
        self.assertEqual(self.fs.mode, MODE_IDLE)              # 没有改模式
        self.assertFalse([w for w in self.fs.writes if b"Mode" in w or b"RPos" in w])

    def test_subcommand_accepts_port_option(self):
        code, out, err = self.run_cli(["status", "--port", "COMX"])
        self.assertEqual((code, self.opened_port), (0, "COMX"))
        code, out, err = self.run_cli(["--port", "COMX", "status"])
        self.assertEqual((code, self.opened_port), (0, "COMX"))

    def test_default_port_is_the_alias(self):
        # 不写 --port：每个子命令打开的都是固定别名（这里是被替换的 open，不碰真的串口）
        for argv in (["status"], ["--count", "1"], ["stop"], ["idle"],
                     ["raw", "JH0+Gmode", "--listen", "0.05"]):
            code, out, err = self.run_cli(argv)
            self.assertEqual((code, err), (0, ""), argv)
            self.assertEqual(self.opened_port, jh.DEFAULT_PORT, argv)

    def test_alias_is_shown_with_its_device_node(self):
        base = tempfile.mkdtemp()
        try:
            node = os.path.join(base, "ttyACM0")
            open(node, "wb").close()
            alias = os.path.join(base, "ttyLIDARMOTOR")
            try:
                os.symlink(node, alias)
            except (OSError, NotImplementedError) as exc:      # Windows 没开开发者模式时建不了符号链接
                self.skipTest("系统不允许建符号链接: %s" % exc)
            use = lambda fs: setattr(fs, "port", alias)
            code, out, err = self.run_cli(["--count", "1"], prepare=use)
            self.assertEqual((code, err), (0, ""))
            self.assertIn("驱动器 : %s -> %s" % (alias, node), out)
            code, out, err = self.run_cli(["status"], prepare=use)
            self.assertIn("串口   : %s -> %s" % (alias, node), out)
        finally:
            shutil.rmtree(base, ignore_errors=True)

    def test_ports_shows_the_default_alias(self):
        base = tempfile.mkdtemp()
        try:
            present = os.path.join(base, "ttyLIDARMOTOR")
            open(present, "wb").close()
            absent = os.path.join(base, "no-such-alias")
            cases = ((present, "默认串口: " + present),
                     (absent, "默认串口: %s（不存在" % absent))
            for default, expected in cases:
                with mock.patch.object(jh, "DEFAULT_PORT", default), \
                        mock.patch.object(jh, "find_ports", lambda: [("COM9", False, "other")]):
                    code, out, err = self.run_cli(["ports"])
                self.assertEqual((code, err), (0, ""))
                self.assertIn(expected, out)
        finally:
            shutil.rmtree(base, ignore_errors=True)

    def test_stop_and_idle(self):
        code, out, err = self.run_cli(["stop"])
        self.assertEqual((code, all_cmds(self.fs)), (0, ["JH0+STOP"]))
        code, out, err = self.run_cli(["idle"])
        self.assertEqual(code, 0)

    def test_raw(self):
        code, out, err = self.run_cli(["raw", "JH0+Gencoder", "--listen", "0.05"])
        self.assertEqual((code, out.strip()), (0, "encoder1234"))
        code, out, err = self.run_cli(["raw", "Gencoder"])
        self.assertEqual(code, 2)

    def test_bad_args(self):
        for argv in (["--dry-run", "--count", "-3"], ["--dry-run", "--period", "0"]):
            with contextlib.redirect_stderr(io.StringIO()):
                code = jh.main(argv)
            self.assertEqual(code, 2)

    def test_help_and_version(self):
        for argv in (["--help"], ["--version"]):
            out = io.StringIO()
            with contextlib.redirect_stdout(out), self.assertRaises(SystemExit) as cm:
                jh.main(argv)
            self.assertEqual(cm.exception.code, 0)
            self.assertTrue(out.getvalue())

    def test_bad_option(self):
        err = io.StringIO()
        with contextlib.redirect_stderr(err), self.assertRaises(SystemExit) as cm:
            jh.main(["--no-such-option"])
        self.assertEqual(cm.exception.code, 2)

    def test_missing_device_reports_error(self):
        saved_find, saved_req = jh.find_ports, jh._require_pyserial
        jh.find_ports = lambda: []
        jh._require_pyserial = lambda: None            # 不依赖本机有没有装 pyserial
        try:
            err = io.StringIO()
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(err):
                code = jh.main(["status", "--port", "auto"])   # 显式 auto：默认的别名在这台机器上可能真的存在
        finally:
            jh.find_ports, jh._require_pyserial = saved_find, saved_req
        self.assertEqual(code, 2)
        self.assertIn("没有找到 JH_FOC 驱动器", err.getvalue())

    def test_missing_pyserial_reports_how_to_install(self):
        names = ("serial", "serial.tools", "serial.tools.list_ports")
        saved_modules = {name: sys.modules.get(name) for name in names}
        saved = (jh.serial, jh.list_ports)
        try:
            for name in names:
                sys.modules[name] = None               # 让 import serial 抛 ImportError
            jh.serial = jh.list_ports = None
            err = io.StringIO()
            with contextlib.redirect_stderr(err):
                code = jh.main(["status", "--port", "auto"])
        finally:
            jh.serial, jh.list_ports = saved
            for name, module in saved_modules.items():
                if module is None:
                    sys.modules.pop(name, None)
                else:
                    sys.modules[name] = module
        self.assertEqual(code, 2)
        self.assertIn("pip install pyserial", err.getvalue())


if __name__ == "__main__":
    unittest.main()
