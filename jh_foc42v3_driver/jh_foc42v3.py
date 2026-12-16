#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""JH_FOC_42V3 闭环步进驱动器 USB 串口驱动（电脑 / 上位机通用，仅依赖 pyserial）。

做的事很简单：进入位置环，然后按固定周期发位置环相对运动指令 JH0+RPos+<角度>。
只发指令，不等到位、不回读校验。

默认：云台经 MINIF11-50（50:1）与电机相连，每 0.1 秒发一条指令，每条指令云台转 0.1°（电机 5°）。

    python jh_foc42v3.py                                    # 自动找串口，每 0.1 秒一条 JH0+RPos+5，Ctrl+C 停
    python jh_foc42v3.py --count 3600                       # 转一圈（3600 条，6 分钟）
    python jh_foc42v3.py --period 1 --count 10              # 改成 1 秒一条，只发 10 条
    python jh_foc42v3.py --step 1 --count 360                # 每条 1°
    python jh_foc42v3.py status                             # 只读状态，不动电机
    python jh_foc42v3.py stop                               # 急停
    python jh_foc42v3.py idle                               # 释放电机
    python jh_foc42v3.py ports                              # 列出串口

作为库::

    from jh_foc42v3 import JhFoc42V3, GimbalStepper

    dev = JhFoc42V3.open()                         # 默认串口，同命令行
    gimbal = GimbalStepper(dev, gear_ratio=50, step_deg="0.1", period_s=0.1)
    gimbal.setup()
    gimbal.run(count=10)          # 也可以在自己的循环里调用 gimbal.step()
    dev.close()

串口：默认 /dev/ttyLIDARMOTOR——车上 udev 规则按 USB 设备号给这块板建的固定别名，
不随 /dev/ttyACMN 的编号变。Windows 上默认 auto（按设备号扫描）；--port 可显式指定。
"""
from __future__ import annotations

import argparse
import os
import re
import sys
import time
from collections import deque
from decimal import Decimal
from typing import Any, Callable, Deque, Dict, List, Optional, Sequence, Tuple, Union

__version__ = "2.0.0"

__all__ = [
    "JhFoc42V3", "GimbalStepper",
    "JhFocError", "JhFocLinkError", "JhFocPortError", "JhFocTimeout", "JhFocReplyError",
    "JhFocModeError", "JhFocLimit", "JhFocNoEncoder", "JhFocProtecting", "GimbalError", "GimbalConfigError",
    "MODE_IDLE", "MODE_CURRENT", "MODE_SPEED", "MODE_POS", "MODE_ANGLE",
    "find_ports", "resolve_port", "to_decimal", "fmt_num",
]

# --------------------------------------------------------------------------- 常量
# 驱动器 USB 描述符（固件 usbd_desc.c）：manufacturer="JHM"，product="JHM_42_FOC"
USB_VID = 0x0483          # STMicroelectronics
USB_PID = 0x5740          # STM32 虚拟串口

# 驱动器的固定别名：车上 /etc/udev/rules.d/70-tank-usb.rules 按 USB 设备号 0483:5740 建的
# SYMLINK（-> /dev/ttyACMN）。编号 N 随枚举顺序变，别名不变，所以默认只用别名、不回退到
# 按设备号扫描出来的节点；需要扫描时显式写 --port auto。
PORT_ALIAS = "/dev/ttyLIDARMOTOR"

_WIN = sys.platform == "win32"
DEFAULT_PORT = "auto" if _WIN else PORT_ALIAS     # --port 的默认值
# --port auto 没找到驱动器时，错误提示里按系统给的排查方向
_FOUND_HINT = ("Windows 是否已识别出 COM 口" if _WIN
               else "系统是否识别出了驱动器（ls /dev/ttyACM*），当前用户是否在 dialout 组里")

# 工作模式（串口 JH0+Gmode 返回 mode0..mode4）
MODE_IDLE, MODE_CURRENT, MODE_SPEED, MODE_POS, MODE_ANGLE = 0, 1, 2, 3, 4
MODE_NAMES = {
    MODE_IDLE: "IDLE",
    MODE_CURRENT: "Current",
    MODE_SPEED: "Speed",
    MODE_POS: "Pos",
    MODE_ANGLE: "Angle",
}

# 位置环曲线参数的固件上电默认值：最大速度 rpm、加速 rpm/s、减速 rpm/s
FIRMWARE_DEFAULT_PROFILE = (120.0, 400.0, 400.0)

# 固件接收缓冲 my_usb_buf[64]：一条指令必须装进一个 USB 包
MAX_CMD_BYTES = 60

# 两次位置读数相差不超过它（电机端，度）认为停稳。编码器分辨率 0.022 度/格
STILL_EPS_MOTOR = 0.03

Q4 = Decimal("0.0001")     # 指令角度的量化步长（度）
_EPS = 1e-6                # 剩余时间小于它就当作到点，避免浮点尾数造成的空转

_NUM = r"(-?(?:\d+\.?\d*|\.\d+))"
_QUERY_PATTERNS = {
    "Gmode": re.compile(r"mode(\d)\Z"),
    "Gspeed": re.compile(r"speed" + _NUM + r"\Z"),
    "Gpos": re.compile(r"pos" + _NUM + r"\Z"),
    "Gangle": re.compile(r"angle" + _NUM + r"\Z"),
    "Gtemp": re.compile(r"temp" + _NUM + r"\Z"),
    "Gvol": re.compile(r"vol" + _NUM + r"\Z"),
    "Gtorque": re.compile(r"torque" + _NUM + r"\Z"),
    "Gencoder": re.compile(r"encoder(-?\d+)\Z"),
}

_STRIP = "".join(chr(c) for c in range(0x21))     # 行首行尾的空白/控制字符


# --------------------------------------------------------------------------- 异常
class JhFocError(Exception):
    """驱动器 / 链路错误的基类。"""


class JhFocLinkError(JhFocError):
    """串口打不开、被占用、读写失败。"""


class JhFocPortError(JhFocLinkError):
    """找不到驱动器串口，或找到多个。"""


class JhFocTimeout(JhFocError):
    """指令已发出，但在规定时间内没有等到期望的应答。"""


class JhFocReplyError(JhFocError):
    """固件用错误行拒绝了指令。"""


class JhFocModeError(JhFocReplyError):
    """Mode Error!"""


class JhFocLimit(JhFocReplyError):
    """Limit now!"""


class JhFocNoEncoder(JhFocReplyError):
    """NotFind encoder!"""


class JhFocProtecting(JhFocError):
    """Protecting! 过流/过温/欠压保护，固件已切到空闲模式。"""


class GimbalError(JhFocError):
    """云台步进逻辑错误。"""


class GimbalConfigError(GimbalError, ValueError):
    """参数不合法。"""


# 固件的错误行 -> (异常类, 中文说明)
_ERROR_CLASSES = {
    "Mode Error!": (JhFocModeError, "驱动器不在该指令要求的工作模式"),
    "Limit now!": (JhFocLimit, "驱动器报限位/堵转，运动被截停"),
    "NotFind encoder!": (JhFocNoEncoder, "驱动器未检测到编码器"),
    "Protecting!": (JhFocProtecting, "驱动器保护（过流/过温/欠压），已切到空闲模式"),
    "PIDfactor Error!": (JhFocReplyError, "PID 调节因子超出 0.1~10"),
    "SetID error!": (JhFocReplyError, "CAN ID 超出 0000~07FF"),
    "SetcanBR error!": (JhFocReplyError, "CAN 波特率不认识"),
    "ResetDir Error!": (JhFocReplyError, "复位方向参数错误"),
    "ResetDir Erro!": (JhFocReplyError, "复位方向参数错误"),
    "Adjust False!": (JhFocReplyError, "编码器校准失败"),
}


# --------------------------------------------------------------------------- 工具
def to_decimal(value: Union[Decimal, int, float, str]) -> Decimal:
    """转成 Decimal；float 走 str()，避免 0.1*50 这类二进制误差。"""
    if isinstance(value, Decimal):
        return value
    if isinstance(value, (int, float, str)):
        return Decimal(str(value).strip())
    raise GimbalConfigError("无法把 %r 转成数字" % (value,))


def fmt_num(value: Union[Decimal, int, float, str], places: int = 4) -> str:
    """固件 atof 可解析的定点数：不带指数、不带多余的 0（Decimal('5.0000') -> '5'）。"""
    q = to_decimal(value).quantize(Decimal(1).scaleb(-places))
    if q.is_zero():
        return "0"
    text = format(q, "f")
    if "." in text:
        text = text.rstrip("0").rstrip(".")
    return text


def _signed(value: Optional[Union[Decimal, float, int]], places: int = 4) -> str:
    """控制台用的带符号定点格式，None 显示为占位符。"""
    if value is None:
        return "--"
    number = float(value)
    return "%+.*f" % (places, 0.0 if number == 0 else number)


def _tolerant_stdout() -> None:
    """输出里有控制台编不了的字符时用 ? 代替，不要因为打印而崩溃。"""
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(errors="replace")
        except Exception:
            pass


# pyserial 延迟导入：只用模拟器做单元测试时不需要安装
serial: Any = None
list_ports: Any = None


def _require_pyserial() -> None:
    global serial, list_ports
    if serial is None:
        try:
            import serial as _serial
            from serial.tools import list_ports as _list_ports
        except ImportError as exc:  # pragma: no cover - 取决于环境
            raise JhFocLinkError("缺少 pyserial，请先执行:  pip install pyserial") from exc
        serial, list_ports = _serial, _list_ports


def find_ports() -> List[Tuple[str, bool, str]]:
    """列出系统串口：[(端口名, 是否为本驱动器, 描述)]。"""
    _require_pyserial()
    out: List[Tuple[str, bool, str]] = []
    for p in sorted(list_ports.comports(), key=lambda x: x.device):
        is_jh = (p.vid == USB_VID and p.pid == USB_PID)
        out.append((p.device, is_jh, "%s" % (p.description or "",)))
    return out


def resolve_port(port: str = "auto") -> str:
    """'auto' 时按 USB VID:PID 找驱动器，否则原样返回。"""
    if port and port.lower() != "auto":
        return port
    ports = find_ports()
    hits = [name for name, is_jh, _ in ports if is_jh]
    if len(hits) == 1:
        return hits[0]
    listing = "".join("\n    %s  %s%s" % (n, d, "   <-- JH_FOC 驱动器" if j else "") for n, j, d in ports)
    if not hits:
        raise JhFocPortError(
            "没有找到 JH_FOC 驱动器（USB VID:PID=%04X:%04X）。请检查：Type-C 线是否为数据线、"
            "驱动板底部拨码开关是否拨到 USB 侧、%s。\n当前串口:%s"
            % (USB_VID, USB_PID, _FOUND_HINT, listing or "\n    (无)")
        )
    raise JhFocPortError("找到多个驱动器，请用 --port 指定:%s" % listing)


def _is_serial_exception(exc: Exception) -> bool:
    return serial is not None and isinstance(exc, serial.SerialException)


# 打开串口时的重试：真机实测这块驱动板在电机使能状态下，打开串口那一次配置约有一半概率
# 立刻失败（个别卡 30 秒），重试很快就能成功；电机不使能时不会失败
OPEN_ATTEMPTS = 10
OPEN_RETRY_DELAY = 0.3
_TRANSIENT_OPEN_MARKS = ("Cannot configure", "没有发挥作用", "not functioning", "ERROR_GEN_FAILURE")


def _is_transient_open_error(exc: Exception) -> bool:
    """pyserial 打开串口时的“配置串口失败”是瞬时的，值得重试；串口不存在/被占用不值得。"""
    return any(s in str(exc) for s in _TRANSIENT_OPEN_MARKS)


def _open_error_text(name: str, exc: Exception, attempts: int = OPEN_ATTEMPTS) -> str:
    """把 pyserial 的打开失败原因翻译成能照着做的提示。"""
    text = str(exc)
    if any(s in text for s in ("FileNotFoundError", "No such file", "找不到")):
        if name == PORT_ALIAS:      # 默认别名没建出来
            return ("固定别名 %s 不存在：驱动板没接，或者 udev 规则没装（装法见 README 第 2 节）。"
                    "确认后用 ports 子命令查看；临时可以用 --port auto 按设备号找：%s" % (name, text))
        return "串口 %s 不存在（用 ports 子命令看当前的串口名，或换 --port）：%s" % (name, text)
    if "Permission denied" in text:       # Linux：当前用户不在串口所属的组里
        return ("串口 %s 没有读写权限：把当前用户加进 dialout 组后重新登录"
                "（sudo usermod -aG dialout $USER）：%s" % (name, text))
    if _is_transient_open_error(exc):
        return ("串口 %s 连续 %d 次都配置失败（驱动板电机使能时偶发的问题，正常重试即可成功）。"
                "重新插拔 USB 线后再试：%s" % (name, attempts, text))
    if any(s in text for s in ("PermissionError", "Access is denied", "拒绝访问", "busy")):
        return "串口 %s 打不开，多半是被别的上位机占用了（先关掉 HiveCommander 等）：%s" % (name, text)
    return "无法打开串口 %s：%s" % (name, text)


# --------------------------------------------------------------------------- 协议层
class JhFoc42V3:
    """JH_FOC_42V3 USB 串口协议层：发指令、读应答。

    按固件的实际行为来（见 README 第 5 节）：
      * 一条指令一次 write()，不加换行符（带了换行，Gmode / Speed 这类指令会不应答）；
      * 发下一条之前先等上一条的应答（固件只有一个 64 字节接收缓冲）；
      * 打开串口之后不再改串口配置，打开失败自动重试。

    ``ser`` 只需要提供 pyserial.Serial 的 write / read / in_waiting / timeout / close，
    单元测试用一个模拟固件的对象替换它。
    """

    def __init__(self, ser: Any, clock: Callable[[], float] = None,
                 sleep: Callable[[float], None] = None, reply_timeout: float = 0.5,
                 poll_s: float = 0.002, tx_gap_s: float = 0.003,
                 log: Callable[[str], None] = None) -> None:
        self.ser = ser
        self.clock = clock or time.monotonic
        self.sleep = sleep or time.sleep
        self.reply_timeout = float(reply_timeout)
        self.poll_s = float(poll_s)
        self.tx_gap_s = float(tx_gap_s)
        self.log = log
        self.tx_log: Deque[str] = deque(maxlen=64)   # 最近发送的指令
        self.last_rx = ""
        self._awaiting = False               # 上一条指令发出后还没收到任何应答
        self._rx = bytearray()
        self._lines: Deque[str] = deque()
        self._last_tx = float("-inf")
        self._closed = False
        # 读超时只在这一次设定（open() 传进来的已经是对的，不会真的动串口）：
        # Windows 上 pyserial 每改一次超时都要重新配置串口，而这块板在电机使能时约 40% 的
        # 重新配置会失败（个别卡 30 秒）。读超时固定为 poll_s，更长的等待靠循环读
        try:
            if self.ser.timeout != self.poll_s:
                self.ser.timeout = self.poll_s
        except Exception as exc:
            if _is_serial_exception(exc):
                raise JhFocLinkError("串口 %s 的读超时设置失败：%s" % (self.port, exc)) from exc
            raise

    # -- 生命周期 -----------------------------------------------------------
    @classmethod
    def open(cls, port: str = DEFAULT_PORT, baudrate: int = 115200, attempts: int = None,
             **kwargs: Any) -> "JhFoc42V3":
        """打开串口。port 默认是 DEFAULT_PORT：Linux 上是固定别名 /dev/ttyLIDARMOTOR，
        Windows 上是 'auto'（按 USB VID:PID 自动找驱动器）；Linux 上要扫描也得显式写 'auto'。
        电脑端波特率无要求。

        “配置串口失败”是这块板子的瞬时错误，会自动重试（最多 attempts 次，默认 OPEN_ATTEMPTS）；
        串口不存在或被别的程序占用则不重试，直接报 JhFocLinkError。
        """
        _require_pyserial()
        name = resolve_port(port)
        tries = OPEN_ATTEMPTS if attempts is None else max(1, int(attempts))
        ser = None
        last: Optional[Exception] = None
        for attempt in range(1, tries + 1):
            try:
                ser = serial.serial_for_url(name, baudrate=baudrate, bytesize=8,
                                            parity=serial.PARITY_NONE, stopbits=1,
                                            timeout=kwargs.get("poll_s", 0.002), write_timeout=1.0)
                break
            except Exception as exc:
                if not _is_serial_exception(exc):
                    raise
                last = exc
                if not _is_transient_open_error(exc) or attempt >= tries:
                    break
                time.sleep(OPEN_RETRY_DELAY)
        if ser is None:
            assert last is not None
            raise JhFocLinkError(_open_error_text(name, last, tries)) from last
        return cls(ser, **kwargs)

    @property
    def port(self) -> str:
        return getattr(self.ser, "port", "?")

    def close(self) -> None:
        if not self._closed:
            self._closed = True
            try:
                self.ser.close()
            except Exception:
                pass

    def __enter__(self) -> "JhFoc42V3":
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()

    # -- 底层收发 -----------------------------------------------------------
    def _write(self, raw: bytes) -> None:
        # 上一条指令还没有任何应答时（例如出厂固件对 RPos 不应答），固件主循环需要一点时间
        # 才能消费掉接收缓冲，这时才需要隔开；已经等到应答的指令之间不需要
        if self._awaiting:
            gap = self.tx_gap_s - (self.clock() - self._last_tx)
            if gap > _EPS:
                self.sleep(gap)
        try:
            n = self.ser.write(raw)
        except Exception as exc:
            if _is_serial_exception(exc):
                raise JhFocLinkError("串口写入失败（驱动器是否被拔掉？）: %s" % exc) from exc
            raise
        if n is not None and n != len(raw):
            raise JhFocLinkError("串口只写入了 %s/%d 字节" % (n, len(raw)))
        self._last_tx = self.clock()
        self._awaiting = True

    def _pump(self, wait_s: float) -> int:
        """从串口读最多 wait_s 秒，把完整的行放进队列；读到一行就提前返回。返回新增行数。"""
        deadline = self.clock() + wait_s
        while True:
            try:
                data = self.ser.read(1) if wait_s > 0 else b""
                n = self.ser.in_waiting
                if n:
                    data = data + self.ser.read(n)
            except Exception as exc:
                if _is_serial_exception(exc):
                    raise JhFocLinkError("串口读取失败（驱动器是否被拔掉？）: %s" % exc) from exc
                raise
            count = self._feed(data)
            if count or self.clock() >= deadline - _EPS:
                return count

    def _feed(self, data: bytes) -> int:
        if not data:
            return 0
        self._rx += data
        count = 0
        while True:
            i = self._rx.find(b"\n")
            if i < 0:
                break
            raw = bytes(self._rx[:i])
            del self._rx[:i + 1]
            text = raw.decode("ascii", "replace").strip(_STRIP)
            if text:
                self._lines.append(text)
                self.last_rx = text
                self._awaiting = False
                if self.log:
                    self.log("[RX] " + text)
                count += 1
        if len(self._rx) > 256:
            del self._rx[:]          # 一直没有换行的垃圾数据，丢掉
        return count

    @staticmethod
    def as_error(line: str) -> Optional[JhFocError]:
        """固件的错误行 -> 对应异常；不是错误行返回 None。"""
        entry = _ERROR_CLASSES.get(line)
        return entry[0]("驱动器应答 %s（%s）" % (line, entry[1])) if entry else None

    def read_lines(self, wait_s: float = 0.0) -> List[str]:
        """读走串口里已有的完整行（最多等 wait_s 秒，读到一行就返回）。原样返回，不检查是不是错误。"""
        self._pump(wait_s)
        out: List[str] = []
        while self._lines:
            out.append(self._lines.popleft())
        return out

    def send(self, *fields: str) -> str:
        """发送一条指令（JH0+a+b+c），不带行结束符。"""
        for f in fields:
            if not f or f != f.strip() or re.search(r"[\r\n\0+]", f):
                raise JhFocError("指令字段不合法: %r" % (f,))
        cmd = "+".join(("JH0",) + tuple(fields))
        raw = cmd.encode("ascii")
        if len(raw) > MAX_CMD_BYTES:
            raise JhFocError("指令过长（%d 字节 > %d）: %s" % (len(raw), MAX_CMD_BYTES, cmd))
        self._write(raw)
        self.tx_log.append(cmd)
        if self.log:
            self.log("[TX] " + cmd)
        return cmd

    def wait_for(self, accept: Callable[[str], bool], timeout_s: float) -> Optional[str]:
        """等第一条满足 accept 的应答行；超时返回 None；遇到错误行抛异常。"""
        deadline = self.clock() + timeout_s
        while True:
            while self._lines:
                line = self._lines.popleft()
                err = self.as_error(line)
                if err is not None:
                    raise err
                if accept(line):
                    return line
            left = deadline - self.clock()
            if left <= _EPS:
                return None
            self._pump(min(left, self.poll_s))

    def command(self, *fields: str, ok: Sequence[str], timeout_s: float = None, retries: int = 1) -> str:
        """发送并等待以 ok 中任一前缀开头的应答行。没等到就重发（设置类指令都是幂等的）。"""
        last_cmd = ""
        for attempt in range(retries + 1):
            last_cmd = self.send(*fields)
            line = self.wait_for(lambda l: l.startswith(tuple(ok)),
                                 self.reply_timeout if timeout_s is None else timeout_s)
            if line is not None:
                return line
        raise JhFocTimeout("驱动器没有应答 %s（检查拨码开关是否在 USB 侧、串口是否被占用）" % last_cmd)

    def query(self, key: str, timeout_s: float = None, retries: int = 1) -> Union[int, float]:
        """查询类指令（Gmode/Gpos/...），返回解析后的数值。查询是幂等的，没应答就重发。"""
        try:
            pat = _QUERY_PATTERNS[key]
        except KeyError:
            raise KeyError("不认识的查询指令: %r" % key)
        t = self.reply_timeout if timeout_s is None else timeout_s
        for attempt in range(retries + 1):
            self.send(key)
            line = self.wait_for(lambda l: pat.match(l) is not None, t)
            if line is not None:
                m = pat.match(line)
                assert m is not None
                return int(m.group(1)) if key in ("Gmode", "Gencoder") else float(m.group(1))
        raise JhFocTimeout("驱动器没有应答 JH0+%s（检查拨码开关是否在 USB 侧、串口是否被占用）" % key)

    # -- 查询 ---------------------------------------------------------------
    def get_mode(self) -> int:
        return int(self.query("Gmode"))

    def get_position(self, timeout_s: float = None, retries: int = 1) -> float:
        """当前位置，电机端多圈角度（度），以驱动器位置环零点为 0。"""
        return float(self.query("Gpos", timeout_s=timeout_s, retries=retries))

    def get_speed(self) -> float:
        return float(self.query("Gspeed"))

    def get_angle(self) -> float:
        """单圈角度 -180~180 度。"""
        return float(self.query("Gangle"))

    def get_torque(self) -> float:
        """当前输出 Iq，安培。"""
        return float(self.query("Gtorque"))

    def get_temperature(self) -> float:
        return float(self.query("Gtemp"))

    def get_voltage(self) -> float:
        return float(self.query("Gvol"))

    def get_encoder(self) -> int:
        return int(self.query("Gencoder"))

    def status(self) -> Dict[str, Any]:
        """一次读完全部状态量。"""
        return {
            "mode": self.get_mode(),
            "position": self.get_position(),
            "speed": self.get_speed(),
            "angle": self.get_angle(),
            "torque": self.get_torque(),
            "temperature": self.get_temperature(),
            "voltage": self.get_voltage(),
            "encoder": self.get_encoder(),
        }

    # -- 设置与运动 ---------------------------------------------------------
    def set_mode(self, mode: int, verify: bool = True) -> None:
        """切换工作模式。上电默认是空闲模式，不输出。"""
        if mode not in MODE_NAMES:
            raise JhFocError("未知模式: %r" % mode)
        try:
            self.command("Mode", MODE_NAMES[mode], ok=("SetMode Success!",), retries=0)
        except JhFocTimeout:
            # 开源版固件在“已经处于该模式”时不应答；出厂固件偶尔丢应答。用 Gmode 核实
            if not verify or self.get_mode() == mode:
                return
            self.command("Mode", MODE_NAMES[mode], ok=("SetMode Success!",))   # 再给一次机会
        if verify and self.get_mode() != mode:
            raise JhFocError("切换到 %s 模式失败" % MODE_NAMES[mode])

    def set_position_profile(self, max_speed: float, accel: float, decel: float) -> None:
        """位置环曲线：最大速度 rpm、加速 rpm/s、减速 rpm/s。只在位置模式下有效，掉电不保存。

        固件把参数夹在：最大速度 1~3000，加速 1~200000，减速 1~10000。
        """
        self.command("Posinit", fmt_num(max_speed, 3), fmt_num(accel, 3), fmt_num(decel, 3),
                     ok=("InitPos Success!",))

    def set_max_current(self, amps: float) -> None:
        """系统最大输出电流 0~3 A，任意模式下生效（位置/速度环的限流），掉电不保存。"""
        amps = float(amps)
        if not 0.0 < amps <= 3.0:
            raise JhFocError("电流应在 0~3 A 之间: %r" % amps)
        self.command("SetCurr", fmt_num(amps, 2), ok=("SetCurrent Success!",))

    def move_relative(self, motor_deg: Union[Decimal, int, float, str]) -> str:
        """位置环相对运动：在“上一次设定的目标”基础上再转 motor_deg 度（电机端）。只发不等。

        出厂固件受理时不应答，到位后发 RPos Success!；开源固件受理时回 RPos Started!。
        """
        return self.send("RPos", fmt_num(motor_deg))

    def stop(self) -> None:
        """中断电机运行（急停）。"""
        self.command("STOP", ok=("STOP Success!",))

    def raw(self, cmd: str, listen_s: float = 1.0) -> List[str]:
        """发送任意一条 JH0 指令，返回 listen_s 秒内收到的全部应答行（错误行不抛异常）。"""
        cmd = cmd.strip()
        if not cmd.startswith("JH0+"):
            raise JhFocError("指令必须以 JH0+ 开头: %r" % cmd)
        raw = cmd.encode("ascii")
        if len(raw) > MAX_CMD_BYTES or re.search(r"[\r\n\0]", cmd):
            raise JhFocError("指令不合法或过长（最多 %d 字节）: %r" % (MAX_CMD_BYTES, cmd))
        self.read_lines()
        self._write(raw)
        self.tx_log.append(cmd)
        if self.log:
            self.log("[TX] " + cmd)
        lines: List[str] = []
        deadline = self.clock() + listen_s
        while True:
            lines.extend(self.read_lines())
            left = deadline - self.clock()
            if left <= _EPS:
                return lines
            self._pump(min(left, self.poll_s))


# --------------------------------------------------------------------------- 云台步进
class GimbalStepper:
    """按固定周期发位置环相对运动指令：每条指令让云台转 step_deg 度。只发指令，不等到位。

    云台角 = 电机角 / gear_ratio。默认 gear_ratio=50（MINIF11-50 谐波减速器）、step_deg=0.1、
    period_s=0.1，即每 0.1 秒发一条 JH0+RPos+5 ，云台 1°/s。

    RPos 是相对“上一次设定的目标”累加的，所以某一步还没走完就到了下一个节拍也不要紧：
    固件会把累计目标继续走完，总转角不会乱。
    """

    MAX_REENTERS = 5

    def __init__(self, dev: JhFoc42V3, gear_ratio: Union[Decimal, int, float, str] = 50,
                 step_deg: Union[Decimal, int, float, str] = "0.1", period_s: float = 0.1,
                 direction: int = 1, profile: Optional[Sequence[float]] = FIRMWARE_DEFAULT_PROFILE,
                 max_current: Optional[float] = None, sleep: Callable[[float], None] = None,
                 log: Callable[[str], None] = None) -> None:
        self.dev = dev
        self.ratio = to_decimal(gear_ratio)
        self.step_deg = to_decimal(step_deg)
        if self.ratio <= 0:
            raise GimbalConfigError("减速比必须大于 0: %s" % self.ratio)
        if self.step_deg <= 0:
            raise GimbalConfigError("每步转角必须大于 0: %s" % self.step_deg)
        if self.step_deg * self.ratio < Q4:
            raise GimbalConfigError("每步的电机端转角不能小于 0.0001 度: %s x %s" % (self.step_deg, self.ratio))
        self.period_s = float(period_s)
        if self.period_s <= 0:
            raise GimbalConfigError("指令周期必须大于 0: %r" % period_s)
        self.direction = -1 if int(direction) < 0 else 1
        self.profile = tuple(float(v) for v in profile) if profile else None
        self.max_current = float(max_current) if max_current is not None else None
        self.sleep = sleep or time.sleep
        self.log = log
        self.start_position: Optional[float] = None   # setup() 时读到的电机端位置（驱动器坐标系）
        self.sent = 0                                 # 一共发了几条指令
        self.replies: Deque[str] = deque(maxlen=64)   # 固件发来的非错误应答（RPos Success! 等）
        self._reenters = 0

    # -- 参数换算 -----------------------------------------------------------
    @property
    def motor_step_deg(self) -> Decimal:
        """每条指令的电机端转角（带方向符号）。"""
        return self.step_deg * self.ratio * self.direction

    @property
    def gimbal_step_deg(self) -> Decimal:
        """每条指令的云台转角（带方向符号）。"""
        return self.step_deg * self.direction

    @property
    def gimbal_total_deg(self) -> Decimal:
        """到目前为止指令累计的云台转角。"""
        return self.gimbal_step_deg * self.sent

    # -- 初始化与运行 -------------------------------------------------------
    def setup(self) -> float:
        """进位置环、下发曲线参数，读一次起始位置。返回起始位置（电机端，度）。"""
        dev = self.dev
        dev.read_lines()                              # 清掉上一次运行留下的应答
        if dev.get_mode() != MODE_POS:
            dev.set_mode(MODE_POS)
        if self.profile:
            dev.set_position_profile(*self.profile)
        if self.max_current is not None:
            dev.set_max_current(self.max_current)
        self.start_position = dev.get_position()
        self.sent = 0
        self._reenters = 0
        return self.start_position

    def step(self, gimbal_deg: Union[Decimal, int, float, str, None] = None) -> str:
        """发一条指令：云台转 step_deg 度（给了 gimbal_deg 则转那么多度，再乘 direction）。只发不等。"""
        if self.start_position is None:
            raise GimbalError("还没有初始化，请先调用 setup()")
        if gimbal_deg is None:
            delta = self.motor_step_deg
        else:
            delta = to_decimal(gimbal_deg) * self.ratio * self.direction
            if delta == 0:
                raise GimbalConfigError("转角不能为 0")
        cmd = self.dev.move_relative(delta)
        self.sent += 1
        return cmd

    def poll(self) -> List[str]:
        """读走固件到目前为止发来的应答，返回其中不是错误的行（RPos Success! 等）。

        只在固件明确报错时做反应：限位/保护/没编码器 -> 停下来（再发也没用）；
        不在位置模式（比如驱动器重新上电）-> 重新进位置环，后面的指令照发。
        """
        quiet: List[str] = []
        for line in self.dev.read_lines():
            if line == "Mode Error!":
                self._reenters += 1
                if self._reenters > self.MAX_REENTERS:
                    raise JhFocModeError("连续收到 Mode Error!，驱动器进不了位置模式（可能处于保护状态）")
                if self.log:
                    self.log("驱动器不在位置模式，已重新进入位置环")
                self.dev.set_mode(MODE_POS)
            elif self.dev.as_error(line) is not None:
                raise self.dev.as_error(line)
            else:
                quiet.append(line)
        self.replies.extend(quiet)
        return quiet

    def run(self, count: int = None, stop_fn: Callable[[], bool] = None,
            on_step: Callable[[int, str], None] = None) -> Dict[str, Any]:
        """按固定周期发指令。

        count     一共发几条；None 表示一直发。
        stop_fn   每个节拍问一次，返回真就停（给后台线程用，例如 threading.Event().is_set）。
        on_step   每发一条回调一次 on_step(第几条, 指令)。
        节拍按“启动时刻 + k * 周期”排，单步耗时不累积成漂移。
        """
        if self.start_position is None:
            self.setup()
        t0 = self.dev.clock()
        k = 0
        while count is None or k < count:
            if stop_fn is not None and stop_fn():
                break
            self.poll()                              # 看一眼固件有没有报错（应在节拍之前做，指令才准点）
            delay = t0 + k * self.period_s - self.dev.clock()
            if delay > 0:
                self.sleep(delay)
            cmd = self.step()
            k += 1
            if on_step is not None:
                on_step(k, cmd)
        self.poll()
        return {"sent": self.sent, "elapsed_s": self.dev.clock() - t0, "gimbal_total_deg": self.gimbal_total_deg}

    def settled_position(self, max_wait_s: float = 10.0, poll_s: float = 0.1
                         ) -> Tuple[Optional[float], bool]:
        """等电机停稳（两次读数不变）后读一次位置，返回 (位置, 是否确认停稳)。

        max_wait_s 内没等到停稳，就返回 (最后一次读数, False)；一次都没读到返回 (None, False)。
        """
        last: Optional[float] = None
        deadline = self.dev.clock() + max_wait_s
        while True:
            try:
                pos: Optional[float] = self.dev.get_position(timeout_s=0.2, retries=0)
            except JhFocTimeout:
                pos = None
            if pos is not None:
                if last is not None and abs(pos - last) <= STILL_EPS_MOTOR:
                    return pos, True
                last = pos
            left = deadline - self.dev.clock()
            if left <= _EPS:
                return last, False
            self.sleep(min(poll_s, left))

    def gimbal_moved_deg(self, position: float) -> Decimal:
        """电机端位置（驱动器坐标系）换成相对起始位置的云台转角。"""
        if self.start_position is None:
            raise GimbalError("还没有初始化，请先调用 setup()")
        moved = to_decimal(repr(position)) - to_decimal(repr(self.start_position))
        return moved / self.ratio


# --------------------------------------------------------------------------- 命令行
_EXAMPLES = """\
示例:
  python jh_foc42v3.py                                    默认串口（Linux: /dev/ttyLIDARMOTOR），每 0.1 秒一条指令，每条云台 +0.1 度
  python jh_foc42v3.py --count 3600                       转一圈（3600 条，约 6 分钟）
  python jh_foc42v3.py --period 1 --count 10              改成 1 秒一条，只发 10 条
  python jh_foc42v3.py --direction -1                     反方向
  python jh_foc42v3.py --step 1 --count 360               每条 1 度，360 条转一圈
  python jh_foc42v3.py --dry-run                          不接硬件，只看会发什么指令
  python jh_foc42v3.py status                             只读状态
"""


def _describe_port(name: str) -> str:
    """命令行里显示的串口名：是别名（符号链接）时带上它指向的设备节点。"""
    if os.path.islink(name):
        return "%s -> %s" % (name, os.path.realpath(name))
    return name


def _error_hint(exc: Exception) -> str:
    if isinstance(exc, JhFocLimit):
        return "检查限位开关和云台是否被卡住。"
    if isinstance(exc, JhFocProtecting):
        return "检查供电电压（5~24V）、驱动板温度、电机线是否短路；排除后重新运行。"
    if isinstance(exc, JhFocTimeout):
        return "确认驱动板拨码开关在 USB 侧、Type-C 线是数据线、串口没有被别的上位机占用。"
    if isinstance(exc, JhFocNoEncoder):
        return "编码器排线或径向磁钢没装好，驱动器无法闭环。"
    return ""


def _build(args: argparse.Namespace, dev: Any) -> GimbalStepper:
    if args.count < 0:
        raise GimbalConfigError("--count 不能是负数")
    profile = None if args.no_posinit else (args.max_speed, args.accel, args.decel)
    return GimbalStepper(
        dev, gear_ratio=args.ratio, step_deg=args.step, period_s=args.period, direction=args.direction,
        profile=profile, max_current=args.current, sleep=(dev.sleep if dev is not None else None))


def _dry_run(args: argparse.Namespace) -> int:
    g = _build(args, None)
    motor_step = fmt_num(g.motor_step_deg)
    print("DRY RUN：不连接串口，只显示将要发送的指令。")
    print("换算：云台 %s° x 减速比 %s = 电机 %s°，指令周期 %.3f s" % (
        fmt_num(g.step_deg), fmt_num(g.ratio), motor_step, g.period_s))
    print("[初始化] JH0+Gmode")
    print("[初始化] JH0+Mode+Pos            (当前不是位置模式时才发，应答 SetMode Success!)")
    if g.profile:
        print("[初始化] JH0+Posinit+%s+%s+%s" % tuple(fmt_num(v, 3) for v in g.profile))
    if g.max_current is not None:
        print("[初始化] JH0+SetCurr+%s" % fmt_num(g.max_current, 2))
    print("[初始化] JH0+Gpos               (记下起始位置)")
    shown = args.count if args.count else 5
    for k in range(shown):
        print("[t=%7.3fs] JH0+RPos+%s      第 %d 条，云台 %s°，累计 %s°" % (
            k * g.period_s, motor_step, k + 1, _signed(g.gimbal_step_deg), _signed(g.gimbal_step_deg * (k + 1))))
    if not args.count:
        print("... 一直发到 Ctrl+C")
    print("[运行中] 只发指令，不回读位置；固件主动发来的 RPos Success! / 错误行会被读走")
    return 0


def _release_on_exit(args: argparse.Namespace, dev: JhFoc42V3) -> None:
    if getattr(args, "idle_on_exit", False):
        try:
            dev.set_mode(MODE_IDLE, verify=False)
            print("已切到空闲模式，电机不再输出。")
        except JhFocError as exc:
            print("切空闲模式失败: %s" % exc, file=sys.stderr)


def _report_moved(gimbal: GimbalStepper) -> None:
    """结束时读一次停稳后的位置，报告实际转了多少（只是报告，不做判断）。"""
    try:
        pos, still = gimbal.settled_position()
    except JhFocError as exc:
        print("实际位置读取失败：%s" % exc)
        return
    if pos is None:
        print("实际位置：读不到")
        return
    print("实测：电机端 %.3f° -> %.3f°，云台实际转了 %s°。%s" % (
        gimbal.start_position if gimbal.start_position is not None else float("nan"), pos,
        _signed(gimbal.gimbal_moved_deg(pos)), "" if still else "（没等到停稳，这是最后一次读数）"))


def cmd_run(args: argparse.Namespace) -> int:
    if args.dry_run:
        return _dry_run(args)
    t0 = time.monotonic()
    dev = JhFoc42V3.open(
        args.port, log=(lambda text: print("[%7.3fs] %s" % (time.monotonic() - t0, text))) if args.verbose else None)
    try:
        gimbal = _build(args, dev)
        gimbal.setup()
        st = dev.status()
        print("驱动器 : %s" % _describe_port(dev.port))
        print("状态   : 模式 %s (mode%d)  电压 %.2f V  温度 %.1f °C  编码器 %d" % (
            MODE_NAMES.get(st["mode"], "?"), st["mode"], st["voltage"], st["temperature"], st["encoder"]))
        print("云台   : 减速比 %s:1   每条指令 云台 %s° = 电机 %s°   周期 %.3f s   %s" % (
            fmt_num(gimbal.ratio), _signed(gimbal.gimbal_step_deg), _signed(gimbal.motor_step_deg),
            gimbal.period_s, ("共 %d 条" % args.count) if args.count else "一直发到 Ctrl+C"))
        every = max(1, int(round(1.0 / gimbal.period_s)))            # 进度大约每秒打一行

        def on_step(index: int, cmd: str) -> None:
            if not args.quiet and (index % every == 0 or (args.count and index == args.count)):
                print("#%-6d 云台累计 %s°" % (index, _signed(gimbal.gimbal_total_deg)))

        try:
            s = gimbal.run(count=args.count or None, on_step=on_step)
            print("结束：发送 %d 条，用时 %.1f s；云台指令累计 %s°。" % (
                s["sent"], s["elapsed_s"], _signed(Decimal(s["gimbal_total_deg"]))))
        except KeyboardInterrupt:
            print("\n已停止发送指令（Ctrl+C）。共发送 %d 条，云台指令累计 %s°。" % (
                gimbal.sent, _signed(gimbal.gimbal_total_deg)))
        _report_moved(gimbal)
    finally:
        _release_on_exit(args, dev)
        dev.close()
    return 0


def cmd_status(args: argparse.Namespace) -> int:
    dev = JhFoc42V3.open(args.port)
    try:
        st = dev.status()
    finally:
        dev.close()
    print("串口   : %s" % _describe_port(dev.port))
    print("模式   : %s (mode%d)" % (MODE_NAMES.get(st["mode"], "?"), st["mode"]))
    print("位置   : %.3f °   (电机端，多圈)" % st["position"])
    print("角度   : %.3f °   (单圈，-180~180)" % st["angle"])
    print("速度   : %.3f rpm" % st["speed"])
    print("力矩   : %.3f A   (Iq)" % st["torque"])
    print("温度   : %.2f °C" % st["temperature"])
    print("电压   : %.2f V" % st["voltage"])
    print("编码器 : %d" % st["encoder"])
    return 0


def cmd_stop(args: argparse.Namespace) -> int:
    dev = JhFoc42V3.open(args.port)
    try:
        dev.stop()
    finally:
        dev.close()
    print("已发送急停 JH0+STOP。")
    return 0


def cmd_idle(args: argparse.Namespace) -> int:
    dev = JhFoc42V3.open(args.port)
    try:
        dev.set_mode(MODE_IDLE)
    finally:
        dev.close()
    print("已切到空闲模式，电机不再输出。")
    return 0


def cmd_raw(args: argparse.Namespace) -> int:
    dev = JhFoc42V3.open(args.port)
    try:
        lines = dev.raw(args.cmdline, args.listen)
    finally:
        dev.close()
    if not lines:
        print("(%.1f s 内没有收到任何应答)" % args.listen)
    for line in lines:
        print(line)
    return 0


def cmd_ports(args: argparse.Namespace) -> int:
    ports = find_ports()
    if not ports:
        print("没有找到任何串口。")
        return 1
    for name, is_jh, desc in ports:
        print("%-16s %s%s" % (name, desc, "    <-- JH_FOC 驱动器" if is_jh else ""))
    if os.path.exists(DEFAULT_PORT):
        print("默认串口: %s" % _describe_port(DEFAULT_PORT))
    else:
        print("默认串口: %s（不存在：驱动板没接，或 udev 规则没装）" % DEFAULT_PORT)
    return 0


_DISPATCH = {
    "run": cmd_run, "status": cmd_status, "stop": cmd_stop,
    "idle": cmd_idle, "raw": cmd_raw, "ports": cmd_ports,
}


def build_parser() -> argparse.ArgumentParser:
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--port", default=argparse.SUPPRESS, metavar="PORT",
                        help="串口名（Linux: /dev/ttyLIDARMOTOR；Windows: COM7）。"
                             "默认 %s；auto 按 USB VID:PID 自动找" % DEFAULT_PORT)

    p = argparse.ArgumentParser(
        description="JH_FOC_42V3 闭环步进驱动器 USB 串口驱动：按固定周期发位置环相对运动指令，"
                    "每 0.1 秒一条，每条指令云台转 0.1 度。",
        parents=[common], epilog=_EXAMPLES, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--version", action="version", version="%(prog)s " + __version__)
    p.add_argument("--step", default="0.1", metavar="DEG", help="每条指令云台转角，单位度（默认 0.1）")
    p.add_argument("--ratio", default="50", metavar="N", help="减速器减速比（默认 50，MINIF11-50）")
    p.add_argument("--period", type=float, default=0.1, metavar="SEC", help="指令周期，秒（默认 0.1）")
    p.add_argument("--count", type=int, default=0, metavar="N", help="一共发几条指令，0 表示一直发（默认 0）")
    p.add_argument("--direction", type=int, choices=(1, -1), default=1, metavar="±1",
                   help="云台转向：1 或 -1（默认 1）")
    p.add_argument("--max-speed", type=float, default=FIRMWARE_DEFAULT_PROFILE[0], metavar="RPM",
                   help="位置环最大速度 rpm（默认 %(default)s）")
    p.add_argument("--accel", type=float, default=FIRMWARE_DEFAULT_PROFILE[1], metavar="RPM/S",
                   help="位置环加速加速度 rpm/s（默认 %(default)s）")
    p.add_argument("--decel", type=float, default=FIRMWARE_DEFAULT_PROFILE[2], metavar="RPM/S",
                   help="位置环减速加速度 rpm/s（默认 %(default)s）")
    p.add_argument("--no-posinit", action="store_true", help="不下发位置环曲线参数，沿用驱动器当前值")
    p.add_argument("--current", type=float, default=None, metavar="A", help="最大输出电流 0~3 A（不给则不动）")
    p.add_argument("--idle-on-exit", action="store_true",
                   help="退出时切空闲模式释放电机（默认保持位置环锁定在当前位置）")
    p.add_argument("--quiet", action="store_true", help="不打印进度")
    p.add_argument("--verbose", action="store_true", help="带时间戳打印收发的每一行")
    p.add_argument("--dry-run", action="store_true", help="不连接串口，只显示将要发送的指令")

    sub = p.add_subparsers(dest="cmd", metavar="COMMAND")
    sub.add_parser("status", parents=[common], help="只读：查询驱动器状态，不动电机")
    sub.add_parser("stop", parents=[common], help="急停：发送 JH0+STOP")
    sub.add_parser("idle", parents=[common], help="切空闲模式，电机不输出：发送 JH0+Mode+IDLE")
    r = sub.add_parser("raw", parents=[common], help="发送任意一条 JH0+ 指令并打印应答")
    r.add_argument("cmdline", metavar="CMD", help='例如 "JH0+Gencoder"')
    r.add_argument("--listen", type=float, default=1.0, metavar="SEC", help="收听应答的时长（默认 1.0）")
    sub.add_parser("ports", help="列出串口并标出驱动器")
    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv, namespace=argparse.Namespace(port=DEFAULT_PORT))
    _tolerant_stdout()
    args.cmd = args.cmd or "run"
    try:
        return _DISPATCH[args.cmd](args)
    except KeyboardInterrupt:
        print("\n已中断。", file=sys.stderr)
        return 130
    except (JhFocError, OSError, ValueError) as exc:
        print("错误: %s" % exc, file=sys.stderr)
        hint = _error_hint(exc)
        if hint:
            print("提示: " + hint, file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
