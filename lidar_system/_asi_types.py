"""ZWO ASI SDK V1.42 的枚举、C 结构体、异常和配置数据类型。"""
from __future__ import annotations

import ctypes
import enum
from dataclasses import dataclass
from typing import List, Optional, Tuple, Union


class AsiBayerPattern(enum.IntEnum):
    RG = 0
    BG = 1
    GR = 2
    GB = 3

    @property
    def label(self) -> str:
        return {
            AsiBayerPattern.RG: "RGGB",
            AsiBayerPattern.BG: "BGGR",
            AsiBayerPattern.GR: "GRBG",
            AsiBayerPattern.GB: "GBRG",
        }[self]


class AsiImgType(enum.IntEnum):
    RAW8 = 0
    RGB24 = 1
    RAW16 = 2
    Y8 = 3
    END = -1

    @property
    def bytes_per_pixel(self) -> int:
        if self == AsiImgType.RAW16:
            return 2
        if self == AsiImgType.RGB24:
            return 3
        if self in (AsiImgType.RAW8, AsiImgType.Y8):
            return 1
        raise ValueError("Unsupported image type: %r" % (self,))

    @classmethod
    def parse(cls, value: Union[str, int, "AsiImgType"]) -> "AsiImgType":
        if isinstance(value, cls):
            if value == cls.END:
                raise AsiConfigError("不支持的图像格式: END")
            return value
        if isinstance(value, int):
            try:
                res = cls(value)
            except ValueError as exc:
                raise AsiConfigError("未知图像格式编号: %r" % (value,)) from exc
            if res == cls.END:
                raise AsiConfigError("不支持的图像格式: -1")
            return res
        key = str(value).strip().upper()
        if key.startswith("ASI_IMG_"):
            key = key[len("ASI_IMG_"):]
        mapping = {
            "RAW8": cls.RAW8,
            "RGB24": cls.RGB24,
            "RAW16": cls.RAW16,
            "Y8": cls.Y8,
        }
        if key not in mapping:
            raise AsiConfigError("未知图像格式 %r，可选: raw8, rgb24, raw16, y8" % (value,))
        return mapping[key]


class AsiFlipStatus(enum.IntEnum):
    NONE = 0
    HORIZ = 1
    VERT = 2
    BOTH = 3


class AsiCameraMode(enum.IntEnum):
    NORMAL = 0
    TRIG_SOFT_EDGE = 1
    TRIG_RISE_EDGE = 2
    TRIG_FALL_EDGE = 3
    TRIG_SOFT_LEVEL = 4
    TRIG_HIGH_LEVEL = 5
    TRIG_LOW_LEVEL = 6
    END = -1


class AsiErrorCode(enum.IntEnum):
    SUCCESS = 0
    INVALID_INDEX = 1
    INVALID_ID = 2
    INVALID_CONTROL_TYPE = 3
    CAMERA_CLOSED = 4
    CAMERA_REMOVED = 5
    INVALID_PATH = 6
    INVALID_FILEFORMAT = 7
    INVALID_SIZE = 8
    INVALID_IMGTYPE = 9
    OUTOF_BOUNDARY = 10
    TIMEOUT = 11
    INVALID_SEQUENCE = 12
    BUFFER_TOO_SMALL = 13
    VIDEO_MODE_ACTIVE = 14
    EXPOSURE_IN_PROGRESS = 15
    GENERAL_ERROR = 16
    INVALID_MODE = 17
    GPS_NOT_SUPPORTED = 18
    GPS_VER_ERR = 19
    GPS_FPGA_ERR = 20
    GPS_PARAM_OUT_OF_RANGE = 21
    GPS_DATA_INVALID = 22
    END = 23


class AsiControlType(enum.IntEnum):
    GAIN = 0
    EXPOSURE = 1
    GAMMA = 2
    WB_R = 3
    WB_B = 4
    OFFSET = 5
    BANDWIDTHOVERLOAD = 6
    OVERCLOCK = 7
    TEMPERATURE = 8
    FLIP = 9
    AUTO_MAX_GAIN = 10
    AUTO_MAX_EXP = 11
    AUTO_TARGET_BRIGHTNESS = 12
    HARDWARE_BIN = 13
    HIGH_SPEED_MODE = 14
    COOLER_POWER_PERC = 15
    TARGET_TEMP = 16
    COOLER_ON = 17
    MONO_BIN = 18
    FAN_ON = 19
    PATTERN_ADJUST = 20
    ANTI_DEW_HEATER = 21
    FAN_ADJUST = 22
    PWRLED_BRIGNT = 23
    USBHUB_RESET = 24
    GPS_SUPPORT = 25
    GPS_START_LINE = 26
    GPS_END_LINE = 27
    ROLLING_INTERVAL = 28


class AsiExposureStatus(enum.IntEnum):
    IDLE = 0
    WORKING = 1
    SUCCESS = 2
    FAILED = 3


# --------------------------------------------------------------------------- C 结构体定义（与 ASICamera2.h V1.42 严格一致）

class AsiCameraInfoStruct(ctypes.Structure):
    _fields_ = [
        ("Name", ctypes.c_char * 64),
        ("CameraID", ctypes.c_int),
        ("MaxHeight", ctypes.c_long),
        ("MaxWidth", ctypes.c_long),
        ("IsColorCam", ctypes.c_int),
        ("BayerPattern", ctypes.c_int),
        ("SupportedBins", ctypes.c_int * 16),
        ("SupportedVideoFormat", ctypes.c_int * 8),
        ("PixelSize", ctypes.c_double),
        ("MechanicalShutter", ctypes.c_int),
        ("ST4Port", ctypes.c_int),
        ("IsCoolerCam", ctypes.c_int),
        ("IsUSB3Host", ctypes.c_int),
        ("IsUSB3Camera", ctypes.c_int),
        ("ElecPerADU", ctypes.c_float),
        ("BitDepth", ctypes.c_int),
        ("IsTriggerCam", ctypes.c_int),
        ("Unused", ctypes.c_char * 16),
    ]


class AsiControlCapsStruct(ctypes.Structure):
    _fields_ = [
        ("Name", ctypes.c_char * 64),
        ("Description", ctypes.c_char * 128),
        ("MaxValue", ctypes.c_long),
        ("MinValue", ctypes.c_long),
        ("DefaultValue", ctypes.c_long),
        ("IsAutoSupported", ctypes.c_int),
        ("IsWritable", ctypes.c_int),
        ("ControlType", ctypes.c_int),
        ("Unused", ctypes.c_char * 32),
    ]


class AsiIdStruct(ctypes.Structure):
    _fields_ = [("id", ctypes.c_ubyte * 8)]


# --------------------------------------------------------------------------- 异常类

class AsiError(RuntimeError):
    """ZWO ASI 相机操作错误基类。"""

    def __init__(self, message: str, error_code: Optional[int] = None) -> None:
        super().__init__(message)
        self.error_code = error_code


class AsiSdkNotFoundError(AsiError):
    """未找到 libASICamera2 动态库。"""


class AsiCameraNotFoundError(AsiError):
    """未检测到符合条件的 ZWO ASI 相机。"""


class AsiPermissionError(AsiError):
    """USB 设备权限不足（通常需要安装 99-asi.rules udev 规则）。"""


class AsiConfigError(AsiError, ValueError):
    """相机参数或 ROI 配置非法。"""


class AsiExposureError(AsiError):
    """单帧曝光失败。"""


class AsiTimeoutError(AsiError):
    """曝光或视频取帧超时。"""


# --------------------------------------------------------------------------- 数据类

@dataclass(frozen=True)
class CameraInfo:
    """相机静态规格信息。"""

    index: int
    camera_id: int
    name: str
    max_width: int
    max_height: int
    is_color: bool
    bayer_pattern: AsiBayerPattern
    supported_bins: Tuple[int, ...]
    supported_formats: Tuple[AsiImgType, ...]
    pixel_size_um: float
    mechanical_shutter: bool
    st4_port: bool
    is_cooler_cam: bool
    is_usb3_host: bool
    is_usb3_camera: bool
    elec_per_adu: float
    bit_depth: int
    is_trigger_cam: bool

    @classmethod
    def from_struct(cls, s: AsiCameraInfoStruct, index: int) -> "CameraInfo":
        bins: List[int] = []
        for b in s.SupportedBins:
            if b <= 0:
                break
            bins.append(int(b))
        fmts: List[AsiImgType] = []
        for f in s.SupportedVideoFormat:
            if f == int(AsiImgType.END):
                break
            try:
                fmts.append(AsiImgType(int(f)))
            except ValueError:
                continue
        return cls(
            index=index,
            camera_id=int(s.CameraID),
            name=s.Name.decode("utf-8", errors="replace").strip("\x00"),
            max_width=int(s.MaxWidth),
            max_height=int(s.MaxHeight),
            is_color=bool(s.IsColorCam),
            bayer_pattern=AsiBayerPattern(int(s.BayerPattern)),
            supported_bins=tuple(bins),
            supported_formats=tuple(fmts),
            pixel_size_um=float(s.PixelSize),
            mechanical_shutter=bool(s.MechanicalShutter),
            st4_port=bool(s.ST4Port),
            is_cooler_cam=bool(s.IsCoolerCam),
            is_usb3_host=bool(s.IsUSB3Host),
            is_usb3_camera=bool(s.IsUSB3Camera),
            elec_per_adu=float(s.ElecPerADU),
            bit_depth=int(s.BitDepth),
            is_trigger_cam=bool(s.IsTriggerCam),
        )


@dataclass(frozen=True)
class ControlCaps:
    """单个相机控制项的能力描述。"""

    control_type: int
    name: str
    description: str
    min_value: int
    max_value: int
    default_value: int
    is_auto_supported: bool
    is_writable: bool

    @classmethod
    def from_struct(cls, s: AsiControlCapsStruct) -> "ControlCaps":
        return cls(
            control_type=int(s.ControlType),
            name=s.Name.decode("utf-8", errors="replace").strip("\x00"),
            description=s.Description.decode("utf-8", errors="replace").strip("\x00"),
            min_value=int(s.MinValue),
            max_value=int(s.MaxValue),
            default_value=int(s.DefaultValue),
            is_auto_supported=bool(s.IsAutoSupported),
            is_writable=bool(s.IsWritable),
        )


@dataclass(frozen=True)
class ControlState:
    """控制项能力与当前取值。"""

    caps: ControlCaps
    value: int
    auto: bool


@dataclass(frozen=True)
class RoiFormat:
    """当前 ROI 与图像格式。"""

    width: int
    height: int
    bin: int
    img_type: AsiImgType
    start_x: int = 0
    start_y: int = 0

    @property
    def buffer_size(self) -> int:
        return self.width * self.height * self.img_type.bytes_per_pixel
