#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ZWO ASI 工业/天文相机控制与采图模块（基于 libASICamera2.so C SDK）。

面向激光三角法激光雷达上位机系统设计，支持：

1. **直接 ctypes 绑定 ZWO 官方 SDK V1.42**（``libASICamera2.so``），零额外第三方
   Python 包依赖（复用系统已有的 ``numpy`` 与 ``cv2``）；
2. **单帧静拍（Snap 模式）**：``capture_snap()`` 封装 ``ASIStartExposure`` ->
   轮询 ``ASIGetExpStatus`` -> ``ASIGetDataAfterExp``，支持超时/Ctrl+C 安全中止，
   适合与 ``lidar_system.motor.LidarGimbal.scan(on_point=...)`` 逐点停拍联动；
3. **视频流采图（Video 模式）**：``start_video()`` / ``get_video_frame()`` /
   ``stop_video()``，适合连续预览与测速（注意：满幅 / 高 ROI 要求帧周期足够长才稳定，
   高度 ≤ 512 行的 ROI 不受此限，见 ``DEFAULT_VIDEO_EXPOSURE_MS`` 说明）；
4. **RAW16 / RAW8 / RGB24 / Y8 全格式支持**：自动按 ROI 与像素格式分配缓冲区、
   校验对齐约束（``width % 8 == 0``, ``height % 2 == 0``）、支持 OpenCV Bayer
   去马赛克（RGGB/BGGR/GRBG/GBRG）与 16-bit 无损 PNG / 8-bit 预览图保存；
5. **软件自动曝光辅助**：``auto_expose()`` 可在未知环境光下自动迭代寻找合适曝光。

已在真机上验证过的机型（详见 ``docs/camera_zwo_asi.md``）：

* **ZWO ASI1600MC**（当前使用，4656×3520，12-bit×16 拉伸，Bayer GRBG）
* ZWO ASI533MC Pro（3008×3008，14-bit×4 拉伸，Bayer RGGB）

命令行用法::

    python3 -m lidar_system.camera list
    python3 -m lidar_system.camera info
    python3 -m lidar_system.camera snap -o captures/test.png --exposure-ms 5
    python3 -m lidar_system.camera snap --auto-exp -o captures/raw16.png --preview captures/preview.jpg --gray-world
    python3 -m lidar_system.camera video --frames 10          # 默认 raw8、110 ms（本机稳定的最短帧周期）
"""
from __future__ import annotations

import argparse
import ctypes
import ctypes.util
import enum
import math
import os
import sys
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple, Union

import cv2
import numpy as np

__version__ = "1.1.0"

# --------------------------------------------------------------------------- SDK 常量与枚举

ZWO_USB_VID = "03c3"
DEFAULT_LIB_ENV = "ZWO_ASI_LIB"
# USB 带宽上限（%）。相机出厂默认 100%，但在本机（香橙派 xHCI -> Genesys USB3 Hub）上
# ASI1600MC 满幅 RAW16 静拍在 100% 时每次都失败（ASI_EXP_FAILED），90% 及以下稳定；
# ASI533MC Pro 在 80% 下满幅 RAW16 视频流 10 FPS 无丢帧。故打开相机时默认设为 80。
DEFAULT_BANDWIDTH_PCT = 80
DEFAULT_POLL_INTERVAL_S = 0.005
# 视频流默认曝光：ASI1600MC 在本机上，满幅和高 ROI（如 4656×1376）的视频流只有帧周期
# 不短于约 100~150 ms 时才稳定，更短的曝光在第 1~2 帧后流中断；高度 ≤ 512 行的 ROI
# 不受此限（最小曝光 32 us 下也能连拍）。RAW8 满幅实测 95 ms 不稳、110 ms 20/20 稳定，
# 故取 110 ms 作为默认；满幅短曝光取单帧请用 snap。
DEFAULT_VIDEO_EXPOSURE_MS = 110.0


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


# OpenCV 4.5+ Bayer 常量兼容映射（同时保留旧名回退）
_BAYER_TO_CV2_CODE = {
    AsiBayerPattern.RG: getattr(cv2, "COLOR_BayerRGGB2BGR", cv2.COLOR_BayerBG2BGR),
    AsiBayerPattern.BG: getattr(cv2, "COLOR_BayerBGGR2BGR", cv2.COLOR_BayerRG2BGR),
    AsiBayerPattern.GR: getattr(cv2, "COLOR_BayerGRBG2BGR", cv2.COLOR_BayerGB2BGR),
    AsiBayerPattern.GB: getattr(cv2, "COLOR_BayerGBRG2BGR", cv2.COLOR_BayerGR2BGR),
}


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


@dataclass
class CaptureFrame:
    """一帧已采集图像及元信息。"""

    data: np.ndarray
    width: int
    height: int
    bin: int
    img_type: AsiImgType
    is_color: bool
    bayer_pattern: Optional[AsiBayerPattern]
    exposure_us: int
    gain: int
    offset: int
    temperature_c: Optional[float]
    timestamp: float
    elapsed_s: float
    mode: str = "snap"

    @property
    def full_scale(self) -> int:
        # ZWO 相机的 RAW16 数据一律拉伸到 16 位满量程（ASI533 14-bit×4、
        # ASI1600 12-bit×16，两款实机饱和像素均落在 65534/65535）
        return 65535 if self.img_type == AsiImgType.RAW16 else 255

    def stats(self) -> Dict[str, Any]:
        arr = self.data
        fs = float(self.full_scale)
        sat_thresh = 65532 if self.img_type == AsiImgType.RAW16 else 255
        sample = arr.ravel()
        if sample.size > 1_000_000:
            # 均匀步进抽样计算百分位，保证 9MP 帧统计足够快
            step = max(1, sample.size // 500_000)
            p_sample = sample[::step]
        else:
            p_sample = sample
        p01, p50, p95, p99 = np.percentile(p_sample, [1, 50, 95, 99])
        return {
            "shape": tuple(arr.shape),
            "dtype": str(arr.dtype),
            "min": int(arr.min()),
            "max": int(arr.max()),
            "mean": float(arr.mean()),
            "std": float(arr.std()),
            "p01": float(p01),
            "p50": float(p50),
            "p95": float(p95),
            "p99": float(p99),
            "mean_pct": float(arr.mean() / fs * 100.0),
            "p50_pct": float(p50 / fs * 100.0),
            "saturated_pct": float(np.mean(arr >= sat_thresh) * 100.0),
        }

    def to_bgr16(self, *, gray_world: bool = False) -> np.ndarray:
        """转换为 16-bit BGR（仅 RAW16 保持 16-bit 精度，其它格式升位）。"""
        if self.img_type == AsiImgType.RAW16:
            if self.is_color and self.bayer_pattern is not None:
                bgr16 = demosaic_bayer(self.data, self.bayer_pattern)
            else:
                bgr16 = cv2.cvtColor(self.data, cv2.COLOR_GRAY2BGR)
        else:
            bgr16 = self.to_bgr8().astype(np.uint16) << 8
        return gray_world_white_balance(bgr16) if gray_world else bgr16

    def to_bgr8(self, *, auto_stretch: bool = False, gray_world: bool = False) -> np.ndarray:
        """转换为 8-bit BGR 图像（供 OpenCV 显示、预览图保存等使用）。"""
        if self.img_type == AsiImgType.RAW16:
            if self.is_color and self.bayer_pattern is not None:
                bgr16 = demosaic_bayer(self.data, self.bayer_pattern)
            else:
                bgr16 = cv2.cvtColor(self.data, cv2.COLOR_GRAY2BGR)
            if gray_world:
                # 先在 16-bit 上做白平衡再降到 8-bit，避免放大 8-bit 量化台阶
                bgr16 = gray_world_white_balance(bgr16)
            if auto_stretch:
                return stretch_to_u8(bgr16)
            return (bgr16 >> 8).astype(np.uint8)

        if self.img_type == AsiImgType.RGB24:
            # ZWO SDK 的 ASI_IMG_RGB24 实际通道顺序为 BGR（用 WB_R/WB_B 调制实机验证）
            img = self.data
        elif self.img_type == AsiImgType.RAW8:
            if self.is_color and self.bayer_pattern is not None:
                img = demosaic_bayer(self.data, self.bayer_pattern)
            else:
                img = cv2.cvtColor(self.data, cv2.COLOR_GRAY2BGR)
        else:
            # Y8 灰度
            img = cv2.cvtColor(self.data, cv2.COLOR_GRAY2BGR)
        if gray_world:
            img = gray_world_white_balance(img)
        elif img is self.data:
            img = img.copy()  # RGB24 直接输出时不要把帧缓冲本身交出去
        return stretch_to_u8(img) if auto_stretch else img


# --------------------------------------------------------------------------- 图像处理与保存工具

def demosaic_bayer(raw: np.ndarray, pattern: AsiBayerPattern) -> np.ndarray:
    """将单通道 Bayer RAW（uint8 或 uint16）去马赛克为 BGR 图像。"""
    if raw.ndim != 2:
        raise AsiConfigError("去马赛克输入必须为二维单通道数组，当前 shape=%r" % (raw.shape,))
    code = _BAYER_TO_CV2_CODE[AsiBayerPattern(pattern)]
    return cv2.cvtColor(raw, code)


def stretch_to_u8(img: np.ndarray, low_pct: float = 0.5, high_pct: float = 99.5) -> np.ndarray:
    """线性百分位对比度拉伸到 uint8（适合暗场景/16-bit RAW 预览）。"""
    sample = img.ravel()
    if sample.size > 1_000_000:
        sample = sample[:: max(1, sample.size // 500_000)]
    lo, hi = np.percentile(sample, [low_pct, high_pct])
    if hi <= lo:
        if img.dtype == np.uint16:
            return (img >> 8).astype(np.uint8)
        return img.astype(np.uint8, copy=True)
    scaled = (img.astype(np.float32) - float(lo)) * (255.0 / float(hi - lo))
    return np.clip(scaled, 0.0, 255.0).astype(np.uint8)


GRAY_WORLD_MAX_GAIN = 8.0


def gray_world_white_balance(img: np.ndarray) -> np.ndarray:
    """按灰度世界假设做软件白平衡（BGR，uint8 或 uint16，返回同类型）。

    相机的 ``WB_R`` / ``WB_B`` 是直接乘在 RAW 数据上的硬件系数（系数 = WB/99，
    99 即不衰减），出厂默认值（ASI1600MC / ASI533MC Pro 均为 52 / 95）只压低红、蓝
    通道，未必适合现场光源，直接去马赛克的预览会偏色（室内灯光下实测偏青）。
    本函数把三通道均值拉到同一个亮度上，只用于让预览图观感自然；单通道缩放倍数
    限制在 ``1/GRAY_WORLD_MAX_GAIN ~ GRAY_WORLD_MAX_GAIN``，避免暗场里某通道
    接近 0 时把噪声放大成假色。
    """
    if img.ndim != 3 or img.shape[2] != 3 or img.dtype not in (np.uint8, np.uint16):
        raise AsiConfigError(
            "白平衡输入必须是 3 通道 uint8/uint16 BGR 图像，当前 shape=%r dtype=%s"
            % (img.shape, img.dtype)
        )
    # 抽样估计通道均值：16MP 的三通道图取 1/16 像素足够，快一个量级
    sample = img[::4, ::4].reshape(-1, 3).astype(np.float64)
    means = sample.mean(axis=0)
    target = float(means.mean())
    if target <= 0.0:
        return img.copy()
    scales = np.ones(3, dtype=np.float32)
    for ch in range(3):
        if means[ch] > 0.0:
            scales[ch] = float(np.clip(target / means[ch], 1.0 / GRAY_WORLD_MAX_GAIN, GRAY_WORLD_MAX_GAIN))
    max_val = float(np.iinfo(img.dtype).max)
    balanced = np.clip(img.astype(np.float32) * scales, 0.0, max_val)
    return balanced.astype(img.dtype)


def save_frame(
    frame: CaptureFrame,
    path: Union[str, Path],
    *,
    demosaic: bool = False,
    auto_stretch: bool = False,
    gray_world: bool = False,
    jpeg_quality: int = 92,
) -> Path:
    """将采集帧保存到磁盘（支持 .png/.tif/.tiff/.jpg/.jpeg/.npy）。

    ``gray_world`` / ``auto_stretch`` 只作用于彩色（去马赛克）输出；原始 Bayer RAW
    （未指定 ``demosaic`` 的 .png/.tif 与 ``.npy``）永远是相机的原始数据，
    给了 ``auto_stretch`` 也不会被换成 8-bit 彩色图。
    """
    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    ext = out.suffix.lower()

    if ext == ".npy":
        np.save(str(out), frame.data)
        return out

    if ext in (".jpg", ".jpeg"):
        img = frame.to_bgr8(auto_stretch=auto_stretch, gray_world=gray_world)
        ok = cv2.imwrite(str(out), img, [int(cv2.IMWRITE_JPEG_QUALITY), int(jpeg_quality)])
        if not ok:
            raise OSError("写入图像失败: %s" % out)
        return out

    if ext in (".png", ".tif", ".tiff", ".bmp"):
        if demosaic and frame.img_type == AsiImgType.RAW16 and not auto_stretch:
            img = frame.to_bgr16(gray_world=gray_world)          # 16-bit 彩色
        elif demosaic and frame.img_type in (AsiImgType.RAW16, AsiImgType.RAW8):
            img = frame.to_bgr8(auto_stretch=auto_stretch, gray_world=gray_world)  # 8-bit 彩色
        elif frame.img_type == AsiImgType.RGB24:
            img = frame.to_bgr8(auto_stretch=auto_stretch, gray_world=gray_world)
        else:
            img = frame.data                                      # 原始 RAW，不做任何处理
        if ext == ".bmp" and img.dtype == np.uint16:
            img = (img >> 8).astype(np.uint8)
        ok = cv2.imwrite(str(out), img)
        if not ok:
            raise OSError("写入图像失败: %s" % out)
        return out

    raise AsiConfigError("不支持的输出文件后缀 %r（支持 .png/.tif/.jpg/.npy）" % (ext,))


# --------------------------------------------------------------------------- SDK 加载与权限诊断

def _check_usb_permission_issue() -> Optional[str]:
    """检测本机是否挂有 ZWO USB 设备但当前用户无读写权限。"""
    sys_usb = Path("/sys/bus/usb/devices")
    if not sys_usb.is_dir():
        return None
    for dev in sys_usb.iterdir():
        vid_file = dev / "idVendor"
        if not vid_file.is_file():
            continue
        try:
            vid = vid_file.read_text(encoding="ascii", errors="ignore").strip().lower()
        except OSError:
            continue
        if vid != ZWO_USB_VID:
            continue
        try:
            bus = int((dev / "busnum").read_text(encoding="ascii").strip())
            num = int((dev / "devnum").read_text(encoding="ascii").strip())
        except (OSError, ValueError):
            continue
        node = "/dev/bus/usb/%03d/%03d" % (bus, num)
        if os.path.exists(node) and not os.access(node, os.R_OK | os.W_OK):
            return node
    return None


def _error_name(code: int) -> str:
    try:
        return "ASI_ERROR_%s(%d)" % (AsiErrorCode(code).name, code)
    except ValueError:
        return "ASI_ERROR_UNKNOWN(%d)" % code


def _check_rc(rc: int, action: str) -> None:
    if rc == AsiErrorCode.SUCCESS:
        return
    if rc == AsiErrorCode.TIMEOUT:
        raise AsiTimeoutError("%s 超时: %s" % (action, _error_name(rc)), error_code=rc)
    if rc == AsiErrorCode.CAMERA_REMOVED:
        denied_node = _check_usb_permission_issue()
        if denied_node:
            raise AsiPermissionError(
                "%s 失败（%s）：当前用户无权读写 %s，请执行 sudo ./deploy/install-asi-sdk.sh 安装 udev 规则"
                % (action, _error_name(rc), denied_node),
                error_code=rc,
            )
    if rc in (
        AsiErrorCode.INVALID_SIZE,
        AsiErrorCode.INVALID_IMGTYPE,
        AsiErrorCode.OUTOF_BOUNDARY,
        AsiErrorCode.INVALID_CONTROL_TYPE,
        AsiErrorCode.INVALID_MODE,
    ):
        raise AsiConfigError("%s 参数非法: %s" % (action, _error_name(rc)), error_code=rc)
    raise AsiError("%s 失败: %s" % (action, _error_name(rc)), error_code=rc)


def find_sdk_library(lib_path: Optional[Union[str, Path]] = None) -> str:
    """查找 libASICamera2 动态库路径或名称。"""
    candidates: List[str] = []
    if lib_path is not None:
        p = str(lib_path)
        if not os.path.exists(p):
            raise AsiSdkNotFoundError("指定的 ASI SDK 动态库不存在: %s" % p)
        return p
    env_p = os.environ.get(DEFAULT_LIB_ENV)
    if env_p:
        candidates.append(env_p)
    candidates.extend([
        "/usr/local/lib/libASICamera2.so",
        "/usr/lib/libASICamera2.so",
        "/usr/lib/aarch64-linux-gnu/libASICamera2.so",
    ])
    for c in candidates:
        if os.path.exists(c):
            return c
    found = ctypes.util.find_library("ASICamera2")
    if found:
        return found
    return "libASICamera2.so"


class AsiSdk:
    """对 libASICamera2.so 的薄 ctypes 封装（配置完整 argtypes/restype）。"""

    def __init__(self, lib: Any, lib_path: str = "<injected>") -> None:
        self.lib = lib
        self.lib_path = lib_path
        self._configure_signatures()

    @classmethod
    def load(cls, lib_path: Optional[Union[str, Path]] = None) -> "AsiSdk":
        target = find_sdk_library(lib_path)
        try:
            lib = ctypes.CDLL(target)
        except OSError as exc:
            raise AsiSdkNotFoundError(
                "无法加载 ZWO ASI SDK 动态库 (%s): %s。请先运行 sudo ./deploy/install-asi-sdk.sh 部署。"
                % (target, exc)
            ) from exc
        return cls(lib, lib_path=target)

    def _bind(self, name: str, argtypes: Sequence[Any], restype: Any) -> None:
        fn = getattr(self.lib, name, None)
        if fn is None:
            return
        try:
            fn.argtypes = list(argtypes)
            fn.restype = restype
        except AttributeError:
            # 单元测试传入 Python 模拟对象时允许跳过 ctypes 属性设置
            pass

    def _configure_signatures(self) -> None:
        c_int = ctypes.c_int
        c_long = ctypes.c_long
        c_void_p = ctypes.c_void_p
        p_int = ctypes.POINTER(c_int)
        p_long = ctypes.POINTER(c_long)

        self._bind("ASIGetSDKVersion", [], ctypes.c_char_p)
        self._bind("ASIGetNumOfConnectedCameras", [], c_int)
        self._bind("ASIGetCameraProperty", [ctypes.POINTER(AsiCameraInfoStruct), c_int], c_int)
        self._bind("ASIGetCameraPropertyByID", [c_int, ctypes.POINTER(AsiCameraInfoStruct)], c_int)
        self._bind("ASIOpenCamera", [c_int], c_int)
        self._bind("ASIInitCamera", [c_int], c_int)
        self._bind("ASICloseCamera", [c_int], c_int)
        self._bind("ASIGetNumOfControls", [c_int, p_int], c_int)
        self._bind("ASIGetControlCaps", [c_int, c_int, ctypes.POINTER(AsiControlCapsStruct)], c_int)
        self._bind("ASIGetControlValue", [c_int, c_int, p_long, p_int], c_int)
        self._bind("ASISetControlValue", [c_int, c_int, c_long, c_int], c_int)
        self._bind("ASISetROIFormat", [c_int, c_int, c_int, c_int, c_int], c_int)
        self._bind("ASIGetROIFormat", [c_int, p_int, p_int, p_int, p_int], c_int)
        self._bind("ASISetStartPos", [c_int, c_int, c_int], c_int)
        self._bind("ASIGetStartPos", [c_int, p_int, p_int], c_int)
        self._bind("ASIGetDroppedFrames", [c_int, p_int], c_int)
        self._bind("ASIDisableDarkSubtract", [c_int], c_int)
        self._bind("ASIStartVideoCapture", [c_int], c_int)
        self._bind("ASIStopVideoCapture", [c_int], c_int)
        self._bind("ASIGetVideoData", [c_int, c_void_p, c_long, c_int], c_int)
        self._bind("ASIStartExposure", [c_int, c_int], c_int)
        self._bind("ASIStopExposure", [c_int], c_int)
        self._bind("ASIGetExpStatus", [c_int, p_int], c_int)
        self._bind("ASIGetDataAfterExp", [c_int, c_void_p, c_long], c_int)
        self._bind("ASIGetSerialNumber", [c_int, ctypes.POINTER(AsiIdStruct)], c_int)
        self._bind("ASIGetID", [c_int, ctypes.POINTER(AsiIdStruct)], c_int)
        self._bind("ASIGetGainOffset", [c_int, p_int, p_int, p_int, p_int], c_int)
        self._bind("ASIGetLMHGainOffset", [c_int, p_int, p_int, p_int, p_int], c_int)

    def get_sdk_version(self) -> str:
        raw = self.lib.ASIGetSDKVersion()
        if isinstance(raw, bytes):
            return raw.decode("utf-8", errors="replace")
        return str(raw)

    def get_num_connected_cameras(self) -> int:
        return int(self.lib.ASIGetNumOfConnectedCameras())

    def get_camera_property(self, index: int) -> CameraInfo:
        info = AsiCameraInfoStruct()
        rc = int(self.lib.ASIGetCameraProperty(ctypes.byref(info), int(index)))
        _check_rc(rc, "ASIGetCameraProperty(index=%d)" % index)
        return CameraInfo.from_struct(info, index=index)


def list_cameras(
    *,
    lib_path: Optional[Union[str, Path]] = None,
    sdk: Optional[AsiSdk] = None,
) -> List[CameraInfo]:
    """枚举所有已连接的 ZWO ASI 相机。"""
    s = sdk if sdk is not None else AsiSdk.load(lib_path)
    n = s.get_num_connected_cameras()
    return [s.get_camera_property(i) for i in range(n)]


# --------------------------------------------------------------------------- 高层相机类

class AsiCamera:
    """ZWO ASI 相机高层控制接口（支持 with 上下文管理）。"""

    def __init__(
        self,
        sdk: AsiSdk,
        info: CameraInfo,
        *,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        self._sdk = sdk
        self._info = info
        self._clock = clock
        self._sleep = sleep
        self._opened = False
        self._video_active = False
        self._controls: Dict[int, ControlCaps] = {}
        self._serial_number: Optional[str] = None
        self._roi: Optional[RoiFormat] = None

    @classmethod
    def open(
        cls,
        index: int = 0,
        *,
        name: Optional[str] = None,
        serial: Optional[str] = None,
        lib_path: Optional[Union[str, Path]] = None,
        sdk: Optional[AsiSdk] = None,
        disable_dark_subtract: bool = True,
        bandwidth: Optional[int] = DEFAULT_BANDWIDTH_PCT,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
    ) -> "AsiCamera":
        """发现、打开并初始化 ZWO ASI 相机。

        ``bandwidth`` 是打开后写入相机的 USB 带宽上限（%）。默认
        ``DEFAULT_BANDWIDTH_PCT``（80）：相机出厂默认的 100% 在本机上会让
        ASI1600MC 满幅 RAW16 静拍每次都失败；传 ``None`` 则沿用相机当前值。
        """
        s = sdk if sdk is not None else AsiSdk.load(lib_path)
        cameras = list_cameras(sdk=s)
        if not cameras:
            raise AsiCameraNotFoundError("未检测到任何 ZWO ASI 相机，请检查 USB 连接与电源。")

        selected: Optional[CameraInfo] = None
        if serial is not None:
            want_sn = serial.strip().lower()
            seen_any_serial = False
            for cam_info in cameras:
                candidate = cls(s, cam_info, clock=clock, sleep=sleep)
                candidate._open_and_init(
                    disable_dark_subtract=disable_dark_subtract, bandwidth=bandwidth
                )
                seen_any_serial = seen_any_serial or bool(candidate.serial_number)
                if (candidate.serial_number or "").lower() == want_sn:
                    return candidate
                candidate.close()
            if not seen_any_serial:
                # 部分机型不返回序列号（ASI1600MC 实机：ASIGetSerialNumber 报错）
                raise AsiCameraNotFoundError(
                    "已连接的相机不返回序列号，无法按序列号 %s 选择；请改用 index= 或 name=（已连接: %s）。"
                    % (serial, ", ".join(c.name for c in cameras))
                )
            raise AsiCameraNotFoundError(
                "未找到序列号为 %s 的 ZWO ASI 相机（已连接: %s）。"
                % (serial, ", ".join(c.name for c in cameras))
            )

        if name is not None:
            want_name = name.strip().lower()
            for cam_info in cameras:
                if want_name in cam_info.name.lower():
                    selected = cam_info
                    break
            if selected is None:
                avail = ", ".join(c.name for c in cameras)
                raise AsiCameraNotFoundError("未找到名称包含 %r 的相机（已连接: %s）。" % (name, avail))
        else:
            if index < 0 or index >= len(cameras):
                raise AsiCameraNotFoundError(
                    "相机索引 %d 越界（共检测到 %d 台相机）。" % (index, len(cameras))
                )
            selected = cameras[index]

        cam = cls(s, selected, clock=clock, sleep=sleep)
        cam._open_and_init(disable_dark_subtract=disable_dark_subtract, bandwidth=bandwidth)
        return cam

    def _open_and_init(
        self,
        *,
        disable_dark_subtract: bool = True,
        bandwidth: Optional[int] = None,
    ) -> None:
        cid = self._info.camera_id
        rc = int(self._sdk.lib.ASIOpenCamera(cid))
        _check_rc(rc, "ASIOpenCamera(id=%d)" % cid)
        self._opened = True
        try:
            rc = int(self._sdk.lib.ASIInitCamera(cid))
            _check_rc(rc, "ASIInitCamera(id=%d)" % cid)
            if disable_dark_subtract and hasattr(self._sdk.lib, "ASIDisableDarkSubtract"):
                self._sdk.lib.ASIDisableDarkSubtract(cid)
            self._load_controls()
            if bandwidth is not None and self.has_control(AsiControlType.BANDWIDTHOVERLOAD):
                self.set_bandwidth(bandwidth, auto=False)
            self._serial_number = self._read_serial_number()
            self._roi = self.get_roi()
        except Exception:
            self.close()
            raise

    def _require_open(self) -> int:
        if not self._opened:
            raise AsiError("相机已关闭或尚未打开。", error_code=int(AsiErrorCode.CAMERA_CLOSED))
        return self._info.camera_id

    def _load_controls(self) -> None:
        cid = self._require_open()
        num = ctypes.c_int(0)
        rc = int(self._sdk.lib.ASIGetNumOfControls(cid, ctypes.byref(num)))
        _check_rc(rc, "ASIGetNumOfControls")
        caps_map: Dict[int, ControlCaps] = {}
        for idx in range(num.value):
            c = AsiControlCapsStruct()
            rc = int(self._sdk.lib.ASIGetControlCaps(cid, idx, ctypes.byref(c)))
            _check_rc(rc, "ASIGetControlCaps(idx=%d)" % idx)
            cap = ControlCaps.from_struct(c)
            caps_map[cap.control_type] = cap
        self._controls = caps_map

    def _read_serial_number(self) -> Optional[str]:
        if not hasattr(self._sdk.lib, "ASIGetSerialNumber"):
            return None
        cid = self._require_open()
        sn = AsiIdStruct()
        rc = int(self._sdk.lib.ASIGetSerialNumber(cid, ctypes.byref(sn)))
        if rc != AsiErrorCode.SUCCESS:
            return None
        return "".join("%02x" % b for b in sn.id)

    def __enter__(self) -> "AsiCamera":
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()

    def close(self) -> None:
        """安全停止视频采集并关闭相机（幂等）。"""
        if not self._opened:
            return
        cid = self._info.camera_id
        try:
            if self._video_active:
                try:
                    self._sdk.lib.ASIStopVideoCapture(cid)
                finally:
                    self._video_active = False
        finally:
            self._opened = False
            self._sdk.lib.ASICloseCamera(cid)

    # ------------------------------------------------------------------ 基本属性

    @property
    def info(self) -> CameraInfo:
        return self._info

    @property
    def sdk_version(self) -> str:
        return self._sdk.get_sdk_version()

    @property
    def serial_number(self) -> Optional[str]:
        return self._serial_number

    @property
    def is_open(self) -> bool:
        return self._opened

    @property
    def is_video_active(self) -> bool:
        return self._video_active

    @property
    def control_caps(self) -> Dict[int, ControlCaps]:
        return dict(self._controls)

    # ------------------------------------------------------------------ 控制项读写

    def has_control(self, control_type: Union[int, AsiControlType]) -> bool:
        return int(control_type) in self._controls

    def get_control(self, control_type: Union[int, AsiControlType]) -> Tuple[int, bool]:
        cid = self._require_open()
        ct = int(control_type)
        val = ctypes.c_long(0)
        b_auto = ctypes.c_int(0)
        rc = int(self._sdk.lib.ASIGetControlValue(cid, ct, ctypes.byref(val), ctypes.byref(b_auto)))
        _check_rc(rc, "ASIGetControlValue(type=%d)" % ct)
        return int(val.value), bool(b_auto.value)

    def set_control(
        self,
        control_type: Union[int, AsiControlType],
        value: int,
        *,
        auto: bool = False,
    ) -> Tuple[int, bool]:
        cid = self._require_open()
        ct = int(control_type)
        cap = self._controls.get(ct)
        if cap is None:
            raise AsiConfigError("当前相机不支持控制项 %r" % (control_type,))
        if not cap.is_writable:
            raise AsiConfigError("控制项 %s 为只读，无法写入" % cap.name)
        if auto and not cap.is_auto_supported:
            raise AsiConfigError("控制项 %s 不支持自动模式" % cap.name)
        ival = int(value)
        if ival < cap.min_value or ival > cap.max_value:
            raise AsiConfigError(
                "控制项 %s 值 %d 超出允许范围 [%d, %d]"
                % (cap.name, ival, cap.min_value, cap.max_value)
            )
        rc = int(self._sdk.lib.ASISetControlValue(cid, ct, ival, 1 if auto else 0))
        _check_rc(rc, "ASISetControlValue(%s=%d, auto=%s)" % (cap.name, ival, auto))
        return self.get_control(ct)

    def get_all_controls(self) -> List[ControlState]:
        result: List[ControlState] = []
        for ct, cap in self._controls.items():
            val, is_auto = self.get_control(ct)
            result.append(ControlState(caps=cap, value=val, auto=is_auto))
        return result

    def set_exposure_us(self, exposure_us: int, *, auto: bool = False) -> int:
        val, _ = self.set_control(AsiControlType.EXPOSURE, int(exposure_us), auto=auto)
        return val

    def set_exposure_ms(self, exposure_ms: float, *, auto: bool = False) -> int:
        if not math.isfinite(exposure_ms) or exposure_ms <= 0:
            raise AsiConfigError("曝光时间必须大于 0 ms，当前: %r" % (exposure_ms,))
        return self.set_exposure_us(int(round(exposure_ms * 1000.0)), auto=auto)

    def get_exposure_us(self) -> int:
        val, _ = self.get_control(AsiControlType.EXPOSURE)
        return val

    def set_gain(self, gain: int, *, auto: bool = False) -> int:
        val, _ = self.set_control(AsiControlType.GAIN, int(gain), auto=auto)
        return val

    def get_gain(self) -> int:
        val, _ = self.get_control(AsiControlType.GAIN)
        return val

    def set_offset(self, offset: int) -> int:
        val, _ = self.set_control(AsiControlType.OFFSET, int(offset), auto=False)
        return val

    def get_offset(self) -> int:
        val, _ = self.get_control(AsiControlType.OFFSET)
        return val

    def set_white_balance(
        self,
        wb_r: Optional[int] = None,
        wb_b: Optional[int] = None,
        *,
        auto: bool = False,
    ) -> Tuple[Optional[int], Optional[int]]:
        """设置硬件白平衡 ``WB_R`` / ``WB_B``（任一参数为 ``None`` 则该通道不动）。

        注意：这两个系数直接乘在相机输出的 RAW 数据上，系数 = WB / 99，99 即不衰减；
        出厂默认 52 / 95 会把 RAW 里的红像素压到 52%、蓝像素压到 95%。做亮度/弱光
        测量（如激光线提取）想用满各通道动态范围时，设 ``(99, 99)``。
        """
        r_out: Optional[int] = None
        b_out: Optional[int] = None
        if wb_r is not None and self.has_control(AsiControlType.WB_R):
            r_out, _ = self.set_control(AsiControlType.WB_R, int(wb_r), auto=auto)
        if wb_b is not None and self.has_control(AsiControlType.WB_B):
            b_out, _ = self.set_control(AsiControlType.WB_B, int(wb_b), auto=auto)
        return r_out, b_out

    def set_bandwidth(self, percent: int, *, auto: bool = False) -> int:
        val, _ = self.set_control(AsiControlType.BANDWIDTHOVERLOAD, int(percent), auto=auto)
        return val

    def set_flip(self, flip: Union[int, AsiFlipStatus]) -> int:
        val, _ = self.set_control(AsiControlType.FLIP, int(AsiFlipStatus(flip)), auto=False)
        return val

    def get_temperature_c(self) -> Optional[float]:
        if not self.has_control(AsiControlType.TEMPERATURE):
            return None
        val, _ = self.get_control(AsiControlType.TEMPERATURE)
        return val / 10.0

    def set_cooler(self, enabled: bool, *, target_temp_c: Optional[int] = None) -> None:
        if not self._info.is_cooler_cam:
            raise AsiConfigError("当前相机不支持制冷控制")
        if target_temp_c is not None and self.has_control(AsiControlType.TARGET_TEMP):
            self.set_control(AsiControlType.TARGET_TEMP, int(target_temp_c))
        if self.has_control(AsiControlType.COOLER_ON):
            self.set_control(AsiControlType.COOLER_ON, 1 if enabled else 0)

    def get_cooler_status(self) -> Optional[Dict[str, Any]]:
        if not self._info.is_cooler_cam:
            return None
        out: Dict[str, Any] = {"temperature_c": self.get_temperature_c()}
        if self.has_control(AsiControlType.COOLER_ON):
            out["cooler_on"] = bool(self.get_control(AsiControlType.COOLER_ON)[0])
        if self.has_control(AsiControlType.TARGET_TEMP):
            out["target_temp_c"] = self.get_control(AsiControlType.TARGET_TEMP)[0]
        if self.has_control(AsiControlType.COOLER_POWER_PERC):
            out["cooler_power_pct"] = self.get_control(AsiControlType.COOLER_POWER_PERC)[0]
        return out

    def get_gain_offset_presets(self) -> Optional[Dict[str, int]]:
        if not hasattr(self._sdk.lib, "ASIGetGainOffset"):
            return None
        cid = self._require_open()
        o_hdr = ctypes.c_int(0)
        o_ug = ctypes.c_int(0)
        g_lrn = ctypes.c_int(0)
        o_lrn = ctypes.c_int(0)
        rc = int(
            self._sdk.lib.ASIGetGainOffset(
                cid,
                ctypes.byref(o_hdr),
                ctypes.byref(o_ug),
                ctypes.byref(g_lrn),
                ctypes.byref(o_lrn),
            )
        )
        if rc != AsiErrorCode.SUCCESS:
            return None
        return {
            "offset_highest_dr": int(o_hdr.value),
            "offset_unity_gain": int(o_ug.value),
            "gain_lowest_rn": int(g_lrn.value),
            "offset_lowest_rn": int(o_lrn.value),
        }

    # ------------------------------------------------------------------ ROI 与图像格式

    def get_roi(self) -> RoiFormat:
        cid = self._require_open()
        w = ctypes.c_int(0)
        h = ctypes.c_int(0)
        b = ctypes.c_int(1)
        t = ctypes.c_int(0)
        rc = int(self._sdk.lib.ASIGetROIFormat(cid, ctypes.byref(w), ctypes.byref(h), ctypes.byref(b), ctypes.byref(t)))
        _check_rc(rc, "ASIGetROIFormat")
        sx = ctypes.c_int(0)
        sy = ctypes.c_int(0)
        rc2 = int(self._sdk.lib.ASIGetStartPos(cid, ctypes.byref(sx), ctypes.byref(sy)))
        _check_rc(rc2, "ASIGetStartPos")
        roi = RoiFormat(
            width=int(w.value),
            height=int(h.value),
            bin=int(b.value),
            img_type=AsiImgType(int(t.value)),
            start_x=int(sx.value),
            start_y=int(sy.value),
        )
        self._roi = roi
        return roi

    def set_roi(
        self,
        width: Optional[int] = None,
        height: Optional[int] = None,
        *,
        bin: int = 1,
        img_type: Union[AsiImgType, str, int] = AsiImgType.RAW16,
        start_x: Optional[int] = None,
        start_y: Optional[int] = None,
    ) -> RoiFormat:
        """设置 ROI 尺寸、Binning、图像格式与起点位置。"""
        cid = self._require_open()
        if self._video_active:
            raise AsiConfigError("视频采集运行中不能修改 ROI，请先调用 stop_video()。")

        fmt = AsiImgType.parse(img_type)
        if self._info.supported_bins and bin not in self._info.supported_bins:
            raise AsiConfigError(
                "不支持 bin=%d，当前相机支持: %r" % (bin, self._info.supported_bins)
            )
        if self._info.supported_formats and fmt not in self._info.supported_formats:
            raise AsiConfigError(
                "不支持格式 %s，当前相机支持: %r"
                % (fmt.name, [f.name for f in self._info.supported_formats])
            )

        max_w = self._info.max_width // bin
        max_h = self._info.max_height // bin
        w = (max_w // 8) * 8 if width is None else int(width)
        h = (max_h // 2) * 2 if height is None else int(height)

        if w <= 0 or h <= 0:
            raise AsiConfigError("ROI 宽高必须大于 0，当前: %dx%d" % (w, h))
        if w % 8 != 0:
            raise AsiConfigError("ROI 宽度必须是 8 的整数倍，当前 width=%d" % w)
        if h % 2 != 0:
            raise AsiConfigError("ROI 高度必须是 2 的整数倍，当前 height=%d" % h)
        if w > max_w or h > max_h:
            raise AsiConfigError(
                "ROI %dx%d 超出 bin=%d 下的最大分辨率 %dx%d" % (w, h, bin, max_w, max_h)
            )

        rc = int(self._sdk.lib.ASISetROIFormat(cid, w, h, int(bin), int(fmt)))
        _check_rc(rc, "ASISetROIFormat(%dx%d bin=%d %s)" % (w, h, bin, fmt.name))

        if start_x is not None or start_y is not None:
            sx = 0 if start_x is None else int(start_x)
            sy = 0 if start_y is None else int(start_y)
            if sx < 0 or sy < 0 or sx + w > max_w or sy + h > max_h:
                raise AsiConfigError(
                    "ROI 起点 (%d, %d) + 尺寸 (%d, %d) 超出范围 %dx%d"
                    % (sx, sy, w, h, max_w, max_h)
                )
            rc_pos = int(self._sdk.lib.ASISetStartPos(cid, sx, sy))
            _check_rc(rc_pos, "ASISetStartPos(%d, %d)" % (sx, sy))

        return self.get_roi()

    def _allocate_buffer(self, roi: RoiFormat) -> np.ndarray:
        if roi.img_type == AsiImgType.RAW16:
            return np.empty((roi.height, roi.width), dtype=np.uint16)
        if roi.img_type == AsiImgType.RGB24:
            return np.empty((roi.height, roi.width, 3), dtype=np.uint8)
        return np.empty((roi.height, roi.width), dtype=np.uint8)

    def _build_frame(
        self,
        buf: np.ndarray,
        roi: RoiFormat,
        *,
        elapsed_s: float,
        mode: str,
    ) -> CaptureFrame:
        exp_us = self.get_exposure_us() if self.has_control(AsiControlType.EXPOSURE) else 0
        gain = self.get_gain() if self.has_control(AsiControlType.GAIN) else 0
        offset = self.get_offset() if self.has_control(AsiControlType.OFFSET) else 0
        temp_c = self.get_temperature_c()
        return CaptureFrame(
            data=buf,
            width=roi.width,
            height=roi.height,
            bin=roi.bin,
            img_type=roi.img_type,
            is_color=self._info.is_color,
            bayer_pattern=self._info.bayer_pattern if self._info.is_color else None,
            exposure_us=exp_us,
            gain=gain,
            offset=offset,
            temperature_c=temp_c,
            timestamp=time.time(),
            elapsed_s=elapsed_s,
            mode=mode,
        )

    # ------------------------------------------------------------------ 单帧静拍（Snap）

    def capture_snap(
        self,
        exposure_us: Optional[int] = None,
        *,
        gain: Optional[int] = None,
        is_dark: bool = False,
        timeout_s: Optional[float] = None,
        poll_interval_s: float = DEFAULT_POLL_INTERVAL_S,
    ) -> CaptureFrame:
        """执行单帧曝光并读回完整图像数据。"""
        cid = self._require_open()
        if self._video_active:
            raise AsiConfigError("视频采集运行中不能调用 capture_snap()，请先 stop_video()。")

        if gain is not None:
            self.set_gain(gain, auto=False)
        if exposure_us is not None:
            cur_exp_us = self.set_exposure_us(exposure_us, auto=False)
        else:
            cur_exp_us = self.get_exposure_us()

        roi = self._roi if self._roi is not None else self.get_roi()
        buf = self._allocate_buffer(roi)

        if timeout_s is None:
            timeout_s = max(5.0, (cur_exp_us / 1_000_000.0) * 2.0 + 5.0)
        elif timeout_s <= 0:
            raise AsiConfigError("timeout_s 必须大于 0，当前: %r" % (timeout_s,))

        t0 = self._clock()
        rc = int(self._sdk.lib.ASIStartExposure(cid, 1 if is_dark else 0))
        _check_rc(rc, "ASIStartExposure")

        status = ctypes.c_int(int(AsiExposureStatus.WORKING))
        try:
            while True:
                rc = int(self._sdk.lib.ASIGetExpStatus(cid, ctypes.byref(status)))
                _check_rc(rc, "ASIGetExpStatus")
                st = AsiExposureStatus(status.value)
                if st == AsiExposureStatus.SUCCESS:
                    break
                if st == AsiExposureStatus.FAILED:
                    raise AsiExposureError("相机报告单帧曝光失败 (ASI_EXP_FAILED)")
                if st == AsiExposureStatus.IDLE:
                    raise AsiExposureError("曝光状态异常回到 IDLE")
                if self._clock() - t0 > timeout_s:
                    self._sdk.lib.ASIStopExposure(cid)
                    raise AsiTimeoutError(
                        "单帧曝光等待超时 (%.2f s，设定曝光 %.3f ms)"
                        % (timeout_s, cur_exp_us / 1000.0),
                        error_code=int(AsiErrorCode.TIMEOUT),
                    )
                self._sleep(poll_interval_s)
        except KeyboardInterrupt:
            self._sdk.lib.ASIStopExposure(cid)
            raise

        rc = int(
            self._sdk.lib.ASIGetDataAfterExp(
                cid,
                buf.ctypes.data_as(ctypes.c_void_p),
                int(buf.nbytes),
            )
        )
        _check_rc(rc, "ASIGetDataAfterExp")
        elapsed_s = self._clock() - t0
        return self._build_frame(buf, roi, elapsed_s=elapsed_s, mode="snap")

    def auto_expose(
        self,
        *,
        target_p50_ratio: float = 0.25,
        max_saturated_pct: float = 3.0,
        start_exposure_us: int = 20_000,
        min_exposure_us: Optional[int] = None,
        max_exposure_us: int = 2_000_000,
        max_iters: int = 6,
        tol: float = 0.25,
        gain: Optional[int] = None,
    ) -> Tuple[int, CaptureFrame]:
        """软件迭代自动曝光，返回 (最终曝光us, 最终帧)。

        按帧中位数（p50）逼近满量程的 ``target_p50_ratio``，并在过曝比例超限时回退。
        """
        exp_cap = self._controls.get(int(AsiControlType.EXPOSURE))
        lo = exp_cap.min_value if exp_cap else 32
        hi = exp_cap.max_value if exp_cap else 2_000_000_000
        if min_exposure_us is not None:
            lo = max(lo, int(min_exposure_us))
        hi = min(hi, int(max_exposure_us))
        if lo > hi:
            raise AsiConfigError("auto_expose 曝光上下限非法: [%d, %d]" % (lo, hi))

        if gain is not None:
            self.set_gain(gain, auto=False)

        exp_us = max(lo, min(hi, int(start_exposure_us)))
        frame: Optional[CaptureFrame] = None
        for _ in range(max(1, int(max_iters))):
            frame = self.capture_snap(exposure_us=exp_us)
            st = frame.stats()
            fs = float(frame.full_scale)
            target_val = fs * target_p50_ratio
            p50 = st["p50"]
            p95 = st["p95"]
            sat = st["saturated_pct"]

            # 既满足中位数容差，又不严重饱和 -> 收敛
            if sat <= max_saturated_pct and abs(p50 - target_val) <= target_val * tol:
                return exp_us, frame

            if sat > max_saturated_pct and p50 > target_val * 0.6:
                scale = 0.35 if sat > 20.0 else 0.5
            elif p50 <= fs * 0.005:
                # 极暗画面：用 p95 粗估或直接放大 4 倍
                if p95 > fs * 0.02:
                    scale = min(6.0, (fs * 0.6) / p95)
                else:
                    scale = 4.0
            else:
                scale = target_val / max(p50, 1.0)
                scale = max(0.2, min(5.0, scale))

            next_exp = int(round(exp_us * scale))
            next_exp = max(lo, min(hi, next_exp))
            if next_exp == exp_us:
                return exp_us, frame
            exp_us = next_exp

        assert frame is not None
        return exp_us, frame

    # ------------------------------------------------------------------ 视频流（Video）

    def start_video(self) -> None:
        cid = self._require_open()
        if self._video_active:
            return
        rc = int(self._sdk.lib.ASIStartVideoCapture(cid))
        _check_rc(rc, "ASIStartVideoCapture")
        self._video_active = True

    def stop_video(self) -> None:
        cid = self._require_open()
        if not self._video_active:
            return
        try:
            rc = int(self._sdk.lib.ASIStopVideoCapture(cid))
            _check_rc(rc, "ASIStopVideoCapture")
        finally:
            self._video_active = False

    def get_video_frame(self, *, timeout_ms: Optional[int] = None) -> CaptureFrame:
        cid = self._require_open()
        if not self._video_active:
            raise AsiConfigError("视频采集未启动，请先调用 start_video()。")
        roi = self._roi if self._roi is not None else self.get_roi()
        buf = self._allocate_buffer(roi)
        if timeout_ms is None:
            exp_ms = self.get_exposure_us() / 1000.0
            wait_ms = max(1000, int(round(exp_ms * 2.0 + 500.0)))
        else:
            wait_ms = int(timeout_ms)
        t0 = self._clock()
        rc = int(
            self._sdk.lib.ASIGetVideoData(
                cid,
                buf.ctypes.data_as(ctypes.c_void_p),
                int(buf.nbytes),
                wait_ms,
            )
        )
        _check_rc(rc, "ASIGetVideoData(wait_ms=%d)" % wait_ms)
        elapsed_s = self._clock() - t0
        return self._build_frame(buf, roi, elapsed_s=elapsed_s, mode="video")

    def get_dropped_frames(self) -> int:
        cid = self._require_open()
        dropped = ctypes.c_int(0)
        rc = int(self._sdk.lib.ASIGetDroppedFrames(cid, ctypes.byref(dropped)))
        _check_rc(rc, "ASIGetDroppedFrames")
        return int(dropped.value)


# --------------------------------------------------------------------------- CLI 子命令

def _print_camera_summary(info: CameraInfo) -> None:
    fmts = ", ".join(f.name for f in info.supported_formats)
    bins = ", ".join(str(b) for b in info.supported_bins)
    color_str = "彩色 (%s)" % info.bayer_pattern.label if info.is_color else "黑白"
    usb_str = "USB3" if (info.is_usb3_camera and info.is_usb3_host) else "USB2"
    print("[%d] %s (CameraID=%d)" % (info.index, info.name, info.camera_id))
    print("    分辨率 : %d x %d | 像元 %.2f um | %d-bit | %s" % (
        info.max_width, info.max_height, info.pixel_size_um, info.bit_depth, color_str))
    print("    接口   : %s (相机USB3=%s, 主机USB3=%s) | 制冷=%s | 触发=%s" % (
        usb_str, info.is_usb3_camera, info.is_usb3_host, info.is_cooler_cam, info.is_trigger_cam))
    print("    支持   : Bin=[%s] | Format=[%s]" % (bins, fmts))


def cmd_list(args: argparse.Namespace) -> int:
    sdk = AsiSdk.load(args.lib)
    print("ASI SDK: %s (%s)" % (sdk.get_sdk_version(), sdk.lib_path))
    cams = list_cameras(sdk=sdk)
    if not cams:
        print("未检测到任何已连接的 ZWO ASI 相机。")
        return 1
    for info in cams:
        _print_camera_summary(info)
    return 0


def cmd_info(args: argparse.Namespace) -> int:
    with _open_camera(args) as cam:
        print("ASI SDK  : %s" % cam.sdk_version)
        _print_camera_summary(cam.info)
        if cam.serial_number:
            print("序列号   : %s" % cam.serial_number)
        else:
            print("序列号   : 无（该相机不返回序列号，只能用 --camera / --name 选择）")
        roi = cam.get_roi()
        print("当前 ROI : %dx%d @ (%d,%d) Bin%d %s" % (
            roi.width, roi.height, roi.start_x, roi.start_y, roi.bin, roi.img_type.name))
        if cam.has_control(AsiControlType.BANDWIDTHOVERLOAD):
            bw, bw_auto = cam.get_control(AsiControlType.BANDWIDTHOVERLOAD)
            if args.bandwidth is not None:
                print("带宽上限 : %d%%（打开相机时按 --bandwidth 默认值写入；90 以上本机大幅面采集会失败）" % bw)
            else:
                print("带宽上限 : %d%%%s（相机当前值；90 以上本机大幅面采集会失败）" % (
                    bw, " AUTO" if bw_auto else ""))
        _print_white_balance(*_read_white_balance(cam))
        temp_c = cam.get_temperature_c()
        if temp_c is not None:
            print("传感器温度: %.1f °C" % temp_c)
        presets = cam.get_gain_offset_presets()
        if presets:
            print("推荐增益 : HighestDR Offset=%d | UnityGain Offset=%d | LowestRN Gain=%d Offset=%d" % (
                presets["offset_highest_dr"],
                presets["offset_unity_gain"],
                presets["gain_lowest_rn"],
                presets["offset_lowest_rn"],
            ))
        cooler = cam.get_cooler_status()
        if cooler:
            print("制冷状态 : 温度=%.1f °C | 开关=%s | 目标=%s °C | 功率=%s%%" % (
                cooler.get("temperature_c") or 0.0,
                cooler.get("cooler_on"),
                cooler.get("target_temp_c"),
                cooler.get("cooler_power_pct"),
            ))
        print("控制项   :")
        for st in cam.get_all_controls():
            c = st.caps
            rw = "RW" if c.is_writable else "RO"
            auto_flag = " AUTO" if st.auto else ""
            print("  [%2d] %-24s = %-10d (%s, range=[%d, %d], def=%d%s)" % (
                c.control_type, c.name, st.value, rw, c.min_value, c.max_value, c.default_value, auto_flag))
    return 0


def _model_slug(name: str) -> str:
    """相机型号转成文件名片段：``ZWO ASI1600MC`` -> ``asi1600mc``。"""
    return "".join(ch for ch in name.lower().replace("zwo ", "") if ch.isalnum())


def _open_camera(args: argparse.Namespace) -> AsiCamera:
    """按 CLI 公共参数打开相机（``--bandwidth`` 在打开时即写入）。"""
    return AsiCamera.open(
        index=args.camera,
        name=args.name,
        serial=args.serial,
        lib_path=args.lib,
        bandwidth=args.bandwidth,
    )


def _exposure_us_from_args(args: argparse.Namespace) -> int:
    if args.exposure_us is not None:
        return int(args.exposure_us)
    return int(round(args.exposure_ms * 1000.0))


def _apply_common_capture_settings(cam: AsiCamera, args: argparse.Namespace) -> RoiFormat:
    fmt = AsiImgType.parse(args.format)
    roi = cam.set_roi(
        width=args.width,
        height=args.height,
        bin=args.bin,
        img_type=fmt,
        start_x=args.start_x,
        start_y=args.start_y,
    )
    if args.bandwidth is not None and cam.has_control(AsiControlType.BANDWIDTHOVERLOAD):
        cam.set_bandwidth(args.bandwidth, auto=False)
    if args.gain is not None:
        cam.set_gain(args.gain, auto=False)
    if args.offset is not None and cam.has_control(AsiControlType.OFFSET):
        cam.set_offset(args.offset)
    if args.wb_r is not None or args.wb_b is not None:
        cam.set_white_balance(args.wb_r, args.wb_b, auto=False)
    return roi


def _read_white_balance(cam: AsiCamera) -> Tuple[Optional[int], Optional[int]]:
    """读回当前硬件白平衡 (WB_R, WB_B)；相机没有这两项时为 (None, None)。"""
    wb_r = cam.get_control(AsiControlType.WB_R)[0] if cam.has_control(AsiControlType.WB_R) else None
    wb_b = cam.get_control(AsiControlType.WB_B)[0] if cam.has_control(AsiControlType.WB_B) else None
    return wb_r, wb_b


def _print_white_balance(wb_r: Optional[int], wb_b: Optional[int]) -> None:
    if wb_r is None and wb_b is None:
        return
    parts = []
    if wb_r is not None:
        parts.append("红像素 ×%.2f" % (wb_r / 99.0))
    if wb_b is not None:
        parts.append("蓝像素 ×%.2f" % (wb_b / 99.0))
    print("白平衡   : WB_R=%s WB_B=%s（硬件系数直接乘在 RAW 上：%s；99 = 不衰减）" % (
        wb_r if wb_r is not None else "-", wb_b if wb_b is not None else "-", "，".join(parts)))


def cmd_snap(args: argparse.Namespace) -> int:
    with _open_camera(args) as cam:
        roi = _apply_common_capture_settings(cam, args)

        if args.auto_exp:
            exp_us, frame = cam.auto_expose(
                target_p50_ratio=args.auto_target,
                start_exposure_us=_exposure_us_from_args(args),
                max_exposure_us=int(round(args.auto_max_ms * 1000.0)),
            )
        else:
            exp_us = _exposure_us_from_args(args)
            frame = cam.capture_snap(exposure_us=exp_us, timeout_s=args.timeout)

        wb_r, wb_b = _read_white_balance(cam)
        out_path = args.output
        if not out_path:
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            out_path = str(Path("captures") / ("%s_%s_%s.png" % (
                _model_slug(cam.info.name), roi.img_type.name.lower(), stamp)))

        saved = save_frame(
            frame,
            out_path,
            demosaic=args.demosaic,
            auto_stretch=args.stretch,
            gray_world=args.gray_world,
        )
        preview_saved: Optional[Path] = None
        if args.preview:
            preview_saved = save_frame(
                frame,
                args.preview,
                auto_stretch=args.stretch,
                gray_world=args.gray_world,
            )

    st = frame.stats()
    print("相机     : %s (SN=%s)" % (cam.info.name, cam.serial_number or "无"))
    print("格式/ROI : %dx%d Bin%d %s (Bayer=%s)" % (
        frame.width, frame.height, frame.bin, frame.img_type.name,
        frame.bayer_pattern.label if frame.bayer_pattern is not None else "Mono"))
    print("曝光/增益: %.3f ms (%d us) | Gain=%d | Offset=%d | 温度=%.1f °C" % (
        frame.exposure_us / 1000.0, frame.exposure_us, frame.gain, frame.offset,
        frame.temperature_c if frame.temperature_c is not None else float("nan")))
    _print_white_balance(wb_r, wb_b)
    print("耗时     : %.1f ms" % (frame.elapsed_s * 1000.0))
    print("像素统计 : min=%d max=%d mean=%.1f (%.1f%%) p50=%.1f p99=%.1f sat=%.2f%%" % (
        st["min"], st["max"], st["mean"], st["mean_pct"], st["p50"], st["p99"], st["saturated_pct"]))
    print("已保存   : %s" % saved)
    if preview_saved is not None:
        print("预览图   : %s" % preview_saved)
    return 0


_VIDEO_TIMEOUT_HINT = (
    "视频流中途超时。参考本机 ASI1600MC 实测：满幅和高 ROI（高度上千行）在帧周期短于约\n"
    "       100~150 ms 时，视频流在第 1~2 帧后中断，调低 --bandwidth 无效；RAW8 满幅曝光 >= 110 ms、\n"
    "       RAW16 满幅曝光 >= 150 ms 才稳定。高度 <= 512 行的 ROI（如 4656x512）不受此限。\n"
    "       短曝光取单帧请改用 snap。"
)


def steady_fps(stamps: Sequence[float]) -> Optional[float]:
    """由各帧到达时刻（秒）估算稳定帧率。

    首帧含启动延迟（ASI1600MC 实测比稳定周期多 0.3 s 左右），随后的第 1 个间隔
    还在追赶；这里跳过前两个间隔，取后段帧间隔中位数的倒数。帧数不足或间隔为 0
    （假时钟）时返回 ``None``。
    """
    if len(stamps) < 2:
        return None
    intervals = np.diff(np.asarray(stamps, dtype=np.float64))
    tail = intervals[2:] if intervals.size >= 4 else intervals
    period = float(np.median(tail)) if tail.size else 0.0
    return 1.0 / period if period > 0 else None


def cmd_video(args: argparse.Namespace) -> int:
    frames_count = max(1, int(args.frames))
    exp_us = _exposure_us_from_args(args)
    got = 0
    last_frame: Optional[CaptureFrame] = None
    stamps: List[float] = []
    stream_error: Optional[AsiTimeoutError] = None
    dropped = 0
    with _open_camera(args) as cam:
        roi = _apply_common_capture_settings(cam, args)
        cam.set_exposure_us(exp_us, auto=False)

        t_start = time.monotonic()
        try:
            cam.start_video()
            for _ in range(frames_count):
                last_frame = cam.get_video_frame(timeout_ms=args.timeout_ms)
                got += 1
                stamps.append(time.monotonic())
        except AsiTimeoutError as exc:
            stream_error = exc
        finally:
            try:
                dropped = cam.get_dropped_frames()
            except AsiError:
                dropped = 0
            cam.stop_video()

        if last_frame is not None and args.output:
            saved = save_frame(
                last_frame, args.output, demosaic=args.demosaic,
                auto_stretch=args.stretch, gray_world=args.gray_world,
            )

    print("相机     : %s" % cam.info.name)
    print("视频流   : %dx%d Bin%d %s | 曝光 %.3f ms | Gain=%d | 带宽上限=%d%%" % (
        roi.width, roi.height, roi.bin, roi.img_type.name, exp_us / 1000.0,
        last_frame.gain if last_frame else cam.get_gain(), args.bandwidth or 0))
    if stamps:
        fps = steady_fps(stamps)
        print("测速结果 : 收到 %d/%d 帧 | 首帧延迟 %.0f ms | 稳定帧率 %s FPS | 丢帧=%d" % (
            got, frames_count, (stamps[0] - t_start) * 1000.0,
            "%.2f" % fps if fps is not None else "-", dropped))
    else:
        print("测速结果 : 收到 0/%d 帧 | 丢帧=%d" % (frames_count, dropped))
    if last_frame is not None:
        st = last_frame.stats()
        print("末帧统计 : min=%d max=%d mean=%.1f (%.1f%%) p50=%.1f sat=%.2f%%" % (
            st["min"], st["max"], st["mean"], st["mean_pct"], st["p50"], st["saturated_pct"]))
        if args.output:
            print("末帧保存 : %s" % saved)
    if stream_error is not None:
        sys.stdout.flush()  # 管道/重定向时 stdout 是整块缓冲，先落盘保证输出顺序
        print("错误: 第 %d 帧之后 %s" % (got, stream_error), file=sys.stderr)
        print("提示: " + _VIDEO_TIMEOUT_HINT, file=sys.stderr)
        return 2
    return 0


def build_parser() -> argparse.ArgumentParser:
    # 注意：snap 与 video 的曝光/格式默认值不同，必须各建一套参数组。
    # 共用 parent 的子命令上调用 set_defaults() 会改到共享的 action，
    # 把别的子命令的默认值一起改掉（Python 3.9 实测）。
    def add_capture_options(parser: argparse.ArgumentParser, *, exposure_ms: float, fmt: str) -> None:
        parser.add_argument("--exposure-ms", type=float, default=exposure_ms, metavar="MS",
                            help="曝光时间，毫秒（默认 %g）" % exposure_ms)
        parser.add_argument("--exposure-us", type=int, default=None, metavar="US",
                            help="曝光时间，微秒（优先级高于 --exposure-ms）")
        parser.add_argument("--gain", type=int, default=None, metavar="N",
                            help="增益；不给则沿用相机当前值")
        parser.add_argument("--offset", type=int, default=None, metavar="N",
                            help="偏置 Offset；不给则沿用相机当前值")
        parser.add_argument("--wb-r", type=int, default=None, metavar="N",
                            help="硬件白平衡 WB_R 1~99（RAW 红像素 ×WB/99，99 不衰减；不给则沿用相机当前值）")
        parser.add_argument("--wb-b", type=int, default=None, metavar="N",
                            help="硬件白平衡 WB_B 1~99（RAW 蓝像素 ×WB/99，99 不衰减；不给则沿用相机当前值）")
        parser.add_argument("--format", default=fmt, choices=("raw16", "rgb24", "raw8", "y8"),
                            help="输出像素格式（默认 %s）" % fmt)
        parser.add_argument("--bin", type=int, default=1, metavar="N",
                            help="像素合并 Binning（默认 1）")
        parser.add_argument("--width", type=int, default=None, metavar="PX",
                            help="ROI 宽度（需为 8 的倍数，默认满幅）")
        parser.add_argument("--height", type=int, default=None, metavar="PX",
                            help="ROI 高度（需为 2 的倍数，默认满幅）")
        parser.add_argument("--start-x", type=int, default=None, metavar="PX",
                            help="ROI 起始 X（默认居中）")
        parser.add_argument("--start-y", type=int, default=None, metavar="PX",
                            help="ROI 起始 Y（默认居中）")
        parser.add_argument("--demosaic", action="store_true",
                            help="保存 RAW 图像时执行 Bayer 去马赛克输出彩色图")
        parser.add_argument("--stretch", action="store_true",
                            help="预览图 / --demosaic 彩色输出做自动对比度拉伸（转 8-bit）；不影响 RAW 主输出")
        parser.add_argument("--gray-world", action="store_true",
                            help="彩色输出（预览图 / --demosaic 彩色图）按灰度世界做软件白平衡；"
                                 "不影响 RAW 原始数据")

    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--lib", default=None, metavar="PATH",
                        help="指定 libASICamera2.so 路径（默认自动从系统库查找）")
    common.add_argument("--camera", type=int, default=0, metavar="INDEX",
                        help="相机索引（默认 0）")
    common.add_argument("--name", default=None, metavar="SUBSTR",
                        help="按相机名称子串选择")
    common.add_argument("--serial", default=None, metavar="HEX",
                        help="按 16 位十六进制序列号选择（部分机型不返回序列号）")
    common.add_argument("--bandwidth", type=int, default=DEFAULT_BANDWIDTH_PCT, metavar="PCT",
                        help="USB 带宽上限百分比 40~100，打开相机时写入（默认 %d；相机出厂的 100 "
                             "在本机上会让大幅面采集失败）" % DEFAULT_BANDWIDTH_PCT)

    snap_opts = argparse.ArgumentParser(add_help=False)
    add_capture_options(snap_opts, exposure_ms=50.0, fmt="raw16")
    video_opts = argparse.ArgumentParser(add_help=False)
    add_capture_options(video_opts, exposure_ms=DEFAULT_VIDEO_EXPOSURE_MS, fmt="raw8")

    p = argparse.ArgumentParser(
        prog="python3 -m lidar_system.camera",
        description="ZWO ASI 相机检测、参数查询与采图工具"
                    "（已在 ASI1600MC、ASI533MC Pro 真机上验证）。",
    )
    p.add_argument("--version", action="version", version="%(prog)s " + __version__)

    sub = p.add_subparsers(dest="cmd", metavar="COMMAND")
    sub.add_parser("list", parents=[common], help="列出所有已连接的 ZWO ASI 相机")
    sub.add_parser("info", parents=[common], help="打开相机并打印详细规格与所有控制项")

    sp_snap = sub.add_parser("snap", parents=[common, snap_opts], help="单帧静拍并保存图像")
    sp_snap.add_argument("-o", "--output", default=None, metavar="PATH",
                         help="输出图像路径（支持 .png/.tif/.jpg/.npy；默认 captures/<型号>_<格式>_<时间>.png）")
    sp_snap.add_argument("--preview", default=None, metavar="PATH",
                         help="额外保存一份 8-bit 彩色预览图（如 .jpg）")
    sp_snap.add_argument("--auto-exp", action="store_true",
                         help="启用软件自动曝光迭代寻找合适曝光时间")
    sp_snap.add_argument("--auto-target", type=float, default=0.25, metavar="RATIO",
                         help="自动曝光目标中位数占满量程比例（默认 0.25）")
    sp_snap.add_argument("--auto-max-ms", type=float, default=2000.0, metavar="MS",
                         help="自动曝光上限，毫秒（默认 2000）")
    sp_snap.add_argument("--timeout", type=float, default=None, metavar="SEC",
                         help="单帧曝光超时时间，秒（默认自动按曝光计算）")

    sp_vid = sub.add_parser(
        "video", parents=[common, video_opts], help="连续视频流测速并可选保存末帧",
        description="连续视频流测速。默认 raw8、%g ms：满幅 / 高 ROI 的视频流需要足够长的帧周期"
                    "才稳定，高度 <= 512 行的 ROI 不受此限（见 docs/camera_zwo_asi.md）。" % DEFAULT_VIDEO_EXPOSURE_MS,
    )
    sp_vid.add_argument("--frames", type=int, default=10, metavar="N",
                        help="连续采集帧数（默认 10）")
    sp_vid.add_argument("--timeout-ms", type=int, default=None, metavar="MS",
                        help="单帧超时时间，毫秒（默认 2*exp+500ms）")
    sp_vid.add_argument("-o", "--output", default=None, metavar="PATH",
                        help="可选：将最后一帧保存到文件")
    return p


_DISPATCH = {
    "list": cmd_list,
    "info": cmd_info,
    "snap": cmd_snap,
    "video": cmd_video,
}


def _error_hint(exc: Exception) -> str:
    """给常见错误补一句可操作的提示。"""
    if isinstance(exc, AsiExposureError):
        return ("单帧曝光失败。若 --bandwidth 给到 95~100，请改回默认 %d：本机 ASI1600MC 满幅 RAW16 "
                "在带宽上限 100%% 时每次都报 ASI_EXP_FAILED。" % DEFAULT_BANDWIDTH_PCT)
    if isinstance(exc, AsiCameraNotFoundError) and "序列号" in str(exc):
        return "用 list 查看相机名称，改用 --name 或 --camera 选择。"
    if isinstance(exc, (AsiConfigError, ValueError)) and "ROI" in str(exc):
        return "ROI 宽度须为 8 的倍数、高度须为 2 的倍数，且不超过 最大分辨率/bin。"
    return ""


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    cmd = args.cmd or "list"
    try:
        return _DISPATCH[cmd](args)
    except KeyboardInterrupt:
        print("\n已中断。", file=sys.stderr)
        return 130
    except (AsiError, OSError, ValueError) as exc:
        sys.stdout.flush()
        print("错误: %s" % exc, file=sys.stderr)
        hint = _error_hint(exc)
        if hint:
            print("提示: " + hint, file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
