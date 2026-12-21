# -*- coding: utf-8 -*-
"""lidar_system.camera 单元测试（完全离线，绝不触碰真实 USB 相机或电机）。

运行::

    python3 -m unittest discover -s tests -v
"""
from __future__ import annotations

import contextlib
import ctypes
import io
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import cv2
import numpy as np

_REPO_ROOT = Path(__file__).resolve().parent.parent
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

import lidar_system  # noqa: E402
from lidar_system import camera as lc  # noqa: E402
from lidar_system.camera import (  # noqa: E402
    DEFAULT_BANDWIDTH_PCT,
    DEFAULT_VIDEO_EXPOSURE_MS,
    GRAY_WORLD_MAX_GAIN,
    AsiBayerPattern,
    AsiCamera,
    AsiCameraNotFoundError,
    AsiConfigError,
    AsiControlType,
    AsiErrorCode,
    AsiExposureError,
    AsiExposureStatus,
    AsiImgType,
    AsiPermissionError,
    AsiSdk,
    AsiTimeoutError,
    CameraInfo,
    CaptureFrame,
    demosaic_bayer,
    gray_world_white_balance,
    list_cameras,
    save_frame,
    stretch_to_u8,
)

_BW = int(AsiControlType.BANDWIDTHOVERLOAD)


class FakeClock:
    def __init__(self) -> None:
        self.now = 0.0

    def __call__(self) -> float:
        return self.now

    def sleep(self, dt: float) -> None:
        self.now += max(0.0, float(dt))


def _ptr_obj(arg):
    """兼容 ctypes.byref() 返回的 CArgObject 与 POINTER 对象。"""
    return arg._obj if hasattr(arg, "_obj") else arg.contents


class FakeAsiLib:
    """模拟 ZWO libASICamera2.so 的纯内存桩实现。

    可选行为（默认关闭）用来复现 ASI1600MC 真机上实测到的两个现象：
    ``break_full_width_raw16_at_bw`` / ``break_video_at_bw`` 对应“USB 带宽上限 100% 时
    满幅 RAW16 静拍失败”，``video_ok_frames`` 对应“视频流第 N 帧后超时”。
    """

    def __init__(
        self,
        *,
        name: str = "ZWO ASI1600MC",
        width: int = 64,
        height: int = 48,
        is_color: bool = True,
        bayer: AsiBayerPattern = AsiBayerPattern.GR,
        is_cooler: bool = False,
        serial_bytes=None,
        bins=(1, 2, 4),
        scene_flux: float = 0.2,
        default_gain: int = 0,
        default_bandwidth: int = 100,
    ) -> None:
        self.name = name
        self.max_width = width
        self.max_height = height
        self.is_color = is_color
        self.bayer = bayer
        self.is_cooler = is_cooler
        self.serial_bytes = serial_bytes  # None -> 相机不返回序列号
        self.bins = tuple(bins)
        self.scene_flux = scene_flux  # 用于模拟曝光线性亮度响应

        self.enumerated = False
        self.opened = False
        self.inited = False
        self.closed_count = 0
        self.dark_disabled = False
        self.video_active = False
        self.stop_exposure_calls = 0
        self.dropped_frames = 0

        self.roi_w = width
        self.roi_h = height
        self.roi_bin = 1
        self.roi_fmt = int(AsiImgType.RAW8)
        self.start_x = 0
        self.start_y = 0

        # 故障注入开关
        self.property_rc = int(AsiErrorCode.SUCCESS)
        self.open_rc = int(AsiErrorCode.SUCCESS)
        self.exp_polls_needed = 2
        self.exp_final_status = int(AsiExposureStatus.SUCCESS)
        self.exp_never_finish = False
        self.video_rc = int(AsiErrorCode.SUCCESS)
        self.video_ok_frames = None
        self._video_served = 0
        self._exp_polls = 0

        # 真机行为复现开关
        self.break_full_width_raw16_at_bw = None   # int：带宽上限 >= 该值时满幅 RAW16 静拍失败
        self.break_video_at_bw = None              # int：带宽上限 >= 该值时视频流每帧都超时

        self.controls_meta = [
            (int(AsiControlType.GAIN), "Gain", "Gain", 0, 600, default_gain, 1, 1),
            (int(AsiControlType.EXPOSURE), "Exposure", "Exposure Time(us)", 32, 2_000_000_000, 10000, 1, 1),
            (int(AsiControlType.WB_R), "WB_R", "Red WB", 1, 99, 52, 1, 1),
            (int(AsiControlType.WB_B), "WB_B", "Blue WB", 1, 99, 95, 1, 1),
            (int(AsiControlType.OFFSET), "Offset", "Offset", 0, 100, 10, 0, 1),
            (_BW, "BandWidth", "USB BW", 40, 100, default_bandwidth, 1, 1),
            (int(AsiControlType.FLIP), "Flip", "Flip", 0, 3, 0, 0, 1),
            (int(AsiControlType.HIGH_SPEED_MODE), "HighSpeedMode", "HighSpeed", 0, 1, 0, 0, 1),
            (int(AsiControlType.TEMPERATURE), "Temperature", "Sensor temp*10", -500, 1000, 300, 0, 0),
        ]
        if is_cooler:
            self.controls_meta.extend([
                (int(AsiControlType.COOLER_POWER_PERC), "CoolPowerPerc", "Power", 0, 100, 0, 0, 0),
                (int(AsiControlType.TARGET_TEMP), "TargetTemp", "Target C", -40, 30, 0, 0, 1),
                (int(AsiControlType.COOLER_ON), "CoolerOn", "Cooler", 0, 1, 0, 0, 1),
            ])
        self.control_values = {c[0]: (c[5], 0) for c in self.controls_meta}

    # ------------------------------------------------------------------ 模拟的 SDK 行为

    def _bandwidth(self) -> int:
        return self.control_values[_BW][0]

    def _full_width(self) -> bool:
        return self.roi_w == self.max_width // self.roi_bin

    def ASIGetSDKVersion(self) -> bytes:
        return b"1, 42, 0, 0"

    def ASIGetNumOfConnectedCameras(self) -> int:
        self.enumerated = True
        return 1

    def ASIGetCameraProperty(self, info_ptr, index: int) -> int:
        if self.property_rc != 0:
            return self.property_rc
        if index != 0:
            return int(AsiErrorCode.INVALID_INDEX)
        s = _ptr_obj(info_ptr)
        s.Name = self.name.encode("utf-8")
        s.CameraID = 0
        s.MaxWidth = self.max_width
        s.MaxHeight = self.max_height
        s.IsColorCam = 1 if self.is_color else 0
        s.BayerPattern = int(self.bayer)
        for i in range(16):
            s.SupportedBins[i] = self.bins[i] if i < len(self.bins) else 0
        # 故意在 END(-1) 之后留 0，验证解析器在 -1 处停止
        fmts = [int(AsiImgType.RAW8), int(AsiImgType.RGB24), int(AsiImgType.Y8), int(AsiImgType.RAW16), -1, 0, 0, 0]
        for i, f in enumerate(fmts):
            s.SupportedVideoFormat[i] = f
        s.PixelSize = 3.8
        s.MechanicalShutter = 0
        s.ST4Port = 1
        s.IsCoolerCam = 1 if self.is_cooler else 0
        s.IsUSB3Host = 1
        s.IsUSB3Camera = 1
        s.ElecPerADU = 2.0
        s.BitDepth = 12
        s.IsTriggerCam = 0
        return int(AsiErrorCode.SUCCESS)

    def ASIOpenCamera(self, cid: int) -> int:
        if not self.enumerated:
            return int(AsiErrorCode.INVALID_ID)
        if self.open_rc != 0:
            return self.open_rc
        if cid != 0:
            return int(AsiErrorCode.INVALID_ID)
        self.opened = True
        return int(AsiErrorCode.SUCCESS)

    def ASIInitCamera(self, cid: int) -> int:
        if not self.opened:
            return int(AsiErrorCode.CAMERA_CLOSED)
        self.inited = True
        return int(AsiErrorCode.SUCCESS)

    def ASICloseCamera(self, cid: int) -> int:
        self.opened = False
        self.inited = False
        self.video_active = False
        self.closed_count += 1
        return int(AsiErrorCode.SUCCESS)

    def ASIDisableDarkSubtract(self, cid: int) -> int:
        self.dark_disabled = True
        return int(AsiErrorCode.SUCCESS)

    def ASIGetNumOfControls(self, cid: int, num_ptr) -> int:
        _ptr_obj(num_ptr).value = len(self.controls_meta)
        return int(AsiErrorCode.SUCCESS)

    def ASIGetControlCaps(self, cid: int, idx: int, caps_ptr) -> int:
        ct, name, desc, lo, hi, default, auto_sup, rw = self.controls_meta[idx]
        c = _ptr_obj(caps_ptr)
        c.Name = name.encode("utf-8")
        c.Description = desc.encode("utf-8")
        c.MinValue = lo
        c.MaxValue = hi
        c.DefaultValue = default
        c.IsAutoSupported = auto_sup
        c.IsWritable = rw
        c.ControlType = ct
        return int(AsiErrorCode.SUCCESS)

    def ASIGetControlValue(self, cid: int, ct: int, val_ptr, auto_ptr) -> int:
        if ct not in self.control_values:
            return int(AsiErrorCode.INVALID_CONTROL_TYPE)
        val, bauto = self.control_values[ct]
        _ptr_obj(val_ptr).value = val
        _ptr_obj(auto_ptr).value = bauto
        return int(AsiErrorCode.SUCCESS)

    def ASISetControlValue(self, cid: int, ct: int, val: int, bauto: int) -> int:
        if ct not in self.control_values:
            return int(AsiErrorCode.INVALID_CONTROL_TYPE)
        self.control_values[ct] = (int(val), int(bauto))
        return int(AsiErrorCode.SUCCESS)

    def ASISetROIFormat(self, cid: int, w: int, h: int, b: int, fmt: int) -> int:
        if self.video_active:
            return int(AsiErrorCode.INVALID_SEQUENCE)
        if b not in self.bins or fmt not in (0, 1, 2, 3):
            return int(AsiErrorCode.INVALID_IMGTYPE)
        max_w = self.max_width // b
        max_h = self.max_height // b
        if w <= 0 or h <= 0 or w % 8 or h % 2 or w > max_w or h > max_h:
            return int(AsiErrorCode.INVALID_SIZE)
        self.roi_w, self.roi_h, self.roi_bin, self.roi_fmt = w, h, b, fmt
        self.start_x = (max_w - w) // 2
        self.start_y = (max_h - h) // 2
        return int(AsiErrorCode.SUCCESS)

    def ASIGetROIFormat(self, cid: int, w_p, h_p, b_p, fmt_p) -> int:
        _ptr_obj(w_p).value = self.roi_w
        _ptr_obj(h_p).value = self.roi_h
        _ptr_obj(b_p).value = self.roi_bin
        _ptr_obj(fmt_p).value = self.roi_fmt
        return int(AsiErrorCode.SUCCESS)

    def ASISetStartPos(self, cid: int, sx: int, sy: int) -> int:
        self.start_x, self.start_y = sx, sy
        return int(AsiErrorCode.SUCCESS)

    def ASIGetStartPos(self, cid: int, sx_p, sy_p) -> int:
        _ptr_obj(sx_p).value = self.start_x
        _ptr_obj(sy_p).value = self.start_y
        return int(AsiErrorCode.SUCCESS)

    def ASIGetSerialNumber(self, cid: int, sn_ptr) -> int:
        if self.serial_bytes is None:
            return int(AsiErrorCode.GENERAL_ERROR)  # ASI1600MC 真机：不返回序列号
        sn = _ptr_obj(sn_ptr)
        for i, b in enumerate(self.serial_bytes[:8]):
            sn.id[i] = b
        return int(AsiErrorCode.SUCCESS)

    def ASIGetGainOffset(self, cid: int, o_hdr, o_ug, g_lrn, o_lrn) -> int:
        _ptr_obj(o_hdr).value = 10
        _ptr_obj(o_ug).value = 21
        _ptr_obj(g_lrn).value = 300
        _ptr_obj(o_lrn).value = 50
        return int(AsiErrorCode.SUCCESS)

    def _render_frame_bytes(self) -> bytes:
        exp_ms = self.control_values[int(AsiControlType.EXPOSURE)][0] / 1000.0
        # 线性亮度模型：exp_ms * scene_flux 映射到满量程比例
        frac = min(1.0, max(0.0, (exp_ms / 100.0) * self.scene_flux))
        fmt = AsiImgType(self.roi_fmt)
        if fmt == AsiImgType.RAW16:
            val = int(round(frac * 65535.0))
            arr = np.full((self.roi_h, self.roi_w), val, dtype=np.uint16)
            arr[0, 0] = min(65535, val + 12)
            return arr.tobytes()
        if fmt == AsiImgType.RGB24:
            val = int(round(frac * 255.0))
            arr = np.zeros((self.roi_h, self.roi_w, 3), dtype=np.uint8)
            arr[:, :, 0] = val
            arr[:, :, 1] = min(255, val + 5)
            arr[:, :, 2] = max(0, val - 5)
            return arr.tobytes()
        val = int(round(frac * 255.0))
        arr = np.full((self.roi_h, self.roi_w), val, dtype=np.uint8)
        return arr.tobytes()

    def ASIStartExposure(self, cid: int, is_dark: int) -> int:
        if self.video_active:
            return int(AsiErrorCode.VIDEO_MODE_ACTIVE)
        self._exp_polls = 0
        return int(AsiErrorCode.SUCCESS)

    def ASIStopExposure(self, cid: int) -> int:
        self.stop_exposure_calls += 1
        return int(AsiErrorCode.SUCCESS)

    def _snap_breaks(self) -> bool:
        limit = self.break_full_width_raw16_at_bw
        return (
            limit is not None
            and self.roi_fmt == int(AsiImgType.RAW16)
            and self._full_width()
            and self._bandwidth() >= limit
        )

    def ASIGetExpStatus(self, cid: int, status_ptr) -> int:
        self._exp_polls += 1
        if self.exp_never_finish or self._exp_polls < self.exp_polls_needed:
            _ptr_obj(status_ptr).value = int(AsiExposureStatus.WORKING)
        elif self._snap_breaks():
            _ptr_obj(status_ptr).value = int(AsiExposureStatus.FAILED)
        else:
            _ptr_obj(status_ptr).value = self.exp_final_status
        return int(AsiErrorCode.SUCCESS)

    def ASIGetDataAfterExp(self, cid: int, buf_ptr, buf_size: int) -> int:
        raw = self._render_frame_bytes()
        if buf_size < len(raw):
            return int(AsiErrorCode.BUFFER_TOO_SMALL)
        ctypes.memmove(buf_ptr, raw, len(raw))
        return int(AsiErrorCode.SUCCESS)

    def ASIStartVideoCapture(self, cid: int) -> int:
        self.video_active = True
        self._video_served = 0
        return int(AsiErrorCode.SUCCESS)

    def ASIStopVideoCapture(self, cid: int) -> int:
        self.video_active = False
        return int(AsiErrorCode.SUCCESS)

    def ASIGetVideoData(self, cid: int, buf_ptr, buf_size: int, wait_ms: int) -> int:
        if self.video_rc != 0:
            return self.video_rc
        if self.break_video_at_bw is not None and self._bandwidth() >= self.break_video_at_bw:
            return int(AsiErrorCode.TIMEOUT)
        if self.video_ok_frames is not None and self._video_served >= self.video_ok_frames:
            return int(AsiErrorCode.TIMEOUT)
        self._video_served += 1
        raw = self._render_frame_bytes()
        if buf_size < len(raw):
            return int(AsiErrorCode.BUFFER_TOO_SMALL)
        ctypes.memmove(buf_ptr, raw, len(raw))
        return int(AsiErrorCode.SUCCESS)

    def ASIGetDroppedFrames(self, cid: int, dropped_ptr) -> int:
        _ptr_obj(dropped_ptr).value = self.dropped_frames
        return int(AsiErrorCode.SUCCESS)


def open_fake(fake: FakeAsiLib, clock=None, **kwargs) -> AsiCamera:
    clock = clock or FakeClock()
    return AsiCamera.open(sdk=AsiSdk(fake), clock=clock, sleep=clock.sleep, **kwargs)


def run_cli(argv, fake: FakeAsiLib) -> tuple:
    """用桩库跑命令行，返回 (returncode, stdout, stderr)。"""
    sdk = AsiSdk(fake)
    out, err = io.StringIO(), io.StringIO()
    with mock.patch.object(AsiSdk, "load", return_value=sdk):
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            rc = lc.main(argv)
    return rc, out.getvalue(), err.getvalue()


def make_bayer_frame(r=48000, g=24000, b=32000, size=16, pattern=AsiBayerPattern.GR) -> CaptureFrame:
    """按 Bayer 阵列拼一帧纯色 RAW16（R/G/B 三个亮度不同）。"""
    tile = {
        AsiBayerPattern.RG: [[r, g], [g, b]],
        AsiBayerPattern.BG: [[b, g], [g, r]],
        AsiBayerPattern.GR: [[g, r], [b, g]],
        AsiBayerPattern.GB: [[g, b], [r, g]],
    }[pattern]
    data = np.tile(np.array(tile, dtype=np.uint16), (size // 2, size // 2))
    return CaptureFrame(
        data=data, width=size, height=size, bin=1, img_type=AsiImgType.RAW16,
        is_color=True, bayer_pattern=pattern, exposure_us=1000, gain=0, offset=10,
        temperature_c=30.0, timestamp=0.0, elapsed_s=0.1,
    )


class DiscoveryAndInfoTests(unittest.TestCase):
    def test_list_cameras_parses_bins_and_formats_without_trailing_zeros(self):
        fake = FakeAsiLib(name="ZWO ASI533MC Pro", serial_bytes=bytes.fromhex("0b2a570434000900"),
                          bayer=AsiBayerPattern.RG, bins=(1, 2, 3, 4))
        cams = list_cameras(sdk=AsiSdk(fake))
        self.assertEqual(len(cams), 1)
        info = cams[0]
        self.assertIsInstance(info, CameraInfo)
        self.assertEqual(info.name, "ZWO ASI533MC Pro")
        self.assertEqual(info.supported_bins, (1, 2, 3, 4))
        # -1 之后的 0 不能被误解析为重复的 RAW8
        self.assertEqual(
            info.supported_formats,
            (AsiImgType.RAW8, AsiImgType.RGB24, AsiImgType.Y8, AsiImgType.RAW16),
        )
        self.assertEqual(info.bayer_pattern, AsiBayerPattern.RG)
        self.assertEqual(info.bayer_pattern.label, "RGGB")
        self.assertEqual(AsiBayerPattern.GR.label, "GRBG")

    def test_permission_denied_raises_asi_permission_error(self):
        fake = FakeAsiLib()
        fake.property_rc = int(AsiErrorCode.CAMERA_REMOVED)
        with mock.patch.object(lc, "_check_usb_permission_issue", return_value="/dev/bus/usb/006/003"):
            with self.assertRaises(AsiPermissionError) as ctx:
                list_cameras(sdk=AsiSdk(fake))
        self.assertIn("/dev/bus/usb/006/003", str(ctx.exception))
        self.assertIn("install-asi-sdk.sh", str(ctx.exception))

    def test_open_selects_by_index_and_name_and_serial(self):
        fake = FakeAsiLib(serial_bytes=bytes.fromhex("0b2a570434000900"))
        with open_fake(fake) as cam:
            self.assertTrue(fake.enumerated)
            self.assertTrue(fake.dark_disabled)
            self.assertEqual(cam.serial_number, "0b2a570434000900")
            self.assertEqual(cam.sdk_version, "1, 42, 0, 0")
            self.assertAlmostEqual(cam.get_temperature_c(), 30.0)
        self.assertEqual(fake.closed_count, 1)

        with open_fake(fake, name="1600") as cam:
            self.assertEqual(cam.info.name, "ZWO ASI1600MC")
        with open_fake(fake, serial="0B2A570434000900") as cam:
            self.assertEqual(cam.serial_number, "0b2a570434000900")

        with self.assertRaises(AsiCameraNotFoundError):
            open_fake(fake, index=2)
        with self.assertRaises(AsiCameraNotFoundError):
            open_fake(fake, name="ASI2600")
        with self.assertRaises(AsiCameraNotFoundError) as ctx:
            open_fake(fake, serial="ffffffffffffffff")
        self.assertIn("未找到序列号", str(ctx.exception))

    def test_camera_without_serial_number_rejects_serial_selection(self):
        # ASI1600MC 真机不返回序列号
        fake = FakeAsiLib(serial_bytes=None)
        with open_fake(fake) as cam:
            self.assertIsNone(cam.serial_number)
        with self.assertRaises(AsiCameraNotFoundError) as ctx:
            open_fake(fake, serial="0b2a570434000900")
        self.assertIn("不返回序列号", str(ctx.exception))
        self.assertEqual(fake.closed_count, 2)  # 试过的相机被关闭，没有泄漏


class BandwidthDefaultTests(unittest.TestCase):
    """打开相机时默认把 USB 带宽上限写成 DEFAULT_BANDWIDTH_PCT。"""

    def test_open_writes_default_bandwidth_and_none_keeps_camera_value(self):
        fake = FakeAsiLib(default_bandwidth=100)
        self.assertEqual(DEFAULT_BANDWIDTH_PCT, 80)
        with open_fake(fake):
            self.assertEqual(fake.control_values[_BW], (80, 0))
        with open_fake(fake, bandwidth=60):
            self.assertEqual(fake.control_values[_BW], (60, 0))
        fake.control_values[_BW] = (100, 1)
        with open_fake(fake, bandwidth=None):
            self.assertEqual(fake.control_values[_BW], (100, 1))

    def test_default_bandwidth_makes_full_frame_raw16_snap_work(self):
        # 复现 ASI1600MC：带宽上限 100% 时满幅 RAW16 静拍失败，默认 80% 成功
        fake = FakeAsiLib(default_bandwidth=100)
        fake.break_full_width_raw16_at_bw = 95
        with open_fake(fake, bandwidth=None) as cam:          # 沿用相机出厂 100%
            cam.set_roi(img_type=AsiImgType.RAW16)
            with self.assertRaises(AsiExposureError):
                cam.capture_snap(exposure_us=10_000)
        with open_fake(fake) as cam:                          # 默认写入 80%
            cam.set_roi(img_type=AsiImgType.RAW16)
            frame = cam.capture_snap(exposure_us=10_000)
            self.assertEqual(frame.data.shape, (48, 64))
            # 满宽裁高的 ROI 不再受影响
            cam.set_roi(64, 16, img_type=AsiImgType.RAW16)
            cam.capture_snap(exposure_us=10_000)

    def test_cli_snap_failure_prints_bandwidth_hint(self):
        fake = FakeAsiLib(default_bandwidth=100)
        fake.break_full_width_raw16_at_bw = 95
        with tempfile.TemporaryDirectory() as tmp:
            rc, out, err = run_cli(["snap", "-o", str(Path(tmp) / "a.png"), "--bandwidth", "100"], fake)
        self.assertEqual(rc, 2)
        self.assertIn("带宽", err)
        self.assertIn(str(DEFAULT_BANDWIDTH_PCT), err)


class ControlAndRoiTests(unittest.TestCase):
    def test_control_validation_and_cooler(self):
        fake = FakeAsiLib(is_cooler=True, serial_bytes=bytes.fromhex("0b2a570434000900"))
        with open_fake(fake) as cam:
            self.assertEqual(cam.set_gain(100), 100)
            self.assertEqual(cam.set_exposure_ms(25.5), 25500)
            self.assertEqual(cam.set_offset(30), 30)
            self.assertEqual(cam.set_bandwidth(75), 75)
            # 越界、只读、不支持 auto 均立即报错
            with self.assertRaises(AsiConfigError):
                cam.set_gain(999)
            with self.assertRaises(AsiConfigError):
                cam.set_control(AsiControlType.TEMPERATURE, 100)
            with self.assertRaises(AsiConfigError):
                cam.set_control(AsiControlType.OFFSET, 10, auto=True)
            with self.assertRaises(AsiConfigError):
                cam.set_exposure_ms(0)

            cam.set_cooler(True, target_temp_c=-10)
            st = cam.get_cooler_status()
            self.assertTrue(st["cooler_on"])
            self.assertEqual(st["target_temp_c"], -10)

    def test_white_balance_is_written_as_hardware_coefficients(self):
        fake = FakeAsiLib()
        with open_fake(fake) as cam:
            self.assertEqual(cam.set_white_balance(99, 99), (99, 99))
            self.assertEqual(fake.control_values[int(AsiControlType.WB_R)], (99, 0))
            self.assertEqual(fake.control_values[int(AsiControlType.WB_B)], (99, 0))
            self.assertEqual(cam.set_white_balance(wb_r=60), (60, None))  # 只动红通道

    def test_cooler_rejected_on_uncooled_camera(self):
        fake = FakeAsiLib(is_cooler=False)
        with open_fake(fake) as cam:
            self.assertIsNone(cam.get_cooler_status())
            with self.assertRaises(AsiConfigError):
                cam.set_cooler(True, target_temp_c=0)

    def test_roi_validation_and_start_pos(self):
        fake = FakeAsiLib(width=64, height=48)
        with open_fake(fake) as cam:
            roi = cam.set_roi(32, 24, bin=1, img_type="raw16", start_x=8, start_y=6)
            self.assertEqual((roi.width, roi.height, roi.bin, roi.img_type), (32, 24, 1, AsiImgType.RAW16))
            self.assertEqual((roi.start_x, roi.start_y), (8, 6))
            self.assertEqual(roi.buffer_size, 32 * 24 * 2)

            # 宽度不是 8 的倍数 / 高度不是 2 的倍数 / 越界 / 不支持的 bin
            with self.assertRaises(AsiConfigError):
                cam.set_roi(30, 24, img_type=AsiImgType.RAW16)
            with self.assertRaises(AsiConfigError):
                cam.set_roi(32, 25, img_type=AsiImgType.RAW16)
            with self.assertRaises(AsiConfigError):
                cam.set_roi(128, 48, img_type=AsiImgType.RAW16)
            with self.assertRaises(AsiConfigError):
                cam.set_roi(32, 24, bin=3, img_type=AsiImgType.RAW16)
            with self.assertRaises(AsiConfigError):
                cam.set_roi(32, 24, start_x=40, start_y=0, img_type=AsiImgType.RAW16)

    def test_bin3_default_roi_rounds_height_down_to_even(self):
        # ASI1600MC：3520 / 3 = 1173.33，SDK 标称支持 Bin3；默认 ROI 必须落在
        # 1552 x 1172（高向下取偶），显式给超界高度则报参数错误而不是传给 SDK
        fake = FakeAsiLib(width=4656, height=3520, bins=(1, 2, 3, 4))
        with open_fake(fake) as cam:
            roi = cam.set_roi(bin=3, img_type=AsiImgType.RAW16)
            self.assertEqual((roi.width, roi.height, roi.bin), (1552, 1172, 3))
            with self.assertRaises(AsiConfigError):
                cam.set_roi(1552, 1176, bin=3, img_type=AsiImgType.RAW16)
            with self.assertRaises(AsiConfigError):
                cam.set_roi(bin=5, img_type=AsiImgType.RAW16)


class CaptureAndVideoTests(unittest.TestCase):
    def test_capture_snap_all_formats_and_save(self):
        fake = FakeAsiLib(width=64, height=48, scene_flux=0.5)
        with open_fake(fake) as cam:
            for fmt, shape, dtype in [
                (AsiImgType.RAW16, (48, 64), np.uint16),
                (AsiImgType.RAW8, (48, 64), np.uint8),
                (AsiImgType.RGB24, (48, 64, 3), np.uint8),
                (AsiImgType.Y8, (48, 64), np.uint8),
            ]:
                cam.set_roi(img_type=fmt)
                frame = cam.capture_snap(exposure_us=50_000, gain=120)
                self.assertEqual(frame.data.shape, shape)
                self.assertEqual(frame.data.dtype, dtype)
                self.assertEqual(frame.gain, 120)
                self.assertEqual(frame.exposure_us, 50_000)
                bgr8 = frame.to_bgr8()
                self.assertEqual(bgr8.shape, (48, 64, 3))
                self.assertEqual(bgr8.dtype, np.uint8)
                st = frame.stats()
                self.assertIn("p50", st)
                self.assertIn("saturated_pct", st)
                self.assertEqual(frame.full_scale, 65535 if fmt == AsiImgType.RAW16 else 255)

            # 验证各种保存格式（16-bit PNG、去马赛克 16-bit PNG、JPG 预览、NPY）
            cam.set_roi(img_type=AsiImgType.RAW16)
            raw16 = cam.capture_snap(exposure_us=50_000)
            self.assertTrue(np.array_equal(raw16.to_bgr16() >> 8, raw16.to_bgr8()))  # 偏色板图三通道相等
            with tempfile.TemporaryDirectory() as tmp:
                p_raw = save_frame(raw16, Path(tmp) / "raw.png")
                p_col = save_frame(raw16, Path(tmp) / "col.png", demosaic=True)
                p_jpg = save_frame(raw16, Path(tmp) / "prev.jpg", auto_stretch=True)
                p_npy = save_frame(raw16, Path(tmp) / "raw.npy")

                im_raw = cv2.imread(str(p_raw), cv2.IMREAD_UNCHANGED)
                im_col = cv2.imread(str(p_col), cv2.IMREAD_UNCHANGED)
                im_jpg = cv2.imread(str(p_jpg), cv2.IMREAD_COLOR)
                arr_npy = np.load(str(p_npy))

                self.assertEqual(im_raw.dtype, np.uint16)
                self.assertEqual(im_raw.shape, (48, 64))
                self.assertEqual(im_col.dtype, np.uint16)
                self.assertEqual(im_col.shape, (48, 64, 3))
                self.assertEqual(im_jpg.dtype, np.uint8)
                self.assertEqual(im_jpg.shape, (48, 64, 3))
                self.assertTrue(np.array_equal(arr_npy, raw16.data))
                with self.assertRaises(AsiConfigError):
                    save_frame(raw16, Path(tmp) / "x.xyz")

    def test_snap_failure_timeout_and_interrupt(self):
        fake = FakeAsiLib()
        with open_fake(fake) as cam:
            cam.set_roi(img_type=AsiImgType.RAW16)

            fake.exp_final_status = int(AsiExposureStatus.FAILED)
            with self.assertRaises(AsiExposureError):
                cam.capture_snap(exposure_us=10_000)

            fake.exp_final_status = int(AsiExposureStatus.SUCCESS)
            fake.exp_never_finish = True
            with self.assertRaises(AsiTimeoutError):
                cam.capture_snap(exposure_us=10_000, timeout_s=0.05, poll_interval_s=0.02)
            self.assertEqual(fake.stop_exposure_calls, 1)

            def boom(_dt):
                raise KeyboardInterrupt()

            cam._sleep = boom
            with self.assertRaises(KeyboardInterrupt):
                cam.capture_snap(exposure_us=10_000, timeout_s=1.0)
            self.assertEqual(fake.stop_exposure_calls, 2)

    def test_auto_expose_returns_last_capture_and_honors_timeout(self):
        fake = FakeAsiLib(scene_flux=0.25)
        with open_fake(fake) as cam:
            exp, frame = cam.auto_expose(start_exposure_us=20_000, max_iters=1)
            self.assertEqual(exp, 20_000)
            self.assertEqual(exp, frame.exposure_us)
            fake.exp_never_finish = True
            with self.assertRaises(AsiTimeoutError):
                cam.auto_expose(timeout_s=0.01)
            self.assertEqual(fake.stop_exposure_calls, 1)

    def test_invalid_position_preserves_roi(self):
        with open_fake(FakeAsiLib()) as cam:
            before = cam.get_roi()
            with self.assertRaises(AsiConfigError):
                cam.set_roi(32, 24, start_x=40)
            self.assertEqual(cam.get_roi(), before)

    def test_large_bayer_percentiles_include_red_columns(self):
        frame = make_bayer_frame(size=1024)
        self.assertEqual(frame.stats()["p95"], 48000)

    def test_auto_expose_converges_to_target(self):
        # scene_flux=0.25 -> 100ms 刚好到 25% 满量程；从 20ms 起步应迭代收敛到 ~100ms
        fake = FakeAsiLib(scene_flux=0.25)
        with open_fake(fake) as cam:
            cam.set_roi(img_type=AsiImgType.RAW16)
            exp_us, frame = cam.auto_expose(target_p50_ratio=0.25, start_exposure_us=20_000)
            self.assertAlmostEqual(exp_us, 100_000, delta=15_000)
            self.assertAlmostEqual(frame.stats()["p50_pct"], 25.0, delta=5.0)

    def test_reuse_video_buffer_without_control_queries(self):
        fake = FakeAsiLib()
        with open_fake(fake) as cam:
            cam.set_roi(32, 24, img_type="raw16")
            cam.start_video()
            buf = np.empty((24, 32), np.uint16)
            with mock.patch.object(cam, "get_control", side_effect=AssertionError):
                for _ in range(3):
                    buf.fill(0)
                    cam.read_video_into(buf, timeout_ms=500)
                    self.assertGreater(buf.max(), 0)
            for invalid in (buf.T, buf[:, ::-1], buf.astype(np.uint8)):
                with self.assertRaises(AsiConfigError):
                    cam.read_video_into(invalid)
            buf.flags.writeable = False
            with self.assertRaises(AsiConfigError):
                cam.read_video_into(buf)
            self.assertEqual(fake._video_served, 3)

    def test_realtime_keys_and_cleanup(self):
        fake = FakeAsiLib(width=640, height=480)
        with mock.patch.dict(os.environ, DISPLAY=":0"), mock.patch.multiple(
            cv2, namedWindow=mock.DEFAULT, resizeWindow=mock.DEFAULT,
            imshow=mock.DEFAULT, destroyWindow=mock.DEFAULT,
            waitKey=mock.Mock(side_effect=list(map(ord, "a+-q"))),
            getWindowProperty=mock.Mock(return_value=1),
        ) as gui:
            rc, out, err = run_cli(["realtime"], fake)
        self.assertEqual(rc, 0, err)
        self.assertEqual(gui["imshow"].call_count, 4)
        self.assertEqual(gui["imshow"].call_args.args[1].dtype, np.uint8)
        gui["destroyWindow"].assert_called_once()
        self.assertFalse(fake.video_active)
        self.assertEqual(fake.closed_count, 1)

    def test_fast_defaults_and_single_frame(self):
        fake = FakeAsiLib(height=512)
        rc, out, err = run_cli(["fast", "--frames", "1"], fake)
        self.assertEqual(rc, 0, err)
        self.assertIn("64x256 Bin1 RAW16", out)
        self.assertIn("5.000 ms", out)
        self.assertEqual(fake.start_y, 128)

    def test_first_video_frame_timeout(self):
        fake = FakeAsiLib()
        fake.video_ok_frames = 0
        rc, out, err = run_cli(["video"], fake)
        self.assertEqual(rc, 2)
        self.assertIn("收到 0/10", out)
        self.assertIn("超时", err)

    def test_video_mode_blocks_snap_and_roi_and_auto_stops_on_close(self):
        fake = FakeAsiLib()
        fake.dropped_frames = 2
        with open_fake(fake) as cam:
            cam.set_roi(img_type=AsiImgType.RAW8)
            cam.start_video()
            self.assertTrue(cam.is_video_active)
            with self.assertRaises(AsiConfigError):
                cam.set_roi(img_type=AsiImgType.RAW16)
            with self.assertRaises(AsiConfigError):
                cam.capture_snap()
            f = cam.get_video_frame(timeout_ms=500)
            self.assertEqual(f.mode, "video")
            self.assertEqual(cam.get_dropped_frames(), 2)
            # 不显式调用 stop_video，验证 __exit__ 自动停止
        self.assertFalse(fake.video_active)
        self.assertEqual(fake.closed_count, 1)

    def test_video_timeout_is_reported_with_hint_and_nonzero_exit(self):
        fake = FakeAsiLib()
        fake.video_ok_frames = 2            # 第 3 帧起超时
        rc, out, err = run_cli(["video", "--frames", "6"], fake)
        self.assertEqual(rc, 2)
        self.assertIn("收到 2/6 帧", out)
        self.assertIn("视频流中途超时", err)
        self.assertIn("snap", err)
        self.assertFalse(fake.video_active)  # 超时后视频流已停止、相机已关闭

        fake = FakeAsiLib()
        rc, out, err = run_cli(["video", "--frames", "5", "--timeout-ms", "700"], fake)
        self.assertEqual(rc, 0)
        self.assertIn("收到 5/5 帧", out)
        self.assertIn("稳定帧率", out)
        self.assertEqual(err, "")

    def test_steady_fps_skips_startup_latency_and_catchup_interval(self):
        # 真机实测的到达时刻：首帧 390 ms（启动延迟），第 2 个间隔在追赶，之后稳定 110 ms
        stamps = [0.390, 0.472, 0.564, 0.674, 0.784, 0.894]
        self.assertAlmostEqual(lc.steady_fps(stamps), 1.0 / 0.110, places=6)
        self.assertIsNone(lc.steady_fps([0.4]))
        self.assertIsNone(lc.steady_fps([0.4, 0.4, 0.4]))   # 假时钟下帧间隔为 0
        # 只有 3 帧时没有可跳的余量，直接用现有间隔
        self.assertAlmostEqual(lc.steady_fps([0.0, 0.5, 1.0]), 2.0, places=6)


class ImageHelperTests(unittest.TestCase):
    def test_demosaic_bayer_all_patterns_on_synthetic_mosaic(self):
        # 纯色场景：R=200 G=100 B=50，四种阵列去马赛克后内部像素都应是 BGR(50,100,200)
        tiles = {
            AsiBayerPattern.RG: [[200, 100], [100, 50]],
            AsiBayerPattern.BG: [[50, 100], [100, 200]],
            AsiBayerPattern.GR: [[100, 200], [50, 100]],
            AsiBayerPattern.GB: [[100, 50], [200, 100]],
        }
        for pattern, tile in tiles.items():
            for dtype in (np.uint8, np.uint16):
                raw = np.tile(np.array(tile, dtype=dtype), (8, 8))
                out = demosaic_bayer(raw, pattern)
                self.assertEqual(out[4, 4].tolist(), [50, 100, 200], "%s %s" % (pattern.label, dtype))
                self.assertEqual(out.dtype, dtype)
        with self.assertRaises(AsiConfigError):
            demosaic_bayer(np.zeros((4, 4, 3), np.uint8), AsiBayerPattern.RG)

    def test_demosaic_matches_sdk_rgb24_channel_order(self):
        # SDK 的 ASI_IMG_RGB24 是 BGR：与按相机阵列去马赛克得到的通道一致
        fake = FakeAsiLib(bayer=AsiBayerPattern.GR, scene_flux=0.5)
        with open_fake(fake) as cam:
            cam.set_roi(img_type=AsiImgType.RAW16)
            f16 = cam.capture_snap(exposure_us=50_000)
            cam.set_roi(img_type=AsiImgType.RGB24)
            f24 = cam.capture_snap(exposure_us=50_000)
        # 桩里 RGB24 = (v, v+5, v-5) 且已是 BGR 序，不能再被翻转
        self.assertEqual([int(f24.to_bgr8()[3, 3, c]) for c in range(3)],
                         [int(f24.data[3, 3, c]) for c in range(3)])
        self.assertTrue(np.array_equal(f24.to_bgr8(), f24.to_bgr16() >> 8))

    def test_gray_world_white_balance(self):
        img = np.zeros((64, 64, 3), np.uint8)
        img[..., 0], img[..., 1], img[..., 2] = 20, 80, 40       # B, G, R
        out = gray_world_white_balance(img)
        self.assertEqual(out.dtype, np.uint8)
        means = out.reshape(-1, 3).mean(axis=0)
        self.assertTrue(np.all(np.abs(means - means.mean()) <= 1.0), means)   # 三通道均值拉平
        self.assertTrue(40 < means.mean() < 55, means.mean())                 # 整体亮度基本不变
        self.assertEqual(int(img[0, 0, 0]), 20)                               # 不修改入参

        out16 = gray_world_white_balance(img.astype(np.uint16) * 257)
        self.assertEqual(out16.dtype, np.uint16)

        # 某通道太暗时缩放倍数封顶，避免把噪声放大成假色
        dark = np.zeros((64, 64, 3), np.uint8)
        dark[..., 0], dark[..., 1], dark[..., 2] = 10, 240, 240
        self.assertEqual(int(gray_world_white_balance(dark)[0, 0, 0]), int(10 * GRAY_WORLD_MAX_GAIN))

        # 全黑图原样返回
        self.assertTrue(np.array_equal(gray_world_white_balance(np.zeros((8, 8, 3), np.uint16)),
                                       np.zeros((8, 8, 3), np.uint16)))
        with self.assertRaises(AsiConfigError):
            gray_world_white_balance(np.zeros((8, 8), np.uint8))

    def test_gray_world_only_touches_color_output_never_raw(self):
        frame = make_bayer_frame(r=48000, g=24000, b=32000)
        plain = frame.to_bgr8()
        balanced = frame.to_bgr8(gray_world=True)
        self.assertNotEqual(int(plain[8, 8, 2]), int(balanced[8, 8, 2]))
        means = balanced.reshape(-1, 3).mean(axis=0)
        self.assertTrue(np.all(np.abs(means - means.mean()) <= 2.0), means)
        # 单色相机不需要白平衡
        mono = CaptureFrame(data=np.full((16, 16), 30000, np.uint16), width=16, height=16, bin=1,
                            img_type=AsiImgType.RAW16, is_color=False, bayer_pattern=None, exposure_us=1,
                            gain=0, offset=0, temperature_c=None, timestamp=0.0, elapsed_s=0.0)
        self.assertTrue(np.array_equal(mono.to_bgr8(gray_world=True), mono.to_bgr8()))

        with tempfile.TemporaryDirectory() as tmp:
            raw_png = save_frame(frame, Path(tmp) / "raw.png", gray_world=True)
            raw_npy = save_frame(frame, Path(tmp) / "raw.npy", gray_world=True)
            # --stretch/--gray-world 不能把 RAW 主输出悄悄换成 8-bit 彩色图
            raw_stretch = save_frame(frame, Path(tmp) / "raw_stretch.png", auto_stretch=True, gray_world=True)
            self.assertTrue(np.array_equal(cv2.imread(str(raw_stretch), cv2.IMREAD_UNCHANGED), frame.data))
            self.assertEqual(cv2.imread(str(raw_stretch), cv2.IMREAD_UNCHANGED).ndim, 2)
            col_png = save_frame(frame, Path(tmp) / "col.png", demosaic=True, gray_world=True)
            col16 = save_frame(frame, Path(tmp) / "col16.png", demosaic=True)
            jpg_plain = save_frame(frame, Path(tmp) / "p1.jpg")
            jpg_gray = save_frame(frame, Path(tmp) / "p2.jpg", gray_world=True)
            self.assertTrue(np.array_equal(cv2.imread(str(raw_png), cv2.IMREAD_UNCHANGED), frame.data))
            self.assertTrue(np.array_equal(np.load(str(raw_npy)), frame.data))
            im = cv2.imread(str(col_png), cv2.IMREAD_UNCHANGED)
            self.assertEqual(im.dtype, np.uint16)
            self.assertFalse(np.array_equal(cv2.imread(str(col_png), -1), cv2.imread(str(col16), -1)))
            m_plain = cv2.imread(str(jpg_plain)).reshape(-1, 3).mean(axis=0)
            m_gray = cv2.imread(str(jpg_gray)).reshape(-1, 3).mean(axis=0)
            self.assertGreater(m_plain.max() - m_plain.min(), 40)
            self.assertLess(m_gray.max() - m_gray.min(), 6)

    def test_rgb24_to_bgr8_returns_a_copy(self):
        arr = np.zeros((4, 4, 3), np.uint8)
        frame = CaptureFrame(data=arr, width=4, height=4, bin=1, img_type=AsiImgType.RGB24,
                             is_color=True, bayer_pattern=AsiBayerPattern.RG, exposure_us=1, gain=0,
                             offset=0, temperature_c=None, timestamp=0.0, elapsed_s=0.0)
        out = frame.to_bgr8()
        self.assertIsNot(out, arr)

    def test_stretch_helper(self):
        img = np.arange(256, dtype=np.uint16).reshape(16, 16) * 200
        u8 = stretch_to_u8(img)
        self.assertEqual(u8.dtype, np.uint8)
        self.assertEqual(int(u8.min()), 0)
        self.assertEqual(int(u8.max()), 255)
        flat = stretch_to_u8(np.full((4, 4), 7, np.uint8))
        self.assertEqual(flat.dtype, np.uint8)
        self.assertEqual(int(flat.max()), 7)

    def test_package_lazy_export(self):
        self.assertIs(lidar_system.AsiCamera, AsiCamera)
        self.assertIs(lidar_system.AsiImgType, AsiImgType)
        self.assertIs(lidar_system.gray_world_white_balance, gray_world_white_balance)
        self.assertEqual(lidar_system.DEFAULT_BANDWIDTH_PCT, DEFAULT_BANDWIDTH_PCT)


class CliTests(unittest.TestCase):
    def test_cli_defaults_keep_camera_gain_and_offset(self):
        # 命令行不再默认改写增益/偏置（原默认 100/20 是按 ASI533MC Pro 定的）
        snap = lc.build_parser().parse_args(["snap"])
        self.assertIsNone(snap.gain)
        self.assertIsNone(snap.offset)
        self.assertEqual((snap.exposure_ms, snap.format), (50.0, "raw16"))
        self.assertEqual(snap.bandwidth, DEFAULT_BANDWIDTH_PCT)

        fake = FakeAsiLib(default_gain=0)
        fake.control_values[int(AsiControlType.OFFSET)] = (10, 0)
        with tempfile.TemporaryDirectory() as tmp:
            rc, out, _ = run_cli(["snap", "-o", str(Path(tmp) / "a.png")], fake)
            self.assertEqual(rc, 0)
            self.assertIn("Gain=0 | Offset=10", out)
            self.assertIn("WB_R=52 WB_B=95", out)
            self.assertIn("红像素 ×0.53", out)
            self.assertIn("蓝像素 ×0.96", out)
            rc, out, _ = run_cli(["snap", "-o", str(Path(tmp) / "b.png"), "--gain", "100",
                                  "--offset", "21", "--wb-r", "99", "--wb-b", "99"], fake)
            self.assertEqual(rc, 0)
            self.assertIn("Gain=100 | Offset=21", out)
            self.assertIn("红像素 ×1.00", out)
        self.assertEqual(fake.control_values[int(AsiControlType.WB_B)], (99, 0))

    def test_video_defaults_do_not_leak_into_snap(self):
        # 两个子命令共用 parent 参数，video 的默认值不能改掉 snap 的
        video = lc.build_parser().parse_args(["video"])
        self.assertEqual(video.exposure_ms, DEFAULT_VIDEO_EXPOSURE_MS)
        self.assertEqual(DEFAULT_VIDEO_EXPOSURE_MS, 110.0)
        self.assertEqual(video.format, "raw8")
        snap = lc.build_parser().parse_args(["snap"])
        self.assertEqual((snap.exposure_ms, snap.format), (50.0, "raw16"))
        explicit = lc.build_parser().parse_args(["video", "--exposure-ms", "7", "--format", "raw16"])
        self.assertEqual((explicit.exposure_ms, explicit.format), (7.0, "raw16"))

    def test_cli_list_info_snap_video_offline(self):
        fake = FakeAsiLib(width=64, height=48, scene_flux=0.25, serial_bytes=None)
        rc, out, _ = run_cli(["list"], fake)
        self.assertEqual(rc, 0)
        self.assertIn("ZWO ASI1600MC", out)
        self.assertIn("GRBG", out)

        rc, out, _ = run_cli(["info"], fake)
        self.assertEqual(rc, 0)
        self.assertIn("无（该相机不返回序列号", out)
        self.assertIn("带宽上限 : 80%", out)
        self.assertIn("传感器温度: 30.0", out)

        with tempfile.TemporaryDirectory() as tmp:
            out_png = str(Path(tmp) / "shot.png")
            prev_jpg = str(Path(tmp) / "shot.jpg")
            rc, out, _ = run_cli(["snap", "--auto-exp", "-o", out_png, "--preview", prev_jpg], fake)
            self.assertEqual(rc, 0)
            self.assertIn("已保存", out)
            self.assertIn("预览图", out)
            self.assertTrue(Path(out_png).is_file())
            self.assertTrue(Path(prev_jpg).is_file())
            self.assertEqual(cv2.imread(out_png, cv2.IMREAD_UNCHANGED).dtype, np.uint16)

            # 带 --stretch 时主输出仍是 RAW16，只有预览被拉伸成 8-bit 彩色
            rc, out, _ = run_cli(["snap", "--exposure-ms", "20", "--stretch", "--gray-world",
                                  "-o", out_png, "--preview", prev_jpg], fake)
            self.assertEqual(rc, 0)
            self.assertEqual(cv2.imread(out_png, cv2.IMREAD_UNCHANGED).dtype, np.uint16)
            self.assertEqual(cv2.imread(prev_jpg).dtype, np.uint8)

            vid_png = str(Path(tmp) / "last.png")
            rc, out, _ = run_cli(["video", "--frames", "3", "-o", vid_png], fake)
            self.assertEqual(rc, 0)
            self.assertIn("收到 3/3 帧", out)
            self.assertIn("RAW8 | 曝光 110.000 ms", out)   # video 子命令自己的默认值
            self.assertTrue(Path(vid_png).is_file())

            # 不给 -o 时按 型号_格式_时间 命名落到 captures/
            cwd = os.getcwd()
            try:
                os.chdir(tmp)
                rc, out, _ = run_cli(["snap", "--exposure-ms", "20"], fake)
            finally:
                os.chdir(cwd)
            self.assertEqual(rc, 0)
            self.assertIn("captures" + os.sep + "asi1600mc_raw16_", out)

    def test_cli_default_video_settings_survive_camera_that_breaks_at_bw_100(self):
        # 相机出厂带宽 100% 时视频流每帧超时；命令行默认写入 80% 后正常
        fake = FakeAsiLib(default_bandwidth=100)
        fake.break_video_at_bw = 95
        rc, out, err = run_cli(["video", "--frames", "4"], fake)
        self.assertEqual(rc, 0)
        self.assertIn("收到 4/4 帧", out)
        self.assertEqual(err, "")

    def test_cli_serial_selection_hint(self):
        fake = FakeAsiLib(serial_bytes=None)
        rc, out, err = run_cli(["info", "--serial", "0b2a570434000900"], fake)
        self.assertEqual(rc, 2)
        self.assertIn("不返回序列号", err)
        self.assertIn("--name", err)

    def test_module_entrypoint_version(self):
        proc = subprocess.run(
            [sys.executable, "-m", "lidar_system.camera", "--version"],
            cwd=str(_REPO_ROOT),
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0)
        self.assertIn(lc.__version__, proc.stdout)

    def test_module_entrypoint_help_loads_without_hardware(self):
        for sub in (None, "snap", "video", "info"):
            argv = [sys.executable, "-m", "lidar_system.camera"] + ([sub] if sub else []) + ["--help"]
            proc = subprocess.run(argv, cwd=str(_REPO_ROOT), capture_output=True, text=True, check=False)
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertIn("usage:", proc.stdout)


if __name__ == "__main__":
    unittest.main()
