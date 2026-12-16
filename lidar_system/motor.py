#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""激光雷达云台 180° 闭环步进电机控制模块（基于 JH_FOC_42V3 + MINIF11-50-B）。

相比底层 ``jh_foc42v3_driver/jh_foc42v3.py`` 的“开环定周期发指令”模式，本模块面向
激光三角法“逐点停拍（转到位 -> 亮激光 -> 拍图 -> 关激光）”设计：

1. **硬限位 180° 行程保护**：单次扫描与任意绝对/相对定位均默认限制在 ``[-180°, +180°]``
   范围内（减速机/云台端），防止旋转拉扯相机与激光器线缆；
2. **闭环到位确认 + 真实角度回读**：每步等待固件 ``RPos Success!`` 应答，消振后回读
   ``Gpos`` 多圈编码器位置，向激光/相机回调提供真实云台角度；
3. **目标误差闭环 + 偶发双步自动纠偏**：针对 JH_FOC_42V3 实机偶发（约 1/2000~3000）
   把单条 ``RPos`` 执行两次的现象，按目标绝对位置计算增量，超差时自动微调回目标角，
   确保 1800 步累计误差不漂移且不超过 180°；
4. **预留每步采图钩子**：``scan(on_point=...)`` 在每个角度到位停稳后同步触发回调，
   后续直接挂载激光 PWM 照明与工业相机拍摄程序。

命令行用法::

    python3 -m lidar_system.motor                           # 默认扫描 180°，每步 0.1°（1800 步 / 1801 点）
    python3 -m lidar_system.motor --dry-run                 # 不接串口，预览 180° 扫描计划与耗时
    python3 -m lidar_system.motor --span 10 --return-home   # 扫 10° 后自动平稳回零
    python3 -m lidar_system.motor --direction -1            # 反向扫描 -180°
    python3 -m lidar_system.motor move -180                 # 闭环反转 180° 回起点
    python3 -m lidar_system.motor status                    # 只读状态，不动电机
    python3 -m lidar_system.motor stop                      # 急停
    python3 -m lidar_system.motor idle                      # 释放电机
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import sys
import time
from dataclasses import dataclass
from decimal import Decimal
from pathlib import Path
from typing import Any, Callable, List, Optional, Sequence, Tuple, Union

# 兼容 `python3 -m lidar_system.motor` 与直接运行 `python3 lidar_system/motor.py`
_REPO_ROOT = str(Path(__file__).resolve().parent.parent)
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)

from jh_foc42v3_driver.jh_foc42v3 import (  # noqa: E402
    DEFAULT_PORT,
    FIRMWARE_DEFAULT_PROFILE,
    MODE_IDLE,
    MODE_NAMES,
    MODE_POS,
    Q4,
    STILL_EPS_MOTOR,
    JhFoc42V3,
    JhFocError,
    JhFocLimit,
    JhFocNoEncoder,
    JhFocProtecting,
    JhFocTimeout,
    _describe_port,
    _error_hint,
    _signed,
    _tolerant_stdout,
    find_ports,
    fmt_num,
    to_decimal,
)

__version__ = "1.0.0"

# --------------------------------------------------------------------------- 默认参数与常量
DEFAULT_GEAR_RATIO = Decimal("50")          # MINIF11-50-B 谐波减速比 50:1
DEFAULT_STEP_DEG = Decimal("0.1")           # 减速机端单步角度 0.1°（电机端 5°）
DEFAULT_SPAN_DEG = Decimal("180")           # 默认扫描范围：180°（1800 步 / 1801 采样点）
MAX_TRAVEL_DEG = Decimal("180")             # 软限位硬上限：相对起点不得超过 ±180°

# 闭环到位判定参数
DEFAULT_POS_TOL_DEG = 0.02                  # 云台端允许位置误差 0.02°（电机端 1.0°，足以检出 0.1° 双步）
DEFAULT_DEADBAND_MOTOR_DEG = 0.05           # 电机端死区 0.05°（云台端 0.001°），小于此值不再补发 RPos
DEFAULT_SETTLE_S = 0.02                     # 收到 RPos Success! 后的机械消振等待（秒）
DEFAULT_MAX_CORRECTIONS = 2                 # 单步超差后的最大自动纠偏次数
MIN_MOVE_TIMEOUT_S = 2.0                    # 单次移动最小超时（秒）
FALLBACK_SPEED_RPM = 60.0                   # 未知曲线参数时用于估算超时的保守转速（rpm）
STANDSTILL_CHECK_GAP_S = 0.05               # 超时兜底检查电机是否停稳的两次读数间隔（秒）


# --------------------------------------------------------------------------- 异常定义
class MotorError(JhFocError):
    """激光雷达云台电机控制异常基类。"""


class MotorConfigError(MotorError, ValueError):
    """扫描或电机参数非法。"""


class MotorLimitExceededError(MotorError, ValueError):
    """目标角度超出允许行程（默认 ±180°），已拒绝下发运动指令。"""


class MotorTimeoutError(MotorError):
    """规定时间内未确认到位（可能发生堵转、机械卡死或通信中断）。"""


class MotorPositionError(MotorError):
    """纠偏后实际位置仍超出允许误差范围。"""


# --------------------------------------------------------------------------- 数据结构
@dataclass(frozen=True)
class ScanPoint:
    """单次到位采样的云台角度记录（可直接传给激光/相机采集回调）。"""

    index: int                  # 采样点序号（含起点时 0..N，不含起点时 1..N）
    target_deg: Decimal         # 目标云台角（度，相对本次扫描起点，含方向符号）
    actual_deg: float           # 编码器实测云台角（度，相对本次扫描起点）
    error_deg: float            # 实测误差：actual_deg - float(target_deg)（度）
    motor_pos_deg: float        # 驱动器 Gpos 多圈原始读数（电机端，度）
    move_time_s: float          # 本步移动 + 到位确认 + 消振总耗时（秒）
    timestamp_s: float          # 到位稳定后的单调时间戳（秒）
    corrections: int = 0        # 本步触发的闭环纠偏次数（正常为 0；双步纠偏时 >= 1）


@dataclass(frozen=True)
class ScanSummary:
    """一次 180°（或指定扇区）扫描的汇总结果。"""

    span_deg: Decimal
    step_deg: Decimal
    direction: int
    total_points: int
    expected_points: int
    reached_deg: float
    max_abs_error_deg: float
    total_corrections: int
    elapsed_s: float
    completed: bool
    returned_home: bool
    return_error_deg: Optional[float]
    points: Tuple[ScanPoint, ...]


# --------------------------------------------------------------------------- 运动学与规划工具
def _parse_decimal(value: Union[Decimal, int, float, str], label: str) -> Decimal:
    try:
        dec = to_decimal(value)
    except Exception as exc:
        raise MotorConfigError("%s 不是合法数字: %r" % (label, value)) from exc
    if not dec.is_finite():
        raise MotorConfigError("%s 必须是有限数值: %r" % (label, value))
    return dec


def estimate_move_time_s(motor_deg: float,
                         profile: Optional[Sequence[float]] = FIRMWARE_DEFAULT_PROFILE) -> float:
    """根据梯形/三角形速度曲线估算电机端转动 ``motor_deg`` 度所需时间（秒）。"""
    dist = abs(float(motor_deg))
    if dist <= 1e-9:
        return 0.0
    if not profile:
        return dist / (FALLBACK_SPEED_RPM * 6.0) + 0.5
    max_speed_rpm, accel_rpm_s, decel_rpm_s = (float(profile[0]), float(profile[1]), float(profile[2]))
    v = max(max_speed_rpm, 1.0) * 6.0          # deg/s
    a = max(accel_rpm_s, 1.0) * 6.0            # deg/s^2
    d = max(decel_rpm_s, 1.0) * 6.0            # deg/s^2
    inv_ad = (1.0 / a) + (1.0 / d)
    vp_sq = 2.0 * dist / inv_ad
    if vp_sq <= v * v:
        return math.sqrt(vp_sq) * inv_ad
    tri_dist = 0.5 * v * v * inv_ad
    return v * inv_ad + (dist - tri_dist) / v


def plan_scan_targets(span_deg: Union[Decimal, int, float, str] = DEFAULT_SPAN_DEG,
                      step_deg: Union[Decimal, int, float, str] = DEFAULT_STEP_DEG,
                      direction: int = 1,
                      include_start: bool = True,
                      max_travel_deg: Union[Decimal, int, float, str] = MAX_TRAVEL_DEG) -> List[Decimal]:
    """生成扫描目标角度序列（单位：度，相对起点，含方向符号）。

    硬约束：``0 < span_deg <= max_travel_deg``（默认 180°），且 ``span_deg`` 必须为
    ``step_deg`` 的整数倍，保证扫描角步距严格均匀。
    """
    span = _parse_decimal(span_deg, "扫描范围 span_deg")
    step = _parse_decimal(step_deg, "单步角度 step_deg")
    limit = _parse_decimal(max_travel_deg, "最大行程 max_travel_deg")

    if limit <= 0:
        raise MotorConfigError("最大行程必须大于 0: %s" % limit)
    if span <= 0:
        raise MotorConfigError("扫描范围必须大于 0: %s" % span)
    if span > limit:
        raise MotorLimitExceededError(
            "扫描范围 %s° 超出允许最大行程 %s°（仅允许旋转不超过 %s°）"
            % (fmt_num(span), fmt_num(limit), fmt_num(limit))
        )
    if step <= 0:
        raise MotorConfigError("单步角度必须大于 0: %s" % step)
    if step > span:
        raise MotorConfigError("单步角度 %s° 不能大于总扫描范围 %s°" % (fmt_num(step), fmt_num(span)))
    if direction not in (1, -1):
        raise MotorConfigError("转向 direction 只能是 1 或 -1: %r" % (direction,))

    remainder = span % step
    if remainder != 0:
        raise MotorConfigError(
            "扫描范围 %s° 必须是单步角度 %s° 的整数倍（当前余数 %s°）"
            % (fmt_num(span), fmt_num(step), fmt_num(remainder))
        )

    num_steps = int(span // step)
    sign = Decimal(direction)
    start_k = 0 if include_start else 1
    return [sign * step * k for k in range(start_k, num_steps + 1)]


# --------------------------------------------------------------------------- 云台闭环控制类
class LidarGimbal:
    """激光雷达 180° 闭环步进云台控制器。

    封装 ``JhFoc42V3`` 协议层，提供：
    - ``setup()``：进位置环、下发加减速曲线并锁定当前位置为 ``0.0°`` 扫描参考零点；
    - ``move_to(target_gimbal_deg)``：在 ``[-max_travel_deg, +max_travel_deg]`` 硬限位内
      做目标误差闭环定位、等待 ``RPos Success!``、消振并回读真实编码器角度；
    - ``scan(...)``：按 0.1°（可配置）逐点扫描至 180°，每步停稳后调用 ``on_point(point)``；
    - ``return_to_zero()``：平稳返回本次扫描零点 ``0.0°`` 并校验到位。
    """

    def __init__(self,
                 dev: JhFoc42V3,
                 gear_ratio: Union[Decimal, int, float, str] = DEFAULT_GEAR_RATIO,
                 max_travel_deg: Union[Decimal, int, float, str] = MAX_TRAVEL_DEG,
                 profile: Optional[Sequence[float]] = FIRMWARE_DEFAULT_PROFILE,
                 max_current: Optional[float] = None,
                 pos_tol_deg: float = DEFAULT_POS_TOL_DEG,
                 deadband_motor_deg: float = DEFAULT_DEADBAND_MOTOR_DEG,
                 settle_s: float = DEFAULT_SETTLE_S,
                 max_corrections: int = DEFAULT_MAX_CORRECTIONS,
                 correct_overshoot: bool = True,
                 strict_position: bool = True,
                 sleep: Optional[Callable[[float], None]] = None,
                 log: Optional[Callable[[str], None]] = None,
                 owns_dev: bool = False,
                 idle_on_exit: bool = False) -> None:
        self.dev = dev
        self.gear_ratio = _parse_decimal(gear_ratio, "减速比 gear_ratio")
        self.max_travel_deg = _parse_decimal(max_travel_deg, "最大行程 max_travel_deg")
        if self.gear_ratio <= 0:
            raise MotorConfigError("减速比必须大于 0: %s" % self.gear_ratio)
        if self.max_travel_deg <= 0 or self.max_travel_deg > MAX_TRAVEL_DEG:
            raise MotorConfigError(
                "最大行程必须在 (0, %s] 度范围内: %s" % (fmt_num(MAX_TRAVEL_DEG), self.max_travel_deg)
            )
        if profile is not None:
            if len(profile) != 3 or any(float(v) <= 0 for v in profile):
                raise MotorConfigError("位置环曲线参数必须为 3 个正数 (max_speed, accel, decel): %r" % (profile,))
            self.profile: Optional[Tuple[float, float, float]] = (
                float(profile[0]), float(profile[1]), float(profile[2])
            )
        else:
            self.profile = None

        self.max_current = float(max_current) if max_current is not None else None
        if self.max_current is not None and not (0.0 < self.max_current <= 3.0):
            raise MotorConfigError("最大电流必须在 (0, 3.0] A 之间: %r" % self.max_current)

        self.pos_tol_deg = float(pos_tol_deg)
        if self.pos_tol_deg <= 0:
            raise MotorConfigError("到位容差 pos_tol_deg 必须大于 0: %r" % pos_tol_deg)

        self.deadband_motor_deg = float(deadband_motor_deg)
        if self.deadband_motor_deg < 0:
            raise MotorConfigError("死区 deadband_motor_deg 不能为负: %r" % deadband_motor_deg)

        self.settle_s = float(settle_s)
        if self.settle_s < 0:
            raise MotorConfigError("消振等待 settle_s 不能为负: %r" % settle_s)

        self.max_corrections = int(max_corrections)
        if self.max_corrections < 0:
            raise MotorConfigError("最大纠偏次数 max_corrections 不能为负: %r" % max_corrections)

        self.correct_overshoot = bool(correct_overshoot)
        self.strict_position = bool(strict_position)
        self.sleep = sleep or dev.sleep
        self.log = log
        self._owns_dev = bool(owns_dev)
        self.idle_on_exit = bool(idle_on_exit)

        self.zero_motor_pos: Optional[float] = None
        self._last_motor_pos: Optional[float] = None
        self._active_profile: Optional[Tuple[float, float, float]] = self.profile

    # -- 生命周期 -----------------------------------------------------------
    @classmethod
    def open(cls, port: str = DEFAULT_PORT, baudrate: int = 115200, attempts: Optional[int] = None,
             dev_log: Optional[Callable[[str], None]] = None, **kwargs: Any) -> "LidarGimbal":
        """打开串口并构造 ``LidarGimbal``（默认端口：Linux 为 /dev/ttyLIDARMOTOR）。"""
        dev = JhFoc42V3.open(port=port, baudrate=baudrate, attempts=attempts, log=dev_log)
        return cls(dev, owns_dev=True, **kwargs)

    def close(self) -> None:
        if self.idle_on_exit:
            try:
                self.release(verify=False)
            except JhFocError:
                pass
        if self._owns_dev:
            self.dev.close()

    def __enter__(self) -> "LidarGimbal":
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()

    # -- 基础控制与状态 ------------------------------------------------------
    def setup(self) -> float:
        """进入位置环、下发运动曲线并记录当前编码器位置作为云台 ``0.0°`` 零点。"""
        dev = self.dev
        dev.read_lines()  # 清空上一次残留应答
        if dev.get_mode() != MODE_POS:
            dev.set_mode(MODE_POS)
        if self.profile is not None:
            dev.set_position_profile(*self.profile)
            self._active_profile = self.profile
        else:
            self._active_profile = None
        if self.max_current is not None:
            dev.set_max_current(self.max_current)
        pos = dev.get_position()
        self.zero_motor_pos = pos
        self._last_motor_pos = pos
        return pos

    def _require_setup(self) -> float:
        if self.zero_motor_pos is None:
            raise MotorError("云台尚未初始化，请先调用 setup()")
        return self.zero_motor_pos

    def _motor_to_gimbal(self, motor_pos: float) -> float:
        zero = self._require_setup()
        return (motor_pos - zero) / float(self.gear_ratio)

    def _gimbal_to_motor(self, target_gimbal_deg: Decimal) -> float:
        zero = self._require_setup()
        return zero + float(target_gimbal_deg * self.gear_ratio)

    def _drain_and_check_errors(self) -> List[str]:
        lines = self.dev.read_lines()
        for line in lines:
            err = self.dev.as_error(line)
            if err is not None:
                self._last_motor_pos = None
                raise err
        return lines

    def _estimate_timeout(self, abs_motor_deg: float) -> float:
        expected = estimate_move_time_s(abs_motor_deg, self._active_profile)
        return max(MIN_MOVE_TIMEOUT_S, expected * 3.0 + 1.5)

    def current_angle_deg(self) -> float:
        """实时回读编码器，返回相对 ``setup()`` 零点的云台角度（度）。"""
        pos = self.dev.get_position()
        self._last_motor_pos = pos
        return self._motor_to_gimbal(pos)

    def emergency_stop(self) -> None:
        """立即发送急停指令 ``JH0+STOP``。"""
        self._last_motor_pos = None
        self.dev.stop()

    def release(self, verify: bool = True) -> None:
        """切回空闲模式，释放电机保持力矩。"""
        self._last_motor_pos = None
        self.dev.set_mode(MODE_IDLE, verify=verify)

    # -- 闭环单点定位 --------------------------------------------------------
    def _validate_target(self, target_gimbal_deg: Union[Decimal, int, float, str]) -> Decimal:
        target = _parse_decimal(target_gimbal_deg, "目标角度 target_gimbal_deg")
        if abs(target) > self.max_travel_deg:
            raise MotorLimitExceededError(
                "目标云台角 %s° 超出允许行程 [-%s°, +%s°]"
                % (fmt_num(target), fmt_num(self.max_travel_deg), fmt_num(self.max_travel_deg))
            )
        return target

    def _wait_move_done(self, desired_motor_pos: float, abs_delta_motor: float) -> float:
        """等待 ``RPos Success!``，消振后回读 ``Gpos``；丢包时做停稳兜底检查。"""
        dev = self.dev
        timeout_s = self._estimate_timeout(abs_delta_motor)
        try:
            reply = dev.wait_for(lambda line: line == "RPos Success!", timeout_s=timeout_s)
        except KeyboardInterrupt:
            self._last_motor_pos = None
            try:
                dev.stop()
            except JhFocError:
                pass
            raise
        except JhFocError:
            self._last_motor_pos = None
            raise

        if reply is not None:
            if self.settle_s > 0:
                self.sleep(self.settle_s)
            self._drain_and_check_errors()
            return dev.get_position()

        # 未收到 RPos Success!：检查是否只是应答丢包且实际已停稳在目标位置
        try:
            p1 = dev.get_position()
            self.sleep(STANDSTILL_CHECK_GAP_S)
            p2 = dev.get_position()
        except JhFocError as exc:
            self._last_motor_pos = None
            raise MotorTimeoutError("等待到位超时（%.2f s），且回读位置失败: %s" % (timeout_s, exc)) from exc

        tol_motor = self.pos_tol_deg * float(self.gear_ratio)
        if abs(p2 - p1) <= STILL_EPS_MOTOR and abs(p2 - desired_motor_pos) <= tol_motor:
            if self.log:
                self.log("未收到 RPos Success!，但编码器已停稳在目标位置（电机 %.3f°）" % p2)
            return p2

        self._last_motor_pos = None
        actual_g = self._motor_to_gimbal(p2)
        target_g = self._motor_to_gimbal(desired_motor_pos)
        raise MotorTimeoutError(
            "等待云台到位超时（%.2f s）：目标 %.4f°，当前实测 %.4f°（电机 %.3f° -> %.3f°），"
            "请检查是否堵转或机械卡阻"
            % (timeout_s, target_g, actual_g, p1, p2)
        )

    def move_to(self, target_gimbal_deg: Union[Decimal, int, float, str], index: int = 0) -> ScanPoint:
        """闭环移动到指定云台角度（相对 ``setup()`` 零点，受 ±180° 硬限位保护）。

        流程：校验行程 -> 计算与当前实测角的电机增量 -> 发 ``RPos`` -> 等 ``RPos Success!``
        -> 消振 -> 回读 ``Gpos``；若因固件偶发双步等原因超差，自动反向微调纠偏。
        """
        self._require_setup()
        target = self._validate_target(target_gimbal_deg)
        desired_motor_pos = self._gimbal_to_motor(target)
        t0 = self.dev.clock()

        self._drain_and_check_errors()
        cur_motor_pos = self._last_motor_pos
        if cur_motor_pos is None:
            cur_motor_pos = self.dev.get_position()

        corrections = 0
        max_attempts = (self.max_corrections + 1) if self.correct_overshoot else 1
        actual_motor_pos = cur_motor_pos

        for attempt in range(max_attempts):
            delta_motor = desired_motor_pos - cur_motor_pos
            if abs(delta_motor) <= self.deadband_motor_deg:
                # 已在目标死区内，重新读一次真实位置确认
                actual_motor_pos = self.dev.get_position()
            else:
                delta_dec = to_decimal(delta_motor).quantize(Q4)
                if delta_dec == 0:
                    actual_motor_pos = self.dev.get_position()
                else:
                    self._drain_and_check_errors()
                    self.dev.move_relative(delta_dec)
                    actual_motor_pos = self._wait_move_done(desired_motor_pos, abs(float(delta_dec)))

            actual_gimbal = self._motor_to_gimbal(actual_motor_pos)
            error_gimbal = actual_gimbal - float(target)
            self._last_motor_pos = actual_motor_pos

            if abs(error_gimbal) <= self.pos_tol_deg:
                t_done = self.dev.clock()
                return ScanPoint(
                    index=index,
                    target_deg=target,
                    actual_deg=actual_gimbal,
                    error_deg=error_gimbal,
                    motor_pos_deg=actual_motor_pos,
                    move_time_s=max(0.0, t_done - t0),
                    timestamp_s=t_done,
                    corrections=corrections,
                )

            cur_motor_pos = actual_motor_pos
            if attempt + 1 < max_attempts:
                corrections += 1
                if self.log:
                    self.log(
                        "步骤 #%d 位置超差（目标 %s°，实测 %+.4f°，误差 %+.4f°），发起第 %d 次闭环纠偏"
                        % (index, fmt_num(target), actual_gimbal, error_gimbal, corrections)
                    )
            else:
                if self.strict_position:
                    raise MotorPositionError(
                        "步骤 #%d 定位超差：目标 %s°，实测 %+.4f°（误差 %+.4f° > 容差 %.4f°，已纠偏 %d 次）"
                        % (index, fmt_num(target), actual_gimbal, error_gimbal, self.pos_tol_deg, corrections)
                    )
                t_done = self.dev.clock()
                return ScanPoint(
                    index=index,
                    target_deg=target,
                    actual_deg=actual_gimbal,
                    error_deg=error_gimbal,
                    motor_pos_deg=actual_motor_pos,
                    move_time_s=max(0.0, t_done - t0),
                    timestamp_s=t_done,
                    corrections=corrections,
                )

        raise AssertionError("unreachable")  # pragma: no cover

    def return_to_zero(self, max_speed: Optional[float] = None) -> ScanPoint:
        """从当前位置平稳回到 ``setup()`` 记录的 ``0.0°`` 零点并校验到位。"""
        self._require_setup()
        orig_profile = self._active_profile
        switched = False
        if max_speed is not None:
            speed = float(max_speed)
            if speed <= 0:
                raise MotorConfigError("回零速度 max_speed 必须大于 0: %r" % max_speed)
            base = orig_profile or FIRMWARE_DEFAULT_PROFILE
            new_profile = (speed, base[1], base[2])
            self.dev.set_position_profile(*new_profile)
            self._active_profile = new_profile
            switched = True
        try:
            return self.move_to(Decimal("0"), index=-1)
        finally:
            if switched and orig_profile is not None:
                try:
                    self.dev.set_position_profile(*orig_profile)
                    self._active_profile = orig_profile
                except JhFocError:
                    pass

    # -- 180° 逐点扫描主循环 -------------------------------------------------
    def scan(self,
             span_deg: Union[Decimal, int, float, str] = DEFAULT_SPAN_DEG,
             step_deg: Union[Decimal, int, float, str] = DEFAULT_STEP_DEG,
             direction: int = 1,
             include_start: bool = True,
             on_point: Optional[Callable[[ScanPoint], None]] = None,
             stop_fn: Optional[Callable[[], bool]] = None,
             return_home: bool = False,
             return_speed: Optional[float] = None) -> ScanSummary:
        """执行 0° -> ``span_deg``（默认 180°）闭环逐点扫描。

        参数
        ----
        span_deg      总扫描角度（度），默认 ``180``，严格限制在 ``(0, max_travel_deg]``；
        step_deg      云台单步角度（度），默认 ``0.1``（对应电机 5°）；
        direction     扫描方向 ``+1`` 或 ``-1``；
        include_start 是否在起点 ``0.0°`` 也采集一点（默认 True：180°/0.1° 共 1801 点、1800 步移动）；
        on_point      每步到位停稳后的同步回调 ``on_point(point: ScanPoint)``，用于触发激光与相机；
        stop_fn       每步前轮询，返回真则优雅停止扫描；
        return_home   完整扫完后是否平稳回零（默认 False，只转 180° 即停在终点）；
        return_speed  回零时的可选电机最大转速（rpm）。
        """
        targets = plan_scan_targets(
            span_deg=span_deg,
            step_deg=step_deg,
            direction=direction,
            include_start=include_start,
            max_travel_deg=self.max_travel_deg,
        )
        span_dec = _parse_decimal(span_deg, "span_deg")
        step_dec = _parse_decimal(step_deg, "step_deg")
        if step_dec * self.gear_ratio < Q4:
            raise MotorConfigError("每步电机端转角不能小于 0.0001°: %s x %s" % (step_dec, self.gear_ratio))

        if self.zero_motor_pos is None:
            self.setup()

        t_scan_start = self.dev.clock()
        points: List[ScanPoint] = []
        completed = True
        idx_offset = 0 if include_start else 1

        for seq, target in enumerate(targets):
            if stop_fn is not None and stop_fn():
                completed = False
                break
            point_idx = seq + idx_offset
            if seq == 0 and include_start and target == 0:
                # 起点 0.0° 已静止就位，读实时编码器位置直接出首点
                self._drain_and_check_errors()
                pos = self.dev.get_position()
                self._last_motor_pos = pos
                actual_g = self._motor_to_gimbal(pos)
                point = ScanPoint(
                    index=point_idx,
                    target_deg=target,
                    actual_deg=actual_g,
                    error_deg=actual_g,
                    motor_pos_deg=pos,
                    move_time_s=0.0,
                    timestamp_s=self.dev.clock(),
                    corrections=0,
                )
            else:
                point = self.move_to(target, index=point_idx)

            points.append(point)
            if on_point is not None:
                on_point(point)

        elapsed_s = max(0.0, self.dev.clock() - t_scan_start)
        reached_deg = points[-1].actual_deg if points else self.current_angle_deg()
        max_abs_err = max((abs(p.error_deg) for p in points), default=0.0)
        total_corr = sum(p.corrections for p in points)

        returned_home = False
        return_error_deg: Optional[float] = None
        if return_home and completed:
            home_pt = self.return_to_zero(max_speed=return_speed)
            returned_home = True
            return_error_deg = home_pt.error_deg

        return ScanSummary(
            span_deg=span_dec,
            step_deg=step_dec,
            direction=direction,
            total_points=len(points),
            expected_points=len(targets),
            reached_deg=reached_deg,
            max_abs_error_deg=max_abs_err,
            total_corrections=total_corr,
            elapsed_s=elapsed_s,
            completed=completed,
            returned_home=returned_home,
            return_error_deg=return_error_deg,
            points=tuple(points),
        )


# --------------------------------------------------------------------------- 命令行界面
_EXAMPLES = """\
示例:
  python3 -m lidar_system.motor --dry-run                 不连串口，预览 180° 闭环扫描计划
  python3 -m lidar_system.motor                           默认扫 180°，每步 0.1°（停在 180°）
  python3 -m lidar_system.motor --return-home             扫完 180° 后自动平稳回零
  python3 -m lidar_system.motor --span 10 --return-home   小角度实机验证：扫 10° 后回零
  python3 -m lidar_system.motor --direction -1            反向扫描 -180°（可配合往复扫描）
  python3 -m lidar_system.motor --save-csv scan.csv       将每步实测角/误差/耗时保存为 CSV
  python3 -m lidar_system.motor move -180                 单次闭环移动 -180°（限位 ±180°）
  python3 -m lidar_system.motor status                    只读状态，不动电机
"""


def _write_csv(path: str, points: Sequence[ScanPoint]) -> None:
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([
            "index", "target_deg", "actual_deg", "error_deg",
            "motor_pos_deg", "move_time_s", "timestamp_s", "corrections",
        ])
        for p in points:
            writer.writerow([
                p.index,
                fmt_num(p.target_deg),
                "%.6f" % p.actual_deg,
                "%.6f" % p.error_deg,
                "%.4f" % p.motor_pos_deg,
                "%.4f" % p.move_time_s,
                "%.6f" % p.timestamp_s,
                p.corrections,
            ])


def _profile_from_args(args: argparse.Namespace) -> Optional[Tuple[float, float, float]]:
    if args.no_posinit:
        return None
    return (args.max_speed, args.accel, args.decel)


def _dry_run_scan(args: argparse.Namespace) -> int:
    ratio = _parse_decimal(args.ratio, "减速比 ratio")
    if ratio <= 0:
        raise MotorConfigError("减速比必须大于 0: %s" % ratio)
    include_start = not args.no_start_point
    targets = plan_scan_targets(
        span_deg=args.span,
        step_deg=args.step,
        direction=args.direction,
        include_start=include_start,
        max_travel_deg=MAX_TRAVEL_DEG,
    )
    span = _parse_decimal(args.span, "span")
    step = _parse_decimal(args.step, "step")
    num_steps = int(span // step)
    motor_step = step * ratio * Decimal(args.direction)
    profile = _profile_from_args(args)
    per_step_s = estimate_move_time_s(float(motor_step), profile) + args.settle + args.dwell + 0.015
    est_scan_s = num_steps * per_step_s + (args.dwell if include_start else 0.0)
    ret_profile = (
        (args.return_speed, profile[1], profile[2])
        if (args.return_speed and profile) else profile
    )
    est_return_s = estimate_move_time_s(float(span * ratio), ret_profile) if args.return_home else 0.0

    print("DRY RUN：不连接串口，仅显示 180° 闭环扫描计划。")
    print("范围   : 云台 0° -> %s°（硬限位 ±%s°）   步距 %s°   共 %d 步 / %d 个采样点" % (
        _signed(span * Decimal(args.direction), 2), fmt_num(MAX_TRAVEL_DEG),
        fmt_num(step), num_steps, len(targets)))
    print("换算   : 减速比 %s:1   每步电机转角 %s°   位置容差 ±%.4f°   消振 %.3f s   停留 %.3f s" % (
        fmt_num(ratio), _signed(motor_step, 4), args.pos_tol, args.settle, args.dwell))
    print("预估   : 单步约 %.3f s   扫描总耗时约 %.1f s（%.1f 分钟）%s" % (
        per_step_s, est_scan_s, est_scan_s / 60.0,
        "   回零约 %.1f s" % est_return_s if args.return_home else "   扫完停在终点（不自动回零）"))
    preview = targets[:5]
    for i, t in enumerate(preview):
        idx = i if include_start else i + 1
        print("  点 #%-4d 目标云台 %s° -> 等待 RPos Success! -> 消振 -> 读 Gpos -> 触发采图回调"
              % (idx, _signed(t, 4)))
    if len(targets) > 6:
        print("  ... （共省略 %d 点）" % (len(targets) - 6))
    if len(targets) > 5:
        last_idx = len(targets) - 1 if include_start else len(targets)
        print("  点 #%-4d 目标云台 %s° -> 等待 RPos Success! -> 消振 -> 读 Gpos -> 触发采图回调"
              % (last_idx, _signed(targets[-1], 4)))
    if args.return_home:
        print("  [回零] 闭环平滑返回 0.0000°（电机 %s°）并校验 Gpos" % _signed(-span * ratio * Decimal(args.direction), 2))
    return 0


def cmd_scan(args: argparse.Namespace) -> int:
    if args.dwell < 0:
        raise MotorConfigError("--dwell 不能为负数: %r" % args.dwell)
    if args.dry_run:
        return _dry_run_scan(args)

    # 先校验参数再开串口，避免无效参数误触硬件
    include_start = not args.no_start_point
    plan_scan_targets(
        span_deg=args.span, step_deg=args.step, direction=args.direction,
        include_start=include_start, max_travel_deg=MAX_TRAVEL_DEG,
    )

    t0 = time.monotonic()
    dev_log = (lambda text: print("[%7.3fs] %s" % (time.monotonic() - t0, text))) if args.verbose else None
    gimbal_log = (lambda text: print("[%7.3fs] [闭环] %s" % (time.monotonic() - t0, text))) if not args.quiet else None

    with LidarGimbal.open(
        port=args.port,
        dev_log=dev_log,
        gear_ratio=args.ratio,
        max_travel_deg=MAX_TRAVEL_DEG,
        profile=_profile_from_args(args),
        max_current=args.current,
        pos_tol_deg=args.pos_tol,
        settle_s=args.settle,
        correct_overshoot=not args.no_correct,
        log=gimbal_log,
        idle_on_exit=args.idle_on_exit,
    ) as gimbal:
        gimbal.setup()
        st = gimbal.dev.status()
        span_dec = _parse_decimal(args.span, "span")
        step_dec = _parse_decimal(args.step, "step")
        num_steps = int(span_dec // step_dec)
        total_pts = num_steps + (1 if include_start else 0)

        print("驱动器 : %s" % _describe_port(gimbal.dev.port))
        print("状态   : 模式 %s (mode%d)  电压 %.2f V  温度 %.1f °C  编码器 %d" % (
            MODE_NAMES.get(st["mode"], "?"), st["mode"], st["voltage"], st["temperature"], st["encoder"]))
        print("扫描   : 云台 0° -> %s°（限位 ±%s°）  步距 %s°  减速比 %s:1  共 %d 步 / %d 点" % (
            _signed(span_dec * Decimal(args.direction), 2), fmt_num(MAX_TRAVEL_DEG),
            fmt_num(step_dec), fmt_num(gimbal.gear_ratio), num_steps, total_pts))

        progress_every = max(1, int(round(1.0 / float(step_dec))))  # 约每 1° 打印一行

        def on_point(pt: ScanPoint) -> None:
            if args.dwell > 0:
                gimbal.sleep(args.dwell)
            if not args.quiet and (pt.index == 0 or pt.index % progress_every == 0 or pt.index == num_steps
                                   or pt.corrections > 0):
                corr_tag = "  [纠偏×%d]" % pt.corrections if pt.corrections else ""
                print("#%-4d 目标 %s°  实测 %s°  误差 %s°  用时 %.3fs%s" % (
                    pt.index, _signed(pt.target_deg, 4), _signed(pt.actual_deg, 4),
                    _signed(pt.error_deg, 4), pt.move_time_s, corr_tag))

        try:
            summary = gimbal.scan(
                span_deg=args.span,
                step_deg=args.step,
                direction=args.direction,
                include_start=include_start,
                on_point=on_point,
                return_home=args.return_home,
                return_speed=args.return_speed,
            )
        except KeyboardInterrupt:
            try:
                cur_deg = gimbal.current_angle_deg()
                pos_hint = "当前云台实测角度 %s°" % _signed(cur_deg, 4)
            except JhFocError:
                pos_hint = "当前位置未能回读"
            print("\n已中断扫描（Ctrl+C），电机已急停。%s。" % pos_hint, file=sys.stderr)
            return 130

        if args.save_csv:
            _write_csv(args.save_csv, summary.points)
            print("数据   : 已写入 %s（%d 行）" % (args.save_csv, len(summary.points)))

        print("结束   : 完成 %d/%d 点，用时 %.1f s；实测到达 %s°，最大绝对误差 %.4f°，累计纠偏 %d 次。" % (
            summary.total_points, summary.expected_points, summary.elapsed_s,
            _signed(summary.reached_deg, 4), summary.max_abs_error_deg, summary.total_corrections))
        if summary.returned_home:
            print("回零   : 已平滑回到 0.0000°（实测残余误差 %s°）。" % _signed(summary.return_error_deg, 4))
        else:
            print("提示   : 云台停在 %s°；如需扫完自动回零请加 --return-home，或用 --direction %d 反向回扫。" % (
                _signed(summary.reached_deg, 4), -args.direction))
    return 0


def cmd_move(args: argparse.Namespace) -> int:
    target = _parse_decimal(args.angle, "angle")
    if abs(target) > MAX_TRAVEL_DEG:
        raise MotorLimitExceededError(
            "单次移动角度 %s° 超出允许最大行程 [-%s°, +%s°]"
            % (fmt_num(target), fmt_num(MAX_TRAVEL_DEG), fmt_num(MAX_TRAVEL_DEG))
        )
    t0 = time.monotonic()
    dev_log = (lambda text: print("[%7.3fs] %s" % (time.monotonic() - t0, text))) if args.verbose else None
    with LidarGimbal.open(
        port=args.port,
        dev_log=dev_log,
        gear_ratio=args.ratio,
        max_travel_deg=MAX_TRAVEL_DEG,
        profile=_profile_from_args(args),
        max_current=args.current,
        pos_tol_deg=args.pos_tol,
        settle_s=args.settle,
        correct_overshoot=not args.no_correct,
        idle_on_exit=args.idle_on_exit,
    ) as gimbal:
        gimbal.setup()
        print("驱动器 : %s" % _describe_port(gimbal.dev.port))
        print("移动   : 相对当前位置闭环转动 %s°（电机 %s°）..." % (
            _signed(target, 4), _signed(target * gimbal.gear_ratio, 4)))
        pt = gimbal.move_to(target, index=1)
        print("到位   : 实测 %s°（误差 %s°），用时 %.2f s，纠偏 %d 次。" % (
            _signed(pt.actual_deg, 4), _signed(pt.error_deg, 4), pt.move_time_s, pt.corrections))
    return 0


def cmd_status(args: argparse.Namespace) -> int:
    with JhFoc42V3.open(args.port) as dev:
        st = dev.status()
        port_desc = _describe_port(dev.port)
    print("串口   : %s" % port_desc)
    print("模式   : %s (mode%d)" % (MODE_NAMES.get(st["mode"], "?"), st["mode"]))
    print("位置   : %.3f °   (电机端，多圈；折合云台 %.4f °)" % (st["position"], st["position"] / float(DEFAULT_GEAR_RATIO)))
    print("角度   : %.3f °   (单圈，-180~180)" % st["angle"])
    print("速度   : %.3f rpm" % st["speed"])
    print("力矩   : %.3f A   (Iq)" % st["torque"])
    print("温度   : %.2f °C" % st["temperature"])
    print("电压   : %.2f V" % st["voltage"])
    print("编码器 : %d" % st["encoder"])
    return 0


def cmd_stop(args: argparse.Namespace) -> int:
    with JhFoc42V3.open(args.port) as dev:
        dev.stop()
    print("已发送急停 JH0+STOP。")
    return 0


def cmd_idle(args: argparse.Namespace) -> int:
    with JhFoc42V3.open(args.port) as dev:
        dev.set_mode(MODE_IDLE)
    print("已切到空闲模式，电机不再输出。")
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
    "scan": cmd_scan,
    "move": cmd_move,
    "status": cmd_status,
    "stop": cmd_stop,
    "idle": cmd_idle,
    "ports": cmd_ports,
}

_DEFAULTS = {
    "port": DEFAULT_PORT,
    "span": str(DEFAULT_SPAN_DEG),
    "step": str(DEFAULT_STEP_DEG),
    "ratio": str(DEFAULT_GEAR_RATIO),
    "direction": 1,
    "settle": DEFAULT_SETTLE_S,
    "dwell": 0.0,
    "pos_tol": DEFAULT_POS_TOL_DEG,
    "no_correct": False,
    "no_start_point": False,
    "return_home": False,
    "return_speed": None,
    "max_speed": FIRMWARE_DEFAULT_PROFILE[0],
    "accel": FIRMWARE_DEFAULT_PROFILE[1],
    "decel": FIRMWARE_DEFAULT_PROFILE[2],
    "no_posinit": False,
    "current": None,
    "idle_on_exit": False,
    "save_csv": None,
    "quiet": False,
    "verbose": False,
    "dry_run": False,
}


def build_parser() -> argparse.ArgumentParser:
    # 所有共享参数均使用 SUPPRESS，默认值统一由 main() 的 Namespace 提供，
    # 避免顶层 parser 与子命令 parser 同名参数互相覆盖。
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--port", default=argparse.SUPPRESS, metavar="PORT",
                        help="串口名（Linux 默认 %s；auto 按 USB VID:PID 自动找）" % DEFAULT_PORT)

    motion_opts = argparse.ArgumentParser(add_help=False)
    motion_opts.add_argument("--ratio", default=argparse.SUPPRESS, metavar="N",
                             help="减速器减速比（默认 %s，MINIF11-50-B）" % DEFAULT_GEAR_RATIO)
    motion_opts.add_argument("--settle", type=float, default=argparse.SUPPRESS, metavar="SEC",
                             help="收到 RPos Success! 后的消振等待时间，秒（默认 %.3f）" % DEFAULT_SETTLE_S)
    motion_opts.add_argument("--pos-tol", type=float, default=argparse.SUPPRESS, metavar="DEG",
                             help="到位允许误差，云台端度（默认 %.3f）" % DEFAULT_POS_TOL_DEG)
    motion_opts.add_argument("--no-correct", action="store_true", default=argparse.SUPPRESS,
                             help="禁用超差自动纠偏")
    motion_opts.add_argument("--max-speed", type=float, default=argparse.SUPPRESS, metavar="RPM",
                             help="位置环最大速度 rpm（默认 %s）" % FIRMWARE_DEFAULT_PROFILE[0])
    motion_opts.add_argument("--accel", type=float, default=argparse.SUPPRESS, metavar="RPM/S",
                             help="位置环加速加速度 rpm/s（默认 %s）" % FIRMWARE_DEFAULT_PROFILE[1])
    motion_opts.add_argument("--decel", type=float, default=argparse.SUPPRESS, metavar="RPM/S",
                             help="位置环减速加速度 rpm/s（默认 %s）" % FIRMWARE_DEFAULT_PROFILE[2])
    motion_opts.add_argument("--no-posinit", action="store_true", default=argparse.SUPPRESS,
                             help="不下发位置环曲线参数，沿用驱动器当前值")
    motion_opts.add_argument("--current", type=float, default=argparse.SUPPRESS, metavar="A",
                             help="最大输出电流 0~3 A（不给则不动）")
    motion_opts.add_argument("--idle-on-exit", action="store_true", default=argparse.SUPPRESS,
                             help="退出时释放电机（默认保持位置环锁定）")
    motion_opts.add_argument("--verbose", action="store_true", default=argparse.SUPPRESS,
                             help="带时间戳打印串口收发原始行")

    scan_opts = argparse.ArgumentParser(add_help=False)
    scan_opts.add_argument("--span", default=argparse.SUPPRESS, metavar="DEG",
                           help="总扫描角度，度，范围 (0, %s]（默认 %s）" % (MAX_TRAVEL_DEG, DEFAULT_SPAN_DEG))
    scan_opts.add_argument("--step", default=argparse.SUPPRESS, metavar="DEG",
                           help="每步云台转角，度（默认 %s）" % DEFAULT_STEP_DEG)
    scan_opts.add_argument("--direction", type=int, choices=(1, -1), default=argparse.SUPPRESS, metavar="±1",
                           help="扫描方向：1 或 -1（默认 1）")
    scan_opts.add_argument("--dwell", type=float, default=argparse.SUPPRESS, metavar="SEC",
                           help="每步到位后的模拟采图停留时间，秒（默认 0）")
    scan_opts.add_argument("--no-start-point", action="store_true", default=argparse.SUPPRESS,
                           help="不在 0° 起点触发首点回调，只采集 0.1°..span")
    scan_opts.add_argument("--return-home", action="store_true", default=argparse.SUPPRESS,
                           help="扫完后自动闭环平稳回到 0° 起点（默认停在终点）")
    scan_opts.add_argument("--return-speed", type=float, default=argparse.SUPPRESS, metavar="RPM",
                           help="回零时的电机最大转速 rpm（默认同 --max-speed）")
    scan_opts.add_argument("--save-csv", default=argparse.SUPPRESS, metavar="PATH",
                           help="保存每步实测角度、误差与耗时到 CSV 文件")
    scan_opts.add_argument("--quiet", action="store_true", default=argparse.SUPPRESS,
                           help="不打印每步进度")
    scan_opts.add_argument("--dry-run", action="store_true", default=argparse.SUPPRESS,
                           help="不连串口，仅显示 180° 扫描计划与耗时估算")

    p = argparse.ArgumentParser(
        description="激光三角法激光雷达云台 180° 闭环步进电机控制（0.1°/步，默认只转 180°）。",
        parents=[common, motion_opts, scan_opts],
        epilog=_EXAMPLES,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    p.add_argument("--version", action="version", version="%(prog)s " + __version__)

    sub = p.add_subparsers(dest="cmd", metavar="COMMAND")
    sub.add_parser("scan", parents=[common, motion_opts, scan_opts],
                   help="闭环逐点扫描（默认 0° -> 180°，每步 0.1°）")
    m = sub.add_parser("move", parents=[common, motion_opts],
                       help="相对当前位置闭环移动指定角度（限位 ±180°）")
    m.add_argument("angle", metavar="DEG", help="目标相对角度（度），范围 [-180, 180]")
    sub.add_parser("status", parents=[common], help="只读：查询驱动器状态，不动电机")
    sub.add_parser("stop", parents=[common], help="急停：发送 JH0+STOP")
    sub.add_parser("idle", parents=[common], help="切空闲模式，释放电机")
    sub.add_parser("ports", help="列出串口并标出驱动器")
    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv, namespace=argparse.Namespace(**_DEFAULTS))
    _tolerant_stdout()
    args.cmd = args.cmd or "scan"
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
