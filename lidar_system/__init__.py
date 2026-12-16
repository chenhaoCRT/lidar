# -*- coding: utf-8 -*-
"""激光三角法激光雷达上位机系统。"""
from __future__ import annotations

from importlib import import_module
from typing import Any

_MOTOR_EXPORTS = {
    "DEFAULT_DEADBAND_MOTOR_DEG",
    "DEFAULT_GEAR_RATIO",
    "DEFAULT_MAX_CORRECTIONS",
    "DEFAULT_POS_TOL_DEG",
    "DEFAULT_SETTLE_S",
    "DEFAULT_SPAN_DEG",
    "DEFAULT_STEP_DEG",
    "MAX_TRAVEL_DEG",
    "LidarGimbal",
    "MotorConfigError",
    "MotorError",
    "MotorLimitExceededError",
    "MotorPositionError",
    "MotorTimeoutError",
    "ScanPoint",
    "ScanSummary",
    "estimate_move_time_s",
    "plan_scan_targets",
}

__all__ = sorted(_MOTOR_EXPORTS)


def __getattr__(name: str) -> Any:
    if name in _MOTOR_EXPORTS:
        mod = import_module(".motor", __name__)
        return getattr(mod, name)
    raise AttributeError("module %r has no attribute %r" % (__name__, name))
