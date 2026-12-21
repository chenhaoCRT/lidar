# -*- coding: utf-8 -*-
"""lidar_system.motor 单元测试（完全离线，绝不触碰 /dev/ttyLIDARMOTOR 真机）。

运行::

    python3 -m unittest discover -s tests -v
"""
from __future__ import annotations

import contextlib
import csv
import io
import os
import subprocess
import sys
import tempfile
import unittest
from decimal import Decimal
from pathlib import Path
from unittest import mock

_REPO_ROOT = Path(__file__).resolve().parent.parent
_DRIVER_DIR = _REPO_ROOT / "jh_foc42v3_driver"
for _p in (str(_REPO_ROOT), str(_DRIVER_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import test_jh_foc42v3 as driver_tests  # noqa: E402
from jh_foc42v3_driver.jh_foc42v3 import (  # noqa: E402
    DEFAULT_PORT,
    MODE_IDLE,
    MODE_POS,
    JhFoc42V3,
    JhFocLimit,
    JhFocModeError,
    JhFocProtecting,
)
from lidar_system import motor as lm  # noqa: E402
from lidar_system.motor import (  # noqa: E402
    DEFAULT_SPAN_DEG,
    MAX_TRAVEL_DEG,
    LidarGimbal,
    MotorConfigError,
    MotorError,
    MotorLimitExceededError,
    MotorPositionError,
    MotorTimeoutError,
    estimate_move_time_s,
    plan_scan_targets,
)

FakeClock = driver_tests.FakeClock
FakeSerial = driver_tests.FakeSerial


def make_rig(variant: str = "factory", initial_motor_pos: float = 0.0, **gimbal_kwargs):
    """构造完全离线的 (clock, fake_serial, dev, gimbal) 测试夹具。"""
    clock = FakeClock()
    fake = FakeSerial(clock, variant=variant)
    fake.pos = float(initial_motor_pos)
    fake.target = float(initial_motor_pos)
    dev = JhFoc42V3(fake, clock=clock, sleep=clock.sleep)
    gimbal_kwargs.setdefault("settle_s", 0.02)
    gimbal = LidarGimbal(dev, sleep=clock.sleep, **gimbal_kwargs)
    return clock, fake, dev, gimbal


class PlanAndMathTests(unittest.TestCase):
    def test_default_plan_is_180_deg_0_1_step(self):
        targets = plan_scan_targets()
        self.assertEqual(DEFAULT_SPAN_DEG, Decimal("180"))
        self.assertEqual(MAX_TRAVEL_DEG, Decimal("180"))
        self.assertEqual(len(targets), 1801)
        self.assertEqual(targets[0], Decimal("0"))
        self.assertEqual(targets[1], Decimal("0.1"))
        self.assertEqual(targets[-1], Decimal("180.0"))

    def test_plan_without_start_point(self):
        targets = plan_scan_targets(span_deg="180", step_deg="0.1", include_start=False)
        self.assertEqual(len(targets), 1800)
        self.assertEqual(targets[0], Decimal("0.1"))
        self.assertEqual(targets[-1], Decimal("180.0"))

    def test_plan_negative_direction(self):
        targets = plan_scan_targets(span_deg="180", step_deg="1", direction=-1)
        self.assertEqual(len(targets), 181)
        self.assertEqual(targets[0], Decimal("0"))
        self.assertEqual(targets[1], Decimal("-1"))
        self.assertEqual(targets[-1], Decimal("-180"))

    def test_plan_rejects_over_180_degrees(self):
        with self.assertRaises(MotorLimitExceededError):
            plan_scan_targets(span_deg="180.1", step_deg="0.1")
        with self.assertRaises(MotorLimitExceededError):
            plan_scan_targets(span_deg="360", step_deg="0.1")

    def test_plan_rejects_invalid_span_and_step(self):
        with self.assertRaises(MotorConfigError):
            plan_scan_targets(span_deg="0", step_deg="0.1")
        with self.assertRaises(MotorConfigError):
            plan_scan_targets(span_deg="-10", step_deg="0.1")
        with self.assertRaises(MotorConfigError):
            plan_scan_targets(span_deg="10", step_deg="0")
        with self.assertRaises(MotorConfigError):
            plan_scan_targets(span_deg="10", step_deg="0.3")  # 非整数倍
        with self.assertRaises(MotorConfigError):
            plan_scan_targets(span_deg="10", step_deg="1", direction=0)

    def test_estimate_move_time_triangular_and_trapezoidal(self):
        # 5 度（云台 0.1°）：三角形曲线 ≈ 91.3 ms
        t_5 = estimate_move_time_s(5.0)
        self.assertAlmostEqual(t_5, driver_tests.MOVE_TIME_5DEG, places=4)
        # 9000 度（云台 180°）：120 rpm 梯形曲线 ≈ 12.8 s
        t_9000 = estimate_move_time_s(9000.0)
        self.assertAlmostEqual(t_9000, 12.8, places=2)
        self.assertEqual(estimate_move_time_s(0.0), 0.0)


class ClosedLoopGimbalTests(unittest.TestCase):
    def test_setup_enters_pos_mode_and_records_zero(self):
        _, fake, _, gimbal = make_rig(initial_motor_pos=146.14)
        zero = gimbal.setup()
        self.assertEqual(fake.mode, MODE_POS)
        self.assertAlmostEqual(zero, 146.14, places=3)
        self.assertAlmostEqual(gimbal.current_angle_deg(), 0.0, places=4)

    def test_move_before_setup_raises(self):
        _, _, _, gimbal = make_rig()
        with self.assertRaises(MotorError):
            gimbal.move_to("0.1")

    def test_hard_limit_blocks_over_180_before_sending(self):
        _, fake, _, gimbal = make_rig()
        gimbal.setup()
        writes_before = len(fake.writes)
        with self.assertRaises(MotorLimitExceededError):
            gimbal.move_to("180.1")
        with self.assertRaises(MotorLimitExceededError):
            gimbal.move_to("-180.1")
        self.assertEqual(len(fake.writes), writes_before)

    def test_config_rejects_max_travel_over_180(self):
        clock = FakeClock()
        fake = FakeSerial(clock)
        dev = JhFoc42V3(fake, clock=clock, sleep=clock.sleep)
        with self.assertRaises(MotorConfigError):
            LidarGimbal(dev, max_travel_deg=181)

    def test_callback_fires_only_after_motor_has_arrived_and_settled(self):
        _, fake, _, gimbal = make_rig(initial_motor_pos=200.0, settle_s=0.02)
        gimbal.setup()
        observed = []

        def on_point(pt):
            # 回调触发时电机必须已停稳在目标位置（不是还在运动途中）
            self.assertIsNone(fake._move)
            real_gimbal = (fake.pos - 200.0) / 50.0
            self.assertAlmostEqual(real_gimbal, float(pt.target_deg), places=3)
            self.assertAlmostEqual(pt.actual_deg, real_gimbal, places=4)
            observed.append(pt)

        summary = gimbal.scan(span_deg="1.0", step_deg="0.1", on_point=on_point)
        self.assertTrue(summary.completed)
        self.assertEqual(summary.total_points, 11)
        self.assertEqual(len(observed), 11)
        self.assertEqual(observed[0].index, 0)
        self.assertEqual(observed[0].move_time_s, 0.0)
        self.assertAlmostEqual(observed[-1].actual_deg, 1.0, places=4)
        self.assertLess(summary.max_abs_error_deg, 0.001)
        self.assertEqual(summary.total_corrections, 0)

    def test_full_180_deg_scan_at_0_1_step_factory_firmware(self):
        # 完整 180° / 0.1° 仿真扫描：1800 步移动、1801 采样点，最终严格停在 +180.000°
        _, fake, _, gimbal = make_rig(variant="factory", initial_motor_pos=1234.5, settle_s=0.01)
        gimbal.setup()
        summary = gimbal.scan(span_deg="180", step_deg="0.1", direction=1)
        self.assertTrue(summary.completed)
        self.assertEqual(summary.expected_points, 1801)
        self.assertEqual(summary.total_points, 1801)
        self.assertAlmostEqual(summary.reached_deg, 180.0, places=3)
        self.assertAlmostEqual((fake.pos - 1234.5) / 50.0, 180.0, places=3)
        self.assertLess(summary.max_abs_error_deg, 0.002)
        self.assertEqual(summary.total_corrections, 0)
        self.assertFalse(summary.returned_home)

    def test_negative_180_deg_scan_and_return_home(self):
        _, fake, _, gimbal = make_rig(variant="opensrc", initial_motor_pos=500.0, settle_s=0.01)
        gimbal.setup()
        summary = gimbal.scan(
            span_deg="180", step_deg="1", direction=-1, return_home=True, return_speed=240.0
        )
        self.assertTrue(summary.completed)
        self.assertEqual(summary.total_points, 181)
        self.assertAlmostEqual(summary.reached_deg, -180.0, places=3)
        self.assertTrue(summary.returned_home)
        self.assertIsNotNone(summary.return_error_deg)
        self.assertLess(abs(summary.return_error_deg), 0.002)
        # 电机已回到 500.0° 零点，且位置环曲线已恢复默认值
        self.assertAlmostEqual(fake.pos, 500.0, places=2)
        self.assertEqual(fake.profile[0], 120.0)

    def test_firmware_double_execution_bug_is_detected_and_auto_corrected(self):
        """复现真机已知问题：第 7 条 RPos 被固件执行两次（多转 5° 电机 = 0.1° 云台）。
        验证闭环控制器能自动检测、反向纠偏回目标角，且后续点与总行程保持 0 误差。
        """
        logs = []
        _, fake, _, gimbal = make_rig(initial_motor_pos=100.0, settle_s=0.01, log=logs.append)
        gimbal.setup()

        def inject_double_step(f):
            # 在固件执行本次 RPos+5 之前先偷偷把 target 多加一次 +5°（等效单条指令执行两次）
            f.target = driver_tests.f32(f.target + 5.0)

        fake.on_rpos[7] = inject_double_step

        summary = gimbal.scan(span_deg="1.5", step_deg="0.1", direction=1)
        self.assertTrue(summary.completed)
        self.assertEqual(summary.total_corrections, 1)
        self.assertEqual(summary.points[7].corrections, 1)
        self.assertAlmostEqual(summary.points[7].actual_deg, 0.7, places=3)
        self.assertAlmostEqual(summary.reached_deg, 1.5, places=3)
        self.assertLess(summary.max_abs_error_deg, 0.002)
        self.assertTrue(any("纠偏" in msg for msg in logs))

    def test_double_execution_with_correct_disabled_strict_raises(self):
        _, fake, _, gimbal = make_rig(correct_overshoot=False, strict_position=True)
        gimbal.setup()
        fake.on_rpos[1] = lambda f: setattr(f, "target", driver_tests.f32(f.target + 5.0))
        with self.assertRaises(MotorPositionError):
            gimbal.move_to("0.1", index=1)

    def test_double_execution_non_strict_records_true_actual_angle(self):
        _, fake, _, gimbal = make_rig(correct_overshoot=False, strict_position=False)
        gimbal.setup()
        fake.on_rpos[1] = lambda f: setattr(f, "target", driver_tests.f32(f.target + 5.0))
        pt = gimbal.move_to("0.1", index=1)
        self.assertAlmostEqual(pt.actual_deg, 0.2, places=3)
        self.assertAlmostEqual(pt.error_deg, 0.1, places=3)

    def test_dropped_rpos_success_falls_back_to_gpos_standstill(self):
        _, fake, _, gimbal = make_rig(settle_s=0.01)
        gimbal.setup()
        # 模拟固件走完了位置，但把 RPos Success! 丢包了
        orig_finish = fake._finish_move

        def silent_finish():
            fake.pending = None
            orig_finish()

        fake._finish_move = silent_finish
        pt = gimbal.move_to("0.1", index=1)
        self.assertAlmostEqual(pt.actual_deg, 0.1, places=3)

    def test_stall_raises_motor_timeout_error(self):
        _, fake, _, gimbal = make_rig()
        gimbal.setup()
        fake.stall = True
        with self.assertRaises(MotorTimeoutError):
            gimbal.move_to("0.1", index=1)

    def test_limit_and_protecting_and_mode_error_fail_fast(self):
        _, fake, _, gimbal = make_rig()
        gimbal.setup()
        fake.limit_pos = True
        with self.assertRaises(JhFocLimit):
            gimbal.move_to("0.1", index=1)

        _, fake2, _, gimbal2 = make_rig()
        gimbal2.setup()
        fake2.on_rpos[1] = lambda f: (setattr(f, "mode", MODE_IDLE), f._reply("Protecting!"))
        with self.assertRaises(JhFocProtecting):
            gimbal2.move_to("0.1", index=1)

        _, fake3, _, gimbal3 = make_rig()
        gimbal3.setup()
        fake3.mode = MODE_IDLE  # 扫描中掉电复位到 IDLE 不能静默继续，否则零点失效
        with self.assertRaises(JhFocModeError):
            gimbal3.move_to("0.1", index=1)

    def test_stop_fn_gracefully_aborts_scan(self):
        _, fake, _, gimbal = make_rig(settle_s=0.0)
        gimbal.setup()
        seen = []
        summary = gimbal.scan(
            span_deg="5.0",
            step_deg="0.1",
            on_point=seen.append,
            stop_fn=lambda: len(seen) >= 6,
            return_home=True,
        )
        self.assertFalse(summary.completed)
        self.assertFalse(summary.returned_home)
        self.assertEqual(summary.total_points, 6)
        self.assertAlmostEqual(summary.reached_deg, 0.5, places=3)
        self.assertAlmostEqual(fake.pos, 25.0, places=2)

    def test_keyboard_interrupt_mid_move_sends_stop(self):
        _, fake, dev, gimbal = make_rig()
        gimbal.setup()
        with mock.patch.object(dev, "wait_for", side_effect=KeyboardInterrupt):
            with self.assertRaises(KeyboardInterrupt):
                gimbal.move_to("10.0", index=1)
        self.assertIn(b"JH0+STOP", fake.writes)

    def test_move_within_deadband_skips_rpos_but_reads_gpos(self):
        _, fake, _, gimbal = make_rig(initial_motor_pos=50.0)
        gimbal.setup()
        rpos_before = fake.rpos_count
        pt = gimbal.move_to("0", index=0)
        self.assertEqual(fake.rpos_count, rpos_before)
        self.assertAlmostEqual(pt.actual_deg, 0.0, places=4)


class CliTests(unittest.TestCase):
    def _run_cli(self, argv):
        buf_out, buf_err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(buf_out), contextlib.redirect_stderr(buf_err):
            rc = lm.main(argv)
        return rc, buf_out.getvalue(), buf_err.getvalue()

    def test_dry_run_default_is_180_deg(self):
        rc, out, err = self._run_cli(["--dry-run"])
        self.assertEqual(rc, 0, err)
        self.assertIn("+180.00°", out)
        self.assertIn("1800 步 / 1801 个采样点", out)
        self.assertIn("±180°", out)

    def test_dry_run_scan_subcommand_parses_options(self):
        rc, out, err = self._run_cli(["scan", "--span", "90", "--step", "0.5", "--return-home", "--dry-run"])
        self.assertEqual(rc, 0, err)
        self.assertIn("+90.00°", out)
        self.assertIn("180 步 / 181 个采样点", out)
        self.assertIn("[回零]", out)

    def test_cli_rejects_span_over_180_without_opening_port(self):
        with mock.patch.object(JhFoc42V3, "open", side_effect=AssertionError("不应打开串口")):
            rc, _, err = self._run_cli(["--span", "181"])
        self.assertEqual(rc, 2)
        self.assertIn("180", err)

    def test_cli_rejects_move_over_180_without_opening_port(self):
        with mock.patch.object(JhFoc42V3, "open", side_effect=AssertionError("不应打开串口")):
            rc, _, err = self._run_cli(["move", "180.5"])
        self.assertEqual(rc, 2)
        self.assertIn("180", err)

    def test_cli_scan_and_save_csv_and_return_home_with_fake_device(self):
        clock = FakeClock()
        fake = FakeSerial(clock)
        dev = JhFoc42V3(fake, clock=clock, sleep=clock.sleep)
        opened_ports = []

        def fake_open(port=DEFAULT_PORT, **kwargs):
            opened_ports.append(port)
            return dev

        with tempfile.TemporaryDirectory() as tmpdir:
            csv_path = os.path.join(tmpdir, "scan.csv")
            with mock.patch.object(JhFoc42V3, "open", side_effect=fake_open):
                rc, out, err = self._run_cli([
                    "scan", "--span", "1.0", "--step", "0.1",
                    "--settle", "0.01", "--return-home", "--idle-on-exit",
                    "--save-csv", csv_path,
                ])
            self.assertEqual(rc, 0, err)
            self.assertEqual(opened_ports, [DEFAULT_PORT])
            self.assertIn("完成 11/11 点", out)
            self.assertIn("已平滑回到 0.0000°", out)
            self.assertEqual(fake.mode, MODE_IDLE)
            self.assertAlmostEqual(fake.pos, 0.0, places=2)

            with open(csv_path, encoding="utf-8") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 11)
            self.assertEqual(rows[0]["target_deg"], "0")
            self.assertEqual(rows[-1]["target_deg"], "1")

    def test_cli_move_negative_180_with_fake_device(self):
        clock = FakeClock()
        fake = FakeSerial(clock)
        fake.pos = 9000.0
        fake.target = 9000.0
        dev = JhFoc42V3(fake, clock=clock, sleep=clock.sleep)
        with mock.patch.object(JhFoc42V3, "open", return_value=dev):
            rc, out, err = self._run_cli(["move", "-180", "--settle", "0.01"])
        self.assertEqual(rc, 0, err)
        self.assertIn("-180.0000°", out)
        self.assertAlmostEqual(fake.pos, 0.0, places=2)

    def test_cli_status_stop_idle_with_fake_device(self):
        clock = FakeClock()
        fake = FakeSerial(clock)
        dev = JhFoc42V3(fake, clock=clock, sleep=clock.sleep)
        with mock.patch.object(JhFoc42V3, "open", return_value=dev):
            rc1, out1, _ = self._run_cli(["status"])
            rc2, out2, _ = self._run_cli(["stop"])
            rc3, out3, _ = self._run_cli(["idle"])
        self.assertEqual((rc1, rc2, rc3), (0, 0, 0))
        self.assertIn("模式", out1)
        self.assertIn("急停", out2)
        self.assertIn("空闲", out3)

    def test_module_entrypoint_dry_run_has_no_warnings(self):
        proc = subprocess.run(
            [sys.executable, "-m", "lidar_system.motor", "--dry-run"],
            cwd=str(_REPO_ROOT),
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertEqual(proc.stderr, "")
        self.assertIn("+180.00°", proc.stdout)

    def test_cli_keyboard_interrupt_returns_130_and_releases_when_requested(self):
        clock = FakeClock()
        fake = FakeSerial(clock)
        dev = JhFoc42V3(fake, clock=clock, sleep=clock.sleep)
        with mock.patch.object(JhFoc42V3, "open", return_value=dev):
            with mock.patch.object(LidarGimbal, "scan", side_effect=KeyboardInterrupt):
                rc, _, err = self._run_cli(["--span", "10", "--idle-on-exit"])
        self.assertEqual(rc, 130)
        self.assertIn("已中断扫描", err)
        self.assertEqual(fake.mode, MODE_IDLE)


if __name__ == "__main__":
    unittest.main()
