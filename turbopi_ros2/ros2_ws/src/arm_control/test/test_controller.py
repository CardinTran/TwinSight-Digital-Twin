from dataclasses import replace
from pathlib import Path
import unittest
from unittest.mock import patch

from arm_control.calibration import load_calibration
from arm_control.mock_driver import MockDriver
from arm_control.motion import ArmMotion, command_age
from arm_control.pca9685_driver import HardwareError, PwmTiming

CALIBRATION = Path(__file__).resolve().parents[1] / "config" / "arm_calibration.yaml"
BASE = "base_joint"
WRIST = "wrist_roll_joint"


class MotionTests(unittest.TestCase):
    def setUp(self):
        timing = PwmTiming(50, 25_000_000)
        self.joints = load_calibration(CALIBRATION, timing)
        self.driver = MockDriver(timing)
        self.motion = self.make_motion()

    def make_motion(self, *, mock=True):
        return ArmMotion(self.joints, self.driver, mock=mock, frequency_hz=10, timeout_sec=0.5)

    def test_start_disabled_and_never_automatically_drives(self):
        with self.assertRaisesRegex(ValueError, "disabled"):
            self.motion.command([BASE], [0.2], 0)
        self.motion.tick(0)
        self.motion.enable(True)
        self.motion.tick(0.1)
        self.assertEqual(self.driver.enabled_channels, set())
        self.assertEqual(self.motion.targets, {})

    def test_reference_requires_disabled_verified_real_joint_and_first_pulse_uses_it(self):
        self.joints[BASE] = replace(self.joints[BASE], verified=True)
        motion = self.make_motion(mock=False)
        self.assertEqual(motion.positions, {})
        with self.assertRaisesRegex(ValueError, "reference"):
            motion.enable(True)
        with self.assertRaisesRegex(ValueError, "unverified"):
            motion.reference([BASE, WRIST], [0.1, 0.0])
        self.assertEqual(motion.positions, {})
        motion.reference([BASE], [0.1])
        motion.enable(True)
        with self.assertRaisesRegex(ValueError, "unverified"):
            motion.command([WRIST], [0.1], 0)
        motion.command([BASE], [0.2], 0)
        motion.tick(0.1)
        self.assertAlmostEqual(self.driver.last_pulse_us[0], 1530)
        motion.tick(0.2)
        self.assertAlmostEqual(motion.positions[BASE], 0.125)
        motion.enable(False)
        with self.assertRaisesRegex(ValueError, "release PWM"):
            motion.reference([BASE], [0.0])
        self.assertEqual(self.driver.enabled_channels, {0})
        motion.release_outputs()
        self.assertEqual(self.driver.enabled_channels, set())
        self.assertEqual(motion.positions, {})

    def test_freshness_rejects_stale_future_zero_and_pre_boundary_stamps(self):
        now = 3_000_000_000
        cutoff = 2_000_000_000
        for stamp in (0, cutoff, now + 1, now - 500_000_000):
            with self.subTest(stamp=stamp), self.assertRaises(ValueError):
                command_age(stamp, now, cutoff, 0.5)
        self.assertAlmostEqual(command_age(now - 100_000_000, now, cutoff, 0.5), 0.1)

    def test_named_partial_commands_map_to_configured_channels(self):
        self.motion.enable(True)
        self.motion.command([WRIST, BASE], [0.1, -0.1], 0)
        self.motion.tick(0.1)
        self.motion.tick(0.2)
        self.assertEqual(self.driver.enabled_channels, {0, 4})
        self.assertLess(self.motion.positions[BASE], 0)
        self.assertGreater(self.motion.positions[WRIST], 0)
        self.motion.command([BASE], [-0.1], 0.2)
        wrist = self.motion.positions[WRIST]
        self.motion.tick(0.3)
        self.assertEqual(self.motion.positions[WRIST], wrist)

    def test_multi_joint_rejection_is_atomic_and_does_not_refresh_timeout(self):
        self.motion.enable(True)
        self.motion.command([BASE], [0.1], 0)
        invalid = (
            ([BASE, WRIST], [0.2]), ([BASE, BASE], [0.2, 0.2]),
            ([BASE, "unknown"], [0.2, 0.2]), ([BASE, WRIST], [0.2, 1.0]),
            ([BASE, WRIST], [0.2, float("nan")]), ([BASE], [float("inf")]), ([], []),
        )
        for names, positions in invalid:
            with self.subTest(names=names, positions=positions), self.assertRaises(ValueError):
                self.motion.command(names, positions, 0.3)
            self.assertEqual(self.motion.targets, {BASE: 0.1})
            self.assertEqual(self.motion.deadline, 0.5)

    def test_motion_rate_limited_even_after_delayed_tick(self):
        self.motion.enable(True)
        self.motion.command([BASE], [0.05], 0)
        self.motion.tick(0)
        self.motion.tick(0.3)
        self.assertAlmostEqual(self.motion.positions[BASE], 0.025)
        self.motion.tick(0.4)
        self.assertAlmostEqual(self.motion.positions[BASE], 0.05)
        self.assertEqual(self.motion.targets, {})

    def test_watchdog_cancels_motion_without_releasing_outputs(self):
        self.motion.enable(True)
        self.motion.command([BASE], [0.4], 0, age=0.1)
        self.motion.tick(0.1)
        self.motion.tick(0.2)
        self.assertFalse(self.motion.expire(0.39))
        self.assertTrue(self.motion.expire(0.4))
        self.assertFalse(self.motion.expire(0.5))
        self.assertEqual(self.motion.state, "stopped")
        position = self.motion.positions[BASE]
        self.motion.tick(0.5)
        self.assertEqual(self.motion.positions[BASE], position)
        self.assertEqual(self.driver.enabled_channels, {0})
        with self.assertRaisesRegex(ValueError, "explicitly enable"):
            self.motion.command([BASE], [0.05], 0.51)
        self.motion.enable(True)
        self.motion.command([BASE], [0.05], 0.51)
        self.motion.tick(0.6)
        self.assertEqual(self.motion.state, "enabled")
        self.assertGreater(self.motion.positions[BASE], position)

    def test_stop_requires_explicit_reenable_and_tick_enforces_watchdog(self):
        self.motion.enable(True)
        self.motion.command([BASE], [0.4], 0)
        self.motion.tick(0)
        self.motion.tick(0.5)
        self.assertEqual(self.motion.state, "stopped")
        with self.assertRaisesRegex(ValueError, "explicitly enable"):
            self.motion.command([BASE], [0.1], 0.51)
        self.motion.enable(True)
        self.motion.command([BASE], [0.1], 0.52)
        self.motion.stop()
        with self.assertRaisesRegex(ValueError, "explicitly enable"):
            self.motion.command([BASE], [0.2], 0.53)

    def test_stop_and_disable_hold_until_deliberate_release(self):
        self.motion.enable(True)
        self.motion.command([BASE], [0.4], 0)
        self.motion.tick(0)
        self.motion.stop()
        self.motion.tick(0.1)
        self.assertEqual(self.motion.positions[BASE], 0)
        self.assertEqual(self.driver.enabled_channels, {0})
        with self.assertRaisesRegex(ValueError, "disable command"):
            self.motion.release_outputs()
        self.motion.enable(False)
        self.assertEqual(self.driver.enabled_channels, {0})
        self.motion.release_outputs()
        self.assertEqual(self.driver.enabled_channels, set())

    def test_home_requires_enabled_and_all_verified(self):
        self.motion.enable(True)
        with self.assertRaisesRegex(ValueError, "all six"):
            self.motion.home(0)
        self.joints[BASE] = replace(self.joints[BASE], verified=True)
        motion = self.make_motion(mock=False)
        motion.reference([BASE], [0.1])
        motion.enable(True)
        with self.assertRaisesRegex(ValueError, "all six"):
            motion.home(0)
        for name, joint in self.joints.items():
            self.joints[name] = replace(joint, verified=True)
        motion.enable(False)
        with self.assertRaisesRegex(ValueError, "disabled"):
            motion.home(0)
        motion.enable(True)
        with self.assertRaisesRegex(ValueError, "reference"):
            motion.home(0)
        motion.enable(False)
        motion.reference(list(self.joints), [joint.home_rad for joint in self.joints.values()])
        motion.enable(True)
        motion.home(0)
        motion.tick(0)
        self.assertEqual(self.driver.enabled_channels, set(range(6)))
        self.assertEqual(motion.positions, {name: joint.home_rad for name, joint in self.joints.items()})

    def test_failed_write_latches_fault_and_prevents_subsequent_writes(self):
        self.motion.enable(True)
        self.motion.command([BASE, WRIST], [0.4, 0.2], 0)
        with patch.object(self.driver, "set_pulse_us", side_effect=HardwareError("write")) as write:
            with self.assertRaises(HardwareError):
                self.motion.tick(0)
            self.motion.tick(0.1)
        self.assertEqual(write.call_count, 1)
        self.assertEqual(self.motion.state, "faulted")
        self.assertEqual(self.motion.positions, {})
        self.assertEqual(self.motion.targets, {})
        with self.assertRaisesRegex(ValueError, "faulted"):
            self.motion.enable(True)
        with self.assertRaisesRegex(ValueError, "faulted"):
            self.motion.command([BASE], [0.1], 0.2)

    def test_failed_pwm_release_latches_fault(self):
        with patch.object(self.driver, "disable_all", side_effect=HardwareError("release")):
            with self.assertRaises(HardwareError):
                self.motion.release_outputs()
        self.assertEqual(self.motion.state, "faulted")
        self.assertEqual(self.motion.positions, {})
