from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import yaml

from arm_control.calibration import JOINT_NAMES, load_calibration
from arm_control.lifecycle import load_lifecycle_config
from arm_control.manual import Session
from arm_control.manual_calibration import CONFIG_FILES, commissioned_config, commissioning_bounds
from arm_control.pca9685_driver import PwmTiming

CALIBRATION = Path(__file__).resolve().parents[1] / "config" / "arm_calibration.yaml"
LIFECYCLE = CALIBRATION.with_name("arm_lifecycle.simulation.json")


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        self.timing = PwmTiming(50, 25_000_000)
        self.joints = load_calibration(CALIBRATION, self.timing)

    def load_document(self, text):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "calibration.yaml"
            path.write_text(text, encoding="utf-8")
            return load_calibration(path, self.timing)

    def test_shipped_calibration_loads_with_intended_channels(self):
        self.assertEqual(tuple(self.joints), JOINT_NAMES)
        self.assertEqual([joint.channel for joint in self.joints.values()], list(range(6)))
        self.assertTrue(all(not joint.verified for joint in self.joints.values()))

    def test_commissioned_pair_round_trips_through_ros_loaders(self):
        lifecycle = load_lifecycle_config(LIFECYCLE, self.joints)
        evidence = {
            "park": [1510] * 6,
            "joints": {
                name: dict(reference=1500, minimum=1000, maximum=2000,
                           direction=(-1) ** i, velocity=0.12, acceleration=0.23,
                           angles={"1000": 0.18, "2000": 0.18 + 0.13 * (-1) ** i})
                for i, name in enumerate(self.joints)
            },
        }
        pair = commissioned_config(self.joints, lifecycle, evidence, self.timing)
        with TemporaryDirectory() as directory:
            calibration_path, lifecycle_path = [Path(directory) / name for name in CONFIG_FILES]
            for path in (calibration_path, lifecycle_path):
                path.write_text(pair[path.name])
            joints = load_calibration(calibration_path, self.timing)
            config = load_lifecycle_config(lifecycle_path, joints)
        self.assertFalse(config["simulation_only"])
        self.assertTrue(config["activation_validated"])
        self.assertEqual(config["profiles"]["PARK"], config["profiles"]["HOME"])
        for i, (joint, angle) in enumerate(zip(joints.values(), config["profiles"]["PARK"])):
            self.assertTrue(joint.verified)
            self.assertEqual(joint.inverted, bool(i % 2))
            self.assertAlmostEqual(joint.pulse_for_angle(angle), 1510)
        self.assertFalse(any(joint.verified for joint in self.joints.values()))

        evidence["joints"]["base_joint"]["direction"] = -1
        with self.assertRaisesRegex(ValueError, "disagree with the observed direction"):
            commissioned_config(self.joints, lifecycle, evidence, self.timing)

    def test_manual_session_uses_full_default_range_without_widening_verified_limits(self):
        with TemporaryDirectory() as directory:
            calibration_path, lifecycle_path = [Path(directory) / name for name in CONFIG_FILES]
            calibration_path.write_bytes(CALIBRATION.read_bytes())
            lifecycle_path.write_bytes(LIFECYCLE.read_bytes())
            session = Session(Path(directory), ownership=None)

        self.assertEqual(session.start, [1500] * 6)
        self.assertEqual(session.limits, [(1000, 2000)] * 6)
        sample = self.joints["base_joint"]
        verified = replace(sample, verified=True)
        self.assertEqual(commissioning_bounds(verified), (sample.min_pulse_us, sample.max_pulse_us))

    def test_duplicate_channel_is_rejected(self):
        document = yaml.safe_load(CALIBRATION.read_text())
        document["joints"][1]["channel"] = document["joints"][0]["channel"]
        with self.assertRaisesRegex(ValueError, "duplicate PCA9685 channel"):
            self.load_document(yaml.safe_dump(document))

    def test_duplicate_joint_is_rejected(self):
        document = yaml.safe_load(CALIBRATION.read_text())
        document["joints"][1]["name"] = document["joints"][0]["name"]
        with self.assertRaisesRegex(ValueError, "duplicate joint name"):
            self.load_document(yaml.safe_dump(document))

    def test_duplicate_yaml_key_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "duplicate YAML"):
            self.load_document("joints: []\njoints: []\n")

    def test_invalid_calibration_is_rejected(self):
        cases = (
            {"channel": 16}, {"channel": True}, {"min_pulse_us": 1700},
            {"reference_pulse_us": float("nan")}, {"max_angle_rad": -0.6},
            {"home_rad": 0.6}, {"inverted": "false"}, {"verified": 1},
            {"max_velocity_rad_s": 0}, {"max_velocity_rad_s": float("inf")},
            {"pulse_us_per_rad": -1}, {"pulse_us_per_rad": 1000}, {"zero_offset_rad": 4},
        )
        for change in cases:
            with self.subTest(change=change), self.assertRaises(ValueError):
                document = yaml.safe_load(CALIBRATION.read_text())
                document["joints"][0].update(change)
                self.load_document(yaml.safe_dump(document))

    def test_reference_offset_and_direction(self):
        joint = replace(self.joints["base_joint"], zero_offset_rad=0.1)
        self.assertAlmostEqual(joint.pulse_for_angle(0.1), 1500)
        self.assertAlmostEqual(joint.pulse_for_angle(0.3), 1560)
        self.assertAlmostEqual(joint.angle_for_pulse(1560), 0.3)
        inverted = replace(joint, inverted=True)
        self.assertAlmostEqual(inverted.pulse_for_angle(0.3), 1440)
        self.assertAlmostEqual(inverted.angle_for_pulse(1440), 0.3)
        with self.assertRaises(ValueError):
            inverted.angle_for_pulse(1700)
