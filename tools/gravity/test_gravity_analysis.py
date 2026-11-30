import copy
import json
import math
from pathlib import Path
import re
import struct
import unittest
from unittest.mock import patch

import gravity_analysis as ga


def analytic_model():
    result = {
        "schema_version": 1, "model_id": "analytic-test", "simulation_only": True, "geometry_verified": True,
        "units": {"length": "m", "mass": "kg", "angle": "rad", "torque": "N m", "voltage": "V"},
        "gravity_m_s2": [0., -ga.STANDARD_GRAVITY, 0.], "design_margin": 2., "servo_supply_voltage_v": 6.,
        "groups": [
            {"name": "fixed", "parent": -1, "joint_index": -1, "coupling_ratio": 1., "rest_position_m": [0., 0., 0.], "rest_rotation": [1., 0., 0., 0., 1., 0., 0., 0., 1.]},
            {"name": "joint", "parent": 0, "joint_index": 0, "coupling_ratio": 1., "rest_position_m": [0., 0., 0.], "rest_rotation": [1., 0., 0., 0., 1., 0., 0., 0., 1.]}],
        "bodies": [{"name": "one kilogram", "kind": "printed_link", "group": 1, "mass_kg": 1., "mass_verified": True,
                    "mass_source": "synthetic analytic fixture", "com_verified": True, "com_local_m": [1., 0., 0.]}],
        "payload": {"group": 1, "mass_kg": 0., "mass_verified": True, "com_verified": True, "com_local_m": [2., 0., 0.]},
        "joints": [{"name": name, "servo_model": "MG996R", "minimum_rad": -4., "maximum_rad": 4.,
                    "warning_budget_nm": None, "continuous_torque_nm": None, "continuous_torque_verified": False,
                    "continuous_torque_voltage_v": None, "continuous_torque_source": None,
                    "gear_ratio": 1., "transmission_efficiency": 1., "transmission_verified": True} for name in ga.JOINT_NAMES],
        "servo_specs": {"MG996R": {"voltage_range_v": [4.8, 6.6], "stall_points": [{"voltage_v": 6., "torque_kgf_cm": 11.}]}},
        "scenarios": [], "provenance": {}
    }
    return result


class GravityTests(unittest.TestCase):
    def setUp(self): self.model = analytic_model(); self.zero = [0.] * 6

    def test_single_mass_mgL(self):
        self.model["bodies"][0].update(mass_kg=2., com_local_m=[.5, 0., 0.])
        row = ga.evaluate(self.model, self.zero)
        self.assertAlmostEqual(row["joint_torques_nm"][0], -ga.STANDARD_GRAVITY)
        self.assertAlmostEqual(row["holding_torques_nm"][0], ga.STANDARD_GRAVITY)

    def test_vertical_yaw_has_zero_gravity_torque(self):
        self.model["gravity_m_s2"] = [0., 0., -ga.STANDARD_GRAVITY]
        self.assertAlmostEqual(ga.evaluate(self.model, self.zero)["joint_torques_nm"][0], 0.)

    def test_downstream_mass_affects_all_ancestor_joints(self):
        group = copy.deepcopy(self.model["groups"][1]); group.update(name="second", parent=1, joint_index=1, rest_position_m=[1., 0., 0.])
        self.model["groups"].append(group); self.model["bodies"][0]["group"] = 2
        row = ga.evaluate(self.model, self.zero)
        self.assertAlmostEqual(row["joint_torques_nm"][0], -2 * ga.STANDARD_GRAVITY)
        self.assertAlmostEqual(row["joint_torques_nm"][1], -ga.STANDARD_GRAVITY)

    def test_rotated_axis_and_gravity_vector(self):
        self.model["gravity_m_s2"] = [0., 0., -ga.STANDARD_GRAVITY]
        self.model["groups"][1]["rest_rotation"] = [1., 0., 0., 0., 0., -1., 0., 1., 0.]
        self.assertAlmostEqual(ga.evaluate(self.model, self.zero)["joint_torques_nm"][0], -ga.STANDARD_GRAVITY)

    def test_pose_rotation_changes_lever_arm(self):
        q = list(self.zero); q[0] = math.pi / 2
        self.assertAlmostEqual(ga.evaluate(self.model, q)["joint_torques_nm"][0], 0., places=8)

    def test_follower_coupling_uses_generalized_coordinate_sign(self):
        self.model["groups"][1]["joint_index"] = 5
        follower = copy.deepcopy(self.model["groups"][1]); follower["coupling_ratio"] = -1.
        self.model["groups"].append(follower)
        body = copy.deepcopy(self.model["bodies"][0]); body["group"] = 2; self.model["bodies"].append(body)
        self.assertAlmostEqual(ga.evaluate(self.model, self.zero)["joint_torques_nm"][5], 0.)

    def test_kgfcm_conversion(self):
        self.assertAlmostEqual(10 * ga.KGFCM_TO_NM, .980665)
        row = ga.evaluate(self.model, self.zero)
        self.assertAlmostEqual(row["joint_torques_kgf_cm"][0], -100.)

    def test_margin_and_remaining_capacity(self):
        joint = self.model["joints"][0]
        joint.update(continuous_torque_nm=30., continuous_torque_verified=True,
                     continuous_torque_voltage_v=6., continuous_torque_source="synthetic analytic fixture")
        row = ga.evaluate(self.model, self.zero)
        self.assertAlmostEqual(row["design_load_nm"][0], 2 * ga.STANDARD_GRAVITY)
        self.assertAlmostEqual(row["remaining_continuous_capacity_nm"][0], 30 - 2 * ga.STANDARD_GRAVITY)
        self.assertEqual(row["status"], "unverified", "Synthetic demo is never physical adequacy")

    def test_payload_sensitivity(self):
        unloaded = ga.evaluate(self.model, self.zero, payload_kg=0.)
        loaded = ga.evaluate(self.model, self.zero, payload_kg=.25)
        self.assertAlmostEqual(loaded["joint_torques_nm"][0] - unloaded["joint_torques_nm"][0], -.5 * ga.STANDARD_GRAVITY)

    def test_mass_scaling_only_changes_printed_links(self):
        servo = copy.deepcopy(self.model["bodies"][0]); servo.update(name="servo", kind="servo", mass_kg=.2, com_local_m=[.5, 0., 0.])
        self.model["bodies"].append(servo)
        a = ga.evaluate(self.model, self.zero, mass_scale=1)
        b = ga.evaluate(self.model, self.zero, mass_scale=2)
        self.assertAlmostEqual(a["joint_torques_nm"][0], -1.1 * ga.STANDARD_GRAVITY)
        self.assertAlmostEqual(b["joint_torques_nm"][0] - a["joint_torques_nm"][0], -ga.STANDARD_GRAVITY)

    def test_missing_mass_not_reported_as_zero_load(self):
        self.model["bodies"][0].update(mass_kg=None, mass_verified=False)
        row = ga.evaluate(self.model, self.zero)
        self.assertIsNone(row["joint_torques_nm"][0]); self.assertEqual(row["status"], "unverified")
        self.assertTrue(row["missing_data"])

    def test_stall_spec_does_not_create_continuous_capacity(self):
        row = ga.evaluate(self.model, self.zero)
        self.assertAlmostEqual(row["stall_torque_reference_nm_not_continuous"][0], 11 * ga.KGFCM_TO_NM)
        self.assertIsNone(row["configured_continuous_capacity_nm"][0]); self.assertEqual(row["status"], "unverified")

    def test_incompatible_voltage_warns_and_prevents_capacity_conclusion(self):
        row = ga.evaluate(self.model, self.zero, voltage_v=7.4)
        self.assertFalse(row["voltage_compatible_with_available_specs"])
        self.assertTrue(any("outside documented" in warning for warning in row["warnings"]))
        self.assertEqual(row["status"], "unverified")

    def test_unknown_voltage_or_other_spec_voltage_is_not_reused(self):
        joint = self.model["joints"][0]
        joint.update(continuous_torque_nm=10., continuous_torque_verified=True,
                     continuous_torque_voltage_v=5., continuous_torque_source="synthetic")
        self.assertIsNone(ga.evaluate(self.model, self.zero)["configured_continuous_capacity_nm"][0])
        self.model["servo_supply_voltage_v"] = None
        self.assertIsNone(ga.evaluate(self.model, self.zero)["stall_torque_reference_nm_not_continuous"][0])

    def test_provisional_warning_budget_is_explicit(self):
        self.model["joints"][0]["warning_budget_nm"] = 1
        row = ga.evaluate(self.model, self.zero)
        self.assertAlmostEqual(row["provisional_warning_ratio"][0], 2 * ga.STANDARD_GRAVITY)
        self.assertIn("base_joint", row["potential_warning_budget_exceedances"])
        self.assertEqual(row["status"], "unverified")

    def test_invalid_inputs_and_units_fail(self):
        for angles, payload in [([0]*5, 0), ([float("nan")]*6, 0), ([0]*6, -1)]:
            with self.assertRaises(ValueError): ga.evaluate(self.model, angles, payload)
        self.model["units"]["mass"] = "g"
        with self.assertRaises(ValueError): ga.validate_model(self.model)

    def test_invalid_hierarchy_rotation_and_duplicate_names_fail(self):
        for mutation in (lambda m: m["groups"][1].update(parent=1),
                         lambda m: m["groups"][1].update(rest_rotation=[-1., 0., 0., 0., 1., 0., 0., 0., 1.]),
                         lambda m: m["joints"][1].update(name="base_joint")):
            model = analytic_model(); mutation(model)
            with self.assertRaises(ValueError): ga.validate_model(model)

    def test_default_actual_masses_remain_unknown(self):
        model = ga.load_model()
        self.assertTrue(all(body["mass_kg"] is None for body in model["bodies"]))
        self.assertTrue(all(joint["continuous_torque_nm"] is None for joint in model["joints"]))
        self.assertEqual(ga.evaluate(model, self.zero)["status"], "unverified")

    def test_servo_assignment_matches_existing_yaml(self):
        yaml = (ga.ROOT / "turbopi_ros2/ros2_ws/src/arm_control/config/arm_calibration.yaml").read_text()
        names = re.findall(r"servo_model:\s*(\w+)", yaml)
        self.assertEqual(names, [joint["servo_model"] for joint in ga.load_model()["joints"]])

    def test_cad_centimetre_frames_reconstruct_without_unity_reflection(self):
        model = ga.load_model(); transformed = ga.frames(model, self.zero)
        manifest = json.loads((ga.ROOT / "TwinSight_dev_v1_unity/Assets/RoboticArmCAD/assembly.json").read_text())
        for index, group in enumerate(manifest["groups"]):
            for axis in range(3):
                self.assertAlmostEqual(transformed[index][1][axis], group["sourcePositionCm"][axis] * .01)
            for row in range(3):
                for col in range(3): self.assertAlmostEqual(transformed[index][0][row][col], group["sourceRotation"][row][col])

    def test_canonical_lifecycle_named_profiles_are_reused(self):
        model = ga.load_model(); config = json.loads(ga.DEFAULT_LIFECYCLE_CONFIG.read_text())
        by_name = {row["name"]: row for row in ga.lifecycle_profiles(model, ga.DEFAULT_LIFECYCLE_CONFIG)["scenarios"]}
        for name in ("PARK", "HOME", "TEST"): self.assertEqual(by_name[name]["angles_rad"], config["profiles"][name])
        config["units"] = "deg"
        with patch.object(Path, "read_text", return_value=json.dumps(config)), self.assertRaises(ValueError):
            ga.lifecycle_profiles(model, ga.DEFAULT_LIFECYCLE_CONFIG)

    def test_stl_solid_volume_centroid_and_open_mesh_rejection(self):
        points = [(0., 0., 0.), (1000., 0., 0.), (0., 1000., 0.), (0., 0., 1000.)]
        faces = [(0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3)]
        def encode(faces):
            return bytes(80) + struct.pack("<I", len(faces)) + b"".join(struct.pack("<12fH", 0., 0., 0., *(value for vertex in face for value in points[vertex]), 0) for face in faces)
        result = ga.solid_mesh_properties(encode(faces))
        self.assertTrue(result["closed_edge_check"]); self.assertAlmostEqual(result["solid_volume_m3"], 1/6)
        for value in result["solid_com_local_m"]: self.assertAlmostEqual(value, .25)
        self.assertIsNone(ga.solid_mesh_properties(encode(faces[:-1]))["solid_com_local_m"])

    def test_runtime_export_retains_unknown_flags(self):
        with patch.object(Path, "write_text") as write:
            ga.export_runtime(ga.load_model(), "unused.json")
        runtime = json.loads(write.call_args.args[0])
        self.assertTrue(all(not body["mass_known"] and body["mass_kg"] == 0 for body in runtime["bodies"]))
        self.assertTrue(all(not joint["warning_budget_known"] for joint in runtime["joints"]))


if __name__ == "__main__": unittest.main()
