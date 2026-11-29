import json
import math
from pathlib import Path
import unittest

from prepare_arm_cad import COORDINATES, ROOT, StepAssembly, multiply, transpose, vector


class ArmCadTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.metadata = json.loads((ROOT / "TwinSight_dev_v1_unity/Assets/RoboticArmCAD/assembly.json").read_text())
        cls.assembly = StepAssembly((ROOT / "documentation/cad/Complete_Robotic_Arm_Assembly.step").read_text())

    def test_separate_mesh_inventory_and_scale(self):
        parts = {part["name"]: part for part in self.metadata["parts"]}
        self.assertEqual(len(parts), 11)
        self.assertEqual(parts["Base_Plate"]["dimensionsMm"], [120, 120, 5])
        self.assertEqual(parts["Upper_Arm_Link"]["dimensionsMm"][0], 144)
        self.assertEqual(sum(part["triangles"] for part in parts.values()), 14476)

    def test_all_parts_assigned_once_to_expected_groups(self):
        groups = self.metadata["groups"]
        self.assertEqual(len(groups), 8)
        assigned = [part["name"] for group in groups for part in group["parts"]]
        self.assertEqual(len(assigned), len(set(assigned)))
        self.assertEqual(set(assigned), {part["name"] for part in self.metadata["parts"]})
        self.assertEqual([p["name"] for p in groups[2]["parts"]], ["Upper_Arm_Link"])

    def test_step_cm_and_stl_mm_are_not_conflated(self):
        groups = {group["name"]: group for group in self.metadata["groups"]}
        self.assertEqual(groups["01 Base yaw"]["position"], {"x": 0, "y": 0.051, "z": 0})
        self.assertAlmostEqual(groups["02 Shoulder output"]["position"]["y"], 0.076)
        self.assertAlmostEqual(groups["02 Shoulder output"]["position"]["z"], 0.008)

    def test_coordinate_conversion_and_frame_rotations(self):
        self.assertEqual(vector(COORDINATES, [1, 2, 3]), [-2, 3, 1])
        for group in self.metadata["groups"]:
            rotation = group["sourceRotation"]
            identity = multiply(rotation, transpose(rotation))
            for i in range(3):
                for j in range(3):
                    self.assertAlmostEqual(identity[i][j], int(i == j), places=12)
            self.assertAlmostEqual(sum(v * v for v in group["rotation"].values()), 1, places=12)

    def test_tool_point_and_mount_remain_unverified(self):
        self.assertFalse(self.metadata["mountVerified"])
        self.assertFalse(self.metadata["toolPointVerified"])
        self.assertFalse(self.metadata["servoCalibrationVerified"])
        self.assertTrue(all(math.isfinite(v) for v in self.metadata["toolCandidateWorld"].values()))

    def test_nonidentity_leaf_placement_is_preserved(self):
        group = self.metadata["groups"][5]
        housing = next(part for part in group["parts"] if part["name"] == "Gripper_Housing")
        self.assertEqual(housing["sourcePositionCm"], [1.6, 1.804, 4.4])
        self.assertNotEqual(housing["rotation"], {"x": 0, "y": 0, "z": 0, "w": 1})

    def test_obj_winding_and_bounds_match_source(self):
        part = next(p for p in self.metadata["parts"] if p["name"] == "Base_Plate")
        lines = (ROOT / "TwinSight_dev_v1_unity" / part["meshAsset"]).read_text().splitlines()
        first_face = next(line for line in lines if line.startswith("f "))
        self.assertEqual(first_face, "f 1//1 3//1 2//1")
        vertices = [[float(v) for v in line[2:].split()] for line in lines if line.startswith("v ")]
        dimensions = [max(p[i] for p in vertices) - min(p[i] for p in vertices) for i in range(3)]
        for actual, expected in zip(dimensions, [0.12, 0.005, 0.12]):
            self.assertAlmostEqual(actual, expected, places=8)


if __name__ == "__main__":
    unittest.main()
