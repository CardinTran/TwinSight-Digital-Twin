"""Prepare the supplied TwinSight AP214 assembly + local STL parts, without a CAD kernel.

This intentionally reads assembly placements, not BREP geometry or mechanical joints.
The original source files remain in documentation/cad. OBJ meshes use Unity metres.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import shutil
import struct
import zipfile


ROOT = Path(__file__).resolve().parents[2]
DESTINATION = ROOT / "TwinSight_dev_v1_unity/Assets/RoboticArmCAD"
COORDINATES = ((0, -1, 0), (0, 0, 1), (1, 0, 0))


def transpose(matrix):
    return list(map(list, zip(*matrix)))


def multiply(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def vector(matrix, value):
    return [sum(row[i] * value[i] for i in range(3)) for row in matrix]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def normalize(value):
    length = math.sqrt(sum(v * v for v in value))
    if length <= 0:
        raise ValueError("Invalid zero CAD direction")
    return [v / length for v in value]


def quaternion(matrix):
    # Stable matrix-to-XYZW quaternion, including near-180-degree rest transforms.
    m = matrix
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0:
        s = math.sqrt(trace + 1) * 2
        return [(m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s,
                (m[1][0] - m[0][1]) / s, 0.25 * s]
    i = max(range(3), key=lambda axis: m[axis][axis])
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1 + m[i][i] - m[j][j] - m[k][k]) * 2
    q = [0.0, 0.0, 0.0, 0.0]
    q[i], q[j], q[k], q[3] = 0.25 * s, (m[j][i] + m[i][j]) / s, (m[k][i] + m[i][k]) / s, (m[k][j] - m[j][k]) / s
    return q


def unity_frame(rotation, position_cm):
    r = multiply(multiply(COORDINATES, rotation), transpose(COORDINATES))
    p = [v * 0.01 for v in vector(COORDINATES, position_cm)]
    return {"position": dict(zip("xyz", p)), "rotation": dict(zip("xyzw", quaternion(r)))}


class StepAssembly:
    def __init__(self, text):
        self.entities = dict(re.findall(r"#(\d+)\s*=\s*(.*?);", text, re.S))
        # This reader is deliberately scoped to this export, whose geometry contexts use cm.
        contexts = [s for s in self.entities.values() if "GLOBAL_UNIT_ASSIGNED_CONTEXT" in s]
        unit_ids = {re.search(r"GLOBAL_UNIT_ASSIGNED_CONTEXT\(\(#(\d+)", s)[1] for s in contexts}
        if not unit_ids or any("SI_UNIT(.CENTI.,.METRE.)" not in self.entities[n] for n in unit_ids):
            raise ValueError("Unexpected STEP geometry units; this conversion requires centimetres")

    @staticmethod
    def refs(value):
        return re.findall(r"#(\d+)", value)

    def triple(self, entity):
        return [float(v) for v in re.search(r",\(([^()]*)\)\)$", self.entities[entity])[1].split(",")]

    def placement(self, entity):
        point, z_direction, x_direction = self.refs(self.entities[entity])
        z, x = normalize(self.triple(z_direction)), normalize(self.triple(x_direction))
        y = normalize(cross(z, x))
        x = normalize(cross(y, z))
        return transpose([x, y, z]), self.triple(point)

    def occurrences(self):
        result = []
        for entity in self.entities.values():
            if not entity.startswith("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION"):
                continue
            relation_id, occurrence_shape_id = self.refs(entity)
            relation = self.entities[relation_id]
            transform_id = re.search(r"REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION\(#(\d+)\)", relation)[1]
            source, target = self.refs(self.entities[transform_id])
            source_r, source_p = self.placement(source)
            target_r, target_p = self.placement(target)
            rotation = multiply(target_r, transpose(source_r))
            offset = vector(rotation, source_p)
            position = [target_p[i] - offset[i] for i in range(3)]
            occurrence_id = self.refs(self.entities[occurrence_shape_id])[-1]
            occurrence = self.entities[occurrence_id]
            name = re.findall(r"'([^']*)'", occurrence)[0].removesuffix(":1")
            parent, child = self.refs(occurrence)
            result.append({"name": name, "parent": parent, "child": child,
                           "sourceRotation": rotation, "sourcePositionCm": position,
                           **unity_frame(rotation, position)})
        return result


def convert_stl(data, destination):
    triangle_count = struct.unpack_from("<I", data, 80)[0]
    if len(data) != 84 + triangle_count * 50:
        raise ValueError("Expected a complete binary STL")
    source_points = []
    output = ["# Derived from supplied STL; metres; CAD XYZ -> Unity -Y,Z,X."]
    for i in range(triangle_count):
        source_normal = struct.unpack_from("<fff", data, 84 + i * 50)
        normal = vector(COORDINATES, source_normal)
        for j in range(3):
            point = struct.unpack_from("<fff", data, 84 + i * 50 + 12 + j * 12)
            source_points.append(point)
            converted = [v * 0.001 for v in vector(COORDINATES, point)]
            output.append("v " + " ".join(f"{v:.9g}" for v in converted))
        output.append("vn " + " ".join(f"{v:.9g}" for v in normal))
    # S is a reflection. Reverse triangle winding while transforming normals as vectors.
    for i in range(triangle_count):
        a, b, c, normal = i * 3 + 1, i * 3 + 2, i * 3 + 3, i + 1
        output.append(f"f {a}//{normal} {c}//{normal} {b}//{normal}")
    destination.write_text("\n".join(output) + "\n", encoding="ascii")
    minimum = [min(p[i] for p in source_points) for i in range(3)]
    maximum = [max(p[i] for p in source_points) for i in range(3)]
    return {"name": destination.stem, "meshAsset": "Assets/RoboticArmCAD/Meshes/" + destination.name,
            "triangles": triangle_count, "sourceMinMm": minimum, "sourceMaxMm": maximum,
            "dimensionsMm": [maximum[i] - minimum[i] for i in range(3)]}


def prepare(zip_path, step_path):
    source_folder = ROOT / "documentation/cad"
    source_folder.mkdir(parents=True, exist_ok=True)
    for source, name in [(zip_path, "TwinSight_RoboticArm_Print_Parts.zip"), (step_path, "Complete_Robotic_Arm_Assembly.step")]:
        target = source_folder / name
        if source.resolve() != target.resolve():
            if target.exists() and target.read_bytes() != source.read_bytes():
                raise ValueError(f"Refusing to replace different source CAD: {target}")
            shutil.copy2(source, target)
    mesh_folder = DESTINATION / "Meshes"
    mesh_folder.mkdir(parents=True, exist_ok=True)
    parts = []
    with zipfile.ZipFile(zip_path) as archive:
        for name in archive.namelist():
            if name.endswith(".stl"):
                parts.append(convert_stl(archive.read(name), mesh_folder / (Path(name).stem + ".obj")))
        (source_folder / "PRINT_HANDOFF.md").write_bytes(archive.read("PRINT_HANDOFF.md"))
    assembly = StepAssembly(step_path.read_text())
    occurrences = assembly.occurrences()
    groups = [item for item in occurrences if re.match(r"^0[0-7] ", item["name"])]
    part_names = {part["name"] for part in parts}
    for group in groups:
        group["parts"] = [item for item in occurrences if item["parent"] == group["child"] and item["name"] in part_names]
        group["omittedReferenceParts"] = [item["name"] for item in occurrences if item["parent"] == group["child"] and item["name"] not in part_names]
    # CAD-derived candidate: midpoint between the two finger-tip centre lines in the exported pose.
    # It is a software reference, not a measured contact/tool point.
    jaw_tips = []
    for group in groups:
        if group["name"].startswith(("06 ", "07 ")):
            tip = vector(group["sourceRotation"], [6.5, 0, 0.25])
            jaw_tips.append([tip[i] + group["sourcePositionCm"][i] for i in range(3)])
    tool_cm = [sum(p[i] for p in jaw_tips) / 2 for i in range(3)]
    metadata = {"schemaVersion": 1, "sourceStepLengthUnit": "centimetres", "sourceStlLengthUnit": "millimetres",
                "unityLengthUnit": "metres", "coordinateConversion": "CAD XYZ -> Unity (-Y,Z,X); reflected winding reversed",
                "jointAxisLocal": {"x": 0, "y": -1, "z": 0},
                "servoCalibrationVerified": False, "mountVerified": False, "toolPointVerified": False,
                "sourceSha256": {"TwinSight_RoboticArm_Print_Parts.zip": hashlib.sha256(zip_path.read_bytes()).hexdigest(),
                                 "Complete_Robotic_Arm_Assembly.step": hashlib.sha256(step_path.read_bytes()).hexdigest()},
                "parts": parts, "groups": sorted(groups, key=lambda g: g["name"]),
                "toolCandidateWorld": dict(zip("xyz", [v * 0.01 for v in vector(COORDINATES, tool_cm)])),
                "toolCandidateBasis": "Midpoint of two CAD finger tips at local STL X=65mm, Y=0, Z=2.5mm; unverified"}
    (DESTINATION / "assembly.json").write_text(json.dumps(metadata, indent=2) + "\n")
    print(f"Prepared {len(parts)} meshes, {sum(p['triangles'] for p in parts)} triangles, {len(groups)} groups")
    return metadata


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("zip", type=Path)
    parser.add_argument("step", type=Path)
    args = parser.parse_args()
    prepare(args.zip, args.step)
