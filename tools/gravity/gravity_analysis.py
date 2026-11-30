"""Offline static gravity study for the supplied arm. Standard library only.

This estimates load, not active torque control or certified actuator adequacy.
CAD-rest radians are not calibrated physical servo angles.
"""
from __future__ import annotations

import argparse
import copy
import csv
import json
import math
from pathlib import Path
import struct
import zipfile

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_MODEL = Path(__file__).with_name("arm_load_model.json")
DEFAULT_LIFECYCLE_CONFIG = ROOT / "turbopi_ros2/ros2_ws/src/arm_control/config/arm_lifecycle.simulation.json"
STANDARD_GRAVITY = 9.80665
KGFCM_TO_NM = STANDARD_GRAVITY * 0.01
JOINT_NAMES = ("base_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint", "wrist_roll_joint", "gripper_joint")


def add(a, b): return [a[i] + b[i] for i in range(3)]
def sub(a, b): return [a[i] - b[i] for i in range(3)]
def scale(a, value): return [v * value for v in a]
def dot(a, b): return sum(x * y for x, y in zip(a, b))
def cross(a, b): return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]
def transpose(a): return [list(row) for row in zip(*a)]
def matvec(a, b): return [dot(row, b) for row in a]
def matmul(a, b): return [[dot(row, col) for col in zip(*b)] for row in a]
def identity(): return [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]
def rotz(angle):
    c, s = math.cos(angle), math.sin(angle)
    return [[c, -s, 0.], [s, c, 0.], [0., 0., 1.]]


def finite(value): return type(value) in (int, float) and math.isfinite(value)
def vector3(value): return isinstance(value, list) and len(value) == 3 and all(finite(v) for v in value)


def validate_model(model):
    if model.get("schema_version") != 1 or model.get("units") != {
        "length": "m", "mass": "kg", "angle": "rad", "torque": "N m", "voltage": "V"
    }:
        raise ValueError("Expected schema 1 with explicit SI units")
    if not vector3(model.get("gravity_m_s2")) or dot(model["gravity_m_s2"], model["gravity_m_s2"]) <= 0:
        raise ValueError("gravity_m_s2 must be a finite nonzero vector")
    if not finite(model.get("design_margin")) or model["design_margin"] < 1:
        raise ValueError("design_margin must be finite and at least one")
    joints = model.get("joints", [])
    if [joint.get("name") for joint in joints] != list(JOINT_NAMES):
        raise ValueError("Expected the six ordered ROS arm joint names")
    for joint in joints:
        for field in ("warning_budget_nm", "continuous_torque_nm"):
            value = joint.get(field)
            if value is not None and (not finite(value) or value <= 0):
                raise ValueError(f"{field} must be null or positive finite N m")
        if not finite(joint.get("gear_ratio")) or joint["gear_ratio"] <= 0:
            raise ValueError("gear_ratio must be positive")
        if not finite(joint.get("transmission_efficiency")) or not 0 < joint["transmission_efficiency"] <= 1:
            raise ValueError("transmission_efficiency must be in (0,1]")
        if joint.get("continuous_torque_verified") and (joint.get("continuous_torque_nm") is None or not joint.get("continuous_torque_source")):
            raise ValueError("Verified continuous capacity needs a value and a source")
        if not finite(joint.get("minimum_rad")) or not finite(joint.get("maximum_rad")) or joint["minimum_rad"] >= joint["maximum_rad"]:
            raise ValueError("Joint limits must be finite and ordered")
    groups = model.get("groups", [])
    for index, group in enumerate(groups):
        parent = group.get("parent")
        if type(parent) is not int or not -1 <= parent < index:
            raise ValueError("Groups must be parent-ordered with parent -1 or an earlier group")
        if not vector3(group.get("rest_position_m")) or len(group.get("rest_rotation", [])) != 9 or not all(finite(v) for v in group["rest_rotation"]):
            raise ValueError("Invalid group rest transform")
        matrix = [group["rest_rotation"][i:i+3] for i in (0, 3, 6)]
        product = matmul(matrix, transpose(matrix))
        if max(abs(product[i][j] - (1 if i == j else 0)) for i in range(3) for j in range(3)) > 1e-5 or dot(matrix[0], cross(matrix[1], matrix[2])) < .99999:
            raise ValueError("Group rotation must be right-handed and orthonormal")
        q_index = group.get("joint_index")
        if type(q_index) is not int or not -1 <= q_index < 6 or not finite(group.get("coupling_ratio")):
            raise ValueError("Invalid group joint/coupling")
    for body in model.get("bodies", []):
        mass = body.get("mass_kg")
        if mass is not None and (not finite(mass) or mass < 0):
            raise ValueError("Mass must be null or finite and nonnegative")
        if type(body.get("group")) is not int or not 0 <= body["group"] < len(groups) or not vector3(body.get("com_local_m")):
            raise ValueError("Invalid body group or centre of mass")
        if body.get("mass_verified") and (mass is None or not body.get("mass_source")):
            raise ValueError("Verified mass needs a value and source")
    payload = model.get("payload", {})
    if type(payload.get("group")) is not int or not 0 <= payload["group"] < len(groups) or not vector3(payload.get("com_local_m")):
        raise ValueError("Invalid payload frame")
    return model


def load_model(path=DEFAULT_MODEL):
    return validate_model(json.loads(Path(path).read_text(encoding="utf-8-sig")))


def frames(model, angles):
    if len(angles) != 6 or not all(finite(v) for v in angles):
        raise ValueError("Expected six finite CAD-rest joint angles in radians")
    result = []
    for group in model["groups"]:
        local_r = [group["rest_rotation"][i:i+3] for i in (0, 3, 6)]
        local_p = group["rest_position_m"]
        parent_r, parent_p = result[group["parent"]][0:2] if group["parent"] >= 0 else (identity(), [0., 0., 0.])
        axis_rotation = matmul(parent_r, local_r)
        origin = add(parent_p, matvec(parent_r, local_p))
        q = 0 if group["joint_index"] < 0 else angles[group["joint_index"]] * group["coupling_ratio"]
        result.append((matmul(axis_rotation, rotz(q)), origin, matvec(axis_rotation, [0., 0., 1.])))
    return result


def ancestors(model, group):
    while group >= 0:
        yield group
        group = model["groups"][group]["parent"]


def evaluate(model, angles_rad, payload_kg=None, mass_scale=1., voltage_v=None):
    validate_model(model)
    if not finite(mass_scale) or mass_scale <= 0:
        raise ValueError("mass_scale must be finite and positive")
    payload_mass = model["payload"].get("mass_kg", 0.) if payload_kg is None else payload_kg
    if not finite(payload_mass) or payload_mass < 0:
        raise ValueError("payload_kg must be finite and nonnegative")
    voltage = model.get("servo_supply_voltage_v") if voltage_v is None else voltage_v
    if voltage is not None and (not finite(voltage) or voltage <= 0):
        raise ValueError("voltage must be null or positive finite V")
    transforms = frames(model, angles_rad)
    known = [0.] * 6
    complete = [True] * 6
    verified = [bool(model.get("geometry_verified"))] * 6
    missing, warnings = [], []
    outside = [j["name"] for i, j in enumerate(model["joints"]) if not j["minimum_rad"] <= angles_rad[i] <= j["maximum_rad"]]
    if outside:
        warnings.append("Outside provisional command limits: " + ", ".join(outside) + "; analysis only, never a motion command")
    bodies = copy.deepcopy(model["bodies"])
    bodies.append({"name": "payload", "group": model["payload"]["group"], "mass_kg": payload_mass,
                   "mass_verified": model["payload"].get("mass_verified", False) and payload_kg is None,
                   "com_verified": model["payload"].get("com_verified", False), "com_local_m": model["payload"]["com_local_m"]})
    weighted_com, total_mass = [0., 0., 0.], 0.
    for body in bodies:
        group = body["group"]
        affected = [(index, model["groups"][index]["joint_index"]) for index in ancestors(model, group) if model["groups"][index]["joint_index"] >= 0]
        mass = body.get("mass_kg")
        if mass is None:
            if affected: missing.append(body["name"] + ": mass unknown")
            for _, joint in affected: complete[joint] = False; verified[joint] = False
            continue
        factor = mass_scale if body.get("kind") == "printed_link" else 1.
        mass *= factor
        r, p, _ = transforms[group]
        com = add(p, matvec(r, body["com_local_m"]))
        weighted_com = add(weighted_com, scale(com, mass)); total_mass += mass
        force = scale(model["gravity_m_s2"], mass)
        for index, joint in affected:
            axis = transforms[index][2]
            moment = cross(sub(com, transforms[index][1]), force)
            known[joint] += dot(axis, moment) * model["groups"][index]["coupling_ratio"]
            if mass > 0 and not (body.get("mass_verified") and body.get("com_verified")):
                verified[joint] = False
    torques = [known[i] if complete[i] else None for i in range(6)]
    design_load = [None if value is None else abs(value) * model["design_margin"] for value in torques]
    capacities, remaining, ratios, stall_reference, overload = [], [], [], [], []
    voltage_compatible = True
    for i, joint in enumerate(model["joints"]):
        spec = model["servo_specs"].get(joint["servo_model"], {})
        bounds = spec.get("voltage_range_v")
        if voltage is None:
            verified[i] = False
        elif bounds is not None and not bounds[0] <= voltage <= bounds[1]:
            voltage_compatible = False; verified[i] = False
            warnings.append(f"{joint['name']}: {voltage:g} V outside documented {joint['servo_model']} range {bounds}; owned variant still unverified")
        if not joint.get("transmission_verified"): verified[i] = False
        capacity = joint.get("continuous_torque_nm")
        if not joint.get("continuous_torque_verified") or voltage is None or joint.get("continuous_torque_voltage_v") != voltage:
            capacity = None; verified[i] = False
        ratio_eff = joint["gear_ratio"] * joint["transmission_efficiency"]
        capacity = capacity * ratio_eff if capacity is not None else None
        capacities.append(capacity)
        remaining.append(None if capacity is None or design_load[i] is None else capacity - design_load[i])
        warning_budget = joint.get("warning_budget_nm")
        ratio = None if warning_budget is None or design_load[i] is None else design_load[i] / (warning_budget * ratio_eff)
        ratios.append(ratio)
        if ratio is not None and ratio > 1:
            overload.append(joint["name"])
            warnings.append(joint["name"] + ": exceeds SIMULATION warning budget; this is not a continuous servo rating")
        stall = next((point["torque_kgf_cm"] * KGFCM_TO_NM for point in spec.get("stall_points", []) if point["voltage_v"] == voltage), None)
        stall_reference.append(stall)
    all_verified = all(complete) and all(verified) and voltage_compatible and not model.get("simulation_only", True)
    if all_verified:
        status = "within_supplied_continuous_budget" if all(value >= 0 for value in remaining) else "exceeds_supplied_continuous_budget"
    else:
        status = "unverified"
    if missing: warnings.append("Actual arm torque cannot be determined until the missing moving masses are provided")
    warnings.append("Advertised stall torque is not a safe continuous holding rating; no active torque control is implemented")
    warnings.append("Gripper contact/friction/clamping capacity and payload sharing are not evaluated")
    return {"status": status, "simulation_only": model.get("simulation_only", True), "angles_rad": list(angles_rad),
            "payload_kg": payload_mass, "printed_mass_scale": mass_scale, "servo_supply_voltage_v": voltage,
            "joint_names": list(JOINT_NAMES), "joint_torques_nm": torques,
            "joint_torques_kgf_cm": [None if v is None else v / KGFCM_TO_NM for v in torques],
            "holding_torques_nm": [None if v is None else -v for v in torques],
            "known_mass_torque_nm": known, "design_margin": model["design_margin"], "design_load_nm": design_load,
            "configured_continuous_capacity_nm": capacities, "remaining_continuous_capacity_nm": remaining,
            "stall_torque_reference_nm_not_continuous": stall_reference, "provisional_warning_ratio": ratios,
            "potential_warning_budget_exceedances": overload, "missing_data": missing, "warnings": warnings,
            "known_mass_com_m": scale(weighted_com, 1 / total_mass) if total_mass > 0 else None,
            "known_mass_kg": total_mass, "voltage_compatible_with_available_specs": voltage_compatible,
            "commandable": False, "position_basis": "CAD exported rest + configured radians; physical mapping unverified"}


def solid_mesh_properties(data):
    count = struct.unpack_from("<I", data, 80)[0]
    if len(data) != 84 + count * 50: raise ValueError("Expected complete binary STL")
    volume, weighted = 0., [0., 0., 0.]
    edges = {}
    for i in range(count):
        points = [list(struct.unpack_from("<fff", data, 84 + 50*i + 12 + 12*j)) for j in range(3)]
        points = [scale(p, .001) for p in points]
        dv = dot(points[0], cross(points[1], points[2])) / 6
        volume += dv
        weighted = add(weighted, scale(add(add(points[0], points[1]), points[2]), dv / 4))
        for a, b in zip(points, points[1:] + points[:1]):
            edge = tuple(sorted((tuple(a), tuple(b)))); edges[edge] = edges.get(edge, 0) + 1
    closed = all(value == 2 for value in edges.values()) and abs(volume) > 1e-12
    return {"solid_volume_m3": abs(volume), "solid_com_local_m": scale(weighted, 1 / volume) if closed else None,
            "closed_edge_check": closed, "boundary_or_nonmanifold_edges": sum(value != 2 for value in edges.values()),
            "note": "Solid STL volume/centroid only; not printed infill mass or verified physical COM"}


def prepare_model():
    # Import the existing placement-only STEP reader, avoiding another CAD package.
    import importlib.util
    spec = importlib.util.spec_from_file_location("arm_cad_reader", ROOT / "tools/cad/prepare_arm_cad.py")
    cad = importlib.util.module_from_spec(spec); spec.loader.exec_module(cad)
    manifest = json.loads((ROOT / "TwinSight_dev_v1_unity/Assets/RoboticArmCAD/assembly.json").read_text())
    source = manifest["groups"]
    groups = []
    parents = [-1, 0, 1, 2, 3, 4, 5, 5]
    for index, item in enumerate(source):
        parent = parents[index]
        r, p = item["sourceRotation"], scale(item["sourcePositionCm"], .01)
        if parent >= 0:
            pr = source[parent]["sourceRotation"]; pp = scale(source[parent]["sourcePositionCm"], .01)
            local_r, local_p = matmul(transpose(pr), r), matvec(transpose(pr), sub(p, pp))
        else: local_r, local_p = r, p
        groups.append({"name": item["name"], "parent": parent, "joint_index": index-1 if 1 <= index <= 6 else 5 if index == 7 else -1,
                       "coupling_ratio": -1. if index == 7 else 1., "rest_position_m": local_p,
                       "rest_rotation": [v for row in local_r for v in row], "frame_source": "STEP assembly placement; physical axis/zero unverified"})
    bodies = []
    with zipfile.ZipFile(ROOT / "documentation/cad/TwinSight_RoboticArm_Print_Parts.zip") as archive:
        for index, group in enumerate(source):
            for part in group["parts"]:
                member = next(n for n in archive.namelist() if Path(n).stem == part["name"] and n.endswith(".stl"))
                properties = solid_mesh_properties(archive.read(member))
                if properties["solid_com_local_m"] is None: raise ValueError("Cannot derive a solid centroid for " + part["name"])
                com = add(scale(part["sourcePositionCm"], .01), matvec(part["sourceRotation"], properties["solid_com_local_m"]))
                bodies.append({"name": part["name"], "kind": "printed_link", "group": index, "mass_kg": None,
                               "mass_verified": False, "mass_source": "unknown; measure printed part including intended fasteners",
                               "com_local_m": com, "com_verified": False, "com_source": "uniform solid STL centroid proxy", **properties})
    occurrences = cad.StepAssembly((ROOT / "documentation/cad/Complete_Robotic_Arm_Assembly.step").read_text()).occurrences()
    servo_groups = [(0, "REF J1 DS3218", "DS3218"), (1, "REF J2 DS3235", "DS3235"), (2, "REF J3 DS3218", "DS3218"),
                    (3, "REF J4 MG996R", "MG996R"), (4, "REF J5 MG996R", "MG996R"), (5, "REF J6 MG996R", "MG996R")]
    for group, name, model_name in servo_groups:
        occurrence = next(v for v in occurrences if v["parent"] == source[group]["child"] and v["name"] == name)
        bodies.append({"name": name, "kind": "servo", "servo_model": model_name, "group": group, "mass_kg": None,
                       "mass_verified": False, "mass_source": "unknown actual unit mass", "com_local_m": scale(occurrence["sourcePositionCm"], .01),
                       "com_verified": False, "com_source": "STEP reference origin proxy, not a measured servo COM"})
    # Fasteners, wiring and other distal accessories need explicit mass entries too.
    bodies.append({"name": "unallocated moving hardware and wiring", "kind": "accessories", "group": 5, "mass_kg": None,
                   "mass_verified": False, "mass_source": "unknown; allocate measured accessories to their actual groups",
                   "com_local_m": [0., 0., 0.], "com_verified": False, "com_source": "unknown; placeholder frame origin"})
    low = [-.5, -.35, -.4, -.35, -.5, -.15]; high = [.5, .35, .4, .35, .5, .3]
    model_names = [v[2] for v in servo_groups]
    joints = [{"name": name, "servo_model": model_names[i], "minimum_rad": low[i], "maximum_rad": high[i],
               "limits_source": "existing arm_calibration.yaml examples; not measured", "warning_budget_nm": None,
               "warning_budget_source": "not configured; never inferred from stall torque", "continuous_torque_nm": None,
               "continuous_torque_voltage_v": None, "continuous_torque_verified": False, "continuous_torque_source": None,
               "gear_ratio": 1., "transmission_efficiency": 1., "transmission_verified": False,
               "transmission_source": "direct-drive ideal assumption; actual gearing/losses unverified"} for i, name in enumerate(JOINT_NAMES)]
    tcp_unity = manifest["toolCandidateWorld"]
    tcp_source = [tcp_unity["z"], -tcp_unity["x"], tcp_unity["y"]]
    payload_local = matvec(transpose(source[5]["sourceRotation"]), sub(tcp_source, scale(source[5]["sourcePositionCm"], .01)))
    result = {"schema_version": 1, "model_id": "TwinSightRoboticArm-CAD-v1", "simulation_only": False,
              "geometry_verified": False, "units": {"length": "m", "mass": "kg", "angle": "rad", "torque": "N m", "voltage": "V"},
              "coordinates": "right-handed source CAD XYZ, local +Z joint axes; q=0 is exported CAD rest, not physical zero",
              "gravity_m_s2": [0., 0., -STANDARD_GRAVITY], "design_margin": 2., "design_margin_source": "configurable study assumption, not a safety standard",
              "servo_supply_voltage_v": None, "groups": groups, "bodies": bodies, "joints": joints,
              "payload": {"mass_kg": 0., "mass_verified": False, "mass_source": "study assumes no payload unless overridden",
                          "group": 5, "com_local_m": payload_local, "com_verified": False, "com_source": "unverified CAD finger-tip midpoint"},
              "servo_specs": {
                  "DS3218": {"voltage_range_v": [4.8, 6.8], "manufacturer_nominal_mass_kg": .060,
                             "stall_points": [{"voltage_v": 5., "torque_kgf_cm": 18.}, {"voltage_v": 6.8, "torque_kgf_cm": 21.5}],
                             "source": "https://www.dsservo.com/d_file/DS3218%20datasheet.pdf", "status": "manufacturer specification; actual owned variant unverified", "continuous_torque_nm": None},
                  "DS3235": {"voltage_range_v": None, "manufacturer_nominal_mass_kg": None, "stall_points": [],
                             "source": None, "status": "manufacturer datasheet and owned variant unverified", "continuous_torque_nm": None},
                  "MG996R": {"voltage_range_v": [4.8, 6.6], "manufacturer_nominal_mass_kg": .055,
                             "stall_points": [{"voltage_v": 4.8, "torque_kgf_cm": 9.4}, {"voltage_v": 6., "torque_kgf_cm": 11.}],
                             "source": "https://towerpro.com.tw/product/mg996R/", "status": "TowerPro manufacturer specification; actual unit authenticity/variant unverified", "continuous_torque_nm": None}},
              "scenarios": [
                  {"name": "CAD_REST", "angles_rad": [0.]*6, "basis": "exported assembly configuration"},
                  {"name": "PARK_SIMULATION", "angles_rad": [0.]*6, "basis": "simulation example only; no support/cradle contact confirmed"},
                  {"name": "HOME_SIMULATION", "angles_rad": [0., .25, .25, .1, 0., 0.], "basis": "illustrative compact study pose; not a physical home command"},
                  {"name": "TEST_SIMULATION", "angles_rad": [0., .1, -.1, 0., 0., 0.], "basis": "illustrative study pose only"},
                  {"name": "COMPACT_UPRIGHT_ENVELOPE", "angles_rad": [0., math.radians(35), math.radians(60), 0., 0., 0.], "basis": "geometry-derived upper/forearm vertical envelope; outside provisional command limits"},
                  {"name": "EXTENDED_HORIZONTAL_ENVELOPE", "angles_rad": [0., math.radians(-55), math.radians(60), 0., 0., 0.], "basis": "geometry-derived upper/forearm horizontal envelope; outside provisional command limits"}],
              "provenance": {"cad_source_sha256": manifest["sourceSha256"], "printed_mass_warning": "STEP assigns density 7850 to parts; not accepted as actual PETG print density/mass. Infill percentage is not total material fraction.",
                             "payload_warning": "Payload acts at roll-frame TCP for upstream load; gripper clamp/contact capacity not modeled", "continuous_rating_warning": "No verified continuous ratings available for any supplied servo"}}
    validate_model(result)
    return lifecycle_profiles(result, DEFAULT_LIFECYCLE_CONFIG)


def demo_model(default):
    result = copy.deepcopy(default); result["simulation_only"] = True
    result["model_id"] += "-ASSUMED-DEMO"
    for body in result["bodies"]:
        if body["kind"] == "printed_link":
            body["mass_kg"] = body["solid_volume_m3"] * 1270 * .45
            body["mass_source"] = "DEMO: assumed PETG-like 1270 kg/m3 times 0.45 effective solid fraction; not slicer/measured mass"
        elif body["kind"] == "servo":
            nominal = result["servo_specs"][body["servo_model"]].get("manufacturer_nominal_mass_kg")
            body["mass_kg"] = .070 if nominal is None else nominal
            body["mass_source"] = "DEMO: nominal manufacturer mass, or explicit 70 g DS3235 assumption; actual units unmeasured"
        else:
            body["mass_kg"] = .020
            body["mass_source"] = "DEMO: assumed aggregate 20 g hardware/wiring at wrist; allocation not measured"
    for joint, budget in zip(result["joints"], [.25, .6, .4, .15, .15, .1]):
        joint["warning_budget_nm"] = budget
        joint["warning_budget_source"] = "DEMO ONLY arbitrary simulation warning threshold; not a continuous servo rating or a recommended hardware limit"
    result["servo_supply_voltage_v"] = 6.
    return result


def export_runtime(model, path):
    """JsonUtility-friendly derivative; unknown numbers use explicit known flags."""
    data = copy.deepcopy(model)
    for body in data["bodies"]:
        body["mass_known"] = body["mass_kg"] is not None
        if body["mass_kg"] is None: body["mass_kg"] = 0.
    for joint in data["joints"]:
        joint["warning_budget_known"] = joint["warning_budget_nm"] is not None
        if joint["warning_budget_nm"] is None: joint["warning_budget_nm"] = 0.
    Path(path).write_text(json.dumps(data, indent=2) + "\n")


def lifecycle_profiles(model, config_path):
    """Read PARK/HOME/TEST from the controller's canonical editable config."""
    config_path = Path(config_path)
    config = json.loads(config_path.read_text(encoding="utf-8-sig"))
    if config.get("units") != "rad" or config.get("joint_names") != list(JOINT_NAMES):
        raise ValueError("Lifecycle configuration joint names/units do not match the gravity model")
    if config.get("model_id") != model["model_id"].removesuffix("-ASSUMED-DEMO"):
        raise ValueError("Lifecycle configuration robot model does not match the gravity model")
    scenarios = [row for row in model["scenarios"] if row["name"] not in {"PARK", "HOME", "TEST", "PARK_SIMULATION", "HOME_SIMULATION", "TEST_SIMULATION"}]
    for name in ("PARK", "HOME", "TEST"):
        values = config.get("profiles", {}).get(name)
        if not isinstance(values, list) or len(values) != 6 or not all(finite(value) for value in values):
            raise ValueError("Lifecycle named profile must contain six finite radians: " + name)
        scenarios.append({"name": name, "angles_rad": values,
                          "basis": "canonical lifecycle profile; simulation_only=" + str(config.get("simulation_only", True)).lower() + "; no physical support/contact inferred"})
    result = copy.deepcopy(model); result["scenarios"] = scenarios
    result["provenance"]["lifecycle_profiles"] = str(config_path.relative_to(ROOT)) if config_path.is_relative_to(ROOT) else config_path.name
    return result


def studies(model, payloads=(0., .1, .25), mass_scales=(.75, 1., 1.25)):
    rows = []
    for scenario in model["scenarios"]:
        for payload in payloads:
            for factor in mass_scales:
                value = evaluate(model, scenario["angles_rad"], payload, factor)
                value["scenario"] = scenario["name"]; value["scenario_basis"] = scenario["basis"]
                rows.append(value)
    return rows


def write_reports(rows, directory):
    directory = Path(directory); directory.mkdir(parents=True, exist_ok=True)
    (directory / "gravity_results.json").write_text(json.dumps(rows, indent=2, allow_nan=False) + "\n")
    with (directory / "gravity_results.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["scenario", "payload_kg", "printed_mass_scale", "status", "joint", "static_gravity_Nm", "static_gravity_kgfcm", "design_load_Nm", "continuous_remaining_Nm", "provisional_warning_ratio"])
        for row in rows:
            for i, joint in enumerate(JOINT_NAMES):
                writer.writerow([row["scenario"], row["payload_kg"], row["printed_mass_scale"], row["status"], joint, row["joint_torques_nm"][i], row["joint_torques_kgf_cm"][i], row["design_load_nm"][i], row["remaining_continuous_capacity_nm"][i], row["provisional_warning_ratio"][i]])
    lines = ["# Static gravity study", "", "Every row is an offline analysis configuration, never a robot motion command. Advertised stall torque is not continuous holding capacity. Missing masses remain unknown. Demo warning budgets are arbitrary simulation thresholds.", "", "| Configuration | Payload kg | Print mass scale | Shoulder N m | Elbow N m | Shoulder kgf cm | Verdict |", "|---|---:|---:|---:|---:|---:|---|"]
    fmt = lambda v: "unknown" if v is None else f"{v:.4f}"
    for row in rows:
        lines.append(f"| {row['scenario']} | {row['payload_kg']:g} | {row['printed_mass_scale']:g} | {fmt(row['joint_torques_nm'][1])} | {fmt(row['joint_torques_nm'][2])} | {fmt(row['joint_torques_kgf_cm'][1])} | {row['status']} |")
    lines += ["", "Signs follow CAD positive joint axes; required static holding torque is the opposite sign. Dynamics, friction, temperature, duty cycle, print anisotropy and servo supply drop are not modeled. Gripper pinch/retention and TurboPi stability remain unverified.", "", "Default model missing data:"]
    for item in sorted({item for row in rows for item in row["missing_data"]}): lines.append("- " + item)
    (directory / "gravity_report.md").write_text("\n".join(lines) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=DEFAULT_MODEL)
    parser.add_argument("--prepare-model", action="store_true")
    parser.add_argument("--demo", action="store_true", help="Use explicit fictional masses/warning budgets; never establishes hardware adequacy")
    parser.add_argument("--output", type=Path, default=ROOT / "tools/gravity/results")
    parser.add_argument("--payloads", default="0,0.1,0.25")
    parser.add_argument("--mass-scales", default="0.75,1,1.25")
    parser.add_argument("--lifecycle-config", type=Path, default=DEFAULT_LIFECYCLE_CONFIG)
    args = parser.parse_args()
    if args.prepare_model:
        model = prepare_model(); DEFAULT_MODEL.write_text(json.dumps(model, indent=2) + "\n")
        demo = demo_model(model); DEFAULT_MODEL.with_name("demo_load_model.json").write_text(json.dumps(demo, indent=2) + "\n")
        export_runtime(model, ROOT / "TwinSight_dev_v1_unity/Assets/Teleoperation/Gravity/arm_load_model.runtime.json")
        export_runtime(demo, ROOT / "TwinSight_dev_v1_unity/Assets/Teleoperation/Gravity/demo_load_model.runtime.json")
    model = load_model(args.model)
    if args.demo: model = demo_model(model)
    model = lifecycle_profiles(model, args.lifecycle_config)
    rows = studies(model, [float(v) for v in args.payloads.split(",")], [float(v) for v in args.mass_scales.split(",")])
    write_reports(rows, args.output)
    print(f"Wrote {len(rows)} static analysis cases to {args.output}; verdicts: {sorted({row['status'] for row in rows})}")


if __name__ == "__main__": main()
