"""Persist commissioning evidence and prepare a matched ROS configuration pair."""

from dataclasses import asdict, replace
import json
import math
import os
from pathlib import Path
import tempfile

import yaml

from .lifecycle import validate_config

CALIBRATION = "arm_calibration.yaml"
LIFECYCLE = "arm_lifecycle.json"
CONFIG_FILES = (CALIBRATION, LIFECYCLE)
PENDING = "manual-pending.json"
DEFAULT_PULSE_US = 1500
COMMISSIONING_BOUNDS_US = (1000, 2000)


def commissioning_bounds(joint):
    low, high = COMMISSIONING_BOUNDS_US
    if joint.verified:
        return max(low, joint.min_pulse_us), min(high, joint.max_pulse_us)
    return low, high


def atomic_text(path, value):
    path = Path(path)
    with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent,
                                     prefix=f".{path.name}.", delete=False) as stream:
        temporary = Path(stream.name)
        try:
            stream.write(value)
            stream.flush()
            os.fsync(stream.fileno())
            stream.close()
            os.replace(temporary, path)
            directory = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(directory)
            finally:
                os.close(directory)
        finally:
            temporary.unlink(missing_ok=True)


def atomic_json(path, value):
    atomic_text(path, json.dumps(value, indent=2, allow_nan=False) + "\n")


def measured_joint(joint, evidence, park, timing):
    """Use the measured endpoints as the linear fit, with an observed sign check."""
    required = {"reference", "minimum", "maximum", "direction", "angles", "velocity", "acceleration"}
    if not required <= evidence.keys():
        raise ValueError(f"{joint.name}: record reference, endpoints, endpoint angles, direction and rates")
    low, reference, high = (evidence[key] for key in ("minimum", "reference", "maximum"))
    minimum, maximum = commissioning_bounds(joint)
    if not minimum <= low < reference < high <= maximum or not low < park < high:
        raise ValueError(f"{joint.name}: reference and PARK must be strictly inside the measured endpoints")
    low_count, high_count = timing.count_bounds(low, high)
    if low_count >= high_count:
        raise ValueError(f"{joint.name}: measured endpoints must span distinct PWM counts")
    angles = evidence["angles"]
    try:
        a, b = (angles[format(pulse, ".17g")] for pulse in (low, high))
    except KeyError as exc:
        raise ValueError(f"{joint.name}: measure the Unity angle at each saved endpoint") from exc
    slope = (b - a) / (high - low)
    if not math.isfinite(slope) or slope == 0 or math.copysign(1, slope) != evidence["direction"]:
        raise ValueError(f"{joint.name}: endpoint angles disagree with the observed direction")
    zero = a + (reference - low) * slope
    home = a + (park - low) * slope
    # Round the angular endpoints toward the interior so floating-point
    # inversion cannot produce a command outside the measured pulse bounds.
    guard = 1e-9
    angle_min, angle_max = sorted((a + guard * slope, b - guard * slope))
    if not min(a, b) < angle_min < home < angle_max < max(a, b):
        raise ValueError(f"{joint.name}: insufficient angular resolution or PARK margin")
    fitted = replace(joint, min_pulse_us=low, max_pulse_us=high, reference_pulse_us=reference,
                     pulse_us_per_rad=abs(1 / slope), zero_offset_rad=zero, inverted=slope < 0,
                     min_angle_rad=angle_min, max_angle_rad=angle_max, home_rad=home,
                     max_velocity_rad_s=evidence["velocity"], verified=True)
    acceleration = evidence["acceleration"]
    if not math.isfinite(acceleration) or acceleration <= 0:
        raise ValueError(f"{joint.name}: acceleration must be positive and finite")
    return fitted, acceleration


def commissioned_config(joints, lifecycle, evidence, timing):
    park_pulses = evidence.get("park")
    if not isinstance(park_pulses, list) or len(park_pulses) != len(joints):
        raise ValueError("Record the supported cradle with P")
    fitted = {}
    accelerations = []
    for name, park in zip(joints, park_pulses):
        fitted[name], acceleration = measured_joint(joints[name], evidence["joints"][name], park, timing)
        accelerations.append(acceleration)
    cradle = [joint.home_rad for joint in fitted.values()]
    config = dict(lifecycle, simulation_only=False, physically_verified=True,
                  hardware_commissioned=True, activation_validated=True,
                  profiles=dict(PARK=cradle, HOME=cradle, TEST=cradle),
                  max_velocity_rad_s=[joint.max_velocity_rad_s for joint in fitted.values()],
                  max_acceleration_rad_s2=accelerations,
                  notes="Operator-validated supported cradle. HOME and TEST are stationary at PARK.")
    validate_config(config, fitted)
    return {
        CALIBRATION: yaml.safe_dump({"joints": [asdict(joint) for joint in fitted.values()]}, sort_keys=False),
        LIFECYCLE: json.dumps(config, indent=2, allow_nan=False) + "\n",
    }
