"""Load joint limits and convert angles to servo pulses."""

from dataclasses import dataclass, fields
import math

import yaml

from .pca9685_driver import check_channel

JOINT_NAMES = (
    "base_joint", "shoulder_joint", "elbow_joint",
    "wrist_pitch_joint", "wrist_roll_joint", "gripper_joint",
)


@dataclass(frozen=True)
class JointCalibration:
    name: str
    channel: int
    servo_model: str
    min_pulse_us: float
    max_pulse_us: float
    reference_pulse_us: float
    pulse_us_per_rad: float
    zero_offset_rad: float
    inverted: bool
    min_angle_rad: float
    max_angle_rad: float
    home_rad: float
    max_velocity_rad_s: float
    verified: bool

    def __post_init__(self):
        if self.name not in JOINT_NAMES:
            raise ValueError(f"unknown joint name {self.name!r}")
        check_channel(self.channel)
        if not isinstance(self.servo_model, str) or not self.servo_model.strip():
            raise ValueError("servo_model must be nonempty")
        for name in ("inverted", "verified"):
            if type(getattr(self, name)) is not bool:
                raise ValueError(f"{name} must be a boolean")
        for field in fields(self):
            if field.type is float:
                value = getattr(self, field.name)
                if type(value) not in (float, int) or not math.isfinite(value):
                    raise ValueError(f"{field.name} must be a finite number")
        if not 0 < self.min_pulse_us < self.reference_pulse_us < self.max_pulse_us:
            raise ValueError("reference pulse must be inside positive, ordered electrical limits")
        if self.min_angle_rad >= self.max_angle_rad:
            raise ValueError("mechanical limits must be ordered")
        if self.pulse_us_per_rad <= 0 or self.max_velocity_rad_s <= 0:
            raise ValueError("pulse scale and maximum velocity must be positive")
        self.pulse_for_angle(self.home_rad)
        self.pulse_for_angle(self.min_angle_rad)
        self.pulse_for_angle(self.max_angle_rad)

    def pulse_for_angle(self, angle):
        if not math.isfinite(angle) or not self.min_angle_rad <= angle <= self.max_angle_rad:
            raise ValueError(f"{self.name}: angle must be finite and within mechanical limits")
        direction = -1 if self.inverted else 1
        pulse = self.reference_pulse_us + direction * self.pulse_us_per_rad * (
            angle - self.zero_offset_rad
        )
        if not self.min_pulse_us <= pulse <= self.max_pulse_us:
            raise ValueError(f"{self.name}: angle maps outside electrical limits")
        return pulse


    def angle_for_pulse(self, pulse):
        bounds = sorted((self.pulse_for_angle(self.min_angle_rad),
                         self.pulse_for_angle(self.max_angle_rad)))
        if not math.isfinite(pulse) or not bounds[0] <= pulse <= bounds[1]:
            raise ValueError(f"{self.name}: pulse is outside the calibrated mechanical interval")
        direction = -1 if self.inverted else 1
        angle = self.zero_offset_rad + direction * (pulse - self.reference_pulse_us) / self.pulse_us_per_rad
        return min(self.max_angle_rad, max(self.min_angle_rad, angle))


class CalibrationLoader(yaml.SafeLoader):
    """Catch repeated keys instead of silently keeping the last value."""

    def construct_mapping(self, node, deep=False):
        mapping = super().construct_mapping(node, deep=deep)
        if len(mapping) != len(node.value):
            raise ValueError("duplicate YAML mapping key")
        return mapping


def load_calibration(path, timing):
    with open(path, encoding="utf-8") as stream:
        try:
            document = yaml.load(stream, Loader=CalibrationLoader)
        except yaml.YAMLError as exc:
            raise ValueError(f"invalid calibration YAML: {exc}") from exc
    if (not isinstance(document, dict) or set(document) != {"joints"}
            or not isinstance(document["joints"], list)):
        raise ValueError("calibration must contain a joints list")

    joints = {}
    channels = set()
    for entry in document["joints"]:
        try:
            joint = JointCalibration(**entry)
            timing.count_bounds(joint.min_pulse_us, joint.max_pulse_us)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f"invalid joint calibration {entry!r}: {exc}") from exc
        if joint.name in joints:
            raise ValueError(f"duplicate joint name {joint.name}")
        if joint.channel in channels:
            raise ValueError(f"duplicate PCA9685 channel {joint.channel}")
        joints[joint.name] = joint
        channels.add(joint.channel)
    if set(joints) != set(JOINT_NAMES):
        raise ValueError("calibration must contain the six named arm joints")
    return {name: joints[name] for name in JOINT_NAMES}
