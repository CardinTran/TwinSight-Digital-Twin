"""Native PWM configuration for desktop control, independent of CAD and angles."""
from dataclasses import dataclass, replace
import hashlib
import json
import math
from pathlib import Path

from .calibration import JOINT_NAMES
from .lifecycle import validate_config
from .pca9685_driver import EXTCLK, MODE1

CRADLE_US = 1500
PULSE_BOUNDS = ((1000, 2000), (1000, 1500), (1500, 2000),
                (1500, 2000), (1000, 2000), (1000, 1500))
FLAGS = ('physically_verified', 'hardware_commissioned', 'activation_validated')
VR_PROFILES = {'current': (50, 100), 'moderate': (100, 200), 'responsive': (200, 400)}


def commissioning_fingerprint(data):
    # A return path has its own per-use approval. Editing it does not change
    # actuator commissioning, bounds or activation.
    record = {key: value for key, value in data.items()
              if key not in ('commissioning_sha256', 'return_path', 'cartesian', 'vr_motion', 'joint_electrical')}
    return hashlib.sha256(json.dumps(record, sort_keys=True, separators=(',', ':'),
                                     allow_nan=False).encode()).hexdigest()


def load_vr_profile(data, baseline, ranges=None):
    profile = data.get('vr_motion')
    if profile is None:
        return {'name': 'current', 'limits': baseline, 'approved': True}
    if not isinstance(profile, dict) or set(profile) - {'profile', 'joint_limits', 'review_sha256'}:
        raise ValueError('vr_motion requires profile, optional joint_limits and optional review_sha256')
    name = profile.get('profile', 'current')
    if not isinstance(name, str) or name not in VR_PROFILES:
        raise ValueError('Unknown VR motion profile')
    limits = profile.get('joint_limits', baseline if name == 'current' else [VR_PROFILES[name]]*6)
    if not isinstance(limits, list) or len(limits) != 6:
        raise ValueError('VR joint_limits must contain six [velocity, acceleration] pairs')
    for pair in limits:
        if (not isinstance(pair, (list, tuple)) or len(pair) != 2 or
                any(type(value) not in (int, float) or not 0 < value <= cap
                    for value, cap in zip(pair, (200, 400)))):
            raise ValueError('VR rates must be positive and no higher than 200 us/s and 400 us/s²')
    record = [commissioning_fingerprint(data), name, limits]
    affected_ranges = {str(ch): ranges[str(ch)] for ch, ((v, a), (bv, ba)) in enumerate(zip(limits, baseline))
                       if ranges and str(ch) in ranges and (v > bv or a > ba)}
    if affected_ranges:
        record.append(affected_ranges)
    digest = hashlib.sha256(json.dumps(record, sort_keys=True, separators=(',', ':')).encode()).hexdigest()
    faster = any(v > bv or a > ba for (v, a), (bv, ba) in zip(limits, baseline))
    return dict(name=name, limits=limits, approved=not faster or profile.get('review_sha256') == digest,
                review_sha256=digest)


@dataclass(frozen=True)
class PulseJoint:
    """Reuse the lifecycle interface with signed microseconds from a fixed 1500 us origin."""
    name: str
    channel: int
    servo_model: str
    min_pulse_us: float
    max_pulse_us: float
    max_velocity_rad_s: float  # Legacy interface name. Units here are µs/s.
    verified: bool
    reference_us: float = CRADLE_US
    coordinate_units = 'pwm_delta_us'

    @property
    def min_angle_rad(self):
        return self.min_pulse_us - CRADLE_US

    @property
    def max_angle_rad(self):
        return self.max_pulse_us - CRADLE_US

    def pulse_for_angle(self, displacement):
        return CRADLE_US + self._check_displacement(displacement)

    def angle_for_pulse(self, pulse):
        return self._check_displacement(pulse - CRADLE_US)

    def _check_displacement(self, displacement):
        if not math.isfinite(displacement) or not self.min_angle_rad <= displacement <= self.max_angle_rad:
            raise ValueError(f'{self.name}: pulse displacement outside configured limits')
        return displacement


def load_desktop_config(path, timing_defaults, timing, *, physical_ranges=True, mock_gripper=False):
    with open(path, encoding='utf-8') as stream:
        data = json.load(stream)
    if not isinstance(data, dict) or set(data) - {'commissioning_sha256', 'return_path', 'cartesian', 'vr_motion', 'joint_electrical'} != {'schema_version', 'joints', *FLAGS} or type(data['schema_version']) is not int or data['schema_version'] != 1:
        raise ValueError('desktop PWM configuration requires schema_version 1 and commissioning flags')
    if any(type(data[key]) is not bool for key in FLAGS):
        raise ValueError('desktop commissioning flags must be boolean')
    entries = data['joints']
    if not isinstance(entries, list) or len(entries) != 6:
        raise ValueError('desktop PWM requires exactly six joints')
    joints, acceleration = {}, []
    for channel, (entry, name, (low, high)) in enumerate(zip(entries, JOINT_NAMES, PULSE_BOUNDS)):
        if (not isinstance(entry, dict) or set(entry) !=
                {'name', 'channel', 'servo_model', 'min_us', 'max_us', 'max_us_s', 'max_us_s2', 'verified'}):
            raise ValueError(f'channel {channel}: invalid desktop joint fields')
        if entry['name'] != name or type(entry['channel']) is not int or entry['channel'] != channel:
            raise ValueError(f'channel {channel}: expected {name} in channel order')
        if type(entry['verified']) is not bool or not isinstance(entry['servo_model'], str) or not entry['servo_model'].strip():
            raise ValueError(f'{name}: invalid verification flag or servo model')
        minimum, maximum, speed, accel = (entry[key] for key in ('min_us', 'max_us', 'max_us_s', 'max_us_s2'))
        if any(type(value) not in (int, float) or not math.isfinite(value) for value in (minimum, maximum, speed, accel)):
            raise ValueError(f'{name}: pulse limits, speed and acceleration must be finite numbers')
        if not low <= minimum <= CRADLE_US <= maximum <= high or minimum >= maximum:
            raise ValueError(f'{name}: range must contain {CRADLE_US} us and remain within {low}–{high} us')
        if not 0 < speed <= 50 or not 0 < accel <= 100:
            raise ValueError(f'{name}: PWM rate must be within 50 us/s and 100 us/s²')
        timing.pulse_to_count(CRADLE_US, minimum, maximum)
        joints[name] = PulseJoint(name, channel, entry['servo_model'], minimum, maximum, speed, entry['verified'])
        acceleration.append(accel)
    with open(timing_defaults, encoding='utf-8') as stream:
        config = json.load(stream)
    config.update({key: data[key] for key in FLAGS})
    if any(data[key] for key in FLAGS) and data.get('commissioning_sha256') != commissioning_fingerprint(data):
        config.update({key: False for key in FLAGS})
    from .joint_ranges import load_joint_ranges
    ranges, joints = load_joint_ranges(
        Path(path).with_name('joint_ranges.json') if physical_ranges else None,
        data.get('joint_electrical', {}), entries, joints, timing,
        all(config[key] for key in FLAGS))
    if mock_gripper:
        gripper = JOINT_NAMES[5]
        joints[gripper] = replace(joints[gripper], min_pulse_us=CRADLE_US, max_pulse_us=2500, reference_us=2500)
    cradle = [joint.angle_for_pulse(joint.reference_us) for joint in joints.values()]
    config.update(units='pwm_delta_us', simulation_only=False,
                  profiles={name: list(cradle) for name in ('PARK', 'HOME', 'TEST')},
                  max_velocity_rad_s=[joint.max_velocity_rad_s for joint in joints.values()],
                  max_acceleration_rad_s2=acceleration)
    validate_config(config, joints)
    config['desktop_return_path'] = data.get('return_path')
    config['desktop_cartesian'] = data.get('cartesian')
    config['desktop_joint_ranges'] = ranges
    config['vr_profile'] = load_vr_profile(data, list(zip(config['max_velocity_rad_s'], acceleration)), ranges.saved)
    return joints, config


def probe_pca(bus=1, address=0x40, *, bus_factory=None):
    """Read MODE1 for diagnostics. Driver setup and output writes happen later."""
    if bus_factory is None:
        from smbus2 import SMBus
        bus_factory = SMBus
    with bus_factory(bus) as device:
        mode = device.read_byte_data(address, MODE1)
    if mode & EXTCLK:
        raise ValueError('PCA9685 external clock is enabled; the desktop driver requires its internal clock')
    return mode
