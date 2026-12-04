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
GRIPPER_CLOSED_US = 1500
PROTOTYPE_GRIPPER_OPEN_US = 1000
PULSE_BOUNDS = ((1000, 2000), (1000, 1500), (1500, 2000),
                (1500, 2000), (1000, 2000), (1000, 1500))
PROTOTYPE_BOUNDS = ((1000, 3000), (1000, 2500), (1500, 3000),
                    (1500, 3000), (1000, 3000), (1000, 1500))
PROTOTYPE_MOTION = dict(velocity_us_s=150, acceleration_us_s2=300, return_speed_us_s=60,
                        return_acceleration_us_s2=300, wrist_roll_gain_us_degree=5)
FLAGS = ('physically_verified', 'hardware_commissioned', 'activation_validated')
VR_PROFILES = {'current': (50, 100), 'moderate': (100, 200), 'responsive': (200, 400)}


def commissioning_fingerprint(data):
    # A return path has its own per-use approval. Editing it does not change
    # actuator commissioning, bounds or activation.
    record = {key: value for key, value in data.items()
              if key not in ('commissioning_sha256', 'return_path', 'cartesian', 'vr_motion', 'joint_electrical',
                             'prototype_motion', 'mobile_wheels')}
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


def load_prototype_motion(data, mock):
    profile = data.get('prototype_motion', {} if mock else None)
    if profile is None:
        return None
    fields = {*PROTOTYPE_MOTION, 'verified', 'joint_limits'}
    if not isinstance(profile, dict) or set(profile) - fields or type(profile.get('verified', False)) is not bool:
        raise ValueError('Invalid prototype_motion fields or verification flag')
    values = {**PROTOTYPE_MOTION, **profile}
    speed, accel = values['velocity_us_s'], values['acceleration_us_s2']
    return_speed, return_accel = values['return_speed_us_s'], values['return_acceleration_us_s2']
    roll_gain = values['wrist_roll_gain_us_degree']
    for field, value, cap in (('velocity_us_s', speed, 200), ('acceleration_us_s2', accel, 400),
                              ('return_speed_us_s', return_speed, 200), ('return_acceleration_us_s2', return_accel, 400)):
        if type(value) not in (int, float) or not 0 < value <= cap:
            raise ValueError(f'prototype_motion.{field} must be positive and no higher than {cap}')
    if type(roll_gain) not in (int, float) or not -20 <= roll_gain <= 20:
        raise ValueError('prototype_motion.wrist_roll_gain_us_degree must be finite and within -20 to 20')
    overrides = profile.get('joint_limits', {})
    if not isinstance(overrides, dict) or set(overrides) - {str(ch) for ch in range(6)}:
        raise ValueError('prototype_motion.joint_limits must be an object keyed by channel 0–5')
    limits = [(speed, accel)] * 6
    for key, pair in overrides.items():
        if (not isinstance(pair, list) or len(pair) != 2 or
                any(type(v) not in (int, float) or not 0 < v <= cap for v, cap in zip(pair, (speed, accel)))):
            raise ValueError(f'prototype_motion CH{key}: expected lower [velocity, acceleration] within the global limits')
        limits[int(key)] = tuple(pair)
    return dict(name='prototype', limits=limits, approved=mock or profile.get('verified', False),
                return_speed=return_speed, return_accel=return_accel, roll_gain=roll_gain)


def load_mobile_wheels(data):
    settings = data.get('mobile_wheels', {})
    if not isinstance(settings, dict) or set(settings) - {'duty_limit_pct', 'full_scale_m_s', 'test_motor'}:
        raise ValueError('mobile_wheels supports duty_limit_pct, full_scale_m_s, and test_motor')
    cap = settings.get('duty_limit_pct', 50)
    scale = settings.get('full_scale_m_s', .10)
    test_motor = settings.get('test_motor')
    if type(cap) not in (int, float) or not 0 < cap <= 100:
        raise ValueError('mobile_wheels.duty_limit_pct must be above 0 and at most 100')
    if type(scale) not in (int, float) or not 0 < scale <= 1:
        raise ValueError('mobile_wheels.full_scale_m_s must be above 0 and at most 1')
    if test_motor is not None and (type(test_motor) is not int or not 1 <= test_motor <= 4 or cap > 50):
        raise ValueError('mobile_wheels.test_motor requires motor ID 1–4 and a duty cap of at most 50%')
    return dict(duty_limit_pct=cap, full_scale_m_s=scale, test_motor=test_motor)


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
    optional = {'commissioning_sha256', 'return_path', 'cartesian', 'vr_motion', 'joint_electrical',
                'prototype_motion', 'mobile_wheels'}
    if not isinstance(data, dict) or set(data) - optional != {'schema_version', 'joints', *FLAGS} or type(data['schema_version']) is not int or data['schema_version'] != 1:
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
    commissioning_mismatch = any(data[key] for key in FLAGS) and data.get('commissioning_sha256') != commissioning_fingerprint(data)
    if commissioning_mismatch:
        config.update({key: False for key in FLAGS})
    from .joint_ranges import load_joint_ranges
    ranges, joints = load_joint_ranges(
        Path(path).with_name('joint_ranges.json') if physical_ranges else None,
        data.get('joint_electrical', {}), entries, joints, timing,
        all(config[key] for key in FLAGS))
    if mock_gripper:
        for channel, (name, (low, high)) in enumerate(zip(JOINT_NAMES, PROTOTYPE_BOUNDS)):
            joints[name] = replace(joints[name], min_pulse_us=low, max_pulse_us=high,
                                   reference_us=PROTOTYPE_GRIPPER_OPEN_US if channel == 5 else CRADLE_US)
    cradle = [joint.angle_for_pulse(joint.reference_us) for joint in joints.values()]
    config.update(units='pwm_delta_us', simulation_only=False,
                  profiles={name: list(cradle) for name in ('PARK', 'HOME', 'TEST')},
                  max_velocity_rad_s=[joint.max_velocity_rad_s for joint in joints.values()],
                  max_acceleration_rad_s2=acceleration)
    validate_config(config, joints)
    config['desktop_return_path'] = data.get('return_path')
    config['desktop_cartesian'] = data.get('cartesian')
    config['desktop_joint_ranges'] = ranges
    config['desktop_commissioning_mismatch'] = commissioning_mismatch
    config['mobile_wheels'] = load_mobile_wheels(data)
    baseline = list(zip(config['max_velocity_rad_s'], acceleration))
    config['prototype_motion'] = load_prototype_motion(data, mock_gripper)
    config['vr_profile'] = load_vr_profile(data, baseline, ranges.saved)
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
