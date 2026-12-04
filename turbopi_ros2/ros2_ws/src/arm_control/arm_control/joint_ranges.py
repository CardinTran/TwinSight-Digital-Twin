"""Supervised per-joint desktop PWM travel calibration."""
from dataclasses import replace
import hashlib
import json
import math
import os
from tempfile import NamedTemporaryFile

from .desktop_config import CRADLE_US
from .lifecycle import State


def _bounds(low, high, timing):
    if (any(type(v) not in (int, float) or not math.isfinite(v) for v in (low, high))
            or not 500 <= low <= CRADLE_US <= high <= 2500 or low >= high):
        raise ValueError('PWM range must include 1500 us within the 500–2500 us software envelope')
    timing.count_bounds(low, high)


def load_joint_ranges(path, electrical, entries, joints, timing, commissioned):
    ranges = JointRanges(path)
    if not isinstance(electrical, dict) or set(electrical) - {str(ch) for ch in range(6)}:
        raise ValueError('joint_electrical must be an object keyed by channel 0–5')
    for key, review in electrical.items():
        if (not isinstance(review, dict) or set(review) != {'minimum_us', 'maximum_us', 'source', 'verified'}
                or review['verified'] is not True or not isinstance(review['source'], str)
                or not review['source'].strip()):
            raise ValueError(f'CH{key}: electrical limits require explicit verification and a source')
        low, high = review['minimum_us'], review['maximum_us']
        _bounds(low, high, timing)
        entry = entries[int(key)]
        if (int(key) != 5 and low > entry['min_us']) or high < entry['max_us']:
            raise ValueError(f'CH{key}: electrical limits must contain the existing commissioned range')
        if commissioned and entry['verified'] and path:
            signature = hashlib.sha256(json.dumps([entry, review], sort_keys=True).encode()).hexdigest()
            ranges.electrical[int(key)] = (low, high, signature)
    if path and path.exists():
        try:
            records = json.loads(path.read_text(encoding='utf-8'))
        except (OSError, ValueError) as exc:
            raise ValueError(f'Cannot read {path}: {exc}') from exc
        if not isinstance(records, dict) or set(records) - {str(ch) for ch in range(6)}:
            raise ValueError(f'{path}: invalid saved joint ranges')
        ranges.records = records
        for key, record in records.items():
            verified = ranges.electrical.get(int(key))
            if (not verified or not isinstance(record, dict) or record.get('review') != verified[2]):
                ranges.ignored.append(int(key))
                continue
            low, high = record.get('minimum_us'), record.get('maximum_us')
            _bounds(low, high, timing)
            if low < verified[0] or high > verified[1]:
                raise ValueError(f'CH{key}: saved range exceeds reviewed electrical limits')
            name = entries[int(key)]['name']
            reference = record.get('open_reference_us', CRADLE_US)
            if reference != CRADLE_US and (int(key) != 5 or low != CRADLE_US or reference != high):
                raise ValueError(f'CH{key}: invalid saved open reference')
            joints[name] = replace(joints[name], min_pulse_us=low, max_pulse_us=high, reference_us=reference)
            ranges.saved[key] = record
    return ranges, joints


class JointRanges:
    def __init__(self, path=None):
        self.path = path
        self.electrical, self.records, self.saved = {}, {}, {}
        self.ignored = []
        self.channel = -1
        self.previous = None
        self.minimum = self.maximum = None

    @property
    def active(self):
        return self.channel >= 0

    def change_bounds(self, route, bounds, reference=None):
        joint = route.joints[self.channel]
        revised = replace(joint, min_pulse_us=bounds[0], max_pulse_us=bounds[1],
                          reference_us=joint.reference_us if reference is None else reference)
        route.lifecycle.joints[joint.name] = revised
        route.joints = tuple(route.lifecycle.joints.values())
        route.bounds[self.channel] = bounds
        route.lifecycle.update_stream_position_limits(revised)

    def finish(self, route, bounds, reference=None):
        self.change_bounds(route, bounds, reference)
        if reference is not None:
            route.cradle[self.channel] = reference
            for profile in route.lifecycle.config['profiles'].values():
                profile[self.channel] = route.joints[self.channel].angle_for_pulse(reference)
        self.channel = -1
        self.minimum = self.maximum = None
        route._configure_return(route.lifecycle.config.get('desktop_return_path'))

    def command(self, route, action, packet, now, age):
        life = route.lifecycle
        if (route.owner_kind != 'desktop' or route.owner != route.session or life.state != State.TELEOPERATION
                or route.return_state == 'returning' or route.taught.moving or route.cartesian.moving
                or not life.settled_at(route._angles(route.accepted))):
            raise ValueError('Joint calibration requires a settled, enabled desktop arm')
        channel = packet.get('channel')
        if packet.get('clearance') is not True or type(channel) is not int or channel not in self.electrical:
            raise ValueError('Confirm support and clearance and select a joint with reviewed electrical limits')
        pose = route.pulses(life.hardware.commanded)
        if action == 'cal_begin':
            if self.active:
                raise ValueError('Finish the current joint calibration first')
            low, high = self.electrical[channel][:2]
            if not low <= pose[channel] <= high:
                raise ValueError('Bring the joint into the reviewed electrical range using the existing limits first')
            self.channel = channel
            self.previous = route.bounds[channel]
            self.change_bounds(route, self.electrical[channel][:2])
            route.cartesian.clear()
            return
        if self.channel != channel:
            raise ValueError('Start calibration on this joint first')
        current = pose[channel]
        if action == 'cal_step':
            step = packet.get('step')
            if type(step) is not int or step not in (-1, 1):
                raise ValueError('Calibration step must be +1 or -1')
            low, high = route.bounds[channel]
            target = max(low, min(high, current + 5 * step))
            if (current - CRADLE_US) * (target - CRADLE_US) < 0:
                target = CRADLE_US
            pose[channel] = target
            life.move_setpoint(route._angles(pose), now, age, 10)
            route.accepted = pose
        elif action == 'cal_min':
            if current > CRADLE_US:
                raise ValueError('Minimum must be at or below the reference pulse')
            self.minimum = current
        elif action == 'cal_max':
            if current < CRADLE_US:
                raise ValueError('Maximum must be at or above the reference pulse')
            self.maximum = current
        elif action == 'cal_cancel':
            if not self.previous[0] <= current <= self.previous[1]:
                raise ValueError('Step back inside the previous permitted range before cancelling')
            self.finish(route, self.previous)
        elif action in ('cal_save', 'cal_save_open'):
            if self.minimum is None or self.maximum is None or not self.minimum <= current <= self.maximum:
                raise ValueError('Capture both endpoints and hold within that range before saving')
            _bounds(self.minimum, self.maximum, life.hardware.timing)
            reference = route.joints[channel].reference_us
            if action == 'cal_save_open':
                if channel != 5 or self.minimum != CRADLE_US or self.maximum <= CRADLE_US or current != self.maximum:
                    raise ValueError('CH5 needs tested closed at 1500 us and a tested open endpoint held now')
                reference = self.maximum
            elif not self.minimum <= reference <= self.maximum:
                raise ValueError('The tested range must include the current cradle reference')
            record = dict(minimum_us=self.minimum, maximum_us=self.maximum,
                          review=self.electrical[channel][2])
            if channel == 5 and reference != CRADLE_US:
                if self.minimum != CRADLE_US or self.maximum != reference:
                    raise ValueError('Use the reviewed gripper-open save to replace the CH5 cradle endpoint')
                record['open_reference_us'] = reference
            key = str(channel)
            values = {**self.records, key: record}
            self._save(values)
            self.records, self.saved[key] = values, record
            if channel in self.ignored:
                self.ignored.remove(channel)
            self.finish(route, (self.minimum, self.maximum), reference)
            profile = life.config.get('vr_profile')
            if profile:
                v, a = profile['limits'][channel]
                if v > life.config['max_velocity_rad_s'][channel] or a > life.config['max_acceleration_rad_s2'][channel]:
                    profile['approved'] = False

    def _save(self, records):
        temp = None
        try:
            with NamedTemporaryFile(mode='w', encoding='utf-8', dir=self.path.parent, delete=False) as stream:
                temp = stream.name
                json.dump(records, stream, indent=2, allow_nan=False)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temp, self.path)
        except OSError as exc:
            raise ValueError(f'Failed to save joint limits: {exc}') from exc
        finally:
            if temp and os.path.exists(temp):
                os.unlink(temp)

    def snapshot(self, route):
        bounds = list(route.bounds)
        if self.active:
            bounds[self.channel] = self.previous
        return dict(channel=self.channel, available=sorted(self.electrical), ignored=self.ignored,
                    electrical_minimum_us=[self.electrical[ch][0] if ch in self.electrical else 0 for ch in range(6)],
                    electrical_maximum_us=[self.electrical[ch][1] if ch in self.electrical else 0 for ch in range(6)],
                    minimum_captured=self.minimum is not None, maximum_captured=self.maximum is not None,
                    minimum_us=self.minimum or 0, maximum_us=self.maximum or 0), bounds
