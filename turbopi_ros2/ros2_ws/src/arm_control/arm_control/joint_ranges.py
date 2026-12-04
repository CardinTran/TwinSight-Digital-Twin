"""Supervised per-joint desktop PWM travel calibration."""
from dataclasses import replace
import hashlib
import json
import math
import os
from tempfile import NamedTemporaryFile

from .desktop_config import CRADLE_US, GRIPPER_CLOSED_US, PROTOTYPE_GRIPPER_OPEN_US
from .lifecycle import State


def _bounds(low, high, timing):
    if (any(type(v) not in (int, float) or not math.isfinite(v) for v in (low, high))
            or not 500 <= low <= CRADLE_US <= high <= 3000 or low >= high):
        raise ValueError('PWM range must include 1500 us within the 500–3000 us controller envelope')
    timing.count_bounds(low, high)


def load_joint_ranges(path, electrical, entries, joints, timing, commissioned):
    ranges = JointRanges(path)
    if not isinstance(electrical, dict) or set(electrical) - {str(ch) for ch in range(6)}:
        raise ValueError('joint_electrical must be an object keyed by channel 0–5')
    for key, review in electrical.items():
        if (not isinstance(review, dict) or set(review) - {'travel'} != {'minimum_us', 'maximum_us', 'source', 'verified'}
                or review['verified'] is not True or not isinstance(review['source'], str)
                or not review['source'].strip()):
            raise ValueError(f'CH{key}: electrical limits require explicit verification and a source')
        low, high = review['minimum_us'], review['maximum_us']
        entry = entries[int(key)]
        try:
            _bounds(low, high, timing)
        except ValueError as exc:
            raise ValueError(f'CH{key} electrical review: {exc}') from exc
        if key == '5' and low >= GRIPPER_CLOSED_US:
            # The retired upper-side trial did not verify any of the corrected opening travel.
            ranges.ignored.append(5)
            continue
        if commissioned and entry['verified'] and path:
            signature = hashlib.sha256(json.dumps([entry, {k: v for k, v in review.items() if k != 'travel'}],
                                                  sort_keys=True).encode()).hexdigest()
            if key == '5':
                low, high = max(low, PROTOTYPE_GRIPPER_OPEN_US), GRIPPER_CLOSED_US
            ranges.electrical[int(key)] = (low, high, signature)
            # Never retain an old endpoint outside a newly reviewed electrical envelope.
            name = entry['name']
            fallback = (max(low, joints[name].min_pulse_us), min(high, joints[name].max_pulse_us))
            if fallback[0] == fallback[1]:
                if int(key) != 5:
                    raise ValueError(f'CH{key}: new electrical review leaves no usable legacy range; import its tested travel')
                raise ValueError('CH5: electrical review excludes the existing usable gripper range')
            _bounds(*fallback, timing)
            joints[name] = replace(joints[name], min_pulse_us=fallback[0], max_pulse_us=fallback[1])
            if 'travel' in review:
                travel = review['travel']
                if (not isinstance(travel, dict) or set(travel) - {'reference_us'} != {'minimum_us', 'maximum_us', 'verified'}
                        or travel['verified'] is not True):
                    raise ValueError(f'CH{key}: configured travel requires verified minimum and maximum')
                if key == '5' and travel.get('minimum_us') == GRIPPER_CLOSED_US:
                    ranges.ignored.append(5)
                    continue
                ranges.imported.add(int(key))
                ranges.apply_record(joints, entry, travel, timing, review_key='reference_us')
    if path and path.exists():
        try:
            records = json.loads(path.read_text(encoding='utf-8'))
        except (OSError, ValueError) as exc:
            raise ValueError(f'Cannot read {path}: {exc}') from exc
        if not isinstance(records, dict) or set(records) - {str(ch) for ch in range(6)}:
            raise ValueError(f'{path}: invalid saved joint ranges')
        ranges.records = records
        for key, record in records.items():
            if int(key) in ranges.imported:
                continue
            verified = ranges.electrical.get(int(key))
            if key == '5' and isinstance(record, dict) and record.get('minimum_us') == GRIPPER_CLOSED_US:
                if 5 not in ranges.ignored:
                    ranges.ignored.append(5)
                continue
            if (not verified or not isinstance(record, dict) or record.get('review') != verified[2]):
                if int(key) not in ranges.ignored:
                    ranges.ignored.append(int(key))
                continue
            ranges.apply_record(joints, entries[int(key)], record, timing, review_key='open_reference_us')
            ranges.saved[key] = record
    return ranges, joints


class JointRanges:
    def __init__(self, path=None):
        self.path = path
        self.electrical, self.records, self.saved = {}, {}, {}
        self.ignored = []
        self.imported = set()
        self.channel = -1
        self.session = ''
        self.previous = None
        self.minimum = self.maximum = None

    @property
    def active(self):
        return self.channel >= 0

    def apply_record(self, joints, entry, record, timing, review_key):
        channel, name = entry['channel'], entry['name']
        low, high = record.get('minimum_us'), record.get('maximum_us')
        try:
            _bounds(low, high, timing)
        except ValueError as exc:
            raise ValueError(f'CH{channel} verified mechanical travel: {exc}') from exc
        electrical_low, electrical_high, signature = self.electrical[channel]
        if low < electrical_low or high > electrical_high:
            raise ValueError(f'CH{channel}: mechanical range {low:g}–{high:g} us exceeds reviewed electrical '
                             f'{electrical_low:g}–{electrical_high:g} us')
        reference = record.get(review_key, low if channel == 5 and review_key == 'reference_us' else CRADLE_US)
        if type(reference) not in (int, float) or (reference != CRADLE_US and
                (channel != 5 or high != GRIPPER_CLOSED_US or reference != low)):
            raise ValueError(f'CH{channel}: reference must remain 1500 us, or for CH5 the verified open minimum')
        if channel == 5 and (not PROTOTYPE_GRIPPER_OPEN_US <= low < high == GRIPPER_CLOSED_US or
                             review_key == 'reference_us' and reference != low):
            raise ValueError('CH5 travel must use the calibrated 1000–1500 us interval and 1500 us closed')
        joints[name] = replace(joints[name], min_pulse_us=low, max_pulse_us=high, reference_us=reference)
        self.saved[str(channel)] = dict(minimum_us=low, maximum_us=high, reference_us=reference, review=signature)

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
        self.session = ''
        self.minimum = self.maximum = None
        route._configure_return(route.lifecycle.config.get('desktop_return_path'))

    def command(self, route, action, packet, now, age):
        life = route.lifecycle
        if route.owner_kind != 'desktop' or route.owner != route.session or life.state != State.TELEOPERATION:
            raise ValueError('Enable the arm in this desktop session before calibrating')
        if route.return_state == 'returning' or route.taught.moving or route.cartesian.moving:
            raise ValueError('Stop the active pose operation before calibrating')
        if not life.settled_at(route._angles(route.accepted)):
            raise ValueError('The last command has not settled; wait before capturing or saving an endpoint')
        channel = packet.get('channel')
        if type(channel) is not int or channel not in self.electrical:
            raise ValueError(f'CH{channel}: no matching verified electrical review in the active configuration')
        pose = route.pulses(life.hardware.commanded)
        if action == 'cal_begin':
            if self.active:
                raise ValueError('Finish the current joint calibration first')
            if channel in self.imported:
                raise ValueError(f'CH{channel}: limits come from desktop_pwm.json; remove its travel record before a new trial')
            if packet.get('clearance') is not True:
                raise ValueError('Confirm support and clearance to start calibration')
            low, high = self.electrical[channel][:2]
            if not low <= pose[channel] <= high:
                raise ValueError(f'CH{channel}: commanded {pose[channel]:g} us outside trial {low:g}–{high:g} us; move inside the trial range first')
            self.channel = channel
            self.session = route.session
            self.previous = route.bounds[channel]
            self.change_bounds(route, (low, high))
            route.cartesian.clear()
            return
        if self.channel != channel:
            raise ValueError('Start calibration on this joint first')
        if self.session != route.session:
            if packet.get('clearance') is not True:
                raise ValueError('Confirm support and clearance once after reconnecting to resume the trial')
            self.session = route.session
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
            if channel != 5 and current > route.cradle[channel]:
                raise ValueError(f'CH{channel}: minimum {current:g} us is above cradle {route.cradle[channel]:g} us')
            self.minimum = current
        elif action == 'cal_max':
            if channel == 5:
                timing = life.hardware.timing
                bounds = route.bounds[channel]
                if timing.pulse_to_count(current, *bounds) != timing.pulse_to_count(GRIPPER_CLOSED_US, *bounds):
                    raise ValueError(f'CH5: close to 1500 us before capturing the maximum (commanded {current:g} us)')
                current = GRIPPER_CLOSED_US
            if current < route.cradle[channel] and channel != 5:
                raise ValueError(f'CH{channel}: maximum {current:g} us is below cradle {route.cradle[channel]:g} us')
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
                if channel != 5 or self.maximum != GRIPPER_CLOSED_US or self.minimum >= GRIPPER_CLOSED_US:
                    raise ValueError('CH5 requires tested closed at 1500 us and a tested lower open endpoint')
                reference = self.minimum
            elif not self.minimum <= reference <= self.maximum:
                raise ValueError('The tested range must include the current cradle reference')
            record = dict(minimum_us=self.minimum, maximum_us=self.maximum,
                          review=self.electrical[channel][2])
            if channel == 5 and reference != CRADLE_US:
                if self.maximum != GRIPPER_CLOSED_US or self.minimum != reference:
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
        return dict(channel=self.channel, available=sorted(self.electrical.keys() - self.imported), ignored=self.ignored,
                    imported=sorted(self.imported), support_required=not self.active or self.session != route.session,
                    settled=bool(route.owner and route.lifecycle.settled_at(route._angles(route.accepted))),
                    electrical_minimum_us=[self.electrical[ch][0] if ch in self.electrical else 0 for ch in range(6)],
                    electrical_maximum_us=[self.electrical[ch][1] if ch in self.electrical else 0 for ch in range(6)],
                    minimum_captured=self.minimum is not None, maximum_captured=self.maximum is not None,
                    minimum_us=self.minimum or 0, maximum_us=self.maximum or 0), bounds
