"""Opt-in desktop input for the existing arm lifecycle and rate limiter."""

from dataclasses import replace
import math
import uuid

from .lifecycle import State
from .motion import command_age


PULSE_BOUNDS = ((1000, 2000), (1000, 1500), (1500, 2000),
                (1500, 2000), (1000, 2000), (1000, 1500))


def mock_joints(joints):
    # Synthetic controller units for testing the full pulse ranges; unrelated to
    # the visual angle estimate. These records never authorize real output.
    return {name: replace(joint, min_pulse_us=900.0, max_pulse_us=2100.0,
                          reference_pulse_us=1500.0, pulse_us_per_rad=500.0,
                          zero_offset_rad=0.0, inverted=False, verified=False,
                          min_angle_rad=(low-1500)/500, max_angle_rad=(high-1500)/500,
                          home_rad=0.0)
            for (name, joint), (low, high) in zip(joints.items(), PULSE_BOUNDS)}


class DesktopPwm:
    def __init__(self, lifecycle, epoch):
        self.lifecycle = lifecycle
        self.epoch = epoch
        self.joints = tuple(lifecycle.joints.values())
        self.owner = ''
        self.last_stamp = 0
        self.accepted = []
        self.last_result = ''
        if tuple(j.channel for j in self.joints) != tuple(range(6)):
            raise ValueError('desktop PWM requires the specified joint order on PCA channels 0–5')
        self.bounds = []
        for joint, (low, high) in zip(self.joints, PULSE_BOUNDS):
            calibrated_low, calibrated_high = sorted(
                (joint.pulse_for_angle(joint.min_angle_rad), joint.pulse_for_angle(joint.max_angle_rad)))
            low, high = max(low, calibrated_low), min(high, calibrated_high)
            if low >= high:
                raise ValueError(f'{joint.name}: reported and calibrated pulse ranges do not overlap')
            lifecycle.hardware.timing.count_bounds(low, high)
            self.bounds.append((low, high))
        for profile, angles in lifecycle.config['profiles'].items():
            self.validate(self.pulses(angles), profile)

    def pulses(self, angles):
        if len(angles) != len(self.joints):
            return []
        return [j.pulse_for_angle(a) for j, a in zip(self.joints, angles)]

    def validate(self, pulses, source='desktop'):
        if not isinstance(pulses, list) or len(pulses) != 6:
            raise ValueError(f'{source}: expected six pulse widths in channel order')
        for channel, (pulse, (low, high)) in enumerate(zip(pulses, self.bounds)):
            if type(pulse) not in (float, int) or not math.isfinite(pulse) or not low <= pulse <= high:
                raise ValueError(f'{source}: channel {channel} requires {low:g}–{high:g} us')

    def clear_owner(self):
        self.owner = ''
        self.accepted = []

    def receive(self, packet, now, wall_ns, boundary_ns):
        if not isinstance(packet, dict) or packet.get('epoch') != self.epoch:
            raise ValueError('desktop PWM controller epoch mismatch')
        token = packet.get('session')
        if not isinstance(token, str) or len(token) != 32 or uuid.UUID(hex=token).hex != token:
            raise ValueError('invalid desktop PWM session ID')
        sec, nanosec = packet.get('sec'), packet.get('nanosec')
        if type(sec) is not int or type(nanosec) is not int or not 0 <= nanosec < 1_000_000_000:
            raise ValueError('invalid desktop PWM timestamp')
        stamp = sec * 1_000_000_000 + nanosec
        age = command_age(stamp, wall_ns, boundary_ns, self.lifecycle.config['command_timeout_sec'])
        if stamp <= self.last_stamp:
            raise ValueError('duplicate or out-of-order desktop PWM timestamp')

        if self.lifecycle.state != State.TELEOPERATION:
            self.clear_owner()
        action = packet.get('action')
        if action == 'enable':
            if self.owner or self.lifecycle.state != State.READY:
                raise ValueError('desktop PWM enable requires an unowned READY arm')
            current = self.pulses(self.lifecycle.hardware.commanded)
            self.validate(current)
            self.lifecycle.request('enable', now)
            self.owner = token
            self.accepted = current
        elif action == 'target':
            if self.owner != token or self.lifecycle.state != State.TELEOPERATION:
                raise ValueError('desktop PWM target has no active ownership')
            pulses = packet.get('pulse_us')
            try:
                self.validate(pulses)
                angles = [joint.angle_for_pulse(pulse) for joint, pulse in zip(self.joints, pulses)]
            except (ValueError, TypeError):
                self.lifecycle.fault('INVALID_PWM', 'Invalid desktop pulse target; holding prior PWM')
                self.clear_owner()
                raise
            self.lifecycle.command(self.lifecycle.names, angles, now, age)
            self.accepted = list(pulses)
        else:
            raise ValueError('unknown desktop PWM action')
        self.last_stamp = stamp
        self.last_result = action + ' accepted'
        return action

    def snapshot(self, snapshot):
        if self.lifecycle.state != State.TELEOPERATION:
            self.clear_owner()
        return dict(owner=self.owner, minimum_us=[lo for lo, _ in self.bounds],
                    maximum_us=[hi for _, hi in self.bounds], accepted_us=self.accepted,
                    commanded_us=self.pulses(snapshot['commanded']) if snapshot['commanded_valid'] else [],
                    estimated_us=self.pulses(snapshot['estimated']) if snapshot['estimated_valid'] and snapshot['commanded_valid'] else [],
                    result=self.last_result)
