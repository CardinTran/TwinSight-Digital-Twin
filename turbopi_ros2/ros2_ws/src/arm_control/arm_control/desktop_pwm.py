"""Opt-in desktop input for the existing arm lifecycle and rate limiter."""

import math
import uuid

from .lifecycle import State
from .desktop_config import CRADLE_US, PULSE_BOUNDS


class DesktopPwm:
    def __init__(self, lifecycle, epoch):
        self.lifecycle = lifecycle
        self.epoch = epoch
        self.joints = tuple(lifecycle.joints.values())
        self.owner = ''
        self.session = ''
        self.sequence = 0
        self.retired = set()
        self.grants = {}
        self.activation_session = ''
        self.activation_until = 0
        self.grant_lifetime = min(.20, lifecycle.config['command_timeout_sec'] / 2)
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

    def invalidate_grants(self):
        self.grants.clear()

    def open_session(self, session):
        if session == self.session:
            return
        if self.owner or self.activation_session:
            raise ValueError('another desktop session is active')
        if session in self.retired or len(self.retired) >= 1024:
            raise ValueError('old desktop session or session limit reached')
        if self.session:
            self.retired.add(self.session)
        self.session = session
        self.sequence = 0
        self.invalidate_grants()

    def prune_grants(self, now):
        self.grants = {token: issued for token, issued in self.grants.items()
                       if 0 <= now - issued < self.grant_lifetime}

    def issue(self, now):
        if self.activation_session and now >= self.activation_until:
            self.activation_session = ''
            self.invalidate_grants()
        self.prune_grants(now)
        if not self.session or len(self.grants) >= 8:
            return None
        token = uuid.uuid4().hex
        self.grants[token] = now
        return dict(version=2, epoch=self.epoch, session=self.session, authorization=token)

    def receive(self, packet, now, prepare_activate=lambda: None):
        if not isinstance(packet, dict) or packet.get('version') != 2 or packet.get('epoch') != self.epoch:
            raise ValueError('desktop PWM protocol or controller epoch mismatch')
        session = packet.get('session')
        if not isinstance(session, str) or len(session) != 32 or uuid.UUID(hex=session).hex != session:
            raise ValueError('invalid desktop PWM session ID')
        action = packet.get('action')
        if action == 'connect':
            self.open_session(session)
            return action
        if session != self.session:
            raise ValueError('desktop PWM session mismatch')
        seq = packet.get('sequence')
        if type(seq) is not int or not self.sequence < seq <= 2**63 - 1:
            raise ValueError('duplicate or out-of-order desktop PWM sequence')
        token = packet.get('authorization')
        if not isinstance(token, str):
            raise ValueError('missing desktop PWM authorization')
        self.prune_grants(now)
        issued = self.grants.pop(token, None)
        if issued is None:
            raise ValueError('expired, replayed or unauthorized desktop PWM grant')
        self.sequence = seq
        # Cap the lifetime against the Pi monotonic watchdog. No wall-clock input.
        age = now - issued
        if self.owner and self.lifecycle.state != State.TELEOPERATION:
            self.clear_owner()
        if action == 'activate':
            if self.lifecycle.state not in (State.UNKNOWN, State.PARKED, State.POWER_OFF):
                raise ValueError('supported activation requires UNKNOWN or PARKED')
            if packet.get('supported') is not True:
                raise ValueError('operator must explicitly confirm the supported cradle')
            prepare_activate()
            if self.lifecycle.state != State.PARKED:
                self.lifecycle.request('confirm_parked', now)
            self.lifecycle.request('initialize', now)
            self.activation_session = session
            self.activation_until = now + self.lifecycle.config['operator_timeout_sec']
            self.invalidate_grants()
        elif action == 'enable':
            if self.owner or self.lifecycle.state != State.READY:
                raise ValueError('desktop PWM enable requires an unowned READY arm')
            current = self.pulses(self.lifecycle.hardware.commanded)
            self.validate(current)
            self.lifecycle.request('enable', now)
            self.owner = session
            self.activation_session = ''
            self.accepted = current
            self.invalidate_grants()
        elif action == 'heartbeat':
            if self.owner == session and self.lifecycle.state == State.TELEOPERATION:
                self.lifecycle.renew_command(now, age)
            elif self.activation_session == session:
                self.lifecycle.heartbeat(now)
                self.activation_until = now - age + self.lifecycle.config['operator_timeout_sec']
            else:
                raise ValueError('desktop heartbeat has no active control or initialization')
        elif action == 'target':
            if self.owner != session or self.lifecycle.state != State.TELEOPERATION:
                raise ValueError('desktop PWM target has no active ownership')
            pulses = packet.get('pulse_us')
            try:
                self.validate(pulses)
                angles = [joint.angle_for_pulse(pulse) for joint, pulse in zip(self.joints, pulses)]
            except (ValueError, TypeError):
                self.lifecycle.fault('INVALID_PWM', 'Invalid desktop pulse target; holding prior PWM')
                self.clear_owner()
                self.invalidate_grants()
                raise
            self.lifecycle.command(self.lifecycle.names, angles, now, age)
            self.accepted = list(pulses)
        else:
            raise ValueError('unknown desktop PWM action')
        if action != 'heartbeat':
            self.last_result = action + ' accepted'
        return action

    def snapshot(self, snapshot):
        if self.lifecycle.state != State.TELEOPERATION:
            self.clear_owner()
        if self.lifecycle.state in (State.FAULT, State.UNKNOWN, State.POWER_OFF):
            self.activation_session = ''
        return dict(protocol_version=2, connection_session=self.session, owner=self.owner, minimum_us=[lo for lo, _ in self.bounds],
                    maximum_us=[hi for _, hi in self.bounds], accepted_us=self.accepted,
                    reference_us=[CRADLE_US] * 6,
                    commanded_us=self.pulses(snapshot['commanded']) if snapshot['commanded_valid'] else [],
                    estimated_us=self.pulses(snapshot['estimated']) if snapshot['estimated_valid'] and snapshot['commanded_valid'] else [],
                    result=self.last_result)
