"""Opt-in desktop input for the existing arm lifecycle and rate limiter."""

import math
import uuid

from .lifecycle import State
from .desktop_config import PULSE_BOUNDS
from .cartesian import CartesianCommands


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
        self.cradle = self.pulses(lifecycle.config['profiles']['PARK'])
        self.return_speed = 20.0
        self.return_waypoints = []
        self.return_plan_error = ''
        self.return_state = 'idle'
        self.return_sequence = 0
        self.return_index = 0
        self.return_stops = []
        self._configure_return(lifecycle.config.get('desktop_return_path'))
        self.cartesian = CartesianCommands(self, lifecycle.config.get('desktop_cartesian'))

    def _configure_return(self, path):
        if path is None:
            return
        try:
            # Accept the old start_us key so deployed configuration needs no migration.
            if not isinstance(path, dict) or set(path) - {'start_us', 'waypoints_us', 'speed_us_s'}:
                raise ValueError('return_path supports waypoints_us and speed_us_s')
            speed = path.get('speed_us_s', self.return_speed)
            if type(speed) not in (float, int) or not math.isfinite(speed) or not 0 < speed <= 50:
                raise ValueError('return speed must be in (0, 50] us/s')
            waypoints = path.get('waypoints_us', [])
            if not isinstance(waypoints, list) or len(waypoints) > 16:
                raise ValueError('waypoints_us must be a list of at most 16 six-channel pulse vectors')
            for i, waypoint in enumerate(waypoints, 1):
                self.validate(waypoint, f'return waypoint {i}')
            self.return_speed = speed
            self.return_waypoints = [list(waypoint) for waypoint in waypoints]
        except ValueError as exc:
            # An invalid optional return route must not take manual sliders offline.
            self.return_plan_error = str(exc)

    def return_block(self):
        if self.return_plan_error:
            return self.return_plan_error
        if not self.owner or self.lifecycle.state != State.TELEOPERATION:
            return 'Enable desktop control before returning'
        if self.return_state == 'returning':
            return 'Return already in progress'
        if self.cartesian.moving:
            return 'Wait for the Cartesian move or stop and hold'
        if not self.lifecycle.hardware.estimate_valid:
            return 'Commanded position is unknown'
        if not self.lifecycle.settled_at(self._angles(self.accepted)):
            return 'Wait for the current target to settle'
        return ''

    def _angles(self, pulses):
        return [joint.angle_for_pulse(pulse) for joint, pulse in zip(self.joints, pulses)]

    def start_return(self, session, sequence, confirmed, now, age):
        """Start the configured return after the caller authorizes a desktop action."""
        if self.return_state == 'returning':
            raise ValueError('Return already in progress')
        self.return_sequence = sequence
        try:
            if not self.owner or self.owner != session:
                raise ValueError('Return requires active desktop ownership')
            block = self.return_block()
            if block:
                raise ValueError(block)
            if not self.lifecycle.hardware.mock and confirmed is not True:
                raise ValueError('Confirm physical clearance along the return path before starting')
            self.return_stops = [*self.return_waypoints, self.cradle]
            self.return_index = 0
            self._command_return_stop(now, age)
            self.return_state = 'returning'
            self.cartesian.clear()
        except ValueError:
            self.return_state = 'rejected'
            raise

    def _command_return_stop(self, now, age):
        pulses = self.return_stops[self.return_index]
        self.lifecycle.move_setpoint(self._angles(pulses), now, age, self.return_speed)
        self.accepted = list(pulses)

    def _advance_return(self, now, age):
        if self.return_state != 'returning' or not self.lifecycle.settled_at(self._angles(self.accepted)):
            return
        if self.return_index + 1 == len(self.return_stops):
            self.return_state = 'reached'
        else:
            self.return_index += 1
            self._command_return_stop(now, age)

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
        if self.return_state == 'returning':
            self.return_state = 'interrupted'
        self.owner = ''
        self.accepted = []
        self.cartesian.clear()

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
            if self.owner and self.lifecycle.state != State.TELEOPERATION:
                self.clear_owner()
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
        if self.owner and self.lifecycle.teleop_expired(now):
            raise ValueError('desktop command watchdog expired; wait for hold and explicitly enable')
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
            if not self.lifecycle.hardware.estimate_valid:
                raise ValueError('desktop PWM enable requires valid commanded position feedback')
            current = self.pulses(self.lifecycle.hardware.commanded)
            self.validate(current)
            self.lifecycle.request('enable', now)
            self.owner = session
            self.activation_session = ''
            self.accepted = current
            self.return_state = 'idle'
            self.invalidate_grants()
        elif action == 'heartbeat':
            if self.owner == session and self.lifecycle.state == State.TELEOPERATION:
                self.lifecycle.renew_command(now, age)
                self._advance_return(now, age)
            elif self.activation_session == session:
                self.lifecycle.heartbeat(now)
                self.activation_until = now - age + self.lifecycle.config['operator_timeout_sec']
            else:
                raise ValueError('desktop heartbeat has no active control or initialization')
        elif action == 'return_cradle':
            self.start_return(session, seq, packet.get('return_confirmed'), now, age)
        elif action in ('cartesian_preview', 'cartesian_execute'):
            if self.owner != session or self.lifecycle.state != State.TELEOPERATION:
                raise ValueError('Cartesian control requires explicit desktop ownership')
            if action == 'cartesian_preview':
                self.cartesian.preview(packet, now)
            else:
                self.cartesian.execute(packet, now, age)
                if self.cartesian.moving:
                    self.return_state = 'idle'
        elif action == 'target':
            if self.owner != session or self.lifecycle.state != State.TELEOPERATION:
                raise ValueError('desktop PWM target has no active ownership')
            if self.return_state == 'returning':
                raise ValueError('Stop or disable the cradle return before changing targets')
            if self.cartesian.moving:
                raise ValueError('Stop or complete the Cartesian move before changing targets')
            pulses = packet.get('pulse_us')
            try:
                self.validate(pulses)
                angles = self._angles(pulses)
            except (ValueError, TypeError):
                self.lifecycle.fault('INVALID_PWM', 'Invalid desktop pulse target; holding prior PWM')
                self.clear_owner()
                self.invalidate_grants()
                raise
            self.lifecycle.command(self.lifecycle.names, angles, now, age)
            self.accepted = list(pulses)
            self.return_state = 'idle'
            self.cartesian.clear()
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
        progress = 1.0 if self.return_state == 'reached' else 0.0
        if self.return_state == 'returning':
            trajectory = self.lifecycle.trajectory
            leg_progress = trajectory.progress if trajectory is not None else 1.0
            progress = (self.return_index + leg_progress) / len(self.return_stops)
        return dict(protocol_version=2, connection_session=self.session, owner=self.owner, minimum_us=[lo for lo, _ in self.bounds],
                    maximum_us=[hi for _, hi in self.bounds], accepted_us=self.accepted,
                    reference_us=self.cradle,
                    cradle_return_supported=True, cradle_return_state=self.return_state,
                    cradle_return_sequence=self.return_sequence, cradle_return_block=self.return_block(),
                    cradle_return_progress=progress,
                    cradle_return_step=self.return_index + 1, cradle_return_steps=len(self.return_waypoints) + 1,
                    commanded_us=self.pulses(snapshot['commanded']) if snapshot['commanded_valid'] else [],
                    estimated_us=self.pulses(snapshot['estimated']) if snapshot['estimated_valid'] and snapshot['commanded_valid'] else [],
                    cartesian=self.cartesian.snapshot(snapshot), result=self.last_result)
