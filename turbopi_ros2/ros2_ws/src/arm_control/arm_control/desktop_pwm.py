"""Opt-in desktop input for the existing arm lifecycle and rate limiter."""

import math
import uuid

from .lifecycle import State
from .desktop_config import PULSE_BOUNDS, GRIPPER_CLOSED_US
from .cartesian import CartesianCommands
from .subsystem_modes import Mode, SubsystemModes
from .taught_poses import TaughtPoses
from .joint_ranges import JointRanges


class DesktopPwm:
    def __init__(self, lifecycle, epoch, chassis=None, pose_path=None, mobile=None):
        self.lifecycle = lifecycle
        self.epoch = epoch
        self.subsystems = SubsystemModes(chassis, mobile)
        self.joint_ranges = lifecycle.config.get('desktop_joint_ranges', JointRanges())
        self.joints = tuple(lifecycle.joints.values())
        self.owner = ''
        self.owner_kind = ''
        self.vr_clutch = 0
        self.vr_until = 0.0
        self.gripper_until = 0.0
        self.vr_stream_id = 0
        self.vr_reference = []
        self.stream_windows = {}
        self.stream_window = ''
        self.vr_samples = 0
        self.vr_rejected = 0
        self.vr_profile_label = 'current'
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
            if getattr(joint, 'coordinate_units', '') == 'pwm_delta_us':
                low, high = calibrated_low, calibrated_high
            else:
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
        self.taught = TaughtPoses(self, pose_path)

    def _configure_return(self, path):
        prototype = self.prototype_motion
        self.return_speed = prototype['return_speed'] if prototype else 20.0
        self.return_waypoints = []
        self.return_plan_error = ''
        if path is None:
            return
        try:
            # Accept the old start_us key so deployed configuration needs no migration.
            if not isinstance(path, dict) or set(path) - {'start_us', 'waypoints_us', 'speed_us_s'}:
                raise ValueError('return_path supports waypoints_us and speed_us_s')
            speed = self.return_speed if prototype else path.get('speed_us_s', self.return_speed)
            if not prototype and (type(speed) not in (float, int) or not math.isfinite(speed) or not 0 < speed <= 50):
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
        if self.joint_ranges.active:
            return 'Finish or cancel individual joint calibration first'
        if self.return_plan_error:
            return self.return_plan_error
        if not self.owner or self.lifecycle.state != State.TELEOPERATION:
            return 'Enable desktop control before returning'
        if self.return_state == 'returning':
            return 'Return already in progress'
        if self.cartesian.moving:
            return 'Wait for the Cartesian move or stop and hold'
        if self.taught.moving:
            return 'Wait for taught pose playback or stop and hold'
        if self.vr_clutch:
            return 'Release the VR grip before returning'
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
            self._hold_gripper()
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
        self.lifecycle.move_setpoint(self._angles(pulses), now, age, self.return_speed, self.return_limits())
        self.accepted = list(pulses)

    @property
    def prototype_motion(self):
        profile = self.lifecycle.config.get('prototype_motion')
        return profile if profile and profile['approved'] else None

    def return_limits(self):
        profile = self.prototype_motion
        if profile:
            return [(v, min(a, profile['return_accel'])) for v, a in profile['limits']]
        return list(zip(self.lifecycle.config['max_velocity_rad_s'], self.lifecycle.config['max_acceleration_rad_s2']))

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
        self.owner_kind = ''
        self.vr_clutch = 0
        self.gripper_until = 0.0
        self.vr_stream_id = 0
        self.vr_reference = []
        self.stream_windows.clear()
        self.stream_window = ''
        self.accepted = []
        self.cartesian.clear()
        self.taught.interrupted()
        if not self.activation_session:
            self.subsystems.arm_held()

    def arm_held_for_drive(self):
        return (not self.joint_ranges.active and not self.owner and not self.activation_session and
                (self.lifecycle.state == State.READY and self.lifecycle.hardware.estimate_valid
                 or self.lifecycle.state in (State.UNKNOWN, State.PARKED, State.POWER_OFF)
                 and not self.lifecycle.hardware.outputs_enabled))

    def arm_stowed_for_drive(self):
        hardware = self.lifecycle.hardware
        return (not hardware.outputs_enabled or
                (hardware.estimate_valid and self.pulses(hardware.commanded) == self.cradle))

    def all_hold(self, now):
        self.subsystems.hold_drive()
        if self.lifecycle.state == State.TELEOPERATION:
            self.lifecycle.request('disable', now)
        elif self.activation_session or self.lifecycle.state in self.lifecycle.MOVING:
            self.lifecycle.stop('Subsystem hold interrupted arm initialization or motion')
        self.activation_session = ''
        self.clear_owner()
        self.invalidate_grants()

    def _vr_hold(self):
        if self.vr_clutch:
            self.lifecycle.hold_stream(range(5))
            self.accepted[:5] = self.pulses(self.lifecycle.hardware.commanded)[:5]
        self.vr_clutch = 0

    def expire_vr(self, now):
        if self.vr_clutch and now >= self.vr_until:
            self._vr_hold()
            self.last_result = 'VR input expired; held last commanded PWM'
        if self.gripper_until and now >= self.gripper_until:
            self._hold_gripper()

    def _hold_gripper(self):
        if self.gripper_until:
            self.lifecycle.hold_stream((5,))
            self.accepted[5] = self.joints[5].pulse_for_angle(self.lifecycle.hardware.commanded[5])
        self.gripper_until = 0.0

    def gripper_open(self):
        return self.cradle[5] if self.cradle[5] != GRIPPER_CLOSED_US else self.bounds[5][0]

    def _gripper_target(self, packet):
        value = packet.get('gripper_us')
        if packet.get('gripper_active') is not True:
            return None
        low, high = sorted((self.gripper_open(), GRIPPER_CLOSED_US))
        if type(value) not in (int, float) or low == high or not low <= value <= high:
            raise ValueError(f'Gripper target requires a calibrated pulse between {low:g} and {high:g} us')
        return value

    def _apply_gripper_target(self, value, now):
        if value is None:
            self._hold_gripper()
            return
        self.accepted[5] = value
        self.gripper_until = now + min(.24, self.lifecycle.config['command_timeout_sec'])

    def _vr_stream(self, packet, now, age):
        if (self.owner_kind != 'vr' or self.owner != self.session or self.lifecycle.state != State.TELEOPERATION):
            raise ValueError('VR stream needs an enabled arm session')
        if self.return_state == 'returning' or self.cartesian.moving or self.taught.moving:
            raise ValueError('Pose movement must finish or be stopped before using VR controls')
        value = self._gripper_target(packet)
        if packet['action'] == 'vr_gripper':
            self._apply_gripper_target(value, now)
            if value is not None:
                self.lifecycle.command(self.lifecycle.names, self._angles(self.accepted), now, age)
            return
        grip = packet.get('clutch')
        if type(grip) is not int or not 0 < grip <= 2**63-1:
            raise ValueError('Invalid VR grip reference')
        if packet['action'] == 'vr_stream_hold':
            if grip >= self.vr_stream_id:
                self._vr_hold()
                self.vr_stream_id = grip
                self.lifecycle.renew_command(now, age)
            return
        if grip < self.vr_stream_id or (grip == self.vr_stream_id and not self.vr_clutch):
            raise ValueError('Grip ended or expired; release and squeeze again')
        delta = packet.get('pulse_us')
        if (not isinstance(delta, list) or len(delta) != 6 or
                any(type(value) not in (int, float) or not -1000 <= value <= 1000 for value in delta)):
            self._vr_hold()
            raise ValueError('Invalid VR displacement; prior PWM held')
        if grip > self.vr_stream_id:
            # Capture on the robot, independent of feedback and acknowledgement latency.
            self._vr_hold()
            self.vr_reference = self.pulses(self.lifecycle.hardware.commanded)
            self.validate(self.vr_reference, 'VR grip start')
            if not self.lifecycle.hardware.estimate_valid:
                raise ValueError('Arm commanded pose is unavailable')
            self.vr_clutch = self.vr_stream_id = grip
            self.return_state = 'idle'
            self.accepted[:5] = self.vr_reference[:5]
            self.lifecycle.renew_command(now, 0)
        else:
            pulses = [max(lo, min(hi, origin + change))
                      for (lo, hi), origin, change in zip(self.bounds, self.vr_reference, delta)]
            self.accepted[:5] = pulses[:5]
        self._apply_gripper_target(value, now)
        self.lifecycle.command(self.lifecycle.names, self._angles(self.accepted), now, age)
        self.vr_samples += 1
        # Transport freshness uses the window's issue timestamp; motion expiry uses
        # the most recent admitted sample and is independent of ordinary heartbeats.
        self.vr_until = now + min(.24, self.lifecycle.config['command_timeout_sec'])
        self.last_result = 'VR grip active'

    def _vr_command(self, action, packet, now, age):
        if self.owner_kind != 'vr' or not self.owner or self.owner != self.session:
            raise ValueError('VR streaming requires explicit VR session ownership')
        if self.return_state == 'returning' or self.cartesian.moving or self.taught.moving:
            raise ValueError('Finish or stop the active motion before using the VR grip')
        if action == 'vr_hold':
            self._vr_hold()
            self.lifecycle.renew_command(now, age)
            return
        if action == 'vr_begin':
            seed = packet.get('pulse_us')
            self.validate(seed)
            if (self.vr_clutch or not self.lifecycle.settled_at(self._angles(self.accepted)) or
                    seed != self.pulses(self.lifecycle.hardware.commanded)):
                raise ValueError('VR grip requires the latest settled commanded reference')
            self.vr_clutch = packet['sequence']
            self.return_state = 'idle'
            self.lifecycle.renew_command(now, age)
        else:
            clutch = packet.get('clutch')
            if not self.vr_clutch or type(clutch) is not int or clutch != self.vr_clutch:
                raise ValueError('VR target has no current grip reference')
            pulses = packet.get('pulse_us')
            try:
                self.validate(pulses)
                pulses = [*pulses[:5], self.accepted[5]]
                self.lifecycle.command(self.lifecycle.names, self._angles(pulses), now, age)
            except (ValueError, TypeError):
                if self.lifecycle.state == State.TELEOPERATION:
                    self._vr_hold()
                raise
            self.accepted = list(pulses)
        self.vr_until = now - age + min(.24, self.lifecycle.config['command_timeout_sec'])

    def invalidate_grants(self):
        self.grants.clear()
        self.stream_windows.clear()
        self.stream_window = ''

    def open_session(self, session):
        if session == self.session:
            return
        if self.owner or self.activation_session or self.subsystems.drive_owner:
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
        grant = dict(version=2, epoch=self.epoch, session=self.session, authorization=token)
        if self.owner_kind == 'vr' and self.owner == self.session:
            self.stream_windows = {key: issued for key, issued in self.stream_windows.items()
                                   if 0 <= now-issued < self.grant_lifetime}
            if now-self.stream_windows.get(self.stream_window, float('-inf')) >= .07:
                self.stream_window = uuid.uuid4().hex
                self.stream_windows[self.stream_window] = now
            grant['stream_window'] = self.stream_window
        return grant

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
        streaming = action in ('vr_stream', 'vr_stream_hold', 'vr_gripper')
        self.prune_grants(now)
        issued = self.stream_windows.get(token) if streaming else self.grants.pop(token, None)
        if streaming and (issued is None or not 0 <= now-issued < self.grant_lifetime):
            self.vr_rejected += 1
            raise ValueError('VR stream window expired; waiting for a fresh permit')
        if issued is None:
            raise ValueError('expired, replayed or unauthorized desktop PWM grant')
        self.sequence = seq
        # Cap the lifetime against the Pi monotonic watchdog. No wall-clock input.
        age = now - issued
        if self.owner and self.lifecycle.state != State.TELEOPERATION:
            self.clear_owner()
        if self.owner and self.lifecycle.teleop_expired(now):
            raise ValueError('desktop command watchdog expired; wait for hold and explicitly enable')
        self.expire_vr(now)
        calibration = action in ('cal_begin', 'cal_step', 'cal_min', 'cal_max', 'cal_save', 'cal_save_open', 'cal_cancel')
        if self.joint_ranges.active and not calibration and action not in ('all_hold', 'enable', 'heartbeat'):
            raise ValueError('Finish or cancel individual joint calibration first')
        if streaming:
            try:
                self._vr_stream(packet, now, age)
            except ValueError:
                self.vr_rejected += 1
                raise
            return action
        if action == 'all_hold':
            self.all_hold(now)
        elif action == 'drive_enable':
            if self.subsystems.mobile:
                if packet.get('supported') is not True:
                    raise ValueError('Confirm the arm is physically supported in its cradle before driving')
                if not self.arm_stowed_for_drive():
                    raise ValueError('Return the arm to its configured cradle and support it before driving')
            self.subsystems.enable_drive(session, now, self.arm_held_for_drive())
            self.invalidate_grants()
        elif action == 'drive_target':
            self.subsystems.drive(session, packet.get('chassis_velocity'), now, age)
        elif action == 'drive_hold':
            self.subsystems.release_drive_grip(session, now)
            self.invalidate_grants()
        elif action == 'activate':
            self.subsystems.require_arm()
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
            self.subsystems.arm_enabled()
            self.invalidate_grants()
        elif action == 'enable':
            self.subsystems.require_arm()
            if self.owner or self.lifecycle.state != State.READY:
                raise ValueError('desktop PWM enable requires an unowned READY arm')
            if not self.lifecycle.hardware.estimate_valid:
                raise ValueError('desktop PWM enable requires valid commanded position feedback')
            current = self.pulses(self.lifecycle.hardware.commanded)
            self.validate(current)
            owner_kind = packet.get('owner_kind', 'desktop') or 'desktop'
            if owner_kind not in ('desktop', 'vr'):
                raise ValueError('Unknown desktop owner kind')
            if self.joint_ranges.active and owner_kind != 'desktop':
                raise ValueError('Resume or cancel individual joint calibration from the desktop')
            self.lifecycle.request('enable', now)
            self.vr_profile_label = 'current'
            profile = self.lifecycle.config.get('vr_profile')
            if self.prototype_motion:
                self.lifecycle.set_stream_limits(self.prototype_motion['limits'])
                self.vr_profile_label = 'prototype'
            elif owner_kind == 'vr' and profile:
                if self.lifecycle.hardware.mock or profile['approved']:
                    self.lifecycle.set_stream_limits(profile['limits'])
                    self.vr_profile_label = profile['name']
                else:
                    self.vr_profile_label = 'current (faster profile unreviewed)'
            self.owner = session
            self.owner_kind = owner_kind
            self.activation_session = ''
            self.subsystems.arm_enabled()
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
        elif action in ('vr_begin', 'vr_target', 'vr_hold'):
            self._vr_command(action, packet, now, age)
        elif action in ('teach_pose', 'play_pose'):
            self.taught.command(action, packet, now, age)
            if action == 'play_pose':
                self.gripper_until = 0.0
        elif action in ('cartesian_preview', 'cartesian_execute'):
            if self.owner_kind != 'desktop' or self.owner != session or self.lifecycle.state != State.TELEOPERATION:
                raise ValueError('Cartesian control requires explicit desktop ownership')
            if self.taught.moving:
                raise ValueError('Stop or complete taught pose playback first')
            if action == 'cartesian_preview':
                self.cartesian.preview(packet, now)
            else:
                self.cartesian.execute(packet, now, age)
                if self.cartesian.moving:
                    self.return_state = 'idle'
        elif action == 'target':
            if self.owner_kind != 'desktop' or self.owner != session or self.lifecycle.state != State.TELEOPERATION:
                raise ValueError('desktop PWM target has no active ownership')
            if self.return_state == 'returning':
                raise ValueError('Stop or disable the cradle return before changing targets')
            if self.cartesian.moving:
                raise ValueError('Stop or complete the Cartesian move before changing targets')
            if self.taught.moving:
                raise ValueError('Stop or complete taught pose playback before changing targets')
            pulses = packet.get('pulse_us')
            try:
                self.validate(pulses)
                angles = self._angles(pulses)
            except (ValueError, TypeError) as exc:
                self.lifecycle.fault('INVALID_PWM', f'{exc}; holding prior PWM')
                self.clear_owner()
                self.invalidate_grants()
                raise
            self.lifecycle.command(self.lifecycle.names, angles, now, age)
            self.accepted = list(pulses)
            self.return_state = 'idle'
            self.cartesian.clear()
        elif calibration:
            self.joint_ranges.command(self, action, packet, now, age)
        elif action == 'combined':
            raise ValueError('COMBINED is reserved and disabled')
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
        calibration, bounds = self.joint_ranges.snapshot(self)
        subsystems = self.subsystems.snapshot()
        subsystems['drive_pose_ready'] = not self.subsystems.mobile or self.arm_stowed_for_drive()
        profile = self.lifecycle.config.get('prototype_motion')
        return dict(protocol_version=2, connection_session=self.session, owner=self.owner, minimum_us=[lo for lo, _ in bounds],
                    subsystems=subsystems,
                    vr_supported=True, vr_stream_supported=True, owner_kind=self.owner_kind, vr_clutch=self.vr_clutch,
                    vr_sequence=self.sequence, vr_samples=self.vr_samples, vr_rejected=self.vr_rejected,
                    vr_profile=self.vr_profile_label,
                    wrist_roll_configured=bool(profile and 'roll_gain' in profile),
                    wrist_roll_gain_us_degree=profile.get('roll_gain', 5) if profile else 5,
                    return_speed_us_s=self.return_speed,
                    maximum_us=[hi for _, hi in bounds], accepted_us=self.accepted,
                    joint_calibration=calibration,
                    gripper_open_us=self.gripper_open(), gripper_closed_us=GRIPPER_CLOSED_US,
                    reference_us=self.cradle,
                    cradle_return_supported=True, cradle_return_state=self.return_state,
                    cradle_return_sequence=self.return_sequence, cradle_return_block=self.return_block(),
                    cradle_return_progress=progress,
                    cradle_return_step=self.return_index + 1, cradle_return_steps=len(self.return_waypoints) + 1,
                    commanded_us=self.pulses(snapshot['commanded']) if snapshot['commanded_valid'] else [],
                    estimated_us=self.pulses(snapshot['estimated']) if snapshot['estimated_valid'] and snapshot['commanded_valid'] else [],
                    cartesian=self.cartesian.snapshot(snapshot), taught_poses=self.taught.snapshot(), result=self.last_result)
