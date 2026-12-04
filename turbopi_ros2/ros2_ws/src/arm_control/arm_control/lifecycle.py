"""Robot-side lifecycle authority, independent of ROS/Unity and real hardware.

Named trajectory completion means command completion. Hobby PWM servos do not
provide measured arrival. Support is an operator declaration, never inferred
from commanded angles. Every public request is checked against this authority.
"""

import json
import math
from enum import Enum

from .trajectory import JointTrajectory, StreamingMotion, finite_vector
from .pca9685_driver import HardwareError


class State(str, Enum):
    UNKNOWN = 'UNKNOWN'
    PARKED = 'PARKED'
    INITIALIZING = 'INITIALIZING'
    PREFLIGHT_CHECK = 'PREFLIGHT_CHECK'
    SERVO_ENABLING = 'SERVO_ENABLING'
    HOMING = 'HOMING'
    READY = 'READY'
    TELEOPERATION = 'TELEOPERATION'
    PARKING = 'PARKING'
    SHUTTING_DOWN = 'SHUTTING_DOWN'
    FAULT = 'FAULT'
    POWER_OFF = 'POWER_OFF'


def load_lifecycle_config(path, joints):
    with open(path, encoding='utf-8') as stream:
        config = json.load(stream)
    validate_config(config, joints)
    return config


def validate_config(config, joints):
    names = list(joints)
    units = {getattr(joint, 'coordinate_units', 'rad') for joint in joints.values()}
    if config.get('schema_version') != 1 or config.get('model_id') != 'TwinSightRoboticArm-CAD-v1' or units != {config.get('units')}:
        raise ValueError('lifecycle requires schema1, matching model_id and matching controller units')
    if config.get('joint_names') != names:
        raise ValueError('lifecycle joint names/order must match calibrated robot')
    for flag in ('simulation_only', 'physically_verified', 'hardware_commissioned', 'activation_validated'):
        if type(config.get(flag)) is not bool:
            raise ValueError(f'{flag} must be boolean')
    profiles = config.get('profiles', {})
    if set(profiles) != {'PARK', 'HOME', 'TEST'}:
        raise ValueError('complete PARK/HOME/TEST profiles required')
    for profile, values in profiles.items():
        finite_vector(values, len(names), profile)
        for name, angle in zip(names, values):
            joints[name].pulse_for_angle(angle)
    for field in ('max_velocity_rad_s', 'max_acceleration_rad_s2'):
        values = finite_vector(config.get(field), len(names), field)
        if any(value <= 0 for value in values):
            raise ValueError('positive motion limits required')
    if any(v > joints[name].max_velocity_rad_s for name, v in zip(names, config['max_velocity_rad_s'])):
        raise ValueError('lifecycle velocity exceeds servo calibration velocity limit')
    for field in ('min_trajectory_duration_sec', 'command_timeout_sec', 'feedback_timeout_sec', 'operator_timeout_sec'):
        value = config.get(field)
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'{field} must be positive and finite')
    if not math.isfinite(config.get('trajectory_timeout_scale', 0)) or config['trajectory_timeout_scale'] <= 1:
        raise ValueError('timeout scale must exceed one')
    power = config.get('power')
    if not isinstance(power, dict):
        raise ValueError('power requirements object required')
    for key in ('require_voltage', 'require_current'):
        if type(power.get(key)) is not bool:
            raise ValueError('power requirement flags must be boolean')
    for key in ('voltage_min_v', 'current_max_a'):
        value = power.get(key)
        if value is not None and (type(value) not in (int, float) or not math.isfinite(value) or value <= 0):
            raise ValueError('configured power thresholds must be positive or unavailable/null')
    return config


class ArmLifecycle:
    MOVING = {State.HOMING, State.PARKING}
    def __init__(self, joints, hardware, config, *, stop_base=None, collision_check=None):
        validate_config(config, joints)
        self.joints, self.names, self.hardware, self.config = joints, list(joints), hardware, config
        self.stop_base = stop_base or (lambda reason: None)
        self.collision_check = collision_check
        self.state = State.UNKNOWN
        self.operation_id = 0
        self.operation = ''
        self.progress = 0.0
        self.command_complete = False
        self.physical_arrival_verified = False
        self.support_confirmed = False
        self.position_known = False
        self.reference = []
        self.requested = []
        self.fault_code = self.fault_reason = ''
        self.trajectory = None
        self.now = self.last_tick = None
        self.last_command_at = self.last_operator_at = None
        self.communication_ok = True
        self.injected_communication_loss = False
        self.shutdown_pending = False
        self.last_reason = 'Physical configuration unknown; confirm supported PARK before initialization'
        self._teleop_start = self._teleop_goal = None
        self._teleop_started = 0
        self._stream = None

    def _time(self, now):
        if not math.isfinite(now) or (self.now is not None and now < self.now):
            raise ValueError('lifecycle time must be finite and monotonic')
        self.now = now

    def heartbeat(self, now):
        self._time(now)
        self.last_operator_at = now
        self.communication_ok = True

    def _operation(self, name, now):
        self.operation_id += 1
        self.operation, self.progress = name, 0.0
        self.command_complete = self.physical_arrival_verified = False
        self.heartbeat(now)
        return self.operation_id

    def allowed_actions(self):
        table = {
            State.UNKNOWN: ['confirm_parked'],
            State.PARKED: ['initialize', 'confirm_parked', 'shutdown'],
            State.READY: ['enable', 'home', 'park', 'shutdown', 'disable'],
            State.TELEOPERATION: ['disable', 'park', 'shutdown'],
            State.PARKING: ['confirm_support'] if self.command_complete else ['cancel'],
            State.HOMING: ['cancel'],
            State.INITIALIZING: ['cancel'], State.PREFLIGHT_CHECK: ['cancel'],
            State.SERVO_ENABLING: ['cancel'], State.SHUTTING_DOWN: ['confirm_support', 'cancel'],
            State.FAULT: ['reset_fault', 'confirm_support'], State.POWER_OFF: ['confirm_parked']
        }
        return list(table[self.state])

    def request(self, action, now):
        self._time(now)
        if action == 'reset': action = 'reset_fault'
        if action not in self.allowed_actions():
            raise ValueError(f'{action} is not allowed in {self.state.value}')
        if action == 'confirm_parked':
            if self.hardware.outputs_enabled:
                raise ValueError('confirm_parked cannot replace an active pose; park and confirm support')
            self.reference = list(self.config['profiles']['PARK'])
            self.position_known = self.support_confirmed = True
            self.hardware.supported = True
            if self.hardware.mock:
                self.hardware.actual = list(self.reference)
            self.state = State.PARKED
            self.last_reason = 'Operator confirmed known PARK configuration and mechanical support'
            self.heartbeat(now)
        elif action == 'initialize':
            self._operation('initialize', now)
            self.stop_base('initializing arm')
            self.state = State.INITIALIZING
        elif action == 'home':
            self._operation('home', now)
            self.stop_base('homing arm')
            self._start_trajectory('HOME', State.HOMING, now)
        elif action == 'enable':
            if not self.hardware.outputs_enabled or not self.position_known:
                raise ValueError('outputs and known starting configuration required')
            self._check_power()
            self.state = State.TELEOPERATION
            self.trajectory = None
            self._stream = StreamingMotion(self.hardware.commanded,self.config['max_velocity_rad_s'],
                self.config['max_acceleration_rad_s2'],[j.min_angle_rad for j in self.joints.values()],
                [j.max_angle_rad for j in self.joints.values()])
            self.last_command_at = now
            self.heartbeat(now)
            self.last_reason = 'Teleoperation explicitly enabled'
        elif action == 'disable':
            self._teleop_start = self._teleop_goal = None
            self.trajectory = None
            self._stream = None
            self.hardware.hold()
            self.stop_base('teleoperation disabled')
            self.state = State.READY
            self.last_reason = 'Teleoperation disabled; prior validated PWM held'
        elif action in ('park', 'shutdown'):
            self._operation(action, now)
            self.stop_base(action)
            self._teleop_start = self._teleop_goal = None
            self.shutdown_pending = action == 'shutdown'
            if self.state == State.PARKED:
                self.state = State.SHUTTING_DOWN
            else:
                self._start_trajectory('PARK', State.PARKING, now)
        elif action == 'confirm_support':
            if self.state == State.FAULT:
                self.hardware.supported = self.support_confirmed = True
                self.hardware.release(supported=True)
                self.position_known = False
                self.reference = []
                self.last_reason = 'Fault support explicitly confirmed; PWM released; reset and reconfirm actual PARK'
                return self.operation_id
            if not self.command_complete or self.operation not in ('park', 'shutdown'):
                raise ValueError('PARK command trajectory must complete before support confirmation')
            self.support_confirmed = self.position_known = True
            self.hardware.supported = True
            self.reference = list(self.config['profiles']['PARK'])
            self.state = State.SHUTTING_DOWN if self.shutdown_pending else State.PARKED
            self.last_reason = 'Operator confirmed mechanical support at PARK'
        elif action == 'cancel':
            self.fault('OPERATION_CANCELLED', 'Initialization/trajectory cancelled; inspect and reconfirm support')
        elif action == 'reset_fault':
            blocked = self.fault_reset_block(now)
            if blocked:
                raise ValueError(blocked)
            holding = self.hardware.outputs_enabled
            self.fault_code = self.fault_reason = ''
            self.trajectory = None
            self.requested = []
            if holding:
                self.state = State.READY
                self.last_reason = 'Fault reset; prior commanded PWM held; explicitly enable to move'
            else:
                self.state = State.UNKNOWN
                self.position_known = self.support_confirmed = False
                self.reference = []
                self.last_reason = 'Fault reset; confirm supported cradle before initialization'
        return self.operation_id

    def fault_reset_block(self, now):
        if self.state != State.FAULT:
            return 'Arm is not faulted'
        if not self.communication_ok or self.injected_communication_loss:
            return 'Recover controller communication before reset'
        if self.hardware.fail_initialize or self.hardware.fail_write or self.hardware.missing_feedback:
            return 'Controller or feedback fault is still active'
        try:
            self._check_power()
            self._check_measured_feedback()
            if self.hardware.outputs_enabled:
                trusted = (self.config['units'] == 'pwm_delta_us' and
                           self.fault_code in ('OPERATOR_STOP', 'INVALID_PWM', 'INVALID_COMMAND') and
                           self.position_known and self.hardware.initialized and
                           self.hardware.outputs_known and self.hardware.estimate_valid and
                           now is not None and self.hardware.last_feedback_at is not None and
                           0 <= now-self.hardware.last_feedback_at <= self.config['feedback_timeout_sec'])
                if not trusted:
                    return 'PWM or position untrusted. Secure the arm and follow supported recovery before reset.'
                self.hardware.validate_angles(self.hardware.commanded)
        except (HardwareError, ValueError, OSError) as exc:
            return str(exc)
        return ''

    def _preflight(self):
        validate_config(self.config, self.joints)
        if not self.position_known or not self.support_confirmed or not self.reference:
            raise ValueError('supported known PARK configuration required')
        if not self.hardware.mock:
            if self.config['simulation_only'] or not self.config['physically_verified']:
                raise ValueError('simulation-only/unverified named profiles cannot drive real hardware')
            if not self.config['hardware_commissioned'] or not self.config['activation_validated']:
                raise ValueError('hardware commissioning and supported activation procedure are unverified')
            if any(not joint.verified for joint in self.joints.values()):
                raise ValueError('all six physical servo calibrations must be verified')
        self.hardware.validate_angles(self.reference)
        self._check_power()
        self._check_measured_feedback()

    def _check_measured_feedback(self):
        if self.hardware.feedback.measured_available and not self.hardware.position_snapshot(self.now, self.config['feedback_timeout_sec'])['measured_valid']:
            raise HardwareError('Measured joint feedback invalid or stale; blocking new motion')

    def _check_power(self):
        power = self.hardware.power.read()
        if power['supply_known'] and not power['supply_enabled']:
            raise HardwareError('servo supply is known disabled/lost')
        requirements = self.config['power']
        if requirements['require_voltage'] and not power['voltage_available']:
            raise HardwareError('required voltage monitoring unavailable')
        if requirements['require_current'] and not power['current_available']:
            raise HardwareError('required current monitoring unavailable')
        for field, available, threshold, below in (
            ('voltage_v', 'voltage_available', requirements['voltage_min_v'], True),
            ('current_a', 'current_available', requirements['current_max_a'], False)
        ):
            value = power[field]
            if power[available] and (not isinstance(value, (int, float)) or not math.isfinite(value)):
                raise HardwareError('invalid power telemetry')
            if power[available] and threshold is not None and (value < threshold if below else value > threshold):
                raise HardwareError('power telemetry outside commissioned limits')
        if power['undervoltage'] or power['overcurrent']:
            raise HardwareError('power interface reports undervoltage or overcurrent')

    def _start_trajectory(self, profile, state, now):
        if not self.position_known or not self.hardware.commanded:
            raise ValueError('cannot move from an unknown configuration')
        self.hardware.validate_angles(self.config['profiles'][profile])
        self.trajectory = JointTrajectory(
            self.hardware.commanded, self.config['profiles'][profile], self.config['max_velocity_rad_s'],
            self.config['max_acceleration_rad_s2'], started=now,
            minimum_duration=self.config['min_trajectory_duration_sec'],
            timeout_scale=self.config['trajectory_timeout_scale'], collision_check=self.collision_check)
        self.requested = list(self.config['profiles'][profile])
        self.support_confirmed = self.hardware.supported = False
        self.command_complete = False
        self.state = state

    def command(self, names, values, now, age=0.0):
        self._time(now)
        if self.state != State.TELEOPERATION:
            raise ValueError('robot lifecycle is not TELEOPERATION; motion request rejected')
        if self.trajectory is not None:
            raise ValueError('stop the active setpoint trajectory before streaming another target')
        target = list(self.hardware.commanded)
        try:
            if not names or len(names) != len(values) or len(set(names)) != len(names):
                raise ValueError('matching nonempty unique joint names required')
            for name, value in zip(names, values):
                if name not in self.names: raise ValueError('unknown joint')
                target[self.names.index(name)] = value
            self.hardware.validate_angles(target)
            if not math.isfinite(age) or age < 0 or age >= self.config['command_timeout_sec']:
                raise ValueError('invalid or stale command age')
            if self.collision_check and not self.collision_check(target):
                raise ValueError('preliminary collision rejection')
        except (ValueError, TypeError):
            self.fault('INVALID_COMMAND', 'Invalid teleoperation command; holding prior PWM')
            raise
        self.requested = target
        self._stream.retarget(target)
        self.renew_command(now, age)

    def renew_command(self, now, age):
        """Renew an authorized stream without changing its target."""
        if self.state != State.TELEOPERATION or not 0 <= age < self.config['command_timeout_sec']:
            raise ValueError('inactive or expired teleoperation lease')
        self.last_command_at = now-age
        self.heartbeat(now)

    def teleop_expired(self, now):
        return self.last_command_at is None or now-self.last_command_at >= self.config['command_timeout_sec']

    def hold_stream(self, channels=range(6)):
        """Cancel the current streaming target without releasing PWM or renewing its lease."""
        if self.state != State.TELEOPERATION or self._stream is None or self.trajectory is not None:
            raise ValueError('Streaming hold requires a live streaming controller')
        held = list(self.hardware.commanded)
        for channel in channels:
            self._stream.position[channel] = self._stream.target[channel] = held[channel]
            self._stream.velocity[channel] = 0.0
        self.requested = list(self._stream.target)
        self.hardware.hold()

    def set_stream_limits(self, limits):
        """Install the reviewed VR limits on a newly enabled stream only."""
        self._stream.maximum_velocity = [limit[0] for limit in limits]
        self._stream.acceleration = [limit[1] for limit in limits]

    def update_stream_position_limits(self, joint):
        if self._stream is not None:
            self._stream.minimum[joint.channel] = joint.min_angle_rad
            self._stream.maximum[joint.channel] = joint.max_angle_rad

    def move_setpoint(self, target, now, age, maximum_velocity, limits=None):
        """Run one smooth leg under the active teleoperation lease."""
        self._time(now)
        if self._stream is None or not self.settled_at(self._stream.target) or self.teleop_expired(now):
            raise ValueError('setpoint motion requires a settled, enabled arm and live lease')
        if not math.isfinite(maximum_velocity) or maximum_velocity <= 0:
            raise ValueError('setpoint velocity must be positive and finite')
        self.hardware.validate_angles(target)
        if limits is None:
            limits = zip(self.config['max_velocity_rad_s'], self.config['max_acceleration_rad_s2'])
        velocity, acceleration = zip(*[(min(v, maximum_velocity), a) for v, a in limits])
        trajectory = JointTrajectory(
            self.hardware.commanded, target, velocity, acceleration,
            started=now, minimum_duration=self.config['min_trajectory_duration_sec'],
            timeout_scale=self.config['trajectory_timeout_scale'], collision_check=self.collision_check)
        self.renew_command(now, age)
        self.requested = list(target)
        self.trajectory = trajectory
        self._trajectory_elapsed = 0.0

    def settled_at(self, target):
        """True for the last written controller setpoint at rest, without encoders."""
        return (self.state == State.TELEOPERATION and self._stream is not None and self.trajectory is None and
                self.hardware.estimate_valid and len(target) == len(self.hardware.commanded) and
                all(abs(a - b) <= 1e-6 for a, b in zip(target, self.hardware.commanded)) and
                all(abs(v) <= 1e-6 for v in self._stream.velocity))

    def fault(self, code, reason, *, invalidate_position=False):
        if self.trajectory: self.trajectory.cancel()
        self.trajectory = None
        self._teleop_start = self._teleop_goal = None
        self._stream = None
        self.state = State.FAULT
        self.fault_code, self.fault_reason = str(code), str(reason)
        self.last_reason = str(reason)
        self.hardware.hold()
        self.stop_base(str(reason))
        if invalidate_position:
            self.position_known = self.support_confirmed = False
            self.hardware.estimate_valid = False
            self.reference = []

    def stop(self, reason='Operator stop'):
        if self.state == State.FAULT:
            self.stop_base(self.fault_reason)
            return
        if self.state in {State.UNKNOWN, State.PARKED, State.POWER_OFF} and not self.hardware.outputs_enabled:
            self.stop_base(reason)
            self.last_reason = reason + '; arm already inactive'
            return
        self.fault('OPERATOR_STOP', reason)

    def release_outputs(self):
        if self.state != State.PARKED or not self.support_confirmed:
            raise ValueError('output release requires confirmed mechanical support in PARKED')
        self.hardware.release(supported=True)

    def restart(self):
        # Software has no authority to retain a physical-position claim across a restart.
        self.fault('CONTROLLER_RESTART', 'Unexpected controller restart; configuration unknown', invalidate_position=True)

    def tick(self, now):
        self._time(now)
        dt = 0.0 if self.last_tick is None else min(0.05, now-self.last_tick)
        self.last_tick = now
        try:
            self.hardware.tick(now, dt)
            # Holding states still depend on electrical power; READY is not a
            # reason to retain a position claim after an observed power loss.
            if self.hardware.outputs_enabled:
                self._check_power()
                self._check_measured_feedback()
                if self.hardware.last_feedback_at is None or now-self.hardware.last_feedback_at > self.config['feedback_timeout_sec']:
                    raise TimeoutError('controller/estimated feedback stale while holding')
                if self.injected_communication_loss:
                    raise TimeoutError('simulated controller communication loss')
            active = self.state in self.MOVING or self.state in {State.INITIALIZING, State.PREFLIGHT_CHECK, State.SERVO_ENABLING, State.TELEOPERATION}
            if active:
                self._check_power()
                if self.injected_communication_loss or not self.communication_ok or self.last_operator_at is None or now-self.last_operator_at > self.config['operator_timeout_sec']:
                    raise TimeoutError('operator communication heartbeat expired')
                if self.hardware.last_feedback_at is None or now-self.hardware.last_feedback_at > self.config['feedback_timeout_sec']:
                    raise TimeoutError('controller/estimated feedback stale')
                if self.hardware.insufficient_holding:
                    raise HardwareError('simulated holding capacity insufficient for configured gravitational load')
            if self.state == State.INITIALIZING:
                self._preflight()  # Validate before opening/resetting the board.
                self.state = State.PREFLIGHT_CHECK; self.progress = 0.1
            elif self.state == State.PREFLIGHT_CHECK:
                self._preflight()
                self.hardware.initialize(supported=self.support_confirmed)
                self.state = State.SERVO_ENABLING; self.progress = 0.2
            elif self.state == State.SERVO_ENABLING:
                self.hardware.activate(self.reference)
                self._start_trajectory('HOME', State.HOMING, now)
            elif self.state in self.MOVING:
                values = self.trajectory.sample(now)
                self.hardware.write(values)
                self.progress = self.trajectory.progress
                self.command_complete = self.trajectory.command_complete
                if self.command_complete:
                    if self.state == State.HOMING:
                        self.state = State.READY
                        self.last_reason = 'HOME command trajectory complete; physical arrival unverified without measurements'
                    else:
                        self.last_reason = 'PARK command trajectory complete; confirm mechanical support before release/shutdown'
            elif self.state == State.TELEOPERATION:
                if self.teleop_expired(now):
                    if (self.config['units'] == 'pwm_delta_us' and self.hardware.outputs_known and
                            self.hardware.outputs_enabled and self.hardware.estimate_valid and self.position_known):
                        self.request('disable', now)
                        self.last_reason = 'Desktop command watchdog expired; prior PWM held, explicit enable required'
                        return
                    raise TimeoutError('teleoperation command watchdog expired')
                if self.trajectory is not None:
                    trajectory = self.trajectory
                    self._trajectory_elapsed = min(self._trajectory_elapsed + dt, now-trajectory.started)
                    self.hardware.write(trajectory.sample(trajectory.started + self._trajectory_elapsed))
                    if trajectory.command_complete:
                        self._stream.position = list(self.hardware.commanded)
                        self._stream.retarget(self.hardware.commanded)
                        self.trajectory = None
                elif self._stream is not None:
                    command = self._stream.step(dt)
                    if self.collision_check and not self.collision_check(command):
                        raise ValueError('streaming path rejected by preliminary collision checker')
                    self.hardware.write(command)
            elif self.state == State.SHUTTING_DOWN:
                if not self.support_confirmed:
                    raise ValueError('shutdown cannot remove holding torque without confirmed support')
                self.hardware.release(supported=True)
                if self.hardware.power.switch_supported:
                    self.hardware.power.set_supply(False)
                self.hardware.close()
                power = self.hardware.power.read()
                self.command_complete = True; self.progress = 1.0
                self.state = State.POWER_OFF if power['supply_known'] and not power['supply_enabled'] else State.PARKED
                self.last_reason = 'Controlled shutdown complete; PWM off; ' + ('supply off observed' if self.state == State.POWER_OFF else 'servo supply remains unknown/on and is not controlled by PCA9685')
        except (ValueError, HardwareError, TimeoutError, OSError) as exc:
            power = self.hardware.power.read()
            lost = power['supply_known'] and not power['supply_enabled']
            self.fault('POWER_LOSS' if lost else 'CONTROLLER_FAULT', str(exc), invalidate_position=lost or not self.hardware.estimate_valid)

    def snapshot(self):
        position = self.hardware.position_snapshot(self.now,self.config['feedback_timeout_sec'])
        estimated = position['estimated'] or list(self.reference)
        source = position['source'] if position['commanded'] else 'operator_confirmed' if self.position_known else 'unknown'
        power = self.hardware.power.read()
        age = None if self.hardware.last_feedback_at is None or self.now is None else max(0.0, self.now-self.hardware.last_feedback_at)
        return dict(schema_version=1, state=self.state.value, mode='mock' if self.hardware.mock else 'real',
                    operation=self.operation, operation_id=self.operation_id, progress=self.progress,
                    command_complete=self.command_complete, physical_arrival_verified=self.physical_arrival_verified,
                    support_confirmed=self.support_confirmed, position_valid=self.position_known,
                    position_source=source, measured_available=position['measured_available'],
                    outputs_enabled=self.hardware.outputs_enabled,
                    outputs_known=self.hardware.outputs_known,
                    servo_power_known=power['supply_known'], servo_power_on=bool(power['supply_enabled']),
                    capabilities=self.hardware.capabilities(), power=power,
                    fault_code=self.fault_code, fault_reason=self.fault_reason, fault=self.fault_reason,
                    fault_reset_block=self.fault_reset_block(self.now) if self.state == State.FAULT else '',
                    simulated=self.hardware.mock, allowed_actions=self.allowed_actions(),
                    joint_names=list(self.names), requested=list(self.requested), commanded=position['commanded'],
                    estimated=estimated, measured=position['measured'], motion_enabled=self.state==State.TELEOPERATION,
                    feedback_age_sec=age, feedback_fresh=age is not None and age<=self.config['feedback_timeout_sec'],
                    requested_valid=bool(self.requested), commanded_valid=bool(position['commanded']) and self.hardware.estimate_valid,
                    estimated_valid=self.position_known, measured_valid=position['measured_valid'], reason=self.last_reason)
