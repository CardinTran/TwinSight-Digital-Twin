"""Exclusive robot-side supervisor. Does not own or publish to a hardware driver."""
from enum import Enum


class Mode(str, Enum):
    ALL_HOLD = 'ALL_HOLD'
    ARM_ONLY = 'ARM_ONLY'
    DRIVE_ONLY = 'DRIVE_ONLY'
    COMBINED = 'COMBINED'


class SubsystemModes:
    def __init__(self, chassis=None, mobile=None):
        self.mode = Mode.ALL_HOLD
        self.chassis = chassis
        self.mobile = mobile
        self.drive_owner = ''
        self.chassis_distance = 0.0

    def require_arm(self):
        if self.mode == Mode.DRIVE_ONLY or (self.mobile and not self.mobile.confirm_hold()):
            raise ValueError('Stop the chassis and confirm ALL_HOLD before enabling the arm')

    def arm_enabled(self):
        self.require_arm()
        self.mode = Mode.ARM_ONLY

    def arm_held(self):
        if self.mode == Mode.ARM_ONLY:
            self.mode = Mode.ALL_HOLD

    def enable_drive(self, owner, now, arm_held):
        if self.chassis is None:
            raise ValueError('Physical chassis drive is disabled in this deployment')
        if self.mode != Mode.ALL_HOLD or not arm_held:
            raise ValueError('Stop the arm and confirm ALL_HOLD before enabling the chassis')
        if self.chassis.enabled or any(self.chassis.velocity):
            raise ValueError('Chassis zero/disabled state is not confirmed')
        if self.mobile:
            self.mobile.start_drive()
        self.chassis.enable(True, now, now)
        self.drive_owner = owner
        self.mode = Mode.DRIVE_ONLY

    def drive(self, owner, values, now, age):
        if self.mode != Mode.DRIVE_ONLY or owner != self.drive_owner:
            raise ValueError('Chassis target requires explicit DRIVE_ONLY ownership')
        if not isinstance(values, list) or any(type(value) not in (float, int) for value in values):
            self.hold_drive('stopped invalid-command')
            raise ValueError('Chassis target must contain numeric velocities')
        if self.mobile and (len(values) != 3 or values[1:] != [0, 0]):
            self.hold_drive('stopped: mobile demo permits forward/backward only')
            raise ValueError('Only forward/backward chassis motion is enabled')
        if self.mobile:
            limit = self.chassis.maximum[0]
            if abs(values[0]) <= limit + 1e-7:  # Unity's float32 representation of the advertised cap.
                values = [max(-limit, min(limit, values[0])), 0., 0.]
        # The authorization grant uses the Pi's monotonic timer. The guard gets
        # that same clock for its source, receive and enable-boundary checks.
        try:
            self.chassis.command(values, now, now, now-age)
            if not any(values):
                self.chassis.velocity = self.chassis.target
        except (ValueError, TypeError, OverflowError):
            self.hold_drive('stopped invalid-command')
            raise ValueError('Chassis target rejected by base guard') from None

    def release_drive_grip(self, owner, now):
        if self.mode != Mode.DRIVE_ONLY or owner != self.drive_owner:
            raise ValueError('Wheel grip release requires DRIVE_ONLY ownership')
        # Apply zero immediately without clearing drive permission. The next
        # clutch must use commands issued after this new guard boundary.
        self.chassis.enable(True, now, now)
        self.chassis.status = 'enabled, grip released'

    def hold_drive(self, reason='stopped supervisor hold'):
        if self.chassis is not None:
            self.chassis.stop(reason)
        self.drive_owner = ''
        if self.mode == Mode.DRIVE_ONLY:
            self.mode = Mode.ALL_HOLD

    def tick(self, now, dt, arm_held):
        if self.mode != Mode.DRIVE_ONLY:
            if self.mobile:
                self.mobile.confirm_hold()
            return
        if not arm_held or (self.mobile and not self.mobile.fresh()):
            self.hold_drive('stopped: arm hold or wheel acknowledgement unavailable')
            return
        velocity = self.chassis.tick(now, dt)
        # The mobile launch has no measured odometry. Integrate only while
        # the UART receiver reports nonzero output (or in the ROS mock).
        if not self.mobile or (not self.mobile.zero and getattr(self.mobile, 'test_motor', None) is None):
            self.chassis_distance += velocity[0] * min(dt, .1)
        if not self.chassis.enabled:
            self.hold_drive(self.chassis.status)

    def snapshot(self):
        ack_fresh = bool(self.mobile and self.mobile.fresh())
        return dict(mode=self.mode.value, drive_available=self.chassis is not None,
                    hold_confirmed=self.mode == Mode.ALL_HOLD and (not self.mobile or
                        (ack_fresh and self.mobile.zero and self.mobile.gate.mode == 'arm')),
                    drive_confirmed=not self.mobile or (ack_fresh and self.mobile.zero),
                    drive_owner=self.drive_owner,
                    wheel_output=('UART command zero' if self.mobile.zero else 'UART command nonzero') if ack_fresh
                        else 'UART acknowledgement stale' if self.mobile else
                        ('Simulated command nonzero' if any(self.chassis.velocity) else 'Simulated command zero')
                        if self.chassis else 'No wheel receiver',
                    chassis_distance_m=self.chassis_distance,
                    max_forward_m_s=self.chassis.maximum[0] if self.mobile else .05,
                    wheel_duty_pct=getattr(self.mobile, 'duties', None),
                    wheel_test_motor=getattr(self.mobile, 'test_motor', None) or 0,
                    chassis_state=self.chassis.status if self.chassis else 'inhibited (real drive unavailable)',
                    chassis_velocity=self.chassis.velocity if self.chassis else (0.0, 0.0, 0.0))
