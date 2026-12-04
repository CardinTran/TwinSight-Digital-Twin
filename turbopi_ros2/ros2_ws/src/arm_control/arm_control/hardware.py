"""Capability-aware adapter around the existing calibrated PCA/mock drivers.

PWM state, electrical supply state and measured joint feedback are separate.
Opening a real PCA resets its outputs, so opening is deferred until support is
confirmed. Closing the bus deliberately does not remove holding PWM.
"""

import math

from .pca9685_driver import PCA9685, HardwareError
from .mock_driver import MockDriver


class OptionalPowerInterface:
    """Implement read/set_supply only when the corresponding hardware exists."""
    switch_supported = False

    def read(self):
        return dict(supply_known=False, supply_enabled=None, voltage_available=False,
                    current_available=False, voltage_v=None, current_a=None,
                    undervoltage=False, overcurrent=False)

    def set_supply(self, enabled):
        raise HardwareError("servo supply switching is unavailable; PWM is not power switching")


class OptionalPositionInterface:
    """Provider read contract: positions[rad], monotonic stamp[sec], valid bool.

    Drivers with encoders override measured_available/read. An un-timestamped
    angle array can never establish fresh physical feedback.
    """
    measured_available = False

    def read(self):
        return None


class MockPowerInterface(OptionalPowerInterface):
    """Known simulated supply; no physical sensor/power-switch claim."""
    def __init__(self, switch_supported=False):
        self.switch_supported = switch_supported
        self.supply_enabled = True
        self.voltage_v = self.current_a = None
        self.undervoltage = self.overcurrent = False

    def read(self):
        return dict(supply_known=True, supply_enabled=self.supply_enabled,
                    voltage_available=self.voltage_v is not None,
                    current_available=self.current_a is not None,
                    voltage_v=self.voltage_v, current_a=self.current_a,
                    undervoltage=self.undervoltage, overcurrent=self.overcurrent)

    def set_supply(self, enabled):
        if not self.switch_supported:
            return super().set_supply(enabled)
        self.supply_enabled = bool(enabled)


class ServoHardware:
    def __init__(self, joints, timing, *, mock=True, bus_id=1, address=0x40,
                 power=None, feedback=None, driver_factory=None):
        self.joints, self.names, self.timing = joints, list(joints), timing
        self.mock, self.bus_id, self.address = mock, bus_id, address
        self.power = power or (MockPowerInterface() if mock else OptionalPowerInterface())
        self.feedback = feedback or OptionalPositionInterface()
        self.driver_factory = driver_factory
        self.driver = None
        self.pulse_limits = None  # Optional, narrower validated desktop commissioning bounds.
        self.outputs_enabled = False
        self.outputs_known = bool(mock)  # Existing real outputs are unknown until a supported reset.
        self.commanded = []
        self.actual = []
        self.supported = False
        self.estimate_valid = False
        self.last_feedback_at = None
        self.fail_initialize = self.fail_write = self.missing_feedback = False
        self.gravity_torques_nm = [0.0] * len(self.names)
        self.holding_limits_nm = [None] * len(self.names)
        self.mock_inertia_kg_m2 = [0.01] * len(self.names)  # Illustrative simulator parameter, not CAD mass data.
        self.mock_velocity = [0.0] * len(self.names)
        self.insufficient_holding = False

    @property
    def initialized(self):
        return self.driver is not None

    def capabilities(self):
        power = self.power.read()
        return dict(pwm_outputs=True, atomic_output_enable=False,
                    servo_power_switch=bool(self.power.switch_supported),
                    voltage_monitor=bool(power['voltage_available']),
                    current_monitor=bool(power['current_available']),
                    measured_position=bool(self.feedback.measured_available), simulation=self.mock,
                    position_source='simulated_actual' if self.mock else 'command_estimate')

    def initialize(self, *, supported):
        if not supported:
            raise HardwareError("mechanical support must be confirmed before resetting PCA outputs")
        if self.initialized:
            return
        if self.fail_initialize:
            raise HardwareError("simulated servo-controller initialization failure")
        if not self.mock and any(not joint.verified for joint in self.joints.values()):
            raise HardwareError("real hardware calibration is unverified")
        factory = self.driver_factory
        self.driver = (factory() if factory else MockDriver(self.timing) if self.mock
                       else PCA9685(self.bus_id, self.address, self.timing))
        self.outputs_enabled = False
        self.outputs_known = True
        self.supported = True

    def validate_angles(self, values):
        if not isinstance(values, (list, tuple)) or len(values) != len(self.names):
            raise ValueError("expected complete ordered joint configuration")
        pulses = []
        for name, value in zip(self.names, values):
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError("joint angles must be finite")
            joint = self.joints[name]
            pulse = joint.pulse_for_angle(value)
            if self.pulse_limits:
                low, high = self.pulse_limits[len(pulses)]
                if not low <= pulse <= high:
                    raise HardwareError(f"{name}: generated pulse outside desktop PWM limits")
            pulses.append((joint, pulse))
        return pulses

    def activate(self, start):
        if not self.supported:
            raise HardwareError("supported starting configuration required for servo activation")
        if not self.initialized:
            raise HardwareError("hardware not initialized")
        self.write(start)

    def write(self, values):
        pulses = self.validate_angles(values)  # Reject whole command before any write.
        if not self.initialized:
            raise HardwareError("hardware not initialized")
        if self.fail_write:
            self.estimate_valid = False
            self.outputs_known = False
            self.outputs_enabled = True  # Prior/partial PWM may be active; support required before reset.
            raise HardwareError("simulated PWM write failure; prior output may persist")
        try:
            for index, (joint, pulse) in enumerate(pulses):
                self.outputs_enabled = True
                self.outputs_known = False
                low, high = (self.pulse_limits[index] if self.pulse_limits else
                             (joint.min_pulse_us, joint.max_pulse_us))
                self.driver.set_pulse_us(joint.channel, pulse, low, high)
        except HardwareError:
            self.estimate_valid = False
            raise
        self.commanded = list(values)
        self.outputs_enabled = True
        self.outputs_known = True
        if not self.actual:
            self.actual = list(values)
        self.estimate_valid = True

    def hold(self):
        # No new arbitrary pulse. Hardware may keep the last validated PWM.
        return self.outputs_enabled

    def release(self, *, supported):
        if not supported:
            raise HardwareError("confirmed mechanical support required before removing PWM")
        if self.driver:
            try:
                self.driver.disable_all()
            except HardwareError:
                self.outputs_known = False
                self.outputs_enabled = True
                raise
        self.outputs_enabled = False
        self.outputs_known = self.driver is not None or self.mock
        self.estimate_valid = False
        self.supported = True

    def tick(self, now, dt):
        if not math.isfinite(now) or not math.isfinite(dt) or dt < 0:
            raise ValueError("invalid hardware simulation time")
        self.insufficient_holding = False
        if self.mock and self.actual:
            supply = self.power.read()
            powered = not supply['supply_known'] or supply['supply_enabled']
            for i, name in enumerate(self.names):
                torque = self.gravity_torques_nm[i]
                capacity = self.holding_limits_nm[i]
                overloaded = capacity is not None and abs(torque) > capacity
                self.insufficient_holding |= bool(overloaded)
                if powered and self.outputs_enabled and not overloaded and len(self.commanded) == len(self.names):
                    delta = self.commanded[i] - self.actual[i]
                    step = self.joints[name].max_velocity_rad_s * min(dt, 0.05)
                    self.actual[i] += max(-step, min(step, delta))
                    self.mock_velocity[i] = 0
                elif not self.supported and torque and (not powered or not self.outputs_enabled or overloaded):
                    # Explicitly illustrative collapse model, independent of normal command visualization.
                    residual = torque if not powered or not self.outputs_enabled else torque-math.copysign(capacity, torque)
                    inertia = self.mock_inertia_kg_m2[i]
                    if not math.isfinite(inertia) or inertia <= 0:
                        raise ValueError("mock gravity inertia must be positive")
                    self.mock_velocity[i] += residual/inertia * min(dt, 0.05)
                    value = self.actual[i]+self.mock_velocity[i]*min(dt, 0.05)
                    joint = self.joints[name]
                    self.actual[i] = max(joint.min_angle_rad, min(joint.max_angle_rad, value))
        if not self.missing_feedback:
            self.last_feedback_at = now

    def position_snapshot(self, now=None, freshness_sec=0.5):
        try:
            sample = self.feedback.read() if self.feedback.measured_available else None
        except (HardwareError, OSError, ValueError):
            sample = None
        measured = None
        measured_valid = False
        if isinstance(sample, dict):
            measured, stamp = sample.get('positions'), sample.get('stamp')
            try:
                self.validate_angles(measured)
                measured_valid = sample.get('valid') is True and type(stamp) in (int,float) and math.isfinite(stamp) and now is not None and 0 <= now-stamp <= freshness_sec
            except (ValueError, TypeError):
                measured_valid = False
        # Legacy arrays have no timestamp proof and are never valid measurements.
        return dict(commanded=list(self.commanded),
                    estimated=list(self.actual if self.mock else self.commanded),
                    measured=[] if not measured_valid else list(measured),
                    measured_available=bool(self.feedback.measured_available), measured_valid=measured_valid,
                    source='external_measured' if measured_valid else 'simulated_actual' if self.mock else 'command_estimate',
                    valid=self.estimate_valid)

    def close(self):
        if self.driver:
            self.driver.close()
            self.driver = None
