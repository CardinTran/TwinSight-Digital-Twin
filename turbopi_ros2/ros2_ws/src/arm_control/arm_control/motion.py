"""Check joint targets and move toward them in small steps."""

import math

from .pca9685_driver import HardwareError

DEFAULTS = {
    "hardware": "mock",
    "calibration_path": "",
    "i2c_bus": 1,
    "i2c_address": 0x40,
    "pwm_frequency_hz": 50.0,
    "oscillator_hz": 25_000_000.0,
    "control_frequency_hz": 30.0,
    "watchdog_timeout_sec": 0.5,
}


def command_age(source_ns, received_ns, cutoff_ns, timeout_sec):
    if not 0 < source_ns <= received_ns or source_ns <= cutoff_ns:
        raise ValueError("stamp must follow the latest control boundary and be at or before receipt")
    age = (received_ns - source_ns) / 1_000_000_000
    if age >= timeout_sec:
        raise ValueError("message stamp is older than the watchdog timeout")
    return age


class ArmMotion:
    def __init__(self, joints, driver, *, mock, frequency_hz, timeout_sec):
        if not math.isfinite(frequency_hz) or not 1 <= frequency_hz <= 100:
            raise ValueError("control_frequency_hz must be in [1, 100]")
        self.period = 1 / frequency_hz
        if not math.isfinite(timeout_sec) or timeout_sec <= self.period:
            raise ValueError("watchdog_timeout_sec must exceed one control period")

        self.joints = joints
        self.driver = driver
        self.mock = mock
        self.timeout_sec = timeout_sec
        # Use the starting angles until we send the first pulse.
        self.positions = self._initial_positions()
        self.driven = set()
        self.targets = {}
        self.deadline = None
        self.last_tick = None
        self.state = "disabled"
        self.fault = None

    def _initial_positions(self):
        return {name: joint.home_rad for name, joint in self.joints.items()} if self.mock else {}

    def _require_healthy(self):
        if self.fault is not None:
            raise ValueError("controller faulted. Inspect hardware and restart safely")

    def _validate(self, names, positions):
        if not names or len(names) != len(positions) or len(set(names)) != len(names):
            raise ValueError("expected matching nonempty arrays with unique joint names")
        result = {}
        for name, angle in zip(names, positions):
            if name not in self.joints:
                raise ValueError(f"unknown joint {name!r}")
            joint = self.joints[name]
            if not self.mock and not joint.verified:
                raise ValueError(f"{name} calibration is unverified")
            joint.pulse_for_angle(angle)
            result[name] = angle
        return result

    def reference(self, names, positions):
        self._require_healthy()
        if self.mock or self.state != "disabled":
            raise ValueError("manual references require real hardware in the disabled state")
        references = self._validate(names, positions)
        if self.driven.intersection(references):
            raise ValueError("release PWM safely before replacing a driven joint's reference")
        self.positions.update(references)

    def enable(self, enabled):
        self._require_healthy()
        if enabled and not self.positions:
            raise ValueError("establish at least one verified joint reference first")
        self._clear_targets()
        self.state = "enabled" if enabled else "disabled"

    def _clear_targets(self):
        self.targets.clear()
        self.deadline = None

    def stop(self):
        self._require_healthy()
        self._clear_targets()
        if self.state == "enabled":
            self.state = "stopped"

    def release_outputs(self):
        self._require_healthy()
        if self.state != "disabled":
            raise ValueError("disable command execution before releasing PWM")
        try:
            self.driver.disable_all()
        except HardwareError as exc:
            self._latch_fault(exc)
            raise
        self.positions = self._initial_positions()
        self.driven.clear()

    def command(self, names, positions, now, *, age=0.0):
        self._require_healthy()
        if self.state != "enabled":
            raise ValueError("command execution is disabled or stopped; explicitly enable before moving")
        requested = self._validate(names, positions)
        for name in requested:
            if name not in self.positions:
                raise ValueError(f"{name} has no starting reference")
        # Use the new targets and hold any joint left out of the message.
        self.targets = {name: target for name, target in requested.items()
                        if name not in self.driven or self.positions[name] != target}
        self.deadline = now + (self.timeout_sec - age) if self.targets else None
        self.state = "enabled"

    def home(self, now):
        if any(not joint.verified for joint in self.joints.values()):
            raise ValueError("home requires verified calibration for all six joints")
        self.command(list(self.joints), [joint.home_rad for joint in self.joints.values()], now)

    def expire(self, now):
        if self.deadline is not None and now >= self.deadline:
            self.stop()
            return True
        return False

    def _latch_fault(self, exc):
        self.fault = str(exc)
        self.state = "faulted"
        self._clear_targets()
        self.positions.clear()

    def tick(self, now):
        self.expire(now)
        elapsed = 0.0 if self.last_tick is None else min(self.period, now - self.last_tick)
        self.last_tick = now
        for name, target in list(self.targets.items()):
            joint = self.joints[name]
            current = self.positions[name]
            step = joint.max_velocity_rad_s * elapsed
            if name not in self.driven:
                # Send the starting angle before stepping toward the target.
                position = current
            elif abs(target - current) <= step:
                position = target
            elif step > 0:
                position = current + math.copysign(step, target - current)
            else:
                continue
            try:
                self.driver.set_pulse_us(joint.channel, joint.pulse_for_angle(position),
                                         joint.min_pulse_us, joint.max_pulse_us)
            except HardwareError as exc:
                self._latch_fault(exc)
                raise
            self.positions[name] = position
            self.driven.add(name)
            if position == target:
                del self.targets[name]
        if not self.targets:
            self.deadline = None
