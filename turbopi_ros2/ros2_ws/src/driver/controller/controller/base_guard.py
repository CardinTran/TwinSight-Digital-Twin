"""Hardware-independent, latched base command validation and watchdog."""

import math


class BaseCommandGuard:
    def __init__(self, *, timeout=0.5, maximum=(0.3, 0.2, 1.0), acceleration=(0.5, 0.5, 1.0)):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("timeout must be finite and positive")
        if len(maximum) != 3 or len(acceleration) != 3 or any(
            not math.isfinite(value) or value <= 0 for value in (*maximum, *acceleration)
        ):
            raise ValueError("speed/acceleration limits must contain three positive finite values")
        self.timeout, self.maximum, self.acceleration = timeout, maximum, acceleration
        self.enabled = False
        self.status = "disabled"
        self.target = (0.0, 0.0, 0.0)
        self.velocity = self.target
        self.deadline = None
        self.boundary_wall = 0.0
        self.last_stamp = 0.0

    def enable(self, value, now, wall_now):
        self.stop("disabled")
        self.boundary_wall = wall_now
        if value:
            self.enabled = True
            self.status = "enabled"
            self.deadline = now + self.timeout

    def stop(self, reason="stopped"):
        self.enabled = False
        self.status = reason
        self.target = self.velocity = (0.0, 0.0, 0.0)
        self.deadline = None

    def command(self, values, now, wall_now, stamp):
        if not self.enabled:
            raise ValueError("base disabled or stopped; explicit enable required")
        try:
            if len(values) != 3:
                raise ValueError("expected forward, lateral and yaw velocities")
            for axis, value, limit in zip(("forward", "lateral", "yaw"), values, self.maximum):
                if not math.isfinite(value) or abs(value) > limit:
                    raise ValueError(f"{axis} velocity {value!r} is outside [-{limit}, {limit}]")
            if not math.isfinite(stamp):
                raise ValueError("base timestamp is not finite")
            if stamp > wall_now:
                raise ValueError(f"base stamp is {(stamp-wall_now)*1000:.1f} ms ahead of Pi UTC; check Windows/Pi clocks")
            if stamp <= self.boundary_wall:
                raise ValueError(f"base stamp predates or equals enable boundary by {(self.boundary_wall-stamp)*1000:.1f} ms; check clocks or queued commands")
            if stamp <= self.last_stamp:
                raise ValueError(f"non-increasing base stamp {stamp:.9f} (previous {self.last_stamp:.9f})")
            age = wall_now - stamp
            if age >= self.timeout:
                raise ValueError(f"base stamp is stale: {age*1000:.1f} ms old (limit {self.timeout*1000:.1f} ms)")
            self.target = tuple(values)
            self.deadline = now + self.timeout - age
            self.last_stamp = stamp
        except (ValueError, TypeError):
            self.stop("stopped invalid-command")
            raise

    def tick(self, now, dt):
        if not math.isfinite(now) or not math.isfinite(dt) or dt < 0:
            self.stop("stopped invalid-time")
            raise ValueError("invalid controller time")
        if self.enabled and self.deadline is not None and now >= self.deadline:
            self.stop("stopped watchdog")
        if self.enabled:
            step_time = min(dt, 0.1)
            self.velocity = tuple(
                value + max(-self.acceleration[i] * step_time, min(self.acceleration[i] * step_time, self.target[i] - value))
                for i, value in enumerate(self.velocity)
            )
        return self.velocity
