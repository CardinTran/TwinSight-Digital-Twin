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
            if len(values) != 3 or any(not math.isfinite(value) or abs(value) > self.maximum[i] for i, value in enumerate(values)):
                raise ValueError("base command is invalid or exceeds configured speed limits")
            if not math.isfinite(stamp) or not self.boundary_wall < stamp <= wall_now or stamp <= self.last_stamp:
                raise ValueError("base stamp must be fresh, monotonic and follow enable")
            age = wall_now - stamp
            if age >= self.timeout:
                raise ValueError("base command is stale")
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
