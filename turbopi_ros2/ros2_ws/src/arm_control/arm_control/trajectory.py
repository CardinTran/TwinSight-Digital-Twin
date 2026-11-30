"""Synchronized quintic command trajectories; arrival is not a measurement."""

import math


def finite_vector(values, count, label):
    if not isinstance(values, (list, tuple)) or len(values) != count or any(
        type(value) not in (int, float) or not math.isfinite(value) for value in values
    ):
        raise ValueError(f"{label} must contain {count} finite numbers")
    return list(values)


class JointTrajectory:
    """Zero initial/final velocity/acceleration, all joints share one duration."""

    def __init__(self, start, goal, maximum_velocity, maximum_acceleration, *,
                 started, minimum_duration=1.0, timeout_scale=2.0, collision_check=None):
        count = len(start)
        self.start = finite_vector(start, count, "start")
        self.goal = finite_vector(goal, count, "goal")
        velocity = finite_vector(maximum_velocity, count, "velocity limits")
        acceleration = finite_vector(maximum_acceleration, count, "acceleration limits")
        if not count or any(value <= 0 for value in velocity + acceleration):
            raise ValueError("positive velocity and acceleration limits are required")
        if not math.isfinite(started) or not math.isfinite(minimum_duration) or minimum_duration <= 0:
            raise ValueError("finite start time and positive minimum duration required")
        if not math.isfinite(timeout_scale) or timeout_scale <= 1:
            raise ValueError("trajectory timeout scale must exceed one")
        self.duration = max([minimum_duration] + [
            max(1.875 * abs(b - a) / v, math.sqrt(5.7735026919 * abs(b - a) / acc))
            for a, b, v, acc in zip(start, goal, velocity, acceleration)
        ])
        self.started = started
        self.timeout = self.duration * timeout_scale + 0.5
        self.cancelled = False
        self.progress = 0.0
        self.command_complete = False
        self.collision_check = collision_check
        # Check sampled path before committing any PWM. Proxy checks are optional.
        if collision_check:
            for step in range(65):
                position = self._position(step / 64)
                if not collision_check(position):
                    raise ValueError("named trajectory rejected by preliminary collision checker")

    def _position(self, s):
        blend = 10*s**3 - 15*s**4 + 6*s**5
        return [a + (b-a)*blend for a, b in zip(self.start, self.goal)]

    def sample(self, now):
        if not math.isfinite(now) or now < self.started:
            raise ValueError("trajectory time must be finite and follow its start")
        if self.cancelled:
            raise ValueError("trajectory was cancelled")
        if now - self.started > self.timeout and not self.command_complete:
            raise TimeoutError("trajectory command execution timed out")
        self.progress = max(0.0, min(1.0, (now-self.started)/self.duration))
        self.command_complete = self.progress >= 1
        position = self._position(self.progress)
        if self.collision_check and not self.collision_check(position):
            raise ValueError("trajectory interrupted by collision checker")
        return position

    def cancel(self):
        self.cancelled = True


class StreamingMotion:
    """Persistent streaming limiter: changing target never resets velocity."""
    def __init__(self, start, velocity, acceleration, minimum, maximum):
        self.position = list(start)
        self.target = list(start)
        self.velocity = [0.0] * len(start)
        self.maximum_velocity, self.acceleration = list(velocity), list(acceleration)
        self.minimum, self.maximum = list(minimum), list(maximum)

    def retarget(self, target):
        self.target = list(target)

    def step(self, dt):
        if not math.isfinite(dt) or dt < 0:
            raise ValueError('streaming dt must be finite and nonnegative')
        dt = min(dt, 0.05)
        if not dt: return list(self.position)
        for i, desired in enumerate(self.target):
            current, old, a = self.position[i], self.velocity[i], self.acceleration[i]
            error = desired-current
            sign = 1 if error > 0 else -1 if error < 0 else 0
            discriminant = a*a*dt*dt-4*a*dt*old*sign+8*a*abs(error)
            braking = max(0.0, (-a*dt+math.sqrt(max(0.0, discriminant)))*0.5)
            requested = sign*min(self.maximum_velocity[i], braking)
            velocity = old+max(-a*dt, min(a*dt, requested-old))
            value = current+(old+velocity)*0.5*dt
            if abs(desired-value) < 1e-7 and abs(old) <= a*dt:
                value, velocity = desired, 0.0
            bounded = max(self.minimum[i], min(self.maximum[i], value))
            if bounded != value: velocity = 0.0  # Hard mechanical limits override shaping.
            self.position[i], self.velocity[i] = bounded, velocity
        return list(self.position)
