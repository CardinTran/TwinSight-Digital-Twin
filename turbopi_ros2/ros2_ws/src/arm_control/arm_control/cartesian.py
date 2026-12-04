"""Bounded XYZ inverse kinematics on the three movable PCA9685 count axes."""
import hashlib
import itertools
import json
import math
import re
import uuid


def vector(value, size, label):
    if (not isinstance(value, list) or len(value) != size or
            any(type(x) not in (int, float) or not -1e6 <= x <= 1e6 for x in value)):
        raise ValueError(f'{label} requires {size} finite numbers')
    return tuple(value)


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def multiply(a, b):
    x, y, z, w = a
    X, Y, Z, W = b
    return (w*X+x*W+y*Z-z*Y, w*Y-x*Z+y*W+z*X, w*Z+x*Y-y*X+z*W, w*W-x*X-y*Y-z*Z)


def cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def rotate(q, v):
    x, y, z, w = q
    a, b, c = v
    i, j, k = 2*(y*c-z*b), 2*(z*a-x*c), 2*(x*b-y*a)
    return (a+w*i+y*k-z*j, b+w*j+z*i-x*k, c+w*k+x*j-y*i)


def flu(v):
    return (v[2], -v[0], v[1])


def apply(frame, point):
    centre, rotation = frame
    return add(centre, rotate(rotation, point))


class Geometry:
    def __init__(self, payload):
        if not isinstance(payload, str) or len(payload) > 4096:
            raise ValueError('Missing or oversized Cartesian geometry')
        data = json.loads(payload)
        if (not isinstance(data, dict) or type(data.get('version')) is not int or data['version'] != 1 or
                not isinstance(data.get('joints'), list) or len(data['joints']) != 5):
            raise ValueError('Cartesian geometry requires the five-joint CAD schema version 1')
        self.tool = vector(data.get('tool'), 3, 'TCP')
        self.joints = []
        for entry in data['joints']:
            if not isinstance(entry, dict):
                raise ValueError('Invalid Cartesian joint')
            centre = vector(entry.get('centre'), 3, 'Joint centre')
            axis = vector(entry.get('axis'), 3, 'Joint axis')
            cradle = vector(entry.get('cradle'), 4, 'Cradle rotation')
            rate, offset = vector([entry.get('rate'), entry.get('offset')], 2, 'Angular calibration')
            if (math.dist(centre, (0, 0, 0)) > 1 or abs(math.hypot(*axis)-1) > .001 or
                    abs(math.hypot(*cradle)-1) > .001 or not 0 < abs(rate) <= 1 or abs(offset) > 360):
                raise ValueError('Cartesian geometry or calibration outside supported range')
            self.joints.append((centre, tuple(x/math.hypot(*axis) for x in axis),
                                tuple(x/math.hypot(*cradle) for x in cradle), rate, offset))
        if math.hypot(*self.tool) > 1:
            raise ValueError('TCP offset outside supported range')
        self.digest = hashlib.sha256(payload.encode('utf-8')).hexdigest()

    def frame(self, i, pulse):
        centre, axis, cradle, rate, offset = self.joints[i]
        angle = math.radians((pulse-1500)*rate+offset)*.5
        return centre, multiply(cradle, (*(math.sin(angle)*x for x in axis), math.cos(angle)))

    def position(self, pulses):
        point = self.tool
        for i in reversed(range(5)):
            point = apply(self.frame(i, pulses[i]), point)
        return flu(point)

    def conditioned(self, pulses):
        columns = []
        for i in range(3):
            lower, upper = list(pulses), list(pulses)
            lower[i] -= 1
            upper[i] += 1
            column = tuple(a-b for a, b in zip(self.position(upper), self.position(lower)))
            norm = math.hypot(*column)
            if norm < 1e-7:
                return False
            columns.append(tuple(x/norm for x in column))
        return abs(sum(a*b for a, b in zip(columns[0], cross(columns[1], columns[2])))) >= .025

    def solve(self, seed, target, bounds, timing, displacement, change, tolerance):
        start = self.position(seed)
        travel = math.dist(start, target)
        if travel <= 1e-6:
            return None
        if travel > displacement + 1e-7:
            raise ValueError(f'Target displacement exceeds {displacement*1000:g} mm')
        current = [timing.pulse_to_count(p, *limit) for p, limit in zip(seed, bounds)]
        tick = timing.tick_us
        effective = [count*tick for count in current]
        output_start = self.position(effective)
        requested_delta = tuple(a-b for a, b in zip(target, start))
        unchanged = tuple(current[:3])
        options = []
        for i in range(3):
            lo, hi = timing.count_bounds(*bounds[i])
            first = max(lo, math.ceil((seed[i]-change)/tick))
            last = min(hi, math.floor((seed[i]+change)/tick))
            counts = sorted({current[i], *range(first, last+1)})
            options.append([(count, self.frame(i, count*tick)) for count in counts])
        tail = apply(self.frame(3, effective[3]), apply(self.frame(4, effective[4]), self.tool))
        distal = [(count, apply(frame, tail)) for count, frame in options[2]]
        allowed = min(tolerance, .45*travel)
        best = None
        nearest = math.inf
        for shoulder, elbow in itertools.product(options[1], distal):
            mid = apply(shoulder[1], elbow[1])
            for base, frame in options[0]:
                counts = (base, shoulder[0], elbow[0])
                if counts == unchanged:
                    continue
                predicted = flu(apply(frame, mid))
                if sum((p-s)*delta for p, s, delta in zip(predicted, output_start, requested_delta)) < .5*travel**2:
                    continue
                residual = math.dist(predicted, target)
                nearest = min(nearest, residual)
                motion = sum((a-b)**2 for a, b in zip(current, counts))
                score = residual + motion*0.000005
                if residual <= allowed and (best is None or score < best[0]):
                    best = score, counts, predicted, residual
        if best is None:
            detail = f' (nearest {nearest*1000:.1f} mm; tolerance {allowed*1000:.1f} mm)' if math.isfinite(nearest) else ''
            raise ValueError('No reachable PWM solution within the jog limits and output resolution' + detail)
        _, counts, predicted, residual = best
        effective[:3] = [count*tick for count in counts]
        if not self.conditioned(effective):
            raise ValueError('The PWM solution is near a Cartesian singularity')
        goal = [seed[i] if counts[i] == current[i] else effective[i] for i in range(3)] + list(seed[3:])
        return dict(pulse_us=goal, effective_us=effective, predicted_m=predicted, residual_m=residual)


class CartesianCommands:
    def __init__(self, desktop, config):
        self.desktop = desktop
        self.displacement, self.change, self.tolerance, self.speed = .015, 30, .005, 20
        self.verified_geometry = ''
        self.config_error = ''
        self.report = {}
        self.expires = 0
        try:
            if config is not None:
                fields = {'max_displacement_mm', 'max_joint_change_us', 'tolerance_mm', 'speed_us_s', 'verified_geometry_sha256'}
                if not isinstance(config, dict) or set(config)-fields:
                    raise ValueError('Invalid Cartesian configuration fields')
                limits = vector([config.get('max_displacement_mm', 15), config.get('max_joint_change_us', 30),
                                 config.get('tolerance_mm', 5), config.get('speed_us_s', 20)], 4, 'Cartesian limits')
                if not all(0 < value <= cap for value, cap in zip(limits, (25, 40, 5, 30))):
                    raise ValueError('Cartesian configuration exceeds the supported jog limits')
                digest = config.get('verified_geometry_sha256', '')
                if not isinstance(digest, str) or (digest and not re.fullmatch('[0-9a-f]{64}', digest)):
                    raise ValueError('Invalid reviewed Cartesian geometry fingerprint')
                self.displacement, self.change, self.tolerance, self.speed = limits[0]/1000, limits[1], limits[2]/1000, limits[3]
                self.verified_geometry = digest
        except ValueError as exc:
            self.config_error = str(exc)

    @property
    def moving(self):
        return self.report.get('state') == 'moving'

    def clear(self):
        self.report = {}

    def settled_seed(self):
        route = self.desktop
        if (not route.owner or route.return_state == 'returning' or self.moving or
                not route.lifecycle.settled_at(route._angles(route.accepted))):
            raise ValueError('Cartesian control requires an enabled, settled commanded pose')
        return route.pulses(route.lifecycle.hardware.commanded)

    def preview(self, packet, now):
        if self.moving:
            raise ValueError('A Cartesian move is already underway')
        self.clear()
        sequence = packet['sequence']
        try:
            if self.config_error:
                raise ValueError(self.config_error)
            seed = self.settled_seed()
            if seed != list(vector(packet.get('seed_us'), 6, 'Commanded seed')):
                raise ValueError('Commanded pose changed; create a new Cartesian target')
            geometry = Geometry(packet.get('geometry'))
            route = self.desktop
            solution = geometry.solve(seed, vector(packet.get('target_m'), 3, 'Cartesian target'),
                                      route.bounds, route.lifecycle.hardware.timing,
                                      self.displacement, self.change, self.tolerance)
            if solution is None:
                self.report = dict(sequence=sequence, state='rejected', reason='Current commanded TCP already matches; no move needed')
                return
            allowed = route.lifecycle.hardware.mock or geometry.digest == self.verified_geometry
            self.expires = now + 20
            self.report = dict(sequence=sequence, state='preview', token=uuid.uuid4().hex, seed_us=seed,
                               geometry_sha256=geometry.digest, execution_allowed=allowed,
                               reason='' if allowed else 'Real Cartesian mapping requires physical validation',
                               **solution)
        except ValueError as exc:
            self.report = dict(sequence=sequence, state='rejected', reason=str(exc))

    def execute(self, packet, now, age):
        if self.moving:
            raise ValueError('A Cartesian move is already underway')
        preview = self.report
        try:
            if (preview.get('state') != 'preview' or preview['token'] != packet.get('preview_token') or
                    now >= self.expires or self.settled_seed() != preview['seed_us']):
                raise ValueError('Cartesian preview expired or pose changed; preview again')
            route = self.desktop
            if not preview['execution_allowed'] or (not route.lifecycle.hardware.mock and packet.get('clearance') is not True):
                raise ValueError('Physical mapping validation and clearance confirmation are required')
            route.lifecycle.move_setpoint(route._angles(preview['pulse_us']), now, age, self.speed)
            route.accepted = preview['pulse_us']
            self.report = dict(state='moving', sequence=packet['sequence'])
        except ValueError as exc:
            self.report = dict(state='rejected', sequence=packet['sequence'], reason=str(exc))

    def snapshot(self, snapshot):
        if self.moving:
            trajectory = self.desktop.lifecycle.trajectory
            if trajectory is None:
                self.report.update(state='reached', progress=1.0)
            else:
                self.report['progress'] = trajectory.progress
        elif self.report.get('state') == 'preview' and self.desktop.lifecycle.now >= self.expires:
            self.report.update(state='rejected', reason='Cartesian preview expired; preview again')
        try:
            self.settled_seed()
            ready = not self.config_error
        except ValueError:
            ready = False
        return dict(supported=True, ready=ready, config_error=self.config_error,
                    max_displacement_m=self.displacement, **self.report)
