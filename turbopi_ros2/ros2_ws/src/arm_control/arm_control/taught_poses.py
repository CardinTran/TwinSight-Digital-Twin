"""Operator-taught commanded PWM poses. Stored separately from commissioning."""
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

NAMES = ('CRADLE', 'LEFT_APPROACH', 'LEFT_GRASP', 'LEFT_LIFT')


class TaughtPoses:
    def __init__(self, route, path=None):
        self.route = route
        self.path = Path(path) if path else None
        self.poses = {}
        self.state = 'idle'
        self.name = ''
        self.sequence = 0
        self.error = ''
        if self.path and self.path.exists():
            try:
                data = json.loads(self.path.read_text(encoding='utf-8'))
                if not isinstance(data, dict) or set(data) - set(NAMES):
                    raise ValueError('Unknown taught pose names or invalid file')
                self.poses = data
            except (OSError, ValueError, TypeError) as exc:
                self.error = f'Taught pose file rejected: {exc}'

    @property
    def moving(self):
        return self.state == 'moving'

    def _validate(self, name, values):
        if name not in NAMES:
            raise ValueError('Choose CRADLE, LEFT_APPROACH, LEFT_GRASP or LEFT_LIFT')
        self.route.validate(values, name)
        if name == 'CRADLE' and any(abs(a-b) > 1e-6 for a, b in zip(values, self.route.cradle)):
            raise ValueError('Teach CRADLE at the configured PARK reference')

    def command(self, action, packet, now, age):
        route = self.route
        if self.error:
            raise ValueError(self.error)
        if (not route.owner or route.owner != route.session or route.vr_clutch or self.moving or
                route.return_state == 'returning' or route.cartesian.moving or
                not route.lifecycle.settled_at(route._angles(route.accepted))):
            raise ValueError('Taught poses require an enabled, settled arm with the grip released')
        name = packet.get('pose_name')
        if not isinstance(name, str) or name not in NAMES:
            raise ValueError('Unknown taught pose name')
        if action == 'teach_pose':
            if route.owner_kind != 'desktop':
                raise ValueError('Teach poses using the desktop PWM sliders')
            actual = route.pulses(route.lifecycle.hardware.commanded)
            self._validate(name, actual)
            values = {**self.poses, name: actual}
            if self.path:
                self._save(values)
            self.poses = values
            self.name, self.state = name, 'saved'
        else:
            if name not in self.poses:
                raise ValueError('Teach this pose before requesting playback')
            if not route.lifecycle.hardware.mock and packet.get('clearance') is not True:
                raise ValueError('Confirm physical clearance along this joint-space movement')
            pulses = self.poses[name]
            self._validate(name, pulses)
            route.lifecycle.move_setpoint(route._angles(pulses), now, age, 20)
            route.accepted = list(pulses)
            self.name, self.state = name, 'moving'
        self.sequence = packet['sequence']

    def _save(self, values):
        temp = None
        try:
            with NamedTemporaryFile(mode='w', encoding='utf-8', dir=self.path.parent, delete=False) as stream:
                temp = stream.name
                json.dump(values, stream, indent=2, allow_nan=False)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temp, self.path)
        except OSError as exc:
            if temp:
                Path(temp).unlink(missing_ok=True)
            raise ValueError(f'Failed to persist taught pose: {exc}') from exc

    def interrupted(self):
        if self.moving:
            self.state = 'interrupted'

    def snapshot(self):
        trajectory = self.route.lifecycle.trajectory
        if self.moving and trajectory is None:
            self.state = 'reached'
        names, invalid = [], []
        for name, values in self.poses.items():
            try:
                self._validate(name, values)
                names.append(name)
            except ValueError:
                invalid.append(name)
        error = self.error or (f'Reteach poses outside current limits: {", ".join(invalid)}' if invalid else '')
        return dict(names=names, state=self.state, name=self.name, error=error, sequence=self.sequence,
                    progress=trajectory.progress if self.moving else 1.0 if self.state == 'reached' else 0.0)
