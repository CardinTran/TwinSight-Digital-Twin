"""Local arbitration between desktop arm output and the STM32 motor sink."""
import os
import hashlib
import hmac
import json
import time
from pathlib import Path

WHEEL_GATE = Path('/tmp/twinsight-wheel-output-v1.lock')
MOBILE_WHEELS = '/twinsight/mobile/wheels'
MOBILE_ACK = '/twinsight/mobile/wheel_ack'


class WheelLink:
    """Authenticate the local demo hop without exposing its key through ROS."""
    def __init__(self, key, duty_limit=100):
        self.key = bytes.fromhex(key)
        if len(self.key) != 32:
            raise ValueError('Invalid mobile wheel session key')
        self.received = {}
        if not 0 < duty_limit <= 100:
            raise ValueError('Invalid mobile wheel duty limit')
        self.duty_limit = duty_limit

    def send(self, kind, value):
        body = json.dumps([kind, time.monotonic_ns(), value], separators=(',', ':'), allow_nan=False)
        return hmac.new(self.key, body.encode(), hashlib.sha256).hexdigest() + ':' + body

    def receive(self, kind, packet):
        if not isinstance(packet, str) or len(packet) > 512 or len(packet) < 66 or packet[64] != ':':
            raise ValueError('Invalid wheel packet')
        mac, body = packet[:64], packet[65:]
        if not mac.isascii() or not hmac.compare_digest(mac, hmac.new(self.key, body.encode(), hashlib.sha256).hexdigest()):
            raise ValueError('Unauthenticated wheel packet')
        decoded = json.loads(body)
        if not isinstance(decoded, list) or len(decoded) != 3:
            raise ValueError('Invalid wheel packet fields')
        role, stamp, value = decoded
        if (kind != role or type(stamp) is not int or stamp <= self.received.get(kind, 0) or
                not 0 <= time.monotonic_ns()-stamp <= 180_000_000):
            raise ValueError('Stale or replayed wheel packet')
        if kind == 'ack':
            if type(value) is not bool:
                raise ValueError('Invalid wheel acknowledgement')
        elif (not isinstance(value, list) or len(value) != 4 or
              any(type(v) not in (int, float) or not -self.duty_limit <= v <= self.duty_limit for v in value)):
            raise ValueError('Wheel duties exceed the mobile demo limits')
        self.received[kind] = stamp
        return value


class WheelGate:
    def __init__(self, path=WHEEL_GATE):
        # Linux-only hardware path. Offline/mock arm imports do not need fcntl.
        import fcntl
        self.lock_api = fcntl
        try:
            self.fd = os.open(path, os.O_RDWR | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o666)
            # Demo and factory processes can run under different users in the same container.
            os.fchmod(self.fd, 0o666)
        except FileExistsError:
            self.fd = os.open(path, os.O_RDWR | os.O_NOFOLLOW)
        self.mode = None

    def acquire(self, arm=False):
        if self.mode is not None:
            return self.mode == ('arm' if arm else 'wheels')
        operation = self.lock_api.LOCK_EX
        try:
            self.lock_api.flock(self.fd, operation | self.lock_api.LOCK_NB)
        except BlockingIOError:
            return False
        self.mode = 'arm' if arm else 'wheels'
        if arm and os.pread(self.fd, 1, 0) not in (b'', b'0'):
            self.release()
            return False
        return True

    def mark(self, moving):
        if self.mode != 'wheels':
            raise RuntimeError('Wheel movement state requires the wheel lock')
        os.pwrite(self.fd, b'1' if moving else b'0', 0)

    def reserve_mobile(self, value):
        if self.mode != 'arm':
            raise RuntimeError('The arm must hold the wheel lock to change the mobile reservation')
        os.pwrite(self.fd, b'M' if value else b'-', 1)

    def mobile_reserved(self):
        return os.pread(self.fd, 1, 1) == b'M'

    def release(self):
        if self.mode is not None:
            self.lock_api.flock(self.fd, self.lock_api.LOCK_UN)
            self.mode = None

    def close(self):
        self.release()
        os.close(self.fd)


def unfenced_motor_processes():
    """Find legacy UART writers in this container, including other ROS domains."""
    unwatched = []
    for process in Path('/proc').glob('[0-9]*'):
        try:
            argv = (process/'cmdline').read_bytes().split(b'\0')
        except (PermissionError, FileNotFoundError, ProcessLookupError):
            continue
        executable = any(arg.rsplit(b'/', 1)[-1] in (b'ros_robot_controller', b'ros_robot_controller_node.py')
                         for arg in argv[:2])
        module = argv[1:3] == [b'-m', b'ros_robot_controller.ros_robot_controller_node']
        if not executable and not module:
            continue
        try:
            fenced = any(os.path.realpath(fd) == str(WHEEL_GATE) for fd in (process/'fd').iterdir())
        except (PermissionError, FileNotFoundError, ProcessLookupError):
            fenced = False
        if not fenced:
            unwatched.append(process.name)
    return unwatched
