"""Drive the arm from a local or SSH terminal."""

import math
import os
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from .arm_controller import STATUS_QOS
from .calibration import JOINT_NAMES

KEYS = {
    key: (name, direction)
    for name, increase, decrease in zip(JOINT_NAMES, "qwerty", "asdfgh")
    for key, direction in ((increase, 1), (decrease, -1))
}


class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__("keyboard_teleop", namespace="/arm")
        self.step_deg = self.declare_parameter("step_deg", 2.0).value
        if not math.isfinite(self.step_deg) or not 0 < self.step_deg <= 10:
            self.destroy_node()
            raise ValueError("step_deg must be in (0, 10]")
        self.wall_clock = Clock(clock_type=ClockType.SYSTEM_TIME)
        self.command = self.create_publisher(JointState, "joint_commands", 1)
        self.create_subscription(JointState, "joint_states", self._positions, 1)
        self.create_subscription(String, "status", self._status, STATUS_QOS)
        self.enable_client = self.create_client(SetBool, "enable")
        self.stop_client = self.create_client(Trigger, "stop")
        self.home_client = self.create_client(Trigger, "home")
        self.status = "waiting for controller"
        self.positions = {}
        self.state_at = float("-inf")
        self.pending = None
        self.stop_pending = False

    def _positions(self, message):
        self.positions = dict(zip(message.name, message.position))
        self.state_at = time.monotonic()

    def _status(self, message):
        self.status = message.data
        print(f"Arm: {self.status}", flush=True)

    def _request(self, client, request):
        if client.service_is_ready():
            self.pending = client.call_async(request)
        else:
            print("Arm service unavailable", flush=True)

    def key(self, key):
        if key == b"\x1b" or not key:
            return False
        # Stop now. If another request is pending, stop again after it replies.
        if key == b" ":
            if self.pending is None:
                self._request(self.stop_client, Trigger.Request())
            elif self.stop_client.service_is_ready():
                self.stop_client.call_async(Trigger.Request())
                self.stop_pending = True
        elif self.pending is not None:
            return True
        elif key.lower() in (b"z", b"x"):
            self._request(self.enable_client, SetBool.Request(data=key.lower() == b"z"))
        elif key == b"0":
            self._request(self.home_client, Trigger.Request())
        elif key == b"\r" or key == b"\n":
            angles = ", ".join(f"{name} {math.degrees(angle):+.1f}°"
                               for name, angle in self.positions.items())
            print(f"{self.status} | {angles or 'no starting positions'}", flush=True)
        else:
            self._move(key.lower().decode("ascii", errors="ignore"))
        return True

    def _move(self, key):
        if key not in KEYS:
            return
        if self.status.split()[-1] not in ("enabled", "stopped"):
            print(f"Movement unavailable: {self.status}", flush=True)
            return
        name, direction = KEYS[key]
        if name not in self.positions or time.monotonic() - self.state_at > 1.0:
            print(f"No recent angle for {name}", flush=True)
            return
        position = self.positions[name]
        target = position + direction * math.radians(self.step_deg)
        message = JointState(name=[name], position=[target])
        message.header.stamp = self.wall_clock.now().to_msg()
        self.command.publish(message)
        print(f"{name}: estimate {math.degrees(position):+.1f}°, "
              f"requested {math.degrees(target):+.1f}°", flush=True)

    def poll_request(self):
        if self.pending is not None and self.pending.done():
            response = self.pending.result()
            if response is not None:
                print(response.message, flush=True)
            self.pending = None
            if self.stop_pending:
                self.stop_pending = False
                self._request(self.stop_client, Trigger.Request())

    def stop_on_exit(self):
        if self.pending is not None and not self.pending.done():
            rclpy.spin_until_future_complete(self, self.pending, timeout_sec=0.25)
        if self.stop_client.wait_for_service(timeout_sec=0.25):
            future = self.stop_client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(self, future, timeout_sec=0.5)


def main(args=None):
    if not sys.stdin.isatty():
        raise SystemExit("keyboard_teleop requires an interactive terminal (use ssh -t)")
    fd = sys.stdin.fileno()
    original_settings = termios.tcgetattr(fd)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = KeyboardTeleop()
        print("Z enable | X disable | Space stop | 0 home | Enter angles | Esc or Ctrl+C exit")
        print("Q/A base | W/S shoulder | E/D elbow | R/F wrist pitch | T/G wrist roll | Y/H gripper")
        tty.setcbreak(fd)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            node.poll_request()
            if select.select([fd], [], [], 0)[0] and not node.key(os.read(fd, 1)):
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except ValueError as exc:
        raise SystemExit(str(exc)) from exc
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, original_settings)
        try:
            if node is not None and rclpy.ok():
                node.stop_on_exit()
        finally:
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()
