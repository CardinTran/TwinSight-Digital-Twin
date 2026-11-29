"""Receive ROS commands and control the arm's servo outputs."""

from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.logging import get_logger
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from .calibration import load_calibration
from .mock_driver import MockDriver
from .motion import ArmMotion, DEFAULTS, command_age
from .pca9685_driver import HardwareError, PCA9685, PwmTiming

STATUS_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class ArmController(Node):
    def __init__(self):
        super().__init__("arm_controller", namespace="/arm")
        self.driver = None
        try:
            self._configure()
        except Exception:
            try:
                self.close()
            finally:
                self.destroy_node()
            raise

    def _configure(self):
        settings = {
            name: self.declare_parameter(
                name, value, ParameterDescriptor(read_only=True)
            ).value
            for name, value in DEFAULTS.items()
        }
        self.mode = settings["hardware"]
        if self.mode not in ("mock", "real"):
            raise ValueError("hardware must be mock or real")
        self.wall_clock = Clock(clock_type=ClockType.SYSTEM_TIME)
        timing = PwmTiming(settings["pwm_frequency_hz"], settings["oscillator_hz"])
        path = settings["calibration_path"] or (
            Path(get_package_share_directory("arm_control")) / "config" / "arm_calibration.yaml"
        )
        joints = load_calibration(path, timing)
        # Check the settings before touching the board.
        self.motion = ArmMotion(joints, None, mock=self.mode == "mock",
                                frequency_hz=settings["control_frequency_hz"],
                                timeout_sec=settings["watchdog_timeout_sec"])
        self.driver = (MockDriver(timing) if self.mode == "mock"
                       else PCA9685(settings["i2c_bus"], settings["i2c_address"], timing))
        self.motion.driver = self.driver
        self.status = self.create_publisher(String, "status", STATUS_QOS)
        self.states = self.create_publisher(JointState, "joint_states", 1)
        self.create_subscription(JointState, "joint_commands", self._command, 1)
        self.create_subscription(JointState, "joint_references", self._reference, 1)
        self.create_service(SetBool, "enable", self._enable)
        self.create_service(Trigger, "stop", self._stop)
        self.create_service(Trigger, "home", self._home)
        self.create_service(Trigger, "release_outputs", self._release)
        self.cutoff_ns = self.wall_clock.now().nanoseconds
        self.last_status = None
        self.last_status_at = float("-inf")
        self.last_rejection = float("-inf")
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(self.motion.period, self._tick, clock=self.steady_clock)
        self.get_logger().info(
            f"Arm mode {self.mode}, disabled, estimated PWM frequency {timing.actual_hz:.2f} Hz"
        )
        self._publish_status()

    def _publish_status(self):
        status = f"{self.mode} {self.motion.state}"
        now = time.monotonic()
        # Volatile ROS-TCP subscribers also need state after joining/reconnecting.
        if status != self.last_status or now - self.last_status_at >= 0.2:
            self.status.publish(String(data=status))
            self.last_status = status
            self.last_status_at = now

    def _fresh(self, stamp):
        source_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        received_ns = self.wall_clock.now().nanoseconds
        return command_age(source_ns, received_ns, self.cutoff_ns, self.motion.timeout_sec)

    def _warn_rejection(self, exc, now):
        if now - self.last_rejection >= 1.0:
            self.get_logger().warning(f"Joint command or reference rejected: {exc}")
            self.last_rejection = now

    def _command(self, message):
        now = time.monotonic()
        self._watchdog(now)
        try:
            age = self._fresh(message.header.stamp)
            self.motion.command(message.name, message.position, now, age=age)
        except ValueError as exc:
            self._warn_rejection(exc, now)
        self._publish_status()

    def _reference(self, message):
        try:
            self._fresh(message.header.stamp)
            self.motion.reference(message.name, message.position)
            self.get_logger().info(f"Accepted joint references: {', '.join(message.name)}")
        except ValueError as exc:
            self._warn_rejection(exc, time.monotonic())

    def _service(self, response, operation, message, *, boundary=False):
        try:
            operation()
            if boundary:
                self.cutoff_ns = self.wall_clock.now().nanoseconds
            response.success = True
            response.message = message
        except (ValueError, HardwareError) as exc:
            response.success = False
            response.message = str(exc)
            if isinstance(exc, HardwareError):
                self._log_fault(exc)
        self._publish_status()
        return response

    def _enable(self, request, response):
        message = "Command execution enabled" if request.data else "Disabled. Existing PWM held."
        return self._service(response, lambda: self.motion.enable(request.data), message, boundary=True)

    def _stop(self, request, response):
        return self._service(response, self.motion.stop, "Targets cleared. Existing PWM held.",
                             boundary=True)

    def _home(self, request, response):
        now = time.monotonic()
        self._watchdog(now)
        return self._service(response, lambda: self.motion.home(now), "Home requested",
                             boundary=True)

    def _release(self, request, response):
        return self._service(response, self.motion.release_outputs, "PWM released. References cleared.",
                             boundary=True)

    def _watchdog(self, now):
        if self.motion.expire(now):
            self.cutoff_ns = self.wall_clock.now().nanoseconds
            self.get_logger().warning("Command watchdog expired. Holding the last PWM outputs.")
            self._publish_status()

    def _log_fault(self, exc):
        self.get_logger().error(f"Arm hardware fault: {exc}. PWM may persist. Safely reinitialize.")

    def _tick(self):
        now = time.monotonic()
        self._watchdog(now)
        try:
            self.motion.tick(now)
        except HardwareError as exc:
            self._log_fault(exc)
            self._publish_status()
        states = JointState()
        states.header.stamp = self.wall_clock.now().to_msg()
        states.name = list(self.motion.positions)
        states.position = [float(position) for position in self.motion.positions.values()]
        self.states.publish(states)
        self._publish_status()

    def close(self):
        if self.driver is not None:
            try:
                self.driver.close()
            except HardwareError as exc:
                self._log_fault(exc)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ArmController()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (HardwareError, ValueError, OSError) as exc:
        get_logger("arm_controller").fatal(f"Arm startup failed: {exc}")
        raise SystemExit(1) from exc
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()
