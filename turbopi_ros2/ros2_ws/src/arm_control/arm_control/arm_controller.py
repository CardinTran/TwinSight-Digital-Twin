"""ROS adapter for the authoritative robot-side arm lifecycle."""

import json
import math
import os
from pathlib import Path
import time
import uuid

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
from .desktop_config import FLAGS, load_desktop_config, probe_pca
from .desktop_pwm import DesktopPwm
from .hardware import ServoHardware
from .lifecycle import ArmLifecycle, State, load_lifecycle_config
from .motion import DEFAULTS, command_age
from .pca9685_driver import HardwareError, PwmTiming

STATUS_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class ArmController(Node):
    def __init__(self):
        super().__init__("arm_controller", namespace="/arm")
        self.hardware = None
        self.pca_lock = None
        self.wheel_gate = None
        self.mobile = None
        self.controller_epoch = str(uuid.uuid4())
        self.status_sequence = 0
        try:
            self._configure()
        except Exception:
            self.close()
            self.destroy_node()
            raise

    def _configure(self):
        settings = {name: self.declare_parameter(name, value, ParameterDescriptor(read_only=True)).value
                    for name, value in DEFAULTS.items()}
        self.mode = settings["hardware"]
        if self.mode not in ("mock", "real"):
            raise ValueError("hardware must be mock or real")
        self.frequency = settings["control_frequency_hz"]
        if not math.isfinite(self.frequency) or not 1 <= self.frequency <= 100:
            raise ValueError("control_frequency_hz must be in [1,100]")
        self.wall_clock = Clock(clock_type=ClockType.SYSTEM_TIME)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        timing = PwmTiming(settings["pwm_frequency_hz"], settings["oscillator_hz"])
        share = Path(get_package_share_directory("arm_control"))
        desktop = self.declare_parameter("desktop_pwm", False, ParameterDescriptor(read_only=True)).value
        mobile_key = os.environ.get('TWINSIGHT_MOBILE_KEY')
        if mobile_key and not (desktop and self.mode == 'real'):
            raise ValueError('The supervised mobile bridge requires real desktop PWM mode')
        lifecycle_path = self.declare_parameter("lifecycle_path", "", ParameterDescriptor(read_only=True)).value
        desktop_path = self.declare_parameter("desktop_config_path", "", ParameterDescriptor(read_only=True)).value
        default_profile = share/"config"/"arm_lifecycle.simulation.json"
        self.desktop_path = ''
        self.pca_status = ''
        if desktop:
            if settings["calibration_path"] or lifecycle_path:
                raise ValueError("Legacy angular files are for desktop_pwm:=false. Run desktop.sh migrate and use desktop_config_path for desktop PWM.")
            if (settings['i2c_bus'], settings['i2c_address'], settings['pwm_frequency_hz']) != (1, 64, 50):
                raise ValueError('desktop PWM requires I2C bus 1, address 0x40 and nominal 50 Hz')
            self.desktop_path = str(Path(desktop_path) if desktop_path else share/"config"/"desktop_pwm.json")
            joints, config = load_desktop_config(self.desktop_path, default_profile, timing,
                                                 physical_ranges=self.mode == 'real', mock_gripper=self.mode == 'mock')
        else:
            if desktop_path:
                raise ValueError('desktop_config_path requires desktop_pwm:=true')
            joints = load_calibration(settings["calibration_path"] or share/"config"/"arm_calibration.yaml", timing)
            config = load_lifecycle_config(lifecycle_path or default_profile, joints)
        if self.mode == "real":
            from .pca9685_driver import acquire_pca_lock
            self.pca_lock = acquire_pca_lock(settings["i2c_bus"], settings["i2c_address"])
            if desktop:
                from ros_robot_controller.wheel_interlock import WheelGate, unfenced_motor_processes
                self.wheel_gate = WheelGate()
                writers = unfenced_motor_processes()
                if writers or not self.wheel_gate.acquire(arm=True):
                    raise RuntimeError(f'Wheel hold unconfirmed (unfenced UART PIDs: {writers}). Stop the chassis and use the updated motor receiver or stop its owning service.')
                self.last_wheel_audit = float('-inf')
        self.hardware = ServoHardware(joints, timing, mock=self.mode == "mock",
                                      bus_id=settings["i2c_bus"], address=settings["i2c_address"])
        self.base_stop = self.create_client(Trigger, "/base/stop")
        self.lifecycle = ArmLifecycle(joints, self.hardware, config, stop_base=None if desktop else self._stop_base)
        chassis = None
        if desktop and self.mode == 'mock':
            from controller.base_guard import BaseCommandGuard
            chassis = BaseCommandGuard()
        if mobile_key:
            from .mobile_chassis import MobileChassis
            self.mobile = MobileChassis(self, self.wheel_gate, mobile_key, config['mobile_wheels'])
            chassis = self.mobile.guard
        pose_path = Path(self.desktop_path).with_name('taught_poses.json') if desktop and self.mode == 'real' else None
        self.desktop = DesktopPwm(self.lifecycle, self.controller_epoch, chassis=chassis,
                                  pose_path=pose_path, mobile=self.mobile) if desktop else None
        self.last_subsystem_tick = time.monotonic()
        if self.desktop:
            self.hardware.pulse_limits = self.desktop.bounds
            self.create_subscription(String, "pwm_commands", self._desktop_command, 1)
            self.desktop_authorization = self.create_publisher(String, "desktop_authorization", 1)
            self.create_timer(.05, self._issue_desktop_grant, clock=self.steady_clock)
            self.check_desktop_pca()
            self.get_logger().info(f"Desktop file {self.desktop_path}; pulse bounds {self.desktop.bounds}; {self.pca_status}")
            if self.desktop.joint_ranges.ignored:
                self.get_logger().warning(f"Saved joint limits need review for channels {self.desktop.joint_ranges.ignored}; using base limits")
        self.status = self.create_publisher(String, "status", STATUS_QOS)
        self.states = self.create_publisher(JointState, "joint_states", 1)
        self.details = {topic: self.create_publisher(String, topic, STATUS_QOS) for topic in
                        ("lifecycle", "feedback_status", "hardware_capabilities", "power", "fault", "trajectory_progress")}
        if not self.desktop:
            self.create_subscription(JointState, "joint_commands", self._command, 1)
            self.create_subscription(JointState, "joint_references", self._reference, 1)
        if not self.desktop:
            self.create_subscription(String, "heartbeat", self._heartbeat, 1)
        self.create_subscription(String, "mock_fault", self._mock_fault, 1)
        self.create_service(SetBool, "enable", self._enable)
        self.create_service(Trigger, "stop", self._stop)
        self.create_service(Trigger, "release_outputs", self._release)
        self.create_service(Trigger, "home", lambda request, response: self._request("home", response))
        for action in ("initialize", "park", "shutdown", "reset_fault", "cancel"):
            self.create_service(Trigger, action, lambda request, response, action=action: self._request(action, response))
        for action in ("confirm_parked", "confirm_support"):
            self.create_service(SetBool, action, lambda request, response, action=action:
                                self._confirmation(action, request, response))
        self.cutoff_ns = self.wall_clock.now().nanoseconds
        self.last_heartbeat_stamp = 0
        self.last_status_at = float("-inf")
        self.last_detail_at = float("-inf")
        self.last_rejection_at = float("-inf")
        self.create_timer(1/self.frequency, self._tick, clock=self.steady_clock)
        self.get_logger().info(f"Arm lifecycle {self.mode} UNKNOWN. Hardware opening deferred; motion disabled.")
        self._publish_status()

    def _stop_base(self, reason):
        if self.base_stop.service_is_ready():
            self.base_stop.call_async(Trigger.Request())
        else:
            self.get_logger().warning("Base stop service unavailable: " + reason)

    def check_desktop_pca(self):
        if self.mode == 'mock':
            self.pca_status = 'Mock; no I2C access'
            return True
        try:
            mode = probe_pca()
        except (OSError, ValueError, ImportError) as exc:
            self.pca_status = f'PCA9685 communication unavailable: {exc}'
            return False
        self.pca_status = f'PCA9685 0x40 responded (MODE1 0x{mode:02x}); no output initialization'
        return True

    def _fresh(self, stamp):
        value = stamp.sec*1_000_000_000+stamp.nanosec
        return command_age(value, self.wall_clock.now().nanoseconds, self.cutoff_ns,
                           self.lifecycle.config["command_timeout_sec"])

    def _heartbeat(self, message):
        try:
            stamp = float(message.data)
            now = time.time()
            if not math.isfinite(stamp) or not self.last_heartbeat_stamp < stamp <= now or now-stamp > self.lifecycle.config["operator_timeout_sec"]:
                raise ValueError("stale/future/replayed operator heartbeat")
            self.last_heartbeat_stamp = stamp
            self.lifecycle.heartbeat(time.monotonic())
        except ValueError as exc:
            self._warn(exc)

    def _command(self, message):
        try:
            age = self._fresh(message.header.stamp)
            self.lifecycle.command(list(message.name), list(message.position), time.monotonic(), age)
        except (ValueError, HardwareError) as exc:
            self._warn(exc)
        self._publish_status()

    def _desktop_command(self, message):
        try:
            packet = json.loads(message.data)
            if self.wheel_gate and isinstance(packet, dict) and packet.get('action') in ('activate', 'enable'):
                self._audit_wheel_gate(force=True)
            action = self.desktop.receive(packet, time.monotonic(), self._prepare_desktop_activation)
            if action in ('vr_stream', 'vr_stream_hold', 'vr_gripper'):
                return  # The control timer publishes commanded feedback.
        except (ValueError, HardwareError) as exc:
            self.desktop.last_result = str(exc)
            self._warn(exc)
        self._publish_status()

    def _issue_desktop_grant(self):
        grant = self.desktop.issue(time.monotonic())
        if grant:
            self.desktop_authorization.publish(String(data=json.dumps(grant)))

    def _prepare_desktop_activation(self):
        if self.mode == "real":
            if not all(self.lifecycle.config[key] for key in FLAGS) or any(not j.verified for j in self.lifecycle.joints.values()):
                raise ValueError('Desktop physical commissioning is incomplete; outputs remain inhibited')
            if not self.check_desktop_pca():
                raise ValueError(self.pca_status)

    def _reference(self, message):
        # References never assert physical support or allow direct servo writes.
        try:
            self._fresh(message.header.stamp)
            if self.lifecycle.state not in (State.UNKNOWN, State.PARKED) or self.hardware.outputs_enabled:
                raise ValueError("reference updates require an inactive supported-start procedure")
            if list(message.name) != self.lifecycle.names:
                raise ValueError("all ordered joints required")
            values = list(message.position)
            self.hardware.validate_angles(values)
            park = self.lifecycle.config["profiles"]["PARK"]
            if any(abs(a-b) > 1e-6 for a, b in zip(values, park)):
                raise ValueError("reference must match configured PARK; do not infer support from references")
            self.lifecycle.reference = values
            self.get_logger().info("PARK reference registered; confirm actual mechanical support explicitly.")
        except (ValueError, HardwareError) as exc:
            self._warn(exc)

    def _request(self, action, response):
        try:
            if self.desktop and action in ("enable", "initialize"):
                raise ValueError("Desktop PWM mode requires an authorized desktop session for activation")
            if self.desktop and action == 'reset_fault':
                self.desktop.subsystems.require_arm()
                if self.mode == 'real':
                    self._audit_wheel_gate(force=True)
                    if not self.check_desktop_pca():
                        raise ValueError(self.pca_status)
            if self.desktop and action in ('home', 'park', 'shutdown', 'confirm_parked', 'confirm_support'):
                self.desktop.subsystems.require_arm()
                if action in ('home', 'park') and self.desktop.subsystems.mode.value != 'ARM_ONLY':
                    raise ValueError('Arm movement requires ARM_ONLY permission')
            if self.desktop and self.mode == "real":
                if action in ("home", "park", "shutdown"):
                    raise ValueError("Desktop return trajectories are unavailable until a safe physical path is commissioned")
            if self.desktop and self.desktop.owner and self.lifecycle.state == State.TELEOPERATION and action not in ("disable",):
                raise ValueError("Disable the desktop PWM session before a lifecycle motion request")
            operation_id = self.lifecycle.request(action, time.monotonic())
            if self.desktop:
                self.desktop.invalidate_grants()
                if action in ('disable', 'reset_fault'):
                    self.desktop.clear_owner()
                if action == 'reset_fault':
                    self.desktop.activation_session = ''
                    ranges = self.desktop.joint_ranges
                    if ranges.active and not self.hardware.outputs_enabled:
                        ranges.finish(self.desktop, ranges.previous)
            self.cutoff_ns = self.wall_clock.now().nanoseconds
            response.success = True
            response.message = f"{action} accepted; operation_id={operation_id}; observe /arm/lifecycle for completion"
        except (ValueError, HardwareError) as exc:
            response.success = False
            response.message = str(exc)
        self._publish_status()
        return response

    def _enable(self, request, response):
        return self._request("enable" if request.data else "disable", response)

    def _confirmation(self, action, request, response):
        if not request.data:
            response.success, response.message = False, "Explicit data=true operator confirmation required"
            return response
        return self._request(action, response)

    def _stop(self, request, response):
        self.lifecycle.stop()
        if self.desktop:
            self.desktop.subsystems.hold_drive('stopped by operator')
            self.desktop.invalidate_grants()
            self.desktop.clear_owner()
            self.desktop.activation_session = ''
        self.cutoff_ns = self.wall_clock.now().nanoseconds
        response.success = True
        response.message = "Motion stopped; prior PWM held. Lifecycle recovery/enable is explicit."
        self._publish_status()
        return response

    def _release(self, request, response):
        try:
            self.lifecycle.release_outputs()
            response.success, response.message = True, "PWM released after support confirmation; supply is separate."
        except (ValueError, HardwareError) as exc:
            response.success, response.message = False, str(exc)
        self._publish_status()
        return response

    def _mock_fault(self, message):
        if self.mode != "mock":
            self.get_logger().warning("Mock injection rejected in real mode")
            return
        try:
            values = json.loads(message.data)
            if not isinstance(values, dict) or any(type(value) is not bool for value in values.values()):
                raise ValueError("mock fault values must be booleans")
            allowed = {"voltage_drop", "overcurrent", "power_loss", "init_failure", "write_failure",
                       "missing_feedback", "communication_loss", "restart"}
            if set(values)-allowed: raise ValueError("unknown mock injection")
            power = self.hardware.power
            if "voltage_drop" in values: power.undervoltage = values["voltage_drop"]
            if "overcurrent" in values: power.overcurrent = values["overcurrent"]
            if "power_loss" in values: power.supply_enabled = not values["power_loss"]
            if "init_failure" in values: self.hardware.fail_initialize = values["init_failure"]
            if "write_failure" in values: self.hardware.fail_write = values["write_failure"]
            if "missing_feedback" in values: self.hardware.missing_feedback = values["missing_feedback"]
            if "communication_loss" in values: self.lifecycle.injected_communication_loss = values["communication_loss"]
            if values.get("restart"): self.lifecycle.restart()
        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            self._warn(exc)

    def _warn(self, exception):
        now = time.monotonic()
        if now-self.last_rejection_at >= 1:
            self.last_rejection_at = now
            self.get_logger().warning("Arm request rejected: "+str(exception))

    def _publish_status(self):
        now = time.monotonic()
        vr = self.desktop and (self.desktop.owner_kind == 'vr' or self.desktop.subsystems.drive_owner)
        if now-self.last_status_at < (.06 if vr else .2): return
        self.last_status_at = now
        snapshot = self.lifecycle.snapshot()
        snapshot.update(stamp_sec=time.time(), controller_epoch=self.controller_epoch)
        # Configuration provenance for the minimal client; these are declarations,
        # never inferred measurements of physical position or electrical power.
        snapshot.update(
            calibration_ready=self.mode == 'mock' or (
                all(j.verified for j in self.lifecycle.joints.values()) and
                not self.lifecycle.config['simulation_only'] and
                all(self.lifecycle.config[k] for k in
                    ('physically_verified', 'hardware_commissioned', 'activation_validated'))),
            minimum_rad=[j.min_angle_rad for j in self.lifecycle.joints.values()],
            maximum_rad=[j.max_angle_rad for j in self.lifecycle.joints.values()],
            velocity_rad_s=self.lifecycle.config['max_velocity_rad_s'],
            acceleration_rad_s2=self.lifecycle.config['max_acceleration_rad_s2'])
        if self.desktop:
            self.status_sequence += 1
            snapshot["status_sequence"] = self.status_sequence
            snapshot["pwm"] = self.desktop.snapshot(snapshot)
            snapshot["pwm"].update(config_path=self.desktop_path, pca_status=self.pca_status)
            snapshot["coordinate_units"] = "pwm_delta_us"
            if self.mode == "real":
                snapshot['allowed_actions'] = [action for action in snapshot['allowed_actions']
                                               if action not in ('home', 'park', 'shutdown')]
        low_state = "enabled" if snapshot["motion_enabled"] else "faulted" if self.lifecycle.state == State.FAULT else "disabled"
        self.status.publish(String(data=self.mode+" "+low_state))
        encoded = json.dumps(snapshot, allow_nan=False)
        self.details["lifecycle"].publish(String(data=encoded))
        if now-self.last_detail_at < .2:
            return
        self.last_detail_at = now
        self.details["feedback_status"].publish(String(data=json.dumps({key: snapshot[key] for key in
            ("joint_names","requested","commanded","estimated","measured","position_source","position_valid",
             "requested_valid","commanded_valid","estimated_valid","measured_valid","measured_available","feedback_age_sec","feedback_fresh")}, allow_nan=False)))
        self.details["hardware_capabilities"].publish(String(data=json.dumps(snapshot["capabilities"], allow_nan=False)))
        self.details["power"].publish(String(data=json.dumps(snapshot["power"], allow_nan=False)))
        self.details["fault"].publish(String(data=json.dumps({key: snapshot[key] for key in ("fault_code","fault_reason","state")})))
        self.details["trajectory_progress"].publish(String(data=json.dumps({key: snapshot[key] for key in
            ("operation","operation_id","progress","command_complete","physical_arrival_verified","state")})))

    def _tick(self):
        now = time.monotonic()
        if self.wheel_gate:
            try:
                self._audit_wheel_gate()
            except ValueError as exc:
                if self.lifecycle.state != State.FAULT:
                    self.lifecycle.fault('WHEEL_INTERLOCK', str(exc))
                    self._warn(exc)
        if self.desktop and self.lifecycle.state == State.TELEOPERATION:
            self.desktop.expire_vr(now)
        self.lifecycle.tick(now)
        if self.desktop:
            self.desktop.subsystems.tick(now, now-self.last_subsystem_tick, self.desktop.arm_held_for_drive())
            if self.mobile:
                self.mobile.publish(self.desktop.subsystems.mode.value == 'DRIVE_ONLY')
        self.last_subsystem_tick = now
        snapshot = self.lifecycle.snapshot()
        message = JointState()
        message.header.stamp = self.wall_clock.now().to_msg()
        if not self.desktop and snapshot["position_valid"] and len(snapshot["estimated"]) == len(self.lifecycle.names):
            message.name = self.lifecycle.names
            message.position = snapshot["measured"] if snapshot["measured_valid"] else snapshot["estimated"]
        self.states.publish(message)
        self._publish_status()

    def close(self):
        try:
            if self.mobile:
                self.mobile.close()
                self.mobile = None
        finally:
            self._close_hardware()

    def _close_hardware(self):
        try:
            if self.hardware:
                # Preserve last PWM on exit.
                self.hardware.close()
        finally:
            try:
                if self.pca_lock:
                    self.pca_lock.close()
                    self.pca_lock = None
            finally:
                if self.wheel_gate:
                    self.wheel_gate.close()
                    self.wheel_gate = None

    def _audit_wheel_gate(self, force=False):
        from ros_robot_controller.wheel_interlock import unfenced_motor_processes
        now = time.monotonic()
        if not force and now-self.last_wheel_audit < .4:
            return
        self.last_wheel_audit = now
        if unfenced_motor_processes():
            raise ValueError('Unfenced UART motor process detected; hold arm and stop the legacy motor launch')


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
