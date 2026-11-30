# Arm lifecycle: run and integrate

The Python `ArmLifecycle` is the physical robot's motion authority. The ROS node defers constructing the real PCA9685 until support, all six calibrations, named configurations and commissioning/activation gates pass preflight. Shipped configurations cannot activate real hardware. The C# backend implements the same operator contract for offline simulation; it never opens I2C.

## No-hardware controller demo

From the repository root on this laptop:

```powershell
Push-Location turbopi_ros2/ros2_ws/src/arm_control
& ../../../../.venv/Scripts/python.exe -B -m arm_control.lifecycle_cli
& ../../../../.venv/Scripts/python.exe -B -m unittest discover -s test -v
Pop-Location
```

The existing virtual environment contains PyYAML. Elsewhere use Python 3.10+ with PyYAML installed, then run `python -B -m arm_control.lifecycle_cli` from the package directory. The demo opens no ROS socket or hardware and prints UNKNOWN, READY, TELEOPERATION, PARKING and supported shutdown snapshots. It uses simulated time, not real servo timing.

Unity: open the existing project in 6000.5.9f1 and `Assets/Scenes/ArmTeleopWorkspace.unity`, press Play, then use **Supported PARK confirmed → Initialize → READY → Enable teleoperation**. Request Park, wait for command completion, confirm support, then request shutdown. See [Quest/editor validation](quest-build-and-test.md). The root-level keyboard alone cannot initialize the lifecycle.

## ROS mock controller

These commands require an existing ROS 2 Humble environment; ROS is not installed on the Windows development host. No new ROS distribution or message framework is required.

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select arm_control controller
source install/setup.bash
ros2 launch arm_control arm.launch.py hardware:=mock
```

In separate sourced terminals run the existing mock base/odometry setup and ROS-TCP endpoint described in [the transport guide](teleop-ros-contract.md), then choose ROS mock in Unity. Keep only one operator command source active. Unity publishes the operator heartbeat automatically while its transport ticks. The standalone arm can also be exercised without Unity; keep the following heartbeat running in another terminal:

```bash
python3 -c 'import time,rclpy; from std_msgs.msg import String; rclpy.init(); n=rclpy.create_node("arm_operator_heartbeat"); p=n.create_publisher(String,"/arm/heartbeat",1); exec("while rclpy.ok():\n p.publish(String(data=str(time.time())))\n rclpy.spin_once(n,timeout_sec=0.2)")'
```

Then request supported mock startup:

```bash
ros2 service call /arm/confirm_parked std_srvs/srv/SetBool '{data: true}'
ros2 service call /arm/initialize std_srvs/srv/Trigger '{}'
ros2 topic echo /arm/lifecycle
# In another terminal, after observing READY:
ros2 service call /arm/enable std_srvs/srv/SetBool '{data: true}'
# Stop is a fault/hold request, never an electrical supply cutoff:
ros2 service call /arm/stop std_srvs/srv/Trigger '{}'
```

Enabling starts a 0.5 s command lease. Publish fresh stamped joint commands continuously during a supervised session; a heartbeat alone cannot keep teleoperation enabled. To park from READY or TELEOPERATION, call `/arm/park`; observe PARKING with `command_complete:true`; confirm actual support using `/arm/confirm_support` SetBool true. Then `/arm/shutdown` completes a supported release. If a fault leaves PWM active, correct the cause, mechanically support the arm, declare `/arm/confirm_support`, then `/arm/reset_fault`; the result is UNKNOWN and requires a new supported PARK confirmation and initialization. Do not declare support as a way to skip physically placing the arm on a support.

## Requests and status

| Interface | Type | Meaning |
|---|---|---|
| `/arm/initialize`, `/arm/home`, `/arm/park`, `/arm/shutdown` | `std_srvs/Trigger` | Accept an operation; response supplies operation ID, not physical completion |
| `/arm/cancel` | `std_srvs/Trigger` | Interrupt initialization/trajectory, hold prior PWM, latch fault |
| `/arm/enable` | `std_srvs/SetBool` | True only from READY; false blocks teleoperation while holding |
| `/arm/confirm_parked` | `std_srvs/SetBool` | True declares actual known configured PARK plus mechanical support; false rejected |
| `/arm/confirm_support` | `std_srvs/SetBool` | True declares support after PARK command completion, or support for eligible fault release |
| `/arm/stop`, `/arm/reset_fault`, `/arm/release_outputs` | `std_srvs/Trigger` | Hold/stop; explicit eligible reset to UNKNOWN; release only with confirmed support |
| `/arm/joint_commands` | `sensor_msgs/JointState` | Named radian targets; TELEOPERATION only, finite/in-limit/fresh wall stamp required |
| `/arm/joint_references` | `sensor_msgs/JointState` | Complete configured PARK references while inactive; does not establish support or drive hardware |
| `/arm/heartbeat` | `std_msgs/String` | Strictly increasing UTC Unix seconds as a numeric string, normally 5 Hz |
| `/arm/joint_states` | `sensor_msgs/JointState` | Simulated or command-estimated positions, explicitly identified by feedback status; never claimed encoder measurements |
| `/arm/lifecycle` | `std_msgs/String` JSON schema 1 | Authoritative state, operation ID/progress, allowed actions, position provenance, fault and power/capabilities |
| `/arm/feedback_status`, `/arm/hardware_capabilities`, `/arm/power`, `/arm/fault`, `/arm/trajectory_progress` | `std_msgs/String` JSON | Corresponding diagnostic subsets |
| `/arm/status` | `std_msgs/String` | Compatibility `mock/real enabled/disabled/faulted` status |
| `/arm/mock_fault` | `std_msgs/String` JSON | Mock-only fault injection; rejected by the real backend |

Joint order is base, shoulder, elbow, wrist_pitch, wrist_roll, gripper with `_joint` suffixes. Angles are radians relative to the configured CAD-rest convention; pulse widths are microseconds. Base commands retain ROS FLU, m/s and rad/s. Source message timestamps use UTC/system time; watchdogs and trajectories use monotonic time. Synchronize clocks for ROS mode. Default robot control rate is 30 Hz; diagnostic publication is 5 Hz; operator heartbeat lease is 1 s and command/estimated-feedback leases are 0.5 s, configurable in JSON. `watchdog_timeout_sec` is retained for launch compatibility; lifecycle timing is owned by the JSON values.

Long operations use accepted requests plus an incrementing operation ID, continuously published status/progress and cancellation. This reuses std services/messages instead of adding custom action generation. Wait for status of the accepted operation, not a successful service response. There is one active operation; requests outside `allowed_actions` are rejected. Physical arrival remains false without a validated measurement implementation. A future ROS action wrapper can adapt this authority without changing its motion rules.

Canonical JSON fields include `state`, `mode`, `operation`, `operation_id`, `progress`, `command_complete`, `physical_arrival_verified`, `support_confirmed`, `position_valid`, `position_source`, `requested`, `commanded`, `estimated`, `measured`, `measured_available`, `outputs_enabled`, `outputs_known`, `servo_power_known`, `servo_power_on`, `capabilities`, `power`, `fault_code`, `fault_reason`, `allowed_actions`, `joint_names`, `stamp_sec` and `controller_epoch`. Empty measured arrays mean unavailable. Requested and command estimates do not acquire measurement validity by being republished with a fresh timestamp.

Mock injection example:

```bash
ros2 topic pub --once /arm/mock_fault std_msgs/msg/String '{data: "{\"voltage_drop\":true}"}'
ros2 topic pub --once /arm/mock_fault std_msgs/msg/String '{data: "{\"voltage_drop\":false}"}'
```

Supported booleans are `voltage_drop`, `overcurrent`, `power_loss`, `init_failure`, `write_failure`, `missing_feedback`, `communication_loss`, `restart`. Clearing them never resumes motion. The mock hardware also exposes gravity torques, holding budgets and illustrative inertia for direct Python tests. This simplified collapse model is separate from normal Unity commanded-pose rendering and is not a calibrated rigid-body simulation. Unity exposes its own delay and fault toggles in OfflineRobotTransport.

## Physical commissioning boundary

Preserve the simulation profile. Create a separately reviewed lifecycle file with measured PARK/HOME/TEST, actual rate limits, required telemetry and validated activation procedure; supply it using `lifecycle_path:=...` alongside measured `calibration_path:=...`. The flags `simulation_only:false`, `physically_verified:true`, `hardware_commissioned:true`, `activation_validated:true` and all six joint `verified:true` are evidence declarations, not calibration routines.

The PCA initializes with all 16 outputs off. Opening it on an unsupported loaded arm could remove holding torque; startup is deliberately deferred. It must be dedicated to this arm unless board-wide reset has been accounted for. Channel writes are sequential, not atomic. Electrical power switching, power sensors and encoders are optional extension interfaces, with no implemented real sensor/switch driver. Without them, physical supply and actual arrival remain unobservable. A future feedback adapter must supply and validate real measurement freshness; current feedback freshness is the controller/command-estimate stream.

On faults the base stop service is requested and the base's independent watchdog remains active. The arm blocks targets and preserves last validated PWM where possible; it does not blindly cut power or guess an automatic parking trajectory. Unknown/partial hardware-write state requires support before reset. A complete electrical failure cannot be fixed by software. Follow the [commissioning checklist](physical-commissioning.md) and [mechanical support concept](mechanical-support-concept.md).

Live ROS services/endpoint, Raspberry Pi I2C, servo power and Quest operation were not exercised remotely. Run the above mock workflow on a sourced Humble system before deployment, verify service types with `ros2 service list -t`, test heartbeat/command loss, and check reconnect stays disabled. The existing Android APK predates this lifecycle revision and must be rebuilt.
