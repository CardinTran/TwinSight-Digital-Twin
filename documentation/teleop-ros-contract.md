# Robot transport and the ROS contract

The new teleoperation workspace separates input and kinematics from a `RobotTransport`. The same motion coordinator can use `OfflineRobotTransport` without ROS, or `RosRobotTransport` through the project's existing ROS-TCP-Connector and ROS 2 Humble endpoint. No cloud service is involved.

The lifecycle extension adds robot-side authority before this transport can enable motion. Follow [arm lifecycle interfaces](arm-lifecycle-ros.md) for supported-PARK confirmation, initialization, asynchronous progress/cancel, parking, fault recovery and heartbeat. An old client calling `/arm/enable` immediately after node startup is intentionally rejected. The original direct `ArmMotion` class remains for regression/bench compatibility, but ROS command routes now pass through the lifecycle controller.

## Start with the offline controller

`OfflineRobotTransport` owns a deterministic `SimulatedRobot`. Joint targets and reported positions are separate arrays. The simulator integrates velocity and acceleration-limited movement rather than echoing the requested pose. The base supports forward, lateral and yaw commands. All limits in the default configuration are development examples, not measured robot capabilities.

The component exposes command communication delay, movement delay, feedback delay, disconnected, stale-feedback and fault switches. A stale-feedback switch freezes reports; disconnect clears pending commands and reports. Recovery never enables motion. Clearing a fault also leaves the controller disabled. Explicit enable requires a new, fresh report following reconnect.

Simulator time comes from `Tick(now, dt)` using monotonic seconds. Reported `sourceUtc` uses an origin captured at the first tick, so it is UTC like ROS feedback, while `receivedAt` remains monotonic. Tests can advance the simulation clock without sleeping or requiring hardware.

## ROS mock test, without robot hardware

Build the existing `arm_control` and `controller` packages in a sourced Humble workspace. Then run separate terminals:

```bash
ros2 launch arm_control arm.launch.py hardware:=mock
ros2 run controller mock_base
ros2 run ros_tcp_endpoint default_server_endpoint --ros-args -p ROS_IP:=YOUR_HOST_IP
```

Do **not** run physical base bringup, another `/odom` publisher, or another command source alongside this test. `mock_base` never imports motor/serial drivers. It publishes simulated `/odom` and `base mock ...` status. The arm mock uses the existing PWM mock driver and publishes estimated joint states. The richer configurable delay simulation lives in the Unity offline transport.

On `RosRobotTransport`, leave **Expect Mock Arm** true. The adapter checks both arm and base status modes before enabling either controller; a mock arm paired with a physical base is rejected. In hardware mode the explicit **Hardware Configuration Confirmed** gate is also required. This is a software commissioning gate, not a measurement or physical safety certification.

Motion begins only after an operator enable request, acceptance by both controllers, fresh timestamped feedback, and a valid command. Test stop/re-enable, disconnect, and stale feedback before any physical deployment.

## Message contract

| Interface | Type | Units and behavior |
|---|---|---|
| `/arm/joint_commands` | `sensor_msgs/msg/JointState` | Named positions in radians; source UTC header stamp; matching nonempty unique arrays. Velocity/effort unused. |
| `/arm/joint_states` | `sensor_msgs/msg/JointState` | Estimated or simulated positions, source timestamp; controller publishes at 30 Hz by default. |
| `/arm/status` | `std_msgs/msg/String` | `mock enabled`, `real disabled`, `real stopped`, `real faulted`, etc.; state changes plus 5 Hz heartbeat. |
| `/arm/enable` | `std_srvs/srv/SetBool` | Explicitly allow commands, or disable and hold existing PWM. |
| `/arm/stop` | `std_srvs/srv/Trigger` | Clear motion targets and latch stopped; explicit enable required to resume. Holds PWM. |
| `/base/cmd_vel_stamped` | `geometry_msgs/msg/TwistStamped` | `linear.x` forward m/s, `linear.y` left m/s, `angular.z` CCW rad/s; UTC stamp; empty frame or `base_link`. Other components must be zero. |
| `/base/enable` | `std_srvs/srv/SetBool` | Explicitly enable or disable the guarded base controller. |
| `/base/stop` | `std_srvs/srv/Trigger` | Immediate zero motor command and latched stop. |
| `/base/status` | `std_msgs/msg/String` | `base mock enabled` or `base real enabled`, plus disabled/stopped/fault reasons; 30 Hz. |
| `/odom` | `nav_msgs/msg/Odometry` | Source UTC stamp, ROS pose and body twist. Physical repository odometry is currently an estimate; the mock explicitly simulates it. |

The Unity adapter supports 10–20 Hz commands from the coordinator; controllers have a default 0.5-second watchdog. Feedback and status source/arrival freshness are checked separately. Joint feedback rejects duplicates, nonfinite/out-of-limit values, missing names, source timestamp replay, and stale/future source stamps. ROS commands require strictly increasing local sequence numbers; the base additionally rejects repeated source stamps. Clocks must be synchronized between Quest/PC and the ROS host.

ROS uses forward-left-up (FLU). Unity uses right-up-forward. New workspace positions map `(x,y,z)` to `(-y,z,x)`, rotations `(qx,qy,qz,qw)` to `(qy,-qz,-qx,qw)`. A positive ROS yaw turns Unity forward toward Unity left. These conversions are covered by an automated test; the original scene's older orientation script is preserved.

## Important base compatibility change

The active `controller.mecanum` node now defaults to **disabled** and accepts only `/base/cmd_vel_stamped`. It does not subscribe to the legacy `/cmd_vel` topic by default, so a second unchecked input path cannot bypass the guard. A watchdog publishes zero output after timeout and latches stopped. Finite values, speed limits, source freshness, frame/components and duplicate timestamps are validated before motor conversion. Normal acceleration is limited; stop intentionally requests immediate zero. The firmware/actuator response is unverified.

The original bringup launch file has not been edited. Older keyboard, VR and autonomous nodes that publish `/cmd_vel` need an explicit compatibility choice during commissioning:

```bash
ros2 run controller mecanum --ros-args -p accept_legacy_cmd_vel:=true
ros2 service call /base/enable std_srvs/srv/SetBool '{data: true}'
```

Run only one base controller. This example is not an instruction to start the physical robot during remote development. Legacy input still passes bounds, enable, acceleration and watchdog checks, but `Twist` has no source timestamp, so freshness can only be assessed at receipt. Prefer stamped commands for teleoperation. The raw low-level motor topic remains a hardware-driver interface; do not run another node writing it during supervised teleoperation.

The existing temporary odometry timeout never stopped motors. The new guard lives in the actual motor-command path rather than relying on that estimator.

## Fault and stop behavior

Stop, watchdog expiry, input loss handled by the coordinator, or communication loss invalidates motion enable. Buffered offline commands are cleared on stop/reconnect; ROS controllers reject commands older than their latest enable boundary. A fresh report and an explicit operator enable are required after recovery. The ROS adapter also waits for both enable acknowledgements and matching controller modes.

An arm software stop **holds existing PWM**. It does not remove torque. `/arm/release_outputs` is a separate existing operation for a supported arm while disabled. These software mechanisms do not replace an independent physical emergency-stop or prove loaded-arm stability.

## Validation and limitations

Pure Python guard tests run without ROS using:

```bash
cd turbopi_ros2/ros2_ws/src/driver/controller
python -B -m unittest discover -s test -p test_base_guard.py -v
```

The arm tests require the existing small PyYAML dependency. Unity `TransportTests` cover offline command/report separation, motion bounds, delays, stop/re-enable, invalid/replayed input, lateral motion, coordinate conventions and recovery. Actual executed results are recorded in the development report; these instructions alone are not a passing result.

The ROS adapter and nodes must still be exercised together in a ROS-capable environment. This Windows development session has no running ROS graph. Source clocks, ROS-TCP delay, service races, actual firmware stop behavior, driver startup, power and physical motion require later supervised commissioning. Arm acceleration limiting is presently supplied by Unity and the offline model; the existing ROS arm core independently limits speed and joint range, but does not claim a physically validated acceleration profile.
