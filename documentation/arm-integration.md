# Desktop robotic arm integration

In Unity 6000.5.9f1 choose **TwinSight → Play desktop arm controls**. The six sliders appear in the **Game** view. You can also open `TwinSight_dev_v1_unity/Assets/Scenes/ArmIntegration.unity` directly and press **Play**. The scene opens disconnected and you can try the sliders immediately as a local preview. Preview edits do not move the CAD model or send commands. Enabling control loads the controller's current pulses into the sliders. Use **Show feedback** to see accepted, commanded, and estimated values.

## Deploy and connect

From the repository root on the development MacBook, run `bash scripts/demo/deploy.sh`. This updates the existing Humble workspace, backs up its package sources and preserves the saved calibration and lifecycle files. It builds the existing ROS-TCP Endpoint, including the Humble empty Trigger compatibility fix.

The commands below run on the Pi host against the existing `TurboPi` container. Each `docker exec -it` command stays in the foreground. Use separate terminals for the controller and endpoint. On a different Linux Humble installation, source Humble and the built workspace and run the same inner `ros2` commands.

In Unity, select **Arm desktop controls** for the default **Robot Ip** and **Tcp Port** fields. In Play Mode you can edit both before pressing **Connect**. Use the Pi address reachable from Windows, normally `192.168.149.1`. Windows talks TCP to the endpoint. The endpoint and controller must share the same ROS domain. Synchronize Windows and Pi UTC before startup. A timestamp ahead of robot receipt, before the latest transition, or older than the configured watchdog is rejected.

For Pi host networking, test reachability from Windows with `Test-NetConnection 192.168.149.1 -Port 10000`. If Docker uses bridge networking, use a port already exposed by that container. Keep the endpoint on the trusted robot network.

## Mock acceptance test

Use a separate DDS domain and TCP port so this test cannot address the physical controller. The port must be reachable from Unity through the existing network setup.

```bash
docker exec -it -e ROS_DOMAIN_ID=54 TurboPi bash -lc 'source /opt/ros/humble/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash && ros2 launch arm_control arm.launch.py hardware:=mock desktop_pwm:=true'
```

```bash
docker exec -it -e ROS_DOMAIN_ID=54 TurboPi bash -lc 'source /opt/ros/humble/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash && ros2 run ros_tcp_endpoint default_server_endpoint --ros-args -p ROS_IP:=0.0.0.0 -p ROS_TCP_PORT:=10001'
```

1. Verify `Test-NetConnection 192.168.149.1 -Port 10001` from Windows.
2. Press Play. Set IP to `192.168.149.1` and port to `10001`. Click **Connect**, then verify **MOCK / UNKNOWN** and empty actuator feedback. All motion controls should remain inactive.
3. Click **Confirm supported PARK**, wait for PARKED, then click **Initialize arm** and wait for READY. The synthetic mock HOME equals PARK at 1500 µs on all six channels. For physical hardware the operator must confirm support and clearance before either step.
4. Click **Enable desktop control**. Wait for the ownership acknowledgement. The sliders start at the controller's commanded pulses. For a six-channel check, request **1600, 1400, 1600, 1600, 1400, 1400** and click **Apply pulses**. Turn on **Show feedback** to see accepted, commanded, and estimated values. The CAD view follows the reported state.
5. Click **Disable and hold** and check READY. Re-enable explicitly. With mock motion active, disconnect or interrupt TCP. The controller should stop accepting the session, enter FAULT after its command watchdog if the stop request could not arrive, and keep the previous PWM. Reconnection does not enable motion. Stop both mock terminals with Ctrl+C after testing.

To inspect the mock status while the scene is running:

```bash
docker exec -it -e ROS_DOMAIN_ID=54 TurboPi bash -lc 'source /opt/ros/humble/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash && timeout 8 ros2 topic echo /arm/lifecycle --once'
```

## Supervised physical test

1. Secure the arm, remove payload, provide a physical cutoff, and confirm electrical suitability and clearance. Verify actual channel assignments and identify a measured, mechanically supported PARK and known HOME. The table below is operator-reported. The display references, angles and visual offsets do not authorize these poses. Use the existing [physical commissioning procedure](physical-commissioning.md) if the real files are unavailable or incomplete.
2. Close any VR or keyboard control program and stop the existing arm process under its owning launch. Reserve the PCA9685 for **one** process. If running the previous demo wrappers, use `bash ~/twinsight-demo/stop.sh --arm-only` for their arm-only launch, or `bash ~/twinsight-demo/stop.sh` for their full launch. Verify that all PWM motion has ceased and the arm is mechanically supported before changing ownership. The supported-start procedure must account for the driver's output reset when it initializes.
3. Place the arm in its known supported PARK while unpowered. Use the real, already commissioned files. These commands assume the deployed paths `/home/ubuntu/twinsight-demo/config` populated by `bash ~/twinsight-demo/check.sh`. Substitute the actual secured paths if the successful baseline uses different files.

```bash
docker exec -it -e ROS_DOMAIN_ID=0 TurboPi bash -lc 'source /opt/ros/humble/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash && ros2 launch arm_control arm.launch.py hardware:=real desktop_pwm:=true i2c_bus:=1 i2c_address:=64 pwm_frequency_hz:=50.0 calibration_path:=/home/ubuntu/twinsight-demo/config/arm_calibration.yaml lifecycle_path:=/home/ubuntu/twinsight-demo/config/arm_lifecycle.json'
```

If an endpoint already runs on domain 0 and port 10000, reuse it. Otherwise start it in a second terminal:

```bash
docker exec -it -e ROS_DOMAIN_ID=0 TurboPi bash -lc 'source /opt/ros/humble/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash && ros2 launch ros_tcp_endpoint endpoint.py'
```

4. Verify **REAL / UNKNOWN** in Unity before any activation. Confirm the actual supported PARK and verified HOME path, then **Confirm PARK → Initialize**. Initialization can enable all six connected outputs and move along the commissioned HOME trajectory. Use a commissioned HOME equal to PARK when the installation permits no startup travel. Confirm the actual pose and clearances before clicking **Enable desktop**. Start with a small approved adjustment on one slider and press **Apply pulses**. Check each channel separately before combining commands.
5. Use **Disable and hold** for a normal pause. **Stop and hold** latches a fault while retaining PWM and is a software command. If a fault occurs, identify its cause and restore physical support before recovery. For shutdown, stop the desktop session and follow the supported shutdown steps in [the demo runbook](../DEMO_RUNBOOK.md). Closing the process can leave the PCA output active.

| Channel | Joint | Reported limits (µs) | Visual 1500 µs convention |
|---|---|---|---|
| 0 | Base | 1000–2000 | Increasing pulse moves counterclockwise |
| 1 | Shoulder | 1000–1500 | Increasing pulse moves counterclockwise |
| 2 | Elbow | 1500–2000 | Increasing pulse moves counterclockwise |
| 3 | Wrist pitch | 1500–2000 | Increasing pulse moves counterclockwise |
| 4 | Wrist roll | 1000–2000 | Increasing pulse moves counterclockwise |
| 5 | Gripper | 1000–1500 | Increasing pulse closes. Opening is 100% at 1000 and 0% at 1500. |

## Architecture and limits

- **Controller.** `desktop_pwm:=true` is opt-in. It enables `/arm/pwm_commands` (`std_msgs/msg/String`, JSON with controller epoch, desktop session ID, UTC sec/nanosec and six pulses). A fresh explicit enable from READY acquires one session. The legacy angle and reference topics are unsubscribed in this mode, and the generic enable service rejects true. The existing SetBool false, supported PARK, initialize and stop services remain available. Manual/VR mode continues to use `/arm/joint_commands` (`sensor_msgs/msg/JointState`, radians) with the default launch. Session IDs coordinate ownership within a trusted ROS graph.
- **Motion.** Both Unity and ROS enforce the intersection of reported ranges and verified controller limits. ROS converts pulse targets with the installed calibration, then applies the existing joint trajectory and watchdogs. The PWM writer enforces the same narrowed bounds, including driver quantization. PARK/HOME/TEST must fit the allowed envelope. There is no direct Unity I²C path. An invalid owned pulse target faults and holds prior PWM. The controller rejects stale and out-of-order packets and packets from another epoch or session. A disconnected client sends no targets. A reconnect needs fresh state and explicit activation. Buffered packets within the live watchdog window remain subject to the existing transport and controller lease timing.
- **Feedback.** `/arm/lifecycle` remains a periodic JSON String, with a `pwm` extension in desktop mode. Requested is the unapplied slider state. Accepted is the last validated target. Commanded is the controller's last pulse setpoint before PCA tick quantization. Estimated is the existing controller or simulated state expressed in pulses. These are software values, and no joint encoder readings or oscilloscope measurements are available to the scene.
- **CAD.** `Assets/RoboticArmCAD/ArmIntegrationTwin.prefab` wraps the existing CAD asset. The fixed base, pivots, links, gripper housing and fingers reuse the existing assembly hierarchy. Five Inspector records independently set each reference pulse, direction, coefficient, local axis and geometric offset. Their starting display mapping is `(1500 - pulse_us) * 0.09` degrees, clockwise-positive, and is provisional. The gripper opening fraction drives a simple visual jaw coupling. The model consumes only refreshed controller feedback. The supplied component dimensions are overall sizes and are insufficient to establish joint-axis distances. This scene evaluates no kinematic solver.

## Rollback

Exit Unity Play Mode, stop the desktop ROS launch under its owning terminal after safely supporting the arm, and reopen the previous scene. On the Pi, relaunch your existing manual command without `desktop_pwm:=true`, or use the original `bash ~/twinsight-demo/start.sh --arm-only` path with its normal commissioning workflow. The new parameter defaults to false. If an exact source rollback is needed, the deploy command prints its backup directory. Restore the previous arm package sources from that backup and rebuild `arm_control`, retaining the current saved calibration outside the package.

The implementation is on `feature/arm-integration`. To return to the original Unity checkout, preserve the integration changes on that branch before switching to `feature/arm-lifecycle-gravity`.

```bash
git switch feature/arm-lifecycle-gravity
```

## Verification

The new desktop tests run against the existing lifecycle and simulated PWM backend. They cover inactive startup, motion across all six channels, invalid limits, exclusive ownership, epoch and timestamp rejection, and watchdog holding. The full arm test suite passed 54 tests. Unity batch validation compiled the scripts, opened the generated scene, checked that the connection starts disconnected and verified the stored CAD bindings and provisional pulse visualization. No real actuator was used. The network and hardware procedures above still require a Humble installation and the respective mock or physical setup.
