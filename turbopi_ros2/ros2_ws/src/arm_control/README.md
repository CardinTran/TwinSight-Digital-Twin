# TwinSight arm control

The arm ROS node now uses a robot-side lifecycle. It starts in UNKNOWN and opens no PCA9685 interface until a supported, calibrated startup passes preflight. Direct enable from startup and the previous single-joint reference workflow are intentionally rejected. All shipped physical calibration entries remain unverified.

Use the [lifecycle and ROS guide](../../../../documentation/arm-lifecycle-ros.md) for exact mock/controller commands, service types, operation progress, heartbeat and recovery. Use the [commissioning checklist](../../../../documentation/physical-commissioning.md) before powering assembled hardware.

## Run without ROS or hardware

From this package directory, with Python 3.10+ and PyYAML:

```bash
python -B -m arm_control.lifecycle_cli
python -B -m unittest discover -s test -v
```

The CLI uses a mock driver and simulated time. It exercises supported PARK confirmation, initialization/HOME, explicit teleoperation, PARK/support and shutdown. It does not import ROS or open I2C.

## ROS mock

In a sourced Humble workspace:

```bash
colcon build --symlink-install --packages-select arm_control
source install/setup.bash
ros2 launch arm_control arm.launch.py hardware:=mock
```

Use Unity's ROS mock route or the guide's heartbeat terminal. Request `/arm/confirm_parked` (SetBool true), `/arm/initialize` (Trigger), wait for READY on `/arm/lifecycle`, then `/arm/enable` (SetBool true). Long-operation service success means acceptance, not arrival. Commands require fresh stamped radians and an active teleoperation lease. Parking waits for an explicit support declaration. Fault reset never resumes motion.

## Configuration and hardware

The canonical example is `config/arm_lifecycle.simulation.json`; PARK/HOME/TEST and limits are simulation-only. Supply a separately commissioned file with `lifecycle_path:=...`; supply measured servo calibration with `calibration_path:=...`. Never change verification flags merely to bypass checks. Preserve the example for offline development.

| Channel | Joint | Configured servo |
|---:|---|---|
| 0 | base_joint | DS3218 |
| 1 | shoulder_joint | DS3235 |
| 2 | elbow_joint | DS3218 |
| 3 | wrist_pitch_joint | MG996R |
| 4 | wrist_roll_joint | MG996R |
| 5 | gripper_joint | MG996R |

PCA9685 PWM, output enable, electrical servo power and active holding torque are separate. The current backend has no real supply switch, voltage/current sensor or encoder. Startup opens a dedicated board only with mechanical support confirmed; opening resets all 16 outputs. Sequential channel writes are not atomic activation. Closing a bus unexpectedly preserves PWM rather than blindly dropping a loaded arm. Only confirmed support permits deliberate output release.

Unloaded servo bench calibration must be performed separately with the assembled arm supported, a suitable supply, measured pulse bounds and a physical cutoff. Do not start a second register writer while the ROS node owns the board. Do not use the old arbitrary reference examples as a startup calibration procedure. Removing power can allow collapse; software STOP is not a physical emergency stop.

The existing keyboard node remains a manual target source after lifecycle startup; it cannot independently initialize or recover faults. The pure `ArmMotion` class is retained for its existing regression/bench interface, but no ROS motion route bypasses `ArmLifecycle`.

For Linux/Pi deployment, use the existing Humble workspace, PyYAML and the existing optional `smbus2` dependency for real I2C. Verify environment, I2C permissions and calibrated timing before commissioning. This revision has not been tested on the physical Pi, PCA board or servos. See [servo/power evidence](../../../../documentation/servo-power-evidence.md) and [gravity analysis](../../../../documentation/gravity-analysis.md); continuous holding adequacy is unverified.
