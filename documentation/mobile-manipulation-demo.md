# TwinSight forward–stop–grab demo

This is a direct-joint demo with a deliberate transition through **ALL_HOLD**. It uses the existing CAD twin and PWM calibration. It needs no IK solution, camera, IMU, or odometry. The arm servos can still draw current while holding.

## Deploy and connect

From the development checkout containing the local VR branch changes:

```bash
bash scripts/demo/deploy.sh
ssh pi@192.168.149.1
```

Otherwise leave chassis hardware untouched for mock or arm-only testing:

```bash
bash ~/twinsight-demo/desktop.sh run mock
```

Use `bash ~/twinsight-demo/desktop.sh stop` before changing between mock and arm-only real. Use `bash ~/twinsight-demo/desktop.sh run real` for physical arm-only testing and teaching. A chassis node is unnecessary for either of those two modes.

On Windows, set Meta Horizon Link as the active OpenXR runtime, connect the Quest 3 via USB, and launch Link from Quick Controls. In the updated Unity project use **TwinSight → Play VR arm teleoperation**. Confirm head and controller tracking on the HUD. With the right grip released, aim at the world-space controls and use the index trigger to click. Select the mode matching ROS, then **Connect** to `192.168.149.1:10000`. The branch has local changes and a remote pull will only be available after an approved push. [Meta Link and OpenXR instructions](https://developers.meta.com/vr/documentation/unity/unity-link/)

## Verify the subsystems separately

**Arm:** Immobilize the chassis and start arm-only REAL. Support the arm at its commissioned cradle, confirm support and enable. Test small changes on CH0–5 individually, including the physical gripper direction. Test grip release, B, comms loss and Return to Cradle with clearance. Confirm that the supply remains stable during arm-only movement and holding. ROS uses commissioned PWM, velocity and acceleration limits.

**Chassis:** Support the chassis so all wheels can turn freely and stow the arm. Select **Wheel Motors ON**, then hold left grip and briefly move the stick in both directions. The HUD shows commanded duty for M1–M4. Forward is **−, +, −, +** and reverse negates those signs. The factory order is **M1 front-left, M2 front-right, M3 rear-left, M4 rear-right**. Verify physical polarity, then verify neutral stick, grip release, X, Stop All and disconnect stop the wheels. [Hiwonder assembly guide](https://wiki.hiwonder.com/projects/TurboPi/en/advanced/docs/1.read_first.html) · [Factory mixer](https://github.com/Hiwonder/TurboPi/blob/main/HiwonderSDK/mecanum.py)

The ROS bridge uses the factory straight-drive scale. The default cap is **50% duty**, with a nominal full-scale conversion of **0.10 m/s at 100% duty**. The velocity value is a command scale, since this stack has no measured odometry. In `~/twinsight-demo/config/desktop_pwm.json`, the `mobile_wheels` object controls `duty_limit_pct` (up to 100), `full_scale_m_s` (default 0.10) and `test_motor` (default `null`). To isolate a wheel, set `test_motor` to its ID **1–4**, set a low cap, and restart the same mobile launch. Raise joystick input briefly in small increments. Test mode allows at most 50% duty and commands zero to the other three motors. Restore `test_motor: null` and restart before driving on the floor. If M1 or M2 still whines or stays still while its duty is nonzero, stop and check its connector, gear binding and loaded supply voltage before raising the cap. [Hiwonder motion control course](https://docs.hiwonder.com/projects/TurboPi/en/standard/docs/6.mecanum_wheel_control.html)

### Mobile stack

Stop the previous arm-only session and any factory/legacy motor or chassis launch through its owner first. Use the demo’s own stop command for demo-managed processes. Do not start a second UART owner.

For an occupied `/dev/rrc` or an unfenced UART warning, inspect the owning process on the Pi before retrying:

```bash
docker exec TurboPi bash -lc 'ps -eo pid,ppid,args | grep -E "[r]os2 launch|[r]os_robot_controller"; if command -v fuser >/dev/null; then fuser -v /dev/rrc; fi'
```

Follow the listed PPID to the owning launch. In an interactive launch use Ctrl+C in its original terminal; for a service use its existing service manager to stop that specific unit. Recheck the UART before starting the mobile stack. Deployment leaves the original launch files and commissioned arm config in place. After a clean `stop-mobile`, the original owning launch can be restarted as needed.

```bash
bash ~/twinsight-demo/desktop.sh stop
bash ~/twinsight-demo/desktop.sh configure-prototype && bash ~/twinsight-demo/desktop.sh run-mobile real
```

`run-mobile` starts the existing `ros_robot_controller` STM32 receiver in authenticated mobile mode, `/arm/arm_controller` with the existing `mecanum_chassis` mixer and command guard hosted in-process, and `/UnityEndpoint` on TCP 10000. Do not separately launch `mecanum` or send raw `/cmd_vel`/motor messages. The mobile RX path requires a signed, fresh command from this run and has its own timeout. The arm waits for the authenticated UART zero-command acknowledgement and the exclusive wheel lock before allowing movement. The acknowledgement refers to the zero command written to UART, not measured wheel standstill. If starting with torque on, the commanded arm position must already match the commissioned cradle and the operator must confirm physical support before driving.

## Teach the fallback poses

1. Run arm-only REAL and open `Assets/Scenes/ArmIntegration.unity` on Windows. Connect, confirm support, and enable with the chassis immobilized.
2. Use the **PWM sliders** with small commissioned changes. After each **Apply pulses**, wait for the controller-commanded pose to settle. On the same panel choose a pose name and click **Save commanded pose as …**. The controller samples its own settled PWM values. Verify the name appears in **Saved**. Use mock first to learn the workflow.
3. Teach **CRADLE** at the existing PARK reference; the controller checks equality. Teach **LEFT_APPROACH** with the jaws open and clear of the object, **LEFT_GRASP** at the supervised grasp pose, and **LEFT_LIFT** at the desired small lift with the object secure. Save only poses checked on the actual setup. Saving an existing name replaces it. The real poses persist in the container at `/home/ubuntu/twinsight-demo/config/taught_poses.json`. Mock poses are per run.
4. Stop the desktop owner before enabling the VR owner. In VR, cycle with **Next saved pose**, review the movement from the *current* pose, select **Confirm path clear**, and select **Play …**. Playback is one smooth joint-space leg. It requires a stopped grip and an enabled, settled arm. B or **All Hold** interrupts. There is no autoplay or collision checking. Use **Return to Cradle** for any configured cradle waypoints rather than assuming direct playback of the CRADLE endpoint follows those waypoints.

## Record the demonstration

1. Set the lightweight object on a stable surface to the robot’s left and mark the forward travel endpoint. Keep hands outside the arm workspace and the physical power cutoff accessible. Start recording the Unity Game view or the Meta Link mirror.
2. With the arm secured at its cradle, select **REAL → Connect → Wheel Motors ON**. Verify **DRIVE_ONLY**. Hold left grip and move the stick forward or backward. Release left grip to stop with drive permission retained, or press left **X** to disarm drive.
3. Select **Arm Motors ON**. It requests zero wheels, waits for the ROS acknowledgement, and enters **ARM_ONLY**. Verify the wheels have physically stopped. If this is the first activation, select Arm Motors ON with the arm physically supported at the configured cradle. Hold right grip to capture the command reference. Sideways/up/depth control base/shoulder/elbow, pitch and roll control the wrist, and the index trigger controls the gripper independently. A holds and recenters. B requests Stop All.
4. Turn the arm left and approach the object. Do small individual movements first. If forward hand travel saturates the elbow, use **LEFT_APPROACH**, then adjust with the right controller. Coordinate shoulder and elbow as needed. Use the trigger to close gently, lift slightly, then release grip to hold the grasp. Recheck physical clearance before each taught playback. Continuous Cartesian is available in LOCAL SIM and MOCK; the physical demo stays in Direct Joint.
5. Set down the object, confirm clearance and use **Return to Cradle**. Physically secure the arm there and select **Wheel Motors ON**. The supervisor holds the arm PWM and enables driving after the zero acknowledgement. No restart is needed. Select **Stop All**, confirm zero wheels and that the arm is holding, then end recording. Support the arm before power removal. On the Pi stop with `bash ~/twinsight-demo/desktop.sh stop-mobile`. If it reports missing zero confirmation, the motor watch path stays up and the physical cutoff remains available.

The HUD shows the ROS-acknowledged mode and whether the UART receiver last wrote a zero or nonzero wheel command. Factory odometry in this repository is command-derived. The mobile launch has no measured wheel odometry, so the display shows estimated forward travel. The arm twin stays attached to the chassis proxy.

The software interlock limits commanded motion. Keep COMBINED disabled until battery capacity, regulator and connector ratings, wiring, and representative current draw have been verified.

Rehearse in **LOCAL SIM** or **ROS MOCK** before recording. Toggle **Diagnostics** to check grip feedback timing, sends/accepts per second, rejected samples, current PWM and the rate profile. At the default 50 µs/s, large physical motions will still take several seconds. Use the [VR rate-profile workflow](arm-vr-teleoperation.md#motion-profiles) for separately reviewed increases. Record the live demonstration only after checking grip release, X/B stop, fallback poses and battery stability on the installed robot.
