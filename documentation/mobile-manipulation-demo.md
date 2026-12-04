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

**Chassis:** With the arm mechanically supported/secured, start the supervised mobile stack below. Keep arm control disabled. With the chassis initially supported so its wheels can turn freely, use **Confirm supported cradle → Drive Mode**. Verify forward polarity with a brief left-grip and forward-stick command and stop with X. Check that grip release, X and a connection loss all stop the wheels. Then test chassis-only movement in a clear lane at low speed while measuring battery and servo-supply stability, including the current drawn by any energized arm holding the cradle. Stop if there is unexpected movement, brownout, or unstable current/voltage. The commanded speed cap is 0.075 m/s and the motor duty cap is 15%; actual travel and startup torque depend on the robot and have not been measured.

### Mobile stack

Stop the previous arm-only session and any factory/legacy motor or chassis launch through its owner first. Use the demo’s own stop command for demo-managed processes. Do not start a second UART owner.

```bash
bash ~/twinsight-demo/desktop.sh stop
bash ~/twinsight-demo/desktop.sh run-mobile real
```

`run-mobile` starts the existing `ros_robot_controller` STM32 receiver in authenticated mobile mode, `/arm/arm_controller` with the existing `mecanum_chassis` mixer and command guard hosted in-process, and `/UnityEndpoint` on TCP 10000. Do not separately launch `mecanum` or send raw `/cmd_vel`/motor messages. The mobile RX path requires a signed, fresh command from this run and has its own timeout. The arm waits for the authenticated UART zero-command acknowledgement and the exclusive wheel lock before allowing movement. The acknowledgement refers to the zero command written to UART, not measured wheel standstill. If starting with torque on, the commanded arm position must already match the commissioned cradle and the operator must confirm physical support before driving.

## Teach the fallback poses

1. Run arm-only REAL and open `Assets/Scenes/ArmIntegration.unity` on Windows. Connect, confirm support, and enable with the chassis immobilized.
2. Use the **PWM sliders** with small commissioned changes. After each **Apply pulses**, wait for the controller-commanded pose to settle. On the same panel choose a pose name and click **Save commanded pose as …**. The controller samples its own settled PWM values. Verify the name appears in **Saved**. Use mock first to learn the workflow.
3. Teach **CRADLE** at the existing PARK reference; the controller checks equality. Teach **LEFT_APPROACH** with the jaws open and clear of the object, **LEFT_GRASP** at the supervised grasp pose, and **LEFT_LIFT** at the desired small lift with the object secure. Save only poses checked on the actual setup. Saving an existing name replaces it. The real poses persist in the container at `/home/ubuntu/twinsight-demo/config/taught_poses.json`. Mock poses are per run.
4. Stop the desktop owner before enabling the VR owner. In VR, cycle with **Next saved pose**, review the movement from the *current* pose, select **Confirm path clear**, and select **Play …**. Playback is one smooth joint-space leg. It requires a stopped grip and an enabled, settled arm. B or **All Hold** interrupts. There is no autoplay or collision checking. Use **Return to Cradle** for any configured cradle waypoints rather than assuming direct playback of the CRADLE endpoint follows those waypoints.

## Record the demonstration

1. Set the lightweight object on a stable surface to the robot’s left and mark the forward travel endpoint. Keep hands outside the arm workspace and the physical power cutoff accessible. Start recording the Unity Game view or the Meta Link mirror.
2. With the arm secured at its cradle, select **REAL → Connect → Confirm supported cradle → Drive Mode**. Verify **DRIVE_ONLY**. Hold left grip and push the stick forward briefly. Release the grip and press **X** to stop.
3. Wait until **ALL_HOLD** is acknowledged and the wheels have physically stopped. Select **Enable Arm**. If the controller is still in UNKNOWN, confirm the supported cradle before initialization. The right hand can now use grip-held sideways/up/depth motion for base/shoulder/elbow, relative pitch and roll for the wrist, and the trigger for the gripper. A clears the reference for the next grip. B stops and holds.
4. Turn and approach the object from the left. Use the right trigger to close gently and lift slightly. If the mapping is difficult, play the individually reviewed taught poses or use **LEFT_APPROACH** and finish by hand. Recheck physical clearance before each playback.
5. Select **All Hold**, confirm zero wheels and that the arm is holding, then end recording. Support the arm before power removal. On the Pi stop with `bash ~/twinsight-demo/desktop.sh stop-mobile`. If it reports missing zero confirmation, the motor watch path stays up and the physical cutoff remains available.

The software interlock limits commanded motion and does not establish electrical safety. Keep COMBINED disabled. Battery, regulator, wiring, connectors and current draw must be verified independently.
