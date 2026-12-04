# TwinSight VR arm teleoperation

Open **TwinSight → Play VR arm teleoperation** in Unity 6000.5.9f1. The scene is `Assets/Scenes/ArmVRTeleoperation.unity`. It has an opaque demo area, the existing CAD twin, a base-axis marker, an estimated TCP and a right-hand world-space control panel.

## Windows PC VR

1. Open Meta Horizon Link on the Windows PC. Under **Settings → General → OpenXR Runtime**, set **Meta Horizon Link** active. Connect the Quest 3 through a USB data cable to a USB 3 port. In the headset open **Quick controls → Link**, select the PC and launch Link. [Meta USB Link setup](https://www.meta.com/help/quest/509273027107091/) · [Meta OpenXR development setup](https://developers.meta.com/vr/documentation/unity/unity-link/)
2. Open `TwinSight_dev_v1_unity`. In **File → Build Profiles**, the active desktop target should be Windows x86-64. The repository's Standalone settings already enable OpenXR at startup, Touch and Touch Plus profiles, and Direct3D11. If the desktop target or profiles were changed, use **TwinSight → Configure Windows PCVR**, then open the VR arm scene again.
3. Use the Play shortcut. The HUD should show `Head / Right / Left: OK / OK / OK`. The left hand is reserved for chassis work and this scene has no chassis publisher. Only head and right tracking are required for arm motion. With grip released, aim the right controller at a panel button and click with the index trigger.

## Local simulation

1. Select **LOCAL SIM** and **Enable Arm**. ROS remains disconnected. The twin begins at the virtual cradle and uses separate virtual limits.
2. Verify **ARM_ONLY**. Hold right grip to capture the hand and current virtual PWM. Test all six motions individually. Release to freeze the setpoint immediately. Reposition the hand and squeeze again.
3. **A** clears the relative reference and holds. Release and squeeze to recapture without a jump. **B** is **Stop & Hold**. Return with the grip released using **Return to Cradle**, then explicitly enable before another move.

## Deploy and test ROS mock

Use a checkout containing the reviewed branch changes. The branch is local until an authorized push. Transfer these changes to both checkouts through your normal workflow before running.

On the MacBook:

```bash
git switch feature/arm-vr-teleoperation
bash scripts/demo/deploy.sh
ssh pi@192.168.149.1
```

On the Pi, safely disable and secure any existing real arm first, and stop separately launched controllers from their owning terminal.

```bash
bash ~/twinsight-demo/desktop.sh stop
bash ~/twinsight-demo/desktop.sh run mock
```

On Windows select **ROS MOCK → Connect → Enable Arm**. Default ROS-TCP is `192.168.149.1:10000`, configured on the scene's **Arm Integration Desktop** component. Verify MOCK and motion feedback. Exercise the local sequence again. Test grip release during motion, tracking loss, B, and a disconnect. The twin should follow controller-commanded PWM only. Reconnect and explicitly enable before gripping. To change operating environments, select **All Hold**, wait for acknowledgement, then **Disconnect** before selecting another environment. Local mode never connects to ROS.

## Arm and chassis permissions

| Mode | Permission |
|---|---|
| **ALL_HOLD** | Chassis zero; the arm holds its last commanded pose if energized. |
| **ARM_ONLY** | Right grip and direct PWM arm control; chassis inhibited. Use this for the real demonstration. |
| **DRIVE_ONLY** | Local and ROS MOCK simulate forward and backward velocity. The explicit mobile deployment enables supervised physical forward/backward motion. The arm holds and has no motion owner. |
| **COMBINED** | Reserved and rejected. |

Select **Enable Chassis** while the arm is active to request a hold. Wait for **ALL_HOLD**, then select **Enable Chassis** again. In **DRIVE_ONLY**, release and squeeze the left grip before deflecting the stick. Releasing the grip or pressing left **X** cancels the drive lease and requests zero. To switch back, select **Enable Arm** to stop the chassis, wait for **ALL_HOLD**, and select **Enable Arm** again. The ROS mock drive runs the existing chassis command guard in-process and exposes simulated velocity in `/arm/lifecycle` under `pwm.subsystems`. It does not publish wheel commands. Arm, chassis and input expiry use the Pi clock and the existing authorized session.

## Supervised REAL operation

```bash
bash ~/twinsight-demo/desktop.sh stop
bash ~/twinsight-demo/desktop.sh run real
```

1. Immobilize or isolate the physical drivetrain, support the arm at its known commissioned cradle and keep the physical power cutoff accessible. Select **REAL → Connect** and verify `REAL` on the HUD.
2. Select **Confirm supported cradle**, then **Enable Arm**. If ROS is already holding a valid READY setpoint, enable reacquires that pose and does not initialize the cradle again.
3. Begin with small, separate controller gestures. Confirm positive physical direction, workspace clearance, stable power and the expected PWM channel on the HUD. Test trigger direction with the gripper clear. Perform wrist and elbow checks independently before combining axes. Test grip release before any pick-and-place attempt.
4. To return, release grip, check the entire route, select **Confirm path clear**, then **Return to Cradle**. ROS uses its configured reference and any existing intermediate waypoints. Completion disables movement while preserving PWM.
5. To finish, choose **All Hold**, observe the acknowledged mode, select **Disconnect**, and run `bash ~/twinsight-demo/desktop.sh stop` after securing the arm. B requests the existing software stop. A fault that still holds PWM requires the supported recovery procedure in the [desktop arm guide](arm-integration.md) before **Reset Fault** is available.

Arm-only REAL reserves the local wheel-output lock for the life of the ROS arm process. The updated STM32 receiver enforces that lock at motor output, including for commands sent straight to its raw motor topic. The arm refuses startup if it finds an older UART process or a last wheel command that has not been confirmed zero. If blocked, stop the chassis with its existing guarded stop, then stop or restart the UART service through its owner so it loads the updated package. If the last command remains unconfirmed, secure the drivetrain and have the updated UART receiver issue zero before retrying. Do not clear the lock record manually. You can run **ARM_ONLY** without starting any chassis ROS nodes. The opt-in physical drive and taught-pose workflow is in the [mobile manipulation demo guide](mobile-manipulation-demo.md).

Holding the arm leaves the servos energized and may still draw current from the shared battery. Before combined operation is considered, verify battery capacity, voltage stability, regulators, wiring, connector ratings and representative current draw. The demo does not automatically release torque or cut servo power.

## Mapping and adjustments

| Right input | Direct joint target |
|---|---|
| Side to side, relative to the operator yaw captured at grip | CH0 base |
| Up and down | CH1 shoulder |
| Forward and backward | CH2 elbow |
| Relative pitch / roll | CH3 wrist pitch / CH4 wrist roll |
| Trigger travel relative to its value at grip | CH5 gripper |
| Grip | Motion clutch |
| A / B | Recenter on next grip / Stop & Hold |

On **Direct joint VR arm → Arm Vr Teleoperation → Settings**, tune signed per-axis gains, dead zones, smoothing, sensitivity, jump thresholds, and update rate (10–20 Hz). Flip an individual gain to reverse its direction. The default translation gains are 420/420/320 µs/m, wrist gains 1.8 µs/degree, trigger gain 360 µs per full travel, and the per-clutch excursion cap is 160 µs. Trigger pickup is relative to the current gripper pulse and trigger value. Release grip and recapture at a different trigger position to continue travel. **Quest Controller Input** exposes the grip, A, and B bindings. Virtual limits are separate Inspector fields and never determine the ROS limits.

## Motion and validation

The XR provider feeds a relative mapping strategy and either the local simulator or the shared desktop ROS session. The Pi accepts a VR grip only against the latest settled commanded pose and replaces the prior stream target while the grip lease is active. Releasing grip cancels the target at the last commanded pose; missing input also expires the short grip lease even if normal session heartbeats continue. Existing hardware commissioning, one-use grants, watchdogs, velocity and acceleration limits remain in force.

Use **TwinSight → Validate VR arm teleoperation** for offline scene, mapping and local simulation tests. Direct joint mode produces joint-space motion, including during hand translation. Displayed TCP and PWM are commanded estimates. A future Cartesian strategy can reuse the captured relative hand pose, FK and the existing Cartesian API once the physical geometry and Cartesian behavior are verified. No VR gesture automatically submits a Cartesian target.
