# TwinSight VR arm teleoperation

Open **TwinSight → Play VR arm teleoperation** in Unity 6000.5.9f1. The scene is `Assets/Scenes/ArmVRTeleoperation.unity`. It has an opaque demo area, the existing CAD twin, a base-axis marker, an estimated TCP and a right-hand world-space control panel.

## Windows PC VR

1. Open Meta Horizon Link on the Windows PC. Under **Settings → General → OpenXR Runtime**, set **Meta Horizon Link** active. Connect the Quest 3 through a USB data cable to a USB 3 port. In the headset open **Quick controls → Link**, select the PC and launch Link. [Meta USB Link setup](https://www.meta.com/help/quest/509273027107091/) · [Meta OpenXR development setup](https://developers.meta.com/vr/documentation/unity/unity-link/)
2. Open `TwinSight_dev_v1_unity`. In **File → Build Profiles**, the active desktop target should be Windows x86-64. The repository's Standalone settings already enable OpenXR at startup, Touch and Touch Plus profiles, and Direct3D11. If the desktop target or profiles were changed, use **TwinSight → Configure Windows PCVR**, then open the VR arm scene again.
3. Use the Play shortcut. The HUD should show `Head / Right / Left: OK / OK / OK`. The left hand is reserved for chassis work and this scene has no chassis publisher. Only head and right tracking are required for arm motion. With grip released, aim the right controller at a panel button and click with the index trigger.

## Local simulation

1. Select **LOCAL SIM** and **Enable Arm**. ROS remains disconnected. The twin begins at the virtual cradle and uses separate virtual limits.
2. Verify **ARM_ONLY**. Hold right grip to capture the hand and current virtual PWM. Test all six motions individually. Release to hold the setpoint. Reposition the hand and squeeze again without re-enabling.
3. **A** holds and recenters the reference. If you are gripping, leave your hand still while the reference is captured again. **B** is **Stop & Hold**. Return with the grip released using **Return to Cradle**, then explicitly enable before another move.
4. With grip released, choose **Use Cartesian** in LOCAL SIM or MOCK. Hold grip to capture the current estimated TCP. Hand travel requests XYZ travel in the CAD base frame. Pitch, roll, and trigger retain direct control. Use **Use Direct Joint** to switch back while stopped. REAL selects Direct Joint only.
5. To test saved-pose playback locally, move to a virtual pose, release grip, choose a slot with **Next saved pose** and select **Teach virtual pose**. Move elsewhere, release grip, and play that slot. Local slots are cleared on exiting Play Mode and never read or write Raspberry Pi poses.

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

Select **Drive Mode** or **Arm Mode** to request a switch. Unity requests hold and waits for the robot to confirm **ALL_HOLD** before submitting the selected enable. If the switch requires support confirmation or tracking, the HUD displays the condition. A pending switch expires after four seconds. In **DRIVE_ONLY**, release and squeeze the left grip before deflecting the stick. Releasing grip or pressing left **X** cancels the drive lease and requests zero. The ROS mock drive runs the existing chassis command guard in-process and exposes simulated velocity under `pwm.subsystems` on `/arm/lifecycle`. Arm, chassis and input expiry use the Pi clock and the existing authorized session.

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
| A / B | Hold and recenter / Stop & Hold |

On **Direct joint VR arm → Arm Vr Teleoperation → Settings**, tune signed gains, axis dead zones, smoothing, sensitivity, jump thresholds, Cartesian scale, and update rate. Start with **30 Hz**, **45 ms** smoothing, and translation gains **620/600/650 µs/m** for side/up/depth. Wrist defaults to **2.5 µs/degree** and trigger to **500 µs/full travel**. The default translation dead zone is **5 mm**, orientation dead zone **2°**, and Cartesian scale **0.5**. The panel cycles sensitivity through 0.65×, 1×, and 1.35× with grip released. Flip a signed gain only after checking the joint's supported physical direction. Direct forward hand travel only rotates the elbow. It can stall at CH2's one-sided calibrated boundary even though other joints have travel; the HUD names the saturated channel.

The analog grip defaults to **0.45 engage / 0.25 release** and uses the configured button when analog grip is unavailable. Trigger pickup is relative to the current gripper pulse and trigger reading. Release grip and recapture at a different trigger position to continue travel. Grip release keeps the current grasp setpoint. Virtual limits stay separate from the ROS limits.

### Motion profiles

In LOCAL SIM, disable the arm and cycle **Current**, **Moderate**, or **Responsive** (50/100, 100/200, or 200/400 µs/s and µs/s²). To try a profile in ROS MOCK, copy the repository's desktop PWM example to `~/twinsight-demo/config/mock_desktop_pwm.json` on the Pi and add `"vr_motion": {"profile": "moderate"}` at the top level. Restart `desktop.sh run mock`. This optional file is used only in mock.

REAL defaults to each joint's commissioned rates. In the real `desktop_pwm.json`, use the optional `vr_motion` section for a separately reviewed streaming profile. `joint_limits` optionally gives six `[µs/s, µs/s²]` pairs in CH0–5 order. For example:

```json
"vr_motion": {
  "profile": "moderate",
  "joint_limits": [[100, 200], [50, 100], [50, 100], [100, 200], [100, 200], [100, 200]]
}
```

Those are candidate values. Verify speed, stopping distance, joint load, and supply stability for each affected joint before approving an increase. `bash ~/twinsight-demo/desktop.sh validate real` prints the exact profile fingerprint. After separate supervised validation, record that value under `review_sha256` in `vr_motion` and restart. Faster rates without a matching review use the commissioned defaults. Editing the optional VR profile does not invalidate the underlying commissioning; changing its rates or the underlying actuator configuration invalidates that profile's fingerprint. Saved poses, Return to Cradle, and desktop motion use their existing limits.

## Motion and validation

The previous 20 Hz grant cadence, exact settled-pose comparison and roughly 5 Hz acknowledgement made a grip sensitive to packet timing and stale feedback. The grip now shows **Detected** immediately and starts sending from a reusable, short-lived Pi-issued stream permit. The first packet of a new grip captures the Pi's current PWM and holds it. Following packets send relative offsets and replace the current target without a per-target acknowledgement. Controller epoch, ownership, sequence, permit lifetime, and grip identity still apply. Release or input expiry cancels the live target while keeping the session enabled. Connection or tracking loss still needs an explicit re-enable. Initial activation, mode switches, and saved-pose operations still use one-use grants.

Active VR reports commanded feedback at up to about 15 Hz with the default control timer, independent of grip acknowledgement. Physical PWM remains nominally 50 Hz. The PCA9685 count under the nominal timing is about 4.9 µs; at 50 µs/s one count can take roughly 0.1 s, and a 250 µs move takes at least five seconds. Higher command rates and stronger input gains alone cannot remove that physical speed limit. Enable **Diagnostics** to see PWM, Pi profile, reported send and acceptance rates, rejected stream samples, and grip-to-feedback round-trip time. Round-trip time includes feedback scheduling. It is not measured servo latency.

The older desktop Cartesian preview searches a small quantized PWM neighborhood, rejects high residual or poorly conditioned targets, and fixes wrist angles. Continuous simulated VR instead uses damped differential IK on the first three joints, projects saturated directions, and limits both task error and PWM lead from current feedback. It makes reachable progress without repeatedly invoking desktop preview. The base frame stays fixed at grip capture. Wrist pitch, wrist roll and gripper remain directly driven; changing pitch can consume some of the XYZ workspace. The model is still provisional. Before any future REAL continuous Cartesian mode, use small supervised desktop PWM changes to measure each joint's sign and displacement, check the CAD axis/TCP against the real mechanism, then verify six small directions from a reachable working pose. Keep REAL Direct Joint until those checks pass.

Use **TwinSight → Validate VR arm teleoperation** for offline scene, mapping and local simulation tests. Direct joint mode produces joint-space motion, including during hand translation. Displayed TCP and PWM are commanded estimates. A future Cartesian strategy can reuse the captured relative hand pose, FK and the existing Cartesian API once the physical geometry and Cartesian behavior are verified. No VR gesture automatically submits a Cartesian target.
