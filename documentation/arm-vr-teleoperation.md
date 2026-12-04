# TwinSight VR arm teleoperation

Open **TwinSight → Play VR arm teleoperation** in Unity 6000.5.9f1. The scene is `Assets/Scenes/ArmVRTeleoperation.unity`. It has an opaque demo area, the existing CAD twin, a base-axis marker, an estimated TCP and a right-hand world-space control panel.

## Windows PC VR

1. Open Meta Horizon Link on the Windows PC. Under **Settings → General → OpenXR Runtime**, set **Meta Horizon Link** active. Connect the Quest 3 through a USB data cable to a USB 3 port. In the headset open **Quick controls → Link**, select the PC and launch Link. [Meta USB Link setup](https://www.meta.com/help/quest/509273027107091/) · [Meta OpenXR development setup](https://developers.meta.com/vr/documentation/unity/unity-link/)
2. Open `TwinSight_dev_v1_unity`. In **File → Build Profiles**, the active desktop target should be Windows x86-64. The repository's Standalone settings already enable OpenXR at startup, Touch and Touch Plus profiles, and Direct3D11. If the desktop target or profiles were changed, use **TwinSight → Configure Windows PCVR**, then open the VR arm scene again.
3. Use the Play shortcut. The HUD should show `Head / Right / Left: OK / OK / OK`. The left hand drives only when Wheel Motors are enabled. Only head and right tracking are required for arm motion. With right grip released, aim at a panel button and click with the index trigger.

## Local simulation

1. Select **LOCAL SIM** and **Enable Arm**. ROS remains disconnected. The twin begins at the virtual cradle and uses separate virtual limits.
   The scene's virtual maxima by channel are **3000 / 2500 / 3000 / 3000 / 3000 / 2500 µs**. Edit **Virtual Maximum** on the arm teleoperation component to tune the virtual workspace.
2. Verify **ARM_ONLY**. Hold right grip to capture the hand and current virtual PWM. Test all six motions individually. Release to hold the setpoint. Reposition the hand and squeeze again without re-enabling.
3. **A** holds and recenters the reference. If you are gripping, leave your hand still while the reference is captured again. **B** is **Stop & Hold**. Return with the grip released using **Return to Cradle**, then regrip to move in the same enabled session.
4. With grip released, choose **Use Cartesian** in LOCAL SIM or MOCK. Hold grip to capture the current estimated TCP. Hand travel requests XYZ travel in the CAD base frame. Pitch, roll, and trigger retain direct control. Use **Use Direct Joint** to switch back while stopped. REAL selects Direct Joint only.
5. To test saved-pose playback locally, move to a virtual pose, release grip, choose a slot with **Next saved pose** and select **Teach virtual pose**. Move elsewhere, release grip, and play that slot. Local slots are cleared on exiting Play Mode and never read or write Raspberry Pi poses.

## Recover an arm fault

1. Release the grip, stop the chassis and read the fault code and reason in the VR HUD or desktop status panel. Resolve the reported cause. Avoid using another stop request to diagnose an existing fault.
2. For a routine software stop or rejected command with valid held PWM, select **Reset Fault**. The controller keeps the issued PWM and enters **READY**. Select **Enable Arm** to re-acquire control. Test one joint at a time in the desktop scene if needed. For a cradle return, release the grip, check the whole return path, confirm physical clearance and select **Return to Cradle**.
3. For a power fault, interrupted actuator write or unknown pose, mechanically support the arm and isolate servo power before working on it. Correct the underlying failure. When the controller says the PWM output or position is untrusted, explicitly confirm support using the Pi command below. This deliberate support operation may remove PWM. Keep the arm supported. Select **Reset Fault**, physically establish the known cradle, confirm supported initialization in Unity and explicitly **Enable Arm**.

On the Pi, read the latest fault using:

```bash
bash ~/twinsight-demo/ros.sh topic echo --once /arm/lifecycle
```

If the Unity service response is unavailable, request the same guarded reset from the Pi.

```bash
bash ~/twinsight-demo/ros.sh service call /arm/reset_fault std_srvs/srv/Trigger '{}'
```

Only after mechanically supporting the arm and securing servo power for the unknown-pose recovery:

```bash
bash ~/twinsight-demo/ros.sh service call /arm/confirm_support std_srvs/srv/SetBool '{data: true}'
```

The **Reset Fault** action itself performs no servo writes or torque release. A reachable controller is necessary for reset. For this encoderless arm, READY still represents a controller-commanded estimate. If the mechanism shifted or lost power, use the supported recovery procedure even if the last reported PWM looks plausible.

To rehearse recovery in ROS mock, enable the arm, move one joint off the reference and select **Stop & Hold**. Note the fault reason and commanded values. Select **Reset Fault** and check that **READY** retains those values. Explicitly enable, then confirm clearance and return to the cradle. To test an untrusted pose in mock, publish a simulated restart, check that no commanded pose is available after reset and reinitialize at the supported cradle.

```bash
bash ~/twinsight-demo/ros.sh topic pub --once /arm/mock_fault std_msgs/msg/String '{data: "{\"restart\":true}"}'
```

For the desktop procedure to adjust one joint's physical limits, see [Individual joint travel calibration](arm-integration.md#individual-joint-travel-calibration).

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

Select **Wheel Motors ON** or **Arm Motors ON**. Unity requests hold and waits for ROS to confirm **ALL_HOLD** before submitting the selected enable. Physically stow the arm at its supported cradle before selecting Wheel Motors ON. A pending switch expires after four seconds. In **DRIVE_ONLY**, release and squeeze the left grip before moving the stick forward or backward. Releasing the grip commands zero and preserves drive permission. Left **X** or turning Wheel Motors OFF disarms drive. **Stop All** and right **B** request zero wheels and arm hold. The ROS mock uses the existing guard and publishes simulated output under `pwm.subsystems` on `/arm/lifecycle`. Arm, chassis and input expiry still use the Pi clock and existing authorization.

## Supervised REAL operation

```bash
bash ~/twinsight-demo/desktop.sh stop
bash ~/twinsight-demo/desktop.sh run real
```

1. Immobilize or isolate the physical drivetrain, support the arm at its known commissioned cradle and keep the physical power cutoff accessible. Select **REAL → Connect** and verify `REAL` on the HUD.
2. With the arm physically supported at cradle, select **Arm Motors ON**. If ROS is already holding a valid READY setpoint, that action reacquires the pose without initializing the cradle again.
3. Begin with small, separate controller gestures. Confirm positive physical direction, workspace clearance, stable power and the expected PWM channel on the HUD. Test trigger direction with the gripper clear. Perform wrist and elbow checks independently before combining axes. Test grip release before any pick-and-place attempt.
4. To return, release grip, check the entire route, select **Confirm path clear**, then **Return to Cradle**. ROS uses its configured reference and any existing intermediate waypoints. Completion disables movement while preserving PWM.
5. To finish, select **Stop All**, observe the acknowledged mode, select **Disconnect**, and run `bash ~/twinsight-demo/desktop.sh stop` after securing the arm. For faults, follow [the recovery procedure](#recover-an-arm-fault).

Arm-only REAL reserves the local wheel-output lock for the life of the ROS arm process. The updated STM32 receiver enforces that lock at motor output, including for commands sent straight to its raw motor topic. The arm refuses startup if it finds an older UART process or a last wheel command that has not been confirmed zero. If blocked, stop the chassis with its existing guarded stop, then stop or restart the UART service through its owner so it loads the updated package. If the last command remains unconfirmed, secure the drivetrain and have the updated UART receiver issue zero before retrying. Do not clear the lock record manually. You can run **ARM_ONLY** without starting any chassis ROS nodes. The opt-in physical drive and taught-pose workflow is in the [mobile manipulation demo guide](mobile-manipulation-demo.md).

Holding the arm leaves the servos energized and may still draw current from the shared battery. Before combined operation is considered, verify battery capacity, voltage stability, regulators, wiring, connector ratings and representative current draw. The demo does not automatically release torque or cut servo power.

## Mapping and adjustments

| Right input | Direct joint target |
|---|---|
| Side to side, relative to the operator yaw captured at grip | CH0 base |
| Up and down | CH1 shoulder |
| Forward and backward | CH2 elbow |
| Relative pitch / roll | CH3 wrist pitch / CH4 wrist roll |
| Index trigger, released to pressed | CH5 open to closed, proportional after pickup |
| Middle-finger grip | Motion clutch for CH0–CH4 |
| A / B | Hold and recenter / Stop & Hold |

On **Direct joint VR arm → Arm Vr Teleoperation → Settings**, tune signed gains, axis dead zones, smoothing, sensitivity, jump thresholds, Cartesian scale, and update rate. Start with **30 Hz**, **45 ms** smoothing, and translation gains **620/600/650 µs/m** for side/up/depth. In **Wrist Gain**, **X** is pitch at **2.5 µs/degree** and **Y** is roll at **5.0 µs/degree**. The default translation dead zone is **5 mm**, orientation dead zone **2°**, and Cartesian scale **0.5**. The panel cycles sensitivity through 0.65×, 1×, and 1.35× with grip released. Flip a signed gain only after checking the joint's supported physical direction. Direct forward hand travel only rotates the elbow. The HUD names the saturated channel.

The analog grip defaults to **0.45 engage / 0.25 release** and uses the configured button when analog grip is unavailable. In ARM_ONLY with the arm enabled, point away from the panel and squeeze or release the trigger through the current jaw position to pick up control. For example, if the jaws are closed when enabling, squeeze fully, then ease off to open. Released, half-pulled, and fully pulled request 2500, 2000, and 1500 µs respectively in LOCAL SIM and ROS MOCK. REAL uses the verified CH5 open reference and holds its existing command until pickup. If the endpoint is still unverified, use the desktop calibration procedure. Grip release holds CH0–CH4 while leaving the index trigger available. Disable, tracking loss, or input expiry holds the commanded grasp. Aiming at the UI with the grip released suspends gripper input while clicking.

### Prototype motion profile

LOCAL SIM and ROS MOCK default to **150 µs/s** and **300 µs/s²**, with a **60 µs/s** cradle return. The real controller uses the commissioned rates until an operator verifies the prototype settings. On the Pi, back up the real configuration and add the optional block below to that same file. Leave the original commissioned `joints` unchanged.

```bash
cp -p ~/twinsight-demo/config/desktop_pwm.json ~/desktop_pwm.before-prototype.json
nano ~/twinsight-demo/config/desktop_pwm.json
bash ~/twinsight-demo/desktop.sh validate real
```

```json
"prototype_motion": {
  "verified": false,
  "velocity_us_s": 150,
  "acceleration_us_s2": 300,
  "return_speed_us_s": 60,
  "return_acceleration_us_s2": 300,
  "joint_limits": {"1": [50, 100], "2": [50, 100]}
}
```

The listed CH1 and CH2 overrides are examples. Keep loaded joints at their tested rates. Each return leg respects the lower of the per-joint limit and the return limit. Do a short supervised check with the arm supported, unloaded, clear of hard stops, and the cutoff accessible. Check short isolated movements, stopping, and supply stability at the current verified rates first. Use a smaller candidate if needed. Set `verified` to `true` only for the configuration you accept for supervised use, validate again, and restart. Start the first faster check with small single-joint moves and test **Stop & Hold** before coordinated motion. If stopping or power is unstable, hold the arm and restore the prior verified settings before continuing. A changed rate or travel needs another short check for the affected joint.

```bash
bash ~/twinsight-demo/desktop.sh validate real
bash ~/twinsight-demo/desktop.sh stop
bash ~/twinsight-demo/desktop.sh run real
```

Use `stop-mobile` in place of `stop` if the owning launch used `run-mobile`. The prototype declaration takes precedence over the legacy VR-only profile once verified. Setting `verified` back to `false` and restarting removes the prototype rates. Individual calibration steps keep their slow cap. The VR input rate and smoothing stay at 30 Hz and 45 ms, and the electrical PWM stays at 50 Hz.

### Test the gripper and wrist in Unity

1. Open `Assets/Scenes/ArmVRTeleoperation.unity`, select **LOCAL SIM**, and **Enable Arm**. Point away from the panel. Keep middle-finger grip released and ease the index trigger through half and full travel. In **Diagnostics**, CH5 should settle near 2000 and 1500 µs, then return to 2500 µs on release. Watch the CAD jaws and verify the other five PWM values stay fixed.
2. Close the jaws partway and select **All Hold** or simulate tracking loss. Once you enable again, leave the trigger released. The commanded grasp should hold until you match its position with the trigger and continue past it.
3. With the grip held, roll the controller a small amount and confirm CH4 changes. Repeat with pitch and confirm CH3 still acts at its original gain. Test **B** to interrupt and **Return to Cradle** with the gripper unloaded. Repeat with ROS MOCK before supervised REAL testing.

## Motion and validation

The previous 20 Hz grant cadence, exact settled-pose comparison and roughly 5 Hz acknowledgement made a grip sensitive to packet timing and stale feedback. The grip now shows **Detected** immediately and starts sending from a reusable, short-lived Pi-issued stream permit. The first packet of a new grip captures the Pi's current PWM and holds it. Following packets send relative offsets and replace the current target without a per-target acknowledgement. Controller epoch, ownership, sequence, permit lifetime, and grip identity still apply. Release or input expiry cancels the live target while keeping the session enabled. Connection or tracking loss still needs an explicit re-enable. Initial activation, mode switches, and saved-pose operations still use one-use grants.

Active VR reports commanded feedback at up to about 15 Hz with the default control timer, independent of grip acknowledgement. Physical PWM remains nominally 50 Hz. The PCA9685 count under the nominal timing is about 4.9 µs; at 50 µs/s one count can take roughly 0.1 s, and a 250 µs move takes at least five seconds. Higher command rates and stronger input gains alone cannot remove that physical speed limit. Enable **Diagnostics** to see PWM, Pi profile, reported send and acceptance rates, rejected stream samples, and grip-to-feedback round-trip time. Round-trip time includes feedback scheduling. It is not measured servo latency.

The older desktop Cartesian preview searches a small quantized PWM neighborhood, rejects high residual or poorly conditioned targets, and fixes wrist angles. Continuous simulated VR instead uses damped differential IK on the first three joints, projects saturated directions, and limits both task error and PWM lead from current feedback. It makes reachable progress without repeatedly invoking desktop preview. The base frame stays fixed at grip capture. Wrist pitch, wrist roll and gripper remain directly driven; changing pitch can consume some of the XYZ workspace. The model is still provisional. Before any future REAL continuous Cartesian mode, use small supervised desktop PWM changes to measure each joint's sign and displacement, check the CAD axis/TCP against the real mechanism, then verify six small directions from a reachable working pose. Keep REAL Direct Joint until those checks pass.

Use **TwinSight → Validate VR arm teleoperation** for offline scene, mapping and local simulation tests. Direct joint mode produces joint-space motion, including during hand translation. Displayed TCP and PWM are commanded estimates. A future Cartesian strategy can reuse the captured relative hand pose, FK and the existing Cartesian API once the physical geometry and Cartesian behavior are verified. No VR gesture automatically submits a Cartesian target.
