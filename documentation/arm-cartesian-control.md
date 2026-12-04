# Desktop Cartesian control

The **Cartesian control** tab in `Assets/Scenes/ArmIntegration.unity` adds preview and explicit point-to-point XYZ execution. The current TCP and live twin follow controller-commanded PWM. The servos have no measured position feedback.

## Deploy and test in mock

From the development checkout containing the Cartesian changes:

```bash
bash scripts/demo/deploy.sh
ssh pi@192.168.149.1
```

On the Pi, disable and hold any real session and support the arm before stopping it. Stop any separately launched controller in its owning terminal.

```bash
bash ~/twinsight-demo/desktop.sh stop
bash ~/twinsight-demo/desktop.sh run mock
```

1. Open `TwinSight_dev_v1_unity` on Windows. Open `Assets/Scenes/ArmIntegration.unity`, press Play and connect to `192.168.149.1:10000`. Verify **MOCK** and click **Enable arm**.
2. Using **PWM sliders**, apply `[1450, 1250, 1750, 1700, 1500, 1300]` as a mock-only test pose. Wait for the commanded pose to settle.
3. In **Cartesian control**, select **Relative jog** and **5 mm**. Click **Forward**, then **Preview Target**. The target arrow and cyan ghost show the request and prediction. The live twin and commanded PWM should stay at the starting pose. **Clear Target** discards the draft and preview.
4. Click **Execute Movement** after reviewing the mock preview. The live twin follows commanded feedback and the PWM sliders sync after completion. Try another direction, then try **Absolute XYZ** using a target a few millimeters away from the displayed position. Absolute coordinates are measured from the base origin. Relative button presses accumulate from the same captured reference until the draft is cleared or the commanded pose changes.
5. Test **Stop & hold** during a move, and test a disconnect during a move in a separate run. The controller holds PWM. Reconnection requires explicit re-enable. Verify **Return to Cradle** from a settled pose. It clears the preview and uses the existing cradle path.
6. For offline Unity checks, choose **TwinSight → Validate desktop arm integration**. This exercises CAD FK, jog signs, absolute and relative target arithmetic, ghost isolation, disagreement rejection and feedback synchronization without connecting to ROS.

## Supervised physical mapping and six-direction check

1. Start `bash ~/twinsight-demo/desktop.sh run real` on the Pi. Use the existing commissioned configuration, supported initialization and accessible physical cutoff described in the [desktop arm guide](arm-integration.md). Select a physically reviewed, supported working pose away from mechanical limits. The PWM vector in the mock test is for simulation.
2. With real Cartesian execution still blocked, use the commissioned **PWM sliders** to make small, supervised changes to one of CH0–CH4 at a time. Compare each physical joint and resulting TCP displacement against the live CAD estimate. Check the base axis signs, TCP location, joint axes, direction, slope and offsets over the intended testing region. Verify CH5 only changes the jaws. If they disagree, stop and correct the visual calibration before granting Cartesian permission.
3. After the physical mapping review, obtain a successful preview in **REAL** and select **Copy geometry fingerprint**. Disable and hold, support the arm, stop the controller, and back up then edit the existing desktop config:

```bash
bash ~/twinsight-demo/desktop.sh stop
cp -p ~/twinsight-demo/config/desktop_pwm.json ~/twinsight-demo/config/desktop_pwm.json.before-cartesian
nano ~/twinsight-demo/config/desktop_pwm.json
```

Add the following as a top-level property with the copied SHA-256 in place of the example text. The speed and limits are optional. This permission is separate from existing PWM commissioning.

```json
"cartesian": {
  "verified_geometry_sha256": "paste-the-reviewed-fingerprint-here",
  "max_displacement_mm": 15,
  "max_joint_change_us": 30,
  "tolerance_mm": 5,
  "speed_us_s": 20
}
```

```bash
bash ~/twinsight-demo/desktop.sh run real
```

4. Reconnect and explicitly enable the supported arm. Test **Forward**, **Backward**, **Left**, **Right**, **Raise**, and **Lower** one at a time. Begin with the smallest reliably representable jog. If 1 mm is rejected because of quantization, review a 5 mm preview before using it. Inspect the ghost and proposed joint changes, confirm clearance along the full joint move, and select **Execute Movement**. Check the physical direction after each movement. If the arm moves differently than expected, stop and investigate before continuing.
5. Finish with **Disable & hold**, secure the arm, then run `bash ~/twinsight-demo/desktop.sh stop`. Support the arm before removing power.

## Geometry, motion and reuse

The [forward kinematics model](arm-forward-kinematics.md) provides the CAD joint chain, provisional angular calibration and TCP. Unity sends a versioned geometry snapshot with each preview. The Pi reconstructs it and binds the result to the current commanded seed and desktop session. Unity independently evaluates the returned effective PWM and requires agreement within 0.1 mm before presenting the result for execution. Robot X is forward, Y left and Z up. Unity local `(x, y, z)` maps to robot `(z, -x, y)`. The wire format uses metres and the GUI displays millimeters.

The numerical search enumerates PCA9685 output counts within commissioned limits and the per-joint jog window for CH0–CH2. Wrist pitch, wrist roll and gripper keep their commanded PWM. The Pi evaluates all six effective outputs in FK, checks movement direction after quantization, applies the residual tolerance (at most 45% of the requested distance), and rejects near-singular solutions using a finite-difference conditioning check. Some targets and some 1 mm jogs will be rejected. The default jog cap is 15 mm, per-joint change cap is 30 µs and peak velocity cap is 20 µs/s, further limited by each commissioned joint. The existing trajectory generator enforces acceleration and the desktop watchdog remains active. The arrow shows the request and the ghost shows the destination. The arm takes a joint-space path. Clearance remains an operator check.

The existing `/arm/pwm_commands` protocol adds `cartesian_preview` (CAD geometry, seed and absolute base-frame target) and `cartesian_execute` (the returned single-use preview token and explicit clearance). Results appear under `pwm.cartesian` on `/arm/lifecycle`. The token expires after 20 seconds and is invalidated by a changed pose, a conflicting command or a replaced session. Future input methods can compose a target with `ArmCartesianTarget.SetRelative` or `SetAbsolute` and use the same ROS solver and motion controller. Continuous target replacement, orientation constraints, collision validation and VR tracking remain future work.
