# Desktop arm forward kinematics

`ArmIntegration.unity` displays the estimated tool center point (TCP) in millimeters. The estimate comes from the latest valid controller-commanded PWM on `/arm/lifecycle`. Moving a slider without applying it does not change the estimate. Unknown, stale, or disconnected feedback clears the numeric TCP and its marker. This is CAD geometry with provisional pulse calibration. The robot has no measured joint feedback.

## Frames and extracted geometry

The robot-base origin is the fixed `TwinSightRoboticArm` CAD root under `ArmIntegrationTwin`, at the CAD base datum. Robot X is forward (Unity local +Z), Y is left (Unity local −X), and Z is up (Unity local +Y). A Unity-local position `(uX, uY, uZ)` becomes `(uZ, -uX, uY)`. Model calculations use metres. The readout multiplies by 1000. Moving or rotating the prefab in Unity does not change its base-relative result.

The model reads these transforms from the prefab instead of maintaining a second geometry asset. The table shows the shipped values rounded for readability. Offsets are in the immediate parent's Unity-local coordinates. Quaternion components are in Unity's `(x, y, z, w)` order.

| Pivot or point | Parent-local center (mm) | Parent-local cradle rotation | Pivot-local axis |
|---|---|---|---|
| CH0 Base yaw | (0, 51, 0) | (0, 0, 0, 1) | (0, −1, 0) |
| CH1 Shoulder | (0, 25, 8) | (−0.326506, −0.326506, −0.627211, 0.627211) | (0, −1, 0) |
| CH2 Elbow | (0, 0, 110) | (0, 0.5, 0, 0.866025) | (0, −1, 0) |
| CH3 Wrist pitch | (0, 0, 95) | (0, 0, 0, 1) | (0, −1, 0) |
| CH4 Wrist roll | (0, 16, 61) | (−0.5, 0.5, 0.5, −0.5) | (0, −1, 0) |
| Gripper TCP | (0, 109, 18.5) | (0, −0.707107, −0.707107, 0) | Fixed to wrist roll |

The existing candidate TCP was derived from the midpoint of the CAD finger tips. Channel 5 moves the jaw visualization and leaves the wrist-fixed TCP unchanged. The all-1500 µs baseline evaluates to **X 336.7, Y −16.0, Z 161.4 mm** with the shipped CAD settings.

## Calibration and reuse

In Prefab Mode, select `ArmIntegrationTwin` and expand **Arm Twin Pulse View → Rotary Joints**. Each joint has a local axis, captured cradle rotation, **Degrees Per Us** (initially 0.09), **Increasing Pulse Clockwise** (the sign around that local axis), and **Angular Offset Degrees** (initially zero). Both the twin and FK use `angle = (pulse − 1500) × signedDegreesPerUs + angularOffsetDegrees`. Each pivot applies its cradle rotation before the local-axis offset. A live Unity session uses the geometry snapshot captured on its first valid report. Exit and re-enter Play Mode after editing the prefab.

`ArmForwardKinematics.TryExtract(view, ...)` captures the five-joint chain and the TCP. `TryEvaluatePwm(pwm, ...)` returns position and optionally orientation in the base frame without reading or moving the scene during evaluation. An independent test compares these results to Unity's articulated TCP over the cradle, a known multi-axis pose, randomized poses, a rotated prefab, and a changed joint sign and offset. The estimator has no command publisher.

## Run and verify

1. Open `TwinSight_dev_v1_unity` in Unity and open `Assets/Scenes/ArmIntegration.unity`. Run **TwinSight → Validate desktop arm integration** for the offline CAD and FK regressions.
2. Use the already-running desktop controller and endpoint. To start a mock instance on the Pi, stop an existing desktop instance safely first, then run `bash ~/twinsight-demo/desktop.sh run mock`.
3. Enter Play Mode and connect at `192.168.149.1:10000`. Before valid feedback, the numeric TCP is unknown. Enable the mock arm, apply a slider target, and observe the base axes and TCP marker beside the twin. Use **Return to Cradle** and compare the settled readout against the baseline above. A Raspberry Pi redeploy is unnecessary for this Unity-only change.
