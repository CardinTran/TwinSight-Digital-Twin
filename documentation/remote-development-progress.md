# Remote teleoperation development

The latest arm initialization, power/fault and gravity milestone is recorded in [arm lifecycle development](arm-lifecycle-development.md). It adds 49 passing arm Python tests, 23 gravity tests and 38 passing Unity Edit Mode tests, plus offline Play validation. The implementation below is the preceding teleoperation milestone; its APK predates lifecycle controls and must be rebuilt before deploying this revision.

## Scope and preservation

Build a locally testable Quest 3 teleoperation workspace in the existing Unity project. Preserve `HighFaceCount.unity`, its original control scripts, the robot-specific bringup edit, and all supplied CAD source files. Use the existing ROS 2 Humble / ROS-TCP message types. No cloud service is required for core controls.

At the start, Git was on `dev` at `d7af496`. The only tracked user edit was `turbopi_ros2/ros2_ws/src/bringup/launch/bringup.launch.py`. The separate arm workspace and its scripts/materials/docs were untracked work from the preceding development session. A compact snapshot of those files and the user edit is in ignored `TwinSight_dev_v1_unity/Library/RemoteDevelopmentBaseline.zip`. The physical robot and Quest headset are unavailable to this development session.

## Repository audit

- Unity 6000.5.9f1; URP 17.5.0; XRI 3.5.1; OpenXR 1.17.1; Meta OpenXR 2.5.1; Test Framework 1.7.0. Android build support is installed. Preserve the existing older XRI Starter Assets rather than replace the rig.
- Original `HighFaceCount` scene contains the TurboPi URDF, track models, XR rig, ROS base control, orientation feedback and camera panel. The secondary `ArmTeleopWorkspace` contains a placeholder arm and position-only IK.
- Existing `QuestArmTeleop` mixes input, kinematics, ROS and safeguards; even preview mode constructs a ROS connection. Separate transport and session state before extending it.
- Existing arm ROS package validates named commands, calibration and timestamps and provides a mock PWM driver. Stop/watchdog state currently permits fresh commands to resume; change that to require explicit enable. Status only publishes on state changes and can be missed through the bridge's volatile subscriptions.
- Active `driver/controller/controller/mecanum.py` has no motor command timeout or finite validation. Fake odometry timeout is not a motor watchdog. Guard the active motor path rather than add a bypassable parallel guard.
- Feedback age in Unity uses receipt time only. The camera retains old images without a stale indicator. The original orientation subscriber ignores base translation and uses a different quaternion mapping; keep it intact and define a consistent mapping in the new transport.
- Existing Android/Standalone ROS2 symbols and Touch/Quest profiles are enabled. XR hand profiles are disabled and no XR Hands package is installed. Controller support comes first; provide a capability-gated hand-pose input route without a new package.
- Default build settings refer only to a disabled, missing SampleScene. A build helper must explicitly choose the new scene without changing the original profile.
- CAD: 11 separate print STL files plus a handoff note; STEP AP214 contains named stationary/yaw/shoulder/elbow/wrist/jaw groups and hardware references. STEP unit is centimetres; print STL unit is millimetres. Group transforms define CAD-rest frames, not calibrated servo zeroes. No TurboPi mounting adapter is supplied.
- Disk free space at audit: about 12 GB. Use the existing imported project/cache, small source/mesh assets, and no duplicate worktree or package upgrade.

## Milestones and acceptance criteria

- [x] **M1 — Audit and baseline.** Inventory dependencies and defects, preserve current work, define ownership and this checklist. Acceptance: original edits identified, audit grounded in source, independent agents assigned non-overlapping files.
- [x] **M2 — Simulation and motion session.** Shared transport contract, deterministic offline robot with separate commanded/reported motion, delay/fault/dropout injection, explicit enable and latched stop/recovery, configurable limits. Acceptance: deterministic tests cover invalid values, delay, watchdog, stale feedback, disconnect/re-enable and coordinate transforms; offline mode opens no ROS socket.
- [x] **M3 — CAD and kinematics.** Preserve sources, convert with documented units/transforms, build articulated prefab, extend FK/position/constrained-direction IK, gripper and motion/collision limits. Acceptance: dimension/transform checks, FK/IK/limits/rate/collision tests and a reusable model; unverified calibration/mount/TCP clearly labeled.
- [x] **M4 — Quest workspace.** Configurable controller/optional external hand input, arm/base selection, lateral base movement, clutch/recenter, enable/stop, reported/commanded visualization and workspace bounds. Two viewing modes, clearly labeled simulated video and stale/live status. Acceptance: offline Play Mode exercises inputs, mode/view switching, tracking loss and re-enable, and camera status without physical devices.
- [x] **M5 — ROS safeguards.** Reuse topics/messages, validate source time and names, explicit services, heartbeat, guarded base and arm stop/watchdog recovery. Acceptance: existing and new Python tests pass; Unity ROS adapter compiles; actual ROS-TCP/Pi integration is separately identified if unavailable.
- [x] **M6 — Regression and handoff.** Execute available Edit/Play tests, render workspace, prepare Quest build helper, update README/interface/build/commissioning guides and results. Acceptance: original scene and bringup edit preserved, only relevant files committed, generated outputs ignored, exact unexecuted hardware/build checks reported.

## Shared architecture and conventions

`Quest input → session/enable latch → bounded arm IK or base velocity → RobotTransport → offline simulator or ROS adapter → reported state presenter`. Input targets, commanded angles and reported angles are separate. Coordinates: ROS FLU position `(x,y,z)` maps to Unity `(-y,z,x)`; quaternion `(x,y,z,w)` maps to `(y,-z,-x,w)`. Units are metres, radians and seconds. Hardware-specific settings remain provisional until measured.

File ownership: CAD agent owns conversion/source assets/prefab builder; kinematics agent owns ArmPreviewIK and kinematics checks; ROS agent owns transport/mock and robot-side watchdog/stop changes; primary agent owns session/input/UI/scene integration/docs/build and final validation. No overlapping edits or independent Unity processes.

## Validation log

Audit: eight existing Python driver tests passed. Calibration/motion test modules could not load because PyYAML was absent. Unity tests from the preceding prototype are not counted as executed for this milestone. Subsequent milestones record their actual commands/results here.

## Hardware-dependent work

Servo zeroes/directions/pulses, mechanical travel, actual mount offset, payload, power capacity, stability, collision clearances, real camera/network latency and emergency-stop hardware require physical verification. CAD-rest frames and example limits do not establish those values. Software stop holds arm commands/PWM; it is not a physical emergency stop or a proof of safe loaded behavior.

## Local commits and file scope

| Milestone | Commit | Principal files |
|---|---|---|
| Audit | `c62e82f` | This report/checklist |
| Simulation/session | `7a1d854` | `Assets/Teleoperation/Transport/*`, `MotionSession`, input adapters, runtime/test assembly definitions, Edit Mode tests |
| CAD/kinematics | `64d61e9` | Preserved `documentation/cad/*`, `tools/cad/*`, `Assets/RoboticArmCAD/*`, `ArmPreviewIK`, math/coupling helpers and CAD/kinematics editor checks |
| ROS guards | `855bb30` | Arm motion/controller/tests, active base driver/guard/mock/tests/package metadata, ROS message builders and contract guide |
| Quest workspace | `8cc1d46` | Secondary scene, Quest coordinator, camera/UI/motion visuals, setup and offline Play harness, workspace guide |

No remote push, main-branch merge or deployment was performed. The user's bringup launch edit is deliberately excluded from all milestone commits.

## Remaining involvement

No additional CAD files are required for the printed-part model already integrated. Servo/horn/axle reference solids remain in the source STEP; they are not replaced with invented meshes. Actual mounting-adapter geometry and physical measurements are still needed for commissioning. A Quest is required to check controller ray selection, tracking/presence behavior, comfort and performance. An Ubuntu ROS 2 Humble environment is required for live ROS-TCP graph validation; the local Windows session used offline Unity and message/core tests instead. Native hand tracking requires a local provider and gesture mapping; the capability-gated adapter is present, but native hand detection/gestures are not claimed as implemented.

M2 validation: Unity Edit Mode XML reports 16/16 tests passed (11 transport/model tests and five motion-session tests). The session requires enable acknowledgement and latches tracking loss, stale feedback, stop, mode change and reconnect. Offline commanded/reported states, configurable delay and fault injection are separate. New runtime assembly compiled in Unity. No physical device or ROS graph was used.

M3 validation: seven standard-library Python CAD tests passed. Unity constructed the articulated prefab and passed 1,046 custom kinematics assertions (including analytic bind-frame FK, singular/reachable/unreachable targets, constrained direction, gripper, rates, bounds and collision rejection). A DLS direction-clipping defect found by the straight-chain inward-target regression was corrected by scaling the entire coupled step. The real mount, servo mapping, proxy clearances and CAD-derived TCP remain unverified. Source/derived assets are about a few megabytes; no CAD package or sample project was downloaded.

M5 validation: 26 arm Python tests and four pure base-guard tests passed. The initial sandbox run could not write calibration temporary files; the same suite passed outside the sandbox after installing only PyYAML in ignored .venv. The expanded Unity Edit Mode suite passed 18/18, including exact named joint/radian and stamped planar FLU ROS payload checks. The ROS adapter and node sources compile/parse; no ROS graph, TCP endpoint, Pi or physical motors were exercised here. Active base legacy input is intentionally opt-in and still requires explicit enable.

M4 validation: offline Unity Play checks passed startup with no ROSConnection, actual local simulated-camera frames, valid JPEG decoding and malformed/stale rejection, both views, explicit stop/enable precedence, CAD arm/controller motion and gripper reaching commanded/reported state, forward/lateral/yaw base motion, tracking loss/recovery, disconnect/reconnect without resume and nonfinite input rejection. The harness waits for rendered player frames after domain reload and has a timeout. Quest physical input/ray UI/headset performance remain untested. Optional native hand gestures remain provider-dependent.

## Final regression pass

- Unity Edit Mode: **21/21 passed**. Includes transport/model, source message payloads, enable/fault recovery, float/double boundary rounding, and optional external input freshness/event consumption.
- Unity kinematics/scene: **1,140 assertions passed**, including combined wrist/gripper acceleration applied once per frame. CAD prefab, separate commanded/reported references, UI reuse and dimension checks passed.
- Offline Play: **passed**, including CAD arm/gripper movement, proxy-filtered workspace samples, real JPEG decode, invalid/oversized/stale image rejection, view switching, lateral/yaw base movement, stop precedence, tracking/disconnect/pause recovery, invalid/overflowing poses, and holding last-issued targets rather than replaying delayed feedback. Offline mode created no ROS connection.
- Python: **26 arm + 4 base-guard + 7 CAD tests passed**. Actual ROS graph/endpoint execution was not available in this Windows environment.
- Initial Android ARM64/IL2CPP development APK build succeeded; actual APK was about 88 MB (the build-summary total also counted generated debug information). Final source-matched APK rebuild is recorded below when complete.

Review corrections included coupled DLS step scaling near singularities, UI child lookup for names containing slashes, waiting for real player frames in the camera harness, finite/unit-pose validation before transform writes, stop/pause precedence, explicit recovery enable, message snapshot ownership, and separate last-issued versus delayed-reported angles. No physical validation is inferred from these checks.

## Final build and handoff

The final source-matched **ARM64 / IL2CPP Quest development APK built successfully with zero build errors**. Artifact: `TwinSight_dev_v1_unity/Builds/Quest/TwinSightTeleop.apk`, **112,989,217 bytes** (about 113 MB), SHA-256 `efdb3e9a1c378517d9671646589b82ee6676756dbf8d6336338a8158e8ae9e16`. APK contents include the ARM64 Unity OpenXR runtime/loader and IL2CPP native library. The generated manifests declared Internet access and required VR head tracking with Meta Quest device support. The APK starts offline and hardware control remains gated. Packaging success does not establish actual headset operation.

M6 files include the Quest build helper, final input/pause/pose validation, sampled-workspace visualization, boundary-rounding and external-provider tests, commissioning/build guides, README and generated-data ignore rules. Final source checks passed; Unity's conventional trailing spaces in serialized scene YAML are excluded from the source whitespace check.

With filesystem approval, about **6.3 GiB** of generated `Library/Bee/Android` and `Library/Bee/artifacts/Android` caches were removed after the build. The APK, source assets, CAD, baseline snapshot, logs/XML/results and preview were retained; about 9.5 GiB remained free. A future Android build regenerates those caches. Automatic rewrites of pre-existing Unity project/settings assets and IDE solution metadata were restored rather than committed.

The preserved `HighFaceCount` scene matches the original revision, and the user's bringup launch edit matches the baseline snapshot byte-for-byte. All implementation commits are local on `feature/quest-arm-remote-development`; no remote publication or robot deployment occurred.

The remote software milestones are complete within the documented validation boundary. Remaining: live ROS-TCP graph interoperability in Humble, headset controller/ray/presence/performance checks, optional native hand-provider gestures, and physical calibration/mount/power/payload/stability/clearance/latency commissioning. No further user input is required to use the local simulator; those later validations require the corresponding environment or hardware.
