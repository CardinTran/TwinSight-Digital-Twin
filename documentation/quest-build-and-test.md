# Quest build and remote testing

For the Windows demonstration, use [Windows PCVR with Meta Horizon Link](windows-pcvr-link.md): **TwinSight → Configure Windows PCVR**, start USB Link, open ArmTeleopWorkspace and press Play. This uses Windows OpenXR and does not require an Android APK. The Android instructions below remain available for standalone Quest deployment.

Use the existing project with Unity **6000.5.9f1**. Do not create a second project or import another XR sample. The installed configuration already uses Android API 32 minimum, ARM64, IL2CPP, OpenXR and Meta Quest/Touch features. Native hand tracking is not enabled; controller input is the supported path.

## Open the workspace

Open `Assets/Scenes/ArmTeleopWorkspace.unity`. It starts with **OfflineSimulation**, motion disabled and hardware confirmation off. The blue CAD arm is reported state; the amber ghost/skeleton is commanded state. The outer rings are a geometric reach bound. Dots sample configurations inside joint limits and filtered by the preliminary static collision proxies; they do not guarantee a collision-free path or every requested tool orientation. The mount and tool point are unverified.

The lifecycle panel beside the camera now requires **Supported PARK confirmed → Initialize → READY → Enable teleoperation**. In offline mode the support declaration applies only to the mock. In physical mode it asserts an actual known pose resting on a real support. The sample PARK/HOME/TEST values are simulation-only. HOME trajectory completion does not verify physical arrival. Request Park, wait for command completion, then confirm mechanical support before shutdown/output release. Cancel interrupts a trajectory and latches a fault. Restore the cause, support the mechanism where necessary, reset the eligible fault and explicitly repeat initialization; faults never automatically resume teleoperation.

| Action | Quest controllers | Editor without headset |
|---|---|---|
| Enable (release both grips first) | Left X | Enter |
| Software stop | Left Y | Escape |
| Arm / base mode (disables motion) | Right A | Tab |
| Twin / camera view | Right B | V |
| Clutch arm target | Right grip + hand motion | Space + move Right Controller transform |
| Gripper | Right trigger while arm clutch held | G while clutch held |
| Recenter target (requires enable again) | Right stick click | R |
| Base forward/back and lateral | Left stick while left grip held, in base mode | W/S, A/D while Left Shift held |
| Base yaw | Right stick X while left grip held | Q/E while Left Shift held |

Button assignments, movement scale/limits and base forward/lateral/yaw inversion are serialized settings. Set controller/transport joint and base limits before Play or building; restart the session after changing configuration so the transport uses the same bounds. Target position and direction are smoothed and rate-limited. Tool roll follows relative hand twist within configured limits. Stop, mode change and recenter take precedence over enable. Tracking/focus loss, stale feedback, faults and reconnect invalidate motion enable. Clutch release holds the last issued target rather than replaying delayed reported positions.

The panel has Enable, STOP, Base/arm, Recenter and Camera/twin buttons, plus Offline / ROS mock / gated Hardware connection choices. Changing connection stops motion and requires enable again. Configure the ROS endpoint with the existing Robotics ROS Settings before deployment. Hardware selection remains locked until physical commissioning is recorded. Actual controller-ray selection must be checked on a headset; controller-button mappings are available independently. The editor keyboard route is blocked from real-hardware output.

## Offline fault exercises

Select **Arm Teleop Workspace → OfflineRobotTransport**. Adjust communication, movement and feedback delay; use the disconnected, stale-feedback, power-loss, voltage-drop, overcurrent, initialization-failure, missing-feedback, restart and insufficient-holding toggles. Observe the distinct reported and commanded joints. Clear the simulated cause, confirm support if outputs are held, reset the eligible fault, confirm supported PARK and initialize again. Release grips and explicitly enable only after READY. Clearing the failure alone must not move the robot.

The editable profile source is `turbopi_ros2/ros2_ws/src/arm_control/config/arm_lifecycle.simulation.json`. After editing it, run **TwinSight → Upgrade remote teleoperation workspace** to refresh the exact packaged Resources copy. The menu modifies only the secondary workspace; preserve the original scene. Lifecycle and gravity checks reject invalid units, joint ordering and out-of-range poses.

The local camera is labeled **SIMULATED VIEW — not a robot camera**. ROS mode instead subscribes to `/image_raw/compressed`. Frozen video is labeled stale and the last frame may remain visible. Source-to-receipt timing appears only after explicitly declaring synchronized clocks; it is not a complete end-to-end visual latency measurement.

## Run automated checks

From the repository root, substitute the installed Unity executable path if necessary. Run only one Unity process for this project at a time.

```powershell
$unityEditor = 'C:/Program Files/Unity/Hub/Editor/6000.5.9f1/Editor/Unity.exe'
$unityProject = (Resolve-Path 'TwinSight_dev_v1_unity').Path
& $unityEditor -batchmode -quit -projectPath $unityProject -executeMethod RemoteTeleopWorkspace.ValidateAndRender -logFile "$unityProject/Library/RemoteTeleopEdit.log"
& $unityEditor -batchmode -runTests -testPlatform EditMode -assemblyNames TwinSight.Teleoperation.EditTests -projectPath $unityProject -testResults "$unityProject/Library/TeleopEditTests.xml" -logFile "$unityProject/Library/TeleopTests.log"
& $unityEditor -batchmode -projectPath $unityProject -executeMethod ArmWorkspaceSmokeCheck.RunValidated -logFile "$unityProject/Library/LifecycleFinalValidation.log"
```

The Play check exits Unity itself; do not add `-quit` to that invocation. Test XML/logs and preview images live in ignored `Library/`. Results actually executed during development are recorded in `remote-development-progress.md`.

## Build the development APK

Select Android as the active platform. Use **TwinSight → Build Quest offline workspace APK**. The helper explicitly includes only the new scene, preserves the original build-scene list and existing Android settings, and writes ignored `Builds/Quest/TwinSightTeleop.apk`.

For batch mode:

```powershell
& $unityEditor -batchmode -quit -buildTarget Android -projectPath $unityProject -executeMethod BuildQuestWorkspace.Build -logFile "$unityProject/Library/QuestBuild.log"
```

A successful APK build verifies packaging, not headset behavior. With a developer-enabled Quest connected and USB debugging authorized, install using Meta Quest Developer Hub or `adb install -r Builds/Quest/TwinSightTeleop.apk` from the Unity project directory. Then verify stereo rendering, head/controller tracking, UI readability, every mapping, stop/re-enable, frame rate and simulated camera performance. Start offline. Hardware output remains gated and requires the physical commissioning checklist.

## Optional hand-pose integration

`ExternalPoseInput.Submit(TeleopInputFrame)` is a local provider/replay interface. Assign that adapter instead of QuestControllerInput only when a compatible local hand provider is installed. Stale updates clear tracking. No hand gestures, external service or new XR Hands dependency is silently installed. Native Quest hand detection and gestures remain a separate optional integration and are not claimed as headset-tested.

The existing local ARM64/IL2CPP development APK (approximately 113 MB) predates the lifecycle extension. Rebuild from the updated scene to deploy lifecycle controls. Generated Android caches were removed to recover storage after the earlier build; the next build regenerates them. Exact executed results and artifact hash of that earlier artifact are in the development report.
