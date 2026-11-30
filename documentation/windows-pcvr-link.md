# Windows PCVR through Meta Horizon Link

Use Unity 6000.5.9f1 and the existing `TwinSight_dev_v1_unity` project on `feature/arm-lifecycle-gravity`. This route renders on Windows and sends tracking/input over the Quest USB Link connection. It does not build or install an Android APK. The Raspberry Pi/ROS connection remains a separate network connection.

## PC and headset setup

1. Keep the existing Unity installation. Windows Editor/Mono support is installed on this laptop. Editor Play does not require Android tools or Windows IL2CPP. For an optional IL2CPP Windows executable, add Windows Build Support (IL2CPP) through Unity Hub and its required C++ toolchain; the demonstration can use the existing Mono backend. Preserve Android Build Support, SDK/NDK and OpenJDK for later Quest APK builds.
2. Open the installed **Meta Horizon Link** PC app. Connect Quest 3 with a USB data cable, preferably USB 3, and complete device pairing if needed. In Devices, confirm the headset is connected. If Link cannot establish a connection, use its built-in USB cable connection check.
3. In the PC app, open **Settings → General → OpenXR Runtime → Set Meta Horizon Link as active**. A disabled/grayed button indicates it is already active. This PC was inspected and already points to `C:\Program Files\Meta Horizon\Support\oculus-runtime\oculus_openxr_64.json`. Do not select SteamVR or a simulator runtime for this demonstration.
4. If using the installed Meta development features, enable **Settings → Developer → Developer Runtime Features** as described by Meta. No passthrough, face/eye tracking or camera permissions are needed for this virtual workspace. Restart Unity after changing Link runtime/developer settings.
5. Put on the headset, enable Quest Link in headset Settings and launch the USB Link session. Turn off Air Link for a USB session if it is selected. Remain in the Link environment before pressing Play in Unity.

Meta's [Link development instructions](https://developers.meta.com/vr/documentation/unity/unity-link/) document the runtime selector and Play-in-Editor workflow. Unity's [scripting backend guidance](https://docs.unity.com/en-us/engine/6000.3/manual/programming-environment/scripting-backends/intro) distinguishes Mono from the optional IL2CPP toolchain.

## Unity configuration

1. Open the existing project with **6000.5.9f1**.
2. Choose **TwinSight → Configure Windows PCVR**. This selects Windows x86-64 Player, enables the existing Standalone OpenXR startup and Touch/Touch Plus profiles, chooses Direct3D11, and opens `Assets/Scenes/ArmTeleopWorkspace.unity`. It fills missing controller pose/UI bindings and the empty rig action-manager list using the existing XRI action asset. It does not rebuild the scene or change Android XR settings.
3. In **File → Build Profiles**, confirm **Windows**, architecture **Intel 64-bit/x86-64**, is active. The built-in Windows platform is sufficient; a new custom profile is unnecessary. Leave the existing Android platform/settings available.
4. In **Edit → Project Settings → XR Plug-in Management → Windows/Standalone**, confirm **OpenXR** and **Initialize XR on Startup** are enabled. OpenXR is the sole loader; do not add the Oculus XR loader alongside it.
5. In **XR Plug-in Management → OpenXR → Windows/Standalone**, confirm **Oculus Touch Controller Profile** and **Meta Quest Touch Plus Controller Profile** are enabled. Use **System Default** for any editor-only runtime override, so the registered Meta runtime is used. Clear any simulator-specific `XR_RUNTIME_JSON` override before launching Unity. Windows graphics uses D3D11; the existing Input System remains active.
6. Leave **Arm Teleop Workspace → Quest Arm Teleop → Output = OfflineSimulation** and **Geometry And Calibration Confirmed = false**. Leave simulated fault toggles off. The existing XR Origin, headset/controller tracking, XRI action manager and ray UI are retained.

The active build target is local editor state. After another developer switches to Android, rerun Configure Windows PCVR. No extra XR package, Meta SDK bundle, networking package or ROS installation is needed for offline PCVR.

## Run the demonstration

1. With USB Link active and the headset worn, press **Play** in Unity. The scene should appear stereoscopically in the headset. Keep the Game view focused if the editor is configured to pause input in the background.
2. Look and move your head. The view should follow translation and rotation. Check the existing status panel reports head, left and right tracking **OK**; move both controllers and check their tracked representations/rays. These observations require the real headset and are not established by automated checks.
3. Use the existing ray/UI selection to click **Supported PARK confirmed**, then **Initialize**. In offline mode these declarations apply only to the simulator. Wait for **READY**. Left X deliberately cannot bypass initialization.
4. Release both grips and press **left X** to enable. Hold the **right grip** and move the right controller; the existing IK moves the commanded arm and the simulated reported arm follows. **Right trigger** operates the gripper while the clutch is held. Release the grip to hold the target; reclutch to reposition your hand without jumping the target.
5. Press **right A** to select mobile-base mode. The mode change disables motion: release grips and press **left X** again. Hold **left grip**, use the **left stick** for forward/back/lateral movement and **right stick X** for yaw.
6. **Right B** switches twin/camera views. The camera is explicitly simulated offline. **Right stick click** recenters and requires another enable. **Left Y** requests software stop.
7. To finish, request **Park**, wait for command completion, declare **Resting on support confirmed**, then request **Controlled shutdown**. Exit Unity Play Mode.

Tracking loss, headset removal where reported, focus loss and disconnect must disable motion. Once this adapter has observed VR during a Play session it cannot silently fall back to keyboard tracking after Link drops. Restore tracking and explicitly re-enable/recover according to lifecycle status. To intentionally return to the editor-only keyboard mode, stop Play and start a fresh session without VR.

## Optional Windows executable

With Windows active, choose **TwinSight → Build Windows PCVR executable**. Output is `Builds/WindowsPCVR/TwinSight.exe` inside the Unity project (ignored by Git). Keep the complete output directory, including the Data folder and Unity DLLs. Start Meta Horizon Link first, then launch the executable. It uses the same scene, offline defaults and lifecycle. The helper supplies the scene explicitly and preserves the global scene list used by other targets. This optional build is separate from Editor Play.

For command-line use, close other Unity processes for this project first:

```powershell
$unityEditor = 'C:/Program Files/Unity/Hub/Editor/6000.5.9f1/Editor/Unity.exe'
$unityProject = (Resolve-Path 'TwinSight_dev_v1_unity').Path
& $unityEditor -batchmode -quit -buildTarget Win64 -projectPath $unityProject -executeMethod WindowsPcvrWorkspace.Configure -logFile "$unityProject/Library/WindowsPcvrConfigure.log"
& $unityEditor -batchmode -quit -buildTarget Win64 -projectPath $unityProject -executeMethod WindowsPcvrWorkspace.Build -logFile "$unityProject/Library/WindowsPcvrBuild.log"
```

## ROS later

Keep USB Link running for display/tracking. Configure **Robotics → ROS Settings** with the Raspberry Pi/ROS host IP and existing port 10000. Use **ROS mock** first according to the [lifecycle ROS guide](arm-lifecycle-ros.md); physical mode remains behind hardware commissioning and robot-side lifecycle gates. USB Link does not transport ROS traffic, replace the network connection, or bypass calibration, limits and watchdogs. No ROS service is needed for the offline demonstration.

## If Play stays flat or controls are missing

- Confirm the headset is actually inside the Link session, not merely connected for file transfer/charging. Restart Play after establishing Link.
- Confirm Windows is active and Meta is the OpenXR runtime. A simulator override can take precedence over the system runtime.
- Confirm head/left/right status is OK before enabling; retain both Touch profiles and the existing action manager. Do not replace the rig or import another Starter Assets sample.
- If tracking is OK but motion is disabled, check UNKNOWN/READY/FAULT and release grips. Complete lifecycle initialization or recovery before pressing X.
- If there are startup errors, inspect Unity Console and `Logs/Editor.log`. Configuration/compilation success alone does not prove Link rendering, physical controller tracking or controller-ray selection.

Executed validation and remaining limits are recorded in the PCVR section of [the development report](arm-lifecycle-development.md). Headset runtime and physical robot operation require separate confirmation.
