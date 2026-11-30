# Arm lifecycle development

## Audit and scope

Baseline: `470e213`, Unity 6000.5.9f1, ROS 2 Humble. Work is isolated on `feature/arm-lifecycle-gravity`. The existing uncommitted `bringup.launch.py` is preserved (SHA256 `b09af8ea2b600d73333ce0fbde7470331d64d7ab957654608724c5b654a742ae`). Original CAD sources and the HighFaceCount scene remain intact.

The repository already provides CAD meshes and frames, constrained IK, provisional collision checks, a Quest input/session layer, an offline simulated motor model, ROS transports, a stamped base guard and a Python arm controller. These are extended rather than replaced. The Python arm controller previously opened the PCA9685 during node configuration, accepted enable/home/release requests without a supported startup sequence, and only bounded arm velocity. Its joint states were command estimates, not encoder measurements. The new lifecycle must own every arm motion route and defer opening physical hardware until supported startup is confirmed.

Servo configuration agrees with the project handoff: base DS3218 (channel 0), shoulder DS3235 (1), elbow DS3218 (2), wrist pitch/roll and gripper MG996R (3–5). All calibration entries are unverified. No supply switching, current/voltage sensor or measured joint feedback implementation was found. PCA9685 PWM full-off does not switch servo supply power.

The CAD supplies geometry and assembly frames, not trustworthy printed masses: the STEP assigns a generic steel density to printed parts. The mounting offset, tool point, physical zeros, travel and jaw coupling remain provisional. No remote torque calculation can currently establish continuous holding adequacy.

## Dependency-ordered milestones and acceptance

- [x] Audit existing code, preserve user changes and agree shared lifecycle/configuration schemas.
- [x] Robot authority: explicit transition table, supported startup, calibrated hardware gates, coordinated bounded trajectories, fault latching, position provenance and capability reporting. Pure Python tests and the mock CLI exercise startup through shutdown and rejection paths.
- [x] Gravity analysis: CAD-based frames, configurable mass/COM/payload and documented specification provenance. Analytical reference tests and reproducible reports preserve unverified results.
- [x] ROS/Unity implementation: existing transports expose asynchronous operation acceptance/progress/cancel; Unity requests backend transitions and gates teleoperation. Compilation, Edit Mode and offline Play checks executed. Live ROS integration remains untested on this Windows host.
- [x] Commissioning and regression review: available tests reproduced and physical measurements documented. Changes are committed locally; the user's bringup edit is excluded.

## Architectural decisions

Robot-side authority owns motion; Unity's session remains an additional operator input latch. Long operations use accepted service requests with operation IDs, progress status and cancellation, avoiding a new message-generation dependency. Requested, commanded, estimated and measured positions are distinct. Completion of an open-loop command trajectory cannot prove physical arrival.

Faults stop the mobile base and reject new arm motion. Holding validated PWM can be preferable to removing support torque; it is not a remedy for overheating, actuator failure or loss of electrical power. Park requires an explicit mechanical-support confirmation before output release. A reset never resumes motion. Physical activation remains disabled until commissioning validates calibration, configurations and the activation procedure.

Gravity analysis is an offline estimate and optional simulation warning. Hobby position servos do not expose a torque command interface here. No active torque compensation or continuous torque rating is invented.

## Validation results

Executed on the development laptop, without robot or headset:

| Check | Result |
|---|---|
| Arm Python regression and lifecycle suite | 49 passed, including partial activation failure and stale/invalid external feedback handling |
| Gravity Python suite | 23 passed |
| Existing base guard / CAD suites | 4 / 7 passed |
| Unity Edit Mode NUnit | 38 passed, 0 failed (`Library/LifecycleEditFinal.xml`) |
| Unity scene, IK and gravity checks | Passed; 1,140 kinematics assertions plus analytic and CAD/Python gravity parity checks |
| Unity lifecycle config check | Passed supported startup, HOME, PARK/support, shutdown |
| Unity offline Play harness | Passed startup lockout, explicit enable, arm/gripper/base input, UI gates, stop precedence, tracking/application/connection interruption, recovery, parking/support, shutdown, camera/views and optional simulation gravity restriction |
| Hardware-free Python lifecycle CLI | Executed successfully through UNKNOWN → READY → teleoperation → PARKING → supported shutdown |
| Live ROS / Pi / PCA / servo / Quest headset | Not executed; unavailable remotely |

The first Play attempt exposed a graphics-object field initializer error in the new optional gravity overlay. It was corrected and the final combined run completed without that exception. OpenXR reports no headset on this machine; no claim of headset tracking, controller-ray usability or physical performance follows from these tests. Final combined log: `Library/LifecycleFinalValidation.log`; rendered panel review: `Library/LifecycleOperatorPanel.png`. Logs/images are intentionally ignored by Git. The prior Quest APK was not rebuilt for this milestone; rebuild instructions are in the Quest guide.

## Files and responsibilities

| Area | Created or changed |
|---|---|
| Robot authority | `arm_control/arm_control/lifecycle.py`, `hardware.py`, `trajectory.py`, `lifecycle_cli.py`; existing `arm_controller.py`, launch and setup wiring |
| Editable profiles | `arm_control/config/arm_lifecycle.simulation.json`; exact packaged Unity copy `Assets/Resources/arm_lifecycle.simulation.json` refreshed by the scene builder |
| Unity mock/backend | `Assets/Teleoperation/Lifecycle/*`; existing transport/model interfaces and ROS adapter |
| Operator integration | `QuestArmTeleop.cs`, `TeleopWorkspaceView.cs`, new `ArmLifecyclePanel.cs` and `WorkspaceGravityWarnings.cs`; secondary workspace scene and builder |
| Gravity | `tools/gravity/*`, `Assets/Teleoperation/Gravity/*`, example reports and conceptual support SVG |
| Verification | Python lifecycle/gravity tests, Unity `LifecycleTests.cs`, `LifecycleChecks.cs`, `GravityChecks.cs`, extended Play/UI harness |
| Documentation | Lifecycle/ROS guide, this progress record, servo evidence, gravity and mechanical notes, commissioning/Quest guides, README and ROS contract links |

## Classification and remaining work

| Classification | Functionality |
|---|---|
| Implemented and tested | Pure lifecycle/trajectory/hardware mock; offline Unity backend and controls; gravity arithmetic and warnings; available regression tests and CLI workflow |
| Implemented but not integration tested | ROS node/service/topic wiring, ROS-TCP lifecycle bridge, real PCA adapter path behind commissioning gates; Quest deployment of this revision |
| Simulation-only | Shipped PARK/HOME/TEST, assumed demo masses/budgets, fault injections, simplified gravity/holding behavior and candidate restriction |
| Requires physical calibration | Servo pulse/angle/direction, limits, activation sequence, park/home/support contact, mass/COM, mount/tool transform, payload, voltage/current/temperature and chassis stability |
| Requires additional hardware | Real supply switching/telemetry and measured joint feedback; a real mechanical cradle/support must exist before a physical support confirmation is meaningful |
| Not implemented | Direct actuator torque compensation, detailed Unity rigid-body collapse physics, fabricated cradle/spring design and a validated continuous holding rating. No unsupported torque interface or physical safety certification is implied. |

The robot-side Python controller is authoritative for ROS operation. The C# state machine is an offline robot simulator, not an alternative physical controller. Both consume the shared lifecycle schema and profiles. Normal offline disable/stop holds and returns READY; ROS operator stop conservatively latches FAULT and requires its advertised recovery actions. Always follow `allowed_actions` and backend status rather than inferring a transition from a button click.

Follow [ROS and mock instructions](arm-lifecycle-ros.md), [Quest/editor steps](quest-build-and-test.md), [gravity commands](gravity-analysis.md), and the [physical commissioning checklist](physical-commissioning.md). When hardware is available, begin with unloaded, supported individual joint calibration at reduced speeds. Do not set commissioning flags merely to bypass startup checks. No evidence currently establishes that stronger servos are needed.

## Windows PCVR milestone — 2026-11-30

The checkout was on the older `feature/quest-arm-remote-development` branch; it was switched to the requested `feature/arm-lifecycle-gravity` while preserving the two initial local editor-file changes (`ProjectAuditorSettings.asset` and `.slnx`). Unity 6000.5.9f1, Windows Mono support and the existing XR packages are installed. The registered system OpenXR runtime already points to Meta Horizon Link. Standalone OpenXR, automatic XR startup and Oculus Touch were already assigned. Windows is now the active x86-64 Player target, its renderer is explicitly D3D11, and Touch Plus is enabled alongside Touch. Android XR/features and graphics settings are preserved.

The existing adapter uses platform-independent Unity XR devices; no Android-specific input rewrite was needed. The rig audit found an empty InputActionManager and empty controller pose/UI bindings. These are now references to the existing XRI Default Input Actions asset in the same secondary scene. Head tracking, rig objects, ray interactors and the panel design are retained. Input no longer falls back to desktop keyboard poses after VR has been observed during the current Play session, allowing tracking loss to reach the existing stop/re-enable policy.

Changed files: the secondary scene; `QuestControllerInput.cs`; Standalone Touch Plus in `OpenXR Package Settings.asset`; Windows graphics in `ProjectSettings.asset`; new Editor-only `WindowsPcvrWorkspace.cs` and its meta; the PCVR setup guide, existing Quest guide, README and this report. No packages, networking layer, IK, lifecycle authority or ROS transport were replaced. The Editor menu also supports an optional Windows executable with an explicit scene list and offline defaults.

| Category | Executed result |
|---|---|
| Configuration completed | Windows x86-64, D3D11, single OpenXR loader/startup, Touch/Touch Plus, controller pose/UI action references, action manager, existing VR UI and offline/ROS references checked successfully |
| Compilation verified | Unity 6000.5.9f1 Windows compilation succeeded; retained old XRI samples produce existing deprecation warnings |
| Automated tests passed | 38/38 Edit Mode tests; existing offline Play harness passed lifecycle startup/enable/park/shutdown, arm/gripper/base commands, UI/camera/view handling, tracking/disconnect recovery and gravity warning restriction; 1,140 kinematics assertions and gravity parity/lifecycle configuration checks also passed |
| Headset runtime verified | **No** — installed/registered Meta runtime observed, but no worn-headset stereo/tracking/controller-ray demonstration was performed |
| Windows standalone executable | Build helper compiled; optional executable build not executed |
| Physical robot operation verified | **No** — robot, servos, real camera and ROS network deployment not exercised |

Evidence is local and ignored: `Library/WindowsPcvrConfigure.log`, `Library/WindowsPcvrTests.xml`, `Library/WindowsPcvrTests.log`, `Library/WindowsPcvrPlay.log`. The scene file was snapshotted before the existing regeneration-based Play harness and restored afterwards to retain only the intended input-binding changes. Follow [the PCVR guide](windows-pcvr-link.md) for exact Link/runtime, Unity, demonstration and later ROS steps. Actual headset verification remains the operator's next step; the lifecycle gates still apply before pressing X.
