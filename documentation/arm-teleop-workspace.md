# TurboPi and arm workspace

Open `Assets/Scenes/ArmTeleopWorkspace.unity` in Unity 6000.5.9f1. The original `HighFaceCount.unity` and its original control/video scripts remain intact. This separate workspace uses the supplied CAD arm, a Quest input adapter, bounded kinematics, a latched motion session, and interchangeable offline/ROS transports.

The default is **offline simulation, motion disabled**. The reported blue arm follows simulated feedback; the amber ghost/skeleton shows commanded state. Printed geometry and assembly placements come from the supplied STEP/STLs. The TurboPi attachment offset, CAD-rest-to-servo mapping, tool-centre candidate, joint limits and collision proxies are explicitly unverified.

## Try it

Press Play. Without a headset, Enter enables after the simulated controller reports readiness; Tab switches arm/base and disables motion; Escape stops. In arm mode hold Space and move the Right Controller transform; G controls the gripper. In base mode hold Left Shift with WASD for forward/lateral motion and Q/E for yaw. V changes views and R recenters (requiring enable again).

With Quest controllers, use left X to enable, left Y to stop, right A for mode, right B for view, right grip for the arm clutch, right trigger for the gripper, and left grip plus both sticks for base motion. Release grips before enabling. Button choices and scales are configurable. The panel also provides operator and connection-mode buttons.

## What is implemented

- Articulated CAD prefab with preserved rest frames, separate jaw components and provisional follower coupling.
- Pure FK, position IK, constrained tool direction and relative wrist twist; bounded, smoothed targets and per-joint velocity/acceleration shaping.
- Sampled kinematic workspace points filtered by static collision proxies, plus geometric outer-reach rings.
- Candidate rejection for invalid, unreachable or preliminarily colliding paths. Capsule self/base checks and sampled sweeps are approximations, not validated collision avoidance.
- Separate targets, commands and reported state; base pose follows reported odometry/simulation.
- Explicit enable, stop and re-enable after tracking/focus loss, feedback timeout, faults, reconnect or mode changes.
- Offline simulated arm/base, communication/movement/feedback delay, disconnect/stale/fault injection and watchdog.
- Twin/miniview and camera-focused views, source labels, joint comparisons/limits, tracking/control/fault status, camera age/stale warnings and an explicitly simulated local camera.
- Existing ROS-TCP messages/services, stamped guarded base commands, named arm commands, gripper as `gripper_joint`, feedback source-time validation and robot-side watchdogs.

No physical servo, payload, stability, camera latency or headset behavior has been established by the software tests. Native hand tracking is optional and requires a local provider through `ExternalPoseInput`; it is not silently installed or presented as working.

See the [Quest controls/build/test guide](quest-build-and-test.md), [CAD provenance](arm-cad-import.md), [ROS contract and guarded-base compatibility change](teleop-ros-contract.md), [physical commissioning checklist](physical-commissioning.md), and [executed development results](remote-development-progress.md).
