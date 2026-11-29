# Arm lifecycle development

## Audit and scope

Baseline: `470e213`, Unity 6000.5.9f1, ROS 2 Humble. Work is isolated on `feature/arm-lifecycle-gravity`. The existing uncommitted `bringup.launch.py` is preserved (SHA256 `b09af8ea2b600d73333ce0fbde7470331d64d7ab957654608724c5b654a742ae`). Original CAD sources and the HighFaceCount scene remain intact.

The repository already provides CAD meshes and frames, constrained IK, provisional collision checks, a Quest input/session layer, an offline simulated motor model, ROS transports, a stamped base guard and a Python arm controller. These are extended rather than replaced. The Python arm controller previously opened the PCA9685 during node configuration, accepted enable/home/release requests without a supported startup sequence, and only bounded arm velocity. Its joint states were command estimates, not encoder measurements. The new lifecycle must own every arm motion route and defer opening physical hardware until supported startup is confirmed.

Servo configuration agrees with the project handoff: base DS3218 (channel 0), shoulder DS3235 (1), elbow DS3218 (2), wrist pitch/roll and gripper MG996R (3–5). All calibration entries are unverified. No supply switching, current/voltage sensor or measured joint feedback implementation was found. PCA9685 PWM full-off does not switch servo supply power.

The CAD supplies geometry and assembly frames, not trustworthy printed masses: the STEP assigns a generic steel density to printed parts. The mounting offset, tool point, physical zeros, travel and jaw coupling remain provisional. No remote torque calculation can currently establish continuous holding adequacy.

## Dependency-ordered milestones and acceptance

- [x] Audit existing code, preserve user changes and agree shared lifecycle/configuration schemas.
- [ ] Robot authority: explicit transition table, supported startup, calibrated hardware gates, coordinated bounded trajectories, fault latching, position provenance and capability reporting. Acceptance: pure Python tests and mock CLI exercise startup through shutdown and rejection paths.
- [ ] Gravity analysis: CAD-based frames, configurable mass/COM/payload and documented specification provenance. Acceptance: analytical reference tests, incomplete-input rejection, reproducible reports with unverified results clearly labeled.
- [ ] ROS/Unity integration: existing transports expose asynchronous operation acceptance/progress/cancel; Unity requests backend transitions and gates teleoperation. Acceptance: compilation, Edit Mode and offline Play checks without ROS/hardware.
- [ ] Commissioning and regression review: reproduce tests, document run procedures, remaining limitations and physical measurements. Commit only relevant files, never the user's bringup edit.

## Architectural decisions

Robot-side authority owns motion; Unity's session remains an additional operator input latch. Long operations use accepted service requests with operation IDs, progress status and cancellation, avoiding a new message-generation dependency. Requested, commanded, estimated and measured positions are distinct. Completion of an open-loop command trajectory cannot prove physical arrival.

Faults stop the mobile base and reject new arm motion. Holding validated PWM can be preferable to removing support torque; it is not a remedy for overheating, actuator failure or loss of electrical power. Park requires an explicit mechanical-support confirmation before output release. A reset never resumes motion. Physical activation remains disabled until commissioning validates calibration, configurations and the activation procedure.

Gravity analysis is an offline estimate and optional simulation warning. Hobby position servos do not expose a torque command interface here. No active torque compensation or continuous torque rating is invented.

## Validation results

Pending implementation and execution. Prior teleoperation results and the existing Quest APK predate this lifecycle milestone; they do not validate the new code. Results will be recorded here after execution.
