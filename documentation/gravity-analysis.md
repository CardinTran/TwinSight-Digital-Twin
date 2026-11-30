# Static gravity analysis

An unpowered hobby servo does not provide active holding torque. The arm's unpowered collapse does not establish that its servos are inadequate. Powered, supported tests and measured mass/calibration data are still required. This tool estimates static gravitational loading; it does not command torque or claim a validated physical safety limit.

## Run without hardware

From the repository root, with Python 3.10 or later (standard library only):

```powershell
python -B -m unittest discover -s tools/gravity -p 'test_*.py'
python -B tools/gravity/gravity_analysis.py --output tools/gravity/results
python -B tools/gravity/gravity_analysis.py --demo --output tools/gravity/results_demo
```

The first model preserves missing masses as unknown. The demo uses explicitly fictional masses and warning budgets. Both currently return `unverified`, including the demo. Each run writes JSON, CSV and a readable Markdown report. Small reproducible example reports are included under `tools/gravity/example_unknown` and `example_demo`. Change payloads and print-mass sensitivity with `--payloads 0,0.05,0.1 --mass-scales 0.75,1,1.25`.

`PARK`, `HOME` and `TEST` are read from the canonical `turbopi_ros2/ros2_ws/src/arm_control/config/arm_lifecycle.simulation.json`. Model identity, joint ordering and radian units must match. Upright and horizontal envelope samples are analysis configurations; some exceed unverified simulation joint limits and are marked noncommandable. No report is a trajectory or approval to move.

## Geometry and mass provenance

The original STEP assembly and print ZIP under `documentation/cad` are preserved. `Assets/RoboticArmCAD/assembly.json` supplies CAD-native occurrence transforms. Native STEP coordinates are centimetres; print STL coordinates are millimetres; the analysis converts both to metres. Native right-handed CAD axes are used for torque calculations. The Unity mesh conversion `(-Y,Z,X)` reflects handedness, so Unity-rendered Euler angles must not be substituted for native rotation matrices. Joint axes are native local positive Z with the existing driven/follower jaw coupling convention.

The model includes upstream servo bodies separately from downstream printed components. Mesh volume and centroid are computed from signed tetrahedra only when the STL has closed manifold edges. These are **solid geometry properties**, not measured printed mass or necessarily the printed part's true center of mass. The STEP's uniform steel-density material metadata does not describe the printed arm. Print infill percentage also does not directly specify total material fraction.

`arm_load_model.json` therefore leaves every actual component mass unknown. Add measured mass, measured/validated COM, servo identity, wiring/fasteners, tool/payload, gravity orientation and mounting data before interpreting an estimate as representative. The demo's PETG density, effective material fraction, 70 g shoulder servo, 20 g wiring allocation and warning budgets are study assumptions. They must not migrate into hardware commissioning values. The gripper TCP is a geometric candidate; jaw contact forces, payload sharing, friction and grip retention are not modeled.

Regenerate the geometry derivative after deliberately reviewing changes to the CAD source:

```powershell
python -B tools/gravity/gravity_analysis.py --prepare-model --output tools/gravity/example_unknown
python -B tools/gravity/gravity_analysis.py --demo --output tools/gravity/example_demo
```

This also refreshes the two JsonUtility runtime exports under `Assets/Teleoperation/Gravity`. Unknown numeric masses become zero **only with `mass_known:false`** in that serialization; they still produce invalid/unknown load estimates, never a zero-load conclusion.

## Calculation and interpretation

For every downstream mass, the contribution about joint i is `axis_i dot ((COM - joint_origin_i) cross (mass * gravity))`. Coupled jaw contributions use their signed motion ratio. Static holding torque has the opposite sign to gravitational torque. `1 kgf cm = 0.0980665 N m`. A configurable design margin scales the load magnitude. Gearing and transmission efficiency are separate explicit assumptions.

Reports separate known-mass partial torque, complete torque, margin-adjusted load, provisional warning ratio and remaining **continuous** capacity. Unknown moving mass invalidates all affected upstream complete estimates. A vertical base yaw has zero gravitational axial torque on a level mount; this says nothing about radial bearing loads or chassis tipping. Gravity direction can be changed to study a tilted mount.

Advertised stall torque is never used as continuous holding capacity. Continuous ratings remain null unless independently supplied and verified for the operating voltage; the tool does not invent a continuous fraction. Known stall references are used only at their exact specified voltage, without interpolation. See [servo and power evidence](servo-power-evidence.md) for manufacturer references, variant uncertainty and shared-rail voltage constraints. A user-supplied provisional warning budget is always labeled an assumption. Voltage outside a known range, inconsistent capacity voltage, missing measurements and provisional geometry prevent an adequacy conclusion.

The model covers static gravity, not acceleration, backlash, friction, thermal duty cycle, supply sag, servo control quality, structural fatigue or load shock. Combined TurboPi stability needs measured chassis mass, center of mass and support polygon. The arm-only COM output cannot establish a tipping margin.

## Unity warning integration

`GravityLoadModel.FromJson(json)` constructs a model; `enabled` defaults false. `Evaluate(double[] radians, float payloadKg)` returns signed `jointTorquesNm`, `holdingTorquesNm`, `jointTorquesKgfCm`, per-joint validity, `warningRatios`, `maxRatio` and provenance/warnings. Its warnings are always simulation-only. The default unknown model produces unavailable estimates instead of invented numbers.

The workspace's `WorkspaceGravityWarnings` component displays joint warning spheres/status and can optionally reject simulated candidate configurations above a provisional budget. Estimates and restrictions default off; restrictions apply only in offline simulation. Select the explicitly assumed demo model to explore payload effects. This does not bypass robot-side lifecycle restrictions or provide torque compensation through PWM servos. The C# helper itself sends no commands.

`Assets/Editor/GravityChecks.cs` supplies analytic and CAD/Python parity checks for the project's Unity batch validation. The Python suite covers analytic m*g*L, downstream sums, rotated axes, vertical-axis torque, jaw coupling, conversions, margin/payload/mass sensitivity, unknown mass, voltage consistency, STL centroid/manifold handling, CAD reconstruction and canonical lifecycle profiles. Execute Unity checks through the documented project validation procedure; Python success alone does not establish C# compilation or Quest validation.
