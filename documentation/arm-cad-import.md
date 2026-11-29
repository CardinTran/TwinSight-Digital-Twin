# The supplied arm model

The arm now has a reproducible, small import path. The supplied STEP file provides the assembly placements, and the print ZIP provides the actual surface meshes. We do not need to install a CAD application, download a new Unity package, or convert the STEP's curved surfaces again.

The original ZIP and STEP are preserved under `documentation/cad/`. The ZIP's `PRINT_HANDOFF.md` is also preserved there. The original STEP includes reference servos, horns, and axles; those reference solids remain available in the source file, but are not substituted with invented meshes in Unity.

## What the files contain

There are **11 separate printable parts**, with **14,476 triangles** in total. Every printable part is assigned exactly once to one of eight named CAD groups:

| CAD group | Printed parts | Role |
|---|---|---|
| 00 Stationary base | Base plate, support ring, servo mount | Fixed |
| 01 Base yaw | Rotating platform, shoulder bracket | Joint 1 |
| 02 Shoulder output | Upper arm link | Joint 2 |
| 03 Elbow output | Forearm link | Joint 3 |
| 04 Wrist pitch output | Wrist roll bracket | Joint 4 |
| 05 Wrist roll output | Gripper housing | Joint 5 |
| 06 Driven jaw | Driven finger | Joint 6 / gripper |
| 07 Follower jaw | Follower finger | Visual follower of joint 6 |

The groups' origins and orientations are useful articulation frames. The STEP export does **not** contain verified servo calibration or physical joint limits. It also does not establish that its displayed configuration is the physical arm's zero position.

## Scale and coordinates

Two different source units are present:

- The ZIP's STL vertices are **millimetres**, confirmed against the handoff and measured mesh bounds: the base plate is 120 × 120 × 5 mm, and the upper-arm part spans 144 mm along its local X direction.
- The STEP's geometry contexts explicitly declare **centimetres**. For example, the base-yaw group is at source Z = 5.1 cm, which is 51 mm above the source base origin.

`tools/cad/prepare_arm_cad.py` converts both sources to **metres** and maps CAD `(X,Y,Z)` to Unity `(-Y,Z,X)`. This matches the usual ROS forward/left/up to Unity right/up/forward direction mapping. It is a reflection, so the converter reverses triangle winding and transforms normals. Rotations use the corresponding basis change; the local CAD positive rotation axis becomes Unity **negative Y**. Real servo directions are still a separate calibration concern.

The STEP has local part placements as well as whole-group placements. Both are preserved. This matters particularly for the gripper housing; simply parenting every STL at a group origin would place it incorrectly.

## Articulation and tool point

The CAD exports its groups as siblings. The prefab builder converts those placements into a serial chain while preserving the exported rest pose:

`base yaw → shoulder → elbow → wrist pitch → wrist roll → driven jaw`

The fixed base remains fixed. The follower jaw is a sibling of the driven jaw under wrist roll. `CadGripperFollower` applies equal-and-opposite jaw rotation as a **provisional visual coupling**; that relationship needs inspection against the actual gearing before physical operation.

Each joint stores its CAD rest rotation separately from its commanded angle. An angle of zero means the **exported CAD pose** for this model. It does not mean a servo centre pulse or a verified physical zero. The initial limits are clearly provisional software examples copied from the existing arm configuration, not measurements extracted from the mesh.

The tool-point candidate is the midpoint of the two finger-tip centre lines in the exported pose. It uses the supplied STL finger-tip extent at local X = 65 mm and the finger's 5 mm thickness. Its forward direction follows the CAD wrist-roll axis. It is labeled unverified: actual grasp contact position, finger opening, compliance, and the desired tool frame must be checked later.

The arm-to-TurboPi mount transform is **not in these attachments**. No adapter STL is included. A virtual mount can be configured, but its final height, translation, rotation, fasteners, clearance, and base stability require the actual mounting design or measurements.

## Rebuilding the assets

From the repository root, with standard Python:

```powershell
python -B tools/cad/prepare_arm_cad.py documentation/cad/TwinSight_RoboticArm_Print_Parts.zip documentation/cad/Complete_Robotic_Arm_Assembly.step
python -B -m unittest discover -s tools/cad -p "test_*.py" -v
```

The converter produces metric OBJ files and `Assets/RoboticArmCAD/assembly.json`, including source hashes, dimensions, CAD frames, and unverified flags. It refuses to replace different original source files silently.

In Unity, **TwinSight → Build CAD arm prefab** creates `Assets/RoboticArmCAD/TwinSightRoboticArm.prefab`. The code entry point is `ImportRoboticArmCad.BuildPrefab()`, which returns the prefab asset. It does not open or save any scene, and it reuses an existing prefab rather than overwriting hand edits.

The builder reads the converter's small OBJ subset directly into Unity Mesh assets. This avoids depending on an OBJ model importer's implicit axis changes. It checks each mesh's bounds and triangle count against the source manifest. Generated mesh assets and the prefab are reusable scene assets; ordinary Unity `Library` and build products stay out of Git.

## Checks and remaining verification

Seven Python tests were executed successfully for this import: part inventory and scale, unique group membership, centimetre/millimetre conversion, coordinate/frame rotation consistency, preservation of nonidentity part placements, reflected triangle winding/metric bounds, and unverified tool/mount/calibration flags.

Unity compilation, prefab construction, scene integration, and movement checks are recorded by the main implementation milestone. The import alone does not validate servo motion, the physical mount, collision clearances, payload, or power capacity.
