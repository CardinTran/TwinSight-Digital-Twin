# TwinSight robotic arm print handoff

The ZIP contains 11 individual arm STL files, plus the TurboPi adapter when measured mounting data was provided. Import the STLs as separate objects into Bambu Studio or the shop's slicer. Choose the actual printer, nozzle, build plate and filament profiles. Orient and arrange the parts, then use **Slice Plate** and preview the layers before printing. The slicer creates the printer-specific toolpaths.

Import the files in millimetres at 100% scale. Check that `Base_Plate.stl` measures 120 × 120 × 5 mm. The longest part is `Upper_Arm_Link.stl` at 144 mm. Confirm that the chosen orientation, supports and brims fit on the actual printer.

| STL | Nominal dimensions, mm | Starting orientation |
| --- | --- | --- |
| Base_Plate | 120 × 120 × 5 | Flat on its underside |
| Base_Servo_Mount | 73 × 52 × 37 | Servo-seat top down, posts up |
| Base_Support_Ring | Ø116.9 × 47.8 | Pilot lip down, posts up. Check the ledge for support. |
| Base_Rotating_Platform | Ø108 × 5 | Flat, thrust face down |
| Shoulder_Bracket | 67 × 36 × 62.7 | Flat rear bridge down. Inspect cheek roots and foot support. |
| Upper_Arm_Link | 144 × 32 × 48.7 | Driven cheek down. Check the opposing cheek and servo seat for support. |
| Forearm_Link | 129 × 32 × 42 | Driven cheek down. Check the opposing cheek and wrist seat for support. |
| Wrist_Roll_Bracket | 65 × 67 × 32 | Horn-pad side down, with a brim if needed. Support the perpendicular seat. |
| Gripper_Housing | 67 × 60.1 × 28.4 | Rear horn face down. Inspect the follower pedestal and seat openings. |
| Gripper_Driven_Finger | 84.5 × 39 × 5 | Flat, horn face down |
| Gripper_Follower_Finger | 84.4 × 38.8 × 5 | Flat on the matching face |

If included, `TurboPi_Mount_Adapter` uses the measured dimensions in the run's `review.txt`. Print it flat and inspect both sets of fastener recesses in the layer preview. Check fit on the actual chassis before assembly.

## Hardware for assembly

The Fusion assembly shows purchased hardware for reference. The 11 STLs are the pieces to print. Use the six matching factory servo horns and their centre screws, case and horn fasteners, and three smooth metal axles with retainers. The follower jaw needs one smooth 4 mm pin or an M4 shoulder bolt with a smooth bearing surface through the finger, plus washers as space permits and a locknut or retainer. Its printed bore is nominally 4.4 mm. Set the retainer so the finger still turns by hand. The shoulder and elbow use the other two smooth axles. Follow the project fabrication guide for the remaining fasteners.

First-article starting settings are PETG, 0.4 mm nozzle, 0.20 mm layers, 4–5 walls and 30–40% gyroid. Use the shop's validated filament profile. Keep supports off gear teeth, fit holes and running faces where possible. Preview the layers for unsupported sections and check whether support can be removed without damaging the part.

Before committing to all 11 parts, print the servo-seat and horn coupons from Fusion's `fit` mode, using the planned material and settings. Fit the real servos, horns and screws. Print the two fingers early and check that they turn smoothly through their travel. Confirm the TwinSight mounting-hole pattern and review the arm run's `review.txt` with the design owner before printing the base and remaining structural parts.
