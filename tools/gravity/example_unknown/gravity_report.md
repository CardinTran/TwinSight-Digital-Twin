# Static gravity study

Every row is an offline analysis configuration, never a robot motion command. Advertised stall torque is not continuous holding capacity. Missing masses remain unknown. Demo warning budgets are arbitrary simulation thresholds.

| Configuration | Payload kg | Print mass scale | Shoulder N m | Elbow N m | Shoulder kgf cm | Verdict |
|---|---:|---:|---:|---:|---:|---|
| CAD_REST | 0 | 0.75 | unknown | unknown | unknown | unverified |
| CAD_REST | 0 | 1 | unknown | unknown | unknown | unverified |
| CAD_REST | 0 | 1.25 | unknown | unknown | unknown | unverified |
| CAD_REST | 0.1 | 0.75 | unknown | unknown | unknown | unverified |
| CAD_REST | 0.1 | 1 | unknown | unknown | unknown | unverified |
| CAD_REST | 0.1 | 1.25 | unknown | unknown | unknown | unverified |
| CAD_REST | 0.25 | 0.75 | unknown | unknown | unknown | unverified |
| CAD_REST | 0.25 | 1 | unknown | unknown | unknown | unverified |
| CAD_REST | 0.25 | 1.25 | unknown | unknown | unknown | unverified |
| COMPACT_UPRIGHT_ENVELOPE | 0 | 0.75 | unknown | unknown | unknown | unverified |
| COMPACT_UPRIGHT_ENVELOPE | 0 | 1 | unknown | unknown | unknown | unverified |
| COMPACT_UPRIGHT_ENVELOPE | 0 | 1.25 | unknown | unknown | unknown | unverified |
| COMPACT_UPRIGHT_ENVELOPE | 0.1 | 0.75 | unknown | unknown | unknown | unverified |
| COMPACT_UPRIGHT_ENVELOPE | 0.1 | 1 | unknown | unknown | unknown | unverified |
| COMPACT_UPRIGHT_ENVELOPE | 0.1 | 1.25 | unknown | unknown | unknown | unverified |
| COMPACT_UPRIGHT_ENVELOPE | 0.25 | 0.75 | unknown | unknown | unknown | unverified |
| COMPACT_UPRIGHT_ENVELOPE | 0.25 | 1 | unknown | unknown | unknown | unverified |
| COMPACT_UPRIGHT_ENVELOPE | 0.25 | 1.25 | unknown | unknown | unknown | unverified |
| EXTENDED_HORIZONTAL_ENVELOPE | 0 | 0.75 | unknown | unknown | unknown | unverified |
| EXTENDED_HORIZONTAL_ENVELOPE | 0 | 1 | unknown | unknown | unknown | unverified |
| EXTENDED_HORIZONTAL_ENVELOPE | 0 | 1.25 | unknown | unknown | unknown | unverified |
| EXTENDED_HORIZONTAL_ENVELOPE | 0.1 | 0.75 | unknown | unknown | unknown | unverified |
| EXTENDED_HORIZONTAL_ENVELOPE | 0.1 | 1 | unknown | unknown | unknown | unverified |
| EXTENDED_HORIZONTAL_ENVELOPE | 0.1 | 1.25 | unknown | unknown | unknown | unverified |
| EXTENDED_HORIZONTAL_ENVELOPE | 0.25 | 0.75 | unknown | unknown | unknown | unverified |
| EXTENDED_HORIZONTAL_ENVELOPE | 0.25 | 1 | unknown | unknown | unknown | unverified |
| EXTENDED_HORIZONTAL_ENVELOPE | 0.25 | 1.25 | unknown | unknown | unknown | unverified |
| PARK | 0 | 0.75 | unknown | unknown | unknown | unverified |
| PARK | 0 | 1 | unknown | unknown | unknown | unverified |
| PARK | 0 | 1.25 | unknown | unknown | unknown | unverified |
| PARK | 0.1 | 0.75 | unknown | unknown | unknown | unverified |
| PARK | 0.1 | 1 | unknown | unknown | unknown | unverified |
| PARK | 0.1 | 1.25 | unknown | unknown | unknown | unverified |
| PARK | 0.25 | 0.75 | unknown | unknown | unknown | unverified |
| PARK | 0.25 | 1 | unknown | unknown | unknown | unverified |
| PARK | 0.25 | 1.25 | unknown | unknown | unknown | unverified |
| HOME | 0 | 0.75 | unknown | unknown | unknown | unverified |
| HOME | 0 | 1 | unknown | unknown | unknown | unverified |
| HOME | 0 | 1.25 | unknown | unknown | unknown | unverified |
| HOME | 0.1 | 0.75 | unknown | unknown | unknown | unverified |
| HOME | 0.1 | 1 | unknown | unknown | unknown | unverified |
| HOME | 0.1 | 1.25 | unknown | unknown | unknown | unverified |
| HOME | 0.25 | 0.75 | unknown | unknown | unknown | unverified |
| HOME | 0.25 | 1 | unknown | unknown | unknown | unverified |
| HOME | 0.25 | 1.25 | unknown | unknown | unknown | unverified |
| TEST | 0 | 0.75 | unknown | unknown | unknown | unverified |
| TEST | 0 | 1 | unknown | unknown | unknown | unverified |
| TEST | 0 | 1.25 | unknown | unknown | unknown | unverified |
| TEST | 0.1 | 0.75 | unknown | unknown | unknown | unverified |
| TEST | 0.1 | 1 | unknown | unknown | unknown | unverified |
| TEST | 0.1 | 1.25 | unknown | unknown | unknown | unverified |
| TEST | 0.25 | 0.75 | unknown | unknown | unknown | unverified |
| TEST | 0.25 | 1 | unknown | unknown | unknown | unverified |
| TEST | 0.25 | 1.25 | unknown | unknown | unknown | unverified |

Signs follow CAD positive joint axes; required static holding torque is the opposite sign. Dynamics, friction, temperature, duty cycle, print anisotropy and servo supply drop are not modeled. Gripper pinch/retention and TurboPi stability remain unverified.

Default model missing data:
- Base_Rotating_Platform: mass unknown
- Forearm_Link: mass unknown
- Gripper_Driven_Finger: mass unknown
- Gripper_Follower_Finger: mass unknown
- Gripper_Housing: mass unknown
- REF J2 DS3235: mass unknown
- REF J3 DS3218: mass unknown
- REF J4 MG996R: mass unknown
- REF J5 MG996R: mass unknown
- REF J6 MG996R: mass unknown
- Shoulder_Bracket: mass unknown
- Upper_Arm_Link: mass unknown
- Wrist_Roll_Bracket: mass unknown
- unallocated moving hardware and wiring: mass unknown
