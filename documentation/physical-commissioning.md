# Physical commissioning: what simulation cannot establish

Start with the robot supported, the arm unloaded, and a person at the actuator cutoff. Software stop requests hold commands/PWM; they are not a physical emergency stop. Removing servo power can let a loaded arm fall. Agree on a support and cutoff procedure before powering it.

## Measurements and configuration to record

| Item | Current source | Still required |
|---|---|---|
| Printed link shape and assembly frames | Supplied STEP and STL files | Verify printed dimensions, hardware assembly and pivot interpretation |
| CAD-rest joint angles | Zero means the exported assembly pose | Measure the mapping from this pose to each physical servo |
| Joint directions, pulse reference/range/scale | Example YAML only | Bench measurements for each servo/channel |
| Mechanical travel, home, velocity/acceleration | Provisional development limits | Conservative clearance/load testing and chosen limits |
| TurboPi arm mount | Unverified visual layout offset | Actual adapter geometry, position, orientation and fasteners |
| Tool centre and jaw coupling | CAD-derived candidate and visual ratio | Actual grasp point, finger alignment and servo/linkage relationship |
| Collision clearances | Preliminary capsule/base bounds | Cable, horn, jaw, chassis and environment clearance checks |
| Payload/power/stability | Not validated | Servo voltage/current, brownout behavior, payload and tipping limits |
| Base axes and wheel response | ROS FLU convention in the new workspace | Verify forward, lateral, turn signs and conservative limits |
| Camera/network | Mock delay and local rendering | Real stream framing, timestamp synchronization, latency and dropouts |

Do not copy CAD-rest zero directly into a servo pulse table. Update the Unity configuration and ROS calibration consistently, including angular units. Leave `verified: false` and Unity's hardware-confirmation flag off until the corresponding checks are complete.

## Commissioning sequence

- [ ] Build and run the offline checks first. Verify stop, tracking loss, stale video and reconnect behavior on Quest with the simulated controller.
- [ ] Confirm the Pi environment, I2C address, electrical supply, common ground, output enable/cutoff and absence of competing command sources.
- [ ] With the arm supported and servo leads disconnected, scope PWM frequency/pulse widths and full-off behavior. Follow the existing arm package bench-test instructions.
- [ ] Test **one unloaded joint at a time at reduced speed**. Establish reference pulse/angle, direction, electrical bounds and conservative mechanical travel. Do not approach a hard stop to discover a limit.
- [ ] Check each joint's stop and watchdog hold behavior, then confirm that a new command cannot restart it without explicit enable. Verify the physical cutoff and any motor-board watchdog separately; a ROS timer cannot execute if its process or computer freezes.
- [ ] Assemble/support the arm and measure the actual mount and tool centre. Update Unity pivots/bind pose and the controller's starting references. Test small individual moves again.
- [ ] Verify jaw opening, closing and linkage clearances with no object, then a soft unloaded test object. Check cable routing throughout travel.
- [ ] With wheels lifted, verify base forward/lateral/yaw signs, speed/acceleration bounds, stamped-command rejection and watchdog. Test legacy sources only after explicitly enabling compatibility mode and `/base/enable`.
- [ ] Test base and arm separately on the floor with a supported, unloaded arm. Verify clearances, stability, voltage/current and thermal behavior before increasing travel or load.
- [ ] Establish real camera framing and clocks. Measure video receive age and network delay; test disconnection at rest and low speed. Reconnect must remain stopped until deliberately enabled.
- [ ] Conduct a supervised Quest session: mode changes, clutch/recenter, stop, headset removal, tracking loss, application interruption and network loss. Verify all return to a disabled/held state.
- [ ] Record limits, payload, procedure, software revision and results. Only then enable the hardware configuration gate for the measured setup.

The preliminary collision model excludes detailed jaw, cable and servo geometry. A successful simulation check is not certification of physical collision avoidance or stability.
