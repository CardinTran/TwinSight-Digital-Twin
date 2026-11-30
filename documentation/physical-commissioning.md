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

## Lifecycle commissioning record

Use the following sequence with the lifecycle implementation. Checkpoints are cumulative; stop at the first failed checkpoint. Record instrument readings, photographs, configuration revision and the person confirming each support declaration. A CAD-rest pose or an old command log is not a starting-position measurement.

1. Inspect assembly, fasteners, horns, wiring polarity, insulation, grounds and cable strain relief. Check the installed servo model/variant labels against channels 0–5.
2. Immobilize the TurboPi, remove payload and support the arm mechanically. Keep a person at a suitable electrical cutoff. Do not rely on the servos or a simulated cradle to support an unpowered arm.
3. Verify a regulated servo supply matched to every installed servo and sized using measured loading, wiring/fusing and connector ratings. Keep Pi logic power behavior separate. Record idle and loaded voltage/current; do not infer supply capacity from a label alone.
4. Verify Pi/I2C address and frequency with actuator leads disconnected. Measure PWM pulses and output-disable behavior. Opening the present PCA driver resets all board outputs, so reserve that board for this arm and never open it while it is supporting an unknown loaded pose.
5. Test each unloaded servo off the assembled load at reduced speed with an instrumented supply. This individual testing does not establish that sequential activation of an assembled arm is safe.
6. Measure reference pulse versus angle for each joint. Record zero offsets and units; do not interpret CAD zero as a servo zero.
7. Verify rotation direction for each calibrated channel using small movements.
8. Establish conservative pulse limits and travel without driving into stops. Record approved velocity/acceleration and thermal limits. Update the calibration file only for values actually established.
9. Reassemble with mechanical support and verify small individual joint movements and cable/horn clearances. Keep other joints supported.
10. Weigh links, fasteners, wiring, servos and gripper. Measure centers of mass, joint spacing, mounting transform, payload point and payload mass. Replace unknown gravity inputs with measured values and provenance.
11. Define physical PARK/HOME/TEST configurations inside the measured travel. PARK must contact a real cradle; confirm load transfer and chassis stability before permitting PWM release.
12. Validate the supported activation procedure as an assembled system. PWM writes are sequential in the current driver; do not assume atomic activation or safe unsupported staging. Provide a validated OE/power procedure and support arrangement if the mechanism requires coordinated activation. Keep commissioning flags false until this is resolved.
13. Progressively test shoulder and elbow holding in compact, supported configurations, unloading support only in a controlled manner that prevents a fall. Confirm that powered operation works before considering stronger actuators or redesign.
14. Measure current, voltage drop and servo case temperature over a defined duty cycle. Record duration, ambient temperature and allowed recovery interval. Stall torque is not a continuous holding rating.
15. Validate compact configurations, low payload and slow movement while checking tipping margin and mount loads.
16. Evaluate longer reaches only after lower-load tests pass. Increase reach/payload gradually with a catching support in place, never by deliberately allowing collapse.
17. Validate supported startup and gradual HOME command trajectory. Without encoders, visually verify arrival; software command completion alone is insufficient.
18. Validate parking, human support confirmation and controlled shutdown. PWM-off and supply-off are distinct. The current PCA backend cannot switch or observe the servo supply.
19. Validate stop, cancellation, tracking loss, stale commands, client loss and restart at rest first, then low speed under support. Test voltage/current fault responses using controlled equipment, not unsafe brownouts. Ensure recovery never resumes motion automatically. A fault with uncertain holding capability needs physical support, not an automatic park attempt.
20. Validate base axes with wheels lifted, then a supervised Quest session with a compact arm. Measure video/network latency, check clutch/recenter and power behavior, and record the approved operating envelope before opening the physical teleoperation gate.

**Stop immediately** for unexpected motion, excessive current, heating beyond the servo/supply's established limit, buzzing/stalling, voltage drop, loose hardware, cable tension, loss of support or chassis instability. Request software stop if it can safely hold, secure the arm, then use the agreed electrical cutoff procedure. If electrical/thermal conditions make holding unsafe, prioritize people and mechanical support; software cannot guarantee holding torque. Do not restart until the cause is understood and an explicit recovery is performed.

Additional hardware may be required for a real supply cutoff/switch, current/voltage telemetry, joint encoders and a mechanical parking cradle. A full electrical failure requires passive support/counterbalance or an appropriate mechanical brake; no ROS state machine can generate holding torque without power. Spring rates, attachment dimensions and continuous servo capacities remain undetermined.
