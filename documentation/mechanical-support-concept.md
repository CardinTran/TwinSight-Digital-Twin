# Mechanical support and counterbalance concept

The current evidence does not justify replacing servos or redesigning the arm. First test calibrated servos under power with the robot secured and the arm mechanically supported. Inadequate power delivery, missing active holding torque and excessive loading are separate possibilities.

The supplied CAD establishes a shoulder-to-elbow pivot distance of 110 mm and elbow-to-wrist-pitch distance of 95 mm. These are CAD geometric distances, not independently measured physical link dimensions. The TurboPi mounting adapter, chassis attachment, support contact surfaces and assembled clearances are not supplied. See the [concept sketch](mechanics/arm-support-concept.svg); it is deliberately not a fabrication drawing.

## Supported parking

Prepare an adjustable chassis-mounted cradle with padded contacts under a rigid forearm member and/or wrist housing. A broad contact should distribute force into the printed structure and then the chassis. Avoid servo horns, moving jaws, thin covers, cables, the camera field of view and articulation paths. Confirm load paths and print orientation before selecting pad shapes. Two contacts may constrain roll better than one, but an overconstrained cradle can twist the printed arm; adjust and inspect contact reactions on the real assembly.

Candidate contact regions can be located from the source CAD forearm between elbow and wrist-pitch pivots and the wrist-roll housing. At CAD rest, the forearm pivot midpoint is approximately (11.8413, 0, 16.1967) cm and the wrist-roll pivot is (22.6500, -1.6000, 15.2510) cm in the original CAD frame. These identify regions to inspect, not contact centers or manufacturing coordinates. Actual mounting height, pad offset, clearance and PARK angles remain unverified. Do not fabricate a fixed-height cradle from these values.

Choose PARK with the physical arm supported and calibrate that configuration. Software reaching PARK angles does not prove contact or load transfer. Require operator confirmation of mechanical support before removing holding torque when no support sensor is installed. A future contact/load sensor can strengthen this evidence. Maintain support during initial PWM activation and loss-of-power tests; no deliberate uncontrolled collapse is needed.

## Counterbalance if powered testing shows a need

A shoulder spring could connect a rigid yaw/shoulder support to an upper-arm bracket, clear of horns and moving linkages. Anchor loads must be carried by reinforced material and inspected across the full range. A lighter elbow arrangement may help only if its additional distal mass does not erase the benefit. Do not select springs, anchors or preload from an assumed servo stall rating.

For a proposed anchor layout, `counterbalance_torque(q) = spring_force(q) * perpendicular_moment_arm(q)`. An extension-spring study may use `force = preload + k * extension`, after measuring the actual load model. Compare signed residual `gravity_torque - counterbalance_torque` throughout the workspace, including overassist, opposing motion, minimum extension and stored-energy release. Constant spring torque does not match all arm configurations. No spring constant, preload or final dimensions are specified here.

Reduce avoidable distal wiring loops, fasteners and heavy gripper attachments before adding mass. The static benefit at an upstream joint is removed mass times gravity times perpendicular lever arm. Removing 100 g at a 0.3 m horizontal lever would reduce static load by 0.2942 N m (3 kgf cm); this is a general calculation, not the measured arm's benefit.

## TurboPi stability and power loss

The combined center of mass is the mass-weighted average of chassis, battery, arm, payload and any support/counterbalance hardware. Its projection relative to the wheel support polygon, acceleration and floor conditions determine stability. Those measurements are missing. A spring redistributes internal loads; it does not remove the arm/payload's weight from the chassis. Test compact poses before extended poses, with the base secured.

An actual electrical power failure removes active servo holding torque regardless of software state. Passive support/counterbalance must be evaluated mechanically if collapse prevention is required throughout the workspace. PWM output disable is not electrical servo power switching; the PCA9685 is not the servo supply. Follow the project's physical commissioning checklist before choosing a hardware power-loss strategy.
