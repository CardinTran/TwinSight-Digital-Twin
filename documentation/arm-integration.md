# Desktop arm integration and cradle commissioning

## Quick start

On the MacBook, from the TwinSight repository root. Save or commit local changes before updating from the remote. Use the checkout containing this implementation.

```bash
git switch feature/arm-integration
git pull --ff-only origin feature/arm-integration
bash scripts/demo/deploy.sh
ssh pi@192.168.149.1
```

On the Pi host, check the container, then generate and validate the separate desktop configuration. The validator reads only PCA9685 MODE1 in real mode. It never opens the PWM driver or initializes outputs.

```bash
docker ps -a --filter name=TurboPi
bash ~/twinsight-demo/desktop.sh migrate
bash ~/twinsight-demo/desktop.sh validate real
bash ~/twinsight-demo/desktop.sh validate mock
```

Start a mock arm on domain 54. Keep this Pi terminal open:

```bash
ROS_DOMAIN_ID=54 bash ~/twinsight-demo/desktop.sh start mock
```

In a second Pi terminal, start its ROS-TCP Endpoint on port 10001. This port must already be reachable from Windows through the container's networking. Host networking usually exposes it directly. If it is unavailable, use the container's existing exposed port during a test window when no other endpoint occupies it.

```bash
docker exec -it -e ROS_DOMAIN_ID=54 TurboPi bash -lc 'source /opt/ros/humble/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash && ros2 run ros_tcp_endpoint default_server_endpoint --ros-args -p ROS_IP:=0.0.0.0 -p ROS_TCP_PORT:=10001'
```

On Windows, in PowerShell, confirm the TCP path:

```powershell
Test-NetConnection 192.168.149.1 -Port 10001
```

Open `TwinSight_dev_v1_unity` in Unity 6000.5.9f1. Choose **TwinSight → Play desktop arm controls** or open only `Assets/Scenes/ArmIntegration.unity` and press Play. In the **Game** view, set **Host** to `192.168.149.1`, **Port** to `10001`, and click **Connect**. No headset or chassis controller is needed. Sliders shown before connecting are a local preview with no effect on the robot or reported-state twin.

1. Check **Mock hardware · UNKNOWN**. Press **Confirm supported PARK**, then **Initialize arm**. Wait for **READY**.
2. Select **Enable desktop control**. The sliders load the last reported commanded pulses. Start with one small change and click **Apply pulses**. A mock all-channel example is 1600, 1400, 1600, 1600, 1400, 1400 µs. The mock configuration covers the full preliminary ranges.
3. Turn on **Show feedback**. Requested is the edited UI value. Accepted is the validated target. Commanded is the last PWM setpoint before quantization. Estimated is the controller or mock estimate. The twin follows only reported feedback. Neither accepted nor commanded proves physical arrival.
4. Press **Disable & hold** and confirm READY before re-enabling. Test communication loss with mock. The watchdog faults and holds if the command stream expires. Reconnecting needs a fresh enable. Ctrl+C in both mock terminals before changing to real.

## Why the old HOME failed and what migration does

The old launch combined example angle profiles with a desktop envelope limited to 1395–1500 µs on the shoulder. At 300 µs/rad, the old 0.1 rad shoulder HOME position produced 1530 µs. Elbow and other examples could also violate the one-sided ranges. Validation correctly rejected that combination.

Desktop mode now uses `desktop_pwm.json`. Its motion coordinates are **signed microseconds from the universal 1500 µs reference**, not radians or geometric joint angles. PARK, HOME and TEST each derive from zero displacement and have distinct lifecycle meanings. The existing rate limiter integrates pulse velocity and acceleration. Legacy internal field names such as `max_velocity_rad_s` carry µs/s only inside this adapter. The legacy joint-angle command subscription and populated `/arm/joint_states` are unavailable in desktop PWM mode. None of these pulse coordinates are exposed as measured joint angles.

`desktop.sh migrate` preserves the original `arm_calibration.yaml` and `arm_lifecycle.json` and saves copies in `~/twinsight-demo/desktop-config-backup.*`. It starts the separate desktop config with all verification flags false. It preserves narrower limits and lower rates from readable, verified legacy joints when their channels and cradle are compatible. If verified limits exclude the cradle or the wiring disagrees, it refuses to generate a desktop file. If legacy inputs cannot be read or interpreted, it reports that their limits need manual review. An existing desktop config is never overwritten. The active editable file is `~/twinsight-demo/config/desktop_pwm.json` on the Pi host and is copied into `/home/ubuntu/twinsight-demo/config/desktop_pwm.json` by the wrapper.

Deployment audits the old files and reports the exact incompatible profile. It preserves measured files and does not activate motion. The Mac deploy excludes AppleDouble `._*` files and disables resource-fork copying. Those files are platform metadata. A warning about a timestamp in the future instead points to clock skew and requires a separate check.

| CH | Joint / servo | Preliminary range (µs) |
|---:|---|---:|
| 0 | Base / DS3218 | 1000–2000 |
| 1 | Shoulder / DS3235 | 1000–1500 |
| 2 | Elbow / DS3218 | 1500–2000 |
| 3 | Wrist pitch / MG996R | 1500–2000 |
| 4 | Wrist roll / MG996R | 1000–2000 |
| 5 | Gripper / MG996R | 1000–1500 |

The reference is 1500 µs for every channel, including one-sided endpoints. The config may narrow these ranges while retaining the reference and at least one representable PWM count. The nominal oscillator and PWM divider quantize pulses; the driver clamps the resulting count inside the configured limits. A reported 1500 µs setpoint therefore need not produce an oscilloscope reading of exactly 1500 µs. Confirm actual values and direction on the installed PCA9685 at bus 1, address 0x40, 50 Hz nominal. Reported clockwise/counterclockwise depends on viewpoint and is separate from electronic pulse displacement and the editable Unity direction.

## Capture the visual cradle in Unity

1. Exit Play Mode. In the Project window open `Assets/RoboticArmCAD/ArmIntegrationTwin.prefab` in **Prefab Mode**. Select its root and find **Arm Twin Pulse View**. The shipped local rotations come from the original CAD assembly, including nonzero rotations. They are provisional until you compare them with the supported physical cradle.
2. In the prefab hierarchy, adjust the **local rotations** on the five nested rotary pivot objects and on the two independent jaw pivots. Compare against the supported arm with outputs inactive. Leave the fixed base, mesh children, original CAD asset and local pivot positions alone unless a measured mechanical correction justifies a change.
3. Select the root and click **Validate joint references**, then **Capture current pose as visual cradle**. Click **Preview / reset to visual cradle (1500 µs)** and verify the match. Use **Preview selected channel** to check direction against the physical viewpoint. The sliders in this Inspector are visual tools only.
4. Reset to the cradle after previewing movement and save the prefab in Prefab Mode. Captured references are serialized in the wrapper prefab. Capturing on a scene instance makes scene overrides instead. Use Prefab Mode to share the capture across scenes. No runtime status update changes the stored cradle.

Each visual pivot computes `cradleLocalRotation * Quaternion.AngleAxis(displacement, localAxis)`. Displacement uses each joint's configurable visual sign and degrees per µs, initially 0.09 degrees per µs. It is calculated from the stored cradle every update. Both gripper fingers are siblings under wrist roll. The gripper visual uses an opening fraction and leaves the housing rotation alone. The existing CAD manifest declares metres and the imported base plate is checked against 120 × 120 × 5 mm. Component dimensions establish approximate scale, not exact joint centers or link lengths.

## Supervised real commissioning and operation

Start real even before commissioning to inspect status and configuration without activating PWM. A structurally invalid file is rejected. A valid uncommissioned file starts in UNKNOWN with real motion inhibited. No options select mock implicitly.

1. Stop the isolated mock test. Stop any previous real controller or bench writer using its existing terminal or service. For a previous demo wrapper, use `bash ~/twinsight-demo/stop.sh --arm-only` after securing the arm. The included ROS node and bench tool share a PCA advisory lock in the container. Ensure external writers or other containers are stopped too.
2. Establish a mechanically supported, repeatable cradle. Verify all six channel assignments, polarity, common ground, voltage and supply current under representative loading, mechanical clearance, direction and safe limits. Use the existing [physical commissioning procedure](physical-commissioning.md) for isolated single-joint checks. Use a physical cutoff and gravity support for the shoulder and elbow. A read from the PCA9685 establishes communication only.
3. Edit with `nano ~/twinsight-demo/config/desktop_pwm.json`. For each channel enter verified narrower bounds where needed, and measured/approved `max_us_s` and `max_us_s2`. Keep 1500 µs in each interval. Compare with any existing verified legacy calibration and bench records. Set a joint's `verified` only after testing it. Set `physically_verified`, `hardware_commissioned` and `activation_validated` only after verifying the full assembled supported activation procedure, electrical supply and clearance. The shipped values of 50 µs/s and 100 µs/s² are provisional settings. No visual mapping authorizes them.
4. Rerun preflight. Start the real controller in a dedicated Pi terminal, then use or start a ROS-TCP Endpoint in another terminal on the same ROS domain.

```bash
bash ~/twinsight-demo/desktop.sh validate real
ROS_DOMAIN_ID=0 bash ~/twinsight-demo/desktop.sh start real
```

```bash
docker exec -it -e ROS_DOMAIN_ID=0 TurboPi bash -lc 'source /opt/ros/humble/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash && ros2 launch ros_tcp_endpoint endpoint.py'
```

The equivalent real launch inside the sourced container is:

```bash
ros2 launch arm_control arm.launch.py hardware:=real desktop_pwm:=true desktop_config_path:=/home/ubuntu/twinsight-demo/config/desktop_pwm.json i2c_bus:=1 i2c_address:=64 pwm_frequency_hz:=50.0
```

5. Connect Unity to port **10000** and verify **Physical hardware · UNKNOWN**. With the arm actually supported in the known cradle, check the support confirmation, click **Confirm supported PARK**, wait for PARKED, then click **Initialize arm**. The real driver initializes only after this explicit preflight. Even with HOME equal to PARK, initialization resets the board and writes all six outputs sequentially. Do not proceed until the actual safe activation procedure and power supply are verified. After READY, verify the physical hold and clearance before enabling.
6. Press **Enable desktop control**. Test one actuator at a time with a small approved change and **Apply pulses**. Verify the physical direction and feedback labels. Staging or dragging changes only a local requested value. An active desktop session streams the last applied target and renews the existing lease.
7. Use **Disable & hold** for a normal controlled stop. **Stop & hold** latches a software fault and holds the last PWM. It is not a hardware cutoff. Controller exit may leave the PCA outputs active. Secure the arm before removing power, and stop foreground launches with Ctrl+C. No real desktop return-to-cradle trajectory is exposed during this phase.

For a fault holding PWM, fix the cause and support the arm first. Only then explicitly request support confirmation in FAULT. **This operation releases PWM.** When the lifecycle permits a reset and outputs are inactive, use **Reset fault** in Unity. It returns to UNKNOWN and requires renewed cradle confirmation.

```bash
bash ~/twinsight-demo/ros.sh service call /arm/confirm_support std_srvs/srv/SetBool '{data: true}'
```

## Inspect ROS, networking and clocks

On the Pi host, default domain 0; prefix `ROS_DOMAIN_ID=54` for mock inspection:

```bash
bash ~/twinsight-demo/ros.sh node list
bash ~/twinsight-demo/ros.sh topic list -t
bash ~/twinsight-demo/ros.sh service list -t
bash ~/twinsight-demo/ros.sh topic echo /arm/lifecycle --once
bash ~/twinsight-demo/ros.sh topic echo /arm/fault --once
```

Unity sends staged targets to `/arm/pwm_commands` as JSON in `std_msgs/msg/String` through the existing TCP endpoint. The controller checks epoch, session owner, increasing UTC timestamps, command age and pulse limits. It updates the existing rate-limited hardware path. Unity reads `/arm/lifecycle`, also a periodic JSON String. Its desktop extension contains effective bounds, references, accepted targets, commanded/estimated pulses, configuration path and PCA probe diagnostics. Lifecycle setup uses `/arm/confirm_parked` (SetBool) and `/arm/initialize`, `/arm/stop`, `/arm/reset_fault` (Trigger). Disable-and-hold uses `/arm/enable` with false. The endpoint's existing Humble Trigger compatibility handling remains in use.

Compare UTC epoch times. Run the samples close together. For other machines, bracket the SSH call between two local timestamps to bound network/SSH delay. The source stamp must strictly follow the last boundary and be no later than Pi receipt, so even a small Windows clock lead can matter on a fast network.

| Where | Commands |
|---|---|
| Pi host | `date -u +%s.%N` and `timedatectl status` |
| Docker | `docker exec TurboPi date -u +%s.%N` |
| Windows PowerShell | `[DateTimeOffset]::UtcNow.ToUnixTimeMilliseconds()` and `w32tm /query /status` |
| MacBook | `date -u +%s` and `ssh pi@192.168.149.1 'date -u +%s.%N'` |

Use the authorized time synchronization mechanism for each system and repeat the checks. A wrong Pi clock also affects the container. The deployment and controller do not change system time.

## Troubleshooting and rollback

| Symptom | Check |
|---|---|
| SSH timeout | On Mac, `ssh -v -o ConnectTimeout=5 pi@192.168.149.1`. Verify robot network, address and power. |
| Container missing or stopped | `docker ps -a`. Start the existing container with `docker start TurboPi` if it is stopped. |
| PCA not detected | `bash ~/twinsight-demo/desktop.sh validate real`. Check device mapping, driver permissions, I2C wiring and logic power. Do not initialize to test communication. |
| ROS packages absent | `bash ~/twinsight-demo/ros.sh pkg prefix arm_control`. Rebuild via deploy and check workspace sourcing. |
| Invalid HOME or legacy path error | Run `desktop.sh migrate` and use `desktop_config_path` with native PWM mode. Preserve old angular files for the legacy mode. |
| Missing commissioning | Check the active config path and all three global flags plus six per-channel flags. Complete the physical procedure before marking any as verified. |
| ROS-TCP refused | `Test-NetConnection 192.168.149.1 -Port 10000`. Check the endpoint terminal, published port and ROS domain. |
| Timestamp rejection | Compare clocks above. Keep freshness and replay checks enabled. |
| UI connected but no state | Inspect `/arm/lifecycle` from the endpoint's domain. Check the control process, clock and new desktop mode. |
| Invalid ownership | Stop the prior session, verify READY and enable again. Do not run another real controller or raw bench writer. |
| Unexpected digital twin rotation | Check the correct prefab, captured cradle rotations, local axes, direction and jaw parentage. Choose no hardware action while adjusting. |
| Power instability | Stop, physically support the arm and use the approved cutoff if needed. Measure voltage/current and check supply, grounding, wiring and connectors before resuming. |

To return to the manual or VR path, safely stop the desktop process and use the original launch without `desktop_pwm:=true`. The old config stays in place. The controller and UI report commanded or estimated state and have no encoders or verified geometric map. FK, IK and VR are outside this desktop phase. No automatic commissioning, physical movement test or return to cradle is included.

## Software verification

The local regression run passed 61 arm tests and 5 base guard tests. The tests exercise limit and profile validation, the real commissioning gate with a fake driver factory, read-only PCA probing, six-channel mock motion, ownership and expiry, and migration backups. Every demo shell script passed syntax checking. Unity's **Validate desktop arm integration** passed inside the Editor. It checks the imported scale, fixed base and downstream hierarchy, independent jaws, nonzero cradle rotations, no rotation drift and synthetic ROS status through the desktop receiver. Disconnected Play Mode showed all six sliders and local staging without moving the twin. Live ROS-TCP, Pi deployment, visual commissioning persistence on a user-captured pose and physical movement were not run in this verification.
