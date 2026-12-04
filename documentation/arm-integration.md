# Desktop arm integration and cradle commissioning

## Individual joint travel calibration

The deployed `~/twinsight-demo/config/desktop_pwm.json` remains the baseline commissioning record. Do not edit its existing `joints` or commissioning flags to extend a range. The VR scene's experimental maxima apply only to local simulation.

1. Immobilize the chassis, secure the arm mechanically and keep the physical cutoff accessible. Identify the exact installed servo and revision on the selected channel. Review its supported electrical pulse interval at the operating frequency and verify the installed servo on the bench with the linkage unloaded or removed if the data is ambiguous. Verify commanded pulses on the PWM output before probing mechanical travel. Trials must stay within the installed servo's reviewed electrical interval and the controller's 500–3000 µs envelope. The controller ceiling is not a servo rating. [DS3218 datasheet](https://www.dsservo.com/d_file/DS3218%20datasheet.pdf#page=2) · [DS3235 datasheet](https://cdck-file-uploads-europe1.s3.dualstack.eu-west-1.amazonaws.com/arduino/original/4X/f/f/7/ff7a62a26e71d3595701bf2665039453c4371063.pdf#page=1) · [TowerPro MG996R](https://towerpro.com.tw/product/mg996r/)
2. On the Pi, back up the commissioned file, then open it for editing.

   ```bash
   cp -p ~/twinsight-demo/config/desktop_pwm.json ~/twinsight-demo/desktop_pwm.before-travel.json
   nano ~/twinsight-demo/config/desktop_pwm.json
   ```

   Add a top-level `"joint_electrical"` object. Give the channel number as a string key. Its value contains numeric `minimum_us` and `maximum_us` from the verified interval, `source` as a nonempty string identifying the exact model/revision and evidence, and `verified: true` entered only after that review. A narrower review can restrict existing travel. CH5 can use a review starting at its closed 1500 µs position for a supervised opening trial. Omit channels whose electrical limits have not been verified. Validate first and use the arm-only launch for calibration.

   ```bash
   bash ~/twinsight-demo/desktop.sh validate real
   bash ~/twinsight-demo/desktop.sh stop
   bash ~/twinsight-demo/desktop.sh run real
   ```

   If the controller was launched with `run-mobile`, use `bash ~/twinsight-demo/desktop.sh stop-mobile` in place of `stop` to stop that launch.

3. Open `TwinSight_dev_v1_unity/Assets/Scenes/ArmIntegration.unity` on Windows, press Play, connect to `192.168.149.1:10000` and enable the arm using the supported cradle workflow. Use the PWM sliders to settle the other five axes in a supported position with clearance for the selected joint.
4. Expand **Individual joint calibration**, select the reviewed channel, confirm support, clearance and cutoff, then choose **Start individual joint calibration**. Use **−5 µs** or **+5 µs** followed by a pause to inspect the mechanism. Each button changes only the selected joint, at up to 10 µs/s and its existing acceleration limit. Stop short of interference, binding, a hard stop or loss of stable holding. Leave margin between the usable endpoint and any obstruction. Choose **Capture tested minimum** and **Capture tested maximum** at the settled values. Choose **Save tested limits** while holding within the new range. The range must include 1500 µs. Saving issues no movement.
5. **Stop & hold** interrupts a trial. If Unity disconnects, reconnect and explicitly enable from the valid retained pose before continuing. To discard a trial, step back inside its previous allowed range and select **Cancel inside previous limits**. If the current position becomes unknown, follow [supported fault recovery](arm-vr-teleoperation.md#recover-an-arm-fault) instead of commanding a return.
6. Saved limits apply immediately to desktop, VR, hardware validation, Cartesian bounds and path/pose validation. The digital twin and FK follow the commanded feedback using the existing angular mapping. Recheck any taught path and return waypoints after a travel change. Review a faster VR profile again if the changed joint uses faster rates. The baseline commissioning for the other five joints remains in effect.

The controller keeps the reviewed mechanical results in the container across normal stops and deployments. Save an external backup before replacing the container. Keep that backup outside `~/twinsight-demo/config` so deployment will not copy it over the live record.

```bash
docker cp TurboPi:/home/ubuntu/twinsight-demo/config/joint_ranges.json ~/twinsight-joint-ranges.backup.json
```

### Load endpoints that have already been verified

In the Pi's `~/twinsight-demo/config/desktop_pwm.json`, keep the commissioned `joints` and commissioning fields intact. Under the selected channel in `joint_electrical`, add a `travel` object containing the measured mechanical `minimum_us`, `maximum_us`, and `verified: true`. For CH5 the mechanical minimum must be 1500, and the maximum is the verified open cradle. The five rotary cradle settings remain 1500. This optional record takes precedence over that channel's stored interactive result. Remove the `travel` object if you want to run an interactive trial on that channel again.

Run `bash ~/twinsight-demo/desktop.sh configure-prototype` to back up the config, load both sources of verified endpoints, and print the effective ranges and cradle values. This flags requested endpoints outside the verified range and reports skipped overlays. The loader rejects imported mechanical endpoints outside the evidence-backed electrical interval. After supporting the arm, restart the owning demo launch to apply file changes. An interactive save applies immediately and keeps the current commanded pose.

### CH5 open endpoint and cradle

1. On the Pi, use the backup, edit and validation commands above. Add only channel `"5"` to the top-level `joint_electrical` object if the exact installed gripper servo is verified for the proposed electrical envelope at 50 Hz. For a unit verified over the entire requested envelope, use `minimum_us` of **1500** and `maximum_us` of **2500**, plus a real `source` and `verified` set to `true`. Use a lower maximum when the evidence supports a narrower interval. TowerPro lists MG996R speed and deadband but does not give a supported pulse-width interval on its product page. Identify your actual servo and verify its electrical envelope before authorizing the trial. [TowerPro MG996R](https://towerpro.com.tw/product/mg996r/)
2. Start the arm-only REAL controller. Secure the mechanism, unload the gripper, leave clearance through the full opening arc, and keep hands clear with the cutoff accessible. In `Assets/Scenes/ArmIntegration.unity`, enable using the existing supported pose. Use the desktop slider to hold CH5 at **1500 µs** and verify the jaws are closed without binding. Start **Individual joint calibration** for CH5 and **Capture tested minimum**.
3. Step CH5 toward open. Observe clearance, supply stability, and whether the jaws approach a stop. Choose **Capture tested maximum** at the usable open position with margin. While holding that pulse, choose **Save tested open as cradle**. It becomes the new CH5 reference and upper limit. If the safe endpoint is below 2500 µs, save that lower endpoint. The other five cradle references stay at 1500 µs.
4. In desktop and VR, confirm CH5 feedback reports the new reference. Review intermediate waypoints and reteach any saved poses that were invalidated. Reteach **CRADLE** once the controller reaches the new cradle. The estimated CAD jaw opening uses the closed and open pulse endpoints. The TCP and five-axis FK/IK geometry stay the same. For future physical initialization, support the arm with the actual jaws at the new open reference. Return to Cradle now opens the gripper, so unload it and confirm clearance before issuing the return.

## Quick start

On the MacBook, use the TwinSight checkout containing the reviewed changes.

```bash
git switch feature/arm-vr-teleoperation
bash scripts/demo/deploy.sh
ssh pi@192.168.149.1
```

On the Pi host, stop any previous arm launch under its owner. Use the existing Docker container.

```bash
bash ~/twinsight-demo/desktop.sh migrate
bash ~/twinsight-demo/desktop.sh validate mock
bash ~/twinsight-demo/desktop.sh run mock
```

`run` starts only the desktop arm and ROS-TCP Endpoint in domain 0 on port 10000. It reuses a matching endpoint already running in the container. Do not run this mock command alongside a real domain-0 arm controller. To use a separate test domain and port, use the explicit foreground launches below instead.

```bash
ROS_DOMAIN_ID=54 bash ~/twinsight-demo/desktop.sh start mock
docker exec -it -e ROS_DOMAIN_ID=54 TurboPi bash -lc 'source /opt/ros/humble/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash && ros2 run ros_tcp_endpoint default_server_endpoint --ros-args -p ROS_IP:=0.0.0.0 -p ROS_TCP_PORT:=10001'
```

Run those two foreground commands in separate terminals. Stop them with Ctrl+C. For managed startup use `bash ~/twinsight-demo/desktop.sh stop`.

On Windows, open `TwinSight_dev_v1_unity` in Unity 6000.5.9f1. Choose **TwinSight → Play desktop arm controls** or open only `Assets/Scenes/ArmIntegration.unity` and press Play. In the **Game** view, set **Host** to `192.168.149.1`, **Port** to `10000` (or `10001` for the separate mock endpoint), then click **Connect**.

1. Check **ROS online · MOCK · Arm disabled** and select **Enable arm**. Unity requests a supported mock startup, waits for READY, and acquires control. No physical hardware is used.
2. Stage one slider change and click **Apply pulses**. A mock all-channel example is 1600, 1400, 1600, 1600, 1400, 1400 µs. Requested changes are local until Apply. The CAD view follows controller feedback.
3. Wait for movement to settle, then select **Return to Cradle**. Watch the twin follow commanded feedback. **Reset sliders** copies the most recent commanded pulses into the controls without sending motion. **Disable & hold** ends control and holds PWM. **Stop & hold** latches a fault and holds PWM.
4. Connect before initialization and check that the slider position is unknown. After moving away from the cradle, disconnect while the arm is enabled and reconnect. The desktop watchdog holds the last valid commanded position. Sliders and the twin use that feedback, and explicit **Enable arm** restores control at the held pose.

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

1. Stop the mock demo and any existing real arm process or bench writer. The Pi host command `bash ~/twinsight-demo/desktop.sh stop` stops only demo-owned processes after asking the arm to stop and hold. Use the owning terminal for an older foreground launch.
2. Once per hardware configuration, check the six channel assignments, supply and shared ground, wiring and current under representative load, physical cutoff, supported 1500 µs cradle, safe assembled activation, and the permitted range of each joint. Reuse recorded manual evidence for what was actually tested. If needed, test one joint at a time with the arm supported and the other actuators isolated under the existing [commissioning procedure](physical-commissioning.md). Narrow `min_us` and `max_us` in `~/twinsight-demo/config/desktop_pwm.json` to the verified ranges. The velocity and acceleration caps stay at 50 µs/s and 100 µs/s². Record the completed checks with the interactive command below. It sends no hardware commands and preserves a backup. Changes to the config invalidate the saved verification on restart. Recommission if the physical assembly or power arrangement changes.
3. Validate and start the managed real deployment. It starts in UNKNOWN and only probes PCA communication. That probe does not establish servo power or clearance.

```bash
bash ~/twinsight-demo/desktop.sh commission
bash ~/twinsight-demo/desktop.sh validate real
bash ~/twinsight-demo/desktop.sh run real
```

4. In Unity connect to `192.168.149.1:10000` and check **ROS online · REAL · Arm disabled**. Physically confirm the arm is supported in its verified cradle and the cutoff is accessible. Tick the support box and click **Enable arm**. Wait for **Arm enabled**. The controller still validates the configuration and, on the first initialization, explicitly resets and initializes PCA9685 outputs. Keep the arm supported throughout. Test each actuator with a small approved change and **Apply pulses**.
5. Press **Disable & hold** for normal pauses. **Stop & hold** latches a fault, and is not a physical cutoff. There is no automatic move to PARK or release of torque. Secure the arm before removing power. Stop demo-owned services on the Pi:

```bash
bash ~/twinsight-demo/desktop.sh stop
```

For a fault holding PWM, fix the cause and support the arm first. Only then explicitly request support confirmation in FAULT. **This operation releases PWM.** When the lifecycle permits a reset and outputs are inactive, use **Reset fault** in Unity. It returns to UNKNOWN and requires renewed cradle confirmation.

```bash
bash ~/twinsight-demo/ros.sh service call /arm/confirm_support std_srvs/srv/SetBool '{data: true}'
```

## Return to Cradle

**Reset sliders** copies the last commanded pulses into the local controls. **Return to Cradle** requires a connected, enabled desktop session and a settled, valid commanded pose. The destination comes from the controller's PARK reference. In REAL mode, check clearance along the complete approach from the current physical pose and tick the confirmation before each return.

The default return is direct, with a peak speed cap of 20 µs/s. If the approach needs waypoints or a different speed, add a `return_path` object to `~/twinsight-demo/config/desktop_pwm.json`. Each optional waypoint is a complete CH0–5 vector in microseconds. Existing `start_us` values are ignored and may be removed. Only changes to the configured speed or waypoints require a controller restart.

```json
"return_path": {
  "speed_us_s": 20,
  "waypoints_us": []
}
```

The controller uses its existing smooth trajectory generator and stops at each waypoint before starting the next leg. Each joint uses the lower of the configured return speed and its commissioned velocity, with its commissioned acceleration limit. It publishes commanded progress and retains the existing session and watchdog checks. Pulse limits cannot establish mechanical clearance. Use separate waypoints when joint order matters. Invalid return settings inhibit Return to Cradle while leaving manual sliders available. Return options do not change prior commissioning.

The twin follows commanded feedback throughout the move and the sliders sync to the final commanded values at completion. **Cradle Target Reached** refers to the controller setpoint. The servos provide no measured joint feedback. **Stop & hold**, **Disable & hold**, and the communication watchdog can interrupt a return. The arm holds PWM on interruption and completion.

## Inspect ROS, networking and clocks

On the Pi host, default domain 0; prefix `ROS_DOMAIN_ID=54` for mock inspection:

```bash
bash ~/twinsight-demo/ros.sh node list
bash ~/twinsight-demo/ros.sh topic list -t
bash ~/twinsight-demo/ros.sh service list -t
bash ~/twinsight-demo/ros.sh topic echo /arm/lifecycle --once
bash ~/twinsight-demo/ros.sh topic echo /arm/fault --once
```

Desktop protocol 2 sends session handshake, activation, commands and authorized heartbeats through `/arm/pwm_commands` (JSON in `std_msgs/msg/String`). `/arm/desktop_authorization` supplies one-use grants bound to the current connection session and controller epoch. The Pi expires grants on its own monotonic clock within 200 ms or half the configured command watchdog, whichever is shorter. The Pi checks every command's increasing sequence, epoch, owner, grant and bounds. A connection or grant never activates the arm by itself. The existing streaming limiter retains the last applied target while authorized heartbeats renew its watchdog. `/arm/enable` false and `/arm/stop` retain their hold/stop roles. The old UTC-based arm heartbeat and angle commands remain available in legacy mode.

The original Unity code compared the Pi's status timestamp against Windows UTC and dropped status at 600 ms apparent age. The reported 1800 ms could include clock offset and delivery delay. The desktop panel now uses only Unity's monotonic receive time for fresh ordered status in the current session. Neither desktop commands nor status freshness requires synchronized wall clocks, even after a wall-clock jump. ROS UTC timestamps remain available for diagnostics. Late or replayed commands are rejected after a grant is used, expires or its session is replaced. An already in-flight command can still arrive inside its short live grant window. The watchdog holds if renewals stop.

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
| Expired grant or session mismatch | Check Unity frame rate, TCP delay, endpoint logs and the controller protocol version. Reconnect and explicitly re-enable after recovery. |
| UI connected but no state | Inspect `/arm/lifecycle` from the endpoint's domain. Check status order, schema, lifecycle publish rate and receive gaps. |
| Invalid ownership | Stop the prior session, verify READY and enable again. Do not run another real controller or raw bench writer. |
| Unexpected digital twin rotation | Check the correct prefab, captured cradle rotations, local axes, direction and jaw parentage. Choose no hardware action while adjusting. |
| Power instability | Stop, physically support the arm and use the approved cutoff if needed. Measure voltage/current and check supply, grounding, wiring and connectors before resuming. |

To return to the manual or VR path, safely stop the desktop process and use the original launch without `desktop_pwm:=true`. The old config stays in place. The controller and UI report commanded or estimated state and have no encoders or verified geometric map. FK, IK and VR are outside this desktop phase. No automatic commissioning, physical movement test or return to cradle is included.

## Software verification

The local regression run passed 72 arm tests and 5 base guard tests. This includes mock cradle returns from multiple poses, waypoint progression, controller completion, motion limits, stop and watchdog holding, reconnecting at a retained setpoint, and command authorization. The Unity runtime and Editor code compiled. Batch Unity exited during startup before running the scene validation. Use **TwinSight → Validate desktop arm integration** for the Editor’s CAD and synthetic feedback checks. Live ROS-TCP and physical clearance still need on-device testing.
