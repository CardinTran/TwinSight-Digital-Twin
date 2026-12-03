# TwinSight physical demonstration

## Arm-only VR demo

`MinimalTeleop.unity` now defaults to ARM only. Immobilize the chassis and make sure other drive controls are disabled before enabling the arm. The Unity client uses arm status and services independently of the wheel stack.

**Already deployed and running.** If the Pi has the arm lifecycle status fields and the previous Humble endpoint repair, the Unity update alone is enough. If the arm is already READY, go straight to Unity. Otherwise, with Unity out of Play Mode, run the existing `bash ~/twinsight-demo/ready.sh` on the Pi when the base stop service is available. This still requires the verified supported PARK and commissioned calibration. Use the standalone commands below if the wheel stack is absent.

**Standalone Pi startup or an older endpoint.** Exit Unity Play Mode. For a running full demo, first use its existing `bash ~/twinsight-demo/stop.sh` on the Pi after supporting the arm. From the updated MacBook checkout, run `bash scripts/demo/deploy.sh`. On the Pi host:

```bash
bash ~/twinsight-demo/start.sh --arm-only
bash ~/twinsight-demo/ready.sh --arm-only
bash ~/twinsight-demo/ros.sh topic echo /arm/lifecycle --once
```

The standalone option starts only the arm and endpoint and leaves any factory services under their current owner. If the endpoint is external or reused, restart it through its owning service to load the previous Humble Trigger fix. No new Pi arm firmware, ROS topics or services are required. If calibration is unverified, follow section B first. Confirm physical arrival after `ready.sh` reports READY.

**Unity Inspector, before Play.** Open only `TwinSight_dev_v1_unity/Assets/Scenes/MinimalTeleop.unity`. On **Minimal teleoperation → Minimal Teleop**, set **Arm Only** on, **Explicit Mock** off, and **Hand Scale** to **0.1**. Set **Chassis Immobilized** only after physically immobilizing the chassis. Set **Physical Geometry Confirmed** only after verifying the actual CAD-to-joint mapping. Set **Show Fallback Arm** off for Link passthrough or on for the opaque, lit CAD view. For the opaque view, use an observer with direct sight of the arm and access to the physical cutoff. The CAD view follows the local IK model and has no live physical image or measured pose. The ROS Connection stays at `192.168.149.1:10000`.

For passthrough, use the Meta OpenXR runtime and enable **Developer Runtime Features** and **Passthrough over Meta Quest Link** in the Link PC app, then restart Unity. The scene uses a transparent camera, AR Camera Manager and the already enabled Standalone Meta passthrough feature. Check the image inside the headset. [Meta Quest Link passthrough setup](https://developers.meta.com/vr/documentation/unity/unity-passthrough-use-over-link/)

**Test without load.** Press Play with the Game view focused. Check that the HUD shows ROS-TCP connected, all tracked devices, arm READY, valid calibration and confirmed geometry. Release both grips, then press **X**. Expect a successful SetBool reply and a fresh TELEOPERATION status. The HUD reports the actual local arm transmit rate with a target of 20 Hz. Hold **right grip** without moving first and verify the arm stays in place. Move the hand slightly, then deliberately move the right trigger to test gradual gripper travel. Release grip to hold, then press **B or Y** and verify that command publishing stops and the arm holds. Test tracking and link loss with the arm supported at rest before testing them in motion. After recovery, a fresh X press is required.

The existing calibrated angle, velocity and acceleration limits apply. The demo also bounds the Cartesian target to 4 cm and 20° from the enable pose. Those bounds limit travel and still require actual clearance around the mechanism.

```bash
bash ~/twinsight-demo/ros.sh topic echo /arm/joint_commands --once
bash ~/twinsight-demo/ros.sh topic echo /arm/lifecycle --once
docker exec TurboPi tail -n 50 /home/ubuntu/twinsight-demo/arm.log
```

An immediate stop used to be possible because the Unity active-arm check also required fresh `/base/status`. That condition and the base stop-acknowledgement gate are excluded in arm-only mode. If X still fails, use the HUD for the stop reason and check the arm log for a rejected stamp or watchdog expiry. Keep Windows and Pi UTC synchronized. The Pi still rejects commands stamped before the latest lifecycle boundary, in the future, or beyond its command timeout. The Connector uses ROS2 CDR, non-latched queues of one and clears its send queue on connection loss. X and normal B/Y disable use SetBool. The earlier endpoint repair is still needed for the Trigger stop path during an interrupted enable or lifecycle operation.

For shutdown after a standalone start, use `bash ~/twinsight-demo/stop.sh --arm-only` and follow section G for supported power removal. For a full demo start, use the original `bash ~/twinsight-demo/stop.sh`.

## A. Quick start

**MacBook, repository root (requires SSH, scp, tar; Pi needs no internet):**

1. `bash scripts/demo/deploy.sh`
2. `ssh pi@192.168.149.1`

**Pi host, after battery restoration and electrical inspection:**

3. `bash ~/twinsight-demo/check.sh`
4. `bash ~/twinsight-demo/start.sh`
5. `bash ~/twinsight-demo/calibrate.sh`
6. `bash ~/twinsight-demo/ready.sh`
7. `bash ~/twinsight-demo/status.sh`

**Windows, optional wheel demo:** Open `TwinSight_dev_v1_unity` in Unity **6000.5.9f1**. Open **only** `Assets/Scenes/MinimalTeleop.unity`, turn **Arm Only** off, connect Quest Link and press Play. Release both grips, press **X** to enable DRIVE, then hold **left grip** and move a stick. A switches mode. Each switch requires grips released and a fresh X press. B or Y stops motion.

**Current physical arm blocker:** this checkout contains no verified servo measurements or commissioned cradle. `check.sh`, `calibrate.sh`, and `ready.sh` deliberately report this and return nonzero. This is not resolved by setting flags without measuring. A failed arm check does **not** prevent explicitly running `start.sh` for independent DRIVE use. No automatic mock fallback exists. Wheel direction, motor watchdog and electrical checks still require physical verification.

`start.sh` never confirms PARK, opens the PCA driver, enables PWM or enables driving. `ready.sh` explicitly enables supported servo holding and completes HOME; VR teleoperation remains disabled until X. The existing lifecycle activates six channels sequentially after commissioning; this is **not** atomic output enable.

The currently open original workspace has unsaved operator changes. Preserve those separately before closing it. Do not press Play with both original and minimal scenes loaded.

## B. First physical calibration

### Assembled arm over SSH

Run `bash ~/twinsight-demo/manual.sh` on the Pi in an interactive terminal. Stop the existing arm controller through its owning launch or `bash ~/twinsight-demo/stop.sh --arm-only` if the demo owns it. Stop legacy PCA/I²C utilities and other writers on the Pi and in other containers. The manual utility checks visible processes and open adapter descriptors inside TurboPi. TwinSight's real writer, bench utility and manual session share an exclusive adapter lock inside that container. Keep the board dedicated to the arm throughout commissioning.

1. With servo power off, immobilize the chassis and support the entire arm in its physical cradle. Verify the power supply, polarity, ground, wiring, fusing and physical cutoff before restoring servo power. Compare the physical pose to each displayed activation target. The first activation clears prior board outputs, including PWM retained by earlier sessions. Secure every joint before proceeding.
2. Use **Tab** to select a channel and **X** to activate it with `SUPPORTED`. Jog the active joints progressively. The sixth channel requires the staged activation and six-servo load to be validated before entering `SIX VERIFIED`. Use external measurements to verify the supply under load. The Pi/PCA does not measure servo voltage, current or position.
3. **A/D** jog base, **W/S** shoulder, **Q/E** elbow, **R/F** wrist pitch, **Z/C** wrist rotation and **T/G** gripper. The first key reduces commanded pulse and the second increases it. **K** reverses the selected pair. **1/2/3** choose 5/10/20 µs per update at up to 10 Hz. SSH key repeat supplies expiring requests. The initial repeat delay can produce a pause after the first step. True simultaneous key state is unavailable over SSH. **Space** clears jog and return requests and waits for repeats to go quiet.
4. For each joint, jog to a confirmed reference and press **I**. At each validated endpoint, press **L** for lower pulse or **M** for higher pulse, then **J** to enter the measured angle in degrees in the Unity joint frame at that pulse. **O** records whether increasing pulse increases or decreases the model angle. **V** records measured or physically validated velocity and acceleration limits in rad/s and rad/s². Uncommissioned channels default to 1000–2000 µs with activation at 1500 µs. Validate clearance before jogging toward either endpoint. Use **N** and type `CLEARANCE` to save an individually validated window within those bounds. Verified limits can narrow the allowed range, and verified PARK determines the activation target when available. Pulse values are nominal requests using the existing oscillator estimate.
5. With all six channels holding in the observed load-bearing cradle, press **P** and type `CRADLE`. The candidate PARK and measurements persist. For optional return-path teaching, press **B** at that PARK and type `TEACH`. Jog away in Precision, one joint at a time. At the departure pose, press **Y** and type `REVERSE CLEAR` only after validating clearance and cradle entry for the recorded path in reverse. Repeated **H** replays those steps from the matching command vector. Stop H or press Space to hold. The taught path belongs to the current session and ordinary jogs invalidate an approved path.
6. At the physically observed supported PARK, press **U** to review the recorded data and fitted conversion. Use ↑/↓ or Page Up/Page Down to scroll. Verify the fit against physical motion and the Unity frame. Type `COMMISSIONED` only after validating the geometry, limits, directions, assembled activation and supply. The utility stages the existing YAML/JSON schemas, with PARK, HOME and TEST at the same cradle. **Esc** exits with PWM retained. **!** offers a separate `RELEASE SUPPORTED` confirmation to turn off PWM and exit after mechanically securing the arm. Software hold and retained PWM require an accessible physical cutoff.
7. On exit, the wrapper publishes the pair to `~/twinsight-demo/config`, backs up the previous files under `config/backups`, and mirrors the candidate journal. After a disconnect, the next manual or config-aware demo invocation recovers the saved files from the same container. After staging a commissioned pair, motion stays inhibited until exit. The container must be kept until pending writes have synced to the host. Run `bash ~/twinsight-demo/calibrate.sh` to validate the saved pair, then follow the ARM-only startup in section A.

### Manual deployment fallback

Use the normal Mac deployment command `bash scripts/demo/deploy.sh` from the repository. If it is unavailable, run these commands from the Mac checkout:

```bash
pi=pi@192.168.149.1
ssh "$pi" 'mkdir -p ~/twinsight-demo/examples ~/twinsight-demo/fallback'
scp scripts/demo/*.sh scripts/demo/inside.py scripts/demo/manual-config.py "$pi:twinsight-demo/"
scp scripts/demo/examples/arm_{calibration.yaml,lifecycle.json} "$pi:twinsight-demo/examples/"
scp turbopi_ros2/ros2_ws/src/arm_control/arm_control/{manual,manual_calibration,pca9685_driver}.py "$pi:twinsight-demo/fallback/"
ssh -t "$pi"
```

On the Pi, with the existing arm controller stopped, copy the modules into the existing workspace package and rebuild it:

```bash
(
  set -e
  for module in manual manual_calibration pca9685_driver; do
    docker cp "$HOME/twinsight-demo/fallback/$module.py" "TurboPi:/home/ubuntu/ros2_ws/src/arm_control/arm_control/$module.py"
  done
  docker exec TurboPi bash -c 'set -e; source /opt/ros/humble/setup.bash; cd /home/ubuntu/ros2_ws; colcon build --packages-select arm_control --symlink-install'
  bash ~/twinsight-demo/manual.sh
)
```

To invoke the Python entry point directly with the same configuration and recovery handling, run this in the Pi SSH terminal:

```bash
(
  source "$HOME/twinsight-demo/common.sh"
  prepare_host_config
  for name in arm_calibration.yaml arm_lifecycle.json; do
    copy_config "$name" "$MANUAL_DIR"
  done
  if [[ -f "$DEMO_DIR/config/manual-candidates.json" ]] &&
     ! docker exec "$CONTAINER" test -e "$MANUAL_DIR/manual-candidates.json"; then
    copy_config manual-candidates.json "$MANUAL_DIR"
  fi
  status=0
  docker exec -it "$CONTAINER" bash -c '
    set -e
    source /opt/ros/humble/setup.bash
    source "$1/install/setup.bash"
    exec python3 -m arm_control.manual --config-dir "$2"
  ' demo "$WORKSPACE" "$MANUAL_DIR" || status=$?
  sync_manual
  exit "$status"
)
```

### Unloaded bench procedure

1. Support the entire unloaded arm, especially shoulder/elbow, immobilize the chassis, and provide a physical actuator cutoff. Check voltage **at servo terminals**, polarity, common ground, regulation, wiring/fusing and measured available current against the actual six servo variants. The 2-cell battery/RasAdapter is not proof of a suitable servo supply. Stop on Pi reset, sag, heating or unexpected movement; fix the electrical cause.
2. `bash ~/twinsight-demo/stop.sh`
3. `bash ~/twinsight-demo/calibrate.sh`
4. The wrapper prints channel mapping, configured PARK and missing declarations. All shipped pulses, offsets, limits and profiles are **examples**, not calibration. No old per-joint ROS reference route can bypass lifecycle preflight.
5. Test **one unloaded/disconnected-from-load servo** at a time. Disconnect the other five servo leads and keep the mechanism mechanically supported. Obtain approved electrical pulse bounds from actual specifications/measurements. The bench wrapper uses the existing PCA driver, resets all outputs, energizes only the chosen channel, then disables that channel on Enter/Ctrl-C. Never run it concurrently with the arm ROS node or another PCA writer. Avoid hard stops.

   Enter measured values when prompted, then invoke the test (Pi host, one line):

   `read -r -p 'Joint name: ' joint; read -r -p 'Approved pulse us: ' pulse; read -r -p 'Approved min us: ' low; read -r -p 'Approved max us: ' high; bash ~/twinsight-demo/calibrate.sh --joint "$joint" --pulse-us "$pulse" --min-us "$low" --max-us "$high"`

6. Record measured pulse/angle pairs, sign and conservative safe range for each servo. Edit persistent host files:

   `nano ~/twinsight-demo/config/arm_calibration.yaml`

   Existing exact schema: `name`, `channel`, `servo_model`, `min_pulse_us`, `max_pulse_us`, `reference_pulse_us`, `pulse_us_per_rad`, `zero_offset_rad`, `inverted`, `min_angle_rad`, `max_angle_rad`, `home_rad`, `max_velocity_rad_s`, `verified`. Angles are radians. Scale is positive; `inverted` supplies direction. Preserve previously measured values. Mark `verified: true` only for joints actually measured and verified. Loader rejects duplicate channels/names, missing joints, invalid pulse/radian limits and invalid home.

7. Fabricate/choose a real compact, repeatable load-bearing cradle with cable clearance and margin from hard limits. Measure its six angles against the calibrated CAD joint frames. Edit:

   `nano ~/twinsight-demo/config/arm_lifecycle.json`

   Keep existing schema/model/order. Set measured `profiles.PARK`, `profiles.HOME`, `profiles.TEST` and approved velocity/acceleration limits. For today's supported startup, use **HOME equal to the measured PARK** where mechanically appropriate, eliminating startup travel. The shipped all-zero PARK is unverified and does not describe a physical cradle. Validate the assembled supported activation procedure, voltage/current behavior and gravity-sensitive holding before setting `simulation_only: false`, `physically_verified: true`, `hardware_commissioned: true`, `activation_validated: true`. These are operator commissioning records, not automatic sensor results. No per-joint gravity field exists in the strict calibration schema; lifecycle holds **all** last validated PWM on stop/fault and requires support before release.

8. `bash ~/twinsight-demo/calibrate.sh` validates saved configuration without moving anything. Then `bash ~/twinsight-demo/start.sh`, physically place the unpowered arm in PARK, and `bash ~/twinsight-demo/ready.sh`. Type `SUPPORTED` only when the cradle actually bears the arm and angles match. Initialization is `confirm_parked` → `initialize` → asynchronous HOME → READY. The wrapper supplies a bounded heartbeat during initialization. Visually confirm arrival; estimated joint states cannot prove physical arrival. It intentionally leaves teleoperation disabled in READY, avoiding a command-watchdog fault before Unity connects.
9. Verify actual CAD pivots, joint directions, tool point and robot/controller mounting mapping. In the minimal scene's **Minimal teleoperation** component set **Physical Geometry Confirmed** only after these checks. The server's measured angle/velocity/acceleration limits are copied into the existing IK model on fresh status; no odometry or physical arm tracker is needed. Geometric errors are not fixed by calibration flags.

Host configuration survives deployment and container restart. Config-aware ROS wrappers copy it into `/home/ubuntu/twinsight-demo/config`. If files changed while the demo arm was UNKNOWN, `ready.sh` reloads its owned arm process safely. It refuses to reload a holding or uncertain pose. Secure the arm before editing or reloading configuration.

## C. Normal startup after calibration

With the same mechanical assembly, physically place the **unpowered** arm into the supported PARK cradle, then restore power. On the Pi host:

1. `bash ~/twinsight-demo/check.sh`
2. `bash ~/twinsight-demo/start.sh`
3. `bash ~/twinsight-demo/ready.sh`
4. `bash ~/twinsight-demo/status.sh`

Skip `calibrate.sh` when valid saved calibration still matches the assembly. Do not redeploy for every startup. `ready.sh` asks for physical confirmation every time; PCA PWM servos provide no absolute startup feedback. Already READY is not another supported startup: inspect status instead of rerunning initialization.

## D. Unity / Quest Link

Scene: `TwinSight_dev_v1_unity/Assets/Scenes/MinimalTeleop.unity`. Original scenes remain intact. The scene reuses the existing tracked XR rig, `QuestControllerInput`, `ArmPreviewIK`, CAD prefab and ROS message construction. The CAD hierarchy is hidden and used only for kinematics; no digital-twin synchronization, video, environment, IMU or odometry is required. Open this scene **alone** before Play.

Windows PC VR, not Android: XR Plug-in Management → Windows/Mac/Linux → **OpenXR**, initialize XR on startup. OpenXR → Standalone → **Oculus Touch Controller Profile**, Meta Quest feature group and **Meta Quest: Camera (Passthrough)**. The checkout already has the Standalone loader and passthrough feature enabled. Use the Meta Horizon Link app's active OpenXR runtime, connect USB Link and wear the headset. Keep Unity's Game view focused; focus/tracking loss inhibits motion.

ROS Connection object: `192.168.149.1:10000`, connect on startup; no TF listening. Windows and Pi clocks must agree within about 50 ms for the existing fresh-stamped command checks. Domain defaults to **0**; use the same `ROS_DOMAIN_ID` for every Pi invocation if changing it. Endpoint and control nodes run in the same container/domain. No DDS connection to Windows is required.

| Input | Function |
|---|---|
| X (left primary) | Explicit enable, both grips released |
| A (right primary) | DRIVE ↔ ARM; stops current mode, requires fresh enable |
| B (right secondary), Y (left secondary) | Software stop motion; preserve safe arm holding |
| Left grip + left stick | DRIVE forward/reverse/strafe |
| Left grip + right stick X | DRIVE yaw |
| Right grip + relative right-hand pose | ARM movement/orientation; reference captured on each grip press |
| Right trigger while right grip held | Gripper between calibrated limits |
| Release deadman | DRIVE sends zero; ARM retains last accepted target |

DRIVE starts disabled. Speeds use existing limits: forward 0.3 m/s, lateral 0.2 m/s, yaw 1 rad/s; first validate with wheels lifted and very small stick input. No arm commands publish in DRIVE. Entering ARM stops the base, requires fresh arm READY/calibration/geometry and waits for stop acknowledgements before accepting enable. No nonzero wheel command publishes in ARM. ARM uses the current commanded estimate as the starting target, relative hand motion, the existing IK rate limits and existing gripper joint routing. Rejected IK targets hold the previous accepted target. Tracking/link/stale status inhibits input and needs deliberate enable after recovery.

**Passthrough investigation completed using installed SDK docs and Meta documentation.** Meta OpenXR 2.5.1 explicitly supports Link in Editor. The minimal scene includes ARSession/ARInputManager and ARCameraManager with transparent camera background. Enable **Developer runtime features** and **Passthrough over Meta Horizon Link** in the Link PC app's Developer tab (some releases: Settings → Beta); installed Unity docs also request Spatial data over Link. Restart Unity after runtime settings change. Passthrough is visible **inside the headset**, not Unity Game view. Hardware/runtime rendering is unverified. See [Meta: passthrough over Link](https://developers.meta.com/vr/documentation/unity/unity-passthrough-use-over-link/).

If Link passthrough fails, stop after 10 minutes. Use a supervised VR-only fallback: on **Minimal teleoperation**, enable **Show Fallback Arm** before Play, disable the Main Camera's ARCameraManager, set the camera background opaque and keep an observer with direct sight of the physical robot. This uses existing CAD rendering and controller IK; it supplies **no** live physical image. Do not operate an unseen robot without that observer. Alternatively, remain at the desktop for physical inspection/calibration; desktop input in the minimal hardware scene is deliberately disabled. No custom camera system is required.

## E. Hardware and ROS contract

| Channel | Joint | Configured servo (physical labels unverified) |
|---|---|---|
| 0 | base_joint | DS3218 |
| 1 | shoulder_joint | DS3235 |
| 2 | elbow_joint | DS3218 |
| 3 | wrist_pitch_joint | MG996R |
| 4 | wrist_roll_joint | MG996R |
| 5 | gripper_joint | MG996R |

Existing assignments preserved. PCA9685: bus **1**, address **64 / 0x40**, nominal **50 Hz**, unmeasured default oscillator estimate 25 MHz. Pi GPIO2=SDA, GPIO3=SCL. Check logic voltage and common ground. Other observed addresses 0x28, 0x70, 0x77 do not establish arm readiness; IMU/camera are optional. A register read at 0x40 establishes communication only, not device identity, pulse accuracy or power safety. The PCA is reserved for this arm: its driver constructor resets all 16 channels.

Container `TurboPi`, Humble `/opt/ros/humble`, workspace `/home/ubuntu/ros2_ws`. Set `TWINSIGHT_CONTAINER=...` explicitly if the actual container differs; wrappers never create or replace a container. Host networking or an existing host mapping for TCP 10000 is required. `check.sh` prints Docker networking/device configuration. Container must have `/dev/i2c-1` and existing UART access; do not recreate it blindly. The existing UART motor-controller node may publish its own IMU data but no external IMU is required.

| Interface | ROS type | Usage |
|---|---|---|
| /base/cmd_vel_stamped | geometry_msgs/msg/TwistStamped | Current guarded mecanum input; queue 1, reliable/volatile |
| /base/status | std_msgs/msg/String | Real/mock, enabled/stopped/watchdog status; 30 Hz |
| /base/enable, /base/stop | std_srvs/srv/SetBool, Trigger | Deliberate enable and immediate zero/latch |
| /arm/joint_commands | sensor_msgs/msg/JointState | Fresh UTC stamp; named joint radians; queue 1 |
| /arm/lifecycle | std_msgs/msg/String (JSON) | Authoritative mode/state/configuration/fault/estimates; 5 Hz, reliable/transient-local |
| /arm/heartbeat | std_msgs/msg/String | Fresh increasing Unix seconds, 20 Hz from Unity |
| /arm/confirm_parked | std_srvs/srv/SetBool | Explicit physical support confirmation |
| /arm/initialize | std_srvs/srv/Trigger | Validated activation and HOME trajectory |
| /arm/enable | std_srvs/srv/SetBool | Enable TELEOPERATION / disable to READY holding |
| /arm/stop | std_srvs/srv/Trigger | Latches FAULT when outputs active; preserves prior PWM |
| /ros_robot_controller/set_motor_speeds | ros_robot_controller_msgs/msg/MotorsSpeedControl | Existing mecanum → UART controller; do not publish alongside it |

**Intentional interface correction:** the current branch disables legacy `/cmd_vel` (`Twist`) unless `accept_legacy_cmd_vel=true`. The demo uses the existing **stamped** route instead of weakening it. It reaches the same existing motor controller and supports mecanum motion. No extra ROS package or competing `/cmd_vel` bridge is added. Robot-side base watchdog is 0.5 seconds; arm command timeout is configured (example 0.5 seconds), operator timeout example 1 second. This protects communication loss while ROS runs; firmware cutoff/watchdog and a frozen Pi still need physical verification.

Endpoint subscriptions are reliable/volatile by default and match the reliable arm publisher; lifecycle publishes periodically, so no retained-message dependency exists. Endpoint port is verified in repository `ROS-TCP-Endpoint/launch/endpoint.py`: **10000**, bind **0.0.0.0**.

`deploy.sh` builds only `arm_control`, `controller`, `ros_tcp_endpoint`, backs up replaced source directories inside `/home/ubuntu/twinsight-demo-backup/<timestamp>`, preserves existing arm-package configuration and external demo measurements, and leaves other packages/container configuration intact. Existing `ros_robot_controller`, its messages, SDK, PyYAML and (for arm I2C) smbus2 must already be available; no Pi internet or dependency installation is attempted. Stop existing demo processes before deploying. It refuses ambiguous duplicate package locations. If an old unguarded chassis is already publishing, startup refuses to run a second driver; identify its owning launch/service and stop it explicitly.

Explicit mock only: `bash ~/twinsight-demo/start.sh --mock`, then check **Explicit Mock** on the Unity component. This uses existing arm/mock-base implementations. Mock startup refuses physical motor infrastructure in the same graph. Real mode never falls back to mock.

## F. Troubleshooting

### Wheel repair deployment and test

The endpoint fix accepts the ROS 2 Connector's header-only Trigger request and uses Humble to serialize the missing placeholder byte. SetBool uses its existing boolean request and success/message response. The Unity fix keeps the stop acknowledgement gate, lets B retry a missing reply, and sends wheel velocities as ROS float64 values inside the original limits. The Pi now logs the first rejected command with the exact rejected value, timestamp and Pi UTC time.

1. Exit Unity Play Mode. On the Pi, with the wheels lifted and the arm supported as needed, run `bash ~/twinsight-demo/stop.sh`.
2. On the MacBook, from the updated checkout, run `bash scripts/demo/deploy.sh`. This installs the endpoint compatibility fix, guard diagnostics and startup changes.
3. On the Pi run `bash ~/twinsight-demo/start.sh`. If it reuses an existing endpoint or guarded chassis, restart that process through its owning launch/service so it loads the updated Python. Demo shutdown leaves reused processes in place. A wheel-only test needs no arm calibration or `ready.sh`.
4. In Unity, allow the updated scripts to recompile and open only MinimalTeleop. Press Play and wait for `[TwinSight] /base/stop acknowledged` in the Console. If it times out, check the endpoint log and press B after fixing the cause.
5. With both grips released, press X. Expect a successful `/base/enable` reply and a zero `TwistStamped`. Hold left grip and use a small stick input, then release and press B. Confirm zero and the stop acknowledgement. For the watchdog test, disconnect Link or the network at low speed with the wheels still lifted. Expect zero within the configured watchdog window and a fresh X press after recovery.

Use a second Pi shell to inspect the wire and motor graph while testing:

```bash
bash ~/twinsight-demo/ros.sh topic echo /base/cmd_vel_stamped --once
bash ~/twinsight-demo/ros.sh topic echo /base/status --once
bash ~/twinsight-demo/ros.sh topic info -v /ros_robot_controller/set_motor_speeds
docker top TurboPi -eo pid,args
docker exec TurboPi tail -n 50 /home/ubuntu/twinsight-demo/endpoint.log
docker exec TurboPi tail -n 50 /home/ubuntu/twinsight-demo/base.log
```

Expect one motor publisher and one UART subscriber. Startup reuses a discovered factory UART subscriber, refuses duplicate motor processes in the container, and checks for an existing executable before starting another. If factory bringup is started in another container, inspect its process list separately. Inspect the owning launch logs if the endpoint or base was reused.

The base guard requires every stamp to be strictly after enable, newer than the previous stamp, no later than Pi receipt time, and younger than 500 ms by default. Even a Windows clock ahead by a few milliseconds can trip the future check on a fast link. Sync both machines to a common time source. On Windows PowerShell use `w32tm /query /status` and, as administrator, `w32tm /resync`. On the Pi use `timedatectl status` and `date -u +%s.%N`. If the Pi has no upstream time source, restore synchronization before enabling DRIVE. Use the Pi's rejection log to distinguish a future stamp, a stamp before enable, replay or stale transport. No freshness limits were relaxed.

All `ros.sh` commands below run on the **Pi host**, source the existing container workspace and time out after eight seconds. Bounded `topic echo` timeout on missing messages is intentional. Substitute the actual container name where necessary.

| Problem | One-line diagnostic / recovery |
|---|---|
| SSH failure (MacBook) | `ssh -vv -o ConnectTimeout=5 pi@192.168.149.1` |
| Docker container missing/stopped | `docker ps -a --format 'table {{.Names}}\t{{.Status}}\t{{.Ports}}'` — if present and stopped: `docker start TurboPi`; do not create a replacement |
| Package unavailable | `bash ~/twinsight-demo/ros.sh pkg prefix arm_control` — redeploy from MacBook if absent |
| Missing PCA / I2C permission | `bash ~/twinsight-demo/check.sh` — reads MODE1 only; inspect exact error |
| Device mapping / privileges | `docker inspect -f 'Devices={{json .HostConfig.Devices}} Privileged={{.HostConfig.Privileged}}' TurboPi` |
| Host I2C permissions | `ls -l /dev/i2c-1` — correct established container device/group access; do not reset a holding PCA or blindly chmod devices |
| ROS-TCP unavailable (Windows PowerShell) | `Test-NetConnection 192.168.149.1 -Port 10000` |
| Endpoint log | `docker exec TurboPi tail -n 40 /home/ubuntu/twinsight-demo/endpoint.log` |
| UNKNOWN lifecycle | `bash ~/twinsight-demo/ready.sh` — requires commissioned config and actual supported PARK |
| Calibration invalid | `bash ~/twinsight-demo/calibrate.sh` — edit measured host config fields, do not toggle verification as a bypass |
| Arm disabled | `bash ~/twinsight-demo/status.sh` — READY needs A→ARM, grips released, X, then right grip; confirm geometry gate |
| No wheels | `bash ~/twinsight-demo/ros.sh topic info -v /ros_robot_controller/set_motor_speeds` — expect one guarded chassis publisher and motor-controller subscriber; X + left grip required |
| Competing chassis / auto nodes | `bash ~/twinsight-demo/ros.sh node list` — inspect their actual owning service/launch before stopping it; no blanket ROS kill |
| Watchdog / stopped base | `bash ~/twinsight-demo/ros.sh topic echo /base/status --once` — recover connection/tracking, release grips, press X again |
| No gripper | `bash ~/twinsight-demo/ros.sh topic echo /arm/joint_commands --once` — ARM + right grip + trigger; inspect gripper_joint, channel 5 and physical linkage |
| Controller tracking | `bash ~/twinsight-demo/status.sh` confirms robot side; in Windows check Link, wear headset, focus Game view; release grips and press X after recovery |
| Passthrough unsupported | `bash ~/twinsight-demo/stop.sh` before changing to the supervised fallback described in D |
| Power instability | `vcgencmd get_throttled` on Pi if installed; stop, support arm, measure supply, fix regulation/current/wiring before resuming |
| Clock mismatch (Pi) | `date -u +%s.%N` — compare Windows `[DateTimeOffset]::UtcNow.ToUnixTimeMilliseconds()`; correct clock synchronization before driving |
| Fault detail | `bash ~/twinsight-demo/ros.sh topic echo /arm/fault --once` |

FAULT recovery is deliberately explicit. Physically support the arm first, inspect/fix the cause, then (Pi host):

1. `bash ~/twinsight-demo/ros.sh service call /arm/confirm_support std_srvs/srv/SetBool '{data: true}'` — **releases PWM** in FAULT; support is mandatory.
2. `bash ~/twinsight-demo/ros.sh service call /arm/reset_fault std_srvs/srv/Trigger '{}'`
3. Place the now-unpowered/supported arm at measured PARK and `bash ~/twinsight-demo/ready.sh`.

If `reset_fault` still rejects, inspect its actual response and status; do not force-enable. No automatic park is attempted from an unknown/faulted physical pose.

## G. Safe shutdown

Release grips and press B/Y. On the Pi host:

`bash ~/twinsight-demo/stop.sh`

This requests robot-side zero wheel velocity and latched arm stop, then stops only processes whose saved PID and ownership token match demo startup. It does not kill unrelated ROS services, shut down Docker, park an unknown arm or release gravity-sensitive holding PWM. If wheel stop acknowledgement is missing, base/motor processes are retained for watchdog/inspection and the command reports failure.

**PCA PWM can persist after the arm process exits.** Support the arm mechanically, safely remove servo power according to the verified electrical procedure, then place it in its measured unpowered cradle. Never pull power from an unsupported shoulder/elbow. Once safe, shut down Pi normally with `sudo shutdown -h now`, wait for shutdown and switch off robot power. B/Y and this script are software stop-motion controls, not a hardware emergency stop.

## Offline verification and limits

Verified locally: all 49 existing arm calibration/controller/driver/lifecycle unit tests pass; all 4 existing base guard tests pass; Python AST and all nine Bash syntax checks pass. The saved example configuration loads successfully and still reports all six joints plus four commissioning conditions blocking REAL activation. Initial test attempts exposed a missing global PyYAML and sandbox temp permissions; rerun used the existing repository venv and approved execution. Unity compiled the new components in the existing 6000.5.9f1 Editor and generated the separate scene. The final runtime C# revisions also compile successfully using Unity's bundled Roslyn compiler and the project's actual Editor response file, writing separate validation DLLs under Library. No original scene was saved/overwritten. No commits or pushes.

Not verified physically: SSH/network, actual Docker/workspace contents, colcon build on Humble, I2C/UART/servo/power operation, live ROS service timing/QoS, clock agreement, wheel signs and loss-of-link behavior, arm calibration/holding/cradle, gripper mechanics, Quest tracking and Link passthrough rendering. Offline unit tests do not establish any of those. No full Unity Play Mode or live mode-switch/ROS test has been claimed. The initial original scene remains open with unsaved changes; load only MinimalTeleop before running.

Files added: `scripts/demo/{deploy,common,check,start,calibrate,ready,status,stop,ros}.sh`, `scripts/demo/inside.py`, `scripts/demo/.gitignore`, `scripts/demo/.gitattributes`, `scripts/demo/examples/{arm_calibration.yaml,arm_lifecycle.json}`, this runbook, `Assets/ROS/MinimalTeleop.cs`, `Assets/Editor/CreateMinimalTeleop.cs`, `Assets/Scenes/MinimalTeleop.unity` and their Unity `.meta` files. Unity paths here are relative to `TwinSight_dev_v1_unity`. Modified: `turbopi_ros2/ros2_ws/src/arm_control/arm_control/arm_controller.py` adds configuration-readiness/limits to existing lifecycle status. Pre-existing user edits to QuestArmTeleop, TeleopWorkspaceView, QuestControllerInput and project files are preserved.
