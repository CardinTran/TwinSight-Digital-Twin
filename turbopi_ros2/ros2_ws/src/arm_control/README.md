# TwinSight arm control

Move the six-joint arm from a terminal. The keyboard sends named joint targets to the ROS controller, which checks limits and adjusts the servo pulses gradually. The arm runs separately from TurboPi bringup. Stop and watchdog expiry latch the controller stopped; explicitly enable again (keyboard Z or `/arm/enable`) before sending another movement command.

```mermaid
flowchart LR
    K["Keyboard or ROS CLI"] --> C["Arm controller"]
    Y["Joint calibration"] --> C
    C --> M["Mock driver"]
    C --> P["PCA9685 → servos"]
```

## Try it in mock mode

In a sourced ROS 2 Humble workspace, open two terminals.

```bash
# First terminal
ros2 launch arm_control arm.launch.py

# Second terminal
ros2 run arm_control keyboard_teleop
```

| Keys | Action |
|---|---|
| `Z` / `X` | Enable / disable commands |
| `Q/A`, `W/S`, `E/D` | Base, shoulder, elbow |
| `R/F`, `T/G`, `Y/H` | Wrist pitch, wrist roll, gripper |
| `Space`, `Enter`, `0` | Stop, show angles, request home |
| `Esc` or `Ctrl+C` | Exit and request a stop |

Each keypress requests a 2° step by default. To use smaller steps, add `--ros-args -p step_deg:=0.5`. Mock mode starts disabled and shows example joint positions. Real mode shows positions only after you register a starting angle. The servos provide no position feedback.

### Check the ROS interfaces

`/arm/arm_controller` receives commands and serves requests. `/arm/keyboard_teleop` sends commands and shows feedback.

| Interface | Type | What it does |
|---|---|---|
| `/arm/joint_commands` | `sensor_msgs/msg/JointState` | Send one or more joint targets |
| `/arm/joint_references` | `sensor_msgs/msg/JointState` | Register measured starting angles in real mode while disabled |
| `/arm/joint_states` | `sensor_msgs/msg/JointState` | Read estimated positions |
| `/arm/status` | `std_msgs/msg/String` | Read mode and state, such as `mock disabled` or `real faulted` |
| `/arm/enable` | `std_srvs/srv/SetBool` | Allow or block movement commands |
| `/arm/stop`, `/arm/home`, `/arm/release_outputs` | `std_srvs/srv/Trigger` | Cancel movement, request home, or turn off PWM |

Commands need matching `name` and `position` arrays, angles in radians, and a fresh wall-clock stamp. Use `header: auto` on the Pi. Leave velocity and effort empty. Each message replaces the pending target, and omitted joints hold their last position. The controller rejects an entire message if any entry is invalid.

```bash
ros2 node info /arm/arm_controller
ros2 service list -t
ros2 service call /arm/enable std_srvs/srv/SetBool '{data: true}'
ros2 topic pub --once /arm/joint_commands sensor_msgs/msg/JointState \
  '{header: auto, name: [base_joint], position: [0.4]}'
sleep 1
ros2 topic echo /arm/status --once --qos-durability transient_local
ros2 topic echo /arm/joint_states --once
ros2 service call /arm/stop std_srvs/srv/Trigger '{}'
ros2 service call /arm/enable std_srvs/srv/SetBool '{data: false}'
```

With the default settings, the base moves partway toward 0.4 rad, then holds when the 0.5-second watchdog expires. Expect `mock stopped` and a single watchdog message. The example calibration also blocks home. To check rejection, repeat the publish while disabled, omit the header, or add `elbow_joint` with an out-of-range target such as `99.0`. Neither joint should move on an invalid request. Check explicit stop with the keyboard by pressing `Space` during movement and releasing the movement key.

## Before using real hardware

The intended setup is a dedicated PCA9685 on bus 1 at `0x40`. The BNO055 uses `0x28` and the optional sonar uses `0x77`. Confirm the actual wiring and addresses. Run one arm controller and use one command source at a time. Keep manual register tools and the bench test off the PCA9685 while the arm controller is running.

| Channel | Joint | Servo |
|---:|---|---|
| 0 | `base_joint` | DS3218 |
| 1 | `shoulder_joint` | DS3235 |
| 2 | `elbow_joint` | DS3218 |
| 3 | `wrist_pitch_joint` | MG996R |
| 4 | `wrist_roll_joint` | MG996R |
| 5 | `gripper_joint` | MG996R |

- **Support the arm and isolate servo power or hold OE disabled before starting or restarting.** The PCA9685 can keep sending old pulses after a process stops. If an I²C write fails, support the arm and use OE or the actuator power cutoff. Software stop is not an emergency stop.
- **Stop, disable, and watchdog expiry hold existing PWM.** When you need to remove torque, support the arm, call `/arm/enable` with `{data: false}`, then run `ros2 service call /arm/release_outputs std_srvs/srv/Trigger '{}'`. Verify the pulses are off. Register new starting angles before moving again.
- **Check power and timing before attaching servos.** Use Pi-compatible I²C levels and a common ground. Verify the servo supply voltage, current capacity, and wiring. The TurboPi supply has not been verified for six loaded servos. Measure the PWM frequency and pulse widths on a scope. The default is 50 Hz with a 25 MHz oscillator estimate. The old register test used the `LEDn_OFF_H` full-off bit and provides no calibrated pulse settings.
- **Use measured calibration.** Copy `config/arm_calibration.yaml` and set each joint's electrical pulse range, reference pulse and matching angle (`zero_offset_rad`), measured pulse change per radian, and direction. Set mechanical limits, home, and speed separately. Leave `verified: false` until those checks pass. Home requires all six joints to be verified and referenced. A longer home move needs fresh, supervised requests while it is in progress.

[NXP PCA9685 datasheet](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf)

## Test on a Mac

From the repository root, use the local virtual environment. The tests need PyYAML and do not need ROS, `smbus2`, or the robot.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install PyYAML
cd turbopi_ros2/ros2_ws/src/arm_control
python -m unittest discover -s test -v
```

## Deploy to the Pi

1. Commit and push the package from the primary Mac when ready. On the second Mac, check out that branch while online or use `git clone --branch BRANCH https://github.com/CardinTran/TwinSight-Digital-Twin.git`. If the Pi may be missing dependencies, download the wheels before joining the TurboPi access point.
2. Join the AP and transfer the package from the second Mac. Replace `ROBOT_IP` and the SSH user as needed. The repository documents native Humble on the Pi in `~/ros2_ws`. If your setup differs, use its actual workspace and run the build and I²C checks in the same environment as ROS.

   ```bash
   robot=ubuntu@ROBOT_IP
   ssh "$robot" 'test -d "$HOME/ros2_ws/src" && test -r /opt/ros/humble/setup.bash'
   git archive HEAD turbopi_ros2/ros2_ws/src/arm_control |
     ssh "$robot" 'tar -xf - -C "$HOME/ros2_ws/src" --strip-components=3'
   ssh -t "$robot" bash
   ```

3. On the Pi, check the dependencies and build the arm package. PyYAML is required in both modes. `smbus2` is required for real mode and is already used by the BNO055.

   ```bash
   source /opt/ros/humble/setup.bash
   cd ~/ros2_ws
   python3 --version
   python3 -c 'import rclpy, yaml'
   python3 -c 'import smbus2'
   colcon build --symlink-install --packages-select arm_control
   source install/setup.bash
   ros2 pkg executables arm_control
   ```

4. Run the mock checks above. Source Humble and `~/ros2_ws/install/setup.bash` in each Pi terminal. With normal TurboPi bringup running, check the base, camera, and odometry, and confirm that `ros2 topic echo /imu/data --once --qos-reliability best_effort` returns an IMU sample.

### If the Pi is offline and missing Python dependencies

The example below targets Linux ARM64 with CPython 3.10. Check `uname -m` and `python3 --version` on the Pi first. Use matching wheels if the target differs.

```bash
# On the second Mac, while online
python3 -m pip download --dest twinarm-wheels --only-binary=:all: --no-deps \
  --platform manylinux2014_aarch64 --implementation cp --python-version 310 --abi cp310 \
  PyYAML smbus2

# After joining the Pi's AP
scp -r twinarm-wheels ubuntu@ROBOT_IP:~/
```

On the Pi, install only the missing modules by replacing `PACKAGE` with `PyYAML` or `smbus2`. If pip is missing, use `python3 -m zipfile -e WHEEL_PATH "$HOME/twinarm-python"` with the matching wheel. Set `PYTHONPATH` in every shell that builds, launches, or tests with this folder.

```bash
python3 -m pip install --no-index --find-links ~/twinarm-wheels --no-deps \
  --target ~/twinarm-python PACKAGE
export PYTHONPATH="$HOME/twinarm-python${PYTHONPATH:+:$PYTHONPATH}"
```

If a system or ROS package is missing, download its matching `.deb` files and dependencies on an online system with the Pi's distro and architecture. Transfer them over SSH and install with `sudo apt --no-download install ./PACKAGE.deb ...`.

## First hardware test

1. **Check the bus.** With servo power isolated and the arm controller stopped, check `ls -l /dev/i2c-1` and `id`. If available, use `i2cget -y 1 0x40 0x00 b` to read MODE1. Check for other PCA9685 writers and confirm the BNO055 still publishes.
2. **Check startup.** With servo leads disconnected, run `ros2 launch arm_control arm.launch.py hardware:=real`. Expect `real disabled`, empty joint states, and no pulses. Enabling should fail with the shipped file. Scope the outputs and verify full-off before connecting a servo.
3. **Calibrate one unloaded servo at a time.** With the ROS controller stopped, use the driver on the bench as shown below. Scope the frequency and pulse width first with no servo attached. Use the servo's documentation and measurements to select a safe starting pulse and bounds. Approach no hard stops. Record the direction, reference angle and pulse, and pulse change per radian. Verify that full-off works between servos.
4. **Assemble and measure.** With power off and the arm supported, fit the horns, check clearance, and establish mechanical zero, conservative travel, home, and speed. Save measured values in `~/arm_calibration.yaml`. Mark only the joints you verified.
5. **Test one verified joint.** Start real mode with the measured setup. Register a measured angle while disabled. Confirm it appears in `/arm/joint_states`. With the arm supported and cutoff within reach, restore servo power and enable OE. Enable commands and send that same angle first. Try a small move within the measured limits. Check stop. For the watchdog, send a safe target that takes longer than the timeout, then stop sending commands. Verify the arm holds before you support it and release PWM. Repeat for each joint before testing coordinated movement under load.

```bash
ros2 launch arm_control arm.launch.py hardware:=real calibration_path:="$HOME/arm_calibration.yaml"
```

Override `i2c_bus`, `i2c_address` (decimal `64` for `0x40`), `pwm_frequency_hz`, and `oscillator_hz` if your measurements differ. `control_frequency_hz` and `watchdog_timeout_sec` are also launch options. The example below uses 0.0 rad only to show the syntax. Substitute the measured starting angle in both commands before running.

```bash
ros2 topic pub --once /arm/joint_references sensor_msgs/msg/JointState \
  '{header: auto, name: [base_joint], position: [0.0]}'
ros2 topic echo /arm/joint_states --once
ros2 service call /arm/enable std_srvs/srv/SetBool '{data: true}'
ros2 topic pub --once /arm/joint_commands sensor_msgs/msg/JointState \
  '{header: auto, name: [base_joint], position: [0.0]}'
```

### One-channel bench test

Run this with the arm controller stopped, a scope or one unloaded servo attached, and a physical cutoff within reach. Use your measured bus, address, frequency, and oscillator settings in `PCA9685` and `PwmTiming`. The program holds its last pulse while you decide the next step. Press Enter to turn off the outputs.

```bash
python3 -c '
from arm_control.pca9685_driver import PCA9685, PwmTiming

channel = int(input("Channel (0–15): "))
low = float(input("Safe minimum pulse in µs: "))
high = float(input("Safe maximum pulse in µs: "))
pulse = float(input("Safe starting pulse in µs: "))
timing = PwmTiming(50, 25_000_000)
timing.pulse_to_count(pulse, low, high)
if input("Ready to apply the first pulse? Type APPLY: ") != "APPLY":
    raise SystemExit("No hardware opened")

driver = PCA9685(1, 0x40, timing)
try:
    driver.set_pulse_us(channel, pulse, low, high)
    while True:
        entry = input(f"{pulse:g} µs. Next pulse (within 5 µs), or Enter to turn off: ")
        if not entry:
            break
        target = float(entry)
        if not low <= target <= high or not 0 < abs(target - pulse) <= 5:
            print("Outside the allowed range or step. Try again.")
            continue
        driver.set_pulse_us(channel, target, low, high)
        pulse = target
finally:
    try:
        driver.disable_all()
    finally:
        driver.close()
'
```
