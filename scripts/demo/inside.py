"""Bounded ROS operations and ownership-aware startup. Runs inside existing Humble container."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
import uuid

HERE = Path(__file__).resolve().parent
CONFIG = HERE / 'config'
REGISTRY = HERE / 'processes.json'


def configuration(mock=False):
    from arm_control.calibration import load_calibration
    from arm_control.lifecycle import load_lifecycle_config
    from arm_control.pca9685_driver import PwmTiming
    joints = load_calibration(CONFIG / 'arm_calibration.yaml', PwmTiming(50, 25_000_000))
    config = load_lifecycle_config(CONFIG / 'arm_lifecycle.json', joints)
    problems = []
    if not mock:
        problems += [name + ': unverified' for name, joint in joints.items() if not joint.verified]
        if config['simulation_only']: problems.append('profiles are simulation-only')
        problems += [flag + ': false' for flag in ('physically_verified', 'hardware_commissioned', 'activation_validated') if not config[flag]]
    return joints, config, problems


def digest():
    return hashlib.sha256(b''.join((CONFIG / name).read_bytes() for name in ('arm_calibration.yaml', 'arm_lifecycle.json'))).hexdigest()


def registry():
    return json.loads(REGISTRY.read_text()) if REGISTRY.exists() else {}


def owned(record):
    try:
        return ('TWINSIGHT_DEMO_OWNER=' + record['token']).encode() in Path('/proc', str(record['pid']), 'environ').read_bytes().split(b'\0')
    except (OSError, KeyError):
        return False


def launch(key, command, mode, extra_env=None):
    records = registry()
    previous = records.get(key, {})
    if owned(previous):
        if previous['mode'] != mode: raise RuntimeError('Stop the existing demo before changing hardware mode')
        return
    token = str(uuid.uuid4())
    with (HERE / (key + '.log')).open('ab') as log:
        proc = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log, stderr=log,
                                start_new_session=True, env=dict(os.environ, TWINSIGHT_DEMO_OWNER=token, **(extra_env or {})))
    records[key] = dict(pid=proc.pid, token=token, mode=mode, digest=digest())
    REGISTRY.write_text(json.dumps(records))
    print('Started', key, 'PID', proc.pid, 'log:', HERE / (key + '.log'))


def terminate(key):
    records = registry()
    record = records.get(key, {})
    if owned(record):
        os.killpg(record['pid'], signal.SIGINT)
        end = time.monotonic() + 4
        while owned(record) and time.monotonic() < end: time.sleep(.1)
        if owned(record): raise RuntimeError(key + ' did not exit; inspect its log before restarting')
    records.pop(key, None)
    REGISTRY.write_text(json.dumps(records))


class Ros:
    def __init__(self):
        import rclpy
        from std_msgs.msg import String
        self.rclpy = rclpy
        rclpy.init()
        self.node = rclpy.create_node('twinsight_demo_operator_' + str(os.getpid()))
        self.arm = None
        self.base = None
        self.arm_at = self.base_at = float('-inf')
        self.node.create_subscription(String, '/arm/lifecycle', self.on_arm, 1)
        self.node.create_subscription(String, '/base/status', self.on_base, 1)
        self.heartbeat = self.node.create_publisher(String, '/arm/heartbeat', 1)
        self.heart = False
        self.node.create_timer(.15, lambda: self.heartbeat.publish(String(data=str(time.time()))) if self.heart else None)

    def on_arm(self, msg):
        self.arm = json.loads(msg.data)
        self.arm_at = time.monotonic()

    def on_base(self, msg):
        self.base, self.base_at = msg.data, time.monotonic()

    def wait(self, predicate, seconds=5):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.rclpy.spin_once(self.node, timeout_sec=.05)
            if predicate(): return True
        return False

    def call(self, name, value=None, required=True):
        from std_srvs.srv import SetBool, Trigger
        kind = Trigger if value is None else SetBool
        client = self.node.create_client(kind, name)
        if not client.wait_for_service(timeout_sec=2):
            self.node.destroy_client(client)
            if required: raise RuntimeError(name + ' unavailable')
            print('Unavailable:', name)
            return False
        req = kind.Request()
        if value is not None: req.data = value
        future = client.call_async(req)
        done = self.wait(future.done, 3)
        result = future.result() if done else None
        self.node.destroy_client(client)
        if result is None or not result.success:
            message = name + ': ' + (result.message if result else 'timeout')
            if required: raise RuntimeError(message)
            print(message)
            return False
        print(name + ': ' + result.message)
        return True

    def nodes(self):
        self.wait(lambda: False, 1)
        return [('/' + ns.strip('/') + '/' + name).replace('//', '/') for name, ns in self.node.get_node_names_and_namespaces()]

    def close(self):
        self.node.destroy_node()
        self.rclpy.shutdown()


def arm_command(mode):
    return ['ros2', 'launch', 'arm_control', 'arm.launch.py', 'hardware:=' + mode,
            'calibration_path:=' + str(CONFIG / 'arm_calibration.yaml'),
            'lifecycle_path:=' + str(CONFIG / 'arm_lifecycle.json'), 'i2c_bus:=1', 'i2c_address:=64']


MOTOR_TOPIC = '/ros_robot_controller/set_motor_speeds'


def motor_processes():
    """Detect motor executables in this container even on a different ROS domain."""
    found = []
    for path in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            arguments = path.read_bytes().split(b'\0')
        except OSError:
            continue
        if any(arg.rsplit(b'/', 1)[-1] == b'ros_robot_controller' for arg in arguments[:2]):
            found.append(path.parent.name)
    return found


def start_base(ros, mode):
    nodes = ros.nodes()
    motors = ros.node.get_publishers_info_by_topic(MOTOR_TOPIC)
    guarded = ros.wait(lambda: ros.base is not None, 2)
    if mode == 'mock' and (motors or '/ros_robot_controller' in nodes or motor_processes()):
        raise RuntimeError('Mock refused while physical motor infrastructure is running')
    if guarded:
        if not ros.base.startswith('base ' + mode + ' '): raise RuntimeError('Existing base hardware mode does not match')
        # Verify service presence and zero/disable before reusing the guarded driver.
        ros.call('/base/stop')
        # A status topic alone is insufficient evidence of watchdog configuration.
        base_nodes = ros.node.get_publishers_info_by_topic('/base/status')
        if len(base_nodes) != 1: raise RuntimeError('Duplicate base status authorities')
        if mode == 'real':
            info = base_nodes[0]
            name = (info.node_namespace.rstrip('/') + '/' + info.node_name)
            result = subprocess.run(['ros2', 'param', 'get', name, 'command_timeout_sec'],
                                    capture_output=True, text=True, timeout=5)
            if result.returncode or 'Double value is:' not in result.stdout:
                raise RuntimeError('Existing chassis watchdog parameter unavailable; deploy/restart its owning service explicitly')
            timeout = float(result.stdout.split('Double value is:')[-1].strip())
            if not 0 < timeout <= .5: raise RuntimeError('Existing chassis watchdog must be at most 0.5 seconds')
        if mode == 'real' and len(motors) != 1: raise RuntimeError('Competing/missing motor command publishers; inspect ros2 topic info -v /ros_robot_controller/set_motor_speeds')
    else:
        if motors: raise RuntimeError('Existing unguarded chassis publisher detected. Stop its owning launch explicitly; demo will not kill unrelated services.')
        if mode == 'real':
            if ros.wait(lambda: bool(ros.node.get_subscriptions_info_by_topic(MOTOR_TOPIC)), 3):
                print('Reusing existing UART motor subscriber')
            else:
                existing = motor_processes()
                if existing or '/ros_robot_controller' in ros.nodes():
                    raise RuntimeError(f'Motor process already present (PIDs {existing}) without a discovered subscriber; check ROS domain and UART logs before starting another')
                launch('motor', ['ros2', 'run', 'ros_robot_controller', 'ros_robot_controller'], mode)
            if len(ros.node.get_subscriptions_info_by_topic(MOTOR_TOPIC)) > 1:
                raise RuntimeError('Multiple UART motor subscribers; resolve their owning launches before driving')
            launch('base', ['ros2', 'run', 'controller', 'mecanum'], mode)
        else:
            launch('base', ['ros2', 'run', 'controller', 'mock_base'], mode)
        if not ros.wait(lambda: ros.base is not None, 8): raise RuntimeError('Base failed; see base.log / motor.log')
        ros.call('/base/stop')
    if mode == 'real':
        if not ros.wait(lambda: bool(ros.node.get_subscriptions_info_by_topic(MOTOR_TOPIC)), 8):
            raise RuntimeError('UART motor-controller subscriber missing; see motor.log and existing TurboPi service logs')
        if (len(ros.node.get_publishers_info_by_topic(MOTOR_TOPIC)) != 1 or
                len(ros.node.get_subscriptions_info_by_topic(MOTOR_TOPIC)) != 1 or len(motor_processes()) > 1):
            ros.call('/base/stop', required=False)
            raise RuntimeError('Expected exactly one motor publisher and one UART subscriber, with no duplicate motor process in the container')


def start(ros, mode, arm_only=False, desktop=False, mobile=False):
    # Mode cannot silently switch while any owned process is running.
    if any(owned(r) and r['mode'] != mode for r in registry().values()):
        raise RuntimeError('Run stop.sh before changing real/mock mode')
    mobile_env = {}
    if mobile:
        if not (mode == 'real' and desktop and arm_only):
            raise RuntimeError('Mobile demo requires real desktop PWM')
        if not (CONFIG / 'desktop_pwm.json').is_file():
            raise RuntimeError('Run desktop.sh migrate before starting the mobile demo')
        uart_pids = motor_processes()
        if uart_pids or '/ros_robot_controller' in ros.nodes() or any(
                owned(registry().get(key, {})) for key in ('arm', 'base', 'motor')):
            raise RuntimeError(f'Stop previous arm, base and UART processes through their owners before run-mobile. '
                               f'Detected UART PIDs: {uart_pids or "see ROS nodes and the /dev/rrc owner"}')
        if ros.wait(lambda: ros.arm is not None, .5):
            raise RuntimeError('Stop the existing arm controller before run-mobile')
        from std_msgs.msg import String
        from ros_robot_controller.wheel_interlock import WheelLink, MOBILE_ACK
        import secrets
        from arm_control.desktop_config import load_mobile_wheels
        wheels = load_mobile_wheels(json.loads((CONFIG / 'desktop_pwm.json').read_text()))
        key = secrets.token_hex(32)
        mobile_env = {'TWINSIGHT_MOBILE_KEY': key, 'TWINSIGHT_MOBILE_DUTY_LIMIT': str(wheels['duty_limit_pct'])}
        link = WheelLink(key, wheels['duty_limit_pct'])
        acknowledged = False
        def verify_zero(msg):
            nonlocal acknowledged
            try:
                acknowledged = link.receive('ack', msg.data)
            except ValueError:
                pass
        subscription = ros.node.create_subscription(String, MOBILE_ACK, verify_zero, 1)
        launch('motor', ['ros2', 'run', 'ros_robot_controller', 'ros_robot_controller'], mode, mobile_env)
        if not ros.wait(lambda: acknowledged, 8):
            terminate('motor')
            raise RuntimeError('No authenticated commanded-zero acknowledgement; see motor.log')
        ros.node.destroy_subscription(subscription)
    elif arm_only:
        print('ARM-only: immobilize the chassis. Existing motor services are left under their current owner.')
        if desktop and mode == 'real' and any(name == '/base/stop' for name, _ in ros.node.get_service_names_and_types()):
            ros.call('/base/stop', required=False)
    else:
        start_base(ros, mode)
    command = arm_command(mode)
    if desktop:
        command = ['ros2', 'launch', 'arm_control', 'arm.launch.py',
                   'hardware:=' + mode, 'desktop_pwm:=true']
        if mode == 'real':
            path = CONFIG / 'desktop_pwm.json'
            if not path.is_file():
                raise RuntimeError('Run desktop.sh migrate before starting real desktop control')
            command.append('desktop_config_path:=' + str(path))
        elif (CONFIG / 'mock_desktop_pwm.json').is_file():
            command.append('desktop_config_path:=' + str(CONFIG / 'mock_desktop_pwm.json'))
    if not ros.wait(lambda: ros.arm is not None, 1): launch('arm', command, mode, mobile_env)
    if not ros.wait(lambda: ros.arm is not None, 8):
        if mobile:
            terminate('arm')
            terminate('motor')
        if arm_only: raise RuntimeError('Arm controller unavailable; inspect arm.log')
        print('ARM BLOCKED: no lifecycle status; inspect arm.log. Independent DRIVE remains available.')
    else:
        if ros.arm['mode'] != mode: raise RuntimeError('Existing arm hardware mode does not match')
        if desktop and (ros.arm.get('pwm') or {}).get('protocol_version') != 2:
            raise RuntimeError('Existing arm is not running the matching desktop protocol; stop its owning launch first')
        if ros.arm['outputs_enabled'] or ros.arm['state'] not in ('UNKNOWN', 'PARKED', 'READY'):
            raise RuntimeError('Existing arm may be holding/moving/faulted; inspect status before reuse')
    try:
        with socket.create_connection(('127.0.0.1', 10000), timeout=1): pass
        if '/UnityEndpoint' not in ros.nodes(): raise RuntimeError('Port 10000 occupied without expected UnityEndpoint node')
        print('Reusing ROS-TCP endpoint on 10000')
    except OSError:
        launch('endpoint', ['ros2', 'launch', 'ros_tcp_endpoint', 'endpoint.py'], mode)
        if not ros.wait(lambda: '/UnityEndpoint' in ros.nodes(), 8): raise RuntimeError('Endpoint failed; see endpoint.log')
    status(ros)
    if mobile: print('Mobile motor receiver, arm and endpoint ready. Open ArmVRTeleoperation; motion starts disabled.')
    elif desktop: print('Desktop arm and endpoint started with motion disabled. Open ArmIntegration to enable explicitly.')
    else: print('Started with motion disabled. ARM requires commissioned files and ready.sh.')
    if not arm_only: print('DRIVE requires X then left grip in Unity.')


def status(ros):
    print('ROS_DOMAIN_ID=' + os.environ.get('ROS_DOMAIN_ID', '0'))
    print('Nodes:', ', '.join(ros.nodes()))
    def mobile_status():
        if not ros.arm or ros.arm.get('mode') != 'real' or time.monotonic() - ros.arm_at >= 1:
            return None
        subsystems = (ros.arm.get('pwm') or {}).get('subsystems', {})
        return subsystems if subsystems.get('drive_available') else None

    ros.wait(lambda: ros.arm is not None and (ros.base is not None or mobile_status()), 3)
    mobile = mobile_status()
    if mobile:
        print('BASE:', mobile['mode'], mobile.get('wheel_output', 'UART feedback unavailable'), mobile['chassis_state'])
    else:
        print('BASE:', ros.base if time.monotonic() - ros.base_at < 1 else 'NO FRESH STATUS / INHIBITED')
    if time.monotonic() - ros.arm_at < 1:
        print('ARM:', json.dumps(ros.arm, indent=2))
    else: print('ARM: NO FRESH STATUS / INHIBITED')
    for key, record in registry().items(): print('Owned process', key, 'running=' + str(owned(record)), 'mode=' + record['mode'])
    try:
        with socket.create_connection(('127.0.0.1', 10000), timeout=1): print('TCP 10000: listening')
    except OSError as exc: print('TCP 10000:', exc)
    if ros.arm and ros.arm.get('pwm'):
        pwm = ros.arm['pwm']
        print('Desktop configuration:', pwm.get('config_path', 'unknown'))
        print('Controller commissioning:', 'ready' if ros.arm.get('calibration_ready') else 'required')
        return
    try:
        _, _, problems = configuration()
        print('Saved REAL calibration:', '; '.join(problems) if problems else 'validated schema and commissioning declarations (not a physical measurement)')
    except (ValueError, OSError) as exc:
        print('Saved REAL calibration INVALID; ARM inhibited:', exc)


def ready(ros, arm_only=False):
    if not ros.wait(lambda: ros.arm is not None, 4): raise RuntimeError('Start the arm first')
    mock = ros.arm['mode'] == 'mock'
    joints, config, problems = configuration(mock)
    if problems: raise RuntimeError('Activation blocked: ' + '; '.join(problems) + '. Run calibrate.sh')
    print('Required supported cradle PARK [rad]:', dict(zip(joints, config['profiles']['PARK'])))
    if config['profiles']['HOME'] != config['profiles']['PARK']:
        print('Initialization also moves along validated HOME trajectory:', config['profiles']['HOME'])
    confirmation = 'Confirm supply voltage/polarity/current verified, arm physically matches PARK and cradle bears shoulder/elbow load.'
    if arm_only: confirmation += ' Confirm the chassis is physically immobilized and drive controls are disabled.'
    if input(confirmation + ' Type SUPPORTED: ') != 'SUPPORTED':
        raise RuntimeError('No physical support confirmation')
    record = registry().get('arm', {})
    if owned(record) and record['digest'] != digest():
        if ros.arm['state'] != 'UNKNOWN' or ros.arm['outputs_enabled']:
            raise RuntimeError('Changed config cannot reload while pose/output may be active. Support arm and shut down first.')
        old_epoch = ros.arm.get('controller_epoch')
        terminate('arm')
        ros.arm = None
        launch('arm', arm_command('mock' if mock else 'real'), 'mock' if mock else 'real')
        if not ros.wait(lambda: ros.arm is not None and ros.arm.get('controller_epoch') != old_epoch, 8): raise RuntimeError('Arm reload failed')
    elif not owned(record):
        raise RuntimeError('ready.sh requires demo-owned arm so loaded calibration provenance is known')
    ros.heart = True
    if not arm_only: ros.call('/base/stop')
    if ros.arm['state'] == 'UNKNOWN': ros.call('/arm/confirm_parked', True)
    elif ros.arm['state'] != 'PARKED': raise RuntimeError('Expected UNKNOWN/PARKED. Inspect lifecycle; do not infer current physical pose.')
    ros.call('/arm/initialize')
    if not ros.wait(lambda: ros.arm['state'] in ('READY', 'FAULT'), 40): raise RuntimeError('Initialization timed out')
    if ros.arm['state'] != 'READY': raise RuntimeError(ros.arm.get('fault_reason'))
    print('READY: torque holding; teleoperation remains disabled. Verify actual HOME arrival. In Unity select ARM, release grips, press X, then hold right grip.')


def calibration():
    joints, config, problems = configuration()
    print('Configuration directory on Pi HOST: ~/twinsight-demo/config')
    print('Channel mapping:', {name: (j.channel, j.servo_model, j.verified) for name, j in joints.items()})
    print('PARK [rad]:', dict(zip(joints, config['profiles']['PARK'])))
    if not problems:
        print('Saved calibration valid. Skip calibration on subsequent starts if assembly is unchanged.')
        return
    print('BLOCKED:', '; '.join(problems))
    print('No assembled-arm calibration service exists in this checkout. Do not enable example values.')
    print('1. Verify servo voltage/polarity/current and dedicated PCA board; support entire arm.')
    print('2. Stop demo: bash ~/twinsight-demo/stop.sh. Unplug other five servos; unload the joint being tested.')
    print('3. Use calibrate.sh --joint NAME --pulse-us MEASURED --min-us APPROVED --max-us APPROVED for ONE unloaded servo. Each invocation requests confirmation; outputs are disabled on exit.')
    print('4. Edit HOST config/arm_calibration.yaml: measured reference/scale/direction/offset, bounds, home and velocity; mark only individually verified entries true.')
    print('5. Edit HOST config/arm_lifecycle.json: measured supported PARK/HOME/TEST, rates and validated activation. Prefer HOME=PARK to avoid initialization travel. After actual commissioning set simulation_only=false and the three verification declarations true.')
    print('6. Rerun calibrate.sh to validate files, then start.sh and ready.sh. Never mark guessed values verified. Shoulder/elbow must be supported throughout.')
    raise RuntimeError('Physical calibration and cradle commissioning remain required')


def bench(options, ros):
    from arm_control.calibration import load_calibration
    from arm_control.pca9685_driver import PCA9685, PwmTiming, acquire_pca_lock
    if '/arm/arm_controller' in ros.nodes(): raise RuntimeError('Stop the arm controller first; no competing PCA writers allowed')
    if any(x is None for x in (options.pulse_us, options.min_us, options.max_us)):
        raise RuntimeError('--pulse-us --min-us --max-us must be supplied from approved electrical measurements/specification')
    timing = PwmTiming(50, 25_000_000)
    joints = load_calibration(CONFIG / 'arm_calibration.yaml', timing)
    joint = joints[options.joint]
    timing.pulse_to_count(options.pulse_us, options.min_us, options.max_us)
    print('Only channel', joint.channel, joint.name, 'will receive', options.pulse_us, 'us at nominal 50Hz.')
    if input('Other five servos disconnected; this servo unloaded; supply verified; board dedicated; physical cutoff ready. Type BENCH: ') != 'BENCH':
        raise RuntimeError('Bench confirmation missing')
    with acquire_pca_lock(1, 0x40):
        board = PCA9685(1, 0x40, timing)
        try:
            board.set_pulse_us(joint.channel, options.pulse_us, options.min_us, options.max_us)
            input('Measure unloaded angle and pulse. Press Enter to disable this output: ')
        finally:
            try:
                board.disable_channel(joint.channel)
            finally:
                board.close()
    print('No measurements saved automatically. Record measured values in host config; this test does not validate assembled activation.')


def check():
    from ament_index_python.packages import get_package_share_directory
    for package in ('arm_control', 'controller', 'ros_robot_controller', 'ros_tcp_endpoint'):
        print('Required software', package, get_package_share_directory(package))
    print('I2C /dev/i2c-1:', Path('/dev/i2c-1').exists())
    arm_error = False
    try:
        import smbus2
        # Read MODE1 only; do not instantiate PCA9685 (constructor resets outputs).
        with smbus2.SMBus(1) as bus: print('PCA 0x40 MODE1 (read-only):', hex(bus.read_byte_data(0x40, 0)))
    except (OSError, ImportError) as exc:
        print('ARM BLOCKED, wheels may operate independently:', exc)
        arm_error = True
    _, _, problems = configuration()
    print('REAL calibration:', '; '.join(problems) if problems else 'saved declarations/schema valid')
    print('Optional IMU 0x28, camera, odometry: not required; not probed.')
    if arm_error or problems: raise RuntimeError('Arm checks incomplete; independent wheel startup remains available')


def stop(ros, arm_only=False, mobile=False):
    if mobile:
        requested = time.monotonic()
        arm_ok = ros.call('/arm/stop', required=False)
        if not arm_ok or not ros.wait(lambda: ros.arm_at >= requested and
                bool((ros.arm.get('pwm') or {}).get('subsystems', {}).get('hold_confirmed')), 4):
            raise RuntimeError('Commanded wheel zero not confirmed; watchdog path retained. Use physical cutoff if needed.')
        for key in ('endpoint', 'arm', 'motor'):
            terminate(key)
        print('Mobile demo stopped; support the arm before removing servo power.')
        return
    if arm_only:
        arm_ok = ros.call('/arm/stop', required=False)
        for key in ('endpoint', 'arm'): terminate(key)
        if not arm_ok: raise RuntimeError('Arm stop acknowledgement unavailable; verify motion has ceased and keep the arm supported')
        print('Arm demo stopped. Prior PCA PWM may persist; support the arm before removing servo power.')
        return
    base_ok = ros.call('/base/stop', required=False)
    ros.call('/arm/stop', required=False)
    # Stop sources/endpoint first. Keep UART/base alive if zero could not be acknowledged.
    keys = ('endpoint', 'arm', 'base', 'motor') if base_ok else ('endpoint', 'arm')
    for key in keys: terminate(key)
    if not base_ok: raise RuntimeError('Zero-wheel acknowledgement unavailable. Base/motor processes retained; inspect hardware and watchdog before power-down.')
    print('Demo-owned processes stopped. Prior PCA PWM persists; physically support arm before servo power removal. Unrelated services left running.')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('action', choices=('check', 'start', 'calibrate', 'ready', 'status', 'stop'))
    parser.add_argument('--mock', action='store_true')
    parser.add_argument('--arm-only', action='store_true', help='Operate the arm and endpoint without a base controller')
    parser.add_argument('--desktop-pwm', action='store_true')
    parser.add_argument('--mobile', action='store_true')
    parser.add_argument('--joint')
    parser.add_argument('--pulse-us', type=float)
    parser.add_argument('--min-us', type=float)
    parser.add_argument('--max-us', type=float)
    opts = parser.parse_args()
    if opts.action == 'check': check(); return
    if opts.action == 'calibrate' and not opts.joint: calibration(); return
    ros = Ros()
    try:
        if opts.joint: bench(opts, ros)
        elif opts.action in ('start', 'stop'):
            import fcntl
            with (HERE / 'start.lock').open('a') as lock:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                if opts.action == 'start':
                    start(ros, 'mock' if opts.mock else 'real', opts.arm_only, opts.desktop_pwm, opts.mobile)
                else:
                    stop(ros, opts.arm_only, opts.mobile)
        elif opts.action == 'ready': ready(ros, opts.arm_only)
        elif opts.action == 'status': status(ros)
    finally: ros.close()


if __name__ == '__main__':
    try: main()
    except (RuntimeError, ValueError, OSError, ImportError) as exc:
        print('FAILED:', exc, file=sys.stderr)
        sys.exit(1)
