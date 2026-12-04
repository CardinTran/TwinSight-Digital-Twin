"""Read-only preflight and explicit generation of a separate desktop config."""
import argparse
import json
from pathlib import Path
import shutil
import socket
import tempfile
import time

from .calibration import load_calibration
from .desktop_config import (CRADLE_US, FLAGS, GRIPPER_CLOSED_US, PROTOTYPE_BOUNDS,
                             PROTOTYPE_GRIPPER_OPEN_US, PROTOTYPE_MOTION, commissioning_fingerprint,
                             load_desktop_config, load_mobile_wheels, load_prototype_motion, probe_pca)
from .desktop_pwm import DesktopPwm
from .hardware import ServoHardware
from .lifecycle import ArmLifecycle, load_lifecycle_config
from .pca9685_driver import PwmTiming


def inspect_legacy(directory, timing):
    calibration, lifecycle = (directory / name for name in ('arm_calibration.yaml', 'arm_lifecycle.json'))
    if not calibration.exists() and not lifecycle.exists():
        return
    joints = load_calibration(calibration, timing)
    config = load_lifecycle_config(lifecycle, joints)
    print(f'Legacy files: {calibration}, {lifecycle}; simulation_only={config["simulation_only"]}')
    try:
        DesktopPwm(ArmLifecycle(joints, ServoHardware(joints, timing), config), 'preflight')
    except ValueError as exc:
        print(f'Legacy desktop incompatibility: {exc}')
    if any(joint.verified for joint in joints.values()) or any(config[key] for key in FLAGS):
        print('Legacy verification records exist. Retain them and carry any narrower tested bounds into desktop commissioning.')
    return joints, config


def migrate(directory, template, timing_defaults, timing):
    target = directory / 'desktop_pwm.json'
    if target.exists():
        print(f'Preserved existing desktop file: {target}')
        return
    backup = Path(tempfile.mkdtemp(prefix='desktop-migration-', dir=directory))
    for name in ('arm_calibration.yaml', 'arm_lifecycle.json'):
        if (directory / name).is_file():
            shutil.copy2(directory / name, backup / name)
    print(f'Legacy backup: {backup}')
    legacy = None
    try:
        legacy = inspect_legacy(directory, timing)
    except (ValueError, OSError, TypeError) as exc:
        print(f'Legacy files require review and were preserved: {exc}')
    joints, config = load_desktop_config(template, timing_defaults, timing)
    if any(joint.verified for joint in joints.values()) or any(config[key] for key in FLAGS):
        raise ValueError('Migration template must be uncommissioned')
    data = json.loads(template.read_text(encoding='utf-8'))
    if legacy:
        old_joints, old_profiles = legacy
        for entry in data['joints']:
            joint = old_joints[entry['name']]
            if not joint.verified:
                continue
            if joint.channel != entry['channel']:
                raise ValueError(f'{joint.name}: verified legacy channel conflicts with the desktop wiring; review the physical setup')
            low, high = sorted((joint.pulse_for_angle(joint.min_angle_rad), joint.pulse_for_angle(joint.max_angle_rad)))
            entry['min_us'] = max(entry['min_us'], low)
            entry['max_us'] = min(entry['max_us'], high)
            if not entry['min_us'] <= CRADLE_US <= entry['max_us'] or entry['min_us'] >= entry['max_us']:
                raise ValueError(f'{joint.name}: verified legacy limits exclude a usable 1500 us cradle; review the physical setup')
            timing.count_bounds(entry['min_us'], entry['max_us'])
            entry['max_us_s'] = min(entry['max_us_s'], joint.max_velocity_rad_s * joint.pulse_us_per_rad)
            entry['max_us_s2'] = min(entry['max_us_s2'], old_profiles['max_acceleration_rad_s2'][joint.channel] * joint.pulse_us_per_rad)
            print(f"Preserved narrower tested envelope for {joint.name}; desktop verification remains false")
    with target.open('x', encoding='utf-8') as stream:
        json.dump(data, stream, indent=2)
        stream.write('\n')
    print(f'Generated {target}. Physical activation is inhibited.')


def read_desktop(path, defaults, timing, mock=False):
    joints, config = load_desktop_config(path, defaults, timing, physical_ranges=not mock, mock_gripper=mock)
    arm = ArmLifecycle(joints, ServoHardware(joints, timing), config)
    return joints, config, DesktopPwm(arm, 'preflight')


def configure_prototype(directory, template, defaults, timing, confirm_rates=False, confirm_gripper_open=False):
    """Prepare both files in staging. The Pi wrapper owns backups and installation."""
    for mock, name in ((False, 'desktop_pwm'), (True, 'mock_desktop_pwm')):
        source = directory / f'{name}.json'
        if not mock and not source.is_file():
            raise ValueError('A baseline desktop configuration is required. Run desktop.sh migrate first.')
        data = json.loads((source if source.is_file() else template).read_text(encoding='utf-8'))
        profile = dict(PROTOTYPE_MOTION, verified=False)
        if not mock:
            previous = load_prototype_motion(data, False)
            if previous:
                # Retain individually lower rate limits, including their acceleration.
                ceiling = (profile['velocity_us_s'], profile['acceleration_us_s2'])
                overrides = data['prototype_motion'].get('joint_limits', {})
                if overrides:
                    profile['joint_limits'] = {
                        channel: [min(value, cap) for value, cap in zip(pair, ceiling)]
                        for channel, pair in overrides.items()}
                proposed = load_prototype_motion({'prototype_motion': dict(profile, verified=True)}, False)
                profile['verified'] = previous == proposed
            if confirm_rates:
                profile['verified'] = True
            if confirm_gripper_open:
                joints, config, route = read_desktop(source, defaults, timing)
                if (not all(config[key] for key in FLAGS) or not tuple(joints.values())[5].verified or
                        route.bounds[5] != (PROTOTYPE_GRIPPER_OPEN_US, GRIPPER_CLOSED_US)):
                    raise ValueError('Confirming CH5 open requires an active, commissioned 1000–1500 us range')
                review = data.setdefault('joint_electrical', {}).get('5')
                if not review or review['minimum_us'] > PROTOTYPE_GRIPPER_OPEN_US:
                    review = dict(minimum_us=PROTOTYPE_GRIPPER_OPEN_US, maximum_us=GRIPPER_CLOSED_US,
                                  source='Existing commissioned CH5 range, operator confirmed opening at 1000 us',
                                  verified=True)
                review['travel'] = dict(minimum_us=PROTOTYPE_GRIPPER_OPEN_US, maximum_us=GRIPPER_CLOSED_US,
                                        verified=True, reference_us=PROTOTYPE_GRIPPER_OPEN_US)
                data['joint_electrical']['5'] = review
        data['prototype_motion'] = profile
        data['mobile_wheels'] = load_mobile_wheels(data)
        output = directory / f'{name}.configured.json'
        with output.open('x', encoding='utf-8') as stream:
            json.dump(data, stream, indent=2, allow_nan=False)
            stream.write('\n')
        joints, config, route = read_desktop(output, defaults, timing, mock)
        if route.return_plan_error:
            raise ValueError(f'{name} return path: {route.return_plan_error}')
        if not mock and confirm_rates and (not all(config[key] for key in FLAGS) or
                                            not all(joint.verified for joint in joints.values())):
            raise ValueError('Confirming REAL rates requires a commissioned arm; existing verification is incomplete')


def main():
    from ament_index_python.packages import get_package_share_directory
    parser = argparse.ArgumentParser()
    parser.add_argument('action', choices=('migrate', 'audit', 'validate', 'preflight', 'commission', 'configure-prototype'))
    parser.add_argument('--directory', type=Path, required=True)
    parser.add_argument('--mode', choices=('mock', 'real'), default='real')
    parser.add_argument('--confirm-rates', action='store_true')
    parser.add_argument('--confirm-gripper-open', action='store_true')
    opts = parser.parse_args()
    share = Path(get_package_share_directory('arm_control')) / 'config'
    template, defaults = share / 'desktop_pwm.json', share / 'arm_lifecycle.simulation.json'
    timing = PwmTiming(50, 25_000_000)
    if opts.action == 'migrate':
        migrate(opts.directory, template, defaults, timing)
        return
    if opts.action == 'configure-prototype':
        configure_prototype(opts.directory, template, defaults, timing, opts.confirm_rates, opts.confirm_gripper_open)
        return
    if opts.action == 'commission':
        if opts.mode != 'real':
            raise ValueError('commissioning records apply only to the real configuration')
        path = opts.directory / 'desktop_pwm.json'
        load_desktop_config(path, defaults, timing)
        data = json.loads(path.read_text(encoding='utf-8'))
        print('Record checks already completed under physical supervision. This tool sends no motion commands.')
        for joint in data['joints']:
            answer = input(f"Verify CH{joint['channel']} {joint['name']} wiring and safe {joint['min_us']}–{joint['max_us']} us range. Type VERIFIED: ")
            if answer != 'VERIFIED':
                raise ValueError('No verification changes saved')
            joint['verified'] = True
        for key, question in (
            ('physically_verified', 'Supported mechanical cradle matches the controller references'),
            ('hardware_commissioned', 'Supply, shared ground, current under verified load and accessible physical cutoff checked'),
            ('activation_validated', 'Supported activation and holding at the configured cradle tested with sufficient clearance')):
            if input(question + '. Type VERIFIED: ') != 'VERIFIED':
                raise ValueError('No verification changes saved')
            data[key] = True
        data['commissioning_sha256'] = commissioning_fingerprint(data)
        output = path.with_suffix('.commissioned.json')
        with output.open('x', encoding='utf-8') as stream:
            json.dump(data, stream, indent=2)
        print('Recorded explicit operator verification for this exact configuration.')
        return
    try:
        inspect_legacy(opts.directory, timing)
    except (ValueError, OSError, TypeError) as exc:
        print(f'Legacy validation warning: {exc}')
    if opts.mode == 'mock':
        mock_config = opts.directory / 'mock_desktop_pwm.json'
        active = mock_config if mock_config.is_file() else template
    else:
        active = opts.directory / 'desktop_pwm.json'
    if not active.is_file():
        if opts.action != 'audit':
            raise ValueError(f'{active} missing. Run desktop.sh migrate first')
        print('No desktop config yet. Run desktop.sh migrate before real desktop startup.')
        return
    joints, config, route = read_desktop(active, defaults, timing, opts.mode == 'mock')
    print(f'Active {opts.mode.upper()} config: {active}')
    print(f'Channels, references, limits and timing: PASS (bus 1, 0x40, nominal 50 Hz; timer {timing.actual_hz:.3f} Hz)')
    print(f'Effective pulse ranges: {route.bounds}')
    if opts.mode == 'real':
        for channel, ((low, high), (wanted_low, wanted_high)) in enumerate(zip(route.bounds, PROTOTYPE_BOUNDS)):
            if low > wanted_low or high < wanted_high:
                print(f'CH{channel}: requested {wanted_low:g}–{wanted_high:g} us; using verified/configured {low:g}–{high:g} us')
        if route.cradle[5] != PROTOTYPE_GRIPPER_OPEN_US:
            print(f'CH5: requested open cradle 1000 us; active {route.cradle[5]:g} us.')
            if route.bounds[5][0] == PROTOTYPE_GRIPPER_OPEN_US:
                print('After observing 1000 us open on the commissioned gripper, use --confirm-gripper-open.')
            else:
                print('1000 us is outside the active range. Keep the narrower verified limit or review CH5 individually.')
        wheels = config['mobile_wheels']
        print(f"Mobile wheels: cap {wheels['duty_limit_pct']:g}%, full scale {wheels['full_scale_m_s']:g} m/s, "
              f"test motor {wheels['test_motor'] or 'off'}")
    print(f'Gripper trigger: released {route.gripper_open():g} us, pressed {GRIPPER_CLOSED_US:g} us')
    print(f'Reviewed electrical limits available for individual calibration: {sorted(route.joint_ranges.electrical)}')
    if route.joint_ranges.ignored:
        print(f'Saved ranges ignored for channels {route.joint_ranges.ignored}; review changed or unavailable')
    if route.joint_ranges.imported:
        print(f'In-file verified travel overrides saved overlays for CH {sorted(route.joint_ranges.imported)}')
    saved = sorted(int(channel) for channel in route.joint_ranges.saved if int(channel) not in route.joint_ranges.imported)
    if saved:
        print(f'Using controller-saved verified travel for CH {saved}')
    vr = config['vr_profile']
    prototype = config['prototype_motion']
    baseline = list(zip(config['max_velocity_rad_s'], config['max_acceleration_rad_s2']))
    active = route.prototype_motion
    print(f"Active desktop/VR rates [us/s, us/s²]: {active['limits'] if active else baseline} / "
          f"{active['limits'] if active else vr['limits'] if vr['approved'] else baseline}")
    print(f'Return rates [us/s, us/s²]: {[(min(v, route.return_speed), a) for v, a in route.return_limits()]}')
    if route.return_plan_error:
        print(f'Return unavailable: {route.return_plan_error}')
    if prototype and not active:
        print('Prototype rates inactive; set prototype_motion.verified after the supervised motion check.')
    elif not active and not vr['approved']:
        print('Legacy faster VR profile unreviewed; use prototype_motion for new rate checks.')
    print(f"Wrist roll gain: {prototype['roll_gain']:g} us/degree (ROS)" if prototype else
          'Wrist roll gain: Unity Inspector')
    for profile, positions in config['profiles'].items():
        print(f'{profile}: PASS {route.pulses(positions)} us')
    verified = all(config[key] for key in FLAGS) and all(j.verified for j in joints.values())
    print('Physical commissioning: ' + ('operator declarations recorded' if verified else 'REQUIRED; real activation inhibited'))
    if config['desktop_commissioning_mismatch']:
        print('Baseline commissioning fingerprint does not match. Restore the commissioned joints; '
              'put verified travel and prototype rates in their separate optional sections.')
    if opts.action == 'preflight' and route.return_plan_error:
        raise ValueError(f'Return path: {route.return_plan_error}')
    if opts.action in ('audit', 'preflight'):
        return
    if opts.mode == 'real':
        try:
            print(f'PCA9685 communication: PASS (read-only MODE1 = 0x{probe_pca():02x}; no output initialization)')
        except (OSError, ValueError, ImportError) as exc:
            print(f'PCA9685 communication: UNAVAILABLE: {exc}')
    else:
        print('PCA9685 communication: SKIPPED in mock')
    with socket.socket() as connection:
        connection.settimeout(.5)
        listening = connection.connect_ex(('127.0.0.1', 10000)) == 0
    print('Endpoint TCP port 10000: ' + ('LISTENING' if listening else 'NOT LISTENING'))
    print(f'Configuration valid and motion unchanged. UTC epoch sample: {time.time():.3f}')


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, TypeError, EOFError) as exc:
        raise SystemExit(f'Preflight failed: {exc}') from exc
