"""Exercise the desktop route through the actual lifecycle and mock PWM writer."""
from pathlib import Path
from tempfile import TemporaryDirectory
import json
import math
import re
import shutil
import time
import unittest
from unittest.mock import MagicMock, patch

from arm_control.calibration import load_calibration
from arm_control.cartesian import Geometry
from arm_control.desktop_cli import configure_prototype, migrate, read_desktop
from arm_control.desktop_config import load_desktop_config, load_vr_profile, probe_pca, PULSE_BOUNDS, PROTOTYPE_BOUNDS, FLAGS, commissioning_fingerprint
from arm_control.desktop_pwm import DesktopPwm
from arm_control.hardware import ServoHardware
from arm_control.lifecycle import ArmLifecycle, State, load_lifecycle_config
from arm_control.pca9685_driver import PwmTiming
from arm_control.taught_poses import TaughtPoses


class DesktopTests(unittest.TestCase):
    def setUp(self):
        self.directory = Path(__file__).resolve().parents[1] / 'config'
        self.timing = PwmTiming(50, 25_000_000)
        self.template = self.directory / 'desktop_pwm.json'
        self.defaults = self.directory / 'arm_lifecycle.simulation.json'
        joints, config = load_desktop_config(self.template, self.defaults, self.timing)
        self.hardware = ServoHardware(joints, self.timing, mock=True)
        self.arm = ArmLifecycle(joints, self.hardware, config)
        self.route = DesktopPwm(self.arm, 'epoch')
        self.hardware.pulse_limits = self.route.bounds
        self.now = 0.0
        self.token = 'a' * 32
        self.route.open_session(self.token)
        self.seq = 0

    def ready(self):
        self.arm.request('confirm_parked', self.now)
        self.arm.request('initialize', self.now)
        for _ in range(80):
            self.now += .02
            self.arm.heartbeat(self.now)
            self.arm.tick(self.now)
        self.assertEqual(self.arm.state, State.READY)

    def stream(self, grip, delta=None, *, hold=False, step=1/30, permit=None, renew=True):
        self.now += step
        self.seq += 1
        if renew:
            permit = self.route.issue(self.now-.002)['stream_window']
        return self.route.receive(dict(version=2, action='vr_stream_hold' if hold else 'vr_stream',
                                       session=self.token, epoch='epoch', sequence=self.seq, authorization=permit,
                                       pulse_us=delta, clutch=grip), self.now)

    def test_continuous_stream_reuses_permit_while_moving_and_releases_50_times(self):
        self.ready()
        self.send('enable', owner_kind='vr')
        run_start = time.perf_counter()
        for grip in range(1, 51):
            seed = list(self.hardware.commanded)
            permit = self.route.issue(self.now)['stream_window']
            self.stream(grip, [300, -50, 80, 80, 80, -40], permit=permit, renew=False)
            self.assertEqual(self.hardware.commanded, seed)
            self.stream(grip, [220, -50, 80, 80, 80, -40], permit=permit, renew=False)
            self.arm.tick(self.now)
            previous = self.arm._stream.velocity[0]
            self.stream(grip, [250, -40, 100, 80, 80, -60], permit=permit, renew=False)
            self.arm.tick(self.now)
            self.assertGreater(self.arm._stream.velocity[0], previous)
            self.assertLessEqual(self.arm._stream.velocity[0]-previous, 100/30+1e-8)
            self.stream(grip, hold=True, permit=permit, renew=False)
            held = list(self.hardware.commanded)
            self.arm.tick(self.now)
            self.assertEqual(self.hardware.commanded, held)
            self.assertEqual(self.route.owner, self.token)
        self.assertEqual(self.route.vr_samples, 150)
        print(f'VR streaming harness: 50 grips / 200 frames at synthetic 30 Hz in '
              f'{(time.perf_counter()-run_start)*1000:.1f} ms local compute (no ROS transport)')

    def test_expired_stream_and_old_release_cannot_revive_or_stop_new_grip(self):
        self.ready()
        self.send('enable', owner_kind='vr')
        permit = self.route.issue(self.now)['stream_window']
        self.stream(1, [0]*6, permit=permit, renew=False)
        self.stream(1, [220, 0, 0, 0, 0, 0], permit=permit, renew=False)
        self.arm.tick(self.now)
        with self.assertRaisesRegex(ValueError, 'window expired'):
            self.stream(1, [220, 0, 0, 0, 0, 0], step=.21, permit=permit, renew=False)
        self.route.expire_vr(self.now+.04)
        with self.assertRaisesRegex(ValueError, 'Grip ended'):
            self.stream(1, [180, 0, 0, 0, 0, 0], step=.06)
        self.stream(2, [0]*6)
        self.stream(1, hold=True)
        self.assertEqual(self.route.vr_clutch, 2)
        self.stream(2, [350, 0, 0, 0, 0, 0])
        self.assertGreater(self.route.accepted[0], self.route.vr_reference[0]+160)

    def test_faster_profile_requires_specific_review_and_preserves_commissioning(self):
        data = json.loads(self.template.read_text())
        baseline = [(50, 100)]*6
        base_digest = commissioning_fingerprint(data)
        data['vr_motion'] = {'profile': 'moderate', 'joint_limits': [[100, 200], [50, 100], [50, 100],
                                                                    [100, 200], [100, 200], [100, 200]]}
        profile = load_vr_profile(data, baseline)
        self.assertFalse(profile['approved'])
        self.assertEqual(base_digest, commissioning_fingerprint(data))
        self.arm.config['vr_profile'] = profile
        self.ready()
        with patch.object(self.hardware, 'mock', False):
            self.send('enable', owner_kind='vr')
            self.assertEqual(self.arm._stream.maximum_velocity, [50]*6)
            self.send('all_hold')
            data['vr_motion']['review_sha256'] = profile['review_sha256']
            self.arm.config['vr_profile'] = load_vr_profile(data, baseline)
            self.send('enable', owner_kind='vr')
            self.assertEqual(self.arm._stream.maximum_velocity, [100, 50, 50, 100, 100, 100])
        data['vr_motion']['joint_limits'][0][0] = 110
        self.assertFalse(load_vr_profile(data, baseline)['approved'])

    def send(self, action, pulse=None, token=None, authorization=None, epoch='epoch',
             sequence=None, supported=False, return_confirmed=False, **fields):
        self.now += .02
        self.seq += 1
        if authorization is None:
            authorization = self.route.issue(self.now - .01)['authorization']
        return self.route.receive(dict(version=2, action=action, session=token or self.token,
                                       epoch=epoch, sequence=self.seq if sequence is None else sequence,
                                       authorization=authorization, pulse_us=pulse, supported=supported,
                                       return_confirmed=return_confirmed, **fields),
                                  self.now)

    def test_opening_inactive_and_invalid_enable(self):
        self.assertIsNone(self.hardware.driver)
        snapshot = self.arm.snapshot()
        self.assertFalse(snapshot['commanded_valid'])
        self.assertEqual(self.route.snapshot(snapshot)['commanded_us'], [])
        with self.assertRaisesRegex(ValueError, 'READY'):
            self.send('enable')
        self.assertIsNone(self.hardware.driver)
        self.assertEqual(self.arm.state, State.UNKNOWN)

    def test_all_six_move_through_mock_with_accepted_and_commanded_state(self):
        self.ready()
        self.send('enable')
        values = [1600, 1400, 1600, 1600, 1400, 1400]
        for _ in range(30):
            self.send('target', values)
            self.arm.tick(self.now)
        state = self.route.snapshot(self.arm.snapshot())
        self.assertEqual(state['accepted_us'], values)
        self.assertEqual(self.route.bounds, list(PULSE_BOUNDS))
        self.assertEqual(state['owner'], self.token)
        for n, commanded in enumerate(state['commanded_us']):
            self.assertNotEqual(commanded, 1500, n)
            self.assertNotEqual(state['estimated_us'][n], 1500, n)
            self.assertLess(abs(values[n] - commanded), 100, n)

    def test_owner_epoch_sequence_and_grant_replay(self):
        self.ready()
        self.send('enable')
        pulse = [1500] * 6
        with self.assertRaisesRegex(ValueError, 'session mismatch'):
            self.send('target', pulse, token='b' * 32)
        with self.assertRaisesRegex(ValueError, 'epoch'):
            self.send('target', pulse, epoch='old')
        with self.assertRaisesRegex(ValueError, 'duplicate or out-of-order'):
            self.send('target', pulse, sequence=self.route.sequence)
        self.assertEqual(self.arm.state, State.TELEOPERATION)

    def test_bad_target_faults_and_watchdog_holds_on_disconnect(self):
        self.ready()
        self.send('enable')
        with self.assertRaisesRegex(ValueError, 'channel 1'):
            self.send('target', [1500, 1501, 1500, 1500, 1500, 1500])
        self.assertEqual(self.arm.fault_code, 'INVALID_PWM')
        self.assertTrue(self.hardware.outputs_enabled)

    def test_mock_range_endpoints_and_quantization_stay_inside_limits(self):
        self.ready()
        self.send('enable')
        for endpoint in (0, 1):
            pulses = [bounds[endpoint] for bounds in PULSE_BOUNDS]
            self.send('target', pulses)
            self.assertEqual(self.route.accepted, pulses)
            for pulse, (low, high) in zip(pulses, PULSE_BOUNDS):
                actual = self.timing.pulse_to_count(pulse, low, high) * self.timing.tick_us
                self.assertGreaterEqual(actual, low)
                self.assertLessEqual(actual, high)

    def test_disconnect_requires_new_session_and_rejects_pre_enable_packet(self):
        self.ready()
        self.send('enable')
        held = [1540, 1470, 1530, 1500, 1500, 1500]
        self.move_to(held)
        queued = self.route.issue(self.now)['authorization']
        self.now += .55
        with self.assertRaisesRegex(ValueError, 'watchdog expired'):
            self.send('heartbeat')
        self.arm.tick(self.now)
        self.assertEqual(self.arm.state, State.READY)
        self.assertIn('watchdog', self.arm.last_reason)
        self.assertTrue(self.hardware.outputs_enabled)
        self.assertEqual(self.route.snapshot(self.arm.snapshot())['owner'], '')
        self.route.open_session('b' * 32)
        with self.assertRaises(ValueError):
            self.send('target', [1500] * 6, authorization=queued)
        self.token = 'b' * 32
        self.assertEqual(self.route.snapshot(self.arm.snapshot())['commanded_us'], held)
        with self.assertRaisesRegex(ValueError, 'no active ownership'):
            self.send('target', [1500] * 6)
        self.send('enable')
        self.arm.tick(self.now)
        self.assertEqual(self.route.snapshot(self.arm.snapshot())['commanded_us'], held)

    def test_legacy_home_detected_and_native_cradle_profiles_exact(self):
        joints = load_calibration(self.directory / 'arm_calibration.yaml', self.timing)
        legacy = load_lifecycle_config(self.defaults, joints)
        with self.assertRaisesRegex(ValueError, 'HOME: channel 1 requires 1395–1500 us'):
            DesktopPwm(ArmLifecycle(joints, ServoHardware(joints, self.timing), legacy), 'legacy')
        for profile in self.arm.config['profiles'].values():
            self.assertEqual(self.route.pulses(profile), [1500] * 6)
        self.assertEqual(self.arm.config['units'], 'pwm_delta_us')

    def test_uncommissioned_profile_cannot_open_real_driver(self):
        driver_factory = MagicMock()
        hardware = ServoHardware(self.arm.joints, self.timing, mock=False, driver_factory=driver_factory)
        arm = ArmLifecycle(self.arm.joints, hardware, self.arm.config)
        arm.request('confirm_parked', 0.0)
        arm.request('initialize', .01)
        arm.tick(.02)
        self.assertEqual(arm.state, State.FAULT)
        self.assertFalse(hardware.outputs_enabled)
        driver_factory.assert_not_called()

    def test_native_limits_and_order_reject_invalid_config(self):
        original = json.loads(self.template.read_text())
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'candidate.json'
            for key, value in (('channel', 0), ('min_us', 1501), ('max_us', 2001),
                               ('max_us_s', float('nan')), ('verified', 1)):
                data = json.loads(json.dumps(original))
                data['joints'][2][key] = value
                path.write_text(json.dumps(data))
                with self.assertRaises(ValueError):
                    load_desktop_config(path, self.defaults, self.timing)

    def test_migration_backs_up_legacy_and_preserves_narrower_verified_limits(self):
        with TemporaryDirectory() as folder:
            path = Path(folder)
            name = 'arm_calibration.yaml'
            source = (self.directory / name).read_text().replace('verified: false', 'verified: true', 1)
            (path / name).write_text(source)
            shutil.copyfile(self.defaults, path / 'arm_lifecycle.json')
            migrate(path, self.template, self.defaults, self.timing)
            self.assertEqual((path / name).read_text(), source)
            self.assertEqual(next(path.glob('desktop-migration-*')).joinpath(name).read_text(), source)
            target = path / 'desktop_pwm.json'
            joints, profile = load_desktop_config(target, self.defaults, self.timing)
            self.assertEqual((joints['base_joint'].min_pulse_us, joints['base_joint'].max_pulse_us), (1350, 1650))
            self.assertFalse(joints['base_joint'].verified)
            self.assertFalse(profile['activation_validated'])
            first = target.read_bytes()
            migrate(path, self.template, self.defaults, self.timing)
            self.assertEqual(target.read_bytes(), first)

    def test_pca_startup_probe_reads_register_without_output_writes(self):
        factory = MagicMock()
        device = factory.return_value.__enter__.return_value
        device.read_byte_data.return_value = 0
        self.assertEqual(probe_pca(bus_factory=factory), 0)
        device.read_byte_data.assert_called_once_with(0x40, 0)
        device.write_byte_data.assert_not_called()
        device.write_i2c_block_data.assert_not_called()

    def test_disable_holds_and_second_desktop_cannot_claim_live_owner(self):
        self.ready()
        self.send('enable')
        with self.assertRaisesRegex(ValueError, 'session mismatch'):
            self.send('enable', token='b' * 32)
        self.arm.request('disable', self.now)
        state = self.route.snapshot(self.arm.snapshot())
        self.assertEqual(state['owner'], '')
        self.assertEqual(state['commanded_us'], [1500] * 6)
        self.assertTrue(self.hardware.outputs_enabled)
        with self.assertRaises(ValueError):
            self.send('target', [1500] * 6)

    def test_wall_clock_changes_do_not_touch_stream_and_expired_grants_fail(self):
        from unittest.mock import patch
        self.ready()
        self.send('enable')
        for offset in (1.8, -1.8, 3600.0, -86400.0):
            with patch('time.time', return_value=1_750_000_000 + offset):
                self.assertEqual(self.send('target', [1500] * 6), 'target')
                self.assertEqual(self.send('heartbeat'), 'heartbeat')
        expired = self.route.issue(self.now - .3)['authorization']
        with self.assertRaisesRegex(ValueError, 'expired'):
            self.send('target', [1500] * 6, authorization=expired)

    def test_issued_grant_is_one_shot_and_connection_change_retires_old_session(self):
        self.ready()
        enable_grant = self.route.issue(self.now)['authorization']
        other_grant = self.route.issue(self.now)['authorization']
        self.send('enable', authorization=enable_grant)
        with self.assertRaisesRegex(ValueError, 'expired'):
            self.send('target', [1500] * 6, authorization=other_grant)
        grant = self.route.issue(self.now)['authorization']
        self.send('target', [1500] * 6, authorization=grant)
        with self.assertRaisesRegex(ValueError, 'replayed'):
            self.send('target', [1500] * 6, authorization=grant)
        with self.assertRaisesRegex(ValueError, 'another desktop'):
            self.route.open_session('b' * 32)
        self.arm.request('disable', self.now)
        self.route.snapshot(self.arm.snapshot())
        self.route.open_session('b' * 32)
        self.assertEqual(self.arm.state, State.READY)
        with self.assertRaisesRegex(ValueError, 'old desktop'):
            self.route.open_session(self.token)

    def test_one_supported_activation_action_and_heartbeat(self):
        with self.assertRaisesRegex(ValueError, 'explicitly confirm'):
            self.send('activate')
        self.assertIsNone(self.hardware.driver)
        self.send('activate', supported=True)
        for _ in range(65):
            self.send('heartbeat')
            self.arm.tick(self.now)
        self.assertEqual(self.arm.state, State.READY)
        self.assertEqual(self.route.pulses(self.hardware.commanded), [1500] * 6)
        self.send('enable')
        self.assertEqual(self.arm.state, State.TELEOPERATION)

    def test_calibration_edit_invalidates_commissioning(self):
        data = json.loads(self.template.read_text())
        for key in FLAGS:
            data[key] = True
        data['commissioning_sha256'] = commissioning_fingerprint(data)
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'commissioned.json'
            path.write_text(json.dumps(data))
            _, config = load_desktop_config(path, self.defaults, self.timing)
            self.assertTrue(config['activation_validated'])
            data['joints'][0]['max_us'] = 1900
            path.write_text(json.dumps(data))
            _, config = load_desktop_config(path, self.defaults, self.timing)
            self.assertFalse(config['activation_validated'])

    def move_to(self, pulses):
        self.send('target', pulses)
        for _ in range(800):
            self.send('heartbeat')
            self.arm.tick(self.now)
            if self.arm.settled_at(self.route._angles(pulses)):
                return
        self.fail(f'mock did not settle at {pulses}')

    def test_fault_reset_holds_known_pwm_and_requires_new_enable(self):
        self.ready()
        self.send('enable')
        pose = [1520, 1500, 1500, 1500, 1500, 1500]
        self.move_to(pose)
        self.arm.stop('Operator requested stop')
        self.arm.stop('Repeated stop')
        self.assertEqual(self.arm.snapshot()['fault_reason'], 'Operator requested stop')
        self.assertEqual(self.arm.snapshot()['fault_reset_block'], '')
        with patch.object(self.hardware, 'release') as release, patch.object(self.hardware, 'write') as write:
            self.arm.request('reset_fault', self.now)
            release.assert_not_called()
            write.assert_not_called()
        self.assertEqual(self.arm.state, State.READY)
        state = self.route.snapshot(self.arm.snapshot())
        self.assertEqual(state['commanded_us'], pose)
        self.assertFalse(state['owner'])
        self.send('enable')
        self.send('return_cradle', return_confirmed=True)
        self.advance_cradle()

    def test_unknown_fault_requires_resolving_output_state_and_supported_initialization(self):
        self.ready()
        self.arm.fault('CONTROLLER_FAULT', 'Partial PWM write', invalidate_position=True)
        with self.assertRaisesRegex(ValueError, 'untrusted'):
            self.arm.request('reset_fault', self.now)
        self.arm.request('confirm_support', self.now)
        self.arm.request('reset_fault', self.now)
        self.assertEqual(self.arm.state, State.UNKNOWN)
        self.assertFalse(self.arm.snapshot()['commanded_valid'])
        with self.assertRaisesRegex(ValueError, 'READY'):
            self.send('enable')

    def test_individual_range_trial_is_bounded_and_persisted_without_recommissioning(self):
        data = json.loads(self.template.read_text())
        data.update({key: True for key in FLAGS})
        for entry in data['joints']:
            entry['verified'] = True
        data['commissioning_sha256'] = commissioning_fingerprint(data)
        review = dict(minimum_us=1000, maximum_us=2010, source='Test fixture only', verified=True)
        data['joint_electrical'] = {'0': review}
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'desktop_pwm.json'
            path.write_text(json.dumps(data))
            joints, config = load_desktop_config(path, self.defaults, self.timing)
            self.hardware = ServoHardware(joints, self.timing, mock=True)
            self.arm = ArmLifecycle(joints, self.hardware, config)
            self.route = DesktopPwm(self.arm, 'epoch')
            self.hardware.pulse_limits = self.route.bounds
            self.route.open_session(self.token)
            self.ready()
            self.send('enable')
            self.move_to([2000, 1500, 1500, 1500, 1500, 1500])
            self.send('cal_begin', channel=0, clearance=True)
            with self.assertRaisesRegex(ValueError, 'calibration'):
                self.send('target', [1500]*6)
            with self.assertRaisesRegex(ValueError, 'verified electrical review'):
                self.send('cal_step', channel=1, clearance=True, step=1)
            self.send('cal_step', channel=0, clearance=True, step=1)
            self.assertEqual(self.route.accepted, [2005, 1500, 1500, 1500, 1500, 1500])
            self.assertEqual(self.route.snapshot(self.arm.snapshot())['maximum_us'][0], 2000)
            for _ in range(100):
                self.send('heartbeat')
                self.arm.tick(self.now)
                if self.arm.settled_at(self.route._angles(self.route.accepted)):
                    break
            self.send('cal_max', channel=0, clearance=True)
            with self.assertRaisesRegex(ValueError, 'previous permitted'):
                self.send('cal_cancel', channel=0, clearance=True)
            for _ in range(100):
                self.now += .02
                self.arm.tick(self.now)
                if self.arm.state != State.TELEOPERATION:
                    break
            self.assertEqual(self.arm.state, State.READY)
            self.assertEqual(self.route.snapshot(self.arm.snapshot())['commanded_us'][0], 2005)
            self.token = 'b' * 32
            self.route.open_session(self.token)
            with self.assertRaisesRegex(ValueError, 'from the desktop'):
                self.send('enable', owner_kind='vr')
            self.send('enable')
            # Emulate the endpoint observations without taking another hundred individual steps.
            self.hardware.write([0]*6)
            self.arm.hold_stream()
            self.route.accepted = [1500]*6
            self.send('cal_min', channel=0, clearance=True)
            self.send('cal_save', channel=0, clearance=True)
            self.assertEqual(self.route.bounds, [(1500, 2005), *PULSE_BOUNDS[1:]])
            saved, config = load_desktop_config(path, self.defaults, self.timing)
            self.assertEqual(saved['base_joint'].max_pulse_us, 2005)
            self.assertTrue(all(config[key] for key in FLAGS))
            mock, _ = load_desktop_config(path, self.defaults, self.timing, physical_ranges=False)
            self.assertEqual(mock['base_joint'].max_pulse_us, 2000)
            review['maximum_us'] = 2015
            path.write_text(json.dumps(data))
            revised, config = load_desktop_config(path, self.defaults, self.timing)
            self.assertEqual(revised['base_joint'].max_pulse_us, 2000)
            self.assertEqual(config['desktop_joint_ranges'].ignored, [0])
            self.assertTrue(all(config[key] for key in FLAGS))
            review['maximum_us'] = 3001
            path.write_text(json.dumps(data))
            with self.assertRaisesRegex(ValueError, 'controller envelope'):
                load_desktop_config(path, self.defaults, self.timing)

    def advance_cradle(self):
        old_position = list(self.hardware.commanded)
        old_velocity = [0.0] * 6
        for _ in range(800):
            tick_before = self.arm.last_tick
            self.send('heartbeat')
            self.arm.tick(self.now)
            dt = min(self.now - tick_before, .05)
            position = self.hardware.commanded
            velocity = [(new - old) / dt for new, old in zip(position, old_position)]
            for i, (old, new) in enumerate(zip(old_velocity, velocity)):
                maximum, acceleration = self.route.return_limits()[i]
                self.assertLessEqual(abs(new), min(self.route.return_speed, maximum) + 1e-6)
                self.assertLessEqual(abs(new - old), acceleration * max(dt, .02) + 1e-6)
            old_position, old_velocity = list(position), velocity
            if self.route.return_state == 'reached':
                return
        self.fail('mock did not finish cradle return')

    def test_mock_return_from_multiple_poses_and_reports_commanded_completion(self):
        self.ready()
        self.send('enable')
        for start in ([1540, 1470, 1530, 1530, 1450, 1450], [1440, 1480, 1520, 1560, 1530, 1470]):
            self.move_to(start)
            self.send('return_cradle')
            before = self.route.snapshot(self.arm.snapshot())
            self.assertEqual(before['cradle_return_state'], 'returning')
            self.assertEqual(before['commanded_us'], start)
            self.assertEqual(before['accepted_us'], before['reference_us'])
            self.advance_cradle()
            after = self.route.snapshot(self.arm.snapshot())
            self.assertEqual(after['cradle_return_state'], 'reached')
            self.assertEqual(after['cradle_return_progress'], 1)
            self.assertEqual(after['commanded_us'], after['reference_us'])
            self.assertTrue(self.hardware.outputs_enabled)

    def test_waypoints_advance_only_after_commanded_setpoint_settles(self):
        self.ready()
        self.send('enable')
        start = [1540, 1470, 1530, 1500, 1500, 1500]
        waypoint = [1540, 1500, 1530, 1500, 1500, 1500]
        self.route._configure_return({'start_us': [1500] * 6, 'speed_us_s': 30, 'waypoints_us': [waypoint]})
        self.send('target', start)
        with self.assertRaisesRegex(ValueError, 'target to settle'):
            self.send('return_cradle')
        self.move_to(start)
        self.send('return_cradle')
        self.assertEqual(self.route.accepted, waypoint)
        for _ in range(800):
            previous = self.route.pulses(self.hardware.commanded)
            self.send('heartbeat')
            self.arm.tick(self.now)
            if self.route.return_index == 1:
                self.assertEqual(previous, waypoint)
                self.assertEqual(self.route.accepted, [1500] * 6)
                break
        else:
            self.fail('waypoint never completed')
        self.advance_cradle()

    def test_return_speed_is_capped_by_narrower_commissioned_joint_limit(self):
        self.arm.config['max_velocity_rad_s'][0] = 12
        self.route._configure_return({'speed_us_s': 50})
        self.ready()
        self.send('enable')
        self.move_to([1550, 1500, 1500, 1500, 1500, 1500])
        self.send('return_cradle')
        self.advance_cradle()

    def test_stop_hold_interrupts_and_retains_last_commanded_pulses(self):
        self.ready()
        self.send('enable')
        self.move_to([1560, 1470, 1540, 1520, 1500, 1460])
        self.send('return_cradle')
        self.send('heartbeat')
        self.arm.tick(self.now)
        with self.assertRaisesRegex(ValueError, 'before changing targets'):
            self.send('target', [1500] * 6)
        self.arm.stop()
        before = list(self.hardware.commanded)
        self.arm.tick(self.now + .8)
        self.assertEqual(before, self.hardware.commanded)
        self.assertTrue(self.hardware.outputs_enabled)
        self.assertEqual(self.route.snapshot(self.arm.snapshot())['cradle_return_state'], 'interrupted')

    def test_watchdog_interruption_retains_pwm_without_starting_next_waypoint(self):
        self.ready()
        self.send('enable')
        self.move_to([1540, 1470, 1530, 1500, 1500, 1500])
        self.route._configure_return({'start_us': [1540, 1470, 1530, 1500, 1500, 1500],
                                      'waypoints_us': [[1540, 1500, 1530, 1500, 1500, 1500]]})
        self.send('return_cradle')
        self.send('heartbeat')
        self.arm.tick(self.now)
        before = list(self.hardware.commanded)
        self.arm.tick(self.now + .55)
        feedback = self.route.snapshot(self.arm.snapshot())
        self.assertEqual(self.arm.state, State.READY)
        self.assertEqual(feedback['cradle_return_state'], 'interrupted')
        self.assertEqual(self.route.return_index, 0)
        self.assertEqual(before, self.hardware.commanded)
        self.assertTrue(self.hardware.outputs_enabled)

    def test_return_plan_edit_does_not_invalidate_actuator_evidence(self):
        data = json.loads(self.template.read_text())
        fingerprint = commissioning_fingerprint(data)
        data['return_path'] = {'start_us': [1500] * 6, 'waypoints_us': []}
        self.assertEqual(fingerprint, commissioning_fingerprint(data))

    def test_bad_return_path_leaves_sliders_available_and_real_requires_confirmation(self):
        self.ready()
        self.send('enable')
        self.route._configure_return({'start_us': [1500] * 6, 'waypoints_us': [[1501] * 6]})
        with self.assertRaisesRegex(ValueError, 'return waypoint 1'):
            self.send('return_cradle')
        self.send('target', [1500] * 6)
        self.route.return_plan_error = ''
        self.route._configure_return({'start_us': [1500] * 6, 'waypoints_us': []})
        # Test the real consent branch against the already opened fake hardware.
        with patch.object(self.hardware, 'mock', False):
            with self.assertRaisesRegex(ValueError, 'Confirm physical clearance'):
                self.send('return_cradle')
            self.send('return_cradle', return_confirmed=True)
            self.advance_cradle()
        self.assertEqual(self.arm.state, State.TELEOPERATION)

    @staticmethod
    def cad_geometry():
        repo = Path(__file__).resolve().parents[5]
        cad = repo / 'TwinSight_dev_v1_unity/Assets/RoboticArmCAD'
        wrapper = (cad / 'ArmIntegrationTwin.prefab').read_text()
        model = (cad / 'TwinSightRoboticArm.prefab').read_text()

        def coordinates(text, field):
            value = re.search(rf'{field}: \{{([^}}]+)', text)[1]
            return [float(entry.split(': ')[1]) for entry in value.split(', ')]

        def child_transform(wrapper_id):
            nested = re.search(rf'^--- !u!4 &{wrapper_id} stripped\n.*?fileID: (\d+)', wrapper, re.M | re.S)[1]
            return re.search(rf'^--- !u!4 &{nested}\n(.*?)(?=^---|\Z)', model, re.M | re.S)[1]

        joints = []
        for entry in wrapper.split('  - jointName:')[1:]:
            pivot = re.search(r'pivot: \{fileID: (\d+)', entry)[1]
            rate = float(re.search(r'degreesPerUs: (\S+)', entry)[1])
            sign = 1 if 'increasingPulseClockwise: 1' in entry else -1
            offset = re.search(r'angularOffsetDegrees: (\S+)', entry)
            joints.append(dict(centre=coordinates(child_transform(pivot), 'm_LocalPosition'),
                               axis=coordinates(entry, 'localAxis'), cradle=coordinates(entry, 'cradleLocalRotation'),
                               rate=sign*rate, offset=float(offset[1]) if offset else 0))
        tool = re.search(r'^  toolTip: \{fileID: (\d+)', wrapper, re.M)[1]
        return json.dumps(dict(version=1, joints=joints, tool=coordinates(child_transform(tool), 'm_LocalPosition')))

    def test_cartesian_fk_and_quantized_ik_match_cad(self):
        geometry = Geometry(self.cad_geometry())
        self.assertEqual(geometry.position([1500]*6), geometry.position([1500]*5 + [1000]))
        for pulses, expected in (([1500]*6, (.3366974, -.016, .1614401)),
                                 ([1700, 1400, 1600, 1600, 1400, 1400], (.2987183, -.1169258, .1431903))):
            self.assertLess(math.dist(geometry.position(pulses), expected), 1e-6)
        seed = [1450, 1250, 1750, 1700, 1500, 1300]
        limits = list(PULSE_BOUNDS)
        limits[0] = (1430, 1500)
        start = geometry.position(seed)
        self.assertIsNone(geometry.solve(seed, start, limits, self.timing, .015, 30, .005))
        for axis in range(3):
            for direction in (-1, 1):
                target = list(start)
                target[axis] += direction*.005
                solution = geometry.solve(seed, target, limits, self.timing, .015, 30, .005)
                self.assertEqual(solution['pulse_us'][3:], seed[3:])
                self.assertLessEqual(solution['residual_m'], .00225)
                for actual, (low, high) in zip(solution['effective_us'], limits):
                    self.assertTrue(low <= actual <= high)
                    self.assertAlmostEqual(actual/self.timing.tick_us, round(actual/self.timing.tick_us))
        with self.assertRaisesRegex(ValueError, 'displacement'):
            geometry.solve(seed, (2, 0, 0), limits, self.timing, .015, 30, .005)
        singular = json.loads(self.cad_geometry())
        singular['joints'][0]['centre'] = [0, 0, 0]
        singular['joints'][1]['centre'] = [0, .05, 0]
        singular['joints'][0]['cradle'] = [0, 0, 0, 1]
        singular['joints'][1]['cradle'] = [0, 0, 0, 1]
        self.assertFalse(Geometry(json.dumps(singular)).conditioned(seed))

    def test_cartesian_preview_execute_conflict_stop_and_expiration(self):
        payload = self.cad_geometry()
        geometry = Geometry(payload)
        seed = [1450, 1250, 1750, 1700, 1500, 1300]
        self.ready()
        self.send('enable')
        self.move_to(seed)
        x, y, z = geometry.position(seed)

        def preview():
            self.send('cartesian_preview', geometry=payload, seed_us=seed, target_m=[x+.005, y, z])
            report = self.route.cartesian.report
            self.assertEqual(report['state'], 'preview', report)
            self.assertEqual(self.route.pulses(self.hardware.commanded), seed)
            return report

        report = preview()
        self.route.cartesian.expires = self.now
        self.send('cartesian_execute', preview_token=report['token'])
        self.assertEqual(self.route.cartesian.report['state'], 'rejected')
        report = preview()
        self.send('target', seed)
        self.send('cartesian_execute', preview_token=report['token'])
        self.assertEqual(self.route.cartesian.report['state'], 'rejected')
        with patch.object(self.hardware, 'mock', False):
            report = preview()
            self.assertFalse(report['execution_allowed'])
            self.send('cartesian_execute', preview_token=report['token'], clearance=True)
            self.assertEqual(self.route.cartesian.report['state'], 'rejected')
            self.route.cartesian.verified_geometry = geometry.digest
            report = preview()
            self.send('cartesian_execute', preview_token=report['token'])
            self.assertEqual(self.route.cartesian.report['state'], 'rejected')
            report = preview()
            self.send('cartesian_execute', preview_token=report['token'], clearance=True)
            self.assertTrue(self.route.cartesian.moving)
            with self.assertRaisesRegex(ValueError, 'Cartesian move'):
                self.send('target', seed)
            with self.assertRaisesRegex(ValueError, 'Cartesian move'):
                self.send('return_cradle')
            self.send('heartbeat')
            self.arm.tick(self.now)
            held = list(self.hardware.commanded)
            self.arm.stop()
            self.arm.tick(self.now+.2)
            self.assertEqual(self.hardware.commanded, held)
            self.assertTrue(self.hardware.outputs_enabled)
            self.assertFalse(self.route.snapshot(self.arm.snapshot())['cartesian'].get('state'))

    def test_cartesian_rejects_invalid_stale_and_unrepresentable_targets(self):
        payload = self.cad_geometry()
        geometry = Geometry(payload)
        self.ready()
        self.send('enable')
        seed = [1500]*6
        x, y, z = geometry.position(seed)
        for values, target in (([1501]*6, [x, y, z]), (seed, [float('nan'), y, z]),
                               (seed, [x+.00001, y, z]), (seed, [x, y, z])):
            self.send('cartesian_preview', geometry=payload, seed_us=values, target_m=target)
            self.assertEqual(self.route.cartesian.report['state'], 'rejected')
            self.assertIsNone(self.arm.trajectory)
            self.assertEqual(self.route.pulses(self.hardware.commanded), seed)

    def test_cartesian_motion_completion_bounds_and_watchdog(self):
        payload = self.cad_geometry()
        geometry = Geometry(payload)
        seed = [1450, 1250, 1750, 1700, 1500, 1300]
        self.ready()
        self.send('enable')
        self.move_to(seed)
        x, y, z = geometry.position(seed)
        self.send('cartesian_preview', geometry=payload, seed_us=seed, target_m=[x+.005, y, z])
        preview = self.route.cartesian.report
        self.send('cartesian_execute', preview_token=preview['token'])
        last = list(self.hardware.commanded)
        for _ in range(200):
            before = self.arm.last_tick
            self.send('heartbeat')
            self.arm.tick(self.now)
            dt = min(self.now-before, .05)
            self.assertTrue(all(abs(a-b) <= 20*dt + 1e-8 for a, b in zip(last, self.hardware.commanded)))
            last = list(self.hardware.commanded)
            if self.route.snapshot(self.arm.snapshot())['cartesian']['state'] == 'reached':
                break
        else:
            self.fail('Cartesian move never completed')
        self.assertEqual(self.route.pulses(last), preview['pulse_us'])
        seed = preview['pulse_us']
        self.send('cartesian_preview', geometry=payload, seed_us=seed, target_m=[x, y, z])
        self.send('cartesian_execute', preview_token=self.route.cartesian.report['token'])
        self.assertTrue(self.route.cartesian.moving)
        self.arm.tick(self.now + .55)
        self.assertEqual(self.hardware.commanded, last)
        self.assertEqual(self.arm.state, State.READY)
        self.assertEqual(self.route.snapshot(self.arm.snapshot())['owner'], '')

    def test_vr_replaces_latest_target_and_holds_on_grip_release(self):
        self.ready()
        self.send('enable', owner_kind='vr')
        seed = [1500] * 6
        requested = [1600, 1400, 1600, 1600, 1600, 1400]
        with self.assertRaisesRegex(ValueError, 'no current grip'):
            self.send('vr_target', requested, clutch=1)
        with self.assertRaisesRegex(ValueError, 'no active ownership'):
            self.send('target', requested)
        self.send('vr_begin', seed)
        clutch = self.route.vr_clutch
        self.assertEqual(self.route.snapshot(self.arm.snapshot())['commanded_us'], seed)
        self.send('vr_target', requested, clutch=clutch)
        latest = [1450, 1460, 1520, 1520, 1450, 1480]
        self.send('vr_target', latest, clutch=clutch)
        self.arm.tick(self.now)
        self.assertEqual(self.route.accepted, [*latest[:5], seed[5]])
        self.assertLess(self.hardware.commanded[0], 0)
        self.assertLess(abs(self.hardware.commanded[0]), 50*.05)
        self.send('vr_hold')
        held = list(self.hardware.commanded)
        self.arm.tick(self.now+.02)
        self.assertEqual(held, self.hardware.commanded)
        self.assertTrue(self.hardware.outputs_enabled)
        with self.assertRaisesRegex(ValueError, 'no current grip'):
            self.send('vr_target', requested, clutch=clutch)
        with self.assertRaisesRegex(ValueError, 'latest settled'):
            self.send('vr_begin', seed)
        self.send('vr_begin', self.route.pulses(held))
        self.assertNotEqual(self.route.vr_clutch, clutch)

    def test_absolute_gripper_moves_without_clutch_and_expires_independently(self):
        joints, config = load_desktop_config(self.template, self.defaults, self.timing,
                                             physical_ranges=False, mock_gripper=True)
        self.hardware = ServoHardware(joints, self.timing)
        self.arm = ArmLifecycle(joints, self.hardware, config)
        self.route = DesktopPwm(self.arm, 'epoch')
        self.hardware.pulse_limits = self.route.bounds
        self.route.open_session(self.token)
        self.ready()
        cradle = [1500]*5 + [1000]
        self.assertEqual(self.route.pulses(self.hardware.commanded), cradle)
        self.assertEqual(self.route.cradle, cradle)
        self.send('enable', owner_kind='vr')

        def control(action, grip=0, pulse=1250, delta=None):
            self.now += .03
            permit = self.route.issue(self.now)['stream_window']
            self.send(action, delta, authorization=permit, clutch=grip,
                      gripper_active=True, gripper_us=pulse)
            self.arm.tick(self.now)

        with self.assertRaisesRegex(ValueError, 'calibrated pulse'):
            control('vr_gripper', pulse=1600)
        for _ in range(10):
            control('vr_gripper')
        commanded = self.route.pulses(self.hardware.commanded)
        self.assertGreater(commanded[5], 1000)
        self.assertEqual(commanded[:5], cradle[:5])
        control('vr_stream', grip=1, delta=[0]*6)
        control('vr_stream', grip=1, delta=[60, 0, 0, 0, 0, 650])
        control('vr_stream_hold', grip=1)
        spatial_hold = self.route.pulses(self.hardware.commanded)
        for _ in range(12):
            control('vr_gripper')
        commanded = self.route.pulses(self.hardware.commanded)
        self.assertEqual(commanded[:5], spatial_hold[:5])
        self.assertGreater(commanded[5], spatial_hold[5])
        self.now = self.route.gripper_until + .001
        self.send('heartbeat')
        self.arm.tick(self.now)
        self.assertEqual(self.route.pulses(self.hardware.commanded), commanded)
        self.assertTrue(self.hardware.outputs_enabled)
        self.send('return_cradle', return_confirmed=True)
        self.advance_cradle()
        self.assertEqual(self.route.pulses(self.hardware.commanded), cradle)

    def test_gripper_calibration_updates_cradle_without_affecting_wrist_review(self):
        data = json.loads(self.template.read_text())
        data.update({key: True for key in FLAGS})
        for entry in data['joints']:
            entry['verified'] = True
        data['commissioning_sha256'] = commissioning_fingerprint(data)
        data['joint_electrical'] = {'5': dict(minimum_us=1000, maximum_us=1500, source='Mock test fixture', verified=True)}
        data['vr_motion'] = {'profile': 'current', 'joint_limits': [[50, 100]]*4 + [[100, 200], [50, 100]]}
        rates = [(50, 100)]*6
        data['vr_motion']['review_sha256'] = load_vr_profile(data, rates)['review_sha256']
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'desktop_pwm.json'
            path.write_text(json.dumps(data))
            joints, config = load_desktop_config(path, self.defaults, self.timing)
            self.hardware = ServoHardware(joints, self.timing)
            self.arm = ArmLifecycle(joints, self.hardware, config)
            self.route = DesktopPwm(self.arm, 'epoch')
            self.hardware.pulse_limits = self.route.bounds
            self.route.open_session(self.token)
            self.ready()
            self.send('enable')
            with self.assertRaisesRegex(ValueError, 'channel 5'):
                self.route.validate([1500]*5 + [2500])
            self.send('cal_begin', channel=5, clearance=True)
            self.send('cal_max', channel=5, clearance=True)
            # Simulate the settled observation after the supervised steps.
            opened = [1500]*5 + [1000]
            self.hardware.write(self.route._angles(opened))
            self.arm.hold_stream()
            self.route.accepted = opened
            self.send('cal_min', channel=5, clearance=True)
            # Saving from another settled point inside the verified interval needs no repositioning.
            held = [1500]*5 + [1000.1]
            self.hardware.write(self.route._angles(held))
            self.arm.hold_stream()
            self.route.accepted = held
            self.send('cal_save_open', channel=5, clearance=True)
            self.assertEqual(self.route.cradle, opened)
            self.assertEqual(self.route.pulses(self.hardware.commanded), held)
            self.assertEqual(self.route.bounds[4], PULSE_BOUNDS[4])
            saved, config = load_desktop_config(path, self.defaults, self.timing)
            self.assertEqual(list(saved.values())[5].reference_us, 1000)
            self.assertEqual(config['profiles']['PARK'], [0]*5+[-500])
            self.assertTrue(all(config[key] for key in FLAGS))
            self.assertTrue(config['vr_profile']['approved'])

    def test_verified_travel_import_wins_over_overlay_and_rates_load_without_hash(self):
        data = json.loads(self.template.read_text())
        data.update({key: True for key in FLAGS})
        for joint in data['joints']:
            joint['verified'] = True
        data['commissioning_sha256'] = commissioning_fingerprint(data)
        data['joint_electrical'] = {
            '0': dict(minimum_us=1000, maximum_us=2800, source='test only', verified=True,
                      travel=dict(minimum_us=1050, maximum_us=2700, verified=True)),
            '5': dict(minimum_us=1000, maximum_us=1500, source='test only', verified=True,
                      travel=dict(minimum_us=1080, maximum_us=1500, verified=True))}
        data['prototype_motion'] = {'verified': False, 'joint_limits': {'1': [45, 90]}}
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'desktop_pwm.json'
            overlay = path.with_name('joint_ranges.json')
            overlay.write_text(json.dumps({'0': dict(minimum_us=1000, maximum_us=2000, review='older')}))
            path.write_text(json.dumps(data))
            joints, config = load_desktop_config(path, self.defaults, self.timing)
            route = DesktopPwm(ArmLifecycle(joints, ServoHardware(joints, self.timing), config), 'test')
            self.assertEqual(route.bounds[0], (1050, 2700))
            self.assertEqual(route.cradle[5], 1080)
            self.assertIsNone(route.prototype_motion)
            self.assertEqual(route.return_speed, 20)
            self.assertTrue(all(config[key] for key in FLAGS))
            data['prototype_motion']['verified'] = True
            path.write_text(json.dumps(data))
            joints, config = load_desktop_config(path, self.defaults, self.timing)
            self.hardware = ServoHardware(joints, self.timing)
            self.arm = ArmLifecycle(joints, self.hardware, config)
            self.route = DesktopPwm(self.arm, 'epoch')
            self.route.open_session(self.token)
            self.ready()
            self.send('enable')
            self.assertEqual(self.arm._stream.maximum_velocity, [150, 45, 150, 150, 150, 150])
            self.assertEqual(self.arm._stream.acceleration, [300, 90, 300, 300, 300, 300])
            self.assertEqual(self.route.return_speed, 60)
            self.assertEqual(self.route.return_limits()[1], (45, 90))
            data['joint_electrical']['0']['travel']['maximum_us'] = 2900
            path.write_text(json.dumps(data))
            with self.assertRaisesRegex(ValueError, 'CH0: mechanical range .* exceeds reviewed electrical'):
                load_desktop_config(path, self.defaults, self.timing)

    def test_prototype_mock_uses_requested_ranges_and_rates(self):
        joints, config = load_desktop_config(self.template, self.defaults, self.timing,
                                             physical_ranges=False, mock_gripper=True)
        route = DesktopPwm(ArmLifecycle(joints, ServoHardware(joints, self.timing), config), 'test')
        self.assertEqual(route.bounds, list(PROTOTYPE_BOUNDS))
        self.assertEqual(route.cradle, [1500]*5+[1000])
        self.assertEqual(route.prototype_motion['limits'], [(150, 300)]*6)
        self.assertEqual(route.return_speed, 60)

    def test_configure_prototype_keeps_commissioning_and_uses_both_verified_range_sources(self):
        data = json.loads(self.template.read_text())
        data.update({flag: True for flag in FLAGS})
        for entry in data['joints']:
            entry['verified'] = True
        data['commissioning_sha256'] = commissioning_fingerprint(data)
        data['joint_electrical'] = {
            '0': dict(minimum_us=1000, maximum_us=2750, source='electrical test fixture', verified=True,
                      travel=dict(minimum_us=1050, maximum_us=2650, verified=True)),
            '5': dict(minimum_us=1000, maximum_us=1500, source='electrical test fixture', verified=True),
        }
        data['prototype_motion'] = dict(verified=True, velocity_us_s=100, joint_limits={'1': [45, 90]})
        with TemporaryDirectory() as folder:
            directory = Path(folder)
            real = directory / 'desktop_pwm.json'
            mock = directory / 'mock_desktop_pwm.json'
            real.write_text(json.dumps(data))
            mock.write_text(json.dumps({**data, 'prototype_motion': {'velocity_us_s': 55}}))
            _, config, _ = read_desktop(real, self.defaults, self.timing)
            signature = config['desktop_joint_ranges'].electrical[5][2]
            overlay = directory / 'joint_ranges.json'
            overlay.write_text(json.dumps({'5': dict(minimum_us=1020, maximum_us=1500,
                                                     open_reference_us=1020, review=signature)}))
            original = [p.read_bytes() for p in (real, mock, overlay)]
            configure_prototype(directory, self.template, self.defaults, self.timing)
            self.assertEqual([p.read_bytes() for p in (real, mock, overlay)], original)

            real_candidate = directory / 'desktop_pwm.configured.json'
            mock_candidate = directory / 'mock_desktop_pwm.configured.json'
            output = json.loads(real_candidate.read_text())
            self.assertEqual(output['joints'], data['joints'])
            self.assertEqual(output['joint_electrical'], data['joint_electrical'])
            self.assertEqual(output['commissioning_sha256'], data['commissioning_sha256'])
            _, config, route = read_desktop(real_candidate, self.defaults, self.timing)
            self.assertEqual(route.bounds[0], (1050, 2650))
            self.assertEqual(route.cradle, [1500]*5+[1020])
            self.assertIsNone(route.prototype_motion)  # The previous review was only for 100 us/s.
            self.assertTrue(all(config[key] for key in FLAGS))
            report = route.snapshot(route.lifecycle.snapshot())
            self.assertTrue(report['wrist_roll_configured'])
            self.assertEqual(report['wrist_roll_gain_us_degree'], 5)
            _, config, route = read_desktop(mock_candidate, self.defaults, self.timing, mock=True)
            self.assertEqual(route.bounds, list(PROTOTYPE_BOUNDS))
            self.assertEqual(route.cradle, [1500]*5+[1000])
            self.assertEqual(route.prototype_motion['limits'], [(150, 300)]*6)
            self.assertEqual(route.return_speed, 60)

            real_candidate.unlink()
            mock_candidate.unlink()
            configure_prototype(directory, self.template, self.defaults, self.timing, confirm_rates=True)
            _, _, route = read_desktop(real_candidate, self.defaults, self.timing)
            self.assertEqual(route.prototype_motion['limits'][0], (150, 300))
            self.assertEqual(route.prototype_motion['limits'][1], (45, 90))
            real_candidate.replace(real)
            mock_candidate.unlink()
            configure_prototype(directory, self.template, self.defaults, self.timing)
            _, _, route = read_desktop(real_candidate, self.defaults, self.timing)
            self.assertTrue(route.prototype_motion['approved'])

    def test_configure_prototype_refuses_rate_confirmation_for_uncommissioned_arm(self):
        with TemporaryDirectory() as folder:
            directory = Path(folder)
            real = directory / 'desktop_pwm.json'
            shutil.copy2(self.template, real)
            with self.assertRaisesRegex(ValueError, 'requires a commissioned arm'):
                configure_prototype(directory, self.template, self.defaults, self.timing, confirm_rates=True)
            self.assertEqual(real.read_bytes(), self.template.read_bytes())

    def test_corrected_gripper_ignores_retired_upper_calibration_and_confirms_only_ch5(self):
        data = json.loads(self.template.read_text())
        data.update({flag: True for flag in FLAGS})
        for entry in data['joints']:
            entry['verified'] = True
        data['commissioning_sha256'] = commissioning_fingerprint(data)
        data['joint_electrical'] = {
            '5': dict(minimum_us=1500, maximum_us=2500, source='retired test', verified=True,
                      travel=dict(minimum_us=1500, maximum_us=2500, verified=True))}
        data['prototype_motion'] = {'verified': True, 'joint_limits': {'1': [45, 90]}}
        with TemporaryDirectory() as folder:
            directory = Path(folder)
            path = directory / 'desktop_pwm.json'
            path.write_text(json.dumps(data))
            _, _, route = read_desktop(path, self.defaults, self.timing)
            self.assertEqual(route.cradle, [1500]*6)
            self.assertEqual(route.bounds, list(PULSE_BOUNDS))
            self.assertEqual(route.gripper_open(), 1000)
            self.assertEqual(route._gripper_target({'gripper_active': True, 'gripper_us': 1250}), 1250)
            configure_prototype(directory, self.template, self.defaults, self.timing, confirm_gripper_open=True)
            candidate = directory / 'desktop_pwm.configured.json'
            self.assertEqual(json.loads(candidate.read_text())['joints'], data['joints'])
            _, config, route = read_desktop(candidate, self.defaults, self.timing)
            self.assertEqual(route.cradle, [1500]*5+[1000])
            self.assertEqual(route.bounds, list(PULSE_BOUNDS))
            self.assertEqual([route.pulses(v) for v in config['profiles'].values()], [route.cradle]*3)
            self.assertEqual(route.prototype_motion['limits'][0], (150, 300))
            self.assertEqual(route.prototype_motion['limits'][1], (45, 90))
            self.assertEqual(route.return_speed, 60)

    def test_wrist_roll_candidate_changes_only_ch4_stream_dynamics(self):
        self.arm.config['vr_profile'] = dict(name='current', approved=True,
                                             limits=[(50, 100)]*4 + [(100, 200), (50, 100)])
        self.ready()
        self.send('enable', owner_kind='vr')
        self.stream(1, [0]*6)
        for _ in range(30):
            self.stream(1, [200, 0, 0, 0, 200, 0])
            self.arm.tick(self.now)
        velocity = self.arm._stream.velocity
        self.assertAlmostEqual(velocity[0], 50)
        self.assertAlmostEqual(velocity[4], 100)
        self.assertEqual(self.arm._stream.acceleration, [100]*4 + [200, 100])
        self.assertEqual(self.route.bounds[4], PULSE_BOUNDS[4])

    def test_vr_input_watchdog_holds_even_during_command_heartbeats(self):
        self.ready()
        self.send('enable', owner_kind='vr')
        self.send('vr_begin', [1500] * 6)
        clutch = self.route.vr_clutch
        self.send('vr_target', [1600, 1500, 1500, 1500, 1500, 1500], clutch=clutch)
        self.arm.tick(self.now)
        for _ in range(16):
            self.send('heartbeat')
            self.arm.tick(self.now)
        held = list(self.hardware.commanded)
        self.assertEqual(self.route.vr_clutch, 0)
        self.send('heartbeat')
        self.arm.tick(self.now)
        self.assertEqual(self.hardware.commanded, held)
        self.assertEqual(self.arm.state, State.TELEOPERATION)
        self.arm.tick(self.now+.55)
        self.assertEqual(self.arm.state, State.READY)
        self.assertEqual(self.hardware.commanded, held)

    def test_vr_ownership_bounds_and_cradle_retains_session(self):
        self.ready()
        self.send('enable')
        with self.assertRaisesRegex(ValueError, 'explicit VR session'):
            self.send('vr_begin', [1500] * 6)
        self.arm.request('disable', self.now)
        self.route.snapshot(self.arm.snapshot())
        self.send('enable', owner_kind='vr')
        with self.assertRaisesRegex(ValueError, 'session mismatch'):
            self.send('vr_begin', [1500] * 6, token='b' * 32)
        self.send('vr_begin', [1500] * 6)
        with self.assertRaisesRegex(ValueError, 'Release the VR grip'):
            self.send('return_cradle')
        with self.assertRaisesRegex(ValueError, 'channel 1'):
            self.send('vr_target', [1500, 1550, 1500, 1500, 1500, 1500], clutch=self.route.vr_clutch)
        self.assertEqual(self.route.vr_clutch, 0)
        self.assertEqual(self.route.pulses(self.hardware.commanded), [1500] * 6)
        self.send('return_cradle')
        for _ in range(100):
            self.send('heartbeat')
            self.arm.tick(self.now)
            snapshot = self.route.snapshot(self.arm.snapshot())
            if snapshot['cradle_return_state'] == 'reached':
                break
        self.assertEqual(self.arm.state, State.TELEOPERATION)
        self.assertEqual(snapshot['owner'], self.token)
        self.send('vr_begin', self.route.cradle)
        self.assertTrue(self.hardware.outputs_enabled)

    def test_supervisor_requires_hold_between_arm_and_chassis(self):
        # Use the real chassis guard implementation without importing a ROS node.
        from controller.base_guard import BaseCommandGuard
        self.route.subsystems.chassis = BaseCommandGuard()
        self.ready()
        self.send('enable', owner_kind='vr')
        self.send('vr_begin', [1500] * 6)
        self.send('vr_target', [1600, 1450, 1550, 1550, 1450, 1450], clutch=self.route.vr_clutch)
        self.arm.tick(self.now)
        held = list(self.hardware.commanded)
        with self.assertRaisesRegex(ValueError, 'confirm ALL_HOLD'):
            self.send('drive_enable')
        self.send('all_hold')
        self.arm.tick(self.now)
        self.assertEqual(self.arm.state, State.READY)
        self.assertEqual(self.hardware.commanded, held)
        self.assertTrue(self.hardware.outputs_enabled)
        self.assertEqual(self.route.snapshot(self.arm.snapshot())['subsystems']['mode'], 'ALL_HOLD')
        self.send('drive_enable')
        self.send('drive_target', chassis_velocity=[.1, -.05, 0])
        supervisor = self.route.subsystems
        supervisor.tick(self.now, .02, self.route.arm_held_for_drive())
        self.assertGreater(supervisor.chassis.velocity[0], 0)
        with self.assertRaisesRegex(ValueError, 'Stop the chassis'):
            self.send('enable', owner_kind='vr')
        with self.assertRaisesRegex(ValueError, 'another desktop session'):
            self.route.open_session('b' * 32)
        self.send('all_hold')
        self.assertEqual(supervisor.chassis.velocity, (0., 0., 0.))
        self.assertEqual(self.hardware.commanded, held)
        self.send('enable')
        self.assertEqual(supervisor.snapshot()['mode'], 'ARM_ONLY')

    def test_supervisor_mock_drive_watchdog_and_real_default(self):
        from controller.base_guard import BaseCommandGuard
        with self.assertRaisesRegex(ValueError, 'Physical chassis drive is disabled'):
            self.send('drive_enable')
        with self.assertRaisesRegex(ValueError, 'reserved and disabled'):
            self.send('combined')
        self.route.subsystems.chassis = BaseCommandGuard()
        self.send('drive_enable')
        self.send('drive_target', chassis_velocity=[.1, 0, 0])
        self.route.subsystems.tick(self.now + .55, .02, self.route.arm_held_for_drive())
        self.assertEqual(self.route.subsystems.snapshot()['mode'], 'ALL_HOLD')
        with self.assertRaisesRegex(ValueError, 'requires explicit DRIVE_ONLY'):
            self.send('drive_target', chassis_velocity=[.1, 0, 0])
        self.now += .55
        self.send('drive_enable')
        self.send('drive_target', chassis_velocity=[.1, 0, 0])
        self.arm.fault('TEST_FAULT', 'simulated arm fault')
        self.route.subsystems.tick(self.now+.02, .02, self.route.arm_held_for_drive())
        self.assertEqual(self.route.subsystems.snapshot()['mode'], 'ALL_HOLD')
        self.assertEqual(self.route.subsystems.chassis.velocity, (0., 0., 0.))

    def test_wheel_grip_release_keeps_permission_and_stops_travel(self):
        from controller.base_guard import BaseCommandGuard
        supervisor = self.route.subsystems
        supervisor.chassis = BaseCommandGuard()
        self.send('drive_enable')
        self.send('drive_target', chassis_velocity=[.07, 0, 0])
        supervisor.tick(self.now, .08, self.route.arm_held_for_drive())
        forward = supervisor.snapshot()['chassis_distance_m']
        self.assertGreater(forward, 0)
        queued = self.route.issue(self.now)['authorization']
        self.send('drive_hold')
        self.assertEqual(supervisor.snapshot()['mode'], 'DRIVE_ONLY')
        self.assertEqual(supervisor.chassis.velocity, (0., 0., 0.))
        with self.assertRaisesRegex(ValueError, 'grant'):
            self.send('drive_target', authorization=queued, chassis_velocity=[.07, 0, 0])
        supervisor.tick(self.now, .08, self.route.arm_held_for_drive())
        self.assertEqual(supervisor.snapshot()['chassis_distance_m'], forward)
        self.send('drive_target', chassis_velocity=[-.07, 0, 0])
        supervisor.tick(self.now, .08, self.route.arm_held_for_drive())
        self.assertLess(supervisor.snapshot()['chassis_distance_m'], forward)
        self.send('drive_target', chassis_velocity=[0, 0, 0])
        self.assertEqual(supervisor.chassis.velocity, (0., 0., 0.))
        self.send('all_hold')
        self.assertEqual(supervisor.snapshot()['mode'], 'ALL_HOLD')

    def test_taught_pose_uses_settled_command_and_requires_playback_clearance(self):
        self.ready()
        self.send('enable')
        home = [1500]*6
        approach = [1540, 1470, 1530, 1500, 1500, 1500]
        with TemporaryDirectory() as directory:
            path = Path(directory)/'taught_poses.json'
            self.route.taught = TaughtPoses(self.route, path)
            self.send('teach_pose', pose_name='CRADLE')
            self.send('target', approach)
            with self.assertRaisesRegex(ValueError, 'settled'):
                self.send('teach_pose', pose_name='LEFT_APPROACH')
            self.move_to(approach)
            self.send('teach_pose', pose_name='LEFT_APPROACH')
            self.assertEqual(json.loads(path.read_text()), {'CRADLE': home, 'LEFT_APPROACH': approach})
            self.route.taught = TaughtPoses(self.route, path)
            self.move_to(home)
            with patch.object(self.hardware, 'mock', False):
                with self.assertRaisesRegex(ValueError, 'Confirm physical clearance'):
                    self.send('play_pose', pose_name='LEFT_APPROACH')
                self.send('play_pose', pose_name='LEFT_APPROACH', clearance=True)
            self.assertEqual(self.route.pulses(self.hardware.commanded), home)
            self.send('heartbeat')
            self.arm.tick(self.now)
            held = list(self.hardware.commanded)
            self.send('all_hold')
            self.arm.tick(self.now)
            self.assertEqual(self.route.taught.snapshot()['state'], 'interrupted')
            self.assertEqual(self.hardware.commanded, held)
            self.assertTrue(self.hardware.outputs_enabled)

    def test_physical_bridge_requires_supported_cradle_and_zero_before_arm_enable(self):
        from controller.base_guard import BaseCommandGuard
        class Bridge:
            def __init__(self):
                self.gate = self
                self.mode = 'arm'
                self.zero = True
                self.receiving = True
            def start_drive(self):
                self.mode, self.zero = None, False
            def confirm_hold(self):
                if self.receiving and self.zero:
                    self.mode = 'arm'
                return self.receiving and self.zero and self.mode == 'arm'
            def fresh(self):
                return self.receiving

        self.ready()
        self.route.subsystems.chassis = BaseCommandGuard()
        bridge = self.route.subsystems.mobile = Bridge()
        with self.assertRaisesRegex(ValueError, 'physically supported'):
            self.send('drive_enable')
        self.send('enable')
        self.move_to([1540, 1470, 1530, 1500, 1500, 1500])
        self.send('all_hold')
        with self.assertRaisesRegex(ValueError, 'configured cradle'):
            self.send('drive_enable', supported=True)
        self.send('enable')
        self.move_to([1500]*6)
        self.send('all_hold')
        self.send('drive_enable', supported=True)
        with self.assertRaisesRegex(ValueError, 'forward/backward'):
            self.send('drive_target', chassis_velocity=[0, .01, 0])
        self.assertFalse(self.route.subsystems.snapshot()['hold_confirmed'])
        with self.assertRaisesRegex(ValueError, 'confirm ALL_HOLD'):
            self.send('enable', owner_kind='vr')
        bridge.zero = True
        self.route.subsystems.tick(self.now, .02, self.route.arm_held_for_drive())
        self.send('enable', owner_kind='vr')
        self.assertEqual(self.route.subsystems.snapshot()['mode'], 'ARM_ONLY')
        self.send('all_hold')
        bridge.receiving = False
        self.assertFalse(self.route.subsystems.snapshot()['hold_confirmed'])
        self.assertEqual(self.route.subsystems.snapshot()['wheel_output'], 'UART acknowledgement stale')
        with self.assertRaisesRegex(ValueError, 'confirm ALL_HOLD'):
            self.send('enable', owner_kind='vr')
