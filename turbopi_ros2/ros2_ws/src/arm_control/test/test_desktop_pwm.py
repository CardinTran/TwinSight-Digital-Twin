"""Exercise the desktop route through the actual lifecycle and mock PWM writer."""
from pathlib import Path
from tempfile import TemporaryDirectory
import json
import shutil
import unittest
from unittest.mock import MagicMock

from arm_control.calibration import load_calibration
from arm_control.desktop_cli import migrate
from arm_control.desktop_config import load_desktop_config, probe_pca, PULSE_BOUNDS, FLAGS, commissioning_fingerprint
from arm_control.desktop_pwm import DesktopPwm
from arm_control.hardware import ServoHardware
from arm_control.lifecycle import ArmLifecycle, State, load_lifecycle_config
from arm_control.pca9685_driver import PwmTiming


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

    def send(self, action, pulse=None, token=None, authorization=None, epoch='epoch',
             sequence=None, supported=False):
        self.now += .02
        self.seq += 1
        if authorization is None:
            authorization = self.route.issue(self.now - .01)['authorization']
        return self.route.receive(dict(version=2, action=action, session=token or self.token,
                                       epoch=epoch, sequence=self.seq if sequence is None else sequence,
                                       authorization=authorization, pulse_us=pulse, supported=supported),
                                  self.now)

    def test_opening_inactive_and_invalid_enable(self):
        self.assertIsNone(self.hardware.driver)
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
        self.send('target', [1500] * 6)
        queued = self.route.issue(self.now)['authorization']
        self.now += .55
        self.arm.tick(self.now)
        self.assertEqual(self.arm.state, State.FAULT)
        self.assertIn('watchdog', self.arm.fault_reason)
        self.assertTrue(self.hardware.outputs_enabled)
        self.assertEqual(self.route.snapshot(self.arm.snapshot())['owner'], '')
        with self.assertRaises(ValueError):
            self.send('target', [1500] * 6, authorization=queued)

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
