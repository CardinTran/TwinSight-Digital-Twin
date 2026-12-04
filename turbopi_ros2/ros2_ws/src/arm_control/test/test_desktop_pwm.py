"""Exercise the desktop route through the actual lifecycle and mock PWM writer."""
from pathlib import Path
import unittest

from arm_control.calibration import load_calibration
from arm_control.desktop_pwm import DesktopPwm, PULSE_BOUNDS, mock_joints
from arm_control.hardware import ServoHardware
from arm_control.lifecycle import ArmLifecycle, State, load_lifecycle_config
from arm_control.pca9685_driver import PwmTiming


class DesktopTests(unittest.TestCase):
    def setUp(self):
        directory = Path(__file__).resolve().parents[1] / 'config'
        timing = PwmTiming(50, 25_000_000)
        base = load_calibration(directory / 'arm_calibration.yaml', timing)
        config = load_lifecycle_config(directory / 'arm_lifecycle.simulation.json', base)
        config['profiles'] = {name: [0.] * 6 for name in config['profiles']}
        joints = mock_joints(base)
        self.hardware = ServoHardware(joints, timing, mock=True)
        self.arm = ArmLifecycle(joints, self.hardware, config)
        self.route = DesktopPwm(self.arm, 'epoch')
        self.hardware.pulse_limits = self.route.bounds
        self.now = 0.0
        self.boundary = 9_000_000_000
        self.token = 'a' * 32

    def ready(self):
        self.arm.request('confirm_parked', self.now)
        self.arm.request('initialize', self.now)
        for _ in range(80):
            self.now += .02
            self.arm.heartbeat(self.now)
            self.arm.tick(self.now)
        self.assertEqual(self.arm.state, State.READY)

    def send(self, action, pulse=None, token=None, stamp=None, epoch='epoch'):
        self.now += .02
        wall = 10_000_000_000 + round(self.now * 1e9)
        stamp = wall - 1_000_000 if stamp is None else stamp
        sec, nano = divmod(stamp, 1_000_000_000)
        return self.route.receive(dict(action=action, session=token or self.token,
                                       epoch=epoch, sec=sec, nanosec=nano, pulse_us=pulse),
                                  self.now, wall, self.boundary)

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

    def test_owner_epoch_and_timestamp_replay(self):
        self.ready()
        self.send('enable')
        pulse = [1500] * 6
        with self.assertRaisesRegex(ValueError, 'ownership'):
            self.send('target', pulse, token='b' * 32)
        with self.assertRaisesRegex(ValueError, 'epoch'):
            self.send('target', pulse, epoch='old')
        with self.assertRaisesRegex(ValueError, 'duplicate or out-of-order'):
            self.send('target', pulse, stamp=self.route.last_stamp)
        self.assertEqual(self.arm.state, State.TELEOPERATION)

    def test_bad_target_faults_and_watchdog_holds_on_disconnect(self):
        self.ready()
        self.send('enable')
        with self.assertRaisesRegex(ValueError, 'channel 1'):
            self.send('target', [1500, 1501, 1500, 1500, 1500, 1500])
        self.assertEqual(self.arm.fault_code, 'INVALID_PWM')
        self.assertTrue(self.hardware.outputs_enabled)

    def test_disconnect_requires_new_session_and_rejects_pre_enable_packet(self):
        self.ready()
        self.send('enable')
        self.send('target', [1500] * 6)
        queued_stamp = self.route.last_stamp
        self.now += .55
        self.arm.tick(self.now)
        self.assertEqual(self.arm.state, State.FAULT)
        self.assertIn('watchdog', self.arm.fault_reason)
        self.assertTrue(self.hardware.outputs_enabled)
        self.assertEqual(self.route.snapshot(self.arm.snapshot())['owner'], '')
        self.boundary = 10_000_000_000 + round(self.now * 1e9)
        with self.assertRaises(ValueError):
            self.send('target', [1500] * 6, stamp=queued_stamp)
