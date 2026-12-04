"""Exercise the output lock without a ROS graph or UART device."""
import os
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

from ros_robot_controller.wheel_interlock import WheelGate, WheelLink


class WheelLinkTests(unittest.TestCase):
    def test_authenticated_forward_reverse_and_zero_use_stm32_duty_frames(self):
        # Board.__init__ is deliberately bypassed. No UART device is opened.
        with patch.dict(sys.modules, {'serial': ModuleType('serial')}):
            from ros_robot_controller.ros_robot_controller_sdk import Board
        board = Board.__new__(Board)
        frames = []
        board.port = SimpleNamespace(write=frames.append)
        sender, receiver = WheelLink('12'*32), WheelLink('12'*32)
        for duties in ([-12.5, 12.5, -12.5, 12.5], [12.5, -12.5, 12.5, -12.5], [0, 0, 0, 0]):
            admitted = receiver.receive('drive', sender.send('drive', duties))
            board.set_motor_duty([[i + 1, duty] for i, duty in enumerate(admitted)])
            frame = frames[-1]
            self.assertEqual(frame[:6], bytes([0xAA, 0x55, 3, 22, 5, 4]))
            self.assertEqual(list(struct.iter_unpack('<Bf', frame[6:-1])), list(enumerate(duties)))

    def test_authenticated_receiver_rejects_replay_wrong_channel_and_forgery(self):
        key = '12'*32
        sender, receiver = WheelLink(key), WheelLink(key)
        packet = sender.send('drive', [10, 10, -10, -10])
        with self.assertRaisesRegex(ValueError, 'replayed'):
            receiver.receive('ack', packet)
        self.assertEqual(receiver.receive('drive', packet), [10, 10, -10, -10])
        with self.assertRaisesRegex(ValueError, 'replayed'):
            receiver.receive('drive', packet)
        with self.assertRaisesRegex(ValueError, 'Unauthenticated'):
            receiver.receive('drive', packet[:-1] + '0')
        with self.assertRaisesRegex(ValueError, 'limits'):
            WheelLink(key, duty_limit=50).receive('drive', sender.send('drive', [51, 50, 50, 50]))
        self.assertEqual(receiver.receive('drive', sender.send('drive', [-100, 100, -100, 100])),
                         [-100, 100, -100, 100])
        with patch('ros_robot_controller.wheel_interlock.time.monotonic_ns', return_value=1_000_000_000):
            old = sender.send('ack', True)
        with patch('ros_robot_controller.wheel_interlock.time.monotonic_ns', return_value=1_200_000_000):
            with self.assertRaisesRegex(ValueError, 'Stale'):
                receiver.receive('ack', old)


@unittest.skipUnless(os.name == 'posix' and Path('/proc').exists(), 'Linux flock hardware gate')
class WheelGateTests(unittest.TestCase):
    def test_wheel_owner_and_unknown_last_write_block_arm(self):
        with TemporaryDirectory() as directory:
            path = Path(directory)/'wheels.lock'
            motor = WheelGate(path)
            arm = WheelGate(path)
            try:
                self.assertTrue(motor.acquire())
                motor.mark(True)
                self.assertFalse(arm.acquire(arm=True))
                motor.release()
                self.assertFalse(arm.acquire(arm=True))
                self.assertTrue(motor.acquire())
                motor.mark(False)
                motor.release()
                self.assertTrue(arm.acquire(arm=True))
                self.assertFalse(motor.acquire())
            finally:
                arm.close()
                motor.close()
