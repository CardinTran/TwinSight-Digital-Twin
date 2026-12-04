import math
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from controller.base_guard import BaseCommandGuard


class BaseGuardTests(unittest.TestCase):
    def setUp(self):
        self.guard = BaseCommandGuard()

    def test_supervised_mixer_uses_factory_motor_ids_and_proportional_duty(self):
        class Node:
            def __init__(self, name):
                pass

            def declare_parameter(self, name, value):
                return SimpleNamespace(value=value)

        modules = {
            'rclpy': SimpleNamespace(), 'rclpy.node': SimpleNamespace(Node=Node),
            'geometry_msgs.msg': SimpleNamespace(Twist=object, TwistStamped=object),
            'std_msgs.msg': SimpleNamespace(String=object),
            'std_srvs.srv': SimpleNamespace(SetBool=object, Trigger=object),
            'ros_robot_controller_msgs.msg': SimpleNamespace(
                MotorSpeedControl=SimpleNamespace, MotorsSpeedControl=SimpleNamespace),
        }
        with patch.dict(sys.modules, modules):
            from controller.mecanum import MecanumChassis
            for cap in (50, 100):
                mixer = MecanumChassis(max_linear_speed=.10, supervised=True, duty_limit_pct=cap)
                for joystick in (-1, -.5, 0, .5, 1):
                    message = mixer.set_velocity(mixer.guard.maximum[0] * joystick, 0, 0)
                    self.assertEqual([motor.id for motor in message.data], [1, 2, 3, 4])
                    for motor, direction in zip(message.data, (-1, 1, -1, 1)):
                        self.assertAlmostEqual(motor.speed, direction * cap * joystick)

    def test_disabled_start_and_explicit_enable(self):
        with self.assertRaises(ValueError):
            self.guard.command((.1, 0, 0), 0, 10.1, 10.1)
        self.guard.enable(True, 0, 10)
        self.guard.command((.1, .1, .2), .1, 10.1, 10.1)
        speed = self.guard.tick(.2, .1)
        self.assertAlmostEqual(speed[0], .05)
        self.assertAlmostEqual(speed[1], .05)
        self.assertAlmostEqual(speed[2], .1)

    def test_watchdog_stop_and_reconnect_cannot_resume(self):
        self.guard.enable(True, 0, 10)
        self.guard.command((.1, 0, 0), .1, 10.1, 10.1)
        self.assertEqual(self.guard.tick(.6, .1), (0, 0, 0))
        with self.assertRaises(ValueError):
            self.guard.command((.1, 0, 0), .7, 10.7, 10.7)
        self.guard.enable(True, .8, 10.8)
        self.guard.command((.1, 0, 0), .9, 10.9, 10.9)
        self.assertGreater(self.guard.tick(1.0, .1)[0], 0)

    def test_invalid_commands_stop_and_latch(self):
        for values, stamp in (((math.nan, 0, 0), 10.1), ((1, 0, 0), 10.1), ((.1, 0, 0), 9.9), ((.1, 0, 0), 11)):
            self.guard.enable(True, 0, 10)
            with self.assertRaises(ValueError):
                self.guard.command(values, .1, 10.1, stamp)
            self.assertFalse(self.guard.enabled)

    def test_duplicate_stamp_rejected_and_stop_clears_motion(self):
        self.guard.enable(True, 0, 10)
        self.guard.command((.1, 0, 0), .1, 10.1, 10.1)
        with self.assertRaises(ValueError):
            self.guard.command((.1, 0, 0), .2, 10.2, 10.1)
        self.assertEqual(self.guard.tick(.3, .1), (0, 0, 0))

    def test_exact_limits_accepted_but_float32_roundup_and_clock_skew_stop(self):
        self.guard.enable(True, 0, 10)
        self.guard.command((.3, -.2, 1.0), .1, 10.1, 10.1)
        with self.assertRaisesRegex(ValueError, "forward velocity"):
            self.guard.command((.30000001192092896, 0, 0), .2, 10.2, 10.2)
        self.assertFalse(self.guard.enabled)
        for stamp, reason in ((10.19, "enable boundary"), (10.31, "ahead of Pi UTC")):
            self.guard.enable(True, .2, 10.2)
            with self.assertRaisesRegex(ValueError, reason):
                self.guard.command((0, 0, 0), .3, 10.3, stamp)
            self.assertFalse(self.guard.enabled)
