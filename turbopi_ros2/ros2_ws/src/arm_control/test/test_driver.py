import unittest
from unittest.mock import patch

from arm_control.mock_driver import MockDriver
from arm_control.pca9685_driver import (
    ALL_LED, ALL_LED_OFF_H, AUTO_INCREMENT, EXTCLK, FULL_OFF, HardwareError,
    LED0, MODE1, MODE2, OCH, OUTDRV, PCA9685, PRE_SCALE, PwmTiming, RESTART, SLEEP,
)


class FakeBus:
    def __init__(self, mode1=1, mode2=OUTDRV | OCH):
        self.registers = {MODE1: mode1, MODE2: mode2}
        self.transactions = []
        self.fail_register = None
        self.closed = False

    def read_byte_data(self, address, register):
        return self.registers[register]

    def write_byte_data(self, address, register, value):
        self.write_i2c_block_data(address, register, [value])

    def write_i2c_block_data(self, address, register, values):
        if register == self.fail_register:
            raise OSError("injected I²C failure")
        self.transactions.append((address, register, list(values)))

    def close(self):
        self.closed = True


class DriverTests(unittest.TestCase):
    def setUp(self):
        self.timing = PwmTiming(50, 25_000_000)
        self.bus = FakeBus(mode1=RESTART | SLEEP | 1)

    def test_timing_and_nominal_count(self):
        self.assertEqual(self.timing.prescale, 121)
        self.assertAlmostEqual(self.timing.actual_hz, 50.028817, places=5)
        self.assertEqual(self.timing.pulse_to_count(1500, 1300, 1700), 307)
        self.assertEqual(self.timing.pulse_to_count(1300, 1300, 1700), 267)
        self.assertEqual(self.timing.pulse_to_count(1700, 1300, 1700), 348)

    def test_invalid_pwm_timing_and_electrical_bounds(self):
        for frequency in (float("nan"), -1, 0, 1e-300, 2000):
            with self.subTest(frequency=frequency), self.assertRaises(ValueError):
                PwmTiming(frequency, 25_000_000)
        for limits in ((-10, 2000), (1600, 1000), (1000, 20001), (1500, 1500.1)):
            with self.subTest(limits=limits), self.assertRaises(ValueError):
                self.timing.count_bounds(*limits)
        with self.assertRaises(ValueError):
            self.timing.pulse_to_count(2000, 1300, 1700)

    @patch("arm_control.pca9685_driver.time.sleep")
    def test_initialize_off_then_sleep_prescale_wake_and_off(self, sleep):
        driver = PCA9685(1, 0x40, self.timing, bus_factory=lambda bus: self.bus)
        expected = [
            (MODE2, [OUTDRV]),
            (ALL_LED_OFF_H, [FULL_OFF]),
            (MODE1, [AUTO_INCREMENT | SLEEP]),
            (MODE2, [OUTDRV]),
            (PRE_SCALE, [121]),
            (MODE1, [AUTO_INCREMENT]),
            (ALL_LED, [0, 0, 0, FULL_OFF]),
        ]
        self.assertEqual(self.bus.transactions, [(0x40, r, v) for r, v in expected])
        sleep.assert_called_once_with(0.0005)
        driver.close()
        driver.close()
        self.assertTrue(self.bus.closed)
        self.assertEqual(len(self.bus.transactions), len(expected))

    def test_atomic_per_channel_write_and_disable(self):
        driver = PCA9685(1, 0x40, self.timing, bus_factory=lambda bus: self.bus)
        driver.set_pulse_us(5, 1500, 1300, 1700)
        driver.disable_channel(5)
        driver.disable_all()
        self.assertEqual(self.bus.transactions[-3:], [
            (0x40, LED0 + 20, [0, 0, 51, 1]),
            (0x40, LED0 + 20, [0, 0, 0, FULL_OFF]),
            (0x40, ALL_LED, [0, 0, 0, FULL_OFF]),
        ])
        with self.assertRaises(ValueError):
            driver.disable_channel(16)

    def test_startup_io_failure_closes_bus(self):
        self.bus.fail_register = PRE_SCALE
        with self.assertRaisesRegex(HardwareError, "bus 1.*0x40.*injected"):
            PCA9685(1, 0x40, self.timing, bus_factory=lambda bus: self.bus)
        self.assertTrue(self.bus.closed)

    def test_startup_external_clock_refuses_configuration(self):
        self.bus.registers[MODE1] = EXTCLK
        with self.assertRaisesRegex(HardwareError, "external clock"):
            PCA9685(1, 0x40, self.timing, bus_factory=lambda bus: self.bus)
        self.assertTrue(self.bus.closed)
        self.assertEqual(self.bus.transactions, [])

    def test_write_failure_is_reported(self):
        driver = PCA9685(1, 0x40, self.timing, bus_factory=lambda bus: self.bus)
        self.bus.fail_register = LED0
        with self.assertRaisesRegex(HardwareError, "register 0x06.*injected"):
            driver.set_pulse_us(0, 1500, 1300, 1700)

    def test_mock_tracks_pulse_and_output_state(self):
        driver = MockDriver(self.timing)
        driver.set_pulse_us(0, 1500, 1300, 1700)
        driver.set_pulse_us(5, 1550, 1300, 1700)
        self.assertEqual(driver.enabled_channels, {0, 5})
        driver.disable_channel(0)
        self.assertEqual(driver.enabled_channels, {5})
        driver.disable_all()
        self.assertEqual(driver.enabled_channels, set())
        self.assertEqual(driver.last_pulse_us, {0: 1500, 5: 1550})
        driver.close()
        with self.assertRaises(HardwareError):
            driver.disable_all()
