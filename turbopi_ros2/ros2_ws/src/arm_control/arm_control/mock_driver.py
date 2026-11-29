"""Keep track of requested pulses and which outputs are on."""

from .pca9685_driver import HardwareError, check_channel


class MockDriver:
    def __init__(self, timing):
        self.timing = timing
        self.last_pulse_us = {}
        self.enabled_channels = set()
        self.closed = False

    def set_pulse_us(self, channel, pulse_us, minimum_us, maximum_us):
        self._check_open()
        check_channel(channel)
        self.timing.pulse_to_count(pulse_us, minimum_us, maximum_us)
        self.last_pulse_us[channel] = pulse_us
        self.enabled_channels.add(channel)

    def disable_channel(self, channel):
        self._check_open()
        check_channel(channel)
        self.enabled_channels.discard(channel)

    def disable_all(self):
        self._check_open()
        self.enabled_channels.clear()

    def close(self):
        self.closed = True

    def _check_open(self):
        if self.closed:
            raise HardwareError("mock PCA9685 is closed")
