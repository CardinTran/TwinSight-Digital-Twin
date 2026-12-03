"""Drive the PCA9685 using its internal clock."""

import fcntl
import math
import os
from pathlib import Path
import stat
import time

MODE1, MODE2, PRE_SCALE = 0x00, 0x01, 0xFE
LED0, ALL_LED, ALL_LED_OFF_H = 0x06, 0xFA, 0xFD
RESTART, EXTCLK, AUTO_INCREMENT, SLEEP = 0x80, 0x40, 0x20, 0x10
OCH, OUTDRV, FULL_OFF = 0x08, 0x04, 0x10
COUNTS = 4096


class HardwareError(RuntimeError):
    """The driver could not set up or update the board."""


class BusOwnership:
    """Exclusive lease for TwinSight writers in the same device namespace."""

    def __init__(self, bus_id):
        self.bus_id = bus_id
        self.path = Path(f"/dev/i2c-{bus_id}")
        self.fd = None

    def __enter__(self):
        try:
            self.fd = os.open(self.path, os.O_RDONLY | os.O_CLOEXEC)
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            self.__exit__(None, None, None)
            raise HardwareError(f"Cannot acquire exclusive ownership of {self.path}: {exc}") from exc
        return self

    def check_other_users(self):
        """Detect already-open adapter descriptors, including legacy I²C tools."""
        device = os.fstat(self.fd).st_rdev
        for process in Path("/proc").glob("[0-9]*"):
            if process.name == str(os.getpid()):
                continue
            try:
                for descriptor in (process / "fd").iterdir():
                    try:
                        info = descriptor.stat()
                    except FileNotFoundError:
                        continue
                    if stat.S_ISCHR(info.st_mode) and info.st_rdev == device:
                        raise HardwareError(f"{self.path} already open by PID {process.name}")
            except (FileNotFoundError, ProcessLookupError):
                continue
            except PermissionError as exc:
                raise HardwareError(f"Cannot inspect I²C ownership for PID {process.name}") from exc

    def __exit__(self, *_):
        if self.fd is not None:
            fd, self.fd = self.fd, None
            os.close(fd)


def check_channel(channel):
    if type(channel) is not int or not 0 <= channel < 16:
        raise ValueError("PCA9685 channel must be an integer in [0, 15]")


class PwmTiming:
    """Convert pulses using the clock estimate and the chip's rounded divider."""

    def __init__(self, frequency_hz, oscillator_hz):
        if not math.isfinite(oscillator_hz) or not 0 < oscillator_hz <= 50_000_000:
            raise ValueError("oscillator_hz must be positive and at most 50 MHz")
        if not math.isfinite(frequency_hz) or not 0 < frequency_hz <= oscillator_hz:
            raise ValueError("pwm_frequency_hz must be finite and positive")
        divider = oscillator_hz / COUNTS / frequency_hz
        if not 3.5 <= divider < 256.5:
            raise ValueError("PWM frequency is outside the PCA9685 prescaler range")
        self.prescale = math.floor(divider + 0.5) - 1
        self.tick_us = (self.prescale + 1) * 1_000_000 / oscillator_hz
        self.actual_hz = 1_000_000 / (COUNTS * self.tick_us)

    def count_bounds(self, minimum_us, maximum_us):
        if not (math.isfinite(minimum_us) and math.isfinite(maximum_us)
                and 0 < minimum_us < maximum_us < COUNTS * self.tick_us):
            raise ValueError("pulse limits must fit inside one PWM period")
        low = max(1, math.ceil(minimum_us / self.tick_us))
        high = min(COUNTS - 1, math.floor(maximum_us / self.tick_us))
        if low > high:
            raise ValueError("pulse limits contain no representable PWM count")
        return low, high

    def pulse_to_count(self, pulse_us, minimum_us, maximum_us):
        low, high = self.count_bounds(minimum_us, maximum_us)
        if not math.isfinite(pulse_us) or not minimum_us <= pulse_us <= maximum_us:
            raise ValueError("pulse is outside the configured electrical limits")
        count = math.floor(pulse_us / self.tick_us + 0.5)
        return min(high, max(low, count))


class PCA9685:
    def __init__(self, bus_id, address, timing, *, bus_factory=None, ownership=None):
        if type(bus_id) is not int or bus_id < 0:
            raise ValueError("i2c_bus must be a nonnegative integer")
        if type(address) is not int or not 0x08 <= address <= 0x77:
            raise ValueError("i2c_address must be an unreserved 7-bit address")
        self.address = address
        self.timing = timing
        self.bus = None
        self.ownership = None
        try:
            if bus_factory is None:
                from smbus2 import SMBus
                bus_factory = SMBus
                if ownership is None:
                    self.ownership = BusOwnership(bus_id)
                    self.ownership.__enter__()
                elif ownership.bus_id != bus_id or ownership.fd is None:
                    raise HardwareError("invalid adapter ownership")
            self.bus = bus_factory(bus_id)
            self._initialize()
        except (ImportError, HardwareError, OSError) as exc:
            try:
                self.close()
            except HardwareError as close_exc:
                raise HardwareError(
                    f"I²C bus {bus_id}, address 0x{address:02x}: {exc}; {close_exc}"
                ) from exc
            raise HardwareError(f"I²C bus {bus_id}, address 0x{address:02x}: {exc}") from exc

    def _initialize(self):
        mode1 = self.bus.read_byte_data(self.address, MODE1)
        mode2 = self.bus.read_byte_data(self.address, MODE2)
        if mode1 & EXTCLK:
            raise HardwareError("external clock is active. Restore the internal clock with a safe power cycle")

        # Turn outputs off before changing modes. Keep OE disabled externally at startup.
        self.bus.write_byte_data(self.address, MODE2, mode2 & ~OCH)
        self.bus.write_byte_data(self.address, ALL_LED_OFF_H, FULL_OFF)
        # Use this board's own address and apply updates at I²C STOP.
        # Drive active-high signals and pull them low when OE disables outputs.
        self.bus.write_byte_data(self.address, MODE1, AUTO_INCREMENT | SLEEP)
        self.bus.write_byte_data(self.address, MODE2, OUTDRV)
        self.bus.write_byte_data(self.address, PRE_SCALE, self.timing.prescale)
        self.bus.write_byte_data(self.address, MODE1, AUTO_INCREMENT)
        time.sleep(0.0005)
        # Keep outputs off after waking so the board cannot resume its old pulses.
        self.disable_all()

    def _write(self, register, values):
        if self.bus is None:
            raise HardwareError("PCA9685 bus is closed")
        try:
            self.bus.write_i2c_block_data(self.address, register, values)
        except OSError as exc:
            raise HardwareError(f"PCA9685 0x{self.address:02x} register 0x{register:02x}: {exc}") from exc

    def set_pulse_us(self, channel, pulse_us, minimum_us, maximum_us):
        check_channel(channel)
        count = self.timing.pulse_to_count(pulse_us, minimum_us, maximum_us)
        # Send all four bytes together so the chip applies the pulse at once.
        self._write(LED0 + 4 * channel, [0, 0, count & 0xFF, count >> 8])

    def disable_channel(self, channel):
        check_channel(channel)
        self._write(LED0 + 4 * channel, [0, 0, 0, FULL_OFF])

    def disable_all(self):
        self._write(ALL_LED, [0, 0, 0, FULL_OFF])

    def close(self):
        # PWM stays in its last state after the bus closes.
        try:
            if self.bus is not None:
                bus, self.bus = self.bus, None
                bus.close()
        except OSError as exc:
            raise HardwareError(f"could not close PCA9685 I²C bus: {exc}") from exc
        finally:
            if self.ownership is not None:
                ownership, self.ownership = self.ownership, None
                ownership.__exit__(None, None, None)
