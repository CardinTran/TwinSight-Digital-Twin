"""Jog one unloaded servo in pulse widths, with no ROS or joint calibration."""

import argparse

from .motion import DEFAULTS
from .pca9685_driver import HardwareError, PCA9685, PwmTiming, check_channel


STEP_US = 5
WINDOW_US = 50


def jog(channel, center_us, bus, address, timing):
    check_channel(channel)
    minimum_us = center_us - WINDOW_US
    maximum_us = center_us + WINDOW_US
    timing.pulse_to_count(center_us, minimum_us, maximum_us)

    print(f"Channel {channel}, {timing.actual_hz:.2f} Hz, centered at {center_us:g} µs.")
    print("Stop the arm controller. Support the arm and connect only one unloaded servo.")
    print("Use a separate regulated servo supply with common ground and a physical cutoff.")
    print("Opening the PCA9685 turns off PWM on all channels before applying the center pulse.")
    if input("Type APPLY to start, or press Enter to exit: ") != "APPLY":
        return

    driver = PCA9685(bus, address, timing)
    try:
        pulse = center_us
        driver.set_pulse_us(channel, pulse, minimum_us, maximum_us)
        while True:
            key = input(f"{pulse:g} µs | + or - to jog, Enter to turn PWM off: ").strip()
            if not key:
                return
            if key not in ("+", "-"):
                print("Enter + or - to jog.")
                continue
            target = pulse + (STEP_US if key == "+" else -STEP_US)
            if not minimum_us <= target <= maximum_us:
                print(f"Jog limit reached ({minimum_us:g}–{maximum_us:g} µs).")
                continue
            driver.set_pulse_us(channel, target, minimum_us, maximum_us)
            pulse = target
    finally:
        try:
            driver.disable_all()
        finally:
            driver.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--channel", type=int, required=True, help="PCA9685 output (0–15)")
    parser.add_argument("--center-us", type=float, required=True,
                        help="documented neutral pulse of the connected servo in microseconds")
    parser.add_argument("--i2c-bus", type=int, default=DEFAULTS["i2c_bus"])
    parser.add_argument("--i2c-address", type=lambda value: int(value, 0),
                        default=DEFAULTS["i2c_address"])
    parser.add_argument("--pwm-frequency-hz", type=float, default=DEFAULTS["pwm_frequency_hz"])
    parser.add_argument("--oscillator-hz", type=float, default=DEFAULTS["oscillator_hz"])
    args = parser.parse_args()

    try:
        timing = PwmTiming(args.pwm_frequency_hz, args.oscillator_hz)
        jog(args.channel, args.center_us, args.i2c_bus, args.i2c_address, timing)
    except (KeyboardInterrupt, EOFError):
        print()
    except ValueError as exc:
        parser.error(str(exc))
    except HardwareError as exc:
        parser.exit(1, f"{exc}\nCheck the hardware and use the physical cutoff if PWM remains active.\n")


if __name__ == "__main__":
    main()
