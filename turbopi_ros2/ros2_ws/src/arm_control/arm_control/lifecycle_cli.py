"""Hardware-free lifecycle demonstration. Does not import ROS or open I2C."""
import argparse
import json
from pathlib import Path
from .calibration import load_calibration
from .hardware import ServoHardware
from .lifecycle import ArmLifecycle, State, load_lifecycle_config
from .pca9685_driver import PwmTiming


def configuration_directory():
    source = Path(__file__).resolve().parents[1] / 'config'
    if source.is_dir():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('arm_control')) / 'config'


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path)
    parser.add_argument('--calibration', type=Path)
    options = parser.parse_args(args)
    directory = configuration_directory()
    timing = PwmTiming(50, 25_000_000)
    joints = load_calibration(options.calibration or directory/'arm_calibration.yaml', timing)
    config = load_lifecycle_config(options.config or directory/'arm_lifecycle.simulation.json', joints)
    hardware = ServoHardware(joints, timing, mock=True)
    controller = ArmLifecycle(joints, hardware, config)
    now = 0.0

    def show():
        print(json.dumps(controller.snapshot(), allow_nan=False))

    def until(predicate):
        nonlocal now
        for unused in range(2000):
            now += .02
            controller.heartbeat(now)
            controller.tick(now)
            if controller.state == State.FAULT:
                raise RuntimeError(controller.fault_reason)
            if predicate():
                show()
                return
        raise RuntimeError('simulation did not complete within 40 seconds')

    show()
    controller.request('confirm_parked', now)
    controller.request('initialize', now)
    until(lambda: controller.state == State.READY)
    controller.request('enable', now)
    for unused in range(50):
        now += .02
        controller.command(list(joints), config['profiles']['TEST'], now)
        controller.tick(now)
    show()
    controller.request('disable', now)
    controller.request('shutdown', now)
    until(lambda: controller.state == State.PARKING and controller.command_complete)
    # Simulation explicitly declares its support condition; no real support is inferred.
    controller.request('confirm_support', now)
    until(lambda: controller.state in (State.PARKED, State.POWER_OFF))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
