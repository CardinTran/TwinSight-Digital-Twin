"""Start the arm controller on its own."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from arm_control.motion import DEFAULTS


def generate_launch_description():
    descriptions = {
        "hardware": "mock (default) or real",
        "calibration_path": "Calibration YAML file, or leave empty to use the installed mock examples",
        "i2c_bus": "Linux I²C bus number",
        "i2c_address": "7-bit PCA9685 address in decimal (64 is 0x40)",
        "pwm_frequency_hz": "Requested PCA9685 update rate in Hz",
        "oscillator_hz": "Internal clock frequency in Hz, measured if available",
        "control_frequency_hz": "Arm motion update rate in Hz",
        "watchdog_timeout_sec": "Seconds before the arm stops moving without a fresh command",
    }
    arguments = [
        DeclareLaunchArgument(name, default_value=str(default), description=descriptions[name])
        for name, default in DEFAULTS.items()
    ]
    parameters = {
        name: ParameterValue(LaunchConfiguration(name), value_type=type(default))
        for name, default in DEFAULTS.items()
    }
    arguments.append(DeclareLaunchArgument("lifecycle_path", default_value="",
        description="Lifecycle JSON; default is simulation-only and cannot activate real servos"))
    parameters["lifecycle_path"] = ParameterValue(LaunchConfiguration("lifecycle_path"), value_type=str)
    arguments.append(DeclareLaunchArgument("desktop_pwm", default_value="false",
        description="Use exclusive desktop PWM targets instead of legacy joint-command publishers"))
    parameters["desktop_pwm"] = ParameterValue(LaunchConfiguration("desktop_pwm"), value_type=bool)
    arguments.append(DeclareLaunchArgument("desktop_config_path", default_value="",
        description="Native desktop PWM configuration JSON, or the installed uncommissioned example"))
    parameters["desktop_config_path"] = ParameterValue(LaunchConfiguration("desktop_config_path"), value_type=str)
    return LaunchDescription([
        *arguments,
        Node(package="arm_control", executable="arm_controller",
             output="screen", parameters=[parameters]),
    ])
