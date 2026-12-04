from setuptools import setup

package_name = "arm_control"

setup(
    name=package_name,
    version="0.1.0",
    url="https://github.com/CardinTran/TwinSight-Digital-Twin",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/arm_control"]),
        ("share/arm_control", ["package.xml", "README.md"]),
        ("share/arm_control/config", ["config/arm_calibration.yaml", "config/arm_lifecycle.simulation.json",
                                     "config/desktop_pwm.json"]),
        ("share/arm_control/launch", ["launch/arm.launch.py"]),
    ],
    install_requires=["setuptools", "PyYAML"],
    extras_require={"hardware": ["smbus2"]},
    zip_safe=True,
    maintainer="TwinSight maintainers",
    maintainer_email="user@robot.local",
    description="Standalone manual ROS 2 control for the TwinSight arm.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "arm_controller = arm_control.arm_controller:main",
            "keyboard_teleop = arm_control.keyboard_teleop:main",
            "lifecycle_demo = arm_control.lifecycle_cli:main",
        ],
    },
)
