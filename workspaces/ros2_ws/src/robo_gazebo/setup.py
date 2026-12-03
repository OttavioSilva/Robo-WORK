from glob import glob

from setuptools import find_packages, setup


package_name = "robo_gazebo"

setup(
    name=package_name,
    version="0.4.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/worlds", glob("worlds/*.sdf")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Otavio",
    maintainer_email="otavio@example.com",
    description="Gates e teste final do robo mecanum no Gazebo Harmonic.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "mecanum_gate_node = robo_gazebo.mecanum_gate_node:main",
            "lidar_gate_monitor_node = "
            "robo_gazebo.lidar_gate_monitor_node:main",
            "wheel_joint_adapter_node = "
            "robo_gazebo.wheel_joint_adapter_node:main",
            "odometry_gate_monitor_node = "
            "robo_gazebo.odometry_gate_monitor_node:main",
        ],
    },
)
