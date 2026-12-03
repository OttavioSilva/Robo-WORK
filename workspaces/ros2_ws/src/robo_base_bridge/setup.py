from glob import glob
from setuptools import find_packages, setup

package_name = "robo_base_bridge"

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/urdf", glob("urdf/*.urdf")),
    ],
    install_requires=["setuptools", "pyserial"],
    zip_safe=True,
    maintainer="Otavio",
    maintainer_email="otavio@example.com",
    description="Ponte serial entre o Arduino Mega e o ROS 2.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "base_bridge_node = robo_base_bridge.base_bridge_node:main",
        ],
    },
)
