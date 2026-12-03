from glob import glob
from setuptools import find_packages, setup


package_name = "robo_motion_test"


setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Marcos",
    maintainer_email="marcos@localhost",
    description="Teste fisico de deslocamento controlado por LiDAR e SLAM.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "lidar_distance_test = robo_motion_test.lidar_distance_test_node:main",
        ],
    },
)
