from glob import glob

from setuptools import find_packages, setup


package_name = "robo_simulation"

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/docs", glob("docs/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Otavio",
    maintainer_email="otavio@example.com",
    description="Simulacao cinemática 2D segura da base mecanum.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "kinematic_simulator_node = "
            "robo_simulation.kinematic_simulator_node:main",
            "accuracy_monitor_node = "
            "robo_simulation.accuracy_monitor_node:main",
            "round_trip_node = "
            "robo_simulation.round_trip_node:main",
        ],
    },
)
