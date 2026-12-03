from glob import glob

from setuptools import setup

package_name = "robo_navigation"

setup(
    name=package_name,
    version="0.4.9",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
        (
            "share/" + package_name + "/behavior_trees",
            glob("behavior_trees/*.xml"),
        ),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="Otavio",
    maintainer_email="otavio@example.com",
    description="Configuracao Nav2 para base mecanum omnidirecional.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "decision_monitor_node = "
            "robo_navigation.decision_monitor_node:main",
        ],
    },
)
