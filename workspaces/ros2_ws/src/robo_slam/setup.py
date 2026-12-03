from glob import glob
from setuptools import find_packages, setup


package_name = "robo_slam"

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Otavi",
    maintainer_email="otavi@example.com",
    description="Mapeamento frontal protegido por consenso temporal e odometria.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "slam_scan_filter_node = "
            "robo_slam.slam_scan_filter_node:main",
        ],
    },
)
