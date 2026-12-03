from glob import glob

from setuptools import find_packages, setup


package_name = "robo_physical_test"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        (
            "share/" + package_name + "/behavior_trees",
            glob("behavior_trees/*.xml"),
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Otavio",
    maintainer_email="otavio@example.com",
    description="Gate progressivo para validar Nav2 no robo fisico.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "physical_nav_test = "
            "robo_physical_test.physical_nav_test_node:main",
        ],
    },
)
