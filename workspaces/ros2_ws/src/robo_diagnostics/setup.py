from glob import glob

from setuptools import setup


package_name = "robo_diagnostics"

setup(
    name=package_name,
    version="0.1.3",
    packages=[package_name],
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Otavio",
    maintainer_email="otavio@example.com",
    description="Registro central e reproducao de testes do robo.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "session_logger_node = "
            "robo_diagnostics.session_logger_node:main",
            "latest_report = robo_diagnostics.session_tools:report_main",
            "pack_test = robo_diagnostics.session_tools:pack_main",
        ],
    },
)
