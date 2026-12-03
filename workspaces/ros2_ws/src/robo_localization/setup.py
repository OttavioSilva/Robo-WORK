from setuptools import setup

package_name = "robo_localization"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/ekf.yaml"]),
        ("share/" + package_name + "/launch", ["launch/fusion.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Otavio",
    maintainer_email="otavio@example.com",
    description="Filtro EKF da odometria mecanum; IMU apenas diagnostica.",
    license="MIT",
)
