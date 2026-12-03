from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = Path(get_package_share_directory("robo_base_bridge"))
    params_file = package_share / "config" / "bridge.yaml"
    urdf_file = package_share / "urdf" / "robo.urdf"
    robot_description = urdf_file.read_text(encoding="utf-8")

    port = LaunchConfiguration("port")

    return LaunchDescription([
        DeclareLaunchArgument(
            "port",
            default_value="/dev/ttyUSB0",
            description="Porta serial do Arduino Mega",
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="robo_base_bridge",
            executable="base_bridge_node",
            name="base_bridge",
            output="screen",
            parameters=[str(params_file), {"port": port}],
        ),
    ])
