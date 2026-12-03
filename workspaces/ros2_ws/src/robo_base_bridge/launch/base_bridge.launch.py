from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory("robo_base_bridge")) / "config" / "bridge.yaml"
    return LaunchDescription([
        Node(
            package="robo_base_bridge",
            executable="base_bridge_node",
            name="base_bridge",
            output="screen",
            parameters=[str(config)],
        )
    ])
