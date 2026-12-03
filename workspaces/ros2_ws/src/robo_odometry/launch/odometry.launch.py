from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory("robo_odometry")) / "config" / "odometry.yaml"
    return LaunchDescription([
        Node(
            package="robo_odometry",
            executable="odometry_node",
            name="odometry_node",
            output="screen",
            parameters=[str(config)],
        )
    ])
