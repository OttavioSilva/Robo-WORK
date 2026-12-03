from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory("robo_motion_test"),
        "config",
        "lidar_distance_test.yaml",
    )
    return LaunchDescription([
        Node(
            package="robo_motion_test",
            executable="lidar_distance_test",
            name="lidar_distance_test",
            output="screen",
            parameters=[config],
        )
    ])
