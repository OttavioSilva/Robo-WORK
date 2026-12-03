"""SLAM fisico tolerante as correcoes normais da odometria por LiDAR."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    slam_share = get_package_share_directory("robo_slam")
    toolbox_share = get_package_share_directory("slam_toolbox")

    filter_node = Node(
        package="robo_slam",
        executable="slam_scan_filter_node",
        name="slam_scan_filter",
        output="screen",
        parameters=[
            os.path.join(slam_share, "config", "slam_filter.yaml"),
            {
                # O bloqueio permanente era apropriado para saltos graves dos
                # encoders. O scan matching faz correcoes breves de pose; o
                # filtro agora pausa, confirma a estabilidade e volta sozinho.
                "latch_on_odom_anomaly": False,
                "max_odom_linear_speed_mps": 0.80,
                "max_odom_angular_speed_rad_s": 1.50,
            },
        ],
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(toolbox_share, "launch", "online_async_launch.py")
        ),
        launch_arguments={
            "slam_params_file": os.path.join(
                slam_share, "config", "slam.yaml"
            ),
            "use_sim_time": "false",
            "autostart": "true",
            "use_lifecycle_manager": "false",
        }.items(),
    )

    return LaunchDescription([filter_node, slam])
