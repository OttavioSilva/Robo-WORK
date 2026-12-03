"""Gate 2: fisica mecanum, obstaculos e LiDAR, sem Nav2 ou hardware."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("robo_gazebo")
    gazebo_share = get_package_share_directory("ros_gz_sim")
    world = os.path.join(package_share, "worlds", "mecanum_gate.sdf")
    bridge = os.path.join(package_share, "config", "bridge_lidar.yaml")
    lidar_filter = os.path.join(
        package_share, "config", "lidar_filter_sim.yaml"
    )
    ros_domain_id = LaunchConfiguration("ros_domain_id")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": f"-r -v 3 {world}"}.items(),
    )

    bridge_node = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="robo_gazebo_bridge",
        output="screen",
        parameters=[{"config_file": bridge}],
    )

    scan_filter_node = Node(
        package="robo_lidar",
        executable="scan_filter_node",
        name="scan_filter",
        output="screen",
        parameters=[lidar_filter],
    )

    monitor_node = Node(
        package="robo_gazebo",
        executable="lidar_gate_monitor_node",
        name="gazebo_lidar_gate",
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "ros_domain_id",
                default_value="42",
                description="Dominio DDS isolado dos nos fisicos.",
            ),
            SetEnvironmentVariable("ROS_DOMAIN_ID", ros_domain_id),
            gazebo,
            bridge_node,
            TimerAction(period=1.0, actions=[scan_filter_node]),
            TimerAction(period=2.0, actions=[monitor_node]),
        ]
    )
