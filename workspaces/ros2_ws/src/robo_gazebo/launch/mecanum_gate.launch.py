"""Abre o primeiro gate mecanum no Gazebo, sem nenhum hardware fisico."""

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
    bridge = os.path.join(package_share, "config", "bridge.yaml")
    ros_domain_id = LaunchConfiguration("ros_domain_id")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": f"-r -v 3 {world}",
        }.items(),
    )

    bridge_node = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="robo_gazebo_bridge",
        output="screen",
        parameters=[{"config_file": bridge}],
    )

    gate_node = Node(
        package="robo_gazebo",
        executable="mecanum_gate_node",
        name="gazebo_mecanum_gate",
        output="screen",
        parameters=[
            {
                "cmd_topic": "/sim/cmd_vel",
                "odom_topic": "/ground_truth/odom",
                "forward_speed_mps": 0.08,
                "lateral_speed_mps": 0.08,
                "yaw_speed_rad_s": 0.30,
                "motion_duration_s": 2.0,
                "stop_duration_s": 1.0,
                "odom_timeout_s": 1.0,
            }
        ],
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
            TimerAction(period=1.0, actions=[gate_node]),
        ]
    )
