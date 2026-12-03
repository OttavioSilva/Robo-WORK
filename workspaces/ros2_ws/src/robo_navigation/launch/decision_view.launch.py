"""Abre o monitor de decisao e o RViz sem iniciar outra instancia do Nav2."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("robo_navigation")
    rviz_config = os.path.join(share, "rviz", "decision_debug.rviz")
    output_cmd_topic = LaunchConfiguration("output_cmd_topic")

    return LaunchDescription([
        DeclareLaunchArgument(
            "output_cmd_topic",
            default_value="/cmd_vel",
            description="Comando final observado pelo monitor visual.",
        ),
        Node(
            package="robo_navigation",
            executable="decision_monitor_node",
            name="decision_monitor",
            output="screen",
            parameters=[{"output_cmd_topic": output_cmd_topic}],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2_decision",
            arguments=["-d", rviz_config],
            output="screen",
        ),
    ])
