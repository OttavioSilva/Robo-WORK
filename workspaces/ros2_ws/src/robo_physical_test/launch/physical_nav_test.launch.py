"""Bringup fisico completo com odometria medida pelo LiDAR."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _include(package: str, launch_name: str, **arguments):
    path = os.path.join(
        get_package_share_directory(package), "launch", launch_name
    )
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments={
            key: value if isinstance(value, LaunchConfiguration) else str(value)
            for key, value in arguments.items()
        }.items(),
    )


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory("robo_physical_test")
    test_config = os.path.join(share, "config", "physical_test.yaml")

    port = LaunchConfiguration("port")
    diagnostics = LaunchConfiguration("diagnostics")
    rviz = LaunchConfiguration("rviz")
    ros_domain_id = LaunchConfiguration("ros_domain_id")

    physical_gate = Node(
        package="robo_physical_test",
        executable="physical_nav_test",
        name="physical_nav_test",
        output="screen",
        parameters=[test_config, {"use_sim_time": False}],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "port",
                default_value="/dev/ttyUSB0",
                description="Porta serial do Arduino Mega.",
            ),
            DeclareLaunchArgument(
                "ros_domain_id",
                default_value="42",
                description="Dominio DDS isolado do robo.",
            ),
            DeclareLaunchArgument(
                "diagnostics",
                default_value="true",
                choices=["true", "false"],
                description="Registra a sessao sem rosbag.",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                choices=["true", "false"],
                description="Abre o monitor visual depois do Nav2.",
            ),
            SetEnvironmentVariable("ROS_DOMAIN_ID", ros_domain_id),
            GroupAction(
                condition=IfCondition(diagnostics),
                actions=[
                    _include(
                        "robo_diagnostics",
                        "test_session.launch.py",
                        test_name="nav2_fisico_ambiente_real",
                        record_bag="false",
                    )
                ],
            ),
            _include("robo_base_bridge", "bringup.launch.py", port=port),
            _include("robo_lidar", "lidar_filter.launch.py"),
            TimerAction(
                period=1.0,
                actions=[
                    _include(
                        "robo_lidar_odometry", "lidar_odometry.launch.py"
                    )
                ],
            ),
            TimerAction(
                period=2.0,
                actions=[
                    _include(
                        "robo_physical_test", "mapping_physical.launch.py"
                    )
                ],
            ),
            TimerAction(
                period=5.0,
                actions=[
                    _include(
                        "robo_physical_test",
                        "navigation_slam_mppi_physical.launch.py",
                    )
                ],
            ),
            TimerAction(period=8.0, actions=[physical_gate]),
            TimerAction(
                period=10.0,
                actions=[
                    GroupAction(
                        condition=IfCondition(rviz),
                        actions=[
                            _include(
                                "robo_navigation", "decision_view.launch.py"
                            )
                        ],
                    )
                ],
            ),
        ]
    )
