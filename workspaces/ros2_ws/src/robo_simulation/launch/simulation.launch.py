"""Inicia sensores virtuais e a mesma pilha usada pelo robo fisico."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def _include(package: str, launch_name: str, **kwargs):
    path = os.path.join(
        get_package_share_directory(package), "launch", launch_name
    )
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments={key: str(value) for key, value in kwargs.items()}.items(),
    )


def _is_profile(profile, expected: str):
    return IfCondition(PythonExpression(["'", profile, "' == '", expected, "'"]))


def generate_launch_description():
    simulation_share = get_package_share_directory("robo_simulation")
    base_share = get_package_share_directory("robo_base_bridge")
    navigation_share = get_package_share_directory("robo_navigation")
    diagnostics_share = get_package_share_directory("robo_diagnostics")

    default_config = os.path.join(
        simulation_share, "config", "simulation.yaml"
    )
    physical_environment_config = os.path.join(
        simulation_share, "config", "ambiente_fisico.yaml"
    )
    urdf_path = os.path.join(base_share, "urdf", "robo.urdf")
    rviz_config = os.path.join(
        navigation_share, "rviz", "decision_debug.rviz"
    )
    diagnostics_launch = os.path.join(
        diagnostics_share, "launch", "test_session.launch.py"
    )
    profile = LaunchConfiguration("profile")
    world = LaunchConfiguration("world")
    rviz = LaunchConfiguration("rviz")
    diagnostics = LaunchConfiguration("diagnostics")
    navigation_debug = LaunchConfiguration("navigation_debug")
    controller = LaunchConfiguration("controller")
    ros_domain_id = LaunchConfiguration("ros_domain_id")

    robot_description = Path(urdf_path).read_text(encoding="utf-8")

    def simulation_nodes(config, expected_world):
        return GroupAction(
            condition=_is_profile(world, expected_world),
            actions=[
                Node(
                    package="robo_simulation",
                    executable="kinematic_simulator_node",
                    name="kinematic_simulator",
                    output="screen",
                    parameters=[config],
                ),
                Node(
                    package="robo_simulation",
                    executable="accuracy_monitor_node",
                    name="simulation_accuracy_monitor",
                    output="screen",
                    parameters=[config],
                ),
            ],
        )

    nav_odom = GroupAction(
        condition=_is_profile(profile, "odom"),
        actions=[
            GroupAction(
                condition=_is_profile(controller, "dwb"),
                actions=[
                    GroupAction(
                        condition=UnlessCondition(navigation_debug),
                        actions=[
                            _include(
                                "robo_simulation",
                                "navigation_odom_sim.launch.py",
                            )
                        ],
                    ),
                    GroupAction(
                        condition=IfCondition(navigation_debug),
                        actions=[
                            _include(
                                "robo_simulation",
                                "navigation_odom_debug_sim.launch.py",
                            )
                        ],
                    ),
                ],
            ),
            GroupAction(
                condition=_is_profile(controller, "mppi"),
                actions=[
                    _include(
                        "robo_simulation",
                        "navigation_odom_mppi_sim.launch.py",
                    )
                ],
            ),
        ],
    )
    nav_slam = GroupAction(
        condition=_is_profile(profile, "slam"),
        actions=[
            GroupAction(
                condition=_is_profile(controller, "dwb"),
                actions=[
                    _include("robo_simulation", "navigation_slam_sim.launch.py")
                ],
            ),
            GroupAction(
                condition=_is_profile(controller, "mppi"),
                actions=[
                    _include(
                        "robo_simulation",
                        "navigation_slam_mppi_sim.launch.py",
                    )
                ],
            ),
        ],
    )

    mapping = GroupAction(
        condition=_is_profile(profile, "slam"),
        actions=[_include("robo_slam", "mapping.launch.py")],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value="simulation",
                choices=["simulation", "ambiente_fisico"],
                description=(
                    "Mundo virtual padrao ou geometria do ambiente fisico."
                ),
            ),
            DeclareLaunchArgument(
                "profile",
                default_value="odom",
                choices=["odom", "slam"],
                description="odom valida movimento; slam adiciona mapeamento.",
            ),
            DeclareLaunchArgument(
                "controller",
                default_value="dwb",
                choices=["dwb", "mppi"],
                description=(
                    "DWB estavel por padrao; MPPI omnidirecional opcional."
                ),
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                choices=["true", "false"],
                description="Abre o RViz e o monitor visual.",
            ),
            DeclareLaunchArgument(
                "diagnostics",
                default_value="false",
                choices=["true", "false"],
                description="Registra logs textuais sem rosbag.",
            ),
            DeclareLaunchArgument(
                "navigation_debug",
                default_value="false",
                choices=["true", "false"],
                description=(
                    "Publica avaliacoes do DWB; mantenha false com MPPI."
                ),
            ),
            DeclareLaunchArgument(
                "ros_domain_id",
                default_value="42",
                description="Dominio DDS isolado do robo fisico.",
            ),
            SetEnvironmentVariable("ROS_DOMAIN_ID", ros_domain_id),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": robot_description}],
            ),
            simulation_nodes(default_config, "simulation"),
            simulation_nodes(
                physical_environment_config, "ambiente_fisico"
            ),
            Node(
                package="robo_simulation",
                executable="round_trip_node",
                name="round_trip_test",
                output="screen",
                parameters=[physical_environment_config],
                condition=_is_profile(world, "ambiente_fisico"),
            ),
            _include("robo_lidar", "lidar_filter.launch.py"),
            TimerAction(
                period=0.75,
                actions=[_include("robo_localization", "fusion.launch.py")],
            ),
            TimerAction(period=1.75, actions=[mapping]),
            # O perfil SLAM precisa primeiro de odometria estavel, cinco scans
            # de consenso e do primeiro map -> odom.
            TimerAction(period=5.00, actions=[nav_odom, nav_slam]),
            TimerAction(
                period=6.00,
                actions=[
                    Node(
                        package="robo_navigation",
                        executable="decision_monitor_node",
                        name="decision_monitor",
                        output="screen",
                        parameters=[{"output_cmd_topic": "/sim/cmd_vel"}],
                        condition=IfCondition(rviz),
                    ),
                    Node(
                        package="rviz2",
                        executable="rviz2",
                        name="rviz2_simulation",
                        arguments=["-d", rviz_config],
                        output="screen",
                        condition=IfCondition(rviz),
                    ),
                ],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(diagnostics_launch),
                launch_arguments={
                    "test_name": "simulacao_2d",
                    "record_bag": "false",
                    "output_cmd_topic": "/sim/cmd_vel",
                }.items(),
                condition=IfCondition(diagnostics),
            ),
        ]
    )
