"""Teste final: mapa fisico, Gazebo, odometria real e Nav2 MPPI."""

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
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _include(package: str, launch_name: str, **kwargs):
    path = os.path.join(
        get_package_share_directory(package), "launch", launch_name
    )
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments={
            key: str(value) for key, value in kwargs.items()
        }.items(),
    )


def generate_launch_description():
    gazebo_package = get_package_share_directory("robo_gazebo")
    gazebo_share = get_package_share_directory("ros_gz_sim")
    base_share = get_package_share_directory("robo_base_bridge")
    odometry_share = get_package_share_directory("robo_odometry")
    localization_share = get_package_share_directory("robo_localization")
    simulation_share = get_package_share_directory("robo_simulation")
    navigation_share = get_package_share_directory("robo_navigation")

    world = os.path.join(
        gazebo_package, "worlds", "ambiente_fisico_final.sdf"
    )
    bridge = os.path.join(
        gazebo_package, "config", "bridge_lidar.yaml"
    )
    lidar_filter = os.path.join(
        gazebo_package, "config", "lidar_filter_sim.yaml"
    )
    gate_config = os.path.join(
        gazebo_package, "config", "odometry_gate.yaml"
    )
    odometry_config = os.path.join(
        odometry_share, "config", "odometry.yaml"
    )
    ekf_config = os.path.join(
        localization_share, "config", "ekf.yaml"
    )
    physical_config = os.path.join(
        simulation_share, "config", "ambiente_fisico.yaml"
    )
    robot_description = Path(
        os.path.join(base_share, "urdf", "robo.urdf")
    ).read_text(encoding="utf-8")
    rviz_config = os.path.join(
        navigation_share, "rviz", "decision_debug.rviz"
    )

    ros_domain_id = LaunchConfiguration("ros_domain_id")
    rviz = LaunchConfiguration("rviz")
    diagnostics = LaunchConfiguration("diagnostics")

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
        parameters=[{"config_file": bridge, "use_sim_time": True}],
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {"robot_description": robot_description, "use_sim_time": True}
        ],
    )

    laser_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_to_laser_tf",
        output="screen",
        arguments=[
            "--x", "0.2755", "--y", "0.005", "--z", "0.235",
            "--roll", "0.0", "--pitch", "0.0", "--yaw", "0.0",
            "--frame-id", "base_link",
            "--child-frame-id", "laser_raw",
        ],
    )

    scan_filter_node = Node(
        package="robo_lidar",
        executable="scan_filter_node",
        name="scan_filter",
        output="screen",
        parameters=[lidar_filter, {"use_sim_time": True}],
    )

    wheel_adapter_node = Node(
        package="robo_gazebo",
        executable="wheel_joint_adapter_node",
        name="gazebo_wheel_adapter",
        output="screen",
        parameters=[gate_config, {"use_sim_time": True}],
    )

    wheel_odometry_node = Node(
        package="robo_odometry",
        executable="odometry_node",
        name="wheel_odometry",
        output="screen",
        parameters=[
            odometry_config,
            {"publish_tf": False, "use_sim_time": True},
        ],
        remappings=[("/odom", "/odom_wheels")],
    )

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[ekf_config, {"use_sim_time": True}],
        remappings=[("odometry/filtered", "/odom")],
    )

    accuracy_monitor = Node(
        package="robo_simulation",
        executable="accuracy_monitor_node",
        name="simulation_accuracy_monitor",
        output="screen",
        parameters=[physical_config, {"use_sim_time": True}],
    )

    round_trip = Node(
        package="robo_simulation",
        executable="round_trip_node",
        name="round_trip_test",
        output="screen",
        # O collision_monitor ainda usa source_timeout=1 s e bloqueia a
        # velocidade. Este watchdog maior apenas evita cancelar a acao por
        # pequenas pausas de renderizacao exclusivas do ambiente virtual.
        parameters=[
            physical_config,
            {"use_sim_time": True, "sensor_timeout_s": 5.0},
        ],
    )

    decision_monitor = Node(
        package="robo_navigation",
        executable="decision_monitor_node",
        name="decision_monitor",
        output="screen",
        parameters=[
            {"output_cmd_topic": "/sim/cmd_vel", "use_sim_time": True}
        ],
        condition=IfCondition(rviz),
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_gazebo_final",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
        output="screen",
        condition=IfCondition(rviz),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "ros_domain_id",
                default_value="42",
                description="Dominio DDS isolado do robo fisico.",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                choices=["true", "false"],
                description="Abre o RViz com rota, footprint e costmaps.",
            ),
            DeclareLaunchArgument(
                "diagnostics",
                default_value="true",
                choices=["true", "false"],
                description="Registra somente logs textuais, sem rosbag.",
            ),
            SetEnvironmentVariable("ROS_DOMAIN_ID", ros_domain_id),
            gazebo,
            bridge_node,
            robot_state_publisher,
            laser_tf,
            GroupAction(
                condition=IfCondition(diagnostics),
                actions=[
                    _include(
                        "robo_diagnostics",
                        "test_session.launch.py",
                        test_name="gazebo_final_ambiente_fisico",
                        record_bag="false",
                        output_cmd_topic="/sim/cmd_vel",
                    )
                ],
            ),
            TimerAction(period=1.0, actions=[scan_filter_node]),
            TimerAction(period=1.0, actions=[wheel_adapter_node]),
            TimerAction(period=1.5, actions=[wheel_odometry_node]),
            TimerAction(period=2.0, actions=[ekf_node]),
            TimerAction(period=2.5, actions=[accuracy_monitor]),
            TimerAction(period=3.0, actions=[round_trip]),
            TimerAction(
                period=6.0,
                actions=[
                    _include(
                        "robo_gazebo",
                        "navigation_odom_mppi_gazebo.launch.py",
                    )
                ],
            ),
            TimerAction(
                period=8.0,
                actions=[decision_monitor, rviz_node],
            ),
        ]
    )
