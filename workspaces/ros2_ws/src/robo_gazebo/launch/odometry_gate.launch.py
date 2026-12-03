"""Gate 3: juntas Gazebo -> wheel_speeds -> wheel_odometry real."""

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
    odometry_share = get_package_share_directory("robo_odometry")
    world = os.path.join(package_share, "worlds", "mecanum_gate.sdf")
    bridge = os.path.join(package_share, "config", "bridge_lidar.yaml")
    lidar_filter = os.path.join(
        package_share, "config", "lidar_filter_sim.yaml"
    )
    gate_config = os.path.join(
        package_share, "config", "odometry_gate.yaml"
    )
    odometry_config = os.path.join(
        odometry_share, "config", "odometry.yaml"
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
        name="odometry_node",
        output="screen",
        parameters=[odometry_config, {"use_sim_time": True}],
    )

    odometry_monitor_node = Node(
        package="robo_gazebo",
        executable="odometry_gate_monitor_node",
        name="gazebo_odometry_gate",
        output="screen",
        parameters=[gate_config],
    )

    lidar_monitor_node = Node(
        package="robo_gazebo",
        executable="lidar_gate_monitor_node",
        name="gazebo_lidar_gate",
        output="screen",
    )

    movement_node = Node(
        package="robo_gazebo",
        executable="mecanum_gate_node",
        name="gazebo_mecanum_gate",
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
            TimerAction(period=1.0, actions=[wheel_adapter_node]),
            TimerAction(period=1.5, actions=[wheel_odometry_node]),
            TimerAction(period=2.0, actions=[lidar_monitor_node]),
            TimerAction(period=2.0, actions=[movement_node]),
            TimerAction(period=2.5, actions=[odometry_monitor_node]),
        ]
    )
