"""Mapa estático + AMCL para o robô físico.

Produz a cadeia TF:
    map -> odom -> base_link

- map_server publica /map a partir de um YAML salvo;
- AMCL usa /scan_front e /odom para publicar map -> odom;
- robo_lidar_odometry continua responsável por odom -> base_link.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory("robo_physical_test")
    amcl_config = os.path.join(share, "config", "amcl_static_map.yaml")
    map_yaml = LaunchConfiguration("map")

    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[amcl_config, {"yaml_filename": map_yaml}],
        arguments=["--ros-args", "--log-level", "info"],
    )

    amcl = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        output="screen",
        parameters=[amcl_config],
        remappings=[("scan", "/scan_front")],
        arguments=["--ros-args", "--log-level", "info"],
    )

    lifecycle = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_localization",
        output="screen",
        parameters=[
            {
                "use_sim_time": False,
                "autostart": True,
                "node_names": ["map_server", "amcl"],
            }
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "map",
                description=(
                    "Caminho absoluto para o YAML do mapa salvo, por exemplo "
                    "/home/otavio/ros2_ws/maps/arena.yaml"
                ),
            ),
            map_server,
            amcl,
            lifecycle,
        ]
    )
