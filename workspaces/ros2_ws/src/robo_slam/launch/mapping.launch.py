from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    package_share = get_package_share_directory("robo_slam")
    slam_toolbox_share = get_package_share_directory("slam_toolbox")
    slam_config = os.path.join(package_share, "config", "slam.yaml")
    slam_launch = os.path.join(
        slam_toolbox_share,
        "launch",
        "online_async_launch.py",
    )
    filter_config = os.path.join(
        package_share, "config", "slam_filter.yaml"
    )

    stability_filter = Node(
        package="robo_slam",
        executable="slam_scan_filter_node",
        name="slam_scan_filter",
        parameters=[filter_config],
        output="screen",
    )

    # No Jazzy o slam_toolbox e um LifecycleNode. O launch oficial realiza
    # automaticamente as transicoes CONFIGURE -> ACTIVATE. Inclui-lo aqui
    # evita iniciar o SLAM em "unconfigured", sem /map e sem map -> odom.
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(slam_launch),
        launch_arguments={
            "slam_params_file": slam_config,
            "use_sim_time": "false",
            "autostart": "true",
            "use_lifecycle_manager": "false",
        }.items(),
    )

    # O unico TF base_link -> laser_raw pertence ao launch robo_lidar.
    return LaunchDescription([stability_filter, slam])
