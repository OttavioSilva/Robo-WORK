from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    odometry_share = get_package_share_directory("robo_odometry")
    localization_share = get_package_share_directory("robo_localization")

    odometry_config = os.path.join(odometry_share, "config", "odometry.yaml")
    ekf_config = os.path.join(localization_share, "config", "ekf.yaml")

    return LaunchDescription([
        # A odometria das rodas publica /odom_wheels, sem publicar TF.
        Node(
            package="robo_odometry",
            executable="odometry_node",
            name="wheel_odometry",
            output="screen",
            parameters=[
                odometry_config,
                {"publish_tf": False},
            ],
            remappings=[("/odom", "/odom_wheels")],
        ),

        # A fusão é a única responsável pelo TF odom -> base_link.
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            output="screen",
            parameters=[ekf_config],
            remappings=[("odometry/filtered", "/odom")],
        ),

        # A IMU nao entra no EKF. Este TF existe somente para visualizar os
        # dados brutos de /imu/data_raw durante diagnosticos.
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_to_imu_tf",
            arguments=[
                "--x", "0.0",
                "--y", "0.0",
                "--z", "0.0",
                "--roll", "0.0",
                "--pitch", "0.0",
                "--yaw", "0.0",
                "--frame-id", "base_link",
                "--child-frame-id", "imu_link",
            ],
            output="screen",
        ),
    ])
