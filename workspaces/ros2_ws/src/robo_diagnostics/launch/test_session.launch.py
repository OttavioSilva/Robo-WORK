"""Inicia uma sessao central de diagnostico e, opcionalmente, um rosbag."""

import os
import re
from datetime import datetime
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


BAG_TOPICS = [
    "/rosout",
    "/tf",
    "/tf_static",
    "/odom",
    "/wheel_ticks",
    "/wheel_speeds",
    "/motor_pwm",
    "/base_status",
    "/imu/data_raw",
    "/scan_raw",
    "/scan_front",
    "/scan_front_clear",
    "/scan_slam_stable",
    "/cmd_vel_nav",
    "/cmd_vel",
    "/ground_truth/odom",
    "/map",
    "/plan",
    "/local_plan",
    "/transformed_global_plan",
    "/evaluation",
    "/global_costmap/costmap",
    "/local_costmap/costmap",
    "/global_costmap/published_footprint",
    "/local_costmap/published_footprint",
    "/navigate_to_pose/_action/status",
    "/navigate_to_pose/_action/feedback",
    "/follow_path/_action/status",
    "/follow_path/_action/feedback",
    "/debug/executed_path",
    "/debug/mission_markers",
    "/debug/command_markers",
    "/debug/decision_text",
]


def _safe_name(value: str) -> str:
    normalized = re.sub(r"[^A-Za-z0-9_-]+", "_", value.strip())
    return normalized.strip("_") or "teste"


def _start_session(context):
    test_name = _safe_name(LaunchConfiguration("test_name").perform(context))
    output_cmd_topic = LaunchConfiguration("output_cmd_topic").perform(context)
    log_root = Path(
        os.path.expanduser(LaunchConfiguration("log_root").perform(context))
    )
    timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    session_dir = (log_root / f"{timestamp}_{test_name}").resolve()
    candidate = session_dir
    suffix = 2
    while candidate.exists():
        candidate = Path(f"{session_dir}_{suffix}")
        suffix += 1
    session_dir = candidate
    session_dir.mkdir(parents=True, exist_ok=False)

    topics_file = session_dir / "topicos_do_rosbag.txt"
    bag_topics = [
        output_cmd_topic if topic == "/cmd_vel" else topic
        for topic in BAG_TOPICS
    ]
    topics_file.write_text("\n".join(bag_topics) + "\n", encoding="utf-8")

    package_share = Path(get_package_share_directory("robo_diagnostics"))
    qos_file = package_share / "config" / "bag_qos.yaml"

    logger = Node(
        package="robo_diagnostics",
        executable="session_logger_node",
        name="test_session_logger",
        output="screen",
        parameters=[
            {
                "output_dir": str(session_dir),
                "test_name": test_name,
                "heartbeat_period": 1.0,
                "snapshot_period": 5.0,
                "stale_timeout": 2.0,
                "output_cmd_topic": output_cmd_topic,
            }
        ],
    )

    bag = ExecuteProcess(
        cmd=[
            "ros2",
            "bag",
            "record",
            "--include-hidden-topics",
            "--qos-profile-overrides-path",
            str(qos_file),
            "--output",
            str(session_dir / "bag"),
            *bag_topics,
        ],
        output="screen",
        condition=IfCondition(LaunchConfiguration("record_bag")),
    )

    return [
        LogInfo(msg=f"SESSAO DE TESTE: {session_dir}"),
        LogInfo(msg="Inicie agora os demais terminais; encerre este por ultimo."),
        logger,
        bag,
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "test_name",
                default_value="teste",
                description="Nome curto que identifica o teste.",
            ),
            DeclareLaunchArgument(
                "log_root",
                default_value="~/robo_testes",
                description="Diretorio onde as sessoes serao armazenadas.",
            ),
            DeclareLaunchArgument(
                "record_bag",
                default_value="true",
                choices=["true", "false"],
                description="Grava os topicos para reproducao posterior.",
            ),
            DeclareLaunchArgument(
                "output_cmd_topic",
                default_value="/cmd_vel",
                description="Topico do comando final enviado a base.",
            ),
            OpaqueFunction(function=_start_session),
        ]
    )
