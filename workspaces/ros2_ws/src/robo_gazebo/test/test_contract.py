from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

from robo_gazebo.wheel_feedback import (
    corrected_body_velocity,
    firmware_like_feedback,
    ordered_joint_values,
)


PACKAGE = Path(__file__).resolve().parents[1]


def test_world_has_isolated_mecanum_contract():
    root = ET.parse(PACKAGE / "worlds" / "mecanum_gate.sdf").getroot()
    plugin = root.find(".//plugin[@name='gz::sim::systems::MecanumDrive']")

    assert plugin is not None
    assert plugin.findtext("topic") == "/sim/cmd_vel"
    assert plugin.findtext("wheelbase") == "0.551"
    assert plugin.findtext("wheel_separation") == "0.430"
    assert plugin.findtext("wheel_radius") == "0.055"
    assert plugin.findtext("odom_topic") == "/gz/wheel/odom"

    ground_truth = root.find(
        ".//plugin[@name='gz::sim::systems::OdometryPublisher']"
    )
    assert ground_truth is not None
    assert ground_truth.findtext("odom_topic") == "/gz/ground_truth/odom"
    assert ground_truth.findtext("dimensions") == "2"


def test_bridge_never_targets_physical_cmd_vel():
    bridge = yaml.safe_load(
        (PACKAGE / "config" / "bridge.yaml").read_text(encoding="utf-8")
    )
    ros_topics = {entry["ros_topic_name"] for entry in bridge}
    gz_topics = {entry["gz_topic_name"] for entry in bridge}

    assert "/sim/cmd_vel" in ros_topics
    assert "/sim/cmd_vel" in gz_topics
    assert "/cmd_vel" not in ros_topics
    assert "/cmd_vel" not in gz_topics


def test_four_unique_wheel_joints_are_configured():
    root = ET.parse(PACKAGE / "worlds" / "mecanum_gate.sdf").getroot()
    plugin = root.find(".//plugin[@name='gz::sim::systems::MecanumDrive']")
    names = {
        plugin.findtext(tag)
        for tag in (
            "front_left_joint",
            "front_right_joint",
            "back_left_joint",
            "back_right_joint",
        )
    }
    declared = {joint.attrib["name"] for joint in root.findall(".//joint")}

    assert len(names) == 4
    assert names <= declared


def test_lidar_matches_the_existing_virtual_sensor_contract():
    root = ET.parse(PACKAGE / "worlds" / "mecanum_gate.sdf").getroot()
    sensor_system = root.find(
        ".//world/plugin[@name='gz::sim::systems::Sensors']"
    )
    lidar = root.find(".//sensor[@name='lidar_raw']")

    assert sensor_system is not None
    assert sensor_system.findtext("render_engine") == "ogre2"
    assert lidar is not None
    assert lidar.attrib["type"] == "gpu_lidar"
    assert lidar.findtext("topic") == "/scan_raw"
    assert lidar.findtext("gz_frame_id") == "laser_raw"
    assert lidar.findtext("update_rate") == "8"
    assert lidar.findtext("lidar/scan/horizontal/samples") == "180"
    assert lidar.findtext("lidar/range/min") == "0.08"
    assert lidar.findtext("lidar/range/max") == "6.0"


def test_lidar_gate_has_three_static_obstacles():
    root = ET.parse(PACKAGE / "worlds" / "mecanum_gate.sdf").getroot()
    names = {
        "obstaculo_frontal",
        "obstaculo_esquerdo",
        "obstaculo_direito",
    }
    models = {
        model.attrib["name"]: model
        for model in root.findall(".//world/model")
    }

    assert names <= models.keys()
    assert all(models[name].findtext("static") == "true" for name in names)


def test_lidar_bridge_and_filter_are_isolated():
    bridge = yaml.safe_load(
        (PACKAGE / "config" / "bridge_lidar.yaml").read_text(
            encoding="utf-8"
        )
    )
    ros_topics = {entry["ros_topic_name"] for entry in bridge}
    gz_topics = {entry["gz_topic_name"] for entry in bridge}
    scan = next(
        entry for entry in bridge if entry["ros_topic_name"] == "/scan_raw"
    )
    filter_config = yaml.safe_load(
        (PACKAGE / "config" / "lidar_filter_sim.yaml").read_text(
            encoding="utf-8"
        )
    )["scan_filter"]["ros__parameters"]

    assert "/cmd_vel" not in ros_topics
    assert "/cmd_vel" not in gz_topics
    assert scan["direction"] == "GZ_TO_ROS"
    assert scan["ros_type_name"] == "sensor_msgs/msg/LaserScan"
    assert filter_config["input_topic"] == "/scan_raw"
    assert filter_config["front_topic"] == "/scan_front"
    assert filter_config["invert_angles"] is False


def test_joint_names_are_reordered_even_when_scoped():
    names = [
        "robo_mecanum::rear_right_wheel_joint",
        "robo_mecanum/front_left_wheel_joint",
        "front_right_wheel_joint",
        "default/robo_mecanum/rear_left_wheel_joint",
    ]
    values = [4.0, 1.0, 2.0, 3.0]

    assert ordered_joint_values(names, values) == (1.0, 2.0, 3.0, 4.0)


def test_virtual_feedback_recovers_all_three_mecanum_components():
    radius = 0.055
    length = 0.551
    width = 0.430
    k = 0.5 * (length + width)
    scales = [1.9961, 1.7802, 1.7499, 2.0476]

    for expected in (
        (0.08, 0.00, 0.00),
        (0.00, 0.08, 0.00),
        (0.00, 0.00, 0.30),
        (0.05, -0.03, 0.12),
    ):
        vx, vy, wz = expected
        ideal = (
            (vx - vy - k * wz) / radius,
            (vx + vy + k * wz) / radius,
            (vx + vy - k * wz) / radius,
            (vx - vy + k * wz) / radius,
        )
        raw = firmware_like_feedback(ideal, scales)
        actual = corrected_body_velocity(
            raw, scales, radius, length, width
        )

        assert all(
            abs(actual_value - expected_value) < 1.0e-12
            for actual_value, expected_value in zip(actual, expected)
        )


def test_odometry_gate_uses_the_real_scale_contract_and_no_hardware():
    config = yaml.safe_load(
        (PACKAGE / "config" / "odometry_gate.yaml").read_text(
            encoding="utf-8"
        )
    )
    adapter = config["gazebo_wheel_adapter"]["ros__parameters"]
    launch_text = (PACKAGE / "launch" / "odometry_gate.launch.py").read_text(
        encoding="utf-8"
    )

    assert adapter["joint_state_topic"] == "/joint_states"
    assert adapter["wheel_speeds_topic"] == "/wheel_speeds"
    assert adapter["publish_rate_hz"] == 20.0
    assert adapter["wheel_speed_scales"] == [
        1.9961,
        1.7802,
        1.7499,
        2.0476,
    ]
    assert 'package="robo_odometry"' in launch_text
    assert "robo_base_bridge" not in launch_text
    assert "/dev/tty" not in launch_text


def test_final_world_matches_the_approved_physical_map():
    root = ET.parse(
        PACKAGE / "worlds" / "ambiente_fisico_final.sdf"
    ).getroot()
    models = {
        model.attrib["name"]: model
        for model in root.findall(".//world/model")
    }
    expected = {
        "parede_lateral_esquerda": ("4.70 1.57 0.40 0 0 0", "7.80 0.76 0.80"),
        "parede_lateral_direita": ("4.70 -1.57 0.40 0 0 0", "7.80 0.76 0.80"),
        "estreitamento_esquerdo": ("6.15 1.075 0.40 0 0 0", "0.86 0.23 0.80"),
        "estreitamento_direito": ("6.15 -1.075 0.40 0 0 0", "0.86 0.23 0.80"),
        "movel_lateral": ("2.575 -0.70 0.40 0 0 0", "1.85 0.98 0.80"),
    }

    assert root.find(".//world").attrib["name"] == "ambiente_fisico_final"
    assert root.findtext(".//world/physics/max_step_size") == "0.010"
    for name, (pose, size) in expected.items():
        assert models[name].findtext("pose") == pose
        assert models[name].findtext("link/collision/geometry/box/size") == size
        assert models[name].findtext("static") == "true"


def test_final_launch_is_sim_time_isolated_and_automatic():
    launch_text = (
        PACKAGE / "launch" / "final_ambiente_fisico.launch.py"
    ).read_text(encoding="utf-8")
    nav_launch = (
        PACKAGE / "launch" / "navigation_odom_mppi_gazebo.launch.py"
    ).read_text(encoding="utf-8")

    assert "ambiente_fisico_final.sdf" in launch_text
    assert 'executable="round_trip_node"' in launch_text
    assert '"publish_tf": False' in launch_text
    assert '"/sim/cmd_vel"' in launch_text
    assert '"sensor_timeout_s": 5.0' in launch_text
    assert "robo_base_bridge" not in launch_text.split("robot_description")[1]
    assert "/dev/tty" not in launch_text
    assert "use_sim_time=True" in nav_launch
    assert 'controller="mppi"' in nav_launch
    assert 'final_cmd_vel_topic="/sim/cmd_vel"' in nav_launch
