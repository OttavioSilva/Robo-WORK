from pathlib import Path

import pytest
import yaml


CONFIG_DIR = Path(__file__).resolve().parents[1] / "config"


def _load(name):
    return yaml.safe_load(
        (CONFIG_DIR / name).read_text(encoding="utf-8")
    )


def test_dwb_reference_profile_stays_at_last_known_good_values():
    follow_path = _load("nav2_common.yaml")["controller_server"][
        "ros__parameters"
    ]["FollowPath"]

    assert follow_path["sim_time"] == pytest.approx(1.2)
    assert follow_path["vx_samples"] == 5
    assert follow_path["vy_samples"] == 5
    assert follow_path["vtheta_samples"] == 7
    assert follow_path["min_vel_y"] < 0.0 < follow_path["max_vel_y"]


def test_dwb_reference_weights_stay_at_last_known_good_values():
    follow_path = _load("nav2_common.yaml")["controller_server"][
        "ros__parameters"
    ]["FollowPath"]

    assert follow_path["PathAlign.scale"] == pytest.approx(12.0)
    assert follow_path["GoalAlign.scale"] == pytest.approx(8.0)
    assert follow_path["PathDist.scale"] == pytest.approx(24.0)
    assert follow_path["GoalDist.scale"] == pytest.approx(18.0)
    assert "ObstacleFootprint" in follow_path["critics"]
    assert follow_path["ObstacleFootprint.scale"] >= 1.0
    assert follow_path["max_vel_y"] == pytest.approx(0.06)


def test_mppi_is_omnidirectional_and_keeps_robot_limits():
    follow_path = _load("nav2_mppi.yaml")["controller_server"][
        "ros__parameters"
    ]["FollowPath"]

    assert follow_path["plugin"] == (
        "nav2_rotation_shim_controller::RotationShimController"
    )
    assert follow_path["primary_controller"] == (
        "nav2_mppi_controller::MPPIController"
    )
    assert follow_path["motion_model"] == "Omni"
    assert follow_path["model_dt"] == pytest.approx(0.1)
    assert follow_path["time_steps"] * follow_path["model_dt"] == (
        pytest.approx(8.0)
    )
    assert follow_path["vx_min"] == pytest.approx(0.0)
    assert follow_path["vx_max"] == pytest.approx(0.08)
    assert follow_path["vy_max"] == pytest.approx(0.06)
    assert follow_path["wz_max"] == pytest.approx(0.15)


def test_mppi_can_deviate_laterally_without_weakening_collision_checks():
    follow_path = _load("nav2_mppi.yaml")["controller_server"][
        "ros__parameters"
    ]["FollowPath"]

    assert "PreferForwardCritic" not in follow_path["critics"]
    assert "PathAngleCritic" not in follow_path["critics"]
    assert "CostCritic" in follow_path["critics"]
    assert follow_path["CostCritic"]["consider_footprint"] is True
    assert follow_path["CostCritic"]["collision_cost"] >= 1_000_000.0
    assert follow_path["PathAlignCritic"][
        "max_path_occupancy_ratio"
    ] <= 0.05


@pytest.mark.parametrize("name", ["nav2_odom.yaml", "nav2_slam.yaml"])
def test_marking_scan_survives_single_sparse_frame(name):
    data = _load(name)
    local = data["local_costmap"]["local_costmap"]["ros__parameters"]
    scan_mark = local["obstacle_layer"]["scan_mark"]

    assert scan_mark["marking"] is True
    assert scan_mark["clearing"] is False
    assert scan_mark["observation_persistence"] >= 0.5
