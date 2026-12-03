import math
from pathlib import Path

import pytest
import yaml


SRC_ROOT = Path(__file__).resolve().parents[2]
SIMULATION_CONFIG = (
    SRC_ROOT / "robo_simulation" / "config" / "simulation.yaml"
)
NAVIGATION_CONFIGS = (
    SRC_ROOT / "robo_navigation" / "config" / "nav2_odom.yaml",
    SRC_ROOT / "robo_navigation" / "config" / "nav2_slam.yaml",
)


def _load(path: Path):
    return yaml.safe_load(path.read_text(encoding="utf-8"))


@pytest.mark.parametrize("path", NAVIGATION_CONFIGS)
def test_global_circle_encloses_local_padded_rectangle(path):
    data = _load(path)
    local = data["local_costmap"]["local_costmap"]["ros__parameters"]
    global_costmap = data["global_costmap"]["global_costmap"][
        "ros__parameters"
    ]

    points = yaml.safe_load(local["footprint"])
    padding = float(local["footprint_padding"])
    half_length = max(abs(float(point[0])) for point in points) + padding
    half_width = max(abs(float(point[1])) for point in points) + padding
    required_radius = math.hypot(half_length, half_width)

    assert "footprint" not in global_costmap
    assert float(global_costmap["robot_radius"]) >= required_radius
    assert float(global_costmap["inflation_layer"]["inflation_radius"]) >= (
        float(global_costmap["robot_radius"]) + 0.10
    )


def test_simulator_uses_the_same_padded_local_rectangle():
    simulation = _load(SIMULATION_CONFIG)["kinematic_simulator"][
        "ros__parameters"
    ]
    navigation = _load(NAVIGATION_CONFIGS[0])
    local = navigation["local_costmap"]["local_costmap"]["ros__parameters"]
    points = yaml.safe_load(local["footprint"])
    padding = float(local["footprint_padding"])

    expected_half_length = (
        max(abs(float(point[0])) for point in points) + padding
    )
    expected_half_width = (
        max(abs(float(point[1])) for point in points) + padding
    )

    assert "collision_radius_m" not in simulation
    assert float(simulation["collision_half_length_m"]) == pytest.approx(
        expected_half_length
    )
    assert float(simulation["collision_half_width_m"]) == pytest.approx(
        expected_half_width
    )
