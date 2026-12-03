from pathlib import Path

import pytest
import yaml

from robo_simulation.core import (
    Box,
    Pose2D,
    RectangleFootprint,
    World2D,
    boxes_from_flat,
    offset_pose,
)


CONFIG = (
    Path(__file__).resolve().parents[1]
    / "config"
    / "ambiente_fisico.yaml"
)


def _parameters():
    data = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
    return data["kinematic_simulator"]["ros__parameters"]


def _world(parameters):
    values = [float(value) for value in parameters["room_bounds"]]
    return World2D(
        Box(values[0], values[1], values[2], values[3]),
        boxes_from_flat(parameters["obstacle_boxes"]),
    )


def test_declared_passage_widths_match_the_drawing():
    boxes = boxes_from_flat(_parameters()["obstacle_boxes"])
    upper_side, lower_side, upper_gate, lower_gate, cabinet = boxes

    corridor_width = upper_side.min_y - lower_side.max_y
    gate_width = upper_gate.min_y - lower_gate.max_y
    cabinet_passage = upper_side.min_y - cabinet.max_y

    assert corridor_width == pytest.approx(2.38)
    assert gate_width == pytest.approx(1.92)
    assert cabinet_passage == pytest.approx(1.40)


def test_world_dimensions_and_start_pose_are_consistent():
    parameters = _parameters()
    room = [float(value) for value in parameters["room_bounds"]]
    start = Pose2D(*(float(value) for value in parameters["start_pose"]))
    footprint = RectangleFootprint(
        float(parameters["collision_half_length_m"]),
        float(parameters["collision_half_width_m"]),
    )

    assert room[1] - room[0] == pytest.approx(9.40)
    assert room[3] - room[2] == pytest.approx(3.90)
    assert start == Pose2D(0.0, 0.0, 0.0)
    assert _world(parameters).footprint_is_free(start, footprint)


@pytest.mark.parametrize(
    "pose",
    [
        Pose2D(1.10, 0.00, 0.00),
        # Centro da passagem de 1,40 m ao lado do movel.
        Pose2D(2.575, 0.49, 0.00),
        # Centro do estreitamento de 1,92 m.
        Pose2D(6.15, 0.00, 0.00),
        Pose2D(8.00, 0.00, 0.00),
    ],
)
def test_representative_centerline_poses_fit_the_real_footprint(pose):
    parameters = _parameters()
    footprint = RectangleFootprint(
        float(parameters["collision_half_length_m"]),
        float(parameters["collision_half_width_m"]),
    )
    assert _world(parameters).footprint_is_free(pose, footprint)


def test_solid_regions_are_collidable_and_visible_to_lidar():
    parameters = _parameters()
    world = _world(parameters)
    footprint = RectangleFootprint(
        float(parameters["collision_half_length_m"]),
        float(parameters["collision_half_width_m"]),
    )

    assert not world.footprint_is_free(Pose2D(2.575, -0.70, 0.0), footprint)
    assert world.raycast(2.575, 0.49, -1.5707963267948966, 0.08, 6.0) == (
        pytest.approx(0.70)
    )


def test_automatic_round_trip_target_has_safe_longitudinal_clearance():
    data = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
    parameters = data["kinematic_simulator"]["ros__parameters"]
    route = data["round_trip_test"]["ros__parameters"]
    origin = Pose2D(*(float(value) for value in parameters["start_pose"]))
    target = offset_pose(
        origin,
        float(route["target_forward_m"]),
        float(route["target_left_m"]),
        float(route["target_yaw_offset_rad"]),
    )
    footprint = RectangleFootprint(
        float(parameters["collision_half_length_m"]),
        float(parameters["collision_half_width_m"]),
    )
    boxes = boxes_from_flat(parameters["obstacle_boxes"])
    gate_start_x = boxes[2].min_x
    cabinet_end_x = boxes[4].max_x

    assert target == Pose2D(5.0, 0.0, 0.0)
    assert target.x - footprint.half_length > cabinet_end_x
    assert target.x + footprint.half_length < gate_start_x
    assert _world(parameters).footprint_is_free(target, footprint)
