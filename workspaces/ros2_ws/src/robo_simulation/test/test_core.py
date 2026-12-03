import math
import random

import pytest

from robo_simulation.core import (
    Box,
    MecanumKinematics,
    Pose2D,
    RectangleFootprint,
    World2D,
    boxes_from_flat,
    integrate_pose,
    move_toward,
    offset_pose,
)


@pytest.mark.parametrize(
    "body",
    [
        (0.10, 0.00, 0.00),
        (0.00, 0.08, 0.00),
        (0.00, 0.00, 0.20),
        (0.05, -0.03, 0.10),
    ],
)
def test_mecanum_round_trip(body):
    kinematics = MecanumKinematics(0.055, 0.551, 0.430)
    reconstructed = kinematics.body_from_wheels(
        kinematics.wheels_from_body(*body)
    )
    assert reconstructed == pytest.approx(body)


def test_raw_feedback_is_corrected_by_current_scales():
    scales = [1.9961, 1.7802, 1.7499, 2.0476]
    kinematics = MecanumKinematics(0.055, 0.551, 0.430)
    raw = kinematics.raw_feedback_from_body(0.08, -0.04, 0.12, scales)
    corrected = [value * scale for value, scale in zip(raw, scales)]
    assert kinematics.body_from_wheels(corrected) == pytest.approx(
        (0.08, -0.04, 0.12)
    )


def test_pose_integration_uses_body_axes():
    pose = Pose2D(1.0, 2.0, math.pi / 2.0)
    result = integrate_pose(pose, 0.5, 0.0, 0.0, 2.0)
    assert result.x == pytest.approx(1.0)
    assert result.y == pytest.approx(3.0)


def test_offset_pose_uses_the_recorded_origin_axes():
    origin = Pose2D(1.0, 2.0, math.pi / 2.0)
    target = offset_pose(origin, forward=2.0, left=1.0, yaw_offset=-0.5)

    assert target.x == pytest.approx(0.0)
    assert target.y == pytest.approx(4.0)
    assert target.yaw == pytest.approx(math.pi / 2.0 - 0.5)


def test_round_trip_default_target_is_five_meters_ahead():
    origin = Pose2D(0.0, 0.0, 0.0)
    assert offset_pose(origin, 5.0, 0.0, 0.0) == Pose2D(5.0, 0.0, 0.0)


def test_raycast_finds_obstacle_before_room_wall():
    world = World2D(
        Box(-3.0, 3.0, -3.0, 3.0),
        boxes_from_flat([1.5, 0.0, 0.5, 0.5]),
    )
    assert world.raycast(0.0, 0.0, 0.0, 0.08, 6.0) == pytest.approx(1.25)
    assert world.raycast(0.0, 0.0, math.pi, 0.08, 6.0) == pytest.approx(3.0)


def test_legacy_circle_collision_is_preserved():
    world = World2D(
        Box(-3.0, 3.0, -3.0, 3.0),
        boxes_from_flat([1.0, 0.0, 0.5, 0.5]),
    )
    assert world.pose_is_free(Pose2D(0.0, 0.0, 0.0), 0.34)
    assert not world.pose_is_free(Pose2D(0.50, 0.0, 0.0), 0.34)


def test_rectangle_collision_depends_on_orientation():
    world = World2D(
        Box(-3.0, 3.0, -3.0, 3.0),
        boxes_from_flat([0.40, 0.0, 0.10, 0.10]),
    )
    footprint = RectangleFootprint(0.32, 0.36)
    assert world.footprint_is_free(Pose2D(0.0, 0.0, 0.0), footprint)
    assert not world.footprint_is_free(
        Pose2D(0.0, 0.0, math.pi / 2.0), footprint
    )


def test_rectangle_collision_rejects_wall_contact():
    world = World2D(Box(-3.0, 3.0, -3.0, 3.0), ())
    footprint = RectangleFootprint(0.32, 0.36)
    assert world.footprint_is_free(Pose2D(2.67, 0.0, 0.0), footprint)
    assert not world.footprint_is_free(Pose2D(2.68, 0.0, 0.0), footprint)


def test_global_radius_can_enclose_padded_local_footprint():
    footprint = RectangleFootprint(0.30 + 0.02, 0.34 + 0.02)
    assert footprint.circumscribed_radius == pytest.approx(0.4816637832)
    assert footprint.circumscribed_radius < 0.49


def test_global_circle_clearance_guarantees_rectangle_clearance():
    world = World2D(
        Box(-3.0, 3.0, -3.0, 3.0),
        boxes_from_flat(
            [
                1.65, 0.95, 0.50, 0.70,
                -1.30, 1.45, 0.60, 0.45,
                0.40, -1.70, 1.10, 0.35,
            ]
        ),
    )
    footprint = RectangleFootprint(0.32, 0.36)
    randomizer = random.Random(20260827)
    for _ in range(5000):
        pose = Pose2D(
            randomizer.uniform(-3.0, 3.0),
            randomizer.uniform(-3.0, 3.0),
            randomizer.uniform(-math.pi, math.pi),
        )
        if world.pose_is_free(pose, 0.49):
            assert world.footprint_is_free(pose, footprint)


def test_move_toward_is_bounded():
    assert move_toward(0.0, 1.0, 0.2) == pytest.approx(0.2)
    assert move_toward(0.9, 1.0, 0.2) == pytest.approx(1.0)
