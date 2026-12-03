import math

from robo_physical_test.core import Pose2D, offset_pose, pose_difference


def test_offset_forward_in_rotated_frame():
    result = offset_pose(Pose2D(1.0, 2.0, math.pi / 2), 0.5, 0.0, 0.0)
    assert math.isclose(result.x, 1.0, abs_tol=1e-9)
    assert math.isclose(result.y, 2.5, abs_tol=1e-9)
    assert math.isclose(result.yaw, math.pi / 2, abs_tol=1e-9)


def test_offset_left_and_normalize_yaw():
    result = offset_pose(Pose2D(0.0, 0.0, 0.0), 0.0, 0.4, 4.0)
    assert math.isclose(result.x, 0.0, abs_tol=1e-9)
    assert math.isclose(result.y, 0.4, abs_tol=1e-9)
    assert -math.pi <= result.yaw <= math.pi


def test_pose_difference_wraps_angle():
    translation, rotation = pose_difference(
        Pose2D(0.0, 0.0, math.pi - 0.01),
        Pose2D(0.03, 0.04, -math.pi + 0.01),
    )
    assert math.isclose(translation, 0.05, abs_tol=1e-9)
    assert math.isclose(rotation, 0.02, abs_tol=1e-9)
