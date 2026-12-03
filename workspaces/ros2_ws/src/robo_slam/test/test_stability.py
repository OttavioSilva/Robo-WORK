import math

from robo_slam.stability import (
    consensus_range,
    consensus_ranges,
    pose_change,
)


def test_finite_consensus_rejects_outlier():
    value = consensus_range(
        [1.00, 1.02, 4.0, math.nan, 1.01],
        minimum_confirmations=3,
        tolerance_m=0.05,
        range_min=0.08,
        range_max=6.0,
    )
    assert math.isclose(value, 1.01)


def test_positive_infinity_requires_consensus():
    accepted = consensus_range(
        [math.inf, math.nan, math.inf, 2.0, math.inf],
        minimum_confirmations=3,
        tolerance_m=0.10,
        range_min=0.08,
        range_max=6.0,
    )
    rejected = consensus_range(
        [math.inf, math.nan, math.inf, 2.0, 2.5],
        minimum_confirmations=3,
        tolerance_m=0.10,
        range_min=0.08,
        range_max=6.0,
    )
    assert math.isinf(accepted) and accepted > 0.0
    assert math.isnan(rejected)


def test_obstacle_wins_tie_with_free_space():
    value = consensus_range(
        [1.00, 1.01, 1.02, math.inf, math.inf, math.inf],
        minimum_confirmations=3,
        tolerance_m=0.05,
        range_min=0.08,
        range_max=6.0,
    )
    assert math.isclose(value, 1.01)


def test_consensus_ranges_preserves_ignored_sector():
    output = consensus_ranges(
        [
            [1.0, math.nan, math.inf],
            [1.1, math.nan, math.inf],
            [0.9, math.nan, math.inf],
        ],
        minimum_confirmations=3,
        tolerance_m=0.11,
        range_min=0.08,
        range_max=6.0,
    )
    assert math.isclose(output[0], 1.0)
    assert math.isnan(output[1])
    assert math.isinf(output[2])


def test_pose_change_wraps_yaw():
    translation, rotation = pose_change(
        (0.0, 0.0, math.radians(179.0)),
        (0.3, 0.4, math.radians(-179.0)),
    )
    assert math.isclose(translation, 0.5)
    assert math.isclose(rotation, math.radians(2.0), abs_tol=1e-9)
