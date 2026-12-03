import pytest

from robo_navigation.nav2_profile import _set_global_costmap_dimensions


def _parameters():
    return {
        "global_costmap": {
            "global_costmap": {
                "ros__parameters": {"width": 8, "height": 8}
            }
        }
    }


def test_simulation_costmap_dimensions_remain_integer_parameters():
    data = _parameters()

    suffix = _set_global_costmap_dimensions(data, (20.0, 8.0))
    parameters = data["global_costmap"]["global_costmap"][
        "ros__parameters"
    ]

    assert parameters["width"] == 20
    assert parameters["height"] == 8
    assert type(parameters["width"]) is int
    assert type(parameters["height"]) is int
    assert suffix == "_20x8"


@pytest.mark.parametrize(
    "dimensions",
    [(0, 8), (-20, 8), (20.5, 8), (20, 8.25)],
)
def test_invalid_costmap_dimensions_are_rejected(dimensions):
    with pytest.raises(ValueError):
        _set_global_costmap_dimensions(_parameters(), dimensions)
