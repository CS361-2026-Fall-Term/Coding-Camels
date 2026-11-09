
from flight.avoidance import calculate_overflight_height


def test_overflight_height_clears_obstacle():
    height = calculate_overflight_height(
        obstacle_top_z=20.0,
        drone_half_height=2.0,
        clearance_margin=1.0,
        path_corner_offset=1.0,
        minimum_center_z=10.0,
    )

    assert height == 24.0


def test_overflight_height_respects_target_altitude():
    height = calculate_overflight_height(
        obstacle_top_z=10.0,
        drone_half_height=2.0,
        clearance_margin=1.0,
        path_corner_offset=1.0,
        minimum_center_z=30.0,
    )

    assert height == 30.0


def test_overflight_height_uses_higher_requirement():
    height = calculate_overflight_height(
        obstacle_top_z=25.0,
        drone_half_height=3.0,
        clearance_margin=1.0,
        path_corner_offset=1.0,
        minimum_center_z=20.0,
    )

    assert height == 30.0

