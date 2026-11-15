from unittest.mock import Mock

from sensing.lidar import LidarController


def test_set_detection_range_updates_lidar_and_planner():
    lidar = LidarController.__new__(LidarController)
    lidar.planner = Mock()

    lidar.set_detection_range(15.0)

    assert lidar.range == 15.0
    assert lidar.lookahead_distance == 15.0
    assert lidar.planner.lookahead_distance == 15.0


def test_set_detection_range_rejects_zero():
    lidar = LidarController.__new__(LidarController)
    lidar.planner = Mock()

    try:
        lidar.set_detection_range(0)
        assert False, "Expected ValueError"
    except ValueError:
        pass
