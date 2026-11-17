from unittest.mock import Mock

from sensing.camera_sensor import CameraSensor


def test_rain_reduces_camera_detection_range():
    sensor = CameraSensor.__new__(CameraSensor)
    sensor._near_clip = 0.1
    sensor._base_far_clip = 30.0
    sensor.detection_lens = Mock()

    sensor.set_raining(True)

    sensor.detection_lens.setNearFar.assert_called_once_with(0.1, 15.0)


def test_clear_restores_camera_detection_range():
    sensor = CameraSensor.__new__(CameraSensor)
    sensor._near_clip = 0.1
    sensor._base_far_clip = 30.0
    sensor.detection_lens = Mock()

    sensor.set_raining(False)

    sensor.detection_lens.setNearFar.assert_called_once_with(0.1, 30.0)
