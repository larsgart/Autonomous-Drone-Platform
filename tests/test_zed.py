import sys
from types import SimpleNamespace
from unittest.mock import MagicMock

from models import config


def test_camera_opens_with_explicit_settings(monkeypatch):
    """pyzed's defaults differ between SDK versions, so none may be relied on."""
    sl = MagicMock()
    init, tracking = SimpleNamespace(), SimpleNamespace(enable_area_memory=True)
    sl.InitParameters.return_value = init
    sl.PositionalTrackingParameters.return_value = tracking
    camera = sl.Camera.return_value
    camera.open.return_value = camera.enable_positional_tracking.return_value = sl.ERROR_CODE.SUCCESS
    monkeypatch.setitem(sys.modules, "pyzed", SimpleNamespace(sl=sl))
    monkeypatch.setitem(sys.modules, "pyzed.sl", sl)
    from models.zed import ZedCamera

    ZedCamera()
    camera.open.assert_called_once_with(init)
    assert init.camera_fps == config.ZED_FPS
    assert init.camera_resolution is getattr(sl.RESOLUTION, config.ZED_RESOLUTION)
    assert init.depth_mode is getattr(sl.DEPTH_MODE, config.ZED_DEPTH_MODE)
    camera.enable_positional_tracking.assert_called_once_with(tracking)
    assert tracking.enable_area_memory is False


def test_imu_sample_carries_the_corrected_acceleration():
    """pyzed fills one shared default list, so the sample must be a copy."""
    from models.zed import ZedCamera
    camera = ZedCamera.__new__(ZedCamera)
    camera._sl, camera._cam, camera._sensors = MagicMock(), MagicMock(), MagicMock()
    camera._cam.get_sensors_data.return_value = camera._sl.ERROR_CODE.SUCCESS
    imu = camera._sensors.get_imu_data.return_value
    imu.timestamp.get_nanoseconds.return_value = 2_000_000_000
    imu.get_pose.return_value.get_orientation.return_value.get.return_value = [0, 0, 0, 1.0]
    imu.get_angular_velocity.return_value = [1.0, 2.0, 3.0]
    imu.get_linear_acceleration.return_value = shared = [0.1, 9.8, 0.2]
    t, quat, gyro, accel = camera.read_imu()
    shared[1] = 0.0
    assert t == 2.0 and list(quat) == [0, 0, 0, 1] and list(gyro) == [1, 2, 3]
    assert list(accel) == [0.1, 9.8, 0.2]
