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
