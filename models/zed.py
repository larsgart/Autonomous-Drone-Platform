"""
Thin pyzed adapter implementing estimator.Camera. Everything else is
hardware-free; this file is only exercised on the Jetson.
"""

from __future__ import annotations

import numpy as np

from . import config


class ZedCamera:
    def __init__(self):
        import pyzed.sl as sl  # ZED SDK, Jetson only

        self._sl = sl
        self._cam = sl.Camera()
        init = sl.InitParameters()
        init.camera_resolution = getattr(sl.RESOLUTION, config.ZED_RESOLUTION)
        init.camera_fps = config.ZED_FPS
        init.depth_mode = getattr(sl.DEPTH_MODE, config.ZED_DEPTH_MODE)
        init.coordinate_system = sl.COORDINATE_SYSTEM.RIGHT_HANDED_Y_UP  # see models.config
        init.coordinate_units = sl.UNIT.METER
        err = self._cam.open(init)
        if err != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f"ZED open failed: {err}")
        tracking = sl.PositionalTrackingParameters(_init_pos=sl.Transform())
        tracking.enable_area_memory = False  # it relocalises, which makes the pose jump
        err = self._cam.enable_positional_tracking(tracking)
        if err != sl.ERROR_CODE.SUCCESS:
            self._cam.close()
            raise RuntimeError(f"ZED positional tracking failed: {err}")
        self._pose = sl.Pose()
        self._sensors = sl.SensorsData()

    def grab_pose(self):
        sl = self._sl
        if self._cam.grab() != sl.ERROR_CODE.SUCCESS:
            return None
        state = self._cam.get_position(self._pose, sl.REFERENCE_FRAME.WORLD)
        if state != sl.POSITIONAL_TRACKING_STATE.OK:
            return None
        t = self._pose.timestamp.get_nanoseconds() * 1e-9
        position = np.array(self._pose.get_translation(sl.Translation()).get())
        quat = np.array(self._pose.get_orientation(sl.Orientation()).get())
        return t, position, quat

    def read_imu(self):
        sl = self._sl
        if self._cam.get_sensors_data(self._sensors, sl.TIME_REFERENCE.CURRENT) != sl.ERROR_CODE.SUCCESS:
            return None
        imu = self._sensors.get_imu_data()
        t = imu.timestamp.get_nanoseconds() * 1e-9  # repeats if no newer sample
        quat = np.array(imu.get_pose().get_orientation().get())
        gyro = np.array(imu.get_angular_velocity())
        accel = np.array(imu.get_linear_acceleration())  # m/s^2, gravity's reaction included
        return t, quat, gyro, accel

    def describe(self) -> str:
        """SDK version and measured frame rate, for the bench check."""
        return f"ZED SDK {self._cam.get_sdk_version()}, {self._cam.get_current_fps():.1f} fps"

    def close(self) -> None:
        if self._cam.is_opened():
            self._cam.close()
