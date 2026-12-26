"""
State estimation: ZED measurements -> State, in the frames of models.config.

Attitude and body rates come from the IMU on every control tick. Velocity comes
from camera poses, which arrive at frame rate on a background thread
(PoseTracker), are differentiated, low-pass filtered and published. Poses that
jump are rejected, so they age like missing ones.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from dataclasses import dataclass
from typing import NamedTuple, Protocol

import numpy as np

from . import config

log = logging.getLogger(__name__)


class Camera(Protocol):
    def grab_pose(self) -> tuple[float, np.ndarray, np.ndarray] | None:
        """Block for the next frame; (timestamp s, world position, quaternion xyzw)."""

    def read_imu(self) -> tuple[float, np.ndarray, np.ndarray, np.ndarray] | None:
        """Newest IMU sample; (sensor timestamp s, quaternion xyzw, raw angular
        velocity, linear acceleration m/s^2 including gravity's reaction). The same sample may be returned again if none is newer."""

    def close(self) -> None: ...


@dataclass(frozen=True)
class State:
    phi: float              # rad, + right side down
    theta: float            # rad, + nose down
    psi: float              # rad, + counter-clockwise from above
    p: float                # rad/s
    q: float
    r: float
    v_heading: np.ndarray   # m/s (right, up, backward) in the heading frame
    pose_time: float        # monotonic time of the last camera pose
    # Not used for control, only reported:
    position: tuple[float, float, float] = (0.0, 0.0, 0.0)  # m, world, from the camera
    heading: float = 0.0    # rad, psi of the camera pose; the IMU's own psi can differ
    imu_time: float = 0.0   # s, sensor clock
    # For the blind descent only:
    a_up: float = math.nan  # m/s^2, from the IMU, world up, 0 at rest; nan if unknown

    @property
    def tilt(self) -> float:
        """Angle between body up and world up, rad in [0, pi]."""
        return total_tilt(self.phi, self.theta)


class Pose(NamedTuple):
    """The newest camera pose, as PoseTracker publishes it."""
    v_heading: np.ndarray   # m/s, filtered, heading frame
    time: float             # monotonic arrival time
    position: tuple[float, float, float] = (0.0, 0.0, 0.0)
    heading: float = 0.0


def rotation_matrix(quat) -> np.ndarray:
    """Body-to-world rotation matrix from a unit quaternion (x, y, z, w)."""
    x, y, z, w = np.asarray(quat, dtype=float) / np.linalg.norm(quat)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def attitude(quat) -> tuple[float, float, float]:
    """(phi, theta, psi) for R = Ry(psi) . Rx(-theta) . Rz(-phi).

    Heading is the first rotation, so it has the full (-pi, pi] range and the
    tilt angles depend only on the world-up components of the body axes, i.e.
    they do not change with heading.
    """
    R = rotation_matrix(quat)
    psi = math.atan2(R[0, 2], R[2, 2])
    theta = math.atan2(R[1, 2], math.hypot(R[0, 2], R[2, 2]))
    phi = -math.atan2(R[1, 0], R[1, 1])
    return phi, theta, psi


def total_tilt(phi: float, theta: float) -> float:
    """Angle between body up and world up, also past 90 degrees."""
    return math.acos(max(-1.0, min(1.0, math.cos(phi) * math.cos(theta))))


def world_to_heading(v_world, psi: float) -> np.ndarray:
    """Rotate a world vector by -psi about +Y into the heading frame."""
    c, s = math.cos(psi), math.sin(psi)
    x, y, z = v_world
    return np.array([c * x - s * z, y, s * x + c * z])


def body_rates(gyro_raw) -> tuple[float, float, float]:
    """Raw IMU angular velocity -> (p, q, r) in rad/s."""
    w = config.GYRO_TO_BODY @ np.asarray(gyro_raw, dtype=float)
    if config.GYRO_IN_DEG_PER_S:
        w = np.radians(w)
    wx, wy, wz = w
    return -wz, -wx, wy


def climb_acceleration(quat, accel_raw) -> float:
    """World-up acceleration, m/s^2, from an accelerometer that reads +G along
    world up at rest. A small attitude error hardly matters: gravity's share
    of it grows only with its square."""
    return float((rotation_matrix(quat) @ config.GYRO_TO_BODY @ np.asarray(accel_raw, dtype=float))[1]) - config.G


class VelocityEstimator:
    """Finite-difference velocity on pose timestamps, first-order low-pass.
    Steps faster than MAX_POSE_SPEED are tracking jumps and are rejected."""

    def __init__(self, cutoff_hz: float = config.VELOCITY_FILTER_CUTOFF_HZ):
        self._tau = 1.0 / (2 * math.pi * cutoff_hz)
        self._last = None
        self.v_world = np.zeros(3)

    def update(self, t: float, position, quat) -> np.ndarray | None:
        """Feed one pose; return the filtered velocity in the heading frame, or
        None if the pose is rejected: it jumped, or its timestamp did not
        advance. The next pose is then measured from the rejected one."""
        position = np.asarray(position, dtype=float)
        last, self._last = self._last, (t, position)
        if last is not None:
            dt = t - last[0]
            step = position - last[1]
            if dt <= 0 or np.linalg.norm(step) > config.MAX_POSE_SPEED * dt:
                return None
            alpha = dt / (self._tau + dt)
            self.v_world = self.v_world + alpha * (step / dt - self.v_world)
        return world_to_heading(self.v_world, attitude(quat)[2])


class PoseTracker:
    """Runs camera.grab_pose() on a thread and publishes the latest velocity."""

    def __init__(self, camera: Camera, clock=time.monotonic):
        self._camera = camera
        self._clock = clock
        self._velocity = VelocityEstimator()
        self._lock = threading.Lock()
        self._latest: Pose | None = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="pose", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)

    def latest(self) -> Pose | None:
        with self._lock:
            return self._latest

    def _run(self) -> None:
        failures = 0
        while not self._stop.is_set():
            try:
                sample = self._camera.grab_pose()
            except Exception:
                if failures == 0:
                    log.exception("Pose grab failed")
                sample = None
            if sample is not None and not all(np.all(np.isfinite(x)) for x in sample):
                sample = None  # would poison the velocity filter for good
            v = None
            if sample is not None:
                v = self._velocity.update(*sample)
                if v is None and failures == 0:
                    log.warning("Camera pose rejected: it jumped or its timestamp did not advance")
            if v is None:
                # Stale poses are caught by the controller's timeout. A grab
                # that fails at once must not spin and starve the control loop.
                failures += 1
                self._stop.wait(config.POSE_RETRY_S)
                continue
            if failures:
                log.warning("Pose tracking back after %d failed grabs or rejected poses", failures)
                failures = 0
            _, position, quat = sample
            pose = Pose(v, self._clock(), tuple(position), attitude(quat)[2])
            with self._lock:
                self._latest = pose


class StateEstimator:
    """Combines the IMU (read every call) with the tracker's latest velocity.

    Returns None unless the IMU sample is newer than the previous one, so a
    stalled IMU runs into the controller's IMU_TIMEOUT_S.
    """

    def __init__(self, camera: Camera, tracker: PoseTracker):
        self._camera = camera
        self._tracker = tracker
        self._last_imu_time = float("-inf")

    def read(self) -> State | None:
        imu = self._camera.read_imu()
        pose = self._tracker.latest()
        if imu is None or pose is None:
            return None
        imu_time, quat, gyro, accel = imu
        if not imu_time > self._last_imu_time:
            return None
        self._last_imu_time = imu_time
        return make_state(quat, gyro, *pose, imu_time=imu_time, accel_raw=accel)


def make_state(quat, gyro_raw, v_heading, pose_time: float, position=(0.0, 0.0, 0.0),
               heading: float = 0.0, imu_time: float = 0.0, accel_raw=(math.nan,) * 3) -> State | None:
    """Build a State, or None if any input is not finite. Only a bad
    acceleration is let through, as nan: normal flight does not need it."""
    if not (np.all(np.isfinite(quat)) and np.all(np.isfinite(gyro_raw))
            and np.all(np.isfinite(v_heading)) and np.linalg.norm(quat) > 0.5):
        return None
    phi, theta, psi = attitude(quat)
    p, q, r = body_rates(gyro_raw)
    return State(phi, theta, psi, p, q, r, np.asarray(v_heading, dtype=float), pose_time,
                 position, heading, imu_time, climb_acceleration(quat, accel_raw))
