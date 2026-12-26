import math
import threading
import time

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from models import config
from models.flight_controller import Phase
from tests.harness import Flight
from tests.sim import QuadSim, quat_axis_angle, rotate
from models.estimator import (PoseTracker, StateEstimator, VelocityEstimator, attitude,
                              body_rates, climb_acceleration, make_state, world_to_heading)

HEADINGS = np.radians([-179, -135, -90, -45, 0, 30, 45, 90, 135, 170, 180])
TILTS = np.radians([(0, 0), (5, 0), (0, 5), (-10, 7), (20, -15), (30, 30)])


def orientation(phi, theta, psi):
    """Physical construction, independent of models.estimator: turn to
    heading psi (about world up), tip the nose down by theta (about the
    heading-frame right axis), then drop the right side by phi (about the
    body's forward axis)."""
    return (Rotation.from_rotvec([0, psi, 0])
            * Rotation.from_rotvec([-theta, 0, 0])
            * Rotation.from_rotvec([0, 0, -phi]))


@pytest.mark.parametrize("psi", HEADINGS)
@pytest.mark.parametrize("phi,theta", TILTS)
def test_attitude_matches_ground_truth_at_any_heading(psi, phi, theta):
    rot = orientation(phi, theta, psi)
    got = attitude(rot.as_quat())  # scipy and ZED both use (x, y, z, w)
    wrapped = math.atan2(math.sin(psi), math.cos(psi))
    assert got[0] == pytest.approx(phi, abs=1e-9)
    assert got[1] == pytest.approx(theta, abs=1e-9)
    assert math.isclose(math.cos(got[2] - wrapped), 1.0, abs_tol=1e-12)


@pytest.mark.parametrize("psi", HEADINGS)
def test_attitude_signs_are_physical(psi):
    right_down = orientation(math.radians(5), 0, psi)
    assert right_down.apply([1, 0, 0])[1] < 0          # body right axis points below horizon
    assert attitude(right_down.as_quat())[0] > 0
    nose_down = orientation(0, math.radians(5), psi)
    assert nose_down.apply([0, 0, -1])[1] < 0          # nose points below horizon
    assert attitude(nose_down.as_quat())[1] > 0


def test_heading_increases_counter_clockwise_through_180():
    psis = [attitude(Rotation.from_rotvec([0, math.radians(a), 0]).as_quat())[2]
            for a in range(0, 360, 10)]
    steps = np.diff(np.unwrap(psis))
    assert np.all(steps > 0)
    assert np.unwrap(psis)[-1] == pytest.approx(math.radians(350))


def test_body_rates_map_axes_and_units():
    deg = 180 / math.pi if config.GYRO_IN_DEG_PER_S else 1.0
    # rotation about +Z (backward) lifts the right side: phi decreasing
    assert body_rates(np.array([0, 0, 1.0]) * deg) == pytest.approx((-1.0, 0, 0))
    # rotation about +X lifts the nose: theta decreasing
    assert body_rates(np.array([1.0, 0, 0]) * deg) == pytest.approx((0, -1.0, 0))
    # rotation about +Y is counter-clockwise from above: psi increasing
    assert body_rates(np.array([0, 1.0, 0]) * deg) == pytest.approx((0, 0, 1.0))


@pytest.mark.parametrize("psi", HEADINGS)
def test_velocity_toward_nose_is_forward_in_heading_frame(psi):
    nose = np.array([-math.sin(psi), 0, -math.cos(psi)])
    right = np.array([math.cos(psi), 0, -math.sin(psi)])
    v = world_to_heading(1.5 * nose + 0.5 * right + [0, 0.2, 0], psi)
    assert v == pytest.approx([0.5, 0.2, -1.5])  # (right, up, backward)


def test_velocity_estimator_converges_and_rotates_with_pose_heading():
    est = VelocityEstimator()
    psi = math.radians(90)  # nose along world -X
    quat = Rotation.from_rotvec([0, psi, 0]).as_quat()
    for i in range(120):  # 2 s of 60 Hz poses moving 1 m/s along world -X
        t = i / 60
        v = est.update(t, [-t, 1.0, 0.0], quat)
    assert v == pytest.approx([0, 0, -1.0], abs=1e-3)


LEVEL = np.array([0, 0, 0, 1.0])
FRAME = 1 / 60


def feed(est, velocity, frames=60, t=0.0, start=(0.0, 0.0, 0.0)):
    """Poses at 60 Hz moving at `velocity`; none may be rejected."""
    for i in range(1, frames + 1):
        position = np.asarray(start) + np.asarray(velocity) * i * FRAME
        assert est.update(t + i * FRAME, position, LEVEL) is not None
    return t + frames * FRAME, position


@pytest.mark.parametrize("jump", [(1.0, 0, 0), (0, 0.3, 0), (0, -0.3, 0)])
def test_one_pose_jump_leaves_velocity_unchanged(jump):
    est = VelocityEstimator()
    velocity = np.array([1.0, 0.2, -0.5])
    t, position = feed(est, velocity)
    before = est.v_world
    position = position + velocity * FRAME + jump
    assert est.update(t + FRAME, position, LEVEL) is None
    assert est.v_world == pytest.approx(before)
    feed(est, velocity, t=t + FRAME, start=position)  # measured from the jumped position
    assert est.v_world == pytest.approx(velocity, abs=1e-3)


def test_fast_flight_is_not_a_jump():
    """The fastest scenario, showcase-2, reaches 8.3 m/s."""
    velocity = [8.5 * 0.8, 0.0, -8.5 * 0.6]
    est = VelocityEstimator()
    feed(est, velocity)
    assert est.v_world == pytest.approx(velocity, abs=1e-2)


def test_dropped_frames_are_not_a_jump():
    est = VelocityEstimator()
    t, position = feed(est, [2.0, 0, 0])
    gap = 0.2  # 0.4 m at once, but at 2 m/s
    assert est.update(t + gap, position + [2.0 * gap, 0, 0], LEVEL) is not None


@pytest.mark.parametrize("dt", [0.0, -0.5])
def test_pose_timestamp_must_advance(dt):
    est = VelocityEstimator()
    t, position = feed(est, [1.0, 0, 0])
    before = est.v_world
    assert est.update(t + dt, position, LEVEL) is None
    assert est.v_world == pytest.approx(before)
    feed(est, [1.0, 0, 0], t=t + dt, start=position)  # a clock that went back recovers


@pytest.mark.parametrize("jump", [(1.0, 0, 0), (0, 0.3, 0)])
def test_pose_jump_in_flight_barely_moves_the_drone(jump):
    f = Flight()
    f.take_off()
    start = f.sim.pos.copy()
    f.source.pose_offset += jump
    for _ in range(40):
        f.run(0.05)
        assert math.degrees(f.sim.tilt()) < 1.0
        assert np.linalg.norm(f.sim.pos - start) < 0.05
    assert f.fc.phase is Phase.FLYING


def test_continuous_pose_jumps_count_as_lost_tracking():
    f = Flight()
    f.take_off()
    read, sign = f.source.read, [1]

    def jumping_read():
        if f.clock() >= f.source.next_pose:
            sign[0] = -sign[0]
            f.source.pose_offset[0] = 0.5 * sign[0]
        return read()

    f.source.read = jumping_read
    f.run(config.POSE_TIMEOUT_S - 0.05)
    assert f.fc.phase is Phase.FLYING
    f.run(0.1)
    assert f.fc.phase is Phase.DESCENDING


@pytest.mark.parametrize("axis", [[1, 0, 0], [0, 0, 1], [1, 2, -1]])
def test_climb_acceleration_is_zero_at_rest_at_any_attitude_and_positive_going_up(axis):
    q = quat_axis_angle(axis, 0.6)
    down_turned = q * [-1, -1, -1, 1]
    for a_world in ([0, 0, 0], [0, 2.0, 0], [3.0, -1.5, 1.0]):
        reading = np.linalg.solve(config.GYRO_TO_BODY, rotate(down_turned, np.add(a_world, [0, config.G, 0])))
        assert climb_acceleration(q, reading) == pytest.approx(a_world[1])


def test_simulated_accelerometer_reads_like_the_real_one():
    """+G along body up at rest, 0 in free fall."""
    sim = QuadSim()
    sim.advance([0.0] * 4, 0.1)
    assert sim.accel_raw() == pytest.approx([0, config.G, 0])
    sim = QuadSim(altitude=5.0, drag=0.0)
    sim.motors[:] = 0.0
    sim.advance([0.0] * 4, 0.1)
    assert sim.accel_raw() == pytest.approx([0, 0, 0], abs=1e-9)


def test_bad_acceleration_does_not_cost_the_state():
    s = make_state([0, 0, 0, 1.0], np.zeros(3), np.zeros(3), 1.0, accel_raw=[np.nan, 0, 0])
    assert s is not None and math.isnan(s.a_up)


def test_make_state_rejects_non_finite_inputs():
    good = ([0, 0, 0, 1.0], [0, 0, 0], [0, 0, 0], 1.0)
    assert make_state(*good) is not None
    assert make_state([np.nan, 0, 0, 1.0], *good[1:]) is None
    assert make_state(good[0], [0, np.inf, 0], *good[2:]) is None
    assert make_state(*good[:2], [np.nan, 0, 0], 1.0) is None


class FakeCamera:
    def __init__(self):
        self.t = 0.0
        self.imu_ok = True
        self.imu_t = 0.0
        self.imu_frozen = False
        self.fail_next = False

    def grab_pose(self):
        time.sleep(0.002)
        if self.fail_next:
            self.fail_next = False
            raise RuntimeError("grab failed")
        self.t += 1 / 60
        return self.t, np.array([0.0, 0.0, -self.t]), np.array([0, 0, 0, 1.0])

    def read_imu(self):
        if not self.imu_ok:
            return None
        if not self.imu_frozen:
            self.imu_t += 0.0025  # 400 Hz IMU
        return self.imu_t, np.array([0, 0, 0, 1.0]), np.zeros(3), np.array([0.0, config.G, 0.0])


class NoPoseTracker:
    def latest(self):
        return np.zeros(3), 1.0


def test_repeated_imu_sample_is_not_fresh():
    """The SDK hands back its newest IMU sample, however old: a sample whose
    timestamp has not advanced must not count as a fresh reading, or the
    IMU stale timeout can never trip."""
    cam = FakeCamera()
    est = StateEstimator(cam, NoPoseTracker())
    assert est.read() is not None
    assert est.read() is not None
    cam.imu_frozen = True
    assert est.read() is None
    assert est.read() is None
    cam.imu_frozen = False
    assert est.read() is not None


class BrokenCamera(FakeCamera):
    """grab_pose() fails immediately, as the SDK does with the camera unplugged."""

    def __init__(self, raises):
        super().__init__()
        self.raises = raises
        self.grabs = 0

    def grab_pose(self):
        self.grabs += 1
        if self.raises:
            raise RuntimeError("camera gone")
        return None


@pytest.mark.parametrize("raises", [False, True])
def test_pose_tracker_backs_off_when_grab_fails_fast(raises, caplog):
    """A failing grab must not spin the pose thread (it would starve the
    control loop of the GIL and flood the log)."""
    cam = BrokenCamera(raises)
    tracker = PoseTracker(cam)
    tracker.start()
    time.sleep(0.2)
    tracker.stop()
    assert cam.grabs <= 0.2 / config.POSE_RETRY_S + 2
    assert len(caplog.records) <= 1
    assert tracker.latest() is None


def test_pose_tracker_skips_non_finite_poses():
    """One NaN pose must not poison the velocity filter for good."""
    cam = FakeCamera()
    real_grab = cam.grab_pose
    calls = []

    def grab():
        t, pos, quat = real_grab()
        calls.append(t)
        return (t, pos * np.nan, quat) if len(calls) == 3 else (t, pos, quat)

    cam.grab_pose = grab
    tracker = PoseTracker(cam)
    tracker.start()
    try:
        deadline = time.monotonic() + 2.0
        while len(calls) < 30:
            assert time.monotonic() < deadline
            time.sleep(0.01)
        pose = tracker.latest()
        assert pose.v_heading == pytest.approx([0, 0, -1.0], abs=0.1)
    finally:
        tracker.stop()


def test_pose_tracker_does_not_publish_jumps(caplog):
    cam = FakeCamera()
    real_grab = cam.grab_pose
    jumping = threading.Event()

    def grab():
        t, pos, quat = real_grab()
        if jumping.is_set():
            pos = pos + [round(t * 60) % 2, 0, 0]
        return t, pos, quat

    cam.grab_pose = grab
    tracker = PoseTracker(cam)
    tracker.start()
    try:
        time.sleep(0.1)
        jumping.set()
        time.sleep(0.05)
        stale = tracker.latest()
        time.sleep(0.1)
        assert tracker.latest() is stale
        assert len(caplog.records) == 1  # one warning, not one per frame
        jumping.clear()
        time.sleep(0.1)
        assert tracker.latest().time > stale.time
    finally:
        tracker.stop()


def test_pose_tracker_publishes_from_background_thread_and_survives_errors():
    cam = FakeCamera()
    cam.fail_next = True
    tracker = PoseTracker(cam)
    est = StateEstimator(cam, tracker)
    tracker.start()
    try:
        deadline = time.monotonic() + 2.0
        while (s := est.read()) is None or s.v_heading[2] > -0.9:
            assert time.monotonic() < deadline, "tracker never published"
            time.sleep(0.01)
        assert s.v_heading == pytest.approx([0, 0, -1.0], abs=0.1)  # forward at 1 m/s
        assert time.monotonic() - s.pose_time < 0.5
        cam.imu_ok = False
        assert est.read() is None
    finally:
        tracker.stop()
    assert not any(t.name == "pose" for t in threading.enumerate())
