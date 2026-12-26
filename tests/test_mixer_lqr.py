import numpy as np
import pytest

from models import config, lqr
from models.estimator import State
from models.lqr import Setpoint, VelocityController
from models.mixer import mix
from tests.sim import QuadSim

LO, HI = config.MOTOR_IDLE, config.MOTOR_MAX


def body_torque(speeds):
    """Torque the simulator's geometry produces for these speeds (no lag)."""
    sim = QuadSim()
    total = np.zeros(3)
    for r, u, s in zip(sim.positions, speeds, sim.spin):
        total += np.cross(r, [0, sim.k_thrust * u, 0])
        total[1] -= s * sim.k_torque * u
    return total  # body (X, Y, Z)


@pytest.mark.parametrize("axis,expect", [
    ("roll", (0, 0, -1)),   # +phi (right side down) = negative torque about +Z
    ("pitch", (-1, 0, 0)),  # +theta (nose down) = negative torque about +X
    ("yaw", (0, 1, 0)),     # +r (counter-clockwise from above) = positive about +Y
])
def test_mixer_signs_match_geometry(axis, expect):
    speeds = mix(50.0, **{"roll": 0, "pitch": 0, "yaw": 0, axis: 5.0})
    tau = body_torque(speeds)
    i = int(np.argmax(np.abs(expect)))
    assert np.sign(tau[i]) == expect[i]
    assert np.allclose(np.delete(tau, i), 0, atol=1e-12)


def test_mixer_unsaturated_is_linear():
    s = mix(40, 2, -3, 1)
    assert np.mean(s) == pytest.approx(40)


@pytest.mark.parametrize("collective,roll,pitch,yaw", [
    (98, 10, 0, 0), (2, 0, 10, 0), (50, 80, 80, 0), (95, 5, 5, 40), (50, 0, 0, 200),
])
def test_mixer_saturation_stays_in_range_and_keeps_attitude(collective, roll, pitch, yaw):
    s = np.array(mix(collective, roll, pitch, yaw))
    assert np.all(s >= LO - 1e-9) and np.all(s <= HI + 1e-9)
    want = body_torque(mix(50, roll, pitch, 0, lo=-1e9, hi=1e9))
    got = body_torque(s)
    # roll/pitch torque keeps its direction and is only reduced if it alone exceeds the range
    if 2 * (abs(roll) + abs(pitch)) <= HI - LO:
        assert got[[0, 2]] == pytest.approx(want[[0, 2]])
    else:
        assert np.dot(got[[0, 2]], want[[0, 2]]) > 0


def test_mixer_reduces_yaw_before_roll():
    s = mix(50, 30, 0, 60)
    assert body_torque(s)[2] == pytest.approx(body_torque(mix(50, 30, 0, 0))[2])
    assert 0 < body_torque(s)[1] < body_torque(mix(50, 0, 0, 60, lo=-1e9, hi=1e9))[1]


def test_gain_is_block_structured_and_stable():
    K = lqr.gain()
    A, B = lqr.model()
    assert np.all(np.linalg.eigvals(A - B @ K).real < -0.5)
    blocks = {lqr.COLLECTIVE: [lqr.V_UP, lqr.Z_UP], lqr.ROLL: [lqr.V_RIGHT, lqr.PHI, lqr.P],
              lqr.PITCH: [lqr.V_BACK, lqr.THETA, lqr.Q], lqr.YAW: [lqr.R]}
    for row, cols in blocks.items():
        others = np.delete(K[row], cols)
        assert np.allclose(others, 0, atol=1e-9), (row, K[row])


def state(**kw):
    base = dict(phi=0, theta=0, psi=0, p=0, q=0, r=0, v_heading=np.zeros(3), pose_time=0)
    base.update(kw)
    return State(**base)


def test_controller_tilt_setpoint_is_bounded():
    c = VelocityController()
    big = c.compute(state(), Setpoint(v_fwd=100.0, v_right=100.0), 0.005)
    # at level attitude and zero rate, roll/pitch commands equal K_angle * bounded tilt
    assert big.roll == pytest.approx(c.K[lqr.ROLL, lqr.PHI] * config.MAX_TILT)
    assert big.pitch == pytest.approx(c.K[lqr.PITCH, lqr.THETA] * config.MAX_TILT)


def airborne_controller():
    c = VelocityController()
    climb = state(v_heading=np.array([0.0, 1.0, 0.0]))
    for _ in range(round(1.5 * config.TRIM_MIN_CLIMB / 0.005)):
        c.compute(climb, Setpoint(), 0.005)
    assert not c.tilt_trim.any()
    return c


def test_tilt_trim_stops_winding_at_the_tilt_limit_but_can_unwind():
    c = airborne_controller()
    fast = Setpoint(v_right=5.0, v_fwd=-5.0)  # wants far more than MAX_TILT
    for _ in range(2000):
        c.compute(state(), fast, 0.005)
    assert not c.tilt_trim.any()

    c.tilt_trim[:] = config.MAX_TILT_TRIM, -config.MAX_TILT_TRIM
    c.compute(state(), Setpoint(v_right=-1.0, v_fwd=1.0), 0.005)
    assert c.tilt_trim[0] < config.MAX_TILT_TRIM and c.tilt_trim[1] > -config.MAX_TILT_TRIM


def test_tilt_trim_is_bounded_and_resets():
    c = airborne_controller()
    for _ in range(8000):
        c.compute(state(), Setpoint(v_right=0.5, v_fwd=-0.5), 0.005)
    assert c.tilt_trim == pytest.approx([config.MAX_TILT_TRIM, -config.MAX_TILT_TRIM])
    c.reset()
    assert c.tilt_setpoints(np.zeros(3), Setpoint()) == (0.0, 0.0)


def test_climb_integrator_stops_winding_once_collective_hits_idle():
    """Landed with the throttle stick low (descent commanded, v_up = 0): the
    integrator must stop where the collective reaches idle, not run on to the
    correction limit, or the next take-off waits for it to unwind."""
    c = VelocityController()
    K = c.K
    for _ in range(2000):
        cmd = c.compute(state(), Setpoint(v_up=-1.0), 0.005)
    assert cmd.collective == config.MOTOR_IDLE
    at_idle = (config.HOVER_THROTTLE - K[lqr.COLLECTIVE, lqr.V_UP] - config.MOTOR_IDLE) / K[lqr.COLLECTIVE, lqr.Z_UP]
    assert c.z_up == pytest.approx(at_idle, abs=0.01)


def test_climb_integrator_stops_winding_once_collective_hits_max():
    """Falling at 6 m/s with a climb commanded: the integrator must stop where
    the collective reaches MOTOR_MAX, not run on to the correction limit."""
    c = VelocityController()
    K = c.K
    v_err = -7.0
    for _ in range(2000):
        cmd = c.compute(state(v_heading=np.array([0.0, -6.0, 0.0])), Setpoint(v_up=1.0), 0.005)
    assert cmd.collective == config.MOTOR_MAX
    at_max = (config.HOVER_THROTTLE - K[lqr.COLLECTIVE, lqr.V_UP] * v_err - config.MOTOR_MAX) / K[lqr.COLLECTIVE, lqr.Z_UP]
    assert c.z_up == pytest.approx(at_max, abs=0.01)


def test_climb_integrator_is_bounded_and_resets():
    c = VelocityController()
    for _ in range(2000):
        cmd = c.compute(state(), Setpoint(v_up=1.0), 0.005)
    assert cmd.collective <= config.MOTOR_MAX
    limit = config.HOVER_CORRECTION_LIMIT / c.K[lqr.COLLECTIVE, lqr.Z_UP]
    assert abs(c.z_up) == pytest.approx(limit)
    c.reset()
    assert c.compute(state(), Setpoint(), 0.005).collective == pytest.approx(config.HOVER_THROTTLE)
