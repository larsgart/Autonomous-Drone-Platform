"""Losing the camera in flight: a level, open-loop descent on the IMU alone."""

import dataclasses
import math

import numpy as np
import pytest

from models import config
from models.flight_controller import Phase
from models.vision_loss import VisionLossDescent
from tests.harness import Flight
from tests.sim import QuadSim


def descending(altitude=3.0, sim=None, before_loss=(), telemetry=None) -> Flight:
    """`before_loss`: (seconds, sticks) legs flown after the hover, right up to the loss."""
    f = Flight(sim, telemetry=telemetry)
    f.take_off(altitude, timeout=60.0)
    f.run(3.0)
    for seconds, sticks in before_loss:
        f.run(seconds, **sticks)
    f.source.alive = False
    f.run(config.POSE_TIMEOUT_S + 2 * f.period)
    f.rc.set()
    assert f.fc.phase is Phase.DESCENDING
    return f


def land(f) -> tuple[float, float]:
    """Fly on to the ground. (sink rate at touchdown, m/s; seconds the motors run on after it)"""
    while not f.sim.on_ground():
        sink = -f.sim.vel[1]
        f.run(f.period)
        assert f.sim.t < 200
    touchdown = f.sim.t
    while f.fc.phase is not Phase.DISARMED:
        f.run(f.period)
    return sink, f.sim.t - touchdown


class Events:
    def __init__(self):
        self.labels = []

    def record(self, tick): ...

    def event(self, t, label):
        self.labels.append(label)


# ------------------------------------------------------------ entry and exit

def test_descent_starts_at_the_pose_timeout_and_not_before():
    f = Flight()
    f.take_off()
    f.source.alive = False
    f.run(config.POSE_TIMEOUT_S - 0.05)
    assert f.fc.phase is Phase.FLYING
    f.run(0.1)
    assert f.fc.phase is Phase.DESCENDING


def test_too_low_to_descend_disarms():
    f = Flight()
    f.arm()
    f.rc.set(throttle=0.3)
    while f.sim.pos[1] < 0.2:
        f.run(f.period)
    f.source.alive = False
    f.run(config.POSE_TIMEOUT_S + 2 * f.period)
    assert f.fc.phase is Phase.DISARMED


def test_returning_poses_do_not_end_the_descent():
    events = Events()
    f = descending(telemetry=events)
    f.source.alive = True
    f.run(1.0, throttle=1.0)
    assert f.fc.phase is Phase.DESCENDING and f.sim.vel[1] < 0
    assert events.labels.count("Camera pose is back; still landing") == 1


@pytest.mark.parametrize("cause", ["switch", "rc", "imu", "tilt", "non-finite", "bridge"])
def test_every_other_failsafe_still_disarms_at_once(cause):
    f = descending(altitude=10.0)
    delay = f.period
    if cause == "switch":
        f.rc.set(arm=False)
    elif cause == "rc":
        f.rc.alive = False
        delay = config.RC_TIMEOUT_S + 2 * f.period
    elif cause == "imu":
        f.source.read = lambda: None
        delay = config.IMU_TIMEOUT_S + 2 * f.period
    elif cause == "tilt":
        real_read = f.source.read
        f.source.read = lambda: dataclasses.replace(real_read(), phi=math.radians(90))
        delay = config.TILT_CUTOFF_SAMPLES * f.period
    elif cause == "non-finite":
        f.fc.descent.hover = math.nan
    else:
        f.motors.armed = False
        f.motors.output_speeds = lambda speeds: None
        delay = config.BRIDGE_STATUS_PERIOD_S + 2 * f.period
    f.run(delay)
    assert f.fc.phase is Phase.DISARMED
    assert f.motors.calls[-1] == "disarm" and not f.motors.armed


def test_every_tick_feeds_the_watchdog_until_the_time_limit_disarms():
    f = descending()
    f.fc._descent_ends = f.clock() + 1.0
    before, ticks = f.motors.commands, 0
    while f.fc.phase is Phase.DESCENDING:
        f.run(f.period)
        ticks += 1
        assert f.motors.commands - before == ticks
    assert ticks * f.period == pytest.approx(1.0, abs=3 * f.period)
    assert f.motors.calls[-1] == "disarm"


def test_time_limit_grows_with_height_and_climb_rate_and_is_capped():
    d = VisionLossDescent()
    d.height = 3.0
    hovering = d.time_limit()
    d._v_up = 1.0
    assert hovering < d.time_limit() < config.DESCENT_MAX_S
    d.height = 500.0
    assert d.time_limit() == config.DESCENT_MAX_S


# ------------------------------------------------------------ what it commands

def test_stale_velocity_and_position_do_not_reach_the_motors():
    a, b = descending(), descending()
    real_read = b.source.read
    b.source.read = lambda: dataclasses.replace(
        real_read(), v_heading=np.array([5.0, -5.0, 5.0]), position=(9.0, 9.0, 9.0), heading=2.0)
    for _ in range(100):
        a.run(a.period)
        b.run(b.period)
        assert a.motors.speeds == b.motors.speeds


def test_sticks_tilt_the_drone_on_top_of_the_frozen_trim_and_throttle_does_nothing():
    f = descending(altitude=10.0, sim=QuadSim(wind=(3.0, 0.0, 0.0)))
    trim = f.fc.descent.tilt_trim.copy()
    assert abs(trim[0]) > math.radians(2)              # leaning into the wind
    f.run(0.5)
    assert f.fc._want_tilt == pytest.approx(trim)
    collective = f.fc.descent.collective(0.0)
    f.run(0.5, roll=1.0, pitch=-1.0, throttle=1.0)
    assert f.fc._want_tilt == pytest.approx(trim + config.DESCENT_MAX_TILT * np.array([1, -1]))
    assert (f.fc.descent.tilt_trim == trim).all()
    assert f.fc.descent.collective(0.0) == collective and f.fc._setpoint.v_up == 0
    assert f.fc._state.phi == pytest.approx(f.fc._want_tilt[0], abs=math.radians(1.5))


def test_yaw_stick_still_turns():
    f = descending(altitude=10.0)
    f.run(1.0, yaw=1.0)
    assert f.fc._state.r == pytest.approx(-config.MAX_YAW_RATE, rel=0.2)


def test_no_climb_control_on_an_old_velocity():
    """Losing the camera just after a stick reversal must not leave the drone
    chasing the new climb rate, blind, until POSE_TIMEOUT_S."""
    f = Flight()
    f.take_off(3.0)
    f.run(1.0, throttle=-1.0)
    f.run(0.03, throttle=1.0)
    f.source.alive = False
    f.run(config.POSE_TIMEOUT_S - 0.03)
    assert f.fc.phase is Phase.FLYING and f.sim.vel[1] < 0.5


# ------------------------------------------------------------ hover estimate

@pytest.mark.parametrize("hover", [18.0, 25.0, 40.0])
@pytest.mark.parametrize("exponent", [1.0, 2.0])
def test_hover_estimate_holds_through_throttle_work(hover, exponent):
    f = Flight(QuadSim(hover_throttle=hover, thrust_exponent=exponent, drag=0.02))
    f.arm()
    for i, throttle in enumerate((1.0, 0.0, -0.7, 0.8, -0.8, 0.5)):
        f.rc.set(throttle=throttle)
        for _ in range(12):
            f.run(0.1)
            if f.sim.pos[1] > config.DESCENT_MIN_HEIGHT:  # or the "descent" would climb
                assert f.fc.descent.collective(0.0, config.DESCENT_THRUST_CUT) < 0.99 * hover
    assert f.fc.descent.hover == pytest.approx(hover, rel=0.05)
    assert f.fc.descent.height == pytest.approx(f.sim.pos[1], abs=0.3)


# ------------------------------------------------------------ simulated landings

FULL_CLIMB, FULL_SINK = dict(throttle=1.0), dict(throttle=-1.0)


@pytest.mark.parametrize("altitude,before_loss,sim", [
    (1.0, (), {}),
    (3.0, (), {}),
    (10.0, (), {}),
    (3.0, [(1.5, FULL_CLIMB)], {}),
    (3.0, [(0.35, FULL_CLIMB)], {}),
    (3.0, [(1.0, FULL_SINK)], {}),
    (3.0, [(1.0, FULL_SINK), (0.03, FULL_CLIMB)], {}),
    (3.0, [(3.0, dict(roll=1.0, pitch=1.0))], {}),
    (3.0, (), dict(wind=(5.0, 0.0, 0.0))),
    (3.0, (), dict(motor_gain=(1, 1, 0.95, 0.95))),
    (3.0, (), dict(hover_throttle=18.0)),
    (3.0, (), dict(hover_throttle=40.0)),
])
def test_descent_lands_far_softer_than_a_fall(altitude, before_loss, sim):
    """Without drag nothing but the thrust cut limits the speed."""
    f = descending(altitude, QuadSim(**({} if "wind" in sim else {"drag": 0.0}), **sim), before_loss)
    height = f.sim.pos[1]
    sink, motors_on = land(f)
    assert sink < 0.4 * math.sqrt(2 * config.G * height)
    assert motors_on < 4.0


def test_descent_with_twice_the_thrust_slope_still_beats_a_fall():
    """Thrust following command^2 doubles the effect of the thrust cut."""
    f = descending(3.0, QuadSim(thrust_exponent=2.0, drag=0.0))
    sink, _ = land(f)
    assert sink < 0.5 * math.sqrt(2 * config.G * 3.0)
