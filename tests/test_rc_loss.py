"""Losing RC in flight: a landing with the camera that ends itself."""

import dataclasses
import math

import numpy as np
import pytest

from models import config
from models.flight_controller import Phase
from tests.harness import Flight, hovering
from tests.sim import QuadSim

LOSS_S = config.RC_TIMEOUT_S + 0.02


def landing(altitude=1.5, sim=None, before_loss=()) -> Flight:
    """`before_loss`: (seconds, sticks) legs flown right up to the loss."""
    if sim is None:
        f = hovering(altitude)
    else:
        f = Flight(sim)
        f.take_off(altitude, timeout=60.0)
    for seconds, sticks in before_loss:
        f.run(seconds, **sticks)
    f.rc.alive = False
    f.run(LOSS_S)
    assert f.fc.phase is Phase.LANDING
    return f


def land(f) -> tuple[float, float]:
    """Fly on until disarmed. (sink rate at touchdown, m/s; seconds the motors run on after it)"""
    sink = 0.0
    while not f.sim.on_ground():
        sink = max(-f.sim.vel[1], 0.0)
        f.run(f.period)
        assert f.fc.phase is Phase.LANDING, f"motors cut at {f.sim.pos[1]:.2f} m"
    touchdown = f.sim.t
    while f.fc.phase is Phase.LANDING:
        f.run(f.period)
    assert f.fc.phase is Phase.DISARMED and not f.motors.armed
    return sink, f.sim.t - touchdown


FULL_CLIMB, FULL_SINK = dict(throttle=1.0), dict(throttle=-1.0)


@pytest.mark.parametrize("before_loss,sim", [
    ((), {}),
    ([(1.0, FULL_CLIMB)], {}),
    ([(0.7, FULL_SINK), (0.12, FULL_CLIMB)], {}),
    ([(1.5, dict(roll=1.0, pitch=1.0, yaw=1.0))], {}),
    ((), dict(wind=(5.0, 0.0, 0.0), drag=0.15)),
    ((), dict(motor_gain=(1, 1, 0.95, 0.95))),
    ((), dict(hover_throttle=18.0)),
    ((), dict(hover_throttle=40.0)),
    ([(1.0, FULL_CLIMB)], dict(thrust_exponent=2.0)),
], ids=["hover", "climbing", "reversing", "full sticks", "wind", "weak motors", "light", "heavy", "quadratic thrust"])
def test_lands_softly_and_stops_the_motors(before_loss, sim):
    f = landing(1.5, QuadSim(**{"drag": 0.02, **sim}) if sim else None, before_loss)
    sink, motors_on = land(f)
    assert sink < 0.7                                   # a fall from 1 m: 4.4
    assert np.hypot(f.sim.vel[0], f.sim.vel[2]) < 0.1
    assert motors_on < 3.5


def test_camera_noise_does_not_hide_the_touchdown():
    f = landing(1.0)
    rng, update = np.random.default_rng(0), f.source.velocity.update
    f.source.velocity.update = lambda t, position, quat: update(t, position + rng.normal(0, 0.003, 3), quat)
    assert land(f)[1] < 4.0


def test_updraft_is_not_a_touchdown():
    """It holds the drone up at low thrust, without a climb rate for a moment."""
    f = landing(2.0, QuadSim(drag=0.3))
    for wind_up in (4.0, -4.0, 4.0, 0.0):
        f.sim.wind[1] = wind_up
        f.run(1.0)
        assert f.fc.phase is Phase.LANDING
    land(f)


def test_rc_lost_on_the_ground_after_a_landing_stops_the_motors():
    f = hovering(0.5)
    f.run(2.5, throttle=-1.0)
    assert f.sim.on_ground() and f.fc.phase is Phase.FLYING
    f.rc.alive = False
    f.run(LOSS_S + 2.0)
    assert f.fc.phase is Phase.DISARMED


def test_returning_rc_gives_control_back_only_after_landing_and_a_switch_flip():
    f = landing(0.5)
    f.rc.alive = True
    f.run(0.5, roll=1.0, yaw=1.0, throttle=1.0)
    assert f.fc.phase is Phase.LANDING
    assert f.fc._setpoint == dataclasses.replace(f.fc._setpoint, v_right=0.0, v_fwd=0.0, r=0.0,
                                                 v_up=-config.LANDING_SINK_RATE)
    land(f)
    f.run(0.2, throttle=-1.0, arm=True)
    assert f.fc.phase is Phase.DISARMED
    f.flip_arm_switch()
    assert f.fc.phase is Phase.SETTLING


def test_returning_rc_with_the_switch_off_cuts_the_motors_at_once():
    f = landing()
    f.rc.alive = True
    f.run(f.period, arm=False)
    assert f.fc.phase is Phase.DISARMED and not f.motors.armed


@pytest.mark.parametrize("cause", ["imu", "tilt", "non-finite", "bridge"])
def test_other_failsafes_still_disarm_at_once(cause):
    f = landing()
    delay = f.period
    if cause == "imu":
        f.source.read = lambda: None
        delay = config.IMU_TIMEOUT_S + 2 * f.period
    elif cause == "tilt":
        real_read = f.source.read
        f.source.read = lambda: dataclasses.replace(real_read(), phi=math.radians(90))
        delay = config.TILT_CUTOFF_SAMPLES * f.period
    elif cause == "non-finite":
        f.fc.controller.z_up = math.nan
    else:
        f.motors.armed = False
        f.motors.output_speeds = lambda speeds: None
        delay = config.BRIDGE_STATUS_PERIOD_S + 2 * f.period
    f.run(delay)
    assert f.fc.phase is Phase.DISARMED and f.motors.calls[-1] == "disarm"


def test_lasting_spi_error_still_ends_the_loop():
    f = landing()

    def broken(speeds):
        raise OSError("bus gone")

    f.motors.output_speeds = broken
    with pytest.raises(OSError):
        f.run(2 * config.BRIDGE_ERROR_TIMEOUT_S)


def test_every_tick_feeds_the_watchdog_until_the_time_limit():
    f = landing()
    f.fc._landing_ends = f.clock() + 0.5
    before, ticks = f.motors.commands, 0
    while f.fc.phase is Phase.LANDING:
        f.run(f.period)
        ticks += 1
        assert f.motors.commands - before == ticks
    assert ticks * f.period == pytest.approx(0.5, abs=3 * f.period)
    assert f.motors.calls[-1] == "disarm"


def test_time_limit_allows_for_the_height():
    low, high = landing(0.5), landing(3.0)
    assert high.fc._landing_ends - high.clock() > low.fc._landing_ends - low.clock() + 5.0
    assert low.fc._landing_ends - low.clock() > 2.0 * low.sim.pos[1] / config.LANDING_SINK_RATE


# ------------------------------------------------------------ RC and camera both lost

def lose_camera(f):
    f.source.alive = False
    f.run(config.POSE_TIMEOUT_S + 2 * f.period)


def test_losing_the_camera_too_starts_the_blind_descent():
    f = landing(3.0)
    lose_camera(f)
    assert f.fc.phase is Phase.DESCENDING


def test_losing_the_camera_too_near_the_ground_disarms():
    f = landing(0.5)
    while f.sim.pos[1] > 0.3:
        f.run(f.period)
    lose_camera(f)
    assert f.fc.phase is Phase.DISARMED


def test_blind_descent_goes_on_without_rc_and_with_centred_sticks():
    f = hovering(3.0)
    lose_camera(f)
    f.run(0.1, roll=1.0, yaw=1.0)
    ends = f.fc._descent_ends
    f.rc.alive = False
    f.run(LOSS_S)
    assert f.fc.phase is Phase.DESCENDING and f.fc._descent_ends == ends
    assert f.fc._want_tilt == pytest.approx(f.fc.descent.tilt_trim) and f.fc._setpoint.r == 0
    f.rc.alive = True                                   # back, but the sticks stay ignored
    f.run(0.1)
    assert f.fc._want_tilt == pytest.approx(f.fc.descent.tilt_trim)
    f.rc.alive = False
    while f.fc.phase is Phase.DESCENDING:
        f.run(f.period)
    assert f.sim.on_ground() and f.clock() == pytest.approx(ends, abs=3 * f.period)
