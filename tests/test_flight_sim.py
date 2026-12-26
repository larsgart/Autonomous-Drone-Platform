"""Closed loop: real FlightController + LQR + mixer + estimator maths flying
the nonlinear simulator, through a 20 ms actuator hold and 60 Hz poses."""

import math

import numpy as np
import pytest

from models import config
from models.flight_controller import Phase
from tests.harness import Flight
from tests.sim import QuadSim, quat_axis_angle, quat_mul

HEADINGS = [0, 90, 180, -135]


def flying(heading_deg=0.0, **sim_args):
    f = Flight(QuadSim(heading=math.radians(heading_deg), **sim_args))
    f.take_off()
    return f


def upset(sim):
    """Knock it 20 deg about an arbitrary horizontal body axis, plus a spin."""
    sim.quat = quat_mul(sim.quat, quat_axis_angle([1, 0, 0.6], math.radians(20)))
    sim.omega += [1.0, 0.0, -1.0]


@pytest.mark.parametrize("heading", HEADINGS)
def test_recovers_from_attitude_disturbance(heading):
    f = flying(heading)
    alt = f.sim.pos[1]
    upset(f.sim)
    f.run(2.0)
    assert math.degrees(f.sim.tilt()) < 2.0
    assert np.linalg.norm(f.sim.omega) < 0.1
    f.run(3.0)
    assert np.linalg.norm(f.sim.vel) < 0.1
    assert abs(f.sim.pos[1] - alt) < 0.5
    assert f.fc.phase is Phase.FLYING


@pytest.mark.parametrize("axis", [(0, 0, 1), (1, 0, 0)], ids=["roll", "pitch"])
def test_longer_tilt_cutoff_lets_a_flipped_drone_right_itself(monkeypatch, axis):
    """The other side of TILT_CUTOFF_SAMPLES: 170 deg from hover takes the
    simulated drone about 0.2 s to get back under the cutoff."""
    monkeypatch.setattr(config, "TILT_CUTOFF_SAMPLES", round(0.25 * config.CONTROL_RATE_HZ))
    f = Flight()
    f.take_off(3.0)
    f.sim.quat = quat_mul(f.sim.quat, quat_axis_angle(axis, math.radians(170)))
    f.run(4.0)
    assert f.fc.phase is Phase.FLYING
    assert math.degrees(f.sim.tilt()) < 2.0
    assert f.sim.pos[1] > 1.0


@pytest.mark.parametrize("heading", HEADINGS)
@pytest.mark.parametrize("stick,expect_fwd,expect_right",
                         [(dict(pitch=0.5), 1.0, 0.0), (dict(pitch=-0.5), -1.0, 0.0),
                          (dict(roll=0.5), 0.0, 1.0), (dict(roll=-0.5), 0.0, -1.0)])
def test_horizontal_sticks_move_along_the_drones_own_axes(heading, stick, expect_fwd, expect_right):
    f = flying(heading)
    psi0 = f.sim.heading()
    f.run(5.0, **stick)
    v = f.sim.vel
    # sim drag (0.15 N s/m) leaves ~12 % steady-state velocity error: no velocity integrator
    assert v @ f.sim.nose_dir() == pytest.approx(expect_fwd, abs=0.2)
    assert v @ f.sim.right_dir() == pytest.approx(expect_right, abs=0.2)
    assert abs(v[1]) < 0.1
    assert math.degrees(f.sim.tilt()) <= math.degrees(config.MAX_TILT) + 1
    assert abs(f.sim.heading() - psi0) < math.radians(3)


def test_full_stick_tilt_is_bounded():
    f = flying()
    peak = 0.0
    for _ in range(40):
        f.run(0.05, pitch=1.0, roll=1.0)
        peak = max(peak, f.sim.tilt())
    # MAX_TILT bounds each axis; combined tilt of two bounded axes
    bound = math.acos(math.cos(config.MAX_TILT) ** 2)
    assert math.degrees(peak) < math.degrees(bound) + 3


def test_centred_sticks_hold_velocity_without_returning_to_origin():
    f = flying(45)
    f.run(3.0, pitch=1.0)
    f.run(2.0, pitch=0.0)
    stop = f.sim.pos.copy()
    assert np.linalg.norm(stop[[0, 2]]) > 2.0
    f.run(10.0)
    assert np.linalg.norm(f.sim.vel) < 0.05
    assert np.linalg.norm(f.sim.pos - stop) < 0.3  # no pull back toward the origin


@pytest.mark.parametrize("true_hover", [40.0, 15.0])
def test_wrong_hover_guess_still_takes_off_and_tracks_climb_rate(true_hover):
    f = Flight(QuadSim(hover_throttle=true_hover))
    f.arm()
    f.run(6.0, throttle=0.5)
    assert f.sim.pos[1] > 1.0
    assert f.sim.vel[1] == pytest.approx(0.5 * config.MAX_CLIMB_RATE, abs=0.1)
    f.run(4.0, throttle=0.0)
    assert abs(f.sim.vel[1]) < 0.05
    assert f.motors.speeds == pytest.approx([true_hover] * 4, abs=1.0)


@pytest.mark.parametrize("heading", [0, 180])
def test_yaw_stick_right_turns_clockwise_from_above(heading):
    f = flying(heading)
    psi0 = f.sim.heading()
    f.run(3.0, yaw=0.5)
    turned = math.remainder(f.sim.heading() - psi0, 2 * math.pi)
    rate = 0.5 * config.MAX_YAW_RATE
    assert turned < 0
    assert f.sim.omega[1] == pytest.approx(-rate, abs=0.05)


# Stability envelope over plant mismatch. alpha scales the true roll/pitch/yaw
# authority (thrust per % x lever / inertia) relative to the controller's
# model: every physical constant is a placeholder. Measured envelope (max
# tilt 1 s window, 3 s after a 20 deg + spin upset), linear thrust:
#   20 ms hold / 30 ms motor lag: limit cycle below alpha ~0.5, stable to >= 6
#   40 ms hold / 60 ms motor lag: stable only for alpha ~0.67 .. 2
# A real prop's thrust ~ command^2 doubles the authority at hover; with the
# slow actuator that diverges already at alpha = 1.5. These cases pin the
# edges that hold today, and the nominal model with the slow actuator, so a
# retune cannot silently shrink them.
ENVELOPE = [
    # alpha, actuator hold s, motor lag s, thrust exponent
    (0.5, 0.02, 0.03, 1),
    (4.0, 0.02, 0.03, 1),
    (0.67, 0.04, 0.06, 1),
    (1.0, 0.04, 0.06, 1),
    (2.0, 0.04, 0.06, 1),
    (1.0, 0.04, 0.06, 2),
]


@pytest.mark.parametrize("alpha,hold,lag,exponent", ENVELOPE)
def test_stability_envelope_under_authority_mismatch(alpha, hold, lag, exponent):
    inertia = np.array((config.I_PITCH, config.I_YAW, config.I_ROLL)) / alpha
    f = Flight(QuadSim(inertia=inertia, motor_tau=lag, thrust_exponent=exponent, heading=0.7),
               actuator_period=hold)
    f.take_off()
    upset(f.sim)
    f.run(3.0)
    peak = 0.0
    for _ in range(40):
        f.run(0.025)
        peak = max(peak, f.sim.tilt())
    assert math.degrees(peak) < 2.5
    assert f.fc.phase is Phase.FLYING
