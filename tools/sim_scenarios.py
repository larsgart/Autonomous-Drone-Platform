"""
Simulated flights for tools/sim_viewer.py: the scenarios, and the Recorder
that samples a flight of the real controller for the replay page.
"""

from __future__ import annotations

import math
import sys
from collections.abc import Callable, Sequence
from contextlib import contextmanager
from pathlib import Path
from typing import NamedTuple

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from models import config  # noqa: E402
from models.estimator import attitude  # noqa: E402
from models.flight_controller import Phase, stick_positions, sticks_to_setpoint  # noqa: E402
from models.lqr import Setpoint  # noqa: E402
from tests.harness import Flight  # noqa: E402
from tests.sim import QuadSim, quat_axis_angle, quat_mul  # noqa: E402
from tools.viewer_page import prop_rpm  # noqa: E402

TICKS_PER_SAMPLE = 4  # 200 Hz control loop -> 50 Hz replay

COLUMNS = ("t", "x", "y", "z", "qx", "qy", "qz", "qw",
           "tilt", "phi", "theta", "want_tilt", "want_phi", "want_theta",
           "v_fwd", "v_right", "v_up", "est_fwd", "est_right", "est_up",
           "sp_fwd", "sp_right", "sp_up", "wind_x", "wind_y", "wind_z",
           "stick_roll", "stick_pitch", "stick_throttle", "stick_yaw", "arm_switch",
           "m0", "m1", "m2", "m3", "rpm0", "rpm1", "rpm2", "rpm3", "phase")

SOFT_LANDING = 1.0  # m/s


class Recorder:
    """Steps a Flight one control tick at a time and samples it. Units: m, s,
    deg (tilt and its roll and pitch parts phi, theta), motor percent and stick
    travel in [-1, 1]. Positions and wind are in the config world
    frame, velocities (actual v_, estimated est_, commanded sp_) in the heading
    frame."""

    def __init__(self, flight: Flight):
        self.flight = flight
        self.rows: list[list] = []
        self.events: list[dict] = []
        self._start = flight.sim.t
        self._ticks = 0
        self._phase = flight.fc.phase
        self.landed = False
        self.max_tilt = math.degrees(config.MAX_TILT)
        self._sample()

    def run(self, seconds: float, until_ground: bool = False,
            wind: Callable[[float], Sequence[float]] | None = None, **sticks) -> None:
        """Fly on. `wind` gives the wind for the time since this call."""
        f = self.flight
        if sticks:
            f.rc.set(**sticks)
        for tick in range(1, round(seconds / f.period) + 1):
            if wind is not None:
                f.sim.wind[:] = wind(tick * f.period)
            airborne, sink = not f.sim.on_ground(), -f.sim.vel[1]
            f.run(f.period)
            self._ticks += 1
            if f.fc.phase is not self._phase:
                self._phase = f.fc.phase
                self.mark(self._phase.value.capitalize())
            self.landed = airborne and f.sim.on_ground()
            if self.landed:
                self.mark(f"{'Touches down' if sink < SOFT_LANDING else 'Hits the ground'} at {sink:.1f} m/s")
            if self._ticks % TICKS_PER_SAMPLE == 0 or self.landed:
                self._sample()
            if self.landed and until_ground:
                return

    def change_wind(self, wind, seconds: float = 1.0) -> None:
        """Fly on while the wind builds up or dies down to `wind`."""
        start = self.flight.sim.wind.copy()
        self.run(seconds, wind=lambda t: start + (np.asarray(wind) - start) * min(t / seconds, 1.0))

    def mark(self, label: str) -> None:
        self.events.append({"t": round(self.flight.sim.t - self._start, 3), "label": label})

    def _sample(self) -> None:
        f, sim = self.flight, self.flight.sim
        # The sticks command a velocity only once the loop is closed.
        flying = f.fc.phase in (Phase.FLYING, Phase.LANDING)
        sp = f.fc._setpoint if f.fc.phase is Phase.LANDING else \
            sticks_to_setpoint(f.rc.channels) if flying else Setpoint()
        est = f.source.pose[0] if f.source.pose is not None else np.zeros(3)
        phi, theta, _ = attitude(sim.quat)
        want_phi, want_theta = f.fc.controller.tilt_setpoints(est, sp) if flying else f.fc._want_tilt
        want_tilt = math.acos(math.cos(want_phi) * math.cos(want_theta))
        values = [sim.t - self._start, *sim.pos, *sim.quat,
                  *np.degrees([sim.tilt(), phi, theta, want_tilt, want_phi, want_theta]),
                  sim.vel @ sim.nose_dir(), sim.vel @ sim.right_dir(), sim.vel[1],
                  -est[2], est[0], est[1], sp.v_fwd, sp.v_right, sp.v_up, *sim.wind, *stick_positions(f.rc.channels),
                  *sim.motors,
                  *prop_rpm(sim.thrusts())]
        self.rows.append([round(float(v), 4) for v in values] + [f.fc.phase.value])


def hovering(sim: QuadSim | None = None, altitude: float = 1.5, **flight_args) -> Recorder:
    flight = Flight(sim, **flight_args)
    flight.take_off(altitude)
    return Recorder(flight)


def upset(sim: QuadSim) -> None:
    sim.quat = quat_mul(sim.quat, quat_axis_angle([1, 0, 0.6], math.radians(20)))
    sim.omega += [1.0, 0.0, -1.0]


def fly_showcase() -> Recorder:
    """One flight through everything: hard stick work, wind, a shove, landing."""
    flight = Flight()
    flight.arm()
    rec = Recorder(flight)
    sim = flight.sim

    def leg(label: str, seconds: float, **sticks) -> None:
        rec.mark(label)
        rec.run(seconds, **sticks)

    leg("Full climb", 2.5, throttle=1.0)
    leg("Full forward", 2.0, pitch=1.0)
    leg("Slam into reverse", 2.0, pitch=-1.0)
    leg("Full right", 1.2, roll=1.0)
    leg("Full left", 1.2, roll=-1.0)
    leg("Full right again", 1.2, roll=1.0)
    leg("Corkscrew: forward, turning, climbing", 6.0, pitch=1.0, yaw=1.0, throttle=0.4)
    leg("Dive while turning back", 3.0, pitch=0.8, yaw=-1.0, throttle=-0.7)
    leg("Hands off", 2.5, throttle=0.0)
    rec.mark("Wind builds to 5 m/s, hands off")
    rec.change_wind([5.0, 0.0, 0.0])
    rec.run(2.0)
    leg("Leaning into the wind, it holds", 5.5)
    rec.mark("Shoved while holding in the wind")
    upset(sim)
    rec.run(3.0)
    rec.mark("Wind dies down")
    rec.change_wind([0.0, 0.0, 0.0])
    rec.run(1.5)
    rec.mark("Landing")
    rec.run(20.0, until_ground=True, throttle=-0.4)
    rec.run(0.5, throttle=-1.0)
    rec.run(1.0, throttle=-1.0, arm=False)
    return rec


@contextmanager
def flight_limits(tilt_deg: float, speed: float, climb: float, yaw_deg: float):
    """Raise the pilot's limits of models/config.py for one flight, and switch
    off the tilt cutoff: rolls and tumbles would disarm the drone."""
    raised = {"MAX_TILT": math.radians(tilt_deg), "MAX_HORIZONTAL_SPEED": speed,
              "MAX_CLIMB_RATE": climb, "MAX_YAW_RATE": math.radians(yaw_deg), "TILT_CUTOFF": math.inf}
    normal = {name: getattr(config, name) for name in raised}
    for name, value in raised.items():
        setattr(config, name, value)
    try:
        yield
    finally:
        for name, value in normal.items():
            setattr(config, name, value)


def tornado(speed: float, turn_rate: float, build_up: float = 1.0) -> Callable[[float], Sequence[float]]:
    """Wind whose direction swings round and round, with up- and downdraughts."""
    def wind(t: float) -> Sequence[float]:
        strength = speed * min(t / build_up, 1.0)
        return (strength * math.cos(turn_rate * t), 0.15 * strength * math.sin(3 * t),
                strength * math.sin(turn_rate * t))
    return wind


def fly_showcase_2() -> Recorder:
    """How much torture the controller takes with the pilot's limits raised."""
    with flight_limits(tilt_deg=50, speed=8.0, climb=4.0, yaw_deg=180):
        flight = Flight()
        flight.arm()
        rec = Recorder(flight)
        sim = flight.sim

        def leg(label: str, seconds: float, **options) -> None:
            rec.mark(label)
            rec.run(seconds, **options)

        def kick(label: str, spin, seconds: float) -> None:
            rec.mark(label)
            sim.omega += spin  # rad/s about the body's right, up and back axes
            rec.run(seconds)

        leg("Rocket launch", 2.0, throttle=1.0)
        leg("Full speed ahead", 1.6, pitch=1.0)
        leg("Full reverse", 1.6, pitch=-1.0)
        leg("Slalom right", 0.9, pitch=0.7, roll=1.0)
        leg("Slalom left", 0.9, pitch=0.7, roll=-1.0)
        leg("Slalom right", 0.9, pitch=0.7, roll=1.0)
        leg("Tight banked turn", 4.5, pitch=0.6, yaw=0.5)
        leg("Brake", 1.5, pitch=0.0)
        kick("Kicked into a triple roll", [0.0, 0.0, -75.0], 2.2)
        kick("Kicked again, tumbling", [30.0, 0.0, 0.0], 1.6)
        rec.mark("Rolled upside down")
        sim.quat = quat_mul(sim.quat, quat_axis_angle([0, 0, 1], math.radians(178)))
        rec.run(1.6)
        leg("Climb for the dive", 1.2, throttle=1.0)
        rec.mark("Dive at the ground")
        while sim.pos[1] > 1.6:
            rec.run(0.02, throttle=-1.0)
        leg("Pull out, skim the ground", 2.0, throttle=0.0, pitch=1.0)
        leg("Climb out in a spin", 2.2, throttle=0.8, yaw=1.0)
        storm = tornado(speed=20.0, turn_rate=2.0)
        leg("Tornado, 20 m/s", 5.0, throttle=0.0, wind=storm)
        rec.mark("Front-right motor loses 30 % of its thrust")
        sim.motor_gain[0] = 0.7
        rec.run(3.0, wind=lambda t: storm(t + 5.0))
        # With the motor at half thrust this roll costs 1 to 17 m of height,
        # depending on timing; at 70 % it recovers within 1 m every time.
        rec.mark("Kicked into a roll, in the storm, on a bad motor")
        sim.omega += [0.0, 0.0, 45.0]
        rec.run(3.0, wind=lambda t: storm(t + 8.0))
        rec.mark("Storm passes")
        rec.change_wind([0.0, 0.0, 0.0], 1.5)
        leg("Limps home on the bad motor", 3.0, throttle=-0.3)
        rec.run(30.0, until_ground=True, throttle=-0.2)
        if rec.landed:
            rec.run(0.3, throttle=-1.0)
            rec.run(1.0, throttle=-1.0, arm=False)
    return rec


def fly_takeoff() -> Recorder:
    rec = Recorder(Flight())
    rec.run(0.5, throttle=-1.0, arm=False)
    rec.run(config.ESC_ARM_SETTLE_S + 1.0, throttle=-1.0, arm=True)
    rec.mark("Throttle up")
    rec.run(3.0, throttle=0.5)
    rec.mark("Sticks centred")
    rec.run(3.0, throttle=0.0)
    return rec


def fly_sticks() -> Recorder:
    rec = hovering()
    for label, stick in (("Forward", dict(pitch=0.6)), ("Right", dict(roll=0.6)),
                         ("Yaw right", dict(yaw=1.0)), ("Forward again", dict(pitch=0.6)),
                         ("Sticks centred", {"pitch": 0.0})):
        rec.mark(label)
        rec.run(3.0, **stick)
    return rec


def fly_upset() -> Recorder:
    rec = hovering()
    rec.run(1.0)
    rec.mark("Shove")
    upset(rec.flight.sim)
    rec.run(5.0)
    return rec


def fly_wind() -> Recorder:
    rec = hovering()
    rec.run(1.0)
    rec.mark("Wind builds to 4 m/s, to the right")
    rec.change_wind([4.0, 0.0, 0.0])
    rec.run(8.0)
    return rec


def fly_weak_motors() -> Recorder:
    rec = hovering()
    rec.run(1.0)
    rec.mark("Left motors lose 5 % thrust")
    rec.flight.sim.motor_gain[:] = [1.0, 1.0, 0.95, 0.95]
    rec.run(9.0)
    return rec


def fly_pose_jump() -> Recorder:
    rec = hovering()
    rec.run(1.0)
    rec.mark("Camera position jumps 1 m to the right")
    rec.flight.source.pose_offset[0] += 1.0
    rec.run(4.0)
    return rec


def fly_vision_loss() -> Recorder:
    rec = hovering(altitude=3.0)
    rec.run(1.0)
    rec.mark("Camera tracking lost")
    rec.flight.source.alive = False
    rec.run(10.0, until_ground=True)
    rec.run(0.5)
    rec.mark("Pilot switches off")
    rec.run(0.5, arm=False)
    return rec


def fly_rc_loss() -> Recorder:
    rec = hovering(altitude=2.0)
    rec.run(1.5, pitch=0.6, throttle=0.6)
    rec.mark("Transmitter fails, sticks forward and up")
    rec.flight.rc.alive = False
    rec.run(20.0, until_ground=True)
    rec.run(3.0)
    return rec


def fly_flip() -> Recorder:
    rec = hovering(altitude=3.0)
    rec.run(1.0)
    rec.mark("Knocked upside down")
    sim = rec.flight.sim
    sim.quat = quat_mul(sim.quat, quat_axis_angle([0, 0, 1], math.radians(170)))
    rec.run(4.0, until_ground=True)
    return rec


def fly_stuck() -> Recorder:
    """Lying upside down after a crash: the body cannot move, the motors can."""
    rec = hovering()
    rec.mark("Crashed, stuck upside down")
    sim = rec.flight.sim
    sim.pos[1] = 0.05
    sim.vel[:] = 0.0
    sim.quat = quat_axis_angle([0, 0, 1], math.radians(170))
    pose = sim.pos.copy(), sim.quat.copy()
    free_advance = sim.advance

    def pinned_advance(commands, duration):
        free_advance(commands, duration)
        sim.pos[:], sim.quat = pose[0], pose[1].copy()
        sim.vel[:] = 0.0
        sim.omega[:] = 0.0

    sim.advance = pinned_advance
    rec.run(3.0)
    return rec


def fly_bad_model() -> Recorder:
    """A quadratic thrust curve and 1.5x authority on a slow actuator: outside
    the envelope pinned in tests/test_flight_sim.py."""
    inertia = np.array((config.I_PITCH, config.I_YAW, config.I_ROLL)) / 1.5
    rec = hovering(QuadSim(inertia=inertia, motor_tau=0.06, thrust_exponent=2), actuator_period=0.04)
    rec.run(0.5)
    rec.mark("Shove")
    upset(rec.flight.sim)
    rec.run(6.0, until_ground=True)
    return rec


class Scenario(NamedTuple):
    title: str
    description: str
    fly: Callable[[], Recorder]


SCENARIOS = {
    "showcase": Scenario("Showcase flight",
                         "Full-stick flying, wind, a shove and a landing in one go.", fly_showcase),
    "showcase-2": Scenario("Showcase flight II",
                           "Pure torture, with the pilot's limits raised to 8 m/s, 50° of tilt and 180°/s of yaw, "
                           "and the tilt cutoff switched off. The controller's gains are unchanged.", fly_showcase_2),
    "takeoff": Scenario("Arm and take off",
                        "The motors stay at zero while the ESCs settle, idle, then climb.", fly_takeoff),
    "sticks": Scenario("Fly with the sticks",
                       "Forward, right, a yaw turn, then forward along the new heading.", fly_sticks),
    "upset": Scenario("Recover from a shove",
                      "Tilted about 20° with a spin, from hover.", fly_upset),
    "wind": Scenario("Hold in wind",
                     "Sticks stay centred. The wind pushes the drone off until the tilt trim leans it into the wind.", fly_wind),
    "weak-motors": Scenario("Hold with weak motors",
                            "Both left motors run 5 % weak. The drone drifts briefly until the tilt trim cancels it.", fly_weak_motors),
    "pose-jump": Scenario("Camera position jump",
                          "The tracker relocalises. The estimator rejects the jump, so the drone holds still.",
                          fly_pose_jump),
    "vision-loss": Scenario("Camera tracking lost",
                            "It levels and sinks at a rate controlled with the IMU instead of falling. It cannot sense the "
                            "ground: the pilot switches off.",
                            fly_vision_loss),
    "rc-loss": Scenario("RC lost",
                        "With the camera still working it brakes, lands by itself and stops the motors at touchdown.",
                        fly_rc_loss),
    "flip": Scenario("Knocked upside down",
                     "The tilt cutoff disarms it in the air before it can right itself, so it falls.", fly_flip),
    "stuck": Scenario("Stuck upside down",
                      "After a crash the tilt cutoff stops the motors.", fly_stuck),
    "bad-model": Scenario("Airframe differs from the model",
                          "Slower motors and more thrust response than the gains were designed for.",
                          fly_bad_model),
}
