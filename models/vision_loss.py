"""
Landing without a camera: level on the IMU and sink at a controlled rate.

Without poses, two things still tell how fast the drone sinks: the IMU's
acceleration, integrated since the last pose, and the thrust sent, compared
with the thrust that held the drone up. While the camera works,
VisionLossDescent.observe() keeps the estimates both need:

- The hover thrust, from the balance between the thrust sent and the change in
  climb rate. The climb integrator is no substitute: it is off by over 15 % of
  the hover thrust while the pilot works the throttle.
- The accelerometer's vertical bias and the climb rate right now, by comparing
  the integrated acceleration with the camera's climb rate.

The descent follows the acceleration, which sees drag, sag and a wrong hover
estimate. The thrust only sets a ceiling, so that a bad acceleration cannot
make the drone climb away. If the acceleration is unusable, the thrust stays at
a fixed cut below hover and the sink rate is not controlled.
"""

from __future__ import annotations

import logging
import math

import numpy as np

from . import config
from .estimator import State

log = logging.getLogger(__name__)


def usable(a_up: float) -> bool:
    return abs(a_up) <= config.ACCEL_MAX  # False for nan


class VisionLossDescent:
    def __init__(self):
        self.reset()

    def reset(self) -> None:
        self.hover = config.HOVER_THROTTLE  # %, collective that holds height when level
        self.height = 0.0                   # m above takeoff
        self.tilt_trim = np.zeros(2)        # phi, theta, rad, at the last pose
        self.accel_bias = 0.0               # m/s^2, world up
        self.v_accel: float | None = None   # m/s up, integrated acceleration; None if unusable
        self._v_up = 0.0                    # m/s up, predicted from the thrust between poses
        self._airborne_s = 0.0              # since takeoff
        self._pose_time: float | None = None
        self._aim = -config.DESCENT_SINK_RATE  # m/s up, during the descent

    def observe(self, s: State, collective: float, tilt_trim, dt: float) -> None:
        """One closed-loop tick: the state it used and the collective it sent."""
        thrust = collective * math.cos(s.phi) * math.cos(s.theta)
        self._v_up += config.G * (thrust / self.hover - 1.0) * dt
        self.height += self._v_up * dt
        self._airborne_s = self._airborne_s + dt if self.height > 0.05 else 0.0
        self._integrate_acceleration(s, dt)
        if s.pose_time == self._pose_time:
            return  # nothing new was measured
        since_pose = dt if self._pose_time is None else s.pose_time - self._pose_time
        self._pose_time = s.pose_time
        v_up = float(s.v_heading[1])
        self.tilt_trim = np.array(tilt_trim)
        self._learn_accel_bias(s, v_up, since_pose)
        # Second-order observer with both poles at 1 / time, slowing down as
        # the flight goes on.
        time = self._observer_time(config.HOVER_OBSERVER_TIME_S)
        error = v_up - self._v_up
        rate = since_pose / time
        self._v_up += min(2 * rate, 1.0) * error
        self.hover -= rate / time * self.hover / config.G * error
        self.hover = float(np.clip(self.hover, max(config.MOTOR_IDLE, config.HOVER_THROTTLE - config.HOVER_CORRECTION_LIMIT),
                                   config.HOVER_THROTTLE + config.HOVER_CORRECTION_LIMIT))

    def _observer_time(self, longest: float) -> float:
        return float(np.clip(0.25 * self._airborne_s, config.HOVER_OBSERVER_START_S, longest))

    def _integrate_acceleration(self, s: State, dt: float) -> None:
        if not usable(s.a_up):
            self.v_accel = None  # lost until a pose gives the climb rate again
        elif self.v_accel is not None:
            self.v_accel += (s.a_up - self.accel_bias) * dt

    def _learn_accel_bias(self, s: State, v_up: float, since_pose: float) -> None:
        """The same observer as for the hover thrust."""
        if self.v_accel is None:
            self.v_accel = v_up if usable(s.a_up) else None
            return
        time = self._observer_time(config.ACCEL_BIAS_TIME_S)
        rate = since_pose / time
        error = v_up - self.v_accel
        self.v_accel += min(2 * rate, 1.0) * error
        self.accel_bias -= rate / time * error

    def start(self) -> float:
        """The camera is lost: s from now until the motors must stop."""
        if self.v_accel is not None and abs(self.accel_bias) > config.ACCEL_MAX_BIAS:
            self.v_accel = None
        if self.v_accel is None:
            log.warning("No usable acceleration (bias %.2f m/s^2): sink rate not controlled", self.accel_bias)
        else:
            self._v_up = self.v_accel
        self._aim = -config.DESCENT_SINK_RATE
        return self.time_limit()

    def sink(self, s: State, dt: float) -> float:
        """Collective for one tick of the descent."""
        self._integrate_acceleration(s, dt)
        if self.v_accel is None:
            return self.collective(s.tilt, config.DESCENT_THRUST_CUT)
        self._aim -= config.DESCENT_SINK_GROWTH * dt
        # The thrust knows nothing of drag, so on its own it believes in too
        # much sink. Raising it to the measured rate only lowers the ceiling.
        self._v_up = max(self._v_up, self.v_accel)
        change = config.DESCENT_SINK_GAIN / config.G * min(
            self._aim - self.v_accel, self._aim + config.DESCENT_SINK_SLACK - self._v_up)
        change = float(np.clip(change, -config.DESCENT_MAX_CUT, config.DESCENT_MAX_BRAKE))
        self._v_up += config.G * change * dt
        return self.collective(s.tilt, -change)

    def collective(self, tilt: float, thrust_cut: float = 0.0) -> float:
        """Motor percent that gives this fraction less than the hover thrust at this tilt."""
        level = self.hover * (1.0 - thrust_cut)
        return min(level / max(math.cos(tilt), math.cos(config.MAX_TILT)), config.MOTOR_MAX)

    def tilt_setpoints(self, roll_stick: float, pitch_stick: float) -> tuple[float, float]:
        """(phi, theta) in rad: the sticks tilt the drone directly, on top of the trim."""
        sticks = config.DESCENT_MAX_TILT * np.array([roll_stick, pitch_stick])
        phi, theta = np.clip(sticks + self.tilt_trim, -config.MAX_TILT, config.MAX_TILT)
        return float(phi), float(theta)

    def time_limit(self) -> float:
        """s from now until the motors must stop: the predicted time to the
        takeoff level without air drag, with a margin."""
        height, v_up = max(self.height, 0.0), self._v_up
        if self.v_accel is None:  # open loop
            turn_s, sink, growth = 0.0, -v_up, config.G * config.DESCENT_THRUST_CUT
        else:  # first the time to reach the aimed sink rate, then follow it
            brake = config.G * config.DESCENT_MAX_CUT
            turn_s = max(v_up + config.DESCENT_SINK_RATE, 0.0) / brake
            height = max(height + v_up * turn_s - brake * turn_s ** 2 / 2, 0.0)
            sink, growth = config.DESCENT_SINK_RATE, config.DESCENT_SINK_GROWTH
        fall = (math.sqrt(sink ** 2 + 2 * growth * height) - sink) / growth
        return min(config.DESCENT_TIME_MARGIN * (turn_s + fall), config.DESCENT_MAX_S)
