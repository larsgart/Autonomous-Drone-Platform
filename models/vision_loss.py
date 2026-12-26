"""
Landing without a camera: level on the IMU and sink on open-loop thrust.

Without poses there is no velocity, height or touchdown signal, so all that is
known about the climb axis is how much thrust held the drone up. While the
camera works, VisionLossDescent.observe() keeps an estimate of that from the
balance between the thrust sent and the change in climb rate. The climb
integrator is no substitute: it is off by over 15 % of the hover thrust while
the pilot works the throttle, more than the whole descent margin.
"""

from __future__ import annotations

import math

import numpy as np

from . import config
from .estimator import State


class VisionLossDescent:
    def __init__(self):
        self.reset()

    def reset(self) -> None:
        self.hover = config.HOVER_THROTTLE  # %, collective that holds height when level
        self.height = 0.0                   # m above takeoff
        self.tilt_trim = np.zeros(2)        # phi, theta, rad, at the last pose
        self._v_up = 0.0                    # m/s, predicted between poses
        self._airborne_s = 0.0              # since takeoff
        self._pose_time: float | None = None

    def observe(self, s: State, collective: float, tilt_trim, dt: float) -> None:
        """One closed-loop tick: the state it used and the collective it sent."""
        thrust = collective * math.cos(s.phi) * math.cos(s.theta)
        self._v_up += config.G * (thrust / self.hover - 1.0) * dt
        self.height += self._v_up * dt
        self._airborne_s = self._airborne_s + dt if self.height > 0.05 else 0.0
        if s.pose_time == self._pose_time:
            return  # nothing new was measured
        since_pose = dt if self._pose_time is None else s.pose_time - self._pose_time
        self._pose_time = s.pose_time
        v_up = float(s.v_heading[1])
        self.tilt_trim = np.array(tilt_trim)
        # Second-order observer with both poles at 1 / time, slowing down as
        # the flight goes on.
        time = float(np.clip(0.25 * self._airborne_s, config.HOVER_OBSERVER_START_S, config.HOVER_OBSERVER_TIME_S))
        error = v_up - self._v_up
        rate = since_pose / time
        self._v_up += min(2 * rate, 1.0) * error
        self.hover -= rate / time * self.hover / config.G * error
        self.hover = float(np.clip(self.hover, max(config.MOTOR_IDLE, config.HOVER_THROTTLE - config.HOVER_CORRECTION_LIMIT),
                                   config.HOVER_THROTTLE + config.HOVER_CORRECTION_LIMIT))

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
        sink = config.G * config.DESCENT_THRUST_CUT  # m/s^2
        fall = (self._v_up + math.sqrt(self._v_up ** 2 + 2 * sink * max(self.height, 0.0))) / sink
        return min(config.DESCENT_TIME_MARGIN * fall, config.DESCENT_MAX_S)
