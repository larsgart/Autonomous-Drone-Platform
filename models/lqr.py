"""
Heading-frame velocity LQR with integral action: on climb rate as an LQR
state, on horizontal velocity as a bounded trim of the tilt setpoint.

State (9), all in the heading frame so the gain is valid at any heading:
    [v_right, v_up, v_back, phi, theta, p, q, r, z_up]
    z_up = integral of (v_up - v_up_ref), the hover-thrust correction
Control (4), in motor percent, positive senses defined by mixer.mix():
    [collective, roll (toward +phi), pitch (toward +theta), yaw (toward +r)]

Linearised about hover from the airframe constants in models.config. There
are no position states: centred sticks hold velocity, not a point in space.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.linalg import solve_continuous_are

from . import config
from .estimator import State

STATES = ("v_right", "v_up", "v_back", "phi", "theta", "p", "q", "r", "z_up")
CONTROLS = ("collective", "roll", "pitch", "yaw")
(V_RIGHT, V_UP, V_BACK, PHI, THETA, P, Q, R, Z_UP) = range(len(STATES))
COLLECTIVE, ROLL, PITCH, YAW = range(len(CONTROLS))

# Cost weights, diagonal, in STATES / CONTROLS order.
Q_WEIGHTS = (16.0, 30.0, 16.0, 80.0, 80.0, 1.0, 1.0, 30.0, 150.0)
R_WEIGHTS = (1.0, 1.0, 1.0, 1.0)


def control_effectiveness() -> tuple[float, float, float, float]:
    """d(v_up)/dt, d(p)/dt, d(q)/dt, d(r)/dt per percent of each control.

    A control of u percent adds +-u to every motor as in mixer.mix(), so
    each axis gets 4 motors x lever arm x thrust per percent.
    """
    k = config.THRUST_PER_PERCENT
    lever_x = np.mean([abs(x) for x, _ in config.MOTOR_POSITIONS])
    lever_z = np.mean([abs(z) for _, z in config.MOTOR_POSITIONS])
    return (4 * k / config.MASS,
            4 * k * lever_x / config.I_ROLL,
            4 * k * lever_z / config.I_PITCH,
            4 * k * config.YAW_TORQUE_PER_THRUST / config.I_YAW)


def model() -> tuple[np.ndarray, np.ndarray]:
    a_up, a_roll, a_pitch, a_yaw = control_effectiveness()
    A = np.zeros((9, 9))
    A[V_RIGHT, PHI] = config.G      # right side down accelerates right
    A[V_BACK, THETA] = -config.G    # nose down accelerates forward (-Z)
    A[PHI, P] = A[THETA, Q] = 1.0
    A[Z_UP, V_UP] = 1.0
    B = np.zeros((9, 4))
    B[V_UP, COLLECTIVE] = a_up
    B[P, ROLL] = a_roll
    B[Q, PITCH] = a_pitch
    B[R, YAW] = a_yaw
    return A, B


def gain() -> np.ndarray:
    A, B = model()
    Q, R = np.diag(Q_WEIGHTS), np.diag(R_WEIGHTS)
    return np.linalg.solve(R, B.T @ solve_continuous_are(A, B, Q, R))


@dataclass(frozen=True)
class Setpoint:
    v_right: float = 0.0  # m/s, heading frame
    v_fwd: float = 0.0
    v_up: float = 0.0
    r: float = 0.0        # rad/s, + counter-clockwise from above


@dataclass(frozen=True)
class Command:
    collective: float     # motor percent including the hover estimate
    roll: float
    pitch: float
    yaw: float


class VelocityController:
    """u = -K (x - x_ref), with the horizontal loops split at the tilt angle
    so the commanded tilt can be bounded, an anti-windup climb integrator, and
    a slow (phi, theta) trim that leans against a steady push. The trim turns
    with the drone: it keeps holding motor and mounting errors through a yaw,
    but has to settle again in wind.
    """

    def __init__(self):
        self.K = gain()
        self.reset()

    def reset(self) -> None:
        self.z_up = 0.0
        self.tilt_trim = np.zeros(2)  # phi, theta, rad
        self._climbed = 0.0           # m since the reset, counted up to TRIM_MIN_CLIMB

    def _velocity_tilt(self, v_heading, sp: Setpoint) -> np.ndarray:
        """(phi, theta) the LQR asks for to remove the velocity error, rad."""
        K = self.K
        v_right, _, v_back = v_heading
        return np.array([-K[ROLL, V_RIGHT] / K[ROLL, PHI] * (v_right - sp.v_right),
                         -K[PITCH, V_BACK] / K[PITCH, THETA] * (v_back + sp.v_fwd)])

    def tilt_setpoints(self, v_heading, sp: Setpoint) -> tuple[float, float]:
        """(phi, theta) the horizontal loops steer toward, rad."""
        phi, theta = np.clip(self._velocity_tilt(v_heading, sp) + self.tilt_trim, -config.MAX_TILT, config.MAX_TILT)
        return float(phi), float(theta)

    def _update_tilt_trim(self, v_heading, sp: Setpoint, dt: float) -> None:
        # On the ground the drone cannot follow the sticks: wait for a climb.
        if self._climbed < config.TRIM_MIN_CLIMB:
            self._climbed = max(0.0, self._climbed + v_heading[1] * dt)
            return
        wanted = self._velocity_tilt(v_heading, sp)
        # Do not integrate further into the tilt limit.
        clipped = (np.abs(wanted + self.tilt_trim) >= config.MAX_TILT) & (wanted * (wanted + self.tilt_trim) > 0)
        step = np.where(clipped, 0.0, wanted * dt / config.TILT_TRIM_TIME_S)
        self.tilt_trim = np.clip(self.tilt_trim + step, -config.MAX_TILT_TRIM, config.MAX_TILT_TRIM)

    def attitude_command(self, s: State, tilt, r: float) -> tuple[float, float, float]:
        """Roll, pitch and yaw control toward `tilt` (phi, theta) and yaw rate
        `r`. Uses the IMU part of the state only."""
        K = self.K
        return (-K[ROLL, PHI] * (s.phi - tilt[0]) - K[ROLL, P] * s.p,
                -K[PITCH, THETA] * (s.theta - tilt[1]) - K[PITCH, Q] * s.q,
                -K[YAW, R] * (s.r - r))

    def compute(self, s: State, sp: Setpoint, dt: float) -> Command:
        K = self.K
        v_up = s.v_heading[1]

        phi_sp, theta_sp = self.tilt_setpoints(s.v_heading, sp)
        self._update_tilt_trim(s.v_heading, sp, dt)
        roll, pitch, yaw = self.attitude_command(s, (phi_sp, theta_sp), sp.r)

        v_err = v_up - sp.v_up
        collective = config.HOVER_THROTTLE - K[COLLECTIVE, V_UP] * v_err - K[COLLECTIVE, Z_UP] * self.z_up
        # Integrate only while the collective is unsaturated or the error
        # would pull it back, and never past the correction limit.
        saturated = (collective >= config.MOTOR_MAX and v_err < 0) or \
                    (collective <= config.MOTOR_IDLE and v_err > 0)
        if not saturated:
            limit = config.HOVER_CORRECTION_LIMIT / K[COLLECTIVE, Z_UP]
            self.z_up = float(np.clip(self.z_up + v_err * dt, -limit, limit))
        collective = float(np.clip(collective, config.MOTOR_IDLE, config.MOTOR_MAX))
        return Command(collective, roll, pitch, yaw)
