"""
Nonlinear rigid-body quadcopter in the ZED world frame (X right, Y up,
Z backward), independent of the controller's linear model.

Each motor pushes along body +Y at its position from config.MOTOR_POSITIONS;
torques come from r x F and from prop drag (sign from config.PROP_SPIN_CCW,
the one fact the airframe geometry cannot supply). Attitude is a unit
quaternion (x, y, z, w), body-to-world. Motors follow commands with a
first-order lag; the ground stops the drone from sinking. Thrust is linear in
the command by default (as the controller's model assumes); with
thrust_exponent=2 it follows command^2 through the same hover point, like a
real prop, which doubles the control authority at hover. `wind` is the air's
world velocity (drag acts on the airspeed); `motor_gain` scales each motor's
thrust, to model mismatched motors.
"""

from __future__ import annotations

import math

import numpy as np

from models import config


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ])


def cross(a, b):
    """np.cross for two 3-vectors, about ten times faster."""
    ax, ay, az = a
    bx, by, bz = b
    return np.array([ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx])


def quat_axis_angle(axis, angle):
    axis = np.asarray(axis, dtype=float)
    return np.append(axis / np.linalg.norm(axis) * math.sin(angle / 2), math.cos(angle / 2))


def rotate(q, v):
    """Rotate vector v by quaternion q."""
    qv = np.append(v, 0.0)
    conj = q * np.array([-1, -1, -1, 1])
    return quat_mul(quat_mul(q, qv), conj)[:3]


def yaw_quat(psi):
    return quat_axis_angle([0, 1, 0], psi)


class QuadSim:
    def __init__(self, hover_throttle=config.HOVER_THROTTLE, mass=config.MASS,
                 inertia=(config.I_PITCH, config.I_YAW, config.I_ROLL),
                 motor_tau=0.03, drag=0.15, dt=0.001, heading=0.0, altitude=0.0,
                 thrust_exponent=1.0, wind=(0.0, 0.0, 0.0), motor_gain=(1.0, 1.0, 1.0, 1.0)):
        self.mass = mass
        self.hover_throttle = hover_throttle
        self.thrust_exponent = thrust_exponent
        self.inertia = np.array(inertia, dtype=float)  # body X, Y, Z
        self.k_thrust = mass * config.G / (4 * hover_throttle)
        self.k_torque = self.k_thrust * config.YAW_TORQUE_PER_THRUST
        self.positions = [np.array([x, 0.0, z]) for x, z in config.MOTOR_POSITIONS]
        self.spin = np.array(config.PROP_SPIN_CCW, dtype=float)
        self.motor_tau = motor_tau
        self.drag = drag
        self.wind = np.array(wind, dtype=float)
        self.motor_gain = np.array(motor_gain, dtype=float)
        self.dt = dt
        self.t = 0.0
        self.pos = np.array([0.0, altitude, 0.0])
        self.vel = np.zeros(3)
        self.quat = yaw_quat(heading)
        self.omega = np.zeros(3)  # body frame, rad/s
        self.motors = np.full(4, hover_throttle if altitude > 0 else 0.0)
        self._last_accel = (0.0, self.vel.copy(), np.array([0.0, config.G, 0.0]))  # time, velocity, world reading

    def gyro_raw(self):
        """Angular velocity as the ZED IMU reports it (see config)."""
        w = np.linalg.solve(config.GYRO_TO_BODY, self.omega)
        return np.degrees(w) if config.GYRO_IN_DEG_PER_S else w

    def accel_raw(self):
        """Linear acceleration as the ZED IMU reports it: body axes, gravity's
        reaction included, averaged since the previous call. A touchdown shows
        as the spike that stops the drone."""
        t, vel, reading = self._last_accel
        if self.t > t:
            reading = (self.vel - vel) / (self.t - t) + [0.0, config.G, 0.0]
            self._last_accel = (self.t, self.vel.copy(), reading)
        return np.linalg.solve(config.GYRO_TO_BODY, rotate(self.quat * [-1, -1, -1, 1], reading))

    def on_ground(self):
        return self.pos[1] <= 0.0

    def advance(self, commands, duration):
        commands = np.clip(np.asarray(commands, dtype=float), 0.0, 100.0)
        for _ in range(int(round(duration / self.dt))):
            self._step(commands)

    def thrusts(self):
        """Thrust of each motor now, N, logical order."""
        curve = (self.motors / self.hover_throttle) ** self.thrust_exponent
        return self.k_thrust * self.hover_throttle * curve * self.motor_gain

    def _step(self, commands):
        dt = self.dt
        self.motors += (commands - self.motors) * (dt / self.motor_tau)
        thrusts = self.thrusts()
        torque = np.zeros(3)
        for r, f in zip(self.positions, thrusts):
            torque += cross(r, (0.0, f, 0.0))
        torque[1] += -np.sum(self.spin * thrusts) * self.k_torque / self.k_thrust

        force = rotate(self.quat, [0.0, thrusts.sum(), 0.0])
        force += [0.0, -self.mass * config.G, 0.0]
        force -= self.drag * (self.vel - self.wind)
        acc = force / self.mass

        if self.on_ground() and acc[1] <= 0.0:
            # resting on the ground: level, still, keep heading
            self.pos[1] = 0.0
            self.vel[:] = 0.0
            self.omega[:] = 0.0
            nose = rotate(self.quat, [0.0, 0.0, -1.0])
            self.quat = yaw_quat(math.atan2(-nose[0], -nose[2]))
            self.t += dt
            return

        I = self.inertia
        self.omega += (torque - cross(self.omega, I * self.omega)) / I * dt
        self.vel += acc * dt
        self.pos += self.vel * dt
        self.quat = quat_mul(self.quat, quat_axis_angle(self.omega, np.linalg.norm(self.omega) * dt)
                             if np.any(self.omega) else np.array([0.0, 0.0, 0.0, 1.0]))
        self.quat /= np.linalg.norm(self.quat)
        if self.pos[1] < 0.0:
            self.pos[1] = 0.0
            self.vel[1] = max(self.vel[1], 0.0)
        self.t += dt

    # ground truth, for assertions
    def heading(self):
        nose = rotate(self.quat, [0.0, 0.0, -1.0])
        return math.atan2(-nose[0], -nose[2])

    def nose_dir(self):
        psi = self.heading()
        return np.array([-math.sin(psi), 0.0, -math.cos(psi)])

    def right_dir(self):
        psi = self.heading()
        return np.array([math.cos(psi), 0.0, -math.sin(psi)])

    def tilt(self):
        """Angle between body up and world up, rad."""
        return math.acos(np.clip(rotate(self.quat, [0.0, 1.0, 0.0])[1], -1.0, 1.0))
