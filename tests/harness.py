"""Fakes and a closed-loop harness: FlightController.step() flying QuadSim."""

from __future__ import annotations

import copy
from functools import lru_cache

import numpy as np

from models import config
from models.estimator import Pose, VelocityEstimator, attitude, make_state
from models.flight_controller import FlightController, Phase
from tests.sim import QuadSim, quat_mul

CAMERA_RATE_HZ = 60.0


class FakeClock:
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t


class FakeRC:
    """IbusReader stand-in with stick positions in [-1, 1] and an arm switch."""

    def __init__(self, clock):
        self.clock = clock
        self.channels = None
        self.frame_time = None
        self.alive = True
        self.set(throttle=-1.0, arm=False)

    def set(self, roll=0.0, pitch=0.0, throttle=0.0, yaw=0.0, arm=True):
        ch = [config.RC_CENTER_US] * 14
        for idx, sign, value in (
                (config.CH_ROLL, config.STICK_SIGN_ROLL, roll),
                (config.CH_PITCH, config.STICK_SIGN_PITCH, pitch),
                (config.CH_THROTTLE, config.STICK_SIGN_THROTTLE, throttle),
                (config.CH_YAW, config.STICK_SIGN_YAW, yaw)):
            ch[idx] = round(config.RC_CENTER_US + sign * 500 * value)
        ch[config.CH_ARM] = config.RC_MAX_US if arm else config.RC_MIN_US
        self.channels = ch

    def update(self):
        if self.alive:
            self.frame_time = self.clock()

    def age(self, now):
        return float("inf") if self.frame_time is None else now - self.frame_time


class FakeMotors:
    """MotorOutput fake. `commands` counts what feeds the MCU watchdog."""

    def __init__(self):
        self.armed = False
        self.speeds = [0.0] * 4
        self.calls = []
        self.commands = 0

    def arm(self):
        self.calls.append("arm")
        self.armed = True
        self.commands += 1

    def disarm(self):
        self.calls.append("disarm")
        self.armed = False
        self.speeds = [0.0] * 4
        self.commands += 1

    def output_speeds(self, speeds):
        assert self.armed, "output while disarmed"
        assert len(speeds) == 4 and all(0.0 <= s <= 100.0 for s in speeds), speeds
        self.speeds = list(speeds)
        self.commands += 1

    def stop(self):
        self.calls.append("stop")
        self.speeds = [0.0] * 4
        self.commands += 1

    def close(self):
        self.calls.append("close")
        self.armed = False

    def is_armed(self):
        return self.armed


class SimStateSource:
    """Emulates the ZED: IMU every read, poses at CAMERA_RATE_HZ through the
    production VelocityEstimator. `pose_offset` shifts the reported position,
    as a relocalising tracker does; `imu_tilt` is a body-frame quaternion that
    tilts the reported attitude, as a crooked mounting does. The accelerometer
    has errors too: `accel_bias` (body axes, m/s^2), `accel_scale`, white
    `accel_noise` (m/s^2 per sample) and `vibration` (amplitude, m/s^2) at
    VIBRATION_HZ, which the 200 Hz sampling aliases."""

    VIBRATION_HZ = 137.0

    def __init__(self, sim, clock):
        self.sim = sim
        self.clock = clock
        self.velocity = VelocityEstimator()
        self.pose = None
        self.next_pose = clock()
        self.alive = True
        self.pose_offset = np.zeros(3)
        self.imu_tilt = np.array([0.0, 0.0, 0.0, 1.0])
        self.accel_bias = np.zeros(3)
        self.accel_scale = 1.0
        self.accel_noise = 0.0
        self.vibration = 0.0
        self.rng = np.random.default_rng(0)

    def accel(self):
        error = self.accel_bias + self.vibration * np.sin(2 * np.pi * self.VIBRATION_HZ * self.sim.t)
        if self.accel_noise:
            error = error + self.rng.normal(0.0, self.accel_noise, 3)
        return self.accel_scale * self.sim.accel_raw() + error

    def read(self):
        now = self.clock()
        if self.alive and now >= self.next_pose:
            position = self.sim.pos + self.pose_offset
            v = self.velocity.update(self.sim.t, position, self.sim.quat)
            if v is not None:
                self.pose = Pose(v, now, tuple(position), attitude(self.sim.quat)[2])
            self.next_pose += 1.0 / CAMERA_RATE_HZ
        if self.pose is None:
            return None
        return make_state(quat_mul(self.sim.quat, self.imu_tilt), self.sim.gyro_raw(), *self.pose, imu_time=self.sim.t,
                          accel_raw=self.accel())


class Flight:
    def __init__(self, sim=None, actuator_period=config.ACTUATOR_PERIOD_S, clock=None, motors=None, telemetry=None):
        self.sim = sim or QuadSim()
        self.actuator_period = actuator_period
        self._applied = [0.0] * 4
        self._next_actuation = float("-inf")
        self.clock = clock or FakeClock()
        self.rc = FakeRC(self.clock)
        self.motors = motors or FakeMotors()
        self.source = SimStateSource(self.sim, self.clock)
        self.fc = FlightController(self.source, self.rc, self.motors, clock=self.clock, telemetry=telemetry)
        self.period = self.fc.period

    def run(self, seconds, **sticks):
        """Step the controller; the sim sees the motor command through a
        zero-order hold of `actuator_period` (the ESC PWM update)."""
        if sticks:
            self.rc.set(**sticks)
        for _ in range(int(round(seconds / self.period))):
            self.fc.step()
            if self.clock.t >= self._next_actuation - 1e-9:
                self._applied = self.motor_output()
                self._next_actuation = self.clock.t + self.actuator_period
            self.sim.advance(self._applied, self.period)
            self.clock.t += self.period

    def motor_output(self):
        """What the motors are actually driven with (logical order, %)."""
        return self.motors.speeds if self.motors.armed else [0.0] * 4

    def flip_arm_switch(self, seconds=0.1):
        """Throttle low, switch off then on (and held on for `seconds`)."""
        self.run(0.1, throttle=-1.0, arm=False)
        self.run(seconds, throttle=-1.0, arm=True)

    def arm(self):
        self.flip_arm_switch(config.ESC_ARM_SETTLE_S + 0.05)
        assert self.fc.phase is Phase.IDLE

    def take_off(self, altitude=1.5, timeout=15.0):
        """Arm, climb at half stick to `altitude`, then centre the sticks."""
        self.arm()
        self.rc.set(throttle=0.5)
        t_end = self.sim.t + timeout
        while self.sim.pos[1] < altitude:
            assert self.sim.t < t_end, f"no climb: altitude {self.sim.pos[1]:.2f} m"
            self.run(0.05)
        self.run(2.0, throttle=0.0)
        assert self.fc.phase is Phase.FLYING


@lru_cache(maxsize=None)
def _hovering(altitude: float) -> Flight:
    flight = Flight()
    flight.take_off(altitude)
    return flight


def hovering(altitude=1.5) -> Flight:
    """A default Flight after take_off(altitude), flown once and then copied."""
    return copy.deepcopy(_hovering(altitude))
