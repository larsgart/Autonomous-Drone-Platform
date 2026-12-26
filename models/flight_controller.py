"""
Fixed-rate flight loop: RC + state estimate -> arming logic -> LQR -> mixer
-> MotorOutput. All collaborators are injected so tests drive step() with
fakes and a simulator.
"""

from __future__ import annotations

import enum
import logging
import math
import time
from typing import Protocol

import numpy as np

from . import config
from .estimator import State, StateEstimator
from .lqr import Command, Setpoint, VelocityController
from .mixer import mix
from .rx import IbusReader
from .telemetry import NullTelemetry, Tick

log = logging.getLogger(__name__)


class MotorOutput(Protocol):
    """Implemented on hardware by models.esc_bridge.EscBridge. While armed the
    MCU disarms itself if no command arrives for esc_bridge.MOTOR_CMD_TIMEOUT_S,
    so step() sends one every armed tick."""

    def arm(self) -> None: ...
    def disarm(self) -> None:
        """Disarm; also zeroes the motors."""
    def output_speeds(self, speeds) -> None:
        """4 finite floats, 0..100 %, logical order [FR, RR, RL, FL]
        (wiring reorder and scaling are the implementation's job)."""
    def stop(self) -> None:
        """Zero all motors now, stay armed."""
    def close(self) -> None:
        """Disarm and release the bus; idempotent."""
    def is_armed(self) -> bool:
        """Arm state as the MCU reports it (it can disarm on its own)."""


class NullMotorOutput:
    """Dry-run MotorOutput: records what would be sent, drives nothing."""

    def __init__(self):
        self.armed = False
        self.speeds = [0.0] * 4

    def arm(self) -> None:
        self.armed = True

    def disarm(self) -> None:
        self.armed = False
        self.speeds = [0.0] * 4

    def output_speeds(self, speeds) -> None:
        self.speeds = list(speeds)

    def stop(self) -> None:
        self.speeds = [0.0] * 4

    def close(self) -> None:
        self.disarm()

    def is_armed(self) -> bool:
        return self.armed


def oriented_us(channels, ch: int, sign: int) -> float:
    """Channel value with the transmitter's direction normalised."""
    return config.RC_CENTER_US + sign * (channels[ch] - config.RC_CENTER_US)


def stick(channels, ch: int, sign: int) -> float:
    """Stick position in [-1, 1] with a centre deadband."""
    offset = oriented_us(channels, ch, sign) - config.RC_CENTER_US
    if abs(offset) <= config.STICK_DEADBAND_US:
        return 0.0
    half = config.RC_MAX_US - config.RC_CENTER_US
    return float(np.clip(offset / half, -1.0, 1.0))


def sticks_to_setpoint(channels) -> Setpoint:
    """Heading-frame velocity / yaw-rate setpoint. Yaw stick right turns
    clockwise from above, which is negative r."""
    return Setpoint(
        v_right=config.MAX_HORIZONTAL_SPEED * stick(channels, config.CH_ROLL, config.STICK_SIGN_ROLL),
        v_fwd=config.MAX_HORIZONTAL_SPEED * stick(channels, config.CH_PITCH, config.STICK_SIGN_PITCH),
        v_up=config.MAX_CLIMB_RATE * stick(channels, config.CH_THROTTLE, config.STICK_SIGN_THROTTLE),
        r=-config.MAX_YAW_RATE * stick(channels, config.CH_YAW, config.STICK_SIGN_YAW),
    )


def stick_positions(channels) -> list[float]:
    """Roll, pitch, throttle and yaw stick, then the arm switch (0 or 1)."""
    sticks = [stick(channels, *axis) for axis in (
        (config.CH_ROLL, config.STICK_SIGN_ROLL), (config.CH_PITCH, config.STICK_SIGN_PITCH),
        (config.CH_THROTTLE, config.STICK_SIGN_THROTTLE), (config.CH_YAW, config.STICK_SIGN_YAW))]
    return sticks + [float(channels[config.CH_ARM] > config.ARM_SWITCH_ON_US)]


def throttle_us(channels) -> float:
    return oriented_us(channels, config.CH_THROTTLE, config.STICK_SIGN_THROTTLE)


NO_COMMAND = Command(0.0, 0.0, 0.0, 0.0)


class Phase(enum.Enum):
    DISARMED = "disarmed"
    SETTLING = "settling"  # armed, zero throttle for ESC_ARM_SETTLE_S
    IDLE = "idle"        # armed on the ground, motors at MOTOR_IDLE
    FLYING = "flying"    # closed loop


class FlightController:
    def __init__(self, state_source: StateEstimator, rc: IbusReader, motors: MotorOutput,
                 clock=time.monotonic, telemetry=None):
        self.state_source = state_source
        self.rc = rc
        self.motors = motors
        self.clock = clock
        self.telemetry = telemetry or NullTelemetry()
        self.controller = VelocityController()
        self.period = 1.0 / config.CONTROL_RATE_HZ
        self.phase = Phase.DISARMED
        self.speeds = [0.0] * 4
        self._switch_was_on = True  # demand a fresh off->on flip after boot
        self._last_step: float | None = None
        self._ticks = 0
        self._state: State | None = None
        self._state_time = float("-inf")
        self._tilted_samples = 0  # consecutive new IMU samples beyond TILT_CUTOFF
        self._armed_at = float("-inf")
        self._next_status_check = float("-inf")
        self._clear_command()

    def step(self) -> None:
        now = self.clock()
        dt = self.period if self._last_step is None else float(
            np.clip(now - self._last_step, 0.0, 2 * self.period))
        self._last_step = now
        self._ticks += 1
        self._clear_command()
        self._control(now, dt)
        self.telemetry.record(Tick(
            now, dt, self.phase.value, self._state_time == now, self._state, self.rc.age(now), self.rc.channels,
            self._setpoint, self._want_tilt, self._command, self.controller.z_up, self.speeds))

    def _clear_command(self) -> None:
        self._setpoint, self._want_tilt, self._command = Setpoint(), (0.0, 0.0), NO_COMMAND

    def _control(self, now: float, dt: float) -> None:
        self.rc.update()
        ch = self.rc.channels
        rc_ok = ch is not None and self.rc.age(now) <= config.RC_TIMEOUT_S
        fresh = self.state_source.read()
        if fresh is not None:
            self._state, self._state_time = fresh, now
            self._tilted_samples = self._tilted_samples + 1 if fresh.tilt > config.TILT_CUTOFF else 0
        state = self._state  # a late IMU sample reuses the last one, within IMU_TIMEOUT_S
        state_ok = (state is not None and now - self._state_time <= config.IMU_TIMEOUT_S
                    and now - state.pose_time <= config.POSE_TIMEOUT_S)
        switch_on = rc_ok and ch[config.CH_ARM] > config.ARM_SWITCH_ON_US
        switch_flipped_on = switch_on and not self._switch_was_on
        # Without RC the switch position is unknown: treat it as on, so arming
        # needs the switch to be seen off once RC is back (boot, or a failsafe).
        self._switch_was_on = switch_on or not rc_ok

        if self.phase is not Phase.DISARMED and not (rc_ok and state_ok and switch_on):
            self._disarm("RC lost" if not rc_ok else "state estimate lost" if not state_ok
                         else "arm switch off")
        elif self.phase is not Phase.DISARMED and self._tilted_samples >= config.TILT_CUTOFF_SAMPLES:
            self._disarm(f"tilted {math.degrees(state.tilt):.0f} deg")
        elif self.phase is Phase.DISARMED and switch_flipped_on:
            if not state_ok:
                self._refuse_arming("no state estimate")
            elif throttle_us(ch) >= config.THROTTLE_LOW_US:
                self._refuse_arming("throttle not low")
            elif state.tilt > config.MAX_ARMING_TILT:
                self._refuse_arming(f"tilted {math.degrees(state.tilt):.0f} deg")
            else:
                self._arm()

        # From here on, every armed tick sends exactly one motor command.
        if self.phase is Phase.DISARMED:
            return
        if now >= self._next_status_check:
            self._next_status_check = now + config.BRIDGE_STATUS_PERIOD_S
            # Replies carry no CRC: confirm before disarming on one read.
            if not self.motors.is_armed() and not self.motors.is_armed():
                self._disarm("motor bridge reports disarmed (command watchdog or MCU reset?)")
                return
        if self.phase is Phase.SETTLING:
            if now - self._armed_at < config.ESC_ARM_SETTLE_S:
                self.speeds = [0.0] * 4
                self.motors.stop()
                return
            self.phase = Phase.IDLE
        if self.phase is Phase.IDLE:
            if throttle_us(ch) <= config.THROTTLE_TAKEOFF_US:
                self._output([config.MOTOR_IDLE] * 4)
                return
            log.info("Taking off")
            self.controller.reset()
            self.phase = Phase.FLYING

        setpoint = sticks_to_setpoint(ch)
        cmd = self.controller.compute(state, setpoint, dt)
        if not np.all(np.isfinite([cmd.collective, cmd.roll, cmd.pitch, cmd.yaw])):
            self._disarm(f"non-finite command {cmd}")
            return
        self._setpoint, self._command = setpoint, cmd
        self._want_tilt = self.controller.tilt_setpoints(state.v_heading, setpoint)
        self._output(mix(cmd.collective, cmd.roll, cmd.pitch, cmd.yaw))
        if self._ticks % 20 == 0:
            log.debug("state=%s setpoint=%s cmd=%s speeds=%s", state, setpoint, cmd, self.speeds)

    def run(self) -> None:
        """Call step() at the fixed rate until an exception (Ctrl-C, SIGTERM) ends it."""
        log.info("Control loop at %.0f Hz", 1.0 / self.period)
        next_t = self.clock()
        while True:
            self.step()
            next_t += self.period
            delay = next_t - self.clock()
            if delay > 0:
                time.sleep(delay)
            elif delay < -self.period:
                log.warning("Control loop overrun by %.1f ms", -delay * 1e3)
                next_t = self.clock()

    def _output(self, speeds) -> None:
        self.speeds = list(speeds)
        self.motors.output_speeds(self.speeds)

    def _refuse_arming(self, reason: str) -> None:
        log.warning("Arming refused: %s", reason)
        self.telemetry.event(self.clock(), f"Arming refused: {reason}")

    def _arm(self) -> None:
        try:
            self.motors.arm()
        except Exception:
            # e.g. EscBridgeError: the bridge did not confirm. Stay disarmed;
            # a new switch flip retries.
            log.exception("Arming failed")
            self.telemetry.event(self.clock(), "Arming failed")
            self.motors.disarm()
            return
        log.info("Armed; ESCs settling for %.1f s", config.ESC_ARM_SETTLE_S)
        self.controller.reset()
        self._armed_at = self.clock()
        self._next_status_check = self._armed_at + config.BRIDGE_STATUS_PERIOD_S  # arm() just confirmed it
        self.phase = Phase.SETTLING

    def _disarm(self, reason: str) -> None:
        log.warning("Disarmed: %s", reason)
        self.telemetry.event(self.clock(), f"Disarmed: {reason}")
        self.motors.disarm()
        self.controller.reset()
        self.speeds = [0.0] * 4
        self.phase = Phase.DISARMED
