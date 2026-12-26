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
from dataclasses import replace
from typing import Protocol

import numpy as np

from . import config
from .estimator import State, StateEstimator
from .lqr import Command, Setpoint, VelocityController
from .mixer import mix
from .realtime import OverrunLog, collect_garbage, realtime_loop
from .rx import IbusReader
from .telemetry import NullTelemetry, Tick
from .vision_loss import VisionLossDescent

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


CENTRED_STICKS = (config.RC_CENTER_US,) * 5  # what flies the drone once RC is lost; no arm switch
NO_COMMAND = Command(0.0, 0.0, 0.0, 0.0)


class Phase(enum.Enum):
    DISARMED = "disarmed"
    SETTLING = "settling"  # armed, zero throttle for ESC_ARM_SETTLE_S
    IDLE = "idle"        # armed on the ground, motors at MOTOR_IDLE
    FLYING = "flying"    # closed loop
    DESCENDING = "descending"  # camera lost: level and sink on the IMU, no way back to FLYING
    LANDING = "landing"  # RC lost: sinks with the camera and stops at touchdown, no way back to FLYING


class FlightController:
    def __init__(self, state_source: StateEstimator, rc: IbusReader, motors: MotorOutput,
                 clock=time.monotonic, telemetry=None, ground_only: bool = False):
        self.state_source = state_source
        self.rc = rc
        self.motors = motors
        self.clock = clock
        self.ground_only = ground_only  # for bench tests: idles, never takes off
        self.telemetry = telemetry or NullTelemetry()
        self.controller = VelocityController()
        self.descent = VisionLossDescent()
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
        self._bridge_failing_since: float | None = None
        self._descent_ends = float("-inf")
        self._tracking_back = False  # reported once per descent
        self._pilot_lost = False  # RC was lost in flight: the sticks are ignored until disarmed
        self._rc_back = False     # reported once per landing
        self._landing_ends = float("-inf")
        self._landing_hover = config.HOVER_THROTTLE
        self._landed_s = 0.0      # for how long it has looked landed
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
        imu_ok = state is not None and now - self._state_time <= config.IMU_TIMEOUT_S
        pose_ok = imu_ok and now - state.pose_time <= config.POSE_TIMEOUT_S
        airborne = self.phase in (Phase.FLYING, Phase.DESCENDING, Phase.LANDING)
        switch_on = rc_ok and ch[config.CH_ARM] > config.ARM_SWITCH_ON_US
        switch_flipped_on = switch_on and not self._switch_was_on
        # Without RC the switch position is unknown: treat it as on, so arming
        # needs the switch to be seen off once RC is back (boot, or a failsafe).
        self._switch_was_on = switch_on or not rc_ok

        if airborne and not rc_ok:
            self._pilot_lost = True
        if self.phase is not Phase.DISARMED and not (imu_ok and (switch_on or not rc_ok)
                                                     and (airborne or rc_ok and pose_ok)):
            self._disarm("IMU lost" if not imu_ok else "RC lost" if not rc_ok
                         else "arm switch off" if not switch_on else "camera pose lost")
        elif self.phase is not Phase.DISARMED and self._tilted_samples >= config.TILT_CUTOFF_SAMPLES:
            self._disarm(f"tilted {math.degrees(state.tilt):.0f} deg")
        elif self.phase in (Phase.FLYING, Phase.LANDING) and not pose_ok:
            self._start_descent(now)
        elif self.phase is Phase.FLYING and not rc_ok:
            self._start_landing(now)
        elif self.phase is Phase.DESCENDING and now >= self._descent_ends:
            self._disarm("end of the blind descent")
        elif self.phase is Phase.LANDING and self._landed_s >= config.LANDED_S:
            self._disarm("landed without RC")
        elif self.phase is Phase.LANDING and now >= self._landing_ends:
            self._disarm("end of the landing without RC, touchdown not noticed")
        elif self.phase is Phase.DISARMED and switch_flipped_on:
            if not pose_ok:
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
            if self._bridge_disarmed():
                self._disarm("motor bridge reports disarmed (command watchdog or MCU reset?)")
                return
        if self.phase is Phase.SETTLING:
            if now - self._armed_at < config.ESC_ARM_SETTLE_S:
                self.speeds = [0.0] * 4
                self._command_motors(self.motors.stop)
                return
            self.phase = Phase.IDLE
        if self.phase is Phase.IDLE:
            if self.ground_only or throttle_us(ch) <= config.THROTTLE_TAKEOFF_US:
                self._output([config.MOTOR_IDLE] * 4)
                return
            log.info("Taking off")
            self.controller.reset()
            self.descent.reset()
            self.phase = Phase.FLYING

        if self._pilot_lost:
            ch = CENTRED_STICKS
            if rc_ok and not self._rc_back:
                self._rc_back = True
                self._report(now, "RC is back; still landing. Switch off to cut the motors")
        if self.phase is Phase.DESCENDING:
            setpoint, want_tilt, cmd = self._descend(state, ch, pose_ok, dt)
        else:
            setpoint = sticks_to_setpoint(ch)
            if self.phase is Phase.LANDING:
                setpoint = Setpoint(v_up=-config.LANDING_SINK_RATE)
            cmd = self.controller.compute(state, setpoint, dt)
            want_tilt = self.controller.tilt_setpoints(state.v_heading, setpoint)
            if now - state.pose_time > config.POSE_HOLD_S:
                # Chasing the climb rate on an old velocity could build up over
                # 2 m/s before POSE_TIMEOUT_S, with no way to notice.
                cmd = replace(cmd, collective=self.descent.collective(state.tilt))
        if not np.all(np.isfinite([cmd.collective, cmd.roll, cmd.pitch, cmd.yaw])):
            self._disarm(f"non-finite command {cmd}")
            return
        if self.phase is Phase.LANDING:
            self._watch_for_touchdown(now, state, cmd.collective, dt)
        if self.phase is not Phase.DESCENDING:
            self.descent.observe(state, cmd.collective, self.controller.tilt_trim, dt)
        self._setpoint, self._want_tilt, self._command = setpoint, want_tilt, cmd
        self._output(mix(cmd.collective, cmd.roll, cmd.pitch, cmd.yaw))

    def run(self) -> None:
        """Call step() at the fixed rate until an exception (Ctrl-C, SIGTERM) ends it."""
        log.info("Control loop at %.0f Hz", 1.0 / self.period)
        overruns = OverrunLog()
        with realtime_loop():
            next_t = self.clock()
            while True:
                self.step()
                collect_garbage(disarmed=self.phase is Phase.DISARMED)
                next_t += self.period
                now = self.clock()
                delay = next_t - now
                if delay < -self.period:
                    overruns.add(now, -delay)
                    next_t = now
                else:
                    overruns.report(now)
                time.sleep(max(delay, config.LOOP_MIN_PAUSE_S))

    def _start_descent(self, now: float) -> None:
        if self.descent.height < config.DESCENT_MIN_HEIGHT:
            self._disarm("camera pose lost near the ground")
            return
        limit = self.descent.start()
        self._report(now, f"Camera pose lost: descending blind, motors stop in {limit:.1f} s")
        self._descent_ends = now + limit
        self._tracking_back = False
        self.phase = Phase.DESCENDING

    def _descend(self, state: State, ch, pose_ok: bool, dt: float) -> tuple[Setpoint, tuple[float, float], Command]:
        """Of `state` only the IMU part is current: velocity must not be used."""
        if pose_ok and not self._tracking_back:
            self._tracking_back = True
            self._report(self.clock(), "Camera pose is back; still landing")
        setpoint = Setpoint(r=sticks_to_setpoint(ch).r)
        tilt = self.descent.tilt_setpoints(stick(ch, config.CH_ROLL, config.STICK_SIGN_ROLL),
                                           stick(ch, config.CH_PITCH, config.STICK_SIGN_PITCH))
        return setpoint, tilt, Command(self.descent.sink(state, dt),
                                       *self.controller.attitude_command(state, tilt, setpoint.r))

    def _start_landing(self, now: float) -> None:
        # A climb is braked within its height gain; the margin covers that.
        limit = (config.LANDING_TIME_MARGIN * max(self.descent.height, 0.0) / config.LANDING_SINK_RATE
                 + config.LANDING_EXTRA_S)
        self._report(now, f"RC lost: landing by itself, motors stop at touchdown or in {limit:.0f} s")
        self._landing_ends = now + limit
        # Kept from now: on the ground the estimate would follow the thrust down.
        self._landing_hover = self.descent.hover
        self._landed_s = 0.0
        self.phase = Phase.LANDING

    def _watch_for_touchdown(self, now: float, state: State, collective: float, dt: float) -> None:
        thrust = collective * math.cos(state.tilt)
        # Motors at idle count as well: the hover estimate is worthless if
        # the drone stood on the ground when RC was lost.
        resting = (now - state.pose_time <= config.POSE_HOLD_S
                   and abs(state.v_heading[1]) < config.LANDED_CLIMB_RATE
                   and (thrust < config.LANDED_THRUST * self._landing_hover or collective <= config.MOTOR_IDLE))
        self._landed_s = self._landed_s + dt if resting else 0.0

    def _report(self, now: float, message: str) -> None:
        log.warning(message)
        self.telemetry.event(now, message)

    def _output(self, speeds) -> None:
        self.speeds = list(speeds)
        self._command_motors(lambda: self.motors.output_speeds(self.speeds))

    def _command_motors(self, send) -> None:
        """Send this tick's motor command. The next one follows in 5 ms, so a
        short SPI error is no reason to drop the drone; one that lasts is raised."""
        now = self.clock()
        try:
            send()
        except OSError as e:
            if self._bridge_failing_since is None:
                self._bridge_failing_since = now
                log.warning("Motor command failed: %r", e)
                self.telemetry.event(now, "Motor command failed")
            elif now - self._bridge_failing_since >= config.BRIDGE_ERROR_TIMEOUT_S:
                raise
        else:
            if self._bridge_failing_since is not None:
                log.warning("Motor commands work again after %.0f ms", (now - self._bridge_failing_since) * 1e3)
                self._bridge_failing_since = None

    def _bridge_disarmed(self) -> bool:
        try:
            return not self.motors.is_armed() and not self.motors.is_armed()
        except OSError as e:
            log.warning("Arm status read failed: %r", e)  # the motor commands decide when to give up
            return False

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
        self._bridge_failing_since = None
        self.controller.reset()
        self._armed_at = self.clock()
        self._next_status_check = self._armed_at + config.BRIDGE_STATUS_PERIOD_S  # arm() just confirmed it
        self.phase = Phase.SETTLING

    def _disarm(self, reason: str) -> None:
        log.warning("Disarmed: %s", reason)
        self.telemetry.event(self.clock(), f"Disarmed: {reason}")
        self.motors.disarm()
        self.controller.reset()
        self.descent.reset()
        self._pilot_lost = self._rc_back = False
        self.speeds = [0.0] * 4
        self.phase = Phase.DISARMED
