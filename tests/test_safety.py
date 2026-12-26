import dataclasses
import logging
import math
import os
import signal
import time

import numpy as np
import pytest

import drone
from models import config
from models.flight_controller import NullMotorOutput, Phase
from models.lqr import Command
from tests.harness import FakeMotors, FakeRC, Flight


def test_arming_needs_switch_flip_with_low_throttle():
    f = Flight()
    f.run(0.1, throttle=-1.0, arm=True)          # switch already on at boot
    assert f.fc.phase is Phase.DISARMED
    f.run(0.1, throttle=-1.0, arm=False)
    f.run(0.1, throttle=0.0, arm=True)           # flipped on with throttle centred
    assert f.fc.phase is Phase.DISARMED
    f.run(0.1, throttle=-1.0, arm=True)          # lowering throttle later is not enough
    assert f.fc.phase is Phase.DISARMED
    f.flip_arm_switch()
    assert f.fc.phase is Phase.SETTLING
    assert f.motors.calls[0] == "arm" and set(f.motors.calls[1:]) == {"stop"}


def test_switch_on_when_rc_first_appears_does_not_arm():
    """RC frames usually arrive a few ticks after the loop starts; a switch
    that is already on then must still be ignored until seen off."""
    f = Flight()
    f.rc.alive = False
    f.run(0.1, throttle=-1.0, arm=True)          # no RC yet, switch already on
    f.rc.alive = True
    f.run(0.2)
    assert f.fc.phase is Phase.DISARMED
    assert "arm" not in f.motors.calls


def test_rc_recovering_with_switch_on_does_not_rearm():
    """After a failsafe disarm, RC coming back with the switch still on (and
    throttle low, e.g. after a crash) must not spin the motors up again."""
    f = Flight()
    f.take_off()
    f.rc.alive = False
    f.run(config.RC_TIMEOUT_S + 0.1)
    assert f.fc.phase is Phase.DISARMED
    f.rc.set(throttle=-1.0, arm=True)
    f.rc.alive = True
    f.run(0.2)
    assert f.fc.phase is Phase.DISARMED
    assert f.motors.calls.count("arm") == 1
    f.flip_arm_switch()                          # a deliberate flip still arms
    assert f.fc.phase is Phase.SETTLING


def test_failed_arm_stays_disarmed_and_can_retry():
    """EscBridge.arm() raises if the bridge does not confirm; that must refuse
    arming (and send a disarm), not end the process."""
    f = Flight()
    real_arm = f.motors.arm

    def failing_arm():
        real_arm()
        raise RuntimeError("bridge did not arm")

    f.motors.arm = failing_arm
    f.flip_arm_switch()
    assert f.fc.phase is Phase.DISARMED
    assert f.motors.calls == ["arm", "disarm"] and not f.motors.armed
    f.motors.arm = real_arm
    f.run(0.1, throttle=-1.0, arm=True)           # still on: no retry without a flip
    assert f.fc.phase is Phase.DISARMED
    f.flip_arm_switch()
    assert f.fc.phase is Phase.SETTLING


def test_arming_holds_zero_then_idles_and_never_jumps_to_hover():
    f = Flight()
    f.flip_arm_switch(config.ESC_ARM_SETTLE_S - 0.1)
    assert f.fc.phase is Phase.SETTLING
    assert f.motors.speeds == [0.0] * 4
    f.run(0.2)
    assert f.fc.phase is Phase.IDLE
    assert f.motors.speeds == [config.MOTOR_IDLE] * 4
    f.run(1.0, throttle=0.0)                     # centre stick on the ground: still idle
    assert f.motors.speeds == [config.MOTOR_IDLE] * 4
    f.run(0.05, throttle=0.3)
    assert f.fc.phase is Phase.FLYING


def test_switch_off_disarms_immediately():
    f = Flight()
    f.take_off()
    f.rc.set(arm=False)
    f.fc.step()
    assert f.fc.phase is Phase.DISARMED
    assert f.motors.calls[-1] == "disarm" and not f.motors.armed


def test_stale_rc_disarms_after_timeout_but_not_before():
    f = Flight()
    f.take_off()
    f.rc.alive = False
    f.run(config.RC_TIMEOUT_S - 0.05)
    assert f.fc.phase is Phase.FLYING
    f.run(0.1)
    assert f.fc.phase is Phase.DISARMED


@pytest.mark.parametrize("phase", [Phase.SETTLING, Phase.IDLE, Phase.FLYING])
def test_camera_and_rc_stall_within_timeout_still_commands_every_tick(phase):
    """The MCU disarms itself after 250 ms without a command, so stalls
    shorter than the stale timeouts must not skip ticks."""
    f = Flight()
    if phase is Phase.FLYING:
        f.take_off()
    elif phase is Phase.IDLE:
        f.arm()
    else:
        f.flip_arm_switch()
    assert f.fc.phase is phase
    f.source.alive = False                       # no new camera poses
    f.rc.alive = False                           # no new RC frames
    before = f.motors.commands
    ticks = int((min(config.POSE_TIMEOUT_S, config.RC_TIMEOUT_S) - 0.05) / f.period)
    f.run(ticks * f.period)
    assert f.fc.phase is phase
    assert f.motors.commands - before == ticks


@pytest.mark.parametrize("phase", [Phase.SETTLING, Phase.IDLE])
def test_stale_pose_disarms_on_the_ground(phase):
    f = in_phase(phase)
    f.source.alive = False
    f.run(config.POSE_TIMEOUT_S + 0.05)
    assert f.fc.phase is Phase.DISARMED


def test_missing_imu_reuses_last_sample_briefly_then_disarms():
    f = Flight()
    f.take_off()
    real_read = f.source.read
    f.source.read = lambda: None
    f.run(config.IMU_TIMEOUT_S - 2 * f.period)
    assert f.fc.phase is Phase.FLYING
    f.run(4 * f.period)
    assert f.fc.phase is Phase.DISARMED
    f.source.read = real_read


def test_cannot_arm_without_state():
    f = Flight()
    f.source.read = lambda: None
    f.flip_arm_switch()
    assert f.fc.phase is Phase.DISARMED


def report_attitude(f, phi_deg=0.0, theta_deg=0.0):
    """From now on the IMU reports this attitude, whatever the simulator does."""
    real_read = type(f.source).read
    f.source.read = lambda: dataclasses.replace(
        real_read(f.source), phi=math.radians(phi_deg), theta=math.radians(theta_deg))


def in_phase(phase):
    f = Flight()
    if phase is Phase.FLYING:
        f.take_off()
    elif phase is Phase.IDLE:
        f.arm()
    else:
        f.flip_arm_switch()
    assert f.fc.phase is phase
    return f


@pytest.mark.parametrize("phase", [Phase.SETTLING, Phase.IDLE, Phase.FLYING])
@pytest.mark.parametrize("phi,theta", [(170, 0), (-90, 0), (0, 75), (180, 20), (50, 55)])
def test_sustained_tilt_disarms(phase, phi, theta):
    """Inverted counts too, and so do two moderate angles that add up."""
    f = in_phase(phase)
    report_attitude(f, phi, theta)
    before = f.motors.commands
    for _ in range(config.TILT_CUTOFF_SAMPLES - 1):
        f.fc.step()
    assert f.fc.phase is phase
    f.fc.step()
    assert f.fc.phase is Phase.DISARMED
    assert f.motors.calls[-1] == "disarm" and not f.motors.armed
    assert f.motors.commands - before == config.TILT_CUTOFF_SAMPLES


def test_tilt_below_the_cutoff_keeps_flying():
    f = in_phase(Phase.FLYING)
    report_attitude(f, phi_deg=60)
    for _ in range(5 * config.TILT_CUTOFF_SAMPLES):
        f.fc.step()
    assert f.fc.phase is Phase.FLYING


def test_a_level_sample_restarts_the_tilt_count():
    f = in_phase(Phase.FLYING)
    for _ in range(3):
        report_attitude(f, phi_deg=170)
        for _ in range(config.TILT_CUTOFF_SAMPLES - 1):
            f.fc.step()
        report_attitude(f)
        f.fc.step()
    assert f.fc.phase is Phase.FLYING


def test_reused_imu_samples_do_not_advance_the_tilt_count():
    f = in_phase(Phase.FLYING)
    report_attitude(f, phi_deg=170)
    tilted_read = f.source.read
    f.fc.step()                                  # one bad sample...
    f.source.read = lambda: None                 # ...reused while the IMU is late
    for _ in range(2 * config.TILT_CUTOFF_SAMPLES):
        f.fc.step()
    assert f.fc.phase is Phase.FLYING
    f.source.read = tilted_read                  # and it still counts
    for _ in range(config.TILT_CUTOFF_SAMPLES - 1):
        f.fc.step()
    assert f.fc.phase is Phase.DISARMED


def test_arming_on_a_slope_is_refused():
    f = Flight()
    f.run(0.1)
    report_attitude(f, phi_deg=8, theta_deg=8)   # 11.3 deg in total
    f.flip_arm_switch()
    assert f.fc.phase is Phase.DISARMED and "arm" not in f.motors.calls
    report_attitude(f, phi_deg=5)
    f.run(0.1, throttle=-1.0, arm=True)          # level again: still needs a new flip
    assert f.fc.phase is Phase.DISARMED
    f.flip_arm_switch()
    assert f.fc.phase is Phase.SETTLING


def test_non_finite_command_disarms():
    f = Flight()
    f.take_off()
    f.fc.controller.compute = lambda *a: Command(np.nan, 0, 0, 0)
    f.fc.step()
    assert f.fc.phase is Phase.DISARMED


def test_one_bad_arm_status_read_does_not_disarm_in_flight():
    """Register replies carry no CRC: a single corrupted ARM_STATUS read must
    not drop a flying drone. A real bridge-side disarm reads 0 twice."""
    f = Flight()
    f.take_off()
    glitches = iter([False])
    f.motors.is_armed = lambda: next(glitches, f.motors.armed)
    f.run(2 * config.BRIDGE_STATUS_PERIOD_S)
    assert f.fc.phase is Phase.FLYING


def test_null_motor_output_dry_run():
    m = NullMotorOutput()
    m.arm()
    m.output_speeds([1, 2, 3, 4])
    assert m.speeds == [1, 2, 3, 4] and m.is_armed()
    m.stop()
    assert m.speeds == [0.0] * 4 and m.is_armed()
    m.close()
    assert not m.armed and m.speeds == [0.0] * 4


# ---------------------------------------------------------------- drone.py


class FakeCamera:
    def __init__(self):
        self.closed = False

    def read_imu(self):
        return 0.0, np.array([0, 0, 0, 1.0]), np.zeros(3), np.array([0.0, config.G, 0.0])

    def close(self):
        self.closed = True


class FakeTracker:
    def __init__(self):
        self.stopped = False

    def latest(self):
        return None

    def stop(self):
        self.stopped = True


class ExplodingRC(FakeRC):
    def __init__(self, action):
        super().__init__(lambda: 0.0)
        self.action = action
        self.closed = False
        self.calls = 0

    def update(self):
        self.calls += 1
        if self.calls == 3:
            self.action()

    def close(self):
        self.closed = True


def run_main(monkeypatch, action, dry_run=False):
    hw_seen = {}

    def fake_open(hw, dry):
        hw_seen["dry_run"] = dry
        hw.motors = FakeMotors()
        hw.rc = ExplodingRC(action)
        hw.camera = FakeCamera()
        hw.tracker = FakeTracker()
        hw_seen["hw"] = hw

    monkeypatch.setattr(drone, "open_hardware", fake_open)
    code = drone.main(["--dry-run"] if dry_run else [])
    return code, hw_seen["hw"], hw_seen["dry_run"]


def raising(exc):
    def action():
        raise exc
    return action


@pytest.mark.parametrize("action,expected_code", [
    (raising(ValueError("bug in the loop")), 1),
    (raising(KeyboardInterrupt), 0),
    (lambda: os.kill(os.getpid(), signal.SIGTERM), 0),
], ids=["exception", "keyboard_interrupt", "sigterm"])
def test_every_exit_stops_disarms_and_closes(monkeypatch, action, expected_code):
    previous = signal.getsignal(signal.SIGTERM)
    code, hw, _ = run_main(monkeypatch, action)
    assert code == expected_code
    assert hw.motors.calls[-3:] == ["stop", "disarm", "close"]
    assert hw.tracker.stopped and hw.camera.closed and hw.rc.closed
    assert signal.getsignal(signal.SIGTERM) == previous


def test_losing_the_terminal_does_not_stop_the_flight(monkeypatch):
    previous = signal.getsignal(signal.SIGHUP)
    hangups = []

    def hang_up_then_stop():
        os.kill(os.getpid(), signal.SIGHUP)
        hangups.append(True)
        raise KeyboardInterrupt

    code, hw, _ = run_main(monkeypatch, hang_up_then_stop)
    assert hangups and code == 0                 # the loop ran on after the signal
    assert hw.motors.calls[-3:] == ["stop", "disarm", "close"]
    assert signal.getsignal(signal.SIGHUP) == previous


def console_logger(fd):
    handler = drone.ConsoleHandler(fd)
    logger = logging.Logger("console-test")
    logger.addHandler(handler)
    return logger, handler


def test_console_shows_everything_logged_before_close():
    read_end, write_end = os.pipe()
    logger, handler = console_logger(write_end)
    logger.warning("Disarmed: %s", "RC lost")
    logger.warning("second")
    handler.close()
    assert os.read(read_end, 1000) == b"Disarmed: RC lost\nsecond\n"
    os.close(read_end)
    os.close(write_end)


def test_stalled_terminal_never_blocks_the_caller():
    read_end, write_end = os.pipe()              # nobody reads: writes block once it is full
    logger, handler = console_logger(write_end)
    start = time.monotonic()
    for _ in range(3000):
        logger.warning("x" * 200)
    handler.close()
    assert time.monotonic() - start < 3.0
    os.close(read_end)                           # frees the writer thread
    handler._lines.put(None, timeout=5.0)
    handler._thread.join(timeout=5.0)
    assert not handler._thread.is_alive()
    os.close(write_end)


def test_dead_terminal_is_ignored():
    read_end, write_end = os.pipe()
    os.close(read_end)
    logger, handler = console_logger(write_end)
    logger.warning("nobody sees this")
    handler.close()
    assert not handler._thread.is_alive()
    os.close(write_end)


def test_dry_run_flag_reaches_hardware_setup(monkeypatch):
    _, _, dry = run_main(monkeypatch, raising(KeyboardInterrupt), dry_run=True)
    assert dry is True


@pytest.fixture
def zed_fails_to_open(monkeypatch):
    """open_hardware() gets an RC receiver, then the ZED fails to open."""
    import models.rx
    import models.zed

    monkeypatch.setattr(models.rx, "open_ibus", lambda: ExplodingRC(lambda: None))
    monkeypatch.setattr(models.zed, "ZedCamera", raising(RuntimeError("ZED open failed")))


def test_failure_after_motors_open_still_closes_motors(monkeypatch, zed_fails_to_open):
    motors = FakeMotors()
    monkeypatch.setattr(drone, "_open_motors", lambda: motors)
    assert drone.main([]) == 1
    assert motors.calls[-3:] == ["stop", "disarm", "close"]


def test_dry_run_uses_null_motor_output(monkeypatch, zed_fails_to_open):
    monkeypatch.setattr(drone, "_open_motors", lambda: pytest.fail("motors opened in dry run"))
    hw = drone.Hardware()
    with pytest.raises(RuntimeError):
        drone.open_hardware(hw, dry_run=True)
    assert isinstance(hw.motors, NullMotorOutput)
