"""No flight on placeholder airframe constants, and --props-off never flies."""

import pytest

import drone
from models import config
from models.flight_controller import FlightController, Phase
from tests.harness import FakeMotors, Flight


def start(monkeypatch, *args):
    """drone.main(args) up to the loop. (exit code, dry_run given to open_hardware or None, ground_only)"""
    seen = {"dry_run": None, "ground_only": None}

    def open_hardware(hw, dry_run):
        seen["dry_run"] = dry_run
        hw.motors = FakeMotors()

    def run(self):
        seen["ground_only"] = self.ground_only
        raise KeyboardInterrupt

    monkeypatch.setattr(drone, "open_hardware", open_hardware)
    monkeypatch.setattr(FlightController, "run", run)
    return drone.main(list(args)), seen["dry_run"], seen["ground_only"]


def test_refuses_to_fly_on_placeholders_before_touching_any_hardware(monkeypatch, caplog):
    monkeypatch.setattr(config, "AIRFRAME_MEASURED", False)
    assert start(monkeypatch) == (2, None, None)
    assert start(monkeypatch, "--live") == (2, None, None)
    assert "--props-off" in caplog.text


@pytest.mark.parametrize("measured", [False, True])
def test_bench_modes_start_either_way(monkeypatch, measured):
    monkeypatch.setattr(config, "AIRFRAME_MEASURED", measured)
    assert start(monkeypatch, "--dry-run") == (0, True, False)
    assert start(monkeypatch, "--props-off") == (0, False, True)


def test_flies_once_measured(monkeypatch, airframe_measured):
    assert start(monkeypatch) == (0, False, False)


def test_bench_modes_exclude_each_other(monkeypatch):
    with pytest.raises(SystemExit):
        start(monkeypatch, "--dry-run", "--props-off")


def ground_only_flight() -> Flight:
    f = Flight()
    f.fc.ground_only = True
    f.arm()
    assert f.fc.phase is Phase.IDLE
    return f


def test_props_off_stays_at_idle_whatever_the_sticks():
    f = ground_only_flight()
    for sticks in (dict(throttle=1.0), dict(throttle=-1.0), dict(throttle=0.0),
                   dict(throttle=1.0, roll=1.0, pitch=-1.0, yaw=1.0)):
        for _ in range(100):
            before = f.motors.commands
            f.run(f.period, **sticks)
            assert f.fc.phase is Phase.IDLE and f.fc.speeds == [config.MOTOR_IDLE] * 4
            assert f.motors.commands == before + 1


@pytest.mark.parametrize("lost", ["rc", "camera"])
def test_props_off_disarms_on_a_lost_input_even_with_the_throttle_up(lost):
    f = ground_only_flight()
    f.run(0.1, throttle=1.0)
    if lost == "rc":
        f.rc.alive = False
    else:
        f.source.alive = False
    f.run(config.RC_TIMEOUT_S + config.POSE_TIMEOUT_S)
    assert f.fc.phase is Phase.DISARMED
