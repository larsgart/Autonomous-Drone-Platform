"""tools/motor_spin_check.py scripted against the fake firmware (real time, ~1.5 s)."""

import time

from models import config
from models import esc_bridge as eb
from tests.fake_esc_bridge import FakeBridge
from tools import motor_spin_check


def run_tool(monkeypatch, capsys, firmware, answers):
    answers = iter(answers)
    monkeypatch.setattr("builtins.input", lambda prompt="": next(answers))
    monkeypatch.setattr(motor_spin_check, "EscBridge", lambda: eb.EscBridge(spi=firmware))
    monkeypatch.setattr(config, "ESC_ARM_SETTLE_S", 0.0)
    monkeypatch.setattr(eb, "MOTOR_CMD_TIMEOUT_S", 0.05)
    monkeypatch.setattr("sys.argv", ["motor_spin_check.py", "--seconds", "0.05"])
    motor_spin_check.main()
    return capsys.readouterr().out


def correct_answers(physical_of_logical):
    answers = ["", ""]  # props-off confirmation, connect
    for logical in range(4):
        physical = physical_of_logical[logical]
        spin = "ccw" if config.PROP_SPIN_CCW[physical] > 0 else "cw"
        answers += ["", motor_spin_check.POSITIONS[physical], spin]
    return answers + [""]  # watchdog step


def test_correct_wiring_passes_every_step(monkeypatch, capsys):
    firmware = FakeBridge(clock=time.monotonic)
    out = run_tool(monkeypatch, capsys, firmware, correct_answers([0, 1, 2, 3]))
    assert "MISMATCH" not in out
    assert f"CHANNEL_TO_LOGICAL should be {config.CHANNEL_TO_LOGICAL} (unchanged)" in out
    assert "Watchdog: ok" in out
    assert not firmware.armed and firmware.close_calls == 1


def test_swapped_wiring_suggests_the_fix(monkeypatch, capsys):
    # Logical 0 and 1 drive each other's physical motor.
    out = run_tool(monkeypatch, capsys, FakeBridge(clock=time.monotonic), correct_answers([1, 0, 2, 3]))
    c2l = config.CHANNEL_TO_LOGICAL
    swapped = tuple({0: 1, 1: 0}.get(m, m) for m in c2l)
    assert f"CHANNEL_TO_LOGICAL should be {swapped}: edit" in out
    assert out.count("MISMATCH") == 2  # positions only; spins match their physical motors


def test_firmware_without_watchdog_skips_that_step(monkeypatch, capsys):
    out = run_tool(monkeypatch, capsys, FakeBridge(version=(1, 2)), correct_answers([0, 1, 2, 3])[:-1])
    assert "Watchdog: SKIPPED" in out
