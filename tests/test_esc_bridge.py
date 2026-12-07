"""Behaviour of models/esc_bridge.py against a fake bridge (no hardware needed)."""

import logging
import math
import sys
from pathlib import Path

import pytest

from models import config
from models import esc_bridge as eb
from tests.fake_esc_bridge import FakeBridge

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def fake():
    return FakeBridge()


@pytest.fixture
def bridge(fake):
    return eb.EscBridge(spi=fake)


def test_import_does_not_need_spidev():
    assert "spidev" not in sys.modules


def test_self_check_leaves_debug_mode_and_disarms(fake):
    fake.armed, fake.speeds = True, [500] * 4
    eb.EscBridge(spi=fake)
    assert fake.frames[0] == ("DEBUG_MODE", [0x00])
    assert not fake.armed and fake.speeds == [0] * 4


@pytest.mark.parametrize("version", [(0xFF, 0xFF), (0x00, 0x00), (2, 0)])
def test_self_check_rejects_wrong_or_missing_bridge(version):
    fake = FakeBridge(version=version)
    with pytest.raises(eb.EscBridgeError, match="firmware version"):
        eb.EscBridge(spi=fake)
    assert fake.close_calls == 1
    assert fake.frames[-1] == ("ESC_ARM_DISARM", [0x00])


def test_self_check_rejects_bridge_that_stays_armed():
    class StuckArmed(FakeBridge):
        def _register_value(self, register):
            if register == eb.REGISTERS["ARM_STATUS"]:
                return [1]
            return super()._register_value(register)

    with pytest.raises(eb.EscBridgeError, match="armed"):
        eb.EscBridge(spi=StuckArmed())


def test_old_firmware_without_watchdog_is_accepted_with_warning(caplog):
    with caplog.at_level(logging.WARNING):
        eb.EscBridge(spi=FakeBridge(version=(1, 2)))
    assert "watchdog" in caplog.text


def test_arm_reads_back_status(bridge, fake):
    bridge.arm()
    assert fake.armed


def test_arm_raises_if_bridge_does_not_arm():
    bridge = eb.EscBridge(spi=FakeBridge(honours_arm=False))
    with pytest.raises(eb.EscBridgeError, match="did not arm"):
        bridge.arm()


def test_disarm_zeroes_motors(bridge, fake):
    bridge.arm()
    bridge.output_speeds([10, 10, 10, 10])
    bridge.disarm()
    assert not fake.armed and fake.speeds == [0] * 4


def test_output_speeds_scales_and_reorders_to_channels(bridge, fake):
    bridge.arm()
    logical = [100, 0, 50, 25]
    bridge.output_speeds(logical)
    scaled = [1999, 0, 1000, 500]
    assert fake.speeds == [scaled[m] for m in config.CHANNEL_TO_LOGICAL]
    assert bridge.commanded_speeds() == pytest.approx(logical, abs=0.05)


def test_channel_map_is_a_permutation():
    assert sorted(config.CHANNEL_TO_LOGICAL) == [0, 1, 2, 3]


def test_channel_map_semantics(monkeypatch):
    monkeypatch.setattr(config, "CHANNEL_TO_LOGICAL", (0, 3, 1, 2))
    assert eb.percent_to_channel_speeds([10, 20, 30, 40]) == [200, 800, 400, 600]
    assert eb.channel_speeds_to_percent([200, 800, 400, 600]) == pytest.approx([10, 20, 30, 40], abs=0.05)


def test_output_speeds_frame_bytes(bridge, fake, monkeypatch):
    monkeypatch.setattr(config, "CHANNEL_TO_LOGICAL", (0, 1, 2, 3))
    sent = []
    fake_xfer = fake.xfer2
    fake.xfer2 = lambda data: (sent.append(data), fake_xfer(data))[1]
    bridge.output_speeds([100, 0, 0, 12.5])
    payload = [0x07, 0xCF, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFA]  # 1999, 0, 0, 250
    frame = [0xBC, 0x9E, eb.COMMANDS["MOTOR_SPEEDS"].id, *payload]
    crc = eb.crc16(frame)
    assert sent == [frame + [crc >> 8, crc & 0xFF]]


def test_output_speeds_clips(bridge, fake):
    bridge.arm()
    bridge.output_speeds([-5, 150, 0.0, 100.0001])
    assert sorted(fake.speeds) == [0, 0, 1999, 1999]
    assert all(s <= eb.MOTOR_SPEED_MAX for s in fake.speeds)


@pytest.mark.parametrize("speeds", [[1, 2, 3], [1, 2, 3, 4, 5], []])
def test_output_speeds_rejects_wrong_length(bridge, speeds):
    with pytest.raises(ValueError):
        bridge.output_speeds(speeds)


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_output_speeds_rejects_non_finite(bridge, fake, bad):
    sent_before = len(fake.frames)
    with pytest.raises(ValueError):
        bridge.output_speeds([10, bad, 10, 10])
    assert len(fake.frames) == sent_before


def test_output_speeds_accepts_any_sequence(bridge, fake):
    bridge.arm()
    bridge.output_speeds(s for s in (1, 1, 1, 1))
    assert fake.speeds == [20] * 4


def test_stop_zeroes_but_stays_armed(bridge, fake):
    bridge.arm()
    bridge.output_speeds([30, 30, 30, 30])
    bridge.stop()
    assert fake.armed and fake.speeds == [0] * 4


def test_telemetry_units(bridge):
    assert bridge.firmware_version() == (1, 3)
    assert bridge.battery_voltage() == pytest.approx(16.8)
    assert bridge.esc_current() == pytest.approx(12.345)
    assert bridge.jetson_current() == pytest.approx(1.5)
    assert bridge.telemetry() == pytest.approx((16.8, 12.345, 1.5))
    assert bridge.is_armed() is False


def test_close_disarms_releases_bus_and_is_idempotent(bridge, fake):
    bridge.arm()
    bridge.close()
    bridge.close()
    assert fake.close_calls == 1
    assert not fake.armed
    assert [f for f in fake.frames if f == ("ESC_ARM_DISARM", [0x00])] == [("ESC_ARM_DISARM", [0x00])]


def test_close_releases_bus_even_if_disarm_fails(bridge, fake):
    fake.fail_transfers = True
    bridge.close()
    assert fake.close_calls == 1


def test_use_after_close_raises(bridge):
    bridge.close()
    with pytest.raises(eb.EscBridgeError, match="closed"):
        bridge.output_speeds([0, 0, 0, 0])


def test_context_manager_closes(fake):
    with eb.EscBridge(spi=fake) as bridge:
        bridge.arm()
    assert fake.close_calls == 1 and not fake.armed


def test_bench_checklist_covers_the_bridge_and_rc_failsafe_and_names_real_tools():
    checks = config.hardware_checks()
    constants = " ".join(c.constant for c in checks)
    # Receivers may keep sending valid iBUS frames after the link is lost,
    # which RC_TIMEOUT_S cannot detect: the receiver failsafe must be checked.
    for needed in ("firmware version", "pulse endpoints", "CHANNEL_TO_LOGICAL", "PROP_SPIN_CCW", "watchdog",
                   "failsafe"):
        assert needed in constants
    for check in checks:
        assert not check.tool.startswith("tools/") or (ROOT / check.tool).is_file(), check.tool
