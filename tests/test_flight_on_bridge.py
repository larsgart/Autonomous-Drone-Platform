"""FlightController and drone.py driving the real EscBridge over the fake SPI firmware."""

import inspect
import sys
import types

import pytest

import drone
from models import config
from models import esc_bridge as eb
from models.flight_controller import MotorOutput, NullMotorOutput, Phase
from tests.fake_esc_bridge import FakeBridge
from tests.harness import FakeClock, FakeMotors, Flight

PROTOCOL_METHODS = [name for name in vars(MotorOutput) if not name.startswith("_")]


@pytest.mark.parametrize("cls", [eb.EscBridge, NullMotorOutput, FakeMotors], ids=lambda cls: cls.__name__)
def test_implements_motor_output(cls):
    assert PROTOCOL_METHODS == ["arm", "disarm", "output_speeds", "stop", "close", "is_armed"]
    for name in PROTOCOL_METHODS:
        expected = inspect.signature(getattr(MotorOutput, name)).parameters
        assert list(inspect.signature(getattr(cls, name)).parameters) == list(expected), name


def test_control_loop_feeds_the_watchdog_with_margin():
    assert 1.0 / config.CONTROL_RATE_HZ < eb.MOTOR_CMD_TIMEOUT_S / 10


class BridgeFlight(Flight):
    """Flight whose sim is driven by what the fake firmware outputs."""

    def __init__(self):
        clock = FakeClock()
        self.firmware = FakeBridge(clock=clock)
        super().__init__(clock=clock, motors=eb.EscBridge(spi=self.firmware))
        self.firmware.frames.clear()  # self-check traffic

    def motor_output(self):
        fw = self.firmware
        return eb.channel_speeds_to_percent(fw.speeds) if fw.armed else [0.0] * 4

    def ticks(self, seconds, **sticks):
        """Frames received by the firmware, one list per control tick."""
        if sticks:
            self.rc.set(**sticks)
        per_tick = []
        for _ in range(int(round(seconds / self.period))):
            before = len(self.firmware.frames)
            self.run(self.period)
            per_tick.append(self.firmware.frames[before:])
        return per_tick


def speeds_frame(percent):
    channel = eb.percent_to_channel_speeds(percent)
    return ("MOTOR_SPEEDS", [b for s in channel for b in (s >> 8, s & 0xFF)])


ARM_STATUS_READ = ("READ_REGISTER", [eb.REGISTERS["ARM_STATUS"].addr])


def split_status_reads(ticks):
    """(ticks without arm-status reads, number of ticks that read the status)."""
    return [[fr for fr in t if fr != ARM_STATUS_READ] for t in ticks], \
        sum(ARM_STATUS_READ in t for t in ticks)


def test_arm_settle_idle_fly_disarm_on_the_wire():
    f = BridgeFlight()
    fw = f.firmware
    status_every = round(config.BRIDGE_STATUS_PERIOD_S / f.period)

    # Disarmed: nothing on the wire.
    assert all(t == [] for t in f.ticks(0.1, throttle=-1.0, arm=False))

    # Arm: arm command, status read-back, then zero throttle on the same tick.
    settle = f.ticks(config.ESC_ARM_SETTLE_S, throttle=-1.0, arm=True)
    assert settle[0] == [("ESC_ARM_DISARM", [1]), ARM_STATUS_READ, ("MOTOR_STOP", [0])]
    rest, reads = split_status_reads(settle[1:])
    assert all(t == [("MOTOR_STOP", [0])] for t in rest)
    assert reads == pytest.approx(len(settle) / status_every, abs=2)  # status read back ~10 Hz
    assert f.fc.phase is Phase.SETTLING and fw.armed

    # Idle on the ground: one MOTOR_SPEEDS frame per tick at MOTOR_IDLE.
    idle, _ = split_status_reads(f.ticks(0.5))
    assert f.fc.phase is Phase.IDLE
    assert all(t == [speeds_frame([config.MOTOR_IDLE] * 4)] for t in idle[1:])
    assert eb.channel_speeds_to_percent(fw.speeds) == pytest.approx([config.MOTOR_IDLE] * 4, abs=0.05)

    # Flying: exactly one MOTOR_SPEEDS frame per tick, matching the mixer's
    # output after the wiring reorder, and the sim (driven by the firmware's
    # outputs) climbs.
    for _ in range(int(round(3.0 / f.period))):
        [[tick]], _ = split_status_reads(f.ticks(f.period, throttle=0.5))
        assert tick == speeds_frame(f.fc.speeds)
    assert f.fc.phase is Phase.FLYING
    assert eb.channel_speeds_to_percent(fw.speeds) == pytest.approx(f.fc.speeds, abs=0.05)
    assert f.sim.pos[1] > 0.5

    # Disarm by switch: one disarm frame, then silence; the firmware is off.
    disarm = f.ticks(0.1, arm=False)
    assert disarm[0] == [("ESC_ARM_DISARM", [0])]
    assert all(t == [] for t in disarm[1:])
    assert not fw.armed and fw.speeds == [0] * 4
    assert fw.watchdog_trips == 0


def test_loop_notices_when_the_bridge_disarms_itself():
    """After a firmware-side disarm (watchdog trip, MCU reset) the loop must
    stop streaming ignored speeds and require a fresh switch flip."""
    f = BridgeFlight()
    f.take_off()
    f.firmware.frames.clear()
    f.firmware.armed = False                     # e.g. the watchdog tripped on a stall
    ticks = f.ticks(config.BRIDGE_STATUS_PERIOD_S + 2 * f.period)
    assert f.fc.phase is Phase.DISARMED
    assert ticks[-1] == []
    f.ticks(0.2)                                 # switch still on: no re-arm
    assert not f.firmware.armed
    assert ("ESC_ARM_DISARM", [1]) not in f.firmware.frames


def test_short_spi_error_does_not_drop_the_drone():
    f = BridgeFlight()
    f.take_off()
    height = f.sim.pos[1]
    f.firmware.fail_transfers = True
    f.run(config.BRIDGE_ERROR_TIMEOUT_S - f.period)
    f.firmware.fail_transfers = False
    f.run(1.0)
    assert f.fc.phase is Phase.FLYING and f.firmware.armed
    assert f.firmware.watchdog_trips == 0
    assert f.sim.pos[1] == pytest.approx(height, abs=0.1)
    f.firmware.fail_transfers = True             # the time starts again with each error
    f.run(config.BRIDGE_ERROR_TIMEOUT_S - f.period)


@pytest.mark.parametrize("ground", [True, False], ids=["settling", "flying"])
def test_lasting_spi_error_ends_the_loop_before_the_watchdog_trips(ground):
    f = BridgeFlight()
    f.flip_arm_switch() if ground else f.take_off()
    f.firmware.fail_transfers = True
    start = f.clock.t
    with pytest.raises(OSError, match="bus gone"):
        f.run(1.0)
    assert f.clock.t - start == pytest.approx(config.BRIDGE_ERROR_TIMEOUT_S, abs=2 * f.period)
    assert config.BRIDGE_ERROR_TIMEOUT_S < eb.MOTOR_CMD_TIMEOUT_S / 2


def test_failed_status_read_alone_does_not_disarm():
    f = BridgeFlight()
    f.take_off()

    def broken_read():
        raise OSError("bus glitch")

    f.fc.motors.is_armed = broken_read
    f.run(3 * config.BRIDGE_STATUS_PERIOD_S)
    assert f.fc.phase is Phase.FLYING


class FakeSpiDev:
    """spidev.SpiDev with nothing on the bus: MISO reads 0xFF."""

    instances = []

    def __init__(self):
        self.opened, self.closed = None, False
        self.max_speed_hz = self.mode = None
        FakeSpiDev.instances.append(self)

    def open(self, bus, device):
        self.opened = (bus, device)

    def xfer2(self, data):
        return [0xFF] * len(data)

    def close(self):
        self.closed = True


def test_missing_bridge_aborts_startup_before_rc_and_camera(monkeypatch, airframe_measured):
    import models.rx
    import models.zed

    FakeSpiDev.instances.clear()
    monkeypatch.setitem(sys.modules, "spidev", types.SimpleNamespace(SpiDev=FakeSpiDev))
    opened = []
    monkeypatch.setattr(models.rx, "open_ibus", lambda: opened.append("rc"))
    monkeypatch.setattr(models.zed, "ZedCamera", lambda: opened.append("zed"))

    assert drone.main([]) == 1
    assert opened == []
    [spi] = FakeSpiDev.instances
    assert spi.opened == (eb.SPI_BUS, eb.SPI_DEVICE)
    assert spi.max_speed_hz == eb.SPI_MAX_SPEED_HZ and spi.mode == 0
    assert spi.closed
