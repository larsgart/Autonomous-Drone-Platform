"""
Jetson-side SPI client for the Seeed XIAO ESC bridge (Seeed_XIAO/Jetson_ESC_Bridge).

Wire protocol (SPI mode 0, MSB first, big-endian multi-byte values):

    Command frame:  0xBC 0x9E | cmd | data[n] | crc_hi crc_lo
                    n = COMMANDS[cmd].data_length
                    CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection,
                    no final xor) over start bytes + cmd + data.

    Register read:  transfer 1: READ_REGISTER command frame, data = register address
                    transfer 2: READ_PAD_BYTES filler bytes, then `length` bytes;
                                the register value is what comes back on MISO
                                after the pad bytes.

The firmware silently drops frames with a bad CRC, unknown command or (for
MOTOR_SPEEDS) any value above MOTOR_SPEED_MAX, ignores MOTOR_SPEEDS while
disarmed, and has no acknowledgements: state is confirmed by reading registers.

Firmware 1.3+ disarms on its own if armed and no arm/speeds/stop command has
arrived for MOTOR_CMD_TIMEOUT_S, so callers must stream output_speeds() (or stop()).

The protocol constants below are pinned to the firmware sources by
tests/test_esc_bridge_contract.py. Airframe wiring (CHANNEL_TO_LOGICAL) lives in
models/config.py.
"""

import logging
import math
import threading
import time
from typing import NamedTuple

from . import config

log = logging.getLogger(__name__)


class Command(NamedTuple):
    id: int
    data_length: int


class Register(NamedTuple):
    addr: int
    length: int


# ---- Protocol contract (names match the firmware's *_CMD / *_REG defines) ----
START_BYTES = (0xBC, 0x9E)
CRC_INIT = 0xFFFF
CRC_POLY = 0x1021
READ_PAD_BYTES = 4
MOTOR_SPEED_MAX = 1999  # firmware speed units; 0 = 1000 us pulse, 1999 = ~2000 us
MOTOR_CMD_TIMEOUT_S = 0.250  # firmware 1.3+ watchdog (MOTOR_CMD_TIMEOUT_MS)

COMMANDS = {
    "DEBUG_MODE":     Command(0x00, 1),
    "ESC_ARM_DISARM": Command(0x01, 1),
    "MOTOR_SPEEDS":   Command(0x02, 8),
    "MOTOR_STOP":     Command(0x03, 1),
    "SET_LED_STATE":  Command(0x04, 1),
    "READ_REGISTER":  Command(0x05, 1),
}

REGISTERS = {
    "FIRMWARE_VERSION": Register(0x00, 2),  # major, minor
    "BATTERY_VOLTAGE":  Register(0x01, 2),  # mV
    "ESC_CURRENT":      Register(0x02, 2),  # mA
    "JETSON_CURRENT":   Register(0x03, 2),  # mA
    "TELEMETRY_DATA":   Register(0x04, 6),  # battery mV, ESC mA, Jetson mA
    "ARM_STATUS":       Register(0x05, 1),  # 1 = armed
    "MOTOR_SPEEDS":     Register(0x06, 8),  # 4 x speed, firmware channel order
    "SPI_DATA_CRC":     Register(0x07, 4),  # last cmd (u16), its computed CRC
    "DEBUG_STATUS":     Register(0x08, 1),  # 1 = debug mode
}

# Firmware versions speaking exactly this protocol. 1.2 lacks the command watchdog.
SUPPORTED_FIRMWARE_VERSIONS = {(1, 2), (1, 3)}
FIRST_WATCHDOG_FIRMWARE = (1, 3)

# ---- SPI link ----
SPI_BUS = 0
SPI_DEVICE = 0
SPI_MAX_SPEED_HZ = 4_000_000
# Minimum idle time between transfers. The firmware parses bytes and runs the
# command in separate steps of its main loop; a frame that starts before the
# previous one has been executed can overwrite it, and a read's pad bytes must
# not be clocked before the firmware has queued the reply.
MIN_TRANSFER_GAP_S = 200e-6


class EscBridgeError(RuntimeError):
    """The bridge did not answer, answered wrongly, or the client is closed."""


class Telemetry(NamedTuple):
    battery_voltage: float  # V
    esc_current: float      # A
    jetson_current: float   # A


def crc16(data) -> int:
    crc = CRC_INIT
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ CRC_POLY) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode_frame(command: Command, data) -> list:
    data = list(data)
    if len(data) != command.data_length:
        raise ValueError(f"command 0x{command.id:02X} takes {command.data_length} data bytes, got {len(data)}")
    frame = [*START_BYTES, command.id, *data]
    crc = crc16(frame)
    return frame + [crc >> 8, crc & 0xFF]


def percent_to_channel_speeds(speeds) -> list:
    """Logical 0..100 % speeds -> firmware channel-order speed units."""
    values = [float(s) for s in speeds]
    if len(values) != 4:
        raise ValueError(f"expected 4 motor speeds, got {len(values)}")
    if not all(math.isfinite(v) for v in values):
        raise ValueError(f"motor speeds must be finite, got {values}")
    scaled = [round(min(max(v, 0.0), 100.0) / 100.0 * MOTOR_SPEED_MAX) for v in values]
    return [scaled[logical] for logical in config.CHANNEL_TO_LOGICAL]


def channel_speeds_to_percent(channel_speeds) -> list:
    logical = [0.0] * 4
    for channel, logical_index in enumerate(config.CHANNEL_TO_LOGICAL):
        logical[logical_index] = channel_speeds[channel] / MOTOR_SPEED_MAX * 100.0
    return logical


def _u16(raw, offset=0) -> int:
    return (raw[offset] << 8) | raw[offset + 1]


class EscBridge:
    """
    Motor output and telemetry over SPI. Construction runs self_check() and
    raises EscBridgeError if the bridge does not answer correctly.

    `spi` is any object with xfer2(list[int]) -> list[int] and close(); when
    omitted, /dev/spidev{SPI_BUS}.{SPI_DEVICE} is opened with spidev.
    """

    def __init__(self, spi=None):
        if spi is None:
            import spidev
            spi = spidev.SpiDev()
            spi.open(SPI_BUS, SPI_DEVICE)
            spi.max_speed_hz = SPI_MAX_SPEED_HZ
            spi.mode = 0
        self._spi = spi
        self._lock = threading.Lock()
        self._last_transfer = 0.0
        try:
            self.self_check()
        except BaseException:
            self.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # ---- motor control ----

    def arm(self) -> None:
        self._send("ESC_ARM_DISARM", [0x01])
        if not self.is_armed():
            raise EscBridgeError("bridge did not arm (arm status reads 0 after ARM command)")

    def disarm(self) -> None:
        self._send("ESC_ARM_DISARM", [0x00])

    def output_speeds(self, speeds) -> None:
        """4 speeds in % (0..100), logical order [FR, RR, RL, FL]; out-of-range values are clipped."""
        payload = []
        for speed in percent_to_channel_speeds(speeds):
            payload += [speed >> 8, speed & 0xFF]
        self._send("MOTOR_SPEEDS", payload)

    def stop(self) -> None:
        self._send("MOTOR_STOP", [0x00])

    def close(self) -> None:
        with self._lock:
            spi, self._spi = self._spi, None
            if spi is None:
                return
            try:
                self._transfer(spi, encode_frame(COMMANDS["ESC_ARM_DISARM"], [0x00]))
            except Exception:
                log.exception("Failed to send disarm while closing ESC bridge")
            finally:
                spi.close()

    # ---- telemetry ----

    def firmware_version(self) -> tuple:
        raw = self._read("FIRMWARE_VERSION")
        return raw[0], raw[1]

    def battery_voltage(self) -> float:
        return _u16(self._read("BATTERY_VOLTAGE")) / 1000.0

    def esc_current(self) -> float:
        return _u16(self._read("ESC_CURRENT")) / 1000.0

    def jetson_current(self) -> float:
        return _u16(self._read("JETSON_CURRENT")) / 1000.0

    def telemetry(self) -> Telemetry:
        raw = self._read("TELEMETRY_DATA")
        return Telemetry(*(_u16(raw, i) / 1000.0 for i in (0, 2, 4)))

    def is_armed(self) -> bool:
        return self._read("ARM_STATUS")[0] == 1

    def is_debug_mode(self) -> bool:
        return self._read("DEBUG_STATUS")[0] == 1

    def commanded_speeds(self) -> list:
        """Speeds the firmware is outputting, in % and logical order."""
        raw = self._read("MOTOR_SPEEDS")
        return channel_speeds_to_percent([_u16(raw, 2 * i) for i in range(4)])

    def self_check(self) -> tuple:
        """Leave debug mode (which also disarms) and verify the bridge answers sanely."""
        self._send("DEBUG_MODE", [0x00])
        version = self.firmware_version()
        if version not in SUPPORTED_FIRMWARE_VERSIONS:
            raise EscBridgeError(
                f"ESC bridge firmware version read returned {version}, expected one of "
                f"{sorted(SUPPORTED_FIRMWARE_VERSIONS)}; check SPI wiring, power and flashed firmware")
        if self.is_armed() or self.is_debug_mode():
            raise EscBridgeError("ESC bridge still armed or in debug mode after DEBUG_MODE off")
        if version < FIRST_WATCHDOG_FIRMWARE:
            log.warning("ESC bridge firmware %d.%d has no command watchdog", *version)
        log.info("ESC bridge firmware %d.%d OK", *version)
        return version

    # ---- transport ----

    def _send(self, command_name: str, data) -> None:
        frame = encode_frame(COMMANDS[command_name], data)
        with self._lock:
            self._transfer(self._open_spi(), frame)

    def _read(self, register_name: str) -> list:
        register = REGISTERS[register_name]
        request = encode_frame(COMMANDS["READ_REGISTER"], [register.addr])
        with self._lock:
            spi = self._open_spi()
            self._transfer(spi, request)
            reply = self._transfer(spi, [0x00] * (READ_PAD_BYTES + register.length))
        return list(reply[READ_PAD_BYTES:])

    def _open_spi(self):
        if self._spi is None:
            raise EscBridgeError("ESC bridge is closed")
        return self._spi

    def _transfer(self, spi, data) -> list:
        wait = self._last_transfer + MIN_TRANSFER_GAP_S - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        try:
            return spi.xfer2(list(data))
        finally:
            self._last_transfer = time.monotonic()
