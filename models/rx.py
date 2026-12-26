"""
FlySky iBUS receiver reader (non-blocking).

Frame: 0x20 0x40, 14 little-endian uint16 channels (microseconds), then a
little-endian checksum = 0xFFFF - sum of the first 30 bytes.
"""

from __future__ import annotations

import struct
import time

from . import config

HEADER = b"\x20\x40"
FRAME_LEN = 32
CHANNELS = 14
_MAX_BUFFER = 4 * FRAME_LEN
_READ_CHUNK = 1024


def parse_frame(frame: bytes) -> list[int] | None:
    """Channels of one 32-byte frame, or None if header/checksum is wrong."""
    if len(frame) != FRAME_LEN or frame[:2] != HEADER:
        return None
    (checksum,) = struct.unpack_from("<H", frame, FRAME_LEN - 2)
    if checksum != (0xFFFF - sum(frame[:FRAME_LEN - 2])) & 0xFFFF:
        return None
    return list(struct.unpack_from(f"<{CHANNELS}H", frame, 2))


class IbusReader:
    """Consumes whatever bytes the UART has and keeps the newest valid frame.

    The UART must be non-blocking (pyserial timeout=0): update() never waits.
    """

    def __init__(self, uart, clock=time.monotonic):
        self._uart = uart
        self._clock = clock
        self._buf = bytearray()
        self.channels: list[int] | None = None
        self.frame_time: float | None = None
        self.bad_frames = 0

    def update(self) -> None:
        self._buf += self._uart.read(_READ_CHUNK)
        while True:
            start = self._buf.find(HEADER)
            if start < 0:
                # keep a trailing 0x20 that may start the next header
                del self._buf[:-1 if self._buf.endswith(HEADER[:1]) else len(self._buf)]
                break
            del self._buf[:start]
            if len(self._buf) < FRAME_LEN:
                break
            channels = parse_frame(bytes(self._buf[:FRAME_LEN]))
            if channels is None:
                self.bad_frames += 1
                del self._buf[:1]  # resync on the next header
                continue
            del self._buf[:FRAME_LEN]
            self.channels = channels
            self.frame_time = self._clock()
        del self._buf[:-_MAX_BUFFER]

    def age(self, now: float) -> float:
        """Seconds since the last valid frame (inf if none yet)."""
        return float("inf") if self.frame_time is None else now - self.frame_time

    def close(self) -> None:
        self._uart.close()


def open_ibus(port: str = config.RC_PORT, baud: int = config.RC_BAUD) -> IbusReader:
    import serial  # hardware-only dependency

    return IbusReader(serial.Serial(port=port, baudrate=baud, timeout=0))
