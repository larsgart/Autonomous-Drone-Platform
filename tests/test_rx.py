import struct
import time

import pytest

from models.rx import FRAME_LEN, IbusReader, parse_frame
from tests.harness import FakeClock


def frame(channels=None, corrupt=False):
    channels = channels or [1500 + i for i in range(14)]
    body = b"\x20\x40" + struct.pack("<14H", *channels)
    checksum = (0xFFFF - sum(body)) & 0xFFFF
    if corrupt:
        checksum ^= 1
    return body + struct.pack("<H", checksum)


class FakeUart:
    """Non-blocking: read() returns what is queued, never waits."""

    def __init__(self):
        self.data = bytearray()
        self.closed = False

    def feed(self, b):
        self.data += b

    def read(self, n):
        out, self.data = bytes(self.data[:n]), self.data[n:]
        return out

    def close(self):
        self.closed = True


def reader():
    uart, clock = FakeUart(), FakeClock()
    return IbusReader(uart, clock), uart, clock


def test_parse_frame():
    assert len(frame()) == FRAME_LEN
    assert parse_frame(frame()) == [1500 + i for i in range(14)]
    assert parse_frame(frame(corrupt=True)) is None
    assert parse_frame(frame()[:-1]) is None


def test_resyncs_mid_stream_and_keeps_newest():
    r, uart, clock = reader()
    uart.feed(frame()[10:] + b"\x00\x20\x41\x20" + frame([1000] * 14) + frame([2000] * 14)[:5])
    r.update()
    assert r.channels == [1000] * 14
    uart.feed(frame([2000] * 14)[5:])
    r.update()
    assert r.channels == [2000] * 14


def test_header_bytes_inside_payload_do_not_break_sync():
    # channel value 0x4020 puts "20 40" inside the payload
    r, uart, _ = reader()
    uart.feed(frame([0x4020] * 14) + frame([1234] * 14))
    r.update()
    assert r.channels == [1234] * 14


def test_bad_checksum_is_rejected_and_resynced():
    r, uart, _ = reader()
    uart.feed(frame([1100] * 14, corrupt=True) + frame([1200] * 14))
    r.update()
    assert r.channels == [1200] * 14
    assert r.bad_frames == 1


def test_split_header_across_reads():
    r, uart, _ = reader()
    f = frame([1300] * 14)
    uart.feed(f[:1])
    r.update()
    uart.feed(f[1:])
    r.update()
    assert r.channels == [1300] * 14


def test_no_data_returns_immediately_and_age_grows():
    r, uart, clock = reader()
    assert r.age(clock()) == float("inf")
    uart.feed(frame())
    r.update()
    assert r.age(clock()) == 0.0
    clock.t += 0.7
    start = time.monotonic()
    for _ in range(100):
        r.update()
    assert time.monotonic() - start < 0.1
    assert r.age(clock()) == pytest.approx(0.7)
    assert r.channels is not None  # last frame kept; staleness is judged by age


def test_garbage_does_not_grow_buffer():
    r, uart, _ = reader()
    for _ in range(100):
        uart.feed(bytes(range(256)))
        r.update()
    assert len(r._buf) <= 4 * FRAME_LEN
    assert r.channels is None


def test_close_releases_uart():
    r, uart, _ = reader()
    r.close()
    assert uart.closed
