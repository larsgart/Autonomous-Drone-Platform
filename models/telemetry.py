"""
What the control loop reports about itself: one row per tick, plus events.

Telemetry only packs a row and hands it to a non-blocking socket. Writing the
log and serving the live view happen in another process, tools/flight_recorder.py:
a Python thread here could hold the GIL and delay the control loop. When that
process is slow, rows are dropped; when it is gone, telemetry goes quiet.
"""

from __future__ import annotations

import logging
import math
import socket
import struct
import subprocess
import sys
from pathlib import Path
from typing import NamedTuple, Sequence

from . import config
from .estimator import State
from .lqr import Command, Setpoint

log = logging.getLogger(__name__)

PHASES = ("disarmed", "settling", "idle", "flying", "descending", "landing")  # flight_controller.Phase values
RC_CHANNELS = 14

COLUMNS = (
    "t", "dt", "phase",                             # s since the first tick, s, index into PHASES
    "fresh", "imu_time", "pose_age", "rc_age",      # new IMU sample?, sensor clock s, s, s
    "phi", "theta", "psi", "p", "q", "r",           # rad, rad/s
    "a_up",                                         # m/s^2, IMU, world up, 0 at rest
    "x", "y", "z", "heading",                       # camera pose: m, and its own psi in rad
    "v_right", "v_up", "v_back",                    # m/s, heading frame
    "sp_right", "sp_fwd", "sp_up", "sp_r",          # m/s and rad/s; 0 unless flying
    "want_phi", "want_theta",                       # rad
    "collective", "roll", "pitch", "yaw", "z_up",   # controller output, climb integrator
    "m0", "m1", "m2", "m3",                         # %, logical order
    *(f"ch{i}" for i in range(RC_CHANNELS)),        # us
)
NAN = float("nan")

ROW, EVENT = b"R", b"E"
_ROW_FORMAT = struct.Struct(f"<{len(COLUMNS)}d")
_EVENT_TIME = struct.Struct("<d")
MAX_MESSAGE = 4096
READY = b"ready"
START_TIMEOUT_S = 15.0


class Tick(NamedTuple):
    """The loop's values after one step(). `t` is on the controller's clock."""
    t: float
    dt: float
    phase: str
    fresh: bool
    state: State | None
    rc_age: float
    channels: Sequence[int] | None
    setpoint: Setpoint
    want_tilt: tuple[float, float]
    command: Command
    z_up: float
    speeds: Sequence[float]

    def row(self, start: float) -> tuple[float, ...]:
        s, sp, cmd = self.state, self.setpoint, self.command
        sensors = (NAN,) * 2 if s is None else (s.imu_time, self.t - s.pose_time)
        estimate = (NAN,) * 14 if s is None else (
            s.phi, s.theta, s.psi, s.p, s.q, s.r, s.a_up, *s.position, s.heading, *s.v_heading)
        channels = tuple(self.channels or ())[:RC_CHANNELS]
        return (self.t - start, self.dt, PHASES.index(self.phase),
                self.fresh, *sensors, self.rc_age, *estimate,
                sp.v_right, sp.v_fwd, sp.v_up, sp.r, *self.want_tilt,
                cmd.collective, cmd.roll, cmd.pitch, cmd.yaw, self.z_up, *self.speeds,
                *channels, *(NAN,) * (RC_CHANNELS - len(channels)))


def decode(message: bytes) -> tuple[float, ...] | dict:
    """A row in COLUMNS order, or an event as {"t", "label"}."""
    body = message[1:]
    if message[:1] == ROW:
        return _ROW_FORMAT.unpack(body)
    t, = _EVENT_TIME.unpack_from(body)
    return {"t": round(t, 3), "label": body[_EVENT_TIME.size:].decode()}


class NullTelemetry:
    def record(self, tick: Tick) -> None: ...
    def event(self, t: float, label: str) -> None: ...
    def close(self) -> None: ...


class Telemetry:
    """Sends ticks and events to `sock`. No method blocks or raises."""

    def __init__(self, sock: socket.socket, process: subprocess.Popen | None = None):
        sock.setblocking(False)
        self._sock: socket.socket | None = sock
        self._process = process
        self._start: float | None = None
        self.dropped = 0

    def record(self, tick: Tick) -> None:
        if self._start is None:
            self._start = tick.t
        if self._sock is not None:
            self._send(lambda: ROW + _ROW_FORMAT.pack(*tick.row(self._start)))

    def event(self, t: float, label: str) -> None:
        since = t - (t if self._start is None else self._start)
        self._send(lambda: EVENT + _EVENT_TIME.pack(since) + label.encode()[:MAX_MESSAGE - 16])

    def _send(self, message) -> None:
        if self._sock is None:
            return
        try:
            self._sock.send(message())
        except BlockingIOError:
            self.dropped += 1
        except Exception:
            log.exception("Telemetry stopped; flying on without it")
            self._sock.close()
            self._sock = None

    def close(self) -> None:
        """End of the stream; the recorder process then finishes its file."""
        if self.dropped:
            log.warning("Telemetry dropped %d messages", self.dropped)
        if self._sock is not None:
            self._sock.close()
            self._sock = None
        if self._process is not None:
            try:
                self._process.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                log.warning("The flight recorder is still writing")


def start_recorder(log_path: Path, live_port: int | None = None) -> Telemetry | NullTelemetry:
    """Start the recorder process and wait until it listens; call this before
    the control loop runs. A drone without a log still flies: failure is only
    a warning."""
    ours, theirs = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    command = [sys.executable, "-m", "tools.flight_recorder", str(theirs.fileno()), str(log_path.resolve())]
    if live_port is not None:
        command += ["--live", str(live_port)]
    try:
        # Its own session, so that Ctrl-C reaches only the flight process.
        process = subprocess.Popen(command, pass_fds=[theirs.fileno()], start_new_session=True,
                                   stdin=subprocess.DEVNULL, cwd=Path(__file__).resolve().parent.parent)
    except OSError:
        log.exception("No flight recorder")
        ours.close()
        return NullTelemetry()
    finally:
        theirs.close()
    ours.settimeout(START_TIMEOUT_S)
    try:
        ready = ours.recv(len(READY)) == READY
    except OSError:
        ready = False
    if not ready:
        log.warning("The flight recorder did not start; there may be no flight log")
    return Telemetry(ours, process)
