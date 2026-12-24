"""
The process beside drone.py that writes the flight log and serves the live view.
drone.py starts it (models/telemetry.py); it ends when the flight process does,
however that ends.

    python -m tools.flight_recorder <socket fd> <log file> [--live PORT]
"""

from __future__ import annotations

import argparse
import json
import os
import queue
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from models import config, lqr  # noqa: E402
from models.telemetry import COLUMNS, MAX_MESSAGE, READY, decode  # noqa: E402

FLUSH_PERIOD_S = 0.5
PRECISE = {"t": "%.4f", "dt": "%.5f", "imu_time": "%.4f"}  # the rest get five digits
ROW_FORMAT = ",".join(PRECISE.get(name, "%.5g") for name in COLUMNS) + "\n"


def git_commit() -> str:
    try:
        return subprocess.run(["git", "describe", "--always", "--dirty"], capture_output=True, text=True,
                              timeout=5, cwd=Path(__file__).parent).stdout.strip()
    except (OSError, subprocess.TimeoutExpired):
        return ""


def metadata() -> dict:
    constants = {name: value for name, value in vars(config).items() if name.isupper()}
    return {"started": time.strftime("%Y-%m-%d %H:%M:%S"), "commit": git_commit(),
            "config": constants, "gain": lqr.gain().tolist()}


class LogWriter:
    """CSV with one row per tick. Lines starting with # hold JSON: the metadata
    first, then events where they happened. numpy.loadtxt skips them."""

    def __init__(self, path: Path):
        path.parent.mkdir(parents=True, exist_ok=True)
        self._file = path.open("w", encoding="utf-8")
        self._file.write(f"# {json.dumps(metadata(), default=repr)}\n# {json.dumps(COLUMNS)}\n")
        self._next_flush = 0.0

    def write(self, item) -> None:
        self._file.write(f"# {json.dumps(item)}\n" if isinstance(item, dict) else ROW_FORMAT % item)
        if time.monotonic() >= self._next_flush:
            self._file.flush()
            self._next_flush = time.monotonic() + FLUSH_PERIOD_S

    def close(self) -> None:
        self._file.close()


def receive(sock: socket.socket, put) -> None:
    """Pass on every message until the flight process closes its end."""
    while message := sock.recv(MAX_MESSAGE):
        put(decode(message))


def start_live_view(port: int):
    """The feed of a running live view, or None if it cannot start."""
    from tools.live_view import LiveFeed, serve

    feed = LiveFeed()
    try:
        serve(feed, port)
    except OSError as e:
        print(f"No live view on port {port}: {e}", file=sys.stderr, flush=True)
        return None
    print(f"Live view: http://{socket.gethostname()}:{port}", flush=True)
    return feed


def write_log(path: Path, items: queue.SimpleQueue) -> None:
    """Write until a None arrives. After a disk error, keep emptying the queue."""
    writer = None
    try:
        writer = LogWriter(path)
        while (item := items.get()) is not None:
            writer.write(item)
        writer.close()
    except OSError as e:
        print(f"Flight log stopped: {e}", file=sys.stderr, flush=True)
        while items.get() is not None:
            pass


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Started by drone.py.")
    parser.add_argument("fd", type=int)
    parser.add_argument("log", type=Path)
    parser.add_argument("--live", type=int, metavar="PORT")
    args = parser.parse_args(argv)

    # Only the end of the stream stops this process, so a log is never cut short.
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, signal.SIG_IGN)
    os.nice(10)

    items: queue.SimpleQueue = queue.SimpleQueue()
    writer = threading.Thread(target=write_log, args=(args.log, items))
    writer.start()
    feed = start_live_view(args.live) if args.live is not None else None

    def put(item) -> None:
        items.put(item)
        if feed is not None:
            feed.add(item)

    try:
        with socket.socket(fileno=args.fd) as sock:
            sock.send(READY)
            receive(sock, put)
    finally:
        items.put(None)
        writer.join()
    return 0


if __name__ == "__main__":
    sys.exit(main())
