"""
Live view of the running drone: the viewer page over HTTP, fed by server-sent
events. View only: the server accepts nothing but the two GETs below.
"""

from __future__ import annotations

import json
import math
import socket
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from models import config
from models.telemetry import COLUMNS, PHASES
from tools.flight_data import DESCRIPTION, PAGE_COLUMNS, TICKS_PER_SAMPLE, page_row
from tools.viewer_page import render

HISTORY_S = 30.0
SEND_PERIOD_S = 0.04
CLIENT_TIMEOUT_S = 5.0
SEND_BUFFER = 16 * 1024  # bytes; small, so a slow network cannot queue seconds of old data
PHASE = COLUMNS.index("phase")


class LiveFeed:
    """The last HISTORY_S of page rows, and the events, for any number of viewers."""

    def __init__(self):
        self._rows: deque = deque(maxlen=round(HISTORY_S * config.CONTROL_RATE_HZ / TICKS_PER_SAMPLE))
        self._events: deque = deque(maxlen=50)
        self._row_count = self._event_count = self._ticks = 0
        self._phase = 0
        self._lock = threading.Lock()

    def add(self, item) -> None:
        if isinstance(item, dict):
            self._add_event(item)
            return
        phase = int(item[PHASE])
        if phase != self._phase and phase != 0:  # disarming is an event with its reason
            self._add_event({"t": round(item[0], 3), "label": PHASES[phase].capitalize()})
        self._phase = phase
        self._ticks += 1
        if self._ticks % TICKS_PER_SAMPLE == 0:
            row = page_row(item)
            with self._lock:
                self._rows.append(row)
                self._row_count += 1

    def _add_event(self, event: dict) -> None:
        with self._lock:
            self._events.append(event)
            self._event_count += 1

    def since(self, seen: tuple[int, int]) -> tuple[list, list, tuple[int, int]]:
        """What a viewer that has `seen` this many rows and events still misses."""
        with self._lock:
            rows = _newest(self._rows, self._row_count - seen[0])
            events = _newest(self._events, self._event_count - seen[1])
            return rows, events, (self._row_count, self._event_count)


def _newest(items: deque, count: int) -> list:
    return list(items)[-count:] if count > 0 else []


def live_page() -> str:
    return render([], live={
        "id": "live", "title": "Live", "description": DESCRIPTION, "columns": PAGE_COLUMNS,
        "maxTilt": math.degrees(config.MAX_TILT), "historySeconds": HISTORY_S,
        "poseTimeout": config.POSE_TIMEOUT_S, "rcTimeout": config.RC_TIMEOUT_S})


def _handler(feed: LiveFeed):
    page = live_page().encode()

    class Handler(BaseHTTPRequestHandler):
        timeout = CLIENT_TIMEOUT_S

        def do_GET(self):
            if self.path == "/":
                self._start("text/html; charset=utf-8", [("Content-Length", str(len(page)))])
                self.wfile.write(page)
            elif self.path == "/stream":
                self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, SEND_BUFFER)
                self._start("text/event-stream", [])
                try:
                    self._stream()
                except OSError:
                    pass  # the viewer left
            else:
                self.send_error(404)

        def _start(self, content_type, headers):
            self.send_response(200)
            for name, value in [("Content-Type", content_type), ("Cache-Control", "no-store"), *headers]:
                self.send_header(name, value)
            self.end_headers()

        def _stream(self):
            seen, first = (0, 0), True
            while True:
                rows, events, seen = feed.since(seen)
                message = {"reset": first, "rows": rows, "events": events}
                self.wfile.write(f"data: {json.dumps(message, separators=(',', ':'))}\n\n".encode())
                first = False
                time.sleep(SEND_PERIOD_S)

        def log_message(self, *args):
            pass

    return Handler


def serve(feed: LiveFeed, port: int) -> ThreadingHTTPServer:
    """Serve in the background. Raises OSError if the port is taken."""
    server = ThreadingHTTPServer(("", port), _handler(feed))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, name="live", daemon=True).start()
    return server
