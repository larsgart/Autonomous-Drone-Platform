"""
Try the live view without a drone: the simulated drone flies in real time and
reports through the same telemetry as drone.py.
    uv run python tools/live_demo.py     then open http://localhost:8000
Ctrl-C ends it. The flight log goes to Logs/ like that of a real flight.
"""

from __future__ import annotations

import argparse
import itertools
import logging
import sys
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from models.telemetry import start_recorder  # noqa: E402
from tests.harness import Flight  # noqa: E402

LEGS = (  # seconds, sticks
    (2.5, {"pitch": 0.8}), (2.5, {"pitch": -0.8}), (2.5, {"roll": 0.8}), (2.5, {"roll": -0.8}),
    (4.0, {"pitch": 0.5, "yaw": 0.7}), (2.0, {"throttle": 0.5}), (2.0, {"throttle": -0.5}), (3.0, {}),
)


class RealTimeFlight(Flight):
    """Runs in step with the wall clock."""

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self._offset = time.monotonic() - self.clock.t

    def run(self, seconds, **sticks):
        slice_s = 4 * self.period
        for _ in range(round(seconds / slice_s)):
            super().run(slice_s, **sticks)
            time.sleep(max(0.0, self.clock.t + self._offset - time.monotonic()))


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Simulated flight in the live view.")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--seconds", type=float, default=float("inf"), help="stop after this long")
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.WARNING)

    telemetry = start_recorder(ROOT / "Logs" / f"demo_{datetime.now():%Y-%m-%d_%H-%M-%S}.csv", args.port)
    flight = RealTimeFlight(telemetry=telemetry)
    end = flight.clock.t + args.seconds
    try:
        flight.run(1.0, throttle=-1.0, arm=False)
        flight.take_off(altitude=1.5)
        for seconds, sticks in itertools.cycle(LEGS):
            if flight.clock.t >= end:
                break
            flight.run(seconds, **sticks)
    except KeyboardInterrupt:
        pass
    finally:
        telemetry.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
