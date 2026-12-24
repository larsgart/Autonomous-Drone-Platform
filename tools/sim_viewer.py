"""
Fly the simulator through a set of scenarios and write a 3D replay page:
    uv run python tools/sim_viewer.py --open
    uv run python tools/sim_viewer.py --only wind flip
or turn the log of a real flight into the same page:
    uv run python tools/sim_viewer.py --log Logs/flight_<time>.csv --open

The real FlightController, LQR, mixer and estimator maths fly the simulated
drone of tests/sim.py. The page is one HTML file that works offline.

A good replay does not prove the wiring: the simulator takes motor geometry
and prop spin from models/config.py, the same place the controller does.
"""

from __future__ import annotations

import argparse
import os
import sys
import webbrowser
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from tools.flight_data import log_recording  # noqa: E402
from tools.sim_scenarios import COLUMNS, SCENARIOS  # noqa: E402
from tools.viewer_page import render  # noqa: E402

DEFAULT_OUTPUT = ROOT / "Logs" / "sim_replay.html"


def record(name: str) -> dict:
    scenario = SCENARIOS[name]
    rec = scenario.fly()
    return {"id": name, "title": scenario.title, "description": scenario.description,
            "maxTilt": rec.max_tilt, "columns": COLUMNS, "rows": rec.rows, "events": rec.events}


def simulate(names: list[str]) -> list[dict]:
    """Fly the scenarios in parallel and print a line about each."""
    with ProcessPoolExecutor(max_workers=min(len(names), max(1, (os.cpu_count() or 2) // 2))) as pool:
        recordings = list(pool.map(record, names))
    for r in recordings:
        tilt = max(row[COLUMNS.index("tilt")] for row in r["rows"])
        print(f"{r['id']:<12} {r['rows'][-1][0]:5.1f} s  peak tilt {tilt:5.1f} deg  ends {r['rows'][-1][-1]}")
    return recordings


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument("--only", nargs="+", choices=SCENARIOS, metavar="SCENARIO",
                        help="scenarios to fly: " + ", ".join(SCENARIOS))
    parser.add_argument("--log", type=Path, help="replay this flight log instead of simulating")
    parser.add_argument("--output", type=Path, help="default: Logs/sim_replay.html, or beside the flight log")
    parser.add_argument("--open", action="store_true", help="open the page in the browser")
    args = parser.parse_args(argv)

    recordings = [log_recording(args.log)] if args.log else simulate(args.only or list(SCENARIOS))
    output = args.output or (args.log.with_suffix(".html") if args.log else DEFAULT_OUTPUT)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(render(recordings, title="Flight log" if args.log else "Simulation"), encoding="utf-8")
    print(f"\nWrote {output.resolve()}")
    if args.open:
        webbrowser.open(output.resolve().as_uri())
    return 0


if __name__ == "__main__":
    sys.exit(main())
