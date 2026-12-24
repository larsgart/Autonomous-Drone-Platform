"""
Fly the simulator through a set of scenarios and write a 3D replay page:
    uv run python tools/sim_viewer.py --open
    uv run python tools/sim_viewer.py --only wind flip

The real FlightController, LQR, mixer and estimator maths fly the simulated
drone of tests/sim.py. The page is one HTML file that works offline.

A good replay does not prove the wiring: the simulator takes motor geometry
and prop spin from models/config.py, the same place the controller does.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import sys
import webbrowser
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from models import config  # noqa: E402
from tools.sim_scenarios import COLUMNS, PROP_DIAMETER, SCENARIOS  # noqa: E402

PAGE = Path(__file__).with_name("sim_viewer_page")
SCRIPTS = (  # in load order
    "dom.js", "recording.js", "mesh.js", "drone_model.js", "mesh_renderer.js", "wind_field.js",
    "view3d.js", "arrow_legend.js", "charts.js", "instruments.js", "event_timeline.js",
    "side_panels.js", "player.js",
)
DEFAULT_OUTPUT = ROOT / "Logs" / "sim_replay.html"


def record(name: str) -> dict:
    scenario = SCENARIOS[name]
    rec = scenario.fly()
    return {"id": name, "title": scenario.title, "description": scenario.description,
            "maxTilt": rec.max_tilt, "columns": COLUMNS, "rows": rec.rows, "events": rec.events}


def render(recordings: list[dict]) -> str:
    """The page with its styles, scripts and data inlined: browsers refuse to
    load separate script modules from file:// pages."""
    data = {"recordings": recordings, "motorNames": config.MOTOR_NAMES,
            "motorPositions": config.MOTOR_POSITIONS, "spinCcw": config.PROP_SPIN_CCW,
            "propDiameter": PROP_DIAMETER}
    payload = json.dumps(data, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c")

    def read(name: str) -> str:
        return (PAGE / name).read_text(encoding="utf-8")

    parts = {
        "STYLE": read("style.css"),
        "SCRIPTS": "\n".join(f"<script>\n{read(name)}</script>" for name in SCRIPTS),
        "DATA": payload,
    }
    return re.sub(r"\{\{(\w+)\}\}", lambda match: parts[match[1]], read("page.html"))


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument("--only", nargs="+", choices=SCENARIOS, metavar="SCENARIO",
                        help="scenarios to fly: " + ", ".join(SCENARIOS))
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--open", action="store_true", help="open the page in the browser")
    args = parser.parse_args(argv)

    names = args.only or list(SCENARIOS)
    with ProcessPoolExecutor(max_workers=min(len(names), max(1, (os.cpu_count() or 2) // 2))) as pool:
        recordings = list(pool.map(record, names))
    for r in recordings:
        tilt = max(row[COLUMNS.index("tilt")] for row in r["rows"])
        print(f"{r['id']:<12} {r['rows'][-1][0]:5.1f} s  peak tilt {tilt:5.1f} deg  ends {r['rows'][-1][-1]}")

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(render(recordings), encoding="utf-8")
    print(f"\nWrote {args.output.resolve()}")
    if args.open:
        webbrowser.open(args.output.resolve().as_uri())
    return 0


if __name__ == "__main__":
    sys.exit(main())
