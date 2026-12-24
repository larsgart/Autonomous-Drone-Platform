"""
The viewer page of tools/sim_viewer_page/ as one HTML document, for simulated
flights, flight logs and the live view alike.
"""

from __future__ import annotations

import json
import re
from pathlib import Path

import numpy as np

from models import config

# Prop speed is not measured: it follows from thrust = Ct * rho * n^2 * D^4.
# Neither number is measured either. 6 inch props are what fits the frame render.
PROP_DIAMETER = 0.15       # m
THRUST_COEFFICIENT = 0.11  # Ct, typical for small props
AIR_DENSITY = 1.225        # kg/m^3

PAGE = Path(__file__).with_name("sim_viewer_page")
SCRIPTS = (  # in load order
    "dom.js", "recording.js", "live.js", "mesh.js", "drone_model.js", "mesh_renderer.js",
    "wind_field.js", "view3d.js", "arrow_legend.js", "charts.js", "instruments.js", "event_timeline.js",
    "side_panels.js", "player.js",
)


def prop_rpm(thrust):
    """Prop speed that produces `thrust` (N)."""
    return 60 * np.sqrt(np.maximum(thrust, 0.0) / (THRUST_COEFFICIENT * AIR_DENSITY * PROP_DIAMETER ** 4))


def render(recordings: list[dict], live: dict | None = None, title: str = "Simulation") -> str:
    """The page with its styles, scripts and data inlined: browsers refuse to
    load separate script modules from file:// pages. With `live`, the page follows
    the stream of tools/live_view.py instead of showing recordings."""
    data = {"recordings": recordings, "live": live, "motorNames": config.MOTOR_NAMES,
            "motorPositions": config.MOTOR_POSITIONS, "spinCcw": config.PROP_SPIN_CCW,
            "propDiameter": PROP_DIAMETER}
    payload = json.dumps(data, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c")

    def read(name: str) -> str:
        return (PAGE / name).read_text(encoding="utf-8")

    parts = {
        "TITLE": title,
        "STYLE": read("style.css"),
        "SCRIPTS": "\n".join(f"<script>\n{read(name)}</script>" for name in SCRIPTS),
        "DATA": payload,
    }
    return re.sub(r"\{\{(\w+)\}\}", lambda match: parts[match[1]], read("page.html"))
