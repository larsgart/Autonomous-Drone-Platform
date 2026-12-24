"""
Real flights for the viewer page: telemetry rows and flight logs turned into
the columns the page draws.

A real flight has no known true velocity or wind, so those columns are absent.
The page shows what the drone believes: position and speed from the camera,
attitude from the IMU, and prop speed guessed from the motor command.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

from models import config
from models.flight_controller import stick_positions
from models.telemetry import COLUMNS, PHASES, RC_CHANNELS
from tools.viewer_page import prop_rpm

PAGE_COLUMNS = ("t", "x", "y", "z", "qx", "qy", "qz", "qw",
                "tilt", "phi", "theta", "want_tilt", "want_phi", "want_theta",
                "est_fwd", "est_right", "est_up", "sp_fwd", "sp_right", "sp_up",
                "stick_roll", "stick_pitch", "stick_throttle", "stick_yaw", "arm_switch",
                "m0", "m1", "m2", "m3", "rpm0", "rpm1", "rpm2", "rpm3",
                "pose_age", "rc_age", "phase")
DESCRIPTION = ("What the drone believes. Position and speed come from the camera, "
               "prop speed is guessed from the motor output.")
NEVER = 1e6              # s, age of something not received yet
TICKS_PER_SAMPLE = 4     # the page gets 50 rows/s
REPLAY_MARGIN_S = 5.0    # kept before arming and after disarming


def quaternion(phi: float, theta: float, psi: float) -> tuple[float, float, float, float]:
    """(x, y, z, w) of Ry(psi) Rx(-theta) Rz(-phi), the inverse of estimator.attitude()."""
    sx, cx = math.sin(-theta / 2), math.cos(theta / 2)
    sy, cy = math.sin(psi / 2), math.cos(psi / 2)
    sz, cz = math.sin(-phi / 2), math.cos(phi / 2)
    return (cy * sx * cz + sy * cx * sz, sy * cx * cz - cy * sx * sz,
            cy * cx * sz - sy * sx * cz, cy * cx * cz + sy * sx * sz)


def total_tilt(phi: float, theta: float) -> float:
    return math.acos(max(-1.0, min(1.0, math.cos(phi) * math.cos(theta))))


def page_row(row) -> list:
    """One telemetry row in PAGE_COLUMNS order. Unknown values become 0."""
    raw = dict(zip(COLUMNS, row))
    r = {name: value if math.isfinite(value) else 0.0 for name, value in raw.items()}
    ages = [raw[name] if math.isfinite(raw[name]) else NEVER for name in ("pose_age", "rc_age")]
    motors = [r[f"m{i}"] for i in range(4)]
    channels = [r[f"ch{i}"] for i in range(RC_CHANNELS)]
    sticks = stick_positions(channels) if any(channels) else [0.0] * 5
    # The camera's heading, so that the nose agrees with the camera's path.
    values = [r["t"], r["x"], r["y"], r["z"], *quaternion(r["phi"], r["theta"], r["heading"]),
              *np.degrees([total_tilt(r["phi"], r["theta"]), r["phi"], r["theta"],
                           total_tilt(r["want_phi"], r["want_theta"]), r["want_phi"], r["want_theta"]]),
              -r["v_back"], r["v_right"], r["v_up"], r["sp_fwd"], r["sp_right"], r["sp_up"],
              *sticks, *motors, *prop_rpm(np.array(motors) * config.THRUST_PER_PERCENT), *ages]
    return [round(float(v), 4) for v in values] + [PHASES[int(r["phase"])]]


def load_log(path: Path) -> tuple[dict, np.ndarray, list[dict]]:
    """(metadata, one row per tick, events) of a flight log."""
    with path.open(encoding="utf-8") as file:
        comments = [json.loads(line[1:]) for line in file if line.startswith("#")]
        meta, columns, *events = comments
    if tuple(columns) != COLUMNS:
        raise ValueError(f"{path} has other columns than this version of models/telemetry.py")
    lines = path.read_text(encoding="utf-8").splitlines(keepends=True)
    if lines and not lines[-1].endswith("\n"):
        lines.pop()  # cut off by a power loss
    return meta, np.loadtxt(lines, delimiter=",", ndmin=2), events


def log_recording(path: Path) -> dict:
    """A flight log as a recording for the page, cut to the armed part if there is one."""
    meta, rows, events = load_log(path)
    if len(rows) == 0:
        raise ValueError(f"{path} has no rows")
    t, armed = rows[:, 0], rows[:, COLUMNS.index("phase")] > 0
    first, last = (t[armed][0], t[armed][-1]) if armed.any() else (t[0], t[-1])
    rows = rows[(t >= first - REPLAY_MARGIN_S) & (t <= last + REPLAY_MARGIN_S)]
    start = rows[0, 0]
    rows[:, 0] -= start
    duration = rows[-1, 0]
    events = [{**event, "t": round(event["t"] - start, 3)} for event in events]
    phases = rows[:, COLUMNS.index("phase")].astype(int)
    changes = [{"t": round(float(rows[i, 0]), 3), "label": PHASES[phases[i]].capitalize()}
               for i in np.flatnonzero(np.diff(phases)) + 1 if phases[i] != 0]  # disarming is an event with its reason
    return {"id": path.stem, "title": f"Flight of {meta['started']}", "description": DESCRIPTION,
            "maxTilt": math.degrees(config.MAX_TILT), "columns": PAGE_COLUMNS,
            "rows": [page_row(row) for row in rows[::TICKS_PER_SAMPLE]],
            "events": sorted((e for e in [*events, *changes] if 0 <= e["t"] <= duration), key=lambda e: e["t"])}
