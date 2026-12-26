"""
Bench verification of the sensor conventions, ZED plugged in, props off:
    python3 tools/verify_zed.py

Streams the State the flight loop would see (same estimator code) next to
the arm switch and the stick setpoints, after printing this tool's steps of
the bench checklist (models/config.py hardware_checks()). Ctrl-C to exit.
"""

import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from models import config  # noqa: E402
from models.estimator import PoseTracker, StateEstimator  # noqa: E402
from models.flight_controller import sticks_to_setpoint  # noqa: E402
from models.rx import open_ibus  # noqa: E402
from models.zed import ZedCamera  # noqa: E402

COLUMNS = ("phi", "theta", "psi", "p", "q", "r", "a_up", "v_right", "v_up", "v_fwd",
           "sp_right", "sp_fwd", "sp_up", "sp_r", "arm", "rc_age")


def row(state, rc):
    v_right, v_up, v_back = state.v_heading
    vals = [math.degrees(state.phi), math.degrees(state.theta), math.degrees(state.psi),
            state.p, state.q, state.r, state.a_up, v_right, v_up, -v_back]
    if rc.channels is None:
        vals += [math.nan] * 5
    else:
        sp = sticks_to_setpoint(rc.channels)
        vals += [sp.v_right, sp.v_fwd, sp.v_up, sp.r, rc.channels[config.CH_ARM]]
    vals.append(rc.age(time.monotonic()))
    return "".join(f"{v:>+10.2f}" for v in vals)


def main() -> None:
    print("Angles in deg, rates in rad/s, acceleration in m/s^2, velocities in m/s (heading frame).\n")
    print(config.hardware_checklist(config.ZED_TOOL) + "\n")
    input("Press Enter to open the ZED and RC receiver...")

    camera = ZedCamera()
    tracker = PoseTracker(camera)
    tracker.start()
    rc = open_ibus()
    estimator = StateEstimator(camera, tracker)
    header = "".join(f"{c:>10}" for c in COLUMNS)
    try:
        for i in range(10**9):
            rc.update()
            state = estimator.read()
            if i % 20 == 0:
                print(f"\n{camera.describe()}\n{header}")
            print(row(state, rc) if state else "  (no state yet)")
            time.sleep(0.05)
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        tracker.stop()
        camera.close()
        rc.close()


if __name__ == "__main__":
    main()
