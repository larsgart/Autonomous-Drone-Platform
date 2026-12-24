"""
LQR sanity check, no hardware needed:
    python3 tools/check_lqr.py

Prints the model, gain matrix, closed-loop poles and the derived numbers a
pilot cares about, then the full bench checklist (models/config.py
hardware_checks()).
"""

import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from models import config, lqr  # noqa: E402


def main() -> int:
    np.set_printoptions(precision=3, suppress=True, linewidth=120)
    A, B = lqr.model()
    K = lqr.gain()
    a_up, a_roll, a_pitch, a_yaw = lqr.control_effectiveness()

    print("Control effectiveness per motor percent:")
    print(f"  climb accel {a_up:.3f} m/s^2, roll {a_roll:.2f}, pitch {a_pitch:.2f}, "
          f"yaw {a_yaw:.3f} rad/s^2")

    print("\nK (rows = controls, cols = states)")
    print(f"{'':>11}" + "".join(f"{s:>9}" for s in lqr.STATES))
    for name, row in zip(lqr.CONTROLS, K):
        print(f"{name:>11}" + "".join(f"{v:>9.3f}" for v in row))

    poles = np.linalg.eigvals(A - B @ K)
    print("\nClosed-loop poles:", np.sort_complex(poles))
    ok = bool(np.all(poles.real < 0))

    tilt_per_mps = K[lqr.ROLL, lqr.V_RIGHT] / K[lqr.ROLL, lqr.PHI]
    print(f"\nTilt per m/s of velocity error : {math.degrees(tilt_per_mps):.1f} deg "
          f"(clipped at {math.degrees(config.MAX_TILT):.0f} deg)")
    print(f"Collective per m/s climb error : {K[lqr.COLLECTIVE, lqr.V_UP]:.2f} %")
    print(f"Hover estimate                 : {config.HOVER_THROTTLE:.1f} % "
          f"+/- {config.HOVER_CORRECTION_LIMIT:.0f} % from the climb integrator")
    print(f"Integrator ramp at full climb stick on the ground: "
          f"{K[lqr.COLLECTIVE, lqr.Z_UP] * config.MAX_CLIMB_RATE:.1f} %/s")

    print("\nBench checklist, in order (props off throughout):")
    print(config.hardware_checklist())

    print("\nOK: closed loop stable" if ok else "\nFAIL: unstable closed loop")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
