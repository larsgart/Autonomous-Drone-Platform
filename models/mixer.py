"""
Control -> four motor speeds, with mixing signs derived from motor geometry.

For a motor at body (x, z) pushing along +Y, torque = (x, 0, z) x (0, f, 0)
= (-z f, 0, x f). Since phi = -(rotation about +Z) and theta = -(rotation
about +X), raising a motor adds -x f of phi torque and +z f of theta torque:
roll toward +phi raises left motors, pitch toward +theta raises rear motors.
A prop spinning counter-clockwise (from above) pushes the body clockwise, so
yaw toward +r (counter-clockwise) raises the clockwise props.
"""

import numpy as np

from . import config

ROLL_MIX = np.array([-np.sign(x) for x, _ in config.MOTOR_POSITIONS])
PITCH_MIX = np.array([np.sign(z) for _, z in config.MOTOR_POSITIONS])
YAW_MIX = -np.array(config.PROP_SPIN_CCW, dtype=float)


def _spread(v: np.ndarray) -> float:
    return float(v.max() - v.min())


def mix(collective: float, roll: float, pitch: float, yaw: float,
        lo: float = config.MOTOR_IDLE, hi: float = config.MOTOR_MAX) -> list[float]:
    """Motor speeds in logical order, all within [lo, hi].

    Priority when saturated: roll/pitch first, then yaw, then collective.
    Roll/pitch are scaled down only if they alone exceed the range; yaw is
    scaled down to fit what is left; collective is shifted to fit last.
    """
    span = hi - lo
    attitude = roll * ROLL_MIX + pitch * PITCH_MIX
    yaw_part = yaw * YAW_MIX
    if _spread(attitude) > span:
        attitude *= span / _spread(attitude)
        yaw_part *= 0.0
    elif _spread(attitude + yaw_part) > span:
        # spread is convex in the yaw scale, so this scale is feasible
        yaw_part *= (span - _spread(attitude)) / (_spread(attitude + yaw_part) - _spread(attitude))
    diff = attitude + yaw_part
    c = float(np.clip(collective, lo - diff.min(), hi - diff.max()))
    return np.clip(c + diff, lo, hi).tolist()
