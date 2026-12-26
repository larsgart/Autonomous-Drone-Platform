r"""
Single source of truth for frames, sign conventions and tunable constants.

Every other module imports from here; nothing restates these values.

FRAMES
------
World (ZED COORDINATE_SYSTEM.RIGHT_HANDED_Y_UP, fixed at tracking start):
    +X right, +Y up, +Z backward (the nose points along -Z at start).
Body (camera mounted level, lens facing the nose; axes as the ZED's):
    +X right, +Y up, +Z backward.
Heading frame: world rotated about +Y by the current heading psi, so its
    -Z axis is the nose direction projected onto the ground. Horizontal
    velocity is controlled in this frame, which makes the control law
    heading-independent.

ANGLES (radians, decomposition R = Ry(psi) . Rx(-theta) . Rz(-phi))
    psi   heading, 0 at tracking start, + = counter-clockwise seen from above
          (rotation about +Y), full range (-pi, pi]
    theta pitch,   + = nose down    (accelerates the drone forward, -Z)
    phi   roll,    + = right side down (accelerates the drone right, +X)
    p, q, r       rates of phi, theta, psi (body-rate approximation near hover)

MOTORS (logical order used everywhere, MotorOutput included; only
models/esc_bridge.py translates it to firmware channels via CHANNEL_TO_LOGICAL)
         front (-Z)
        3    ^    0          0 front-right   1 rear-right
         \___|___/           2 rear-left     3 front-left
         |       |
         |_______|
         /       \
        2         1
"""

from __future__ import annotations

import math
from typing import NamedTuple

import numpy as np

G = 9.81  # m/s^2

# --------------------------------------------------------------------------
# Hardware-dependent signs and mappings. Each needs a bench check: see
# hardware_checks(), the one ordered bench checklist.
# --------------------------------------------------------------------------

MOTOR_NAMES = ("front-right", "rear-right", "rear-left", "front-left")  # logical order

# ESC bridge wiring: firmware channel i (Motor i+1: PA8, PA11, PA10, PA2)
# drives logical motor CHANNEL_TO_LOGICAL[i]. Taken from the earlier SPI
# client; unconfirmed.
CHANNEL_TO_LOGICAL = (1, 0, 2, 3)

# Prop spin direction per motor as seen from ABOVE: +1 counter-clockwise,
# -1 clockwise. Not derivable from code; taken from the attitude PID flown on
# main (Models/flight_controller_model.py): it added (gyro_y - setpoint) to
# motors 0 and 2, which only damps yaw if those props spin counter-clockwise.
PROP_SPIN_CCW = (+1, -1, +1, -1)

# ZED IMU angular velocity: True if reported in deg/s (ZED SDK docs), False
# if rad/s.
GYRO_IN_DEG_PER_S = True

# Maps the IMU angular-velocity and linear-acceleration vectors to body axes
# (X right, Y up, Z back). Identity assumes the SDK reports them in the
# RIGHT_HANDED_Y_UP system chosen at init, like the orientation quaternion.
GYRO_TO_BODY = np.eye(3)

# ZED camera. Names are from pyzed; both exist in every SDK from 3.8 to 5.6.
# The SDK defaults differ: the depth mode is NEURAL from 5.0 on, which is
# heavier. Depth only serves the pose tracking (GEN_1 tracking needs some).
ZED_RESOLUTION = "HD720"
ZED_FPS = 60                    # HD720 runs at 15, 30 or 60; others are rounded silently
ZED_DEPTH_MODE = "PERFORMANCE"

# Stick directions on the transmitter: +1 means the channel value rises when
# the stick moves the named way.
STICK_SIGN_ROLL = +1      # CH1 high = stick right
STICK_SIGN_PITCH = +1     # CH2 high = stick forward (away from pilot)
STICK_SIGN_THROTTLE = +1  # CH3 high = stick up
STICK_SIGN_YAW = +1       # CH4 high = stick right (yaw right = clockwise from above)

# --------------------------------------------------------------------------
# Airframe (placeholders: measure before flight)
# --------------------------------------------------------------------------

# True once mass, inertia, arm length, hover throttle and thrust slope below are
# measured on the real drone. Until then drone.py does not fly: see README.md.
AIRFRAME_MEASURED = False

MASS = 0.5          # kg, weigh the airframe
I_ROLL = 0.005      # kg m^2 about body Z (roll axis)
I_PITCH = 0.005     # kg m^2 about body X (pitch axis)
I_YAW = 0.009       # kg m^2 about body Y (yaw axis)
ARM_LENGTH = 0.15   # m, hub centre to motor axis; X frame at 45 degrees

_A = ARM_LENGTH / math.sqrt(2)
# Motor positions in body frame (x right, z backward), logical order.
MOTOR_POSITIONS = (
    (+_A, -_A),  # 0 front-right
    (+_A, +_A),  # 1 rear-right
    (-_A, +_A),  # 2 rear-left
    (-_A, -_A),  # 3 front-left
)

# Motor command that holds hover (percent). The flown PID hovered with the
# throttle stick mapped to 0..50 %; 25 % is the guess at centre stick. The
# vertical integrator corrects for a wrong value.
HOVER_THROTTLE = 25.0
# Thrust per motor per percent of command, consistent with HOVER_THROTTLE.
THRUST_PER_PERCENT = MASS * G / (4 * HOVER_THROTTLE)  # N / %
# Prop drag torque / thrust ratio (typical 0.01..0.02 m for small props).
YAW_TORQUE_PER_THRUST = 0.016  # m

# --------------------------------------------------------------------------
# Motor output limits (percent, MotorOutput.output_speeds units)
# --------------------------------------------------------------------------

# 0 % = 1000 us ESC pulse, 100 % = firmware full scale (~2000 us); the
# conversion to firmware units lives in models/esc_bridge.py.
MOTOR_MAX = 100.0
MOTOR_IDLE = 5.0    # spin while armed on the ground, and floor in flight

# --------------------------------------------------------------------------
# Flight envelope
# --------------------------------------------------------------------------

MAX_HORIZONTAL_SPEED = 2.0          # m/s at full roll/pitch stick
MAX_CLIMB_RATE = 1.0                # m/s at full throttle stick
MAX_YAW_RATE = math.radians(30)     # rad/s at full yaw stick
MAX_TILT = math.radians(20)         # bound on commanded roll/pitch
HOVER_CORRECTION_LIMIT = 30.0       # % the vertical integrator may add/remove
# Tilt trim: integral action on horizontal velocity. The time constant is how
# long an error takes to add as much trim as the tilt it commands directly.
TILT_TRIM_TIME_S = 2.0
MAX_TILT_TRIM = math.radians(10)    # per axis; the rest of MAX_TILT stays free for the sticks
TRIM_MIN_CLIMB = 0.1                # m climbed since takeoff before the trim integrates
MAX_ARMING_TILT = math.radians(10)  # total tilt above which arming is refused
# Disarm once total tilt exceeds TILT_CUTOFF for this many new IMU samples in
# a row (5 is 25 ms if every tick has one). Few: the props stop soon after a
# crash. Many: a drone knocked over in the air has time to right itself, which
# in the simulator takes up to about 0.2 s.
TILT_CUTOFF = math.radians(65)
TILT_CUTOFF_SAMPLES = 5

# Descent after the camera pose is lost in flight (models/vision_loss.py).
# The IMU's acceleration, integrated since the last pose, controls the sink
# rate. Without a usable acceleration the thrust is open loop, and the drone
# keeps speeding up on the way down. All chosen in the simulator.
DESCENT_SINK_RATE = 1.0             # m/s, aimed for right after the loss...
DESCENT_SINK_GROWTH = 0.2           # m/s^2, ...growing, or an integral that drifts could stop the descent
DESCENT_SINK_GAIN = 2.0             # 1/s
DESCENT_MAX_CUT = 0.12              # fraction of the hover command the sink control may take away...
DESCENT_MAX_BRAKE = 0.15            # ...or add
DESCENT_SINK_SLACK = 0.7            # m/s, how much slower than aimed for the thrust alone may suggest it sinks
ACCEL_BIAS_TIME_S = 2.0             # how fast the accelerometer bias is learned from the camera in flight
ACCEL_MAX_BIAS = 1.0                # m/s^2; learning more than this means a wrong convention or a broken sensor
ACCEL_MAX = 50.0                    # m/s^2 up or down; more is a glitch or an impact, not flight
# Open loop, the cut must exceed the error of the hover estimate (up to 7 % in
# the simulator), or the drone climbs instead.
DESCENT_THRUST_CUT = 0.08           # fraction of the hover command taken away
DESCENT_MAX_TILT = math.radians(10)  # at full roll/pitch stick, on top of the tilt trim
DESCENT_MIN_HEIGHT = 0.5            # m above takeoff; lower than this, disarm at once
DESCENT_TIME_MARGIN = 1.5           # motors stop after this many times the predicted time to the takeoff level...
DESCENT_MAX_S = 16.0                # ...but never later than this
HOVER_OBSERVER_TIME_S = 0.5         # how fast the hover thrust estimate follows in flight
HOVER_OBSERVER_START_S = 0.15       # and just after takeoff, when HOVER_THROTTLE may be far off

# Landing by itself after RC is lost in flight, with the camera still working.
LANDING_SINK_RATE = 0.5             # m/s
# It is down once both hold for LANDED_S: hardly any climb rate, and a thrust
# that could not hold the drone up. In the air such a thrust means falling.
LANDED_CLIMB_RATE = 0.2             # m/s, up or down
LANDED_THRUST = 0.5                 # fraction of the hover thrust
LANDED_S = 0.3
# If touchdown goes unnoticed the motors stop after this many times the time to
# the takeoff level, plus a fixed time for ground that is lower.
LANDING_TIME_MARGIN = 2.0
LANDING_EXTRA_S = 10.0

# --------------------------------------------------------------------------
# Timing
# --------------------------------------------------------------------------

CONTROL_RATE_HZ = 200.0             # fixed-rate inner loop (IMU-driven)
# models/realtime.py. The priority is below the kernel's own real-time threads
# (50), which handle the camera, UART and SPI.
REALTIME_PRIORITY = 20
LOOP_MIN_PAUSE_S = 0.0002           # sleep at least this long every tick, or a late loop starves everything else
GIL_SWITCH_INTERVAL_S = 0.0005      # how long another Python thread may hold up the loop (Python's default: 5 ms)
GC_PENDING_DISARMED = 2_000         # objects since the last garbage collection that start one while disarmed...
GC_PENDING_ARMED = 200_000          # ...and while armed, to bound the memory; normal flight takes hours to get there
OVERRUN_LOG_PERIOD_S = 1.0
# Stale inputs within the timeouts below reuse the last good value (a motor
# command still goes out every armed tick); past them the loop disarms.
RC_TIMEOUT_S = 0.5                  # no valid iBUS frame for this long -> land; disarm on the ground
POSE_TIMEOUT_S = 0.25               # no camera pose for this long -> blind descent; disarm on the ground
POSE_HOLD_S = 0.05                  # ...and for this long: hold hover thrust, no climb control on an old velocity
POSE_RETRY_S = 0.01                 # pose thread pause after a failed or invalid grab
IMU_TIMEOUT_S = 0.05                # no valid IMU reading for this long -> disarm
VELOCITY_FILTER_CUTOFF_HZ = 8.0     # low-pass on camera finite-difference velocity
# A camera step faster than this is a tracking jump, not motion, and is
# rejected. Sticks ask for about 3 m/s at most and recovering from a flip
# reaches about 5; the wildest simulated flight reaches 8.3. At 60 Hz it
# catches jumps above 0.17 m.
MAX_POSE_SPEED = 10.0               # m/s
ACTUATOR_PERIOD_S = 0.020           # ESC PWM update (50 Hz firmware); sim holds commands this long
ESC_ARM_SETTLE_S = 3.0              # zero throttle after arm() before ESCs respond
# SPI errors shorter than this are ridden out in flight; longer ones end the
# program. Must stay below the bridge's command watchdog, which cuts the motors.
BRIDGE_ERROR_TIMEOUT_S = 0.1
BRIDGE_STATUS_PERIOD_S = 0.1        # while armed, read back the bridge's arm status this often

# --------------------------------------------------------------------------
# RC (FlySky iBUS, channel values in microseconds)
# --------------------------------------------------------------------------

RC_PORT = "/dev/ttyTHS1"
RC_BAUD = 115200
CH_ROLL, CH_PITCH, CH_THROTTLE, CH_YAW, CH_ARM = 0, 1, 2, 3, 4  # CH1..CH5
RC_MIN_US, RC_CENTER_US, RC_MAX_US = 1000, 1500, 2000
STICK_DEADBAND_US = 8               # around centre, on every stick
ARM_SWITCH_ON_US = 1700             # arm switch reads above this when on
THROTTLE_LOW_US = 1100              # arming only below this
THROTTLE_TAKEOFF_US = RC_CENTER_US + 50  # leave ground idle above this


class HardwareCheck(NamedTuple):
    constant: str
    value: object
    tool: str        # tool that performs or assists the check
    procedure: str


MOTOR_TOOL = "tools/motor_spin_check.py"
ZED_TOOL = "tools/verify_zed.py"


def hardware_checks() -> list[HardwareCheck]:
    """The bench checklist, in the order to run it, for every
    hardware-dependent constant (here and in the ESC bridge protocol).

    Tools print this list so it cannot drift from the code.
    """
    from . import esc_bridge  # imports this module; no hardware is touched

    spin = ", ".join(f"{name} {'CCW' if s > 0 else 'CW'}"
                     for name, s in zip(MOTOR_NAMES, PROP_SPIN_CCW))
    rate_unit = "deg/s" if GYRO_IN_DEG_PER_S else "rad/s"
    newest = max(esc_bridge.SUPPORTED_FIRMWARE_VERSIONS)
    return [
        HardwareCheck(
            "ESC bridge firmware version", "%d.%d" % newest, MOTOR_TOOL,
            f"The tool prints the version it reads; the client refuses any version not in "
            f"{sorted(esc_bridge.SUPPORTED_FIRMWARE_VERSIONS)}. Expect {newest[0]}.{newest[1]}: "
            f"flash the current firmware first."),
        HardwareCheck(
            "ESC pulse endpoints (esc_bridge.MOTOR_SPEED_MAX)", esc_bridge.MOTOR_SPEED_MAX,
            "oscilloscope / logic analyser",
            f"Probe PA8, PA11, PA10, PA2. Disarmed: no pulses. Armed at 0 %, "
            f"where all speeds are equal: 50 Hz, 1000 us on all four. "
            f"A motor at P % (the tool's --percent): ~1000 + 10 * P us (firmware: 1000 us + "
            f"speed / 2, speed 0..{esc_bridge.MOTOR_SPEED_MAX}). The ESCs' throttle endpoints "
            f"must be calibrated to 1000..2000 us."),
        HardwareCheck(
            "CHANNEL_TO_LOGICAL", CHANNEL_TO_LOGICAL, MOTOR_TOOL,
            "PROPS OFF. The tool spins one logical motor at a time; answer which one turned. "
            "It prints the value CHANNEL_TO_LOGICAL must have."),
        HardwareCheck(
            "PROP_SPIN_CCW", PROP_SPIN_CCW, MOTOR_TOOL,
            f"Same run: note each motor's direction seen from above; expected {spin}. "
            f"Diagonal pairs must match. All four mirrored: flip PROP_SPIN_CCW (and check the "
            f"props suit their motor). A single motor wrong: reverse it (swap two of its ESC "
            f"wires)."),
        HardwareCheck(
            "ESC bridge command watchdog", f"{esc_bridge.MOTOR_CMD_TIMEOUT_S * 1e3:.0f} ms",
            MOTOR_TOOL,
            "Last step of the same run: the tool stops sending commands while armed and checks "
            "that the bridge disarms and zeroes the motors by itself."),
        HardwareCheck(
            "ZED_RESOLUTION / ZED_FPS / ZED_DEPTH_MODE",
            (ZED_RESOLUTION, ZED_FPS, ZED_DEPTH_MODE), ZED_TOOL,
            f"The tool prints the SDK version and the measured frame rate: expect about "
            f"{ZED_FPS} fps, steady. The names were checked against pyzed 3.8 to 5.6 only. "
            f"Lower: the camera is not on USB 3, does not support the mode, or the Jetson "
            f"cannot keep up."),
        HardwareCheck(
            "MAX_POSE_SPEED", MAX_POSE_SPEED, ZED_TOOL,
            "Carry the drone around quickly, then hold it still over textured and plain "
            "floors: no 'Camera pose rejected' warnings."),
        HardwareCheck(
            "GYRO_IN_DEG_PER_S", GYRO_IN_DEG_PER_S, ZED_TOOL,
            f"Raw gyro is treated as {rate_unit}. Turn the drone ~90 deg in ~1 s by hand: "
            "r must peak near 1.5 rad/s. A peak near 90 or near 0.03 means this "
            "constant is wrong."),
        HardwareCheck(
            "GYRO_TO_BODY", GYRO_TO_BODY.tolist(), ZED_TOOL,
            "Tilt right side down: p > 0 while moving. Tilt nose down: q > 0. "
            "Turn left (counter-clockwise from above): r > 0. Each rate must also "
            "match the sign of the change in phi / theta / psi."),
        HardwareCheck(
            "attitude (quaternion)", "RIGHT_HANDED_Y_UP", ZED_TOOL,
            "Level and still: phi, theta within 2 deg of 0. Right side down: phi > 0. "
            "Nose down: theta > 0. Turn left: psi increases and wraps from +180 "
            "to -180 deg; phi/theta stay near 0 at every heading."),
        HardwareCheck(
            "IMU acceleration (sign, gravity, axes)", f"up at rest = +{G}", ZED_TOOL,
            "a_up must stay within 0.3 of 0 when still: level, and also tilted 30 deg to each side, "
            "nose up and nose down. About -9.8 or -19.6: gravity or the sign is wrong. Lift the drone "
            "briskly from rest: a_up first goes up, then down as it stops. Otherwise the blind "
            "descent is wrong: do not fly."),
        HardwareCheck(
            "velocity frame", "heading frame", ZED_TOOL,
            "Carry the drone toward its nose: v_fwd > 0. Toward its right: v_right > 0. "
            "Repeat after turning it 90 and 180 deg: same signs."),
        HardwareCheck(
            "STICK_SIGN_ROLL / _PITCH / _THROTTLE / _YAW",
            (STICK_SIGN_ROLL, STICK_SIGN_PITCH, STICK_SIGN_THROTTLE, STICK_SIGN_YAW), ZED_TOOL,
            "Stick right: sp_right > 0. Stick forward: sp_fwd > 0. Throttle up: "
            "sp_up > 0. Yaw stick right: sp_r < 0 (clockwise from above; confirm this "
            "is the yaw direction the pilot expects)."),
        HardwareCheck(
            "CH_ARM / ARM_SWITCH_ON_US", (CH_ARM + 1, ARM_SWITCH_ON_US), ZED_TOOL,
            f"Arm switch on: CH{CH_ARM + 1} > {ARM_SWITCH_ON_US} us; off: well below."),
        HardwareCheck(
            "RC link loss (receiver failsafe)", f"RC_TIMEOUT_S = {RC_TIMEOUT_S}", ZED_TOOL,
            f"Arm switch on, then turn the transmitter off and watch rc_age and CH{CH_ARM + 1}. "
            f"(a) rc_age grows past {RC_TIMEOUT_S} s: the drone lands by itself. Best: set the "
            f"receiver to send nothing without a link, if it can. "
            f"(b) Frames go on and CH{CH_ARM + 1} drops below {ARM_SWITCH_ON_US} us: this looks like the "
            f"pilot switching off, so the drone DROPS. Second best. "
            f"(c) Frames go on and CH{CH_ARM + 1} stays on: the drone flies on with those sticks. DO NOT "
            f"FLY: set the failsafe of CH{CH_ARM + 1} to switch-off, which makes it (b). "
            f"Write down which it is."),
        HardwareCheck(
            "hardware watchdog of the ESC bridge", "125 ms", "drone.py --props-off",
            "PROPS OFF, battery connected. Arm and let the motors idle for 10 minutes. They must "
            "never stop, and the log must not say 'motor bridge reports disarmed'. Raise the "
            "throttle for a moment: the motors must stay at idle."),
        HardwareCheck(
            "LANDING_SINK_RATE and the landing without RC", LANDING_SINK_RATE, "drone.py --dry-run",
            f"PROPS OFF, no motor output; needs result (a) above. Arm, throttle above centre, "
            f"lift the drone about 1 m by hand and lower it slowly while the transmitter is turned off: the "
            f"log must say 'RC lost: landing by itself', and 'Disarmed: landed without RC' some "
            f"seconds after it stands still. Turn the transmitter on with the switch still on: it must "
            f"stay disarmed until the switch goes off and on. This checks the logic only."),
        HardwareCheck(
            "DESCENT_SINK_RATE and the blind descent", DESCENT_SINK_RATE, "drone.py --dry-run",
            f"PROPS OFF, no motor output. Arm, throttle above centre, lift the drone more than "
            f"{DESCENT_MIN_HEIGHT} m by hand, hold it still and cover both lenses: the log must say 'Camera pose "
            f"lost: descending blind', without 'No usable acceleration' before it. Uncover them: "
            f"it must keep descending. Switch off: it must disarm. This checks the logic only. The "
            f"sink rate can only be judged in tethered flight, after the airframe is measured."),
        HardwareCheck(
            "AIRFRAME_MEASURED", AIRFRAME_MEASURED, "scales, bench",
            "Measure mass, inertia, arm length, hover throttle and thrust slope, enter them, rerun "
            "tools/check_lqr.py and the tests, then set this to True. drone.py refuses to fly before."),
    ]


def hardware_checklist(tool: str | None = None) -> str:
    """hardware_checks() as numbered text; with `tool`, only that tool's steps
    (numbers stay those of the full list)."""
    lines = []
    for number, check in enumerate(hardware_checks(), 1):
        if tool is None or check.tool == tool:
            lines.append(f"{number:>2}. {check.constant} = {check.value}   [{check.tool}]\n"
                         f"    {check.procedure}")
    return "\n".join(lines)
