# Autonomous Drone Platform

Quadcopter flight controller in Python. A Jetson runs a 200 Hz velocity LQR
on ZED camera state estimates and sends motor commands over SPI to a Seeed
XIAO, which drives the ESCs.

![Simulated drone recovering from a triple roll, pulling out of a dive and rolling in a storm](docs/showcase_flight_2.webp)

*The real flight controller flying a simulated drone, with the pilot's limits raised. [Run it yourself](#simulation-replay).*

Nothing here has been flashed or flown. It is tested in simulation and
against a fake of the firmware only. See [To Do](#to-do).

## Hardware and wiring

| Part | Connection |
|---|---|
| NVIDIA Jetson | Runs `drone.py`. |
| ZED stereo camera with IMU | Connected to the Jetson. Mounted level, lens facing the nose. |
| FlySky receiver, iBUS output | Jetson UART at `RC_PORT` (`/dev/ttyTHS1`). Transmitter needs a switch on CH5. |
| Seeed XIAO SAMD21 ESC bridge | SPI slave on Jetson `/dev/spidev0.0`. XIAO pins: MISO PA04, SCK PA05, CS PA06, MOSI PA07. Firmware: `Seeed_XIAO/Jetson_ESC_Bridge/` (1.4). |
| Four ESCs, X frame | 50 Hz PWM from XIAO PA8, PA11, PA10, PA2 (firmware motors 1-4). Endpoints calibrated to 1000-2000 us. |

Which firmware channel drives which motor is `CHANNEL_TO_LOGICAL` in
`models/config.py`; the bench check below confirms it.

## Architecture

```
FlySky iBUS --UART--> rx.py ----------+
                                      v
ZED --> zed.py --> estimator.py --> flight_controller.py --> lqr.py --> mixer.py
                                      |                                   |
                                      +-- arming, failsafes   esc_bridge.py --SPI--> XIAO --PWM--> ESCs
```

| Module | Role |
|---|---|
| `drone.py` | Entry point. Opens hardware, runs the loop, disarms on every exit path. |
| `models/config.py` | Frames, signs, wiring, airframe constants, limits, timing, RC mapping, bench checklist. |
| `models/estimator.py` | Attitude and rates from the IMU; heading-frame velocity from camera poses. |
| `models/flight_controller.py` | Fixed-rate loop: arming phases, failsafes, controller, mixer, motor output. |
| `models/lqr.py` | Velocity LQR with a climb-rate integrator and a tilt trim against steady drift. |
| `models/vision_loss.py` | Blind descent after the camera is lost, with the sink rate controlled from the IMU. |
| `models/realtime.py` | Keeps garbage collection, other threads and other programs from delaying the loop. |
| `models/mixer.py` | Controls to four motor percents. |
| `models/rx.py` | Non-blocking iBUS reader. |
| `models/esc_bridge.py` | SPI client for the XIAO firmware. |
| `models/zed.py` | pyzed adapter. |
| `models/telemetry.py` | Reports every tick to `tools/flight_recorder.py`, the process that writes the log and serves the live view. |
| `tools/` | `check_lqr.py`, `motor_spin_check.py`, `verify_zed.py`, `sim_viewer.py`, `live_demo.py`, `gen_crc_table.py`. |

Internals, conventions and known hazards: [CONTEXT.md](CONTEXT.md).

## Install

Development machine (no hardware needed). Requires [uv](https://docs.astral.sh/uv/):

```
uv sync
```

Jetson:

1. Free the iBUS UART from the serial console:
   `sudo systemctl disable --now nvgetty.service`. If the kernel console is
   on the same UART, remove its `console=` entry from the `APPEND` line in
   `/boot/extlinux/extlinux.conf`.
2. Enable SPI in the pinmux (`sudo /opt/nvidia/jetson-io/jetson-io.py`), put
   `spidev` in `/etc/modules-load.d/spidev.conf`, reboot, check
   `/dev/spidev0.0` exists.
3. Install the ZED SDK. It provides `pyzed`; it is not on PyPI.
4. Create the environment with system site packages so `pyzed` is visible:
   ```
   uv venv --system-site-packages
   uv sync --extra jetson
   ```
   The user needs access to the UART and `/dev/spidev0.0`.
5. Permit real-time priority, so that other programs cannot delay the control
   loop: put `<user> - rtprio 20` in `/etc/security/limits.d/drone.conf`, log in
   again, check that `ulimit -r` prints 20. Do not run `drone.py` as root for
   it. Without the permission the loop still runs and warns at start-up. If it
   warns although `ulimit -r` is right, the kernel restricts real-time groups
   (`CONFIG_RT_GROUP_SCHED`); not checked on the Jetson.

## Tests

```
uv run pytest
```

Tests run on all CPU cores; add `-n 0` to run them one by one, for example to
use a debugger.

Covers the simulator, safety and shutdown, iBUS, bridge client, and the
firmware contract. The contract test compiles parts of the firmware with the
host C compiler and is skipped if there is none: check the skip count.

## Simulation replay

Flies the real controller against the simulated drone in `tests/sim.py` and
writes a 3D replay to `Logs/sim_replay.html`. No hardware needed.

```
uv run python tools/sim_viewer.py --open              # all scenarios
uv run python tools/sim_viewer.py --only wind flip    # just these
```

`--log Logs/flight_<time>.csv` replays the log of a real flight instead.

Scenarios live in `tools/sim_scenarios.py`. The simulator has no sensor noise,
uses placeholder airframe constants and shares its motor layout with the
controller, so it cannot reveal wrong wiring: only the bench procedure can.

## Firmware

```
uvx --from platformio pio run -d Seeed_XIAO/Jetson_ESC_Bridge             # build
uvx --from platformio pio run -d Seeed_XIAO/Jetson_ESC_Bridge -t upload   # flash over USB
```

## Bench procedure

Props off throughout. Each step's procedure is printed by the tools from
`hardware_checks()` in `models/config.py`.

1. `uv run python tools/check_lqr.py`: gains, closed-loop poles, the full checklist.
2. Flash the firmware.
3. `uv run python tools/motor_spin_check.py` (battery connected): firmware
   version, wiring map, prop spin directions, command watchdog. Options:
   `--percent`, `--seconds`. Probe the ESC pulses with a scope during this run.
4. `uv run python tools/verify_zed.py`: ZED frame rate, gyro units and axes, acceleration
   sign, attitude and velocity signs, stick directions, arm switch, receiver failsafe.
5. `uv run python drone.py --props-off` (battery connected): arm and let the
   motors idle for 10 minutes. They must never stop: this shows that the
   hardware watchdog does not reset the XIAO in normal use. The motors never go
   above idle in this mode, whatever the throttle.
6. `uv run python drone.py --dry-run`: full loop with ZED and RC, arming and
   failsafes, no motor output. Add `--live` and carry the drone around by hand:
   the drone on screen must move, turn and tilt the same way. Cover the lenses
   to check the blind descent, and turn the transmitter off to check the landing
   (see the checklist).
7. Measure mass, inertia, arm length, hover throttle and thrust slope; update
   `models/config.py`; rerun step 1 and the tests. Then set
   `AIRFRAME_MEASURED = True`: `drone.py` refuses to fly before that.

First hovers tethered: see [To Do](#to-do).

## Flying

```
uv run python drone.py
```

Refused while `AIRFRAME_MEASURED` in `models/config.py` is `False` (bench step 7).

- Arm: throttle low, then flip the CH5 switch from off to on. Arming is
  refused without a state estimate or when tilted more than
  `MAX_ARMING_TILT`. Motors stay at zero while the ESCs
  initialise (`ESC_ARM_SETTLE_S`), then spin at idle.
- Throttle above centre takes off. In flight the sticks command velocity in
  the heading frame; centred sticks hold velocity, not position.
  - CH1 roll: right/left speed. CH2 pitch: forward/back speed.
  - CH3 throttle: climb rate. CH4 yaw: yaw rate, stick right = clockwise.
- Disarm (the drone drops if airborne): switch off, stale IMU, camera lost near the ground, tilt beyond `TILT_CUTOFF`
  for `TILT_CUTOFF_SAMPLES` IMU samples in a row, non-finite controller output, the
  bridge reporting itself disarmed, or any exception in the loop. Re-arm by
  switching off and on again.
- Camera lost in flight: the drone levels itself and sinks blind instead of
  falling, at `DESCENT_SINK_RATE`, slowly growing (in the simulator it lands at
  about 1.5 m/s from 3 m and 2 to 2.6 from 10 m). It never returns to normal
  flight. The roll and pitch sticks
  now tilt it directly, up to `DESCENT_MAX_TILT`, and it keeps the speed it
  had: brake with them. The throttle stick does nothing. **Switch off at
  touchdown**: the motors otherwise run on for seconds.
- RC lost in flight (no iBUS frame for `RC_TIMEOUT_S`): the drone brakes, sinks
  at `LANDING_SINK_RATE` with the camera and stops the motors 1 to 3 s after
  touchdown (simulator). RC coming back does not give control back: switch off
  and on again once it is down. Switching off in the air cuts the motors. On
  the ground RC loss disarms at once. If the camera is lost too, it sinks
  blind with centred sticks.
- What the receiver does without a link decides whether that works (bench step
  4). If it stops sending, the drone lands. If it sends CH5 off, that looks
  like the pilot switching off and the drone drops. If it keeps CH5 on, the
  drone flies on with those sticks: do not fly with that setting.
- No landing detection in normal flight: switch off after touchdown.
- Losing the SSH session does not stop the flight. Land with the RC, then end
  the program with `pkill -f drone.py`.
- Warnings go to the console, the full log to `Logs/`. Every run also writes
  `Logs/flight_<time>.csv`, one row per control tick (about 6 MB per minute).

### Live view

`uv run python drone.py --live` serves the 3D view on port 8000. Open the
printed address in a browser on another machine in the same network. It is
view-only, but anyone on that network can watch. It shows what the drone
believes, so camera drift moves the picture too, and it cannot reveal swapped
motors. Try it without a drone: `uv run python tools/live_demo.py`.

## Parameters

All tunables, sign conventions, wiring and RC mapping live in
`models/config.py`. LQR weights are in `models/lqr.py`. Constants marked as
hardware-dependent each have a bench check; changing one means rerunning it.

## To Do

Nothing has run on the real hardware yet. These are the steps from here to the
first untethered flight, in order. Do not skip ahead: each relies on the ones
before. "Bench step" means the [bench procedure](#bench-procedure), and the
tools print the exact checks. **Props stay off until step 9.**

**Look up beforehand**

- [ ] The FlySky receiver model, and whether it can be set to send nothing when
  it loses the transmitter. If it keeps sending the last values, the drone
  cannot notice the loss.
- [ ] The ESC model, its throttle range (1000 to 2000 us is assumed) and the
  highest PWM rate it accepts.

**Bench, props off**

1. [ ] Set up the Jetson: check out this branch and follow [Install](#install),
   including the real-time permission (`ulimit -r` prints 20). Write down the
   ZED SDK version.
2. [ ] Run `tools/check_lqr.py` and read the checklist it prints (bench step 1).
3. [ ] Flash firmware 1.4 (bench step 2). `drone.py` refuses anything older.
4. [ ] Run `tools/motor_spin_check.py` with a scope on all four ESC pins (bench
   step 3). At equal speeds **all four** pulses must end after about 1000 us: up
   to firmware 1.3 only motor 1's did. Correct `CHANNEL_TO_LOGICAL` and
   `PROP_SPIN_CCW` if the tool says so.
5. [ ] Run `tools/verify_zed.py` (bench step 4). Must be right before going on:
   - every sign and unit, about 60 fps, and no rejected poses;
   - `a_up` within 0.3 of 0 when still, level and tilted, and first up when
     lifted;
   - the receiver without a link: write down whether it is result (a), (b) or
     (c) of the checklist. **Do not fly with (c).**
6. [ ] Run `drone.py --props-off` and idle for 10 minutes (bench step 5). The
   motors must never stop by themselves. Then close the SSH session: they must
   keep idling, and the arm switch must still stop them.
7. [ ] Run `drone.py --dry-run` (bench step 6). Check the landing without RC and
   the blind descent by hand. Look in the log for "Control loop overrun" and
   "No real-time priority", watch the GPU load, and keep the flight log.
8. [ ] Measure the airframe (bench step 7): mass, inertia, arm length, hover
   throttle, thrust over the whole throttle range, and how fast the motors
   respond. This needs a thrust stand or a scale, because `drone.py` does not
   fly before it is done. Enter the values in `models/config.py`, add the motor
   lag to the model, retune, and rerun the tests and the simulated scenarios.
   Only then set `AIRFRAME_MEASURED = True`.

**Flying, tethered**

Use a separate battery alarm: the battery readings from the bridge are wrong and
nothing warns about a low battery.

9. [ ] Props on, short hovers. Check in the flight log that the tilt settles
   without oscillating and that `a_up` stays usable with the motors running.
10. [ ] Turn the transmitter off in a low hover. Only with receiver result (a):
    the drone lands by itself. With (b) it drops.
11. [ ] Cover the lenses in a hover a little above `DESCENT_MIN_HEIGHT` (0.5 m;
    lower than that it drops). Switch off at touchdown.
12. [ ] Confirm or change the landing and descent settings (`LANDING_*`,
    `DESCENT_*`). They were chosen in the simulator.

**After that**

- [ ] First untethered flight, low and over open ground.
- [ ] The rest of [BACKLOG.md](BACKLOG.md): battery failsafe, landing detection,
  faster motor signal.
