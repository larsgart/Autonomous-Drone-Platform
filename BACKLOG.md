# Backlog

Follow-ups from a review of the LQR refactor (commits `f0ad5b0`..`92aab87`)
on 2026-12-24. Nothing here is implemented yet. Read [CONTEXT.md](CONTEXT.md)
first for frames, signs and the arming state machine. Delete an item when it
lands, and update CONTEXT.md / README.md where they describe the old behaviour.

Rules that apply to every item:

- Numbers marked *simulated* come from `tests/sim.py` with placeholder
  airframe constants. They show a mechanism, not what the real drone will do.
- Constants go in `models/config.py`. A hardware-dependent one also needs an
  entry in `hardware_checks()`.
- Every armed tick must still send exactly one watchdog-feeding command.
- Numbers proposed below are starting points, not measured values.

Suggested order: 1, 2, bench checklist, airframe measurements, 7, then the
rest. Item 8 must be settled before any untethered flight.

## Low-hanging fruit

### 1. Tilt cutoff

**Problem.** `FlightController.step()` has no attitude limit. *Simulated*:
held at 170 deg of roll, the loop stayed in `FLYING` with motors at
`[5, 5, 100, 100]` %; at 90 deg, `[5, 5, 61.8, 61.8]` %. After a crash or flip
the props keep driving until the pilot hits the arm switch.

**Change.**
- Total tilt is `acos(cos(theta) * cos(phi))`, which is correct past 90 deg
  under the decomposition in `models/config.py`. Do not threshold `phi` and
  `theta` separately.
- Disarm in `SETTLING`, `IDLE` and `FLYING` once tilt stays above about 65 deg
  for a few consecutive *fresh* IMU samples (about 5). Reused stale samples
  must not advance the count.
- Trade-off: *simulated*, a drone knocked to 170 deg at 3 m rights itself
  (`flip` in `tools/sim_viewer.py`), and this cutoff would turn that into a
  fall. The sustained-tilt delay decides which wins: a crash on the ground
  (`stuck`) never levels, a mid-air upset does. Pick the delay with Lars.
- Refuse to arm above about 10 deg of tilt, with a log warning like the other
  arming refusals.
- `MAX_TILT` is 20 deg per axis, so normal flight stays far below the cutoff.

**Tests** (`tests/test_safety.py`): sustained tilt disarms, including inverted;
one bad sample does not; arming on a slope is refused; the 20 deg upset tests
in `tests/test_flight_sim.py` still recover.

### 2. Flight log at full rate

**Problem.** `step()` logs a text line every 20th tick (10 Hz). That is too
sparse to identify motor lag, check loop timing or explain a crash.

**Change.** Record one row per tick to `Logs/`, in every phase:
- monotonic time, measured dt, phase
- IMU timestamp, whether the sample was fresh, pose age
- phi, theta, psi, p, q, r, heading-frame velocity
- setpoint, controller command, climb integrator, four motor percents
- raw RC channels and RC age

Inject the recorder into `FlightController` like the other I/O, with a no-op
default. Do not block the control loop on disk: hand rows to a writer thread
and flush regularly, so a crash or power cut loses little. Record the git
commit, the config constants and K once per file. Use a format that `numpy`
can load without new dependencies.

Item 9 should read this same format, so simulated and real flights can be
viewed with one tool. `State` does not carry the IMU timestamp today.

**Tests**: one row per tick; a failing writer does not stop the loop; the file
is readable after an exception exit.

### 3. Horizontal velocity integrator

**Problem.** Only climb has integral action, so any steady disturbance becomes
steady drift with centred sticks. *Simulated*:

| Disturbance | Drift |
|---|---|
| Left motors 3 % / 5 % weaker | 0.08 / 0.14 m/s |
| Attitude or mounting bias of 2 / 3 deg | 0.14 / 0.21 m/s |
| Steady wind of 3 / 5 m/s (sim drag 0.15) | 0.36 / 0.60 m/s |

**Change.** Add integrals of the `v_right` and `v_back` errors in
`models/lqr.py`, either as LQR states or as a trim on the tilt setpoint. Watch
for:
- **Windup.** Stop integrating while the tilt setpoint is clipped at
  `MAX_TILT` in the direction of the error, and bound the total trim (about
  8 deg). Follow the climb integrator's pattern.
- **Frame.** The heading frame rotates. Wind is fixed in the world, while
  motor and mounting errors are fixed to the body. One integrator cannot hold
  both through a yaw; choose, and test a 180 deg yaw in wind.
- **Reset** on takeoff and disarm (`VelocityController.reset()`), and avoid
  winding up against the ground during takeoff.
- It costs phase margin. Re-run
  `test_stability_envelope_under_authority_mismatch`.

This removes steady velocity error. It is not position hold: accumulated
position error stays, and so does velocity-estimate bias.

**Tests**: put the cases above in `tests/test_flight_sim.py` and require
near-zero drift after settling. The horizontal stick test allows a 12 %
shortfall today; tighten it.

### 4. Faster motor PWM (only if the ESCs accept it)

**Problem.** Motors update at 50 Hz under a 200 Hz loop. A linear estimate of
the roll loop with 30 ms motor lag gives about 36 deg of phase margin at 50 Hz
and about 42 deg at 400 Hz. Motor lag dominates, so the gain is modest.

**Blocked on** the ESC model and its supported input rate. It is not recorded
in the repo; ask Lars.

**Change.** `PWM_FREQUENCY` in
`Seeed_XIAO/Jetson_ESC_Bridge/lib/Motors/Motors.c`. At 400 Hz the period is
2500 us, so a 2000 us pulse still fits. Also update `ACTUATOR_PERIOD_S`, the
50 Hz text in `hardware_checks()`, README.md, CONTEXT.md and the firmware
comments, and bump the firmware version on both sides. Scope all four pins with
props off: the pulses are made in an interrupt handler, so check jitter.

DShot (item 6) would replace this.

### 5. Explicit ZED settings

**Problem.** `models/zed.py` leaves frame rate, depth mode and area memory at
SDK defaults, which vary between SDK versions. Area memory can relocalise and
jump the pose, and velocity is a finite difference of position. *Simulated*: a
sideways 1 m jump gave 11 deg of tilt and 0.17 m of displacement; a 0.3 m
vertical jump moved the drone up to 0.31 m.

**Change.**
- Set `camera_fps`, `depth_mode` and `enable_area_memory=False` explicitly.
  Check names and defaults against the docs for the SDK version installed on
  the Jetson.
- In `VelocityEstimator`, reject physically impossible steps. Re-seed the last
  position after a rejection, or every later step will look like a jump. Do
  not publish a rejected pose as fresh, so that `POSE_TIMEOUT_S` still catches
  a tracker that jumps continuously.
- Measure loop timing and GPU load on the Jetson afterwards.

**Tests** (`tests/test_estimator.py`): one jump leaves velocity nearly
unchanged; normal motion at full speed is not rejected; continuous jumps time
out.

### 6. Repo hygiene and open branches

- **Lockfile.** `.gitignore` excludes `uv.lock`. Track it so the Jetson and dev
  machines resolve the same versions.
- **CI.** There is none. Run `uv run pytest` and the firmware build
  (`uvx --from platformio pio run -d Seeed_XIAO/Jetson_ESC_Bridge`). Fail on
  skipped contract tests: they skip silently without a C compiler.
- **Test time.** 233 tests took 96 s serially. Add `pytest-xdist` to the dev
  group and use `-n auto`; first check that the contract tests' compile
  outputs do not collide between workers.
- **Credit.** The README rewrite dropped the line naming Jerin Abraham as
  collaborator. Restore it.
- **`origin/feature/xiao-dshot`.** Merges cleanly but is not ready.
  `SEND_DSHOT_CMD` in `main.cpp` lacks a `break` and falls through into
  `SET_LED_STATE_CMD`. It renumbers command IDs, so update
  `models/esc_bridge.py` in the same change. It still reports firmware 1.2;
  give it a new version, and check that the 1.3 command watchdog survives the
  merge.
- **`origin/fix/jabr/monitoring-readings-zero`.** Merges cleanly but leaves
  `ENABLE_SERIAL_DEBUG` on, which can delay start-up by up to 5 s without a
  serial host. Drop that and the debug printing, then verify the readings
  against a multimeter.

## Larger gaps

### 7. Real airframe model

Mass, inertia, hover throttle and thrust slope in `models/config.py` are
placeholders; 0.5 kg looks low for a frame with a Jetson, ZED and battery. The
LQR model also has no motor lag: the roll loop's phase margin is about 65 deg
as designed, but about 36 deg with 30 ms lag and 50 Hz PWM, and about 13 deg
with 60 ms lag and a 40 ms hold (linear estimates).

Weigh the drone, then measure inertia, hover throttle, thrust slope at hover
and motor step response. Add the lag to the design model, for example as
motor states driven by the last command, and retune against the envelope test.

### 8. Behaviour when vision is lost

After `POSE_TIMEOUT_S` (0.25 s) without a pose the loop disarms and the drone
falls. Tracking can fail over plain floors, in poor light or under motion blur.

Add a phase that levels using the IMU and descends on open-loop collective,
starting from the last climb-integrator value. Decide with Lars: descent
collective, time limit before disarm, whether the pilot keeps tilt control,
and whether tracking may resume. IMU loss must still disarm at once. Without
an altitude source, touchdown cannot be detected.

### 9. Replay real flights in the viewer

`tools/sim_viewer.py` replays simulated flights in 3D. Once item 2 exists, add
a loader that turns a flight log into the same recording dict (`COLUMNS`,
`rows`, `events`; see `record()`). A real log has no true position or speed,
so the page must handle missing columns and label estimates as estimates.

A live view flown with a gamepad is also possible: a 13 s simulated flight ran
in about 2 s on Lars's machine.

The simulator takes motor geometry and prop spin from `models/config.py`, so
a convincing animation cannot reveal that those constants are wrong on the
real drone. Only the bench checklist can.

### 10. Battery failsafe

Battery and current readings are wrong today (see CONTEXT.md) and nothing uses
them. Once item 6's monitoring fix is verified, refuse to arm on a low battery
and warn in flight. Do not disarm in flight on low voltage: it sags under load.
