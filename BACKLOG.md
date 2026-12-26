# Backlog

Follow-ups from a review of the LQR refactor (commits `f0ad5b0`..`92aab87`)
on 2026-12-24. Landed items are removed; the others keep their numbers. Read
[CONTEXT.md](CONTEXT.md) first for frames, signs and the arming state machine. Delete an item when it
lands, and update CONTEXT.md / README.md where they describe the old behaviour.

Rules that apply to every item:

- Numbers marked *simulated* come from `tests/sim.py` with placeholder
  airframe constants. They show a mechanism, not what the real drone will do.
- Constants go in `models/config.py`. A hardware-dependent one also needs an
  entry in `hardware_checks()`.
- Every armed tick must still send exactly one watchdog-feeding command.
- Numbers proposed below are starting points, not measured values.

Suggested order: bench checklist, airframe measurements, 7, then the rest. The blind descent after losing
the camera is untested on hardware: try it tethered, and settle its open
choices (item 8), before any untethered flight.

## Low-hanging fruit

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

### 5. Jetson load with the ZED settings

The camera settings are explicit now (`ZED_*` in `models/config.py`, area
memory off) but have not run on the Jetson. Record the SDK version, then
measure loop timing and GPU load in `drone.py --dry-run` at 60 fps. On SDK 5
`PERFORMANCE` depth is deprecated; there GEN_3 tracking works without depth
(`DEPTH_MODE.NONE`), which should cost less.

### 6. Open branches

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

### 8. Blind descent: what is left

Losing the camera in flight now starts a blind descent (`DESCENDING`,
`models/vision_loss.py`, `DESCENT_*` in `models/config.py`).

- **Lars has not confirmed the choices**: 1 m/s sink rate growing by
  0.2 m/s^2, time limit (at most 16 s, so about 20 m of height), pilot
  keeps 10 deg of tilt, no return to normal flight, disarm below 0.5 m.
- The ground is not detected: the motors run on for up to 5 s after touchdown
  (*simulated*), and the time limit relies on the takeoff level. A downward
  range sensor would solve both.
- The sink rate relies on the ZED's accelerometer. Check it with
  `tools/verify_zed.py`, then compare `a_up` in a flight log with the motors
  running: its noise and bias shift were guessed.
- Try it tethered, after item 7.

### 10. Battery failsafe

Battery and current readings are wrong today (see CONTEXT.md) and nothing uses
them. Once item 6's monitoring fix is verified, refuse to arm on a low battery
and warn in flight. Do not disarm in flight on low voltage: it sags under load.
