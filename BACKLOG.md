# Backlog

Follow-ups from a review of the LQR refactor (commits `f0ad5b0`..`92aab87`)
on 2026-12-24 and of the whole repo on 2026-12-26. Landed items are removed; the others keep their numbers, so the
numbers do not give the order: the list is sorted by priority. Read
[CONTEXT.md](CONTEXT.md) first for frames, signs and the arming state machine. Delete an item when it
lands, and update CONTEXT.md / README.md where they describe the old behaviour.

Rules that apply to every item:

- Numbers marked *simulated* come from `tests/sim.py` with placeholder
  airframe constants. They show a mechanism, not what the real drone will do.
- Constants go in `models/config.py`. A hardware-dependent one also needs an
  entry in `hardware_checks()`.
- Every armed tick must still send exactly one watchdog-feeding command.
- Numbers proposed below are starting points, not measured values.

Before any untethered flight: everything under "Before the bench session" and
"Before the first flight", then a tethered test of the blind descent (item 8).

## Before the bench session

### 11. Motor pulses are lost at equal speeds

**Problem.** `TCC0_Handler()` in `Motors.c` clears flags with
`INTFLAG.reg |= ...`. The register is write-one-to-clear, so that clears every
flag that is set. When motors match in the same instant only the first gets
its falling edge; the others stay high. Arming and idle always send equal
speeds. Reproduced by running the handler against a simulated register, not
on the board.

**Change.** Clear with `=`. Test the handler on the host with equal, paired
and different speeds. Scope all four pins at equal speeds.

### 12. A lost SSH session drops the drone

**Problem.** `drone.py` handles SIGTERM but not SIGHUP: when the terminal goes
away it dies without its shutdown steps (reproduced), and the bridge watchdog
cuts the motors. A stalled terminal can also block the control loop, because
warnings are written to it from there.

**Change.** Ignore SIGHUP, and write the console from its own thread.

### 14. One failed SPI transfer ends the flight

**Problem.** An `OSError` from a motor command leaves `step()` and ends
`drone.py` (reproduced), so the drone falls.

**Change.** Ride out errors for a time well below `MOTOR_CMD_TIMEOUT_S`, then
give up as today. A failed arm-status read alone must not disarm.

### 15. Nothing catches a hung firmware loop

**Problem.** The command watchdog runs in the main loop it guards. If that
loop hangs, the pulse interrupt keeps the motors at their last speed.
Firmware 1.2, which has no command watchdog at all, is still accepted.

**Change.** Enable the SAMD21 hardware watchdog, fed once per loop pass, and
refuse old firmware.

## Before the first flight

### 5. Jetson load with the ZED settings

The camera settings are explicit now (`ZED_*` in `models/config.py`, area
memory off) but have not run on the Jetson. Record the SDK version, then
measure loop timing and GPU load in `drone.py --dry-run` at 60 fps. On SDK 5
`PERFORMANCE` depth is deprecated; there GEN_3 tracking works without depth
(`DEPTH_MODE.NONE`), which should cost less.

### 7. Real airframe model

Mass, inertia, hover throttle and thrust slope in `models/config.py` are
placeholders; 0.5 kg looks low for a frame with a Jetson, ZED and battery. The
LQR model also has no motor lag: the roll loop's phase margin is about 65 deg
as designed, but about 36 deg with 30 ms lag and 50 Hz PWM, and about 13 deg
with 60 ms lag and a 40 ms hold (linear estimates).

Weigh the drone, then measure inertia, hover throttle, thrust slope at hover
and motor step response. Add the lag to the design model, for example as
motor states driven by the last command, and retune against the envelope test.

Until then nothing stops a real flight on the placeholders: refuse to arm,
except in `--dry-run`, while the constants are marked as unmeasured.

### 13. Losing RC in flight drops the drone

**Problem.** `RC_TIMEOUT_S` (0.5 s) without RC disarms in every phase, so the
drone falls even while the camera and the control loop work (reproduced).

**Change.** In `FLYING`, land with the camera instead: sticks centred, fixed
sink rate. Losing the camera as well starts the blind descent. Below a small
height, disarm. Ask Lars for the sink rate and whether the pilot gets control
back when RC returns. A receiver that sends its failsafe values looks like a
live link: with CH5 set to off, as the bench checklist asks, it would still
disarm, so the receiver's setting and that check must change with this.

### 16. Control loop timing

**Problem.** An IMU sample older than `IMU_TIMEOUT_S` (50 ms) cuts the motors,
and nothing protects the loop from pauses: it runs at normal priority, shares
the GIL with the pose thread, writes a debug line to the log file every 20
ticks and leaves Python's garbage collector on. Found by reading the code;
measure with item 5 first.

**Change.** Drop the debug line (the flight log has every tick), freeze or
schedule garbage collection, request a real-time priority, and limit how often
the overrun warning is logged.

## Then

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

### 6. Monitoring branch

**`origin/fix/jabr/monitoring-readings-zero`.** Merges cleanly but leaves
`ENABLE_SERIAL_DEBUG` on, which can delay start-up by up to 5 s without a
serial host. Drop that and the debug printing, then verify the readings
against a multimeter.

### 10. Battery failsafe

Battery and current readings are wrong today (see CONTEXT.md) and nothing uses
them. Once the monitoring fix (item 6) is verified, refuse to arm on a low battery
and warn in flight. Do not disarm in flight on low voltage: it sags under load.

`esc_current_ma` is a `uint16_t`, so it wraps at 65.5 A. Report 10 mA steps or
clip it.

### 17. Landing detection

**Problem.** After touchdown the motors run until the pilot switches off, and
the tilt trim can wind up. See also item 8.

**Change.** Detect touchdown from low thrust, no climb rate and throttle down
for a while, then go back to `IDLE`. It must not trigger in a descent.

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

The DShot branch (item 6) would replace this.

### 6. DShot branch

**`origin/feature/xiao-dshot`.** Merges cleanly but is not ready.
`SEND_DSHOT_CMD` in `main.cpp` lacks a `break` and falls through into
`SET_LED_STATE_CMD`. It renumbers command IDs, so update
`models/esc_bridge.py` in the same change. It still reports firmware 1.2;
give it a new version, and check that the command watchdog survives the merge.

On hold: Lars wants both open branches left alone for now.
