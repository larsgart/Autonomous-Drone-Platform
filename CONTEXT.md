# Autonomous Drone Platform: developer and agent context

How the code works and what to watch out for. Usage, wiring and the module
list are in [README.md](README.md). Nothing has been flashed or flown;
"tested" means simulation and fakes only.

## Structure

- `models/config.py` is the single source of truth for frames, signs, motor
  order, wiring, airframe constants, limits, timing and RC mapping, and holds
  `hardware_checks()`, the one bench checklist the tools print. Do not restate
  its numbers elsewhere.
- `FlightController` takes its I/O as constructor arguments: a
  `StateEstimator`, an `IbusReader` and a `MotorOutput`. Only `MotorOutput` is
  a `Protocol` (`EscBridge` on hardware, `NullMotorOutput` for `--dry-run`).
  The estimator reads the ZED through the `estimator.Camera` protocol
  (`ZedCamera` on hardware). Tests drive `step()` with fakes and the clock.
- `import models` touches no hardware: `pyzed`, `serial` and `spidev` are
  imported lazily in the adapters.
- `drone.py` opens the bridge first (its self-check aborts start-up), then
  iBUS, ZED and the pose thread. On every exit path (return, exception,
  Ctrl-C, SIGTERM) it stops, disarms and closes in that order.
- `FlightController` reports every tick to its `telemetry`. That only packs a
  row (`telemetry.COLUMNS`) into a non-blocking socket: when the recorder
  process is slow rows are dropped, when it dies telemetry goes quiet. Keep log
  writing and the live view in that process, where they cannot hold the GIL.
  `drone.py` starts it before opening the hardware; it ends when the socket
  closes, so the log is finished even if `drone.py` is killed.
- `drone.py` refuses real motors while `config.AIRFRAME_MEASURED` is `False`,
  except with `--props-off`. That sets `FlightController.ground_only`, which
  never leaves `IDLE`: keep it so, or it becomes a way around the refusal.
  `--dry-run`, the simulator and the tools do not look at the constant.
- While `run()` loops, `models/realtime.py` turns automatic garbage collection
  off (it collects while disarmed, and in flight only past
  `GC_PENDING_ARMED`), shortens Python's thread switch interval and asks for
  real-time priority for this thread alone. A real-time thread that never
  sleeps starves the pose thread, so every tick sleeps at least
  `LOOP_MIN_PAUSE_S`, also when late. Do not log per tick from the loop: the
  flight log has every tick. On a development PC (not the Jetson) a busy second
  thread delayed the loop by 5 ms with Python's default interval and by under
  1 ms with this one, and a full collection took 8 ms.
- Tests: `tests/sim.py` (nonlinear quad) and `tests/harness.py` (fake RC,
  motors, camera, clock) back the flight tests; `tests/fake_esc_bridge.py`
  emulates the firmware so the loop runs on the real `EscBridge`.

## Frames and sign conventions

Defined in the `models/config.py` docstring. In short:

- World and body axes follow the ZED's `RIGHT_HANDED_Y_UP`: +X right, +Y up,
  +Z backward (nose along -Z).
- Horizontal velocity is controlled in the heading frame (world rotated by
  heading), so the gains do not depend on heading.
- phi + = right side down, theta + = nose down, psi + = counter-clockwise
  from above. Yaw stick right commands clockwise (negative r).
- Motors are in logical order (front-right, rear-right, rear-left,
  front-left) everywhere. Only `esc_bridge.py` maps them to firmware channels
  via `CHANNEL_TO_LOGICAL`.
- Every hardware-dependent constant has an entry in `hardware_checks()`.
  Changing one means rerunning its bench check.

## Controller

- State `[v_right, v_up, v_back, phi, theta, p, q, r, z_up]`, controls
  `[collective, roll, pitch, yaw]` in motor percent. Linearised about hover
  from the airframe constants; gain from the continuous ARE at start-up.
- Horizontal loops are split at the tilt angle so commanded tilt is clipped
  to `MAX_TILT`. Yaw is a rate loop. The climb integrator `z_up` corrects the
  hover estimate; it stops winding while the collective is saturated at
  `MOTOR_IDLE` or `MOTOR_MAX` and is bounded by `HOVER_CORRECTION_LIMIT`.
- `tilt_trim` is integral action on horizontal velocity, added to the tilt
  setpoint outside the LQR (time constant `TILT_TRIM_TIME_S`). It cancels
  drift from weak motors, a crooked mounting or wind. It stops winding while
  the tilt setpoint is clipped, is bounded by `MAX_TILT_TRIM`, waits for
  `TRIM_MIN_CLIMB` of climb after takeoff, and resets on takeoff and disarm.
- Mixer signs come from `MOTOR_POSITIONS` and `PROP_SPIN_CCW`. Priority under
  saturation: roll/pitch, then yaw, then collective. Output stays within
  `[MOTOR_IDLE, MOTOR_MAX]` in flight.

## Arming and failsafes

Phases: `DISARMED` -> `SETTLING` (zero throttle for `ESC_ARM_SETTLE_S`; the
ESCs get no pulses while disarmed and must see zero first) -> `IDLE` (motors
at `MOTOR_IDLE`) -> `FLYING` (closed loop, entered above
`THROTTLE_TAKEOFF_US`) -> `DESCENDING` (only if the camera is lost, no way
back to `FLYING`) or `LANDING` (RC lost, no way back either). Every phase can go to `DISARMED`.

- Arming needs a fresh off-to-on flip of the arm switch, throttle below
  `THROTTLE_LOW_US`, a valid state estimate and total tilt of at most
  `MAX_ARMING_TILT`. While RC is missing the switch
  counts as on, so a switch on at boot or after an RC failsafe must be seen
  off first. If `EscBridge.arm()` does not read back armed, the loop logs it,
  sends a disarm and stays `DISARMED`.
- Disarm on: switch off; no valid iBUS frame for `RC_TIMEOUT_S` in `SETTLING`
  or `IDLE`; no new IMU
  sample (timestamp not advancing) for `IMU_TIMEOUT_S`; no camera pose for
  `POSE_TIMEOUT_S` in `SETTLING` or `IDLE`; total tilt above `TILT_CUTOFF` for `TILT_CUTOFF_SAMPLES`
  new IMU samples in a row (reused samples do not count); a non-finite controller output; the bridge reading
  disarmed twice in a row (polled every `BRIDGE_STATUS_PERIOD_S`; replies have
  no CRC). Late inputs inside those timeouts reuse the last good value.
- No camera pose for `POSE_TIMEOUT_S` in `FLYING` starts the blind descent
  (`models/vision_loss.py`): attitude and yaw rate on the IMU, the roll/pitch
  sticks as tilt angles (`DESCENT_MAX_TILT`) on top of the tilt trim of the
  last pose, throttle stick ignored. Nothing measured by the camera is used any
  more, and returning poses do not end it. All other disarm causes still apply.
  The
  motors stop after `DESCENT_TIME_MARGIN` times the predicted time to the
  takeoff level, at most `DESCENT_MAX_S`. Below `DESCENT_MIN_HEIGHT` above
  takeoff it disarms instead.
- RC loss in `FLYING` starts `LANDING`: the normal controller with centred
  sticks and `LANDING_SINK_RATE`. Touchdown is only looked for in this phase:
  for `LANDED_S` a climb rate near zero together with a thrust below
  `LANDED_THRUST` of hover, which in the air would mean falling. The backstop is
  a time limit from the height above takeoff. Losing the camera then starts the
  blind descent, and RC loss during a blind descent does not end it. Once RC was
  lost in flight the sticks are ignored until disarmed, even if it returns; the
  arm switch is not: seen off, it disarms at once.
- The loop only sees RC loss if iBUS frames stop. Failsafe frames with CH5 off
  are a pilot switching off (the drone drops), and frames with CH5 on are a live
  link (it flies on). Telling them apart needs to know the receiver.
- The blind descent's sink rate follows `DESCENT_SINK_RATE`, growing by `DESCENT_SINK_GROWTH`,
  on the integral of the IMU's vertical acceleration (`State.a_up`). While
  `FLYING` an observer keeps that integral and the accelerometer bias in line
  with the camera's climb rate. The growth is there because the integral
  drifts: a bias error smaller than it cannot stop the descent. The thrust
  sent, relative to hover, gives a second climb rate that only caps the thrust,
  so a bad acceleration cannot make the drone climb away.
- A missing or implausible acceleration (`ACCEL_MAX`), also mid-descent, or a
  learned bias above `ACCEL_MAX_BIAS` (wrong sign or gravity convention)
  leaves the thrust open loop, `DESCENT_THRUST_CUT` below hover, with a log
  warning if known at the loss. Normal flight never uses the acceleration.
- The hover thrust comes from a second observer that runs while `FLYING`
  and balances the thrust sent against the change in climb rate. The climb
  integrator would be off by over 15 % while the throttle is worked.
- In `FLYING`, a pose older than `POSE_HOLD_S` stops climb control: the
  collective holds hover thrust until a pose arrives or `POSE_TIMEOUT_S`.
- Every armed tick sends exactly one watchdog-feeding command (speeds or
  stop; the arming tick sends arm, then stop). The firmware disarms itself
  after `MOTOR_CMD_TIMEOUT_S` without one, which covers a hung or killed
  `drone.py`.
- If the firmware's main loop hangs, the hardware watchdog resets the XIAO
  after 125 ms and it comes back disarmed. The command watchdog cannot catch
  that: it runs in the same loop.
- SPI errors (`OSError`) on motor commands are ridden out for up to
  `BRIDGE_ERROR_TIMEOUT_S`; the ESCs hold the last speed meanwhile.
- Losing the terminal (SIGHUP) is ignored, and the console is written from its
  own thread, so a stalled SSH session cannot block the loop.
- Any other exception in the loop, or a longer SPI error, ends `drone.py`; the shutdown
  path disarms. Fail-stop: in the air the drone drops.
- The pose thread waits `POSE_RETRY_S` after a failed grab and drops
  non-finite poses, poses whose timestamp does not advance and poses that
  moved faster than `MAX_POSE_SPEED` since the previous one. The next pose is
  measured from the dropped one, so a single jump costs one frame and a
  tracker that keeps jumping counts as lost after `POSE_TIMEOUT_S`.
- Battery and current telemetry feed no failsafe (the readings are wrong).

## MCU protocol

Frame: `0xBC 0x9E | cmd | data | CRC-16/CCITT-FALSE` (big-endian), SPI mode 0.
Commands: debug mode, arm/disarm, motor speeds (4 x u16, 0..`MOTOR_SPEED_MAX`,
firmware channel order), motor stop, LED, read register. A register read is
two transfers: the request, then pad bytes and the value. No
acknowledgements: state is confirmed by reading registers. The client leaves
`MIN_TRANSFER_GAP_S` between transfers. `EscBridge()` self-checks (leave
debug mode, read firmware version, confirm disarmed) and raises
`EscBridgeError` on failure. Only firmware 1.4 is accepted: 1.2 has no command
watchdog, and up to 1.3 motors with equal speeds lose their pulses.

`tests/test_esc_bridge_contract.py` pins the client to the firmware sources:
command IDs and lengths, register addresses and lengths, pad bytes, speed
range, version, watchdog timeout, CRC init and table. It also compiles the
firmware's packet parser, command watchdog and motor pulse interrupt with the
host C compiler, feeds the parser client-encoded frames, runs the watchdog
through timeout and `millis()` wrap, and checks that every pulse ends at equal
speeds. Without a C compiler these cases skip
rather than fail. Renumbering a firmware command must fail this test.

## Unverified on hardware

- Firmware 1.4 builds but has not been flashed. Scope all four pulses at equal
  speeds, and check that the hardware watchdog does not reset it in normal use.
- Every entry of `hardware_checks()`. `CHANNEL_TO_LOGICAL` came from an
  earlier SPI client; `PROP_SPIN_CCW` was inferred from the PID on `main`.
- The yaw stick convention (right = clockwise) is the opposite of both
  previous controllers; confirm it is what the pilot expects.
- The IMU acceleration: Stereolabs documents m/s^2, corrected for bias, with
  gravity's reaction included (+9.8 up at rest). That it uses the axes of
  `coordinate_system`, like the gyro, is assumed (`GYRO_TO_BODY`). How much
  the motors' vibration shifts it is unknown.
- ZED threading (grab on the pose thread, sensors on the control thread),
  and that the IMU timestamp repeats rather than the SDK blocking when no
  newer sample exists: the IMU staleness check relies on it.
- The ZED SDK version on the Jetson is not recorded. The settings (`ZED_*` in
  `models/config.py`, area memory off) use names found in pyzed 3.8 to 5.6;
  none has run on a camera.
- 200 Hz loop timing on the Jetson, and whether its kernel grants real-time
  priority; the Jetson setup steps in the README.
- Receiver behaviour on link loss, and with it the landing without RC.
- Riding out SPI errors, and flying on after a lost or stalled SSH session:
  tested with fakes only.

## Known limitations

Control:
- Yaw is rate-only: no heading hold, heading drifts.
- The tilt trim turns with the drone, so in wind it must settle again after
  every yaw: in the simulator a half turn in 3 m/s wind drifts at up to about
  0.3 m/s and settles within about 5 s. It cannot see a biased velocity
  estimate.
- No position hold, and no landing detection except after RC loss. After a
  landing without a disarm the tilt trim can wind up, to `MAX_TILT_TRIM` at
  most, while the sticks are off centre.
- The tilt cutoff also drops a drone that is knocked over in the air and could
  have righted itself. In the simulator a 170 deg flip at 3 m stays above
  65 deg for about 0.19 s and costs about 1 m of height;
  `TILT_CUTOFF_SAMPLES` is deliberately shorter, to stop the props soon after a
  crash.
- The landing after RC loss, *simulated* with 240 random losses, vertical gusts
  up to 4 m/s, camera delay up to 100 ms and mismatched thrust, touched down at
  0.5 m/s on average and 2.0 at worst, without a false touchdown. The motors ran
  on for 1 to 3 s in calm air and up to 8 s in gusts. One flight never came down
  and was dropped from 2.3 m by the time limit: with 2.5 times the modelled
  thrust response, 60 ms motor lag and 100 ms camera delay the climb loop itself
  oscillates by 1.5 m/s, which normal flight would show too. It lands wherever
  it is: it does not avoid obstacles or return.
- The blind descent cannot see the ground. In the simulator, with assumed
  sensor errors (camera velocity noise 0.05 m/s, 2 deg attitude error,
  accelerometer bias 0.2 m/s^2, noise, vibration), it lands at about 1.1 / 1.5
  / 2.2 m/s from 1 / 3 / 10 m (a fall: 4.4 / 7.7 / 14), and at up to 3.3 m/s if
  thrust follows command^2 and the throttle was being reversed. Horizontal speed
  at the loss is kept: from full stick it lands at 3 m/s sideways unless the
  pilot stops it. The motors run on at nearly hover thrust for up to 5 s after
  touchdown: switch off. The time limit assumes ground at takeoff level: over
  lower ground they stop in the air, as they do from above about 20 m
  (`DESCENT_MAX_S`); over higher ground they run longer. Flying lower than the
  takeoff point counts as near the ground, so it disarms and falls.
- An accelerometer whose bias shifts after the loss can slow the descent until
  the time limit drops the drone: *simulated*, a shift of 0.2 m/s^2 stopped the
  motors at 1.5 m after a loss at 10 m (5.1 m/s at the ground; open loop: 2.3),
  a shift of 1 m/s^2 at 4 m, and at 1.9 m in the reversal case above, which is
  worse than disarming at once. The thrust cap
  prevents a climb only as well as the hover estimate is right.
- Pose jumps too small or too slow for `MAX_POSE_SPEED` still look like
  motion: under 0.17 m between frames at 60 Hz, more after dropped frames
  (1 m after 0.1 s). A jump in heading alone is not checked. With area memory
  off the position drifts, which only affects the reported position.
- Camera assumed level and facing the nose.
- Narrow stability margin against the placeholder constants
  (`test_stability_envelope_under_authority_mismatch` in
  `tests/test_flight_sim.py`). With 20 ms hold / 30 ms motor lag the loop
  limit-cycles once the true roll/pitch authority is below about 0.5x the
  model; with 40 ms / 60 ms it holds only for about 0.67x..2x, and a
  quadratic thrust curve (2x the authority at hover) diverges at 1.5x.
  Before flight measure hover throttle, thrust slope at hover, inertia and
  the motor step response.
- The simulator has no sensor noise, IMU latency or ground effect, and
  linear thrust by default: passing tests are not a margin guarantee.

Firmware (reported, not fixed here):
- Back-to-back SPI frames can overwrite a pending command before it runs
  (hence the client's transfer gap).
- A stray `0xBC` byte swallows the next frame.
- Register replies have no CRC or framing. Rejected frames are silent.
- `DEBUG_MODE` disarms.
- Battery voltage and current readings are wrong (ADC scaling; Jetson
  current reads 0).
- Actuation is 50 Hz PWM, far slower than the control loop.
- No pulses while disarmed, so ESCs need ~2-3 s of zero after arming.

Open branches: `origin/feature/xiao-dshot` renumbers command IDs, so the
contract test will fail when it lands (on purpose: update `esc_bridge.py`
with it); it also lacks a `break` in its DShot case.
`origin/fix/jabr/monitoring-readings-zero` addresses the telemetry readings.
Both merge cleanly.
