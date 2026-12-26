"""
Entry point.

    python3 drone.py             fly
    python3 drone.py --dry-run   run the full loop (ZED, RC, arming) without motor output
    python3 drone.py --props-off arm and idle the real motors, never more, for bench tests
    python3 drone.py --live      also serve a live 3D view on port 8000, for a browser
                                 on another machine; works with the others

Flying is refused until config.AIRFRAME_MEASURED is set.

Motors are stopped, disarmed and closed on every exit path: normal return,
exception, Ctrl-C and SIGTERM. Losing the terminal (SSH) does not stop the
flight: the pilot has the RC, and `pkill -f drone.py` ends the program.
"""

from __future__ import annotations

import argparse
import logging
import os
import queue
import signal
import sys
import threading
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

from models import config
from models.estimator import PoseTracker, StateEstimator
from models.flight_controller import FlightController, NullMotorOutput
from models.telemetry import NullTelemetry, start_recorder

log = logging.getLogger("drone")

LIVE_PORT = 8000


@dataclass
class Hardware:
    motors: object = None
    rc: object = None
    camera: object = None
    tracker: object = None

    def close(self) -> None:
        steps = []
        if self.motors is not None:
            steps += [self.motors.stop, self.motors.disarm, self.motors.close]
        if self.tracker is not None:
            steps.append(self.tracker.stop)
        if self.camera is not None:
            steps.append(self.camera.close)
        if self.rc is not None:
            steps.append(self.rc.close)
        for step in steps:
            try:
                step()
            except Exception:
                log.exception("Shutdown step %s failed", step)


def _open_motors():
    """The real MotorOutput. Its constructor runs the bridge self-check and
    raises EscBridgeError (a RuntimeError) on failure, which aborts startup."""
    from models.esc_bridge import EscBridge

    return EscBridge()


def open_hardware(hw: Hardware, dry_run: bool) -> None:
    """Fill hw in order; on failure the caller closes whatever was opened."""
    from models.rx import open_ibus
    from models.zed import ZedCamera

    hw.motors = NullMotorOutput() if dry_run else _open_motors()
    hw.rc = open_ibus()
    hw.camera = ZedCamera()
    hw.tracker = PoseTracker(hw.camera)
    hw.tracker.start()


def _start_telemetry(live_port: int | None):
    return start_recorder(Path("Logs") / f"flight_{datetime.now():%Y-%m-%d_%H-%M-%S}.csv", live_port)


def _raise_on_sigterm(signum, frame):
    raise SystemExit(f"signal {signum}")


class ConsoleHandler(logging.Handler):
    """Writes to stderr from its own thread. A terminal over a stalled network
    blocks whoever writes to it, which must not be the control loop."""

    def __init__(self, fd: int = 2):
        super().__init__()
        self._fd = fd
        self._lines: queue.Queue = queue.Queue(maxsize=1000)
        self._thread = threading.Thread(target=self._write, name="console", daemon=True)
        self._thread.start()

    def emit(self, record) -> None:
        try:
            self._lines.put_nowait(self.format(record) + "\n")
        except queue.Full:
            pass  # it is in the log file
        except Exception:
            self.handleError(record)

    def _write(self) -> None:
        while (line := self._lines.get()) is not None:
            try:
                os.write(self._fd, line.encode(errors="replace"))
            except OSError:
                pass  # the terminal is gone

    def close(self) -> None:
        """Show what is left, but do not wait for a stalled terminal."""
        try:
            self._lines.put_nowait(None)
            self._thread.join(timeout=1.0)
        except queue.Full:
            pass
        super().close()


def _setup_logging() -> None:
    """Everything to Logs/, warnings and errors (arming refusals, failsafes,
    a failed bridge self-check) also to the console."""
    Path("Logs").mkdir(exist_ok=True)
    console = ConsoleHandler()
    console.setLevel(logging.WARNING)
    logging.basicConfig(
        level=logging.DEBUG,
        format="%(asctime)s %(levelname)s %(name)s - %(message)s",
        handlers=[
            logging.FileHandler(f"Logs/drone_{datetime.now().strftime('%Y-%m-%d_%H-%M-%S')}.log"),
            console,
        ],
    )


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    bench = parser.add_mutually_exclusive_group()
    bench.add_argument("--dry-run", action="store_true", help="no motor output")
    bench.add_argument("--props-off", action="store_true",
                       help="take the props off first: arms and idles the motors, but never takes off")
    parser.add_argument("--live", nargs="?", type=int, const=LIVE_PORT, metavar="PORT",
                        help=f"serve a live view to the network (default port {LIVE_PORT})")
    args = parser.parse_args(argv)
    if not (config.AIRFRAME_MEASURED or args.dry_run or args.props_off):
        log.error("Refusing to fly: the airframe constants in models/config.py are placeholders. Measure them "
                  "and set AIRFRAME_MEASURED, or use --dry-run (no motor output) or --props-off (idle only)")
        return 2
    if args.props_off:
        log.warning("PROPS OFF? The motors will spin at idle once armed. The throttle is ignored")

    previous = {signal.SIGTERM: signal.signal(signal.SIGTERM, _raise_on_sigterm),
                signal.SIGHUP: signal.signal(signal.SIGHUP, signal.SIG_IGN)}
    hw = Hardware()
    telemetry = NullTelemetry()
    try:
        telemetry = _start_telemetry(args.live)
        open_hardware(hw, args.dry_run)
        fc = FlightController(StateEstimator(hw.camera, hw.tracker), hw.rc, hw.motors,
                              telemetry=telemetry, ground_only=args.props_off)
        log.info("Starting%s", " (dry run)" if args.dry_run else " (props off)" if args.props_off else "")
        fc.run()
        return 0
    except (KeyboardInterrupt, SystemExit) as e:
        log.info("Stopping: %r", e)
        return 0
    except Exception:
        log.exception("Fatal error")
        return 1
    finally:
        hw.close()
        telemetry.close()
        for signum, handler in previous.items():
            signal.signal(signum, handler)


if __name__ == "__main__":
    _setup_logging()
    sys.exit(main())
