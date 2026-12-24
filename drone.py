"""
Entry point.

    python3 drone.py             fly
    python3 drone.py --dry-run   run the full loop (ZED, RC, arming) without motor output
    python3 drone.py --live      also serve a live 3D view on port 8000, for a browser
                                 on another machine; works with --dry-run

Motors are stopped, disarmed and closed on every exit path: normal return,
exception, Ctrl-C and SIGTERM.
"""

from __future__ import annotations

import argparse
import logging
import signal
import sys
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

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


def _setup_logging() -> None:
    """Everything to Logs/, warnings and errors (arming refusals, failsafes,
    a failed bridge self-check) also to the console."""
    Path("Logs").mkdir(exist_ok=True)
    console = logging.StreamHandler()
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
    parser.add_argument("--dry-run", action="store_true", help="no motor output")
    parser.add_argument("--live", nargs="?", type=int, const=LIVE_PORT, metavar="PORT",
                        help=f"serve a live view to the network (default port {LIVE_PORT})")
    args = parser.parse_args(argv)

    previous = signal.signal(signal.SIGTERM, _raise_on_sigterm)
    hw = Hardware()
    telemetry = NullTelemetry()
    try:
        telemetry = _start_telemetry(args.live)
        open_hardware(hw, args.dry_run)
        fc = FlightController(StateEstimator(hw.camera, hw.tracker), hw.rc, hw.motors,
                              telemetry=telemetry)
        log.info("Starting%s", " (dry run)" if args.dry_run else "")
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
        signal.signal(signal.SIGTERM, previous)


if __name__ == "__main__":
    _setup_logging()
    sys.exit(main())
