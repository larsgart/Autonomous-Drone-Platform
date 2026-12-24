"""
ESC bridge bench check. PROPS OFF. Run on the Jetson with the battery connected:
    python3 tools/motor_spin_check.py [--percent 8] [--seconds 2]

Performs this tool's steps of the bench checklist (models/config.py
hardware_checks(), printed below): firmware version, wiring map
(CHANNEL_TO_LOGICAL), prop spin directions (PROP_SPIN_CCW) and the bridge's
command watchdog. Spins one logical motor at a time at low speed and asks
which physical motor turned and which way. Between spins all motors are
commanded to zero (the bridge stays armed and the watchdog stays fed).

Ctrl-C at any time disarms and exits.
"""

import argparse
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from models import config, esc_bridge  # noqa: E402
from models.esc_bridge import EscBridge  # noqa: E402

POSITIONS = ["fr", "rr", "rl", "fl"]  # short names, logical order (config.MOTOR_NAMES)
STREAM_PERIOD_S = 0.02  # 50 Hz, well inside the bridge's command watchdog


class SpeedStreamer(threading.Thread):
    """Sends the current speeds every STREAM_PERIOD_S until paused or stopped."""

    def __init__(self, bridge):
        super().__init__(daemon=True)
        self.bridge = bridge
        self.speeds = [0.0] * 4
        self.running = True
        self.paused = False
        self.error = None

    def run(self):
        try:
            while self.running:
                if not self.paused:
                    self.bridge.output_speeds(self.speeds)
                time.sleep(STREAM_PERIOD_S)
        except Exception as exc:
            self.error = exc

    def check(self):
        if self.error:
            raise self.error


def ask(prompt, choices):
    while True:
        answer = input(prompt).strip().lower()
        if answer in choices:
            return answer
        print(f"  answer one of {', '.join(choices)}")


def check_watchdog(bridge, streamer, percent):
    """Spin all motors, stop streaming without disarming, expect the bridge to cut them."""
    if bridge.firmware_version() < esc_bridge.FIRST_WATCHDOG_FIRMWARE:
        print("Watchdog: SKIPPED, this firmware has none.")
        return
    input("Press Enter to spin all motors, then stop sending commands (watchdog test)...")
    streamer.speeds = [percent] * 4
    time.sleep(1.0)
    streamer.paused = True
    time.sleep(2 * esc_bridge.MOTOR_CMD_TIMEOUT_S)
    armed, speeds = bridge.is_armed(), bridge.commanded_speeds()  # reads do not feed it
    ok = not armed and not any(speeds)
    print(f"Watchdog: {'ok' if ok else 'FAIL'} (armed={armed}, speeds={[round(s, 1) for s in speeds]}); "
          "the motors should have stopped by themselves.")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--percent", type=float, default=8.0, help="spin speed in %% (default 8)")
    parser.add_argument("--seconds", type=float, default=2.0, help="spin time per motor (default 2)")
    args = parser.parse_args()
    if not 0 < args.percent <= 20:
        parser.error("--percent must be in (0, 20] for a props-off check")

    print(__doc__)
    print(config.hardware_checklist(config.MOTOR_TOOL) + "\n")
    input("Props OFF? Press Enter to connect to the ESC bridge...")

    bridge = EscBridge()  # runs the self-check; refuses unsupported firmware
    streamer = SpeedStreamer(bridge)
    try:
        version = bridge.firmware_version()
        print(f"Firmware {version[0]}.{version[1]}, battery {bridge.battery_voltage():.2f} V "
              "(battery reading is known to be wrong in current firmware)")
        print(f"CHANNEL_TO_LOGICAL = {config.CHANNEL_TO_LOGICAL}\n")

        bridge.arm()
        streamer.start()
        print(f"Armed. Waiting {config.ESC_ARM_SETTLE_S:.0f} s for the ESCs to initialise...")
        time.sleep(config.ESC_ARM_SETTLE_S)

        observed, spins = {}, {}
        for logical, name in enumerate(config.MOTOR_NAMES):
            input(f"Press Enter to spin logical motor {logical} ({name})...")
            speeds = [0.0] * 4
            speeds[logical] = args.percent
            streamer.speeds = speeds
            time.sleep(args.seconds)
            commanded = bridge.commanded_speeds()
            streamer.speeds = [0.0] * 4
            streamer.check()
            print(f"  bridge was outputting (logical %): {[round(s, 1) for s in commanded]}")
            observed[logical] = ask("  Which motor spun? [fr/rr/rl/fl/none]: ", POSITIONS + ["none"])
            spins[logical] = ask("  Direction seen from above? [cw/ccw/none]: ", ["cw", "ccw", "none"])

        print("\nResults:")
        for logical, name in enumerate(config.MOTOR_NAMES):
            position = observed[logical]
            line = f"  logical {logical} ({name:>11}) -> {position:>4} " \
                   f"{'ok' if position == POSITIONS[logical] else 'MISMATCH':<8}"
            if position != "none":  # spin is judged for the motor that actually turned
                expected = "ccw" if config.PROP_SPIN_CCW[POSITIONS.index(position)] > 0 else "cw"
                line += f"  spin {spins[logical]:>4} (expected {expected}) " \
                        f"{'ok' if spins[logical] == expected else 'MISMATCH'}"
            print(line)

        found = [observed[logical] for logical in config.CHANNEL_TO_LOGICAL]
        if "none" in found or len(set(found)) != 4:
            print("\nNot every motor was identified exactly once; check wiring/ESCs and rerun.")
        else:
            suggested = tuple(POSITIONS.index(position) for position in found)
            print(f"\nCHANNEL_TO_LOGICAL should be {suggested}"
                  + (" (unchanged)" if suggested == config.CHANNEL_TO_LOGICAL else
                     ": edit models/config.py and rerun"))

        check_watchdog(bridge, streamer, args.percent)
    finally:
        streamer.running = False
        if streamer.is_alive():
            streamer.join()
        bridge.close()
        print("Disarmed.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nInterrupted.")
