"""Fake ESC bridge firmware behind a fake SPI device (no hardware needed)."""

from models import esc_bridge as eb

CMD = {c.id: name for name, c in eb.COMMANDS.items()}
REG = {r.addr: name for name, r in eb.REGISTERS.items()}
WATCHDOG_FEEDERS = {"ESC_ARM_DISARM", "MOTOR_SPEEDS", "MOTOR_STOP"}


class FakeBridge:
    """Mimics the firmware's command handling and two-transfer register reads.

    With `clock`, also models the firmware 1.3 command watchdog: armed and no
    arm/speeds/stop command for MOTOR_CMD_TIMEOUT_S -> disarm and zero.
    """

    def __init__(self, version=(1, 3), honours_arm=True, clock=None):
        self.version = version
        self.honours_arm = honours_arm
        self.clock = clock
        self.armed = False
        self.debug = False
        self.speeds = [0, 0, 0, 0]
        self.millivolts, self.esc_ma, self.jetson_ma = 16_800, 12_345, 1_500
        self.frames = []       # decoded (command name, data) in order received
        self.watchdog_trips = 0
        self.close_calls = 0
        self.fail_transfers = False
        self._pending_read = None
        self._last_motor_cmd = None

    def xfer2(self, data):
        if self.fail_transfers:
            raise OSError("bus gone")
        self.service_watchdog()
        if self._pending_read is not None:
            register, self._pending_read = self._pending_read, None
            assert data == [0x00] * (eb.READ_PAD_BYTES + register.length)
            return [0xEE] * eb.READ_PAD_BYTES + self._register_value(register)
        self._handle(data)
        return [0xEE] * len(data)

    def close(self):
        self.close_calls += 1

    def service_watchdog(self):
        if self.clock is None or not self.armed or self._last_motor_cmd is None:
            return
        if self.clock() - self._last_motor_cmd > eb.MOTOR_CMD_TIMEOUT_S:
            self.armed, self.speeds = False, [0] * 4
            self.watchdog_trips += 1

    def _handle(self, frame):
        assert tuple(frame[:2]) == eb.START_BYTES
        name = CMD[frame[2]]
        data = frame[3:-2]
        assert len(data) == eb.COMMANDS[name].data_length
        assert (frame[-2] << 8 | frame[-1]) == eb.crc16(frame[:-2])
        self.frames.append((name, data))
        if name in WATCHDOG_FEEDERS and self.clock is not None:
            self._last_motor_cmd = self.clock()
        if name == "DEBUG_MODE":
            self.debug = data[0] == 1 and not self.armed
            if not self.debug:
                self.armed, self.speeds = False, [0] * 4
        elif name == "ESC_ARM_DISARM":
            if data[0] == 0 or self.honours_arm:
                self.armed = data[0] == 1
            self.speeds = [0] * 4
        elif name == "MOTOR_SPEEDS" and self.armed:
            speeds = [data[2 * i] << 8 | data[2 * i + 1] for i in range(4)]
            if all(s <= eb.MOTOR_SPEED_MAX for s in speeds):
                self.speeds = speeds
        elif name == "MOTOR_STOP":
            self.speeds = [0] * 4
        elif name == "READ_REGISTER":
            self._pending_read = eb.REGISTERS[REG[data[0]]]

    def _register_value(self, register):
        u16 = lambda v: [v >> 8, v & 0xFF]
        values = {
            "FIRMWARE_VERSION": list(self.version),
            "BATTERY_VOLTAGE": u16(self.millivolts),
            "ESC_CURRENT": u16(self.esc_ma),
            "JETSON_CURRENT": u16(self.jetson_ma),
            "TELEMETRY_DATA": u16(self.millivolts) + u16(self.esc_ma) + u16(self.jetson_ma),
            "ARM_STATUS": [int(self.armed)],
            "MOTOR_SPEEDS": [b for s in self.speeds for b in u16(s)],
            "DEBUG_STATUS": [int(self.debug)],
        }
        return values[REG[register.addr]]
