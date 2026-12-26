"""
Pin models/esc_bridge.py to the firmware in Seeed_XIAO/Jetson_ESC_Bridge.

These tests read the C sources, so renumbering a command, resizing a
register or changing the CRC in the firmware fails here instead of in the air.
"""

import random
import re
import shutil
import subprocess
from pathlib import Path

import pytest

from models import esc_bridge as eb
from tools import gen_crc_table

ROOT = Path(__file__).resolve().parents[1]
FIRMWARE = ROOT / "Seeed_XIAO" / "Jetson_ESC_Bridge"
SPI_H = (FIRMWARE / "lib" / "Jetson_SPI" / "Jetson_SPI.h").read_text()
SPI_C = (FIRMWARE / "lib" / "Jetson_SPI" / "Jetson_SPI.c").read_text()
MOTORS_C = (FIRMWARE / "lib" / "Motors" / "Motors.c").read_text()
MAIN = (FIRMWARE / "src" / "main.cpp").read_text()


def strip_comments(src: str) -> str:
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    return re.sub(r"//[^\n]*", "", src)


def defines(src: str, suffix: str) -> dict:
    return {name: int(value, 0)
            for name, value in re.findall(rf"#define\s+(\w+){suffix}\s+(0x[0-9A-Fa-f]+|\d+)", src)}


def define_value(src: str, name: str) -> int:
    return int(re.search(rf"#define\s+{name}\s+(0x[0-9A-Fa-f]+|\d+)", src).group(1), 0)


def c_array(src: str, name: str) -> list:
    body = re.search(rf"\b{name}\s*\[[^\]]*\]\s*=\s*\{{(.*?)\}};", strip_comments(src), re.S).group(1)
    return [int(v, 0) for v in body.replace("\n", " ").split(",") if v.strip()]


def c_block(src: str, start_pattern: str) -> str:
    """Text from start_pattern through its matching closing brace (and a trailing ';')."""
    start = re.search(start_pattern, src).start()
    depth, i = 0, src.index("{", start)
    while True:
        depth += {"{": 1, "}": -1}.get(src[i], 0)
        i += 1
        if depth == 0:
            break
    return src[start:i] + (";" if src[i:].lstrip().startswith(";") else "")


def host_program(tmp_path_factory, source: str, headers: dict):
    """Compile C `source` for the host; return run(*argv) -> stdout lines as int tuples."""
    cc = shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")
    if cc is None:
        pytest.skip("no host C compiler")
    build = tmp_path_factory.mktemp("esc_bridge_fw")
    for name, text in headers.items():
        (build / name).write_text(text)
    (build / "prog.c").write_text(source)
    subprocess.run([cc, "-std=c99", "-Wall", "-Werror", "-I", str(build), "-o", str(build / "prog"),
                    str(build / "prog.c")], check=True)

    def run(*args):
        out = subprocess.run([str(build / "prog"), *args], check=True, capture_output=True, text=True).stdout
        return [tuple(int(v) for v in line.split()) for line in out.splitlines()]

    return run


# ---------------------------------------------------------------- tables

def test_start_bytes():
    value = int(re.search(r"SPI_START_BYTES\s*=\s*(0x[0-9A-Fa-f]+)", SPI_H).group(1), 16)
    assert eb.START_BYTES == (value >> 8, value & 0xFF)


def test_command_ids_and_data_lengths():
    ids = defines(SPI_H, "_CMD")
    lengths = c_array(SPI_H, "SPI_DATA_LENGTH")
    assert define_value(SPI_H, "NUM_CMDS") == len(lengths) == len(ids)
    firmware = {name: eb.Command(cmd_id, lengths[cmd_id]) for name, cmd_id in ids.items()}
    assert firmware == eb.COMMANDS


def test_data_lengths_fit_firmware_buffer():
    assert max(c.data_length for c in eb.COMMANDS.values()) <= define_value(SPI_H, "SPI_BUFFER_SIZE")


def test_register_addresses_and_lengths():
    addrs = defines(MAIN, "_REG")
    firmware = {}
    for name, addr in addrs.items():
        case = re.search(rf"case\s+{name}_REG\s*:(.*?)(?=case\s+\w+\s*:|default\s*:)", MAIN, re.S).group(1)
        length = int(re.search(r"write_spi_data\(\s*\w+\s*,\s*(\d+)\s*\)", case).group(1))
        firmware[name] = eb.Register(addr, length)
    assert firmware == eb.REGISTERS


def test_register_reads_fit_tx_ring():
    ring = define_value(SPI_C, "RING_BUFFER_SIZE")
    read_frame = len(eb.encode_frame(eb.COMMANDS["READ_REGISTER"], [0]))
    for register in eb.REGISTERS.values():
        assert read_frame + eb.READ_PAD_BYTES + register.length < ring


def test_read_pad_bytes():
    assert eb.READ_PAD_BYTES == define_value(SPI_C, "READ_PAD_BYTES")


def test_motor_speed_range():
    limit = re.search(r"tmp_motor_speeds\[i\]\s*>\s*(\w+)", MAIN).group(1)
    max_speed = int(limit) if limit.isdigit() else define_value(MAIN, limit)
    assert eb.MOTOR_SPEED_MAX == max_speed
    # Each speed travels as a big-endian u16.
    assert re.search(r"\(jetson_spi\.rd_data\[2\*i\]\s*<<\s*8\)\s*\|\s*jetson_spi\.rd_data\[2\*i \+ 1\]", MAIN)


def test_firmware_version_is_supported():
    version = tuple(int(v) for v in re.search(r"FIRMWARE_VERSION\[2\]\s*=\s*\{\s*(\d+)\s*,\s*(\d+)\s*\}", MAIN).groups())
    assert version in eb.SUPPORTED_FIRMWARE_VERSIONS


def test_motor_command_watchdog_timeout():
    timeout_ms = int(re.search(r"MOTOR_CMD_TIMEOUT_MS\s*=\s*(\d+)", MAIN).group(1))
    assert eb.MOTOR_CMD_TIMEOUT_S == timeout_ms / 1000


# ---------------------------------------------------------------- CRC

CRC_TABLE = c_array(SPI_C, "crc16_table")
CRC_INIT = int(re.search(r"computed_crc\s*=\s*(0x[0-9A-Fa-f]+);\s*//\s*Reset CRC", SPI_C).group(1), 16)


def firmware_crc_port(data) -> int:
    """Verbatim port of compute_crc16() in Jetson_SPI.c, seeded as process_received_byte() does."""
    crc = CRC_INIT
    for byte in data:
        crc = ((crc << 8) & 0xFFFF) ^ CRC_TABLE[((crc >> 8) ^ byte) & 0xFF]
    return crc


def test_crc_routine_is_the_one_ported():
    body = re.sub(r"\s+", "", c_block(SPI_C, r"static void compute_crc16"))
    assert "*crc=(*crc<<8)^crc16_table[((*crc>>8)^data)&0xFF];" in body


def test_crc_table_is_the_generated_one(capsys):
    assert CRC_TABLE == gen_crc_table.generate_crc_table(eb.CRC_POLY)
    gen_crc_table.main()  # the tool prints the table as it appears in the firmware
    assert c_array(capsys.readouterr().out, "crc16_table") == CRC_TABLE


def test_crc_init_and_check_value():
    assert eb.CRC_INIT == CRC_INIT
    assert eb.crc16(b"123456789") == 0x29B1  # published CRC-16/CCITT-FALSE check value
    assert firmware_crc_port(b"123456789") == 0x29B1


def test_crc_matches_firmware_table_routine():
    rng = random.Random(0)
    for _ in range(500):
        data = [rng.randrange(256) for _ in range(rng.randrange(1, 12))]
        assert eb.crc16(data) == firmware_crc_port(data)


# ---------------------------------------------------------------- firmware parser on the host

HARNESS_PRELUDE = """
#include <stdio.h>
#include <stdlib.h>
#include "Jetson_SPI.h"
typedef struct { struct { uint16_t reg; } BTCNT; } DmacDescriptor;
DmacDescriptor dma_wrb[2];
static uint8_t wr_buffer_rd_ptr = 0;
"""

HARNESS_MAIN = """
int main(int argc, char **argv) {
  for (int i = 1; i < argc; i++) {
    process_received_byte((uint8_t) strtol(argv[i], NULL, 16));
    if (jetson_spi.rd_data_ready) {
      printf("%u", jetson_spi.received_cmd);
      for (int j = 0; j < SPI_DATA_LENGTH[jetson_spi.received_cmd]; j++) printf(" %u", jetson_spi.rd_data[j]);
      printf("\\n");
      jetson_spi.rd_data_ready = false;
    }
  }
  return 0;
}
"""


@pytest.fixture(scope="module")
def firmware_parser(tmp_path_factory):
    """Compile the firmware's own packet state machine and CRC for the host."""
    source = "\n".join([
        HARNESS_PRELUDE,
        *re.findall(r"^#define[^\n]*$", SPI_C, re.M),
        c_block(SPI_C, r"Jetson_SPI_t jetson_spi\s*="),
        c_block(SPI_C, r"static const uint16_t crc16_table"),
        c_block(SPI_C, r"static void compute_crc16"),
        c_block(SPI_C, r"static inline void process_received_byte"),
        HARNESS_MAIN,
    ])
    run = host_program(tmp_path_factory, source,
                       {"Arduino.h": "#include <stdint.h>\n#include <stdbool.h>\n", "Jetson_SPI.h": SPI_H})
    return lambda stream: run(*(f"{b:02x}" for b in stream))


def test_firmware_accepts_every_command_frame(firmware_parser):
    rng = random.Random(1)
    stream, expected = [0x00, 0xBC, 0x13], []  # leading junk incl. a lone start byte
    for command in eb.COMMANDS.values():
        data = [rng.randrange(256) for _ in range(command.data_length)]
        stream += eb.encode_frame(command, data)
        expected.append((command.id, *data))
    assert firmware_parser(stream) == expected


def test_firmware_rejects_corrupted_frames(firmware_parser):
    frame = eb.encode_frame(eb.COMMANDS["ESC_ARM_DISARM"], [0x01])
    for i in range(2, len(frame)):
        corrupted = list(frame)
        corrupted[i] ^= 0x01
        assert firmware_parser(corrupted) == [], f"bit flip in byte {i} accepted"


def test_read_padding_is_not_parsed_as_a_frame(firmware_parser):
    register = eb.REGISTERS["MOTOR_SPEEDS"]
    request = eb.encode_frame(eb.COMMANDS["READ_REGISTER"], [register.addr])
    stream = request + [0x00] * (eb.READ_PAD_BYTES + register.length)
    assert firmware_parser(stream) == [(eb.COMMANDS["READ_REGISTER"].id, register.addr)]


def test_firmware_accepts_motor_speed_frames_from_client(firmware_parser):
    channel_speeds = eb.percent_to_channel_speeds([100, 0, 50, 12.5])
    payload = [b for s in channel_speeds for b in (s >> 8, s & 0xFF)]
    stream = eb.encode_frame(eb.COMMANDS["MOTOR_SPEEDS"], payload)
    [(cmd, *data)] = firmware_parser(stream)
    assert cmd == eb.COMMANDS["MOTOR_SPEEDS"].id
    assert [data[2 * i] << 8 | data[2 * i + 1] for i in range(4)] == channel_speeds


# ---------------------------------------------------------------- firmware command watchdog on the host

WATCHDOG_PRELUDE = """
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
static uint32_t now_ms;
static uint32_t millis(void) { return now_ms; }
static struct { bool armed; bool debug_mode; } motors;
static uint16_t motor_speeds[4];
static bool motor_speeds_updated;
"""

WATCHDOG_MAIN = """
/* argv: <op><ms> with op a (arm), f (motor command, feeds), t (loop pass, no command).
   Each runs one loop() pass as main.cpp orders it; prints armed (0/1) per step. */
int main(int argc, char **argv) {
  for (int i = 1; i < argc; i++) {
    now_ms = (uint32_t) strtoul(argv[i] + 1, NULL, 0);
    if (argv[i][0] == 'a') { motors.armed = true; zero_motor_speeds(); }
    if (argv[i][0] == 'f' && motors.armed) { motor_speeds[0] = 500; motor_speeds_updated = true; }
    service_motor_cmd_watchdog();
    motor_speeds_updated = false;
    printf("%d %u\\n", motors.armed, motor_speeds[0]);
  }
  return 0;
}
"""


@pytest.fixture(scope="module")
def firmware_watchdog(tmp_path_factory):
    """Compile the firmware's own watchdog with 32-bit millis(), as on the SAMD21."""
    code = "\n".join([
        re.search(r"^const unsigned long MOTOR_CMD_TIMEOUT_MS[^\n]*$", MAIN, re.M).group(0),
        c_block(MAIN, r"void zero_motor_speeds\(void\)"),
        c_block(MAIN, r"void service_motor_cmd_watchdog\(void\)"),
    ]).replace("unsigned long", "uint32_t")
    return host_program(tmp_path_factory, WATCHDOG_PRELUDE + code + WATCHDOG_MAIN, {})


def test_loop_runs_the_watchdog_between_command_and_motor_update():
    loop = strip_comments(c_block(MAIN, r"void loop\(\)"))
    cmd = loop.index("process_spi_cmd();")
    watchdog = loop.index("service_motor_cmd_watchdog();")
    clear = loop.index("motor_speeds_updated = false")
    assert cmd < watchdog < clear


def test_watchdog_disarms_after_timeout_without_commands(firmware_watchdog):
    timeout = round(eb.MOTOR_CMD_TIMEOUT_S * 1000)
    steps = firmware_watchdog("a1000", "f1010", f"t{1010 + timeout}", f"t{1010 + timeout + 1}", "f2000")
    assert steps[:2] == [(1, 0), (1, 500)]
    assert steps[2] == (1, 500)                 # exactly the timeout: still armed
    assert steps[3] == (0, 0)                   # past it: disarmed and zeroed
    assert steps[4] == (0, 0)                   # speeds after a trip are ignored


def test_watchdog_streamed_commands_keep_it_armed_across_millis_wrap(firmware_watchdog):
    start = 2**32 - 1000
    ops = [f"a{start}"]
    for i in range(1, 200):  # a command every 20 ms, loop passes in between
        ops += [f"f{(start + 20 * i) % 2**32}", f"t{(start + 20 * i + 10) % 2**32}"]
    assert all(armed == 1 for armed, _ in firmware_watchdog(*ops))
    last = (start + 20 * 199) % 2**32
    tail = firmware_watchdog(*ops, f"t{last + 200}", f"t{last + 300}")
    assert tail[-2][0] == 1 and tail[-1] == (0, 0)


def test_hardware_watchdog_is_started_last_and_fed_only_by_the_loop():
    """It must stop being fed when loop() hangs, and must not trip during setup()."""
    code = strip_comments(MAIN)
    assert code.count("watchdog_init();") == code.count("watchdog_feed();") == 1
    assert re.search(r"\bwatchdog_init\(\);", c_block(code, r"void setup\(\)"))
    assert re.search(r"\bwatchdog_feed\(\);", c_block(code, r"void loop\(\)"))
    setup = c_block(code, r"void setup\(\)")
    assert all(setup.index(init) < setup.index("watchdog_init();")
               for init in ("jetson_spi_init();", "monitoring_init();", "motors_init();", "status_led_init();"))


# ---------------------------------------------------------------- motor pulse interrupt on the host

PULSE_PRELUDE = """
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#define PORTA 0
#define PORT_PA02 (1u << 2)
#define PORT_PA08 (1u << 8)
#define PORT_PA10 (1u << 10)
#define PORT_PA11 (1u << 11)
#define TCC_INTFLAG_OVF 1u
#define TCC_INTFLAG_MC0 2u
#define TCC_INTFLAG_MC1 4u
#define TCC_INTFLAG_MC2 8u
#define TCC_INTFLAG_MC3 16u
typedef union { struct { uint32_t OVF:1, MC0:1, MC1:1, MC2:1, MC3:1; } bit; uint32_t reg; } Flags;
static struct { Flags INTFLAG; } tcc0, *TCC0 = &tcc0;
static struct { bool armed; bool debug_mode; } motors = {true, false};
static uint32_t pins;
"""

PULSE_MAIN = """
/* argv: sets of interrupt flags raised together, one interrupt each.
   Prints the pins still high as motors 1-4, then the flags left pending. */
int main(int argc, char **argv) {
  for (int i = 1; i < argc; i++) {
    TCC0->INTFLAG.reg |= (uint32_t) strtoul(argv[i], NULL, 0);
    TCC0_Handler();
    printf("%d %d %d %d %u\\n", !!(pins & PORT_PA08), !!(pins & PORT_PA11), !!(pins & PORT_PA10),
           !!(pins & PORT_PA02), TCC0->INTFLAG.reg);
  }
  return 0;
}
"""


@pytest.fixture(scope="module")
def pulse_interrupt(tmp_path_factory):
    """Compile the firmware's own interrupt handler. Plain memory cannot do
    write-one-to-clear, so writes to those registers are rewritten."""
    code = c_block(strip_comments(MOTORS_C), r"void TCC0_Handler\(void\)")
    flags = "TCC0->INTFLAG.reg"
    code = re.sub(r"TCC0->INTFLAG\.reg\s*\|=\s*([^;]+);", rf"{flags} &= ~({flags} | (\1));", code)
    code = re.sub(r"TCC0->INTFLAG\.reg\s*=\s*([^;]+);", rf"{flags} &= ~(\1);", code)
    code = re.sub(r"PORT->Group\[PORTA\]\.OUTSET\.reg\s*=\s*([^;]+);", r"pins |= (\1);", code)
    code = re.sub(r"PORT->Group\[PORTA\]\.OUTCLR\.reg\s*=\s*([^;]+);", r"pins &= ~(\1);", code)
    return host_program(tmp_path_factory, PULSE_PRELUDE + code + PULSE_MAIN, {})


OVERFLOW, MATCH = 1, (2, 4, 8, 16)


@pytest.mark.parametrize("matches", [
    [sum(MATCH)],                               # all equal: arming, idle
    [MATCH[0] | MATCH[1], MATCH[2] | MATCH[3]],  # pairs: pure roll or pitch
    [MATCH[1] | MATCH[3], MATCH[0] | MATCH[2]],
    list(MATCH),
], ids=["all-equal", "pairs", "other-pairs", "all-different"])
def test_every_motor_pulse_ends_whatever_the_speeds(pulse_interrupt, matches):
    first, *rest = pulse_interrupt(*(str(flags) for flags in [OVERFLOW, *matches]))
    assert first == (1, 1, 1, 1, 0)
    assert rest[-1] == (0, 0, 0, 0, 0)
