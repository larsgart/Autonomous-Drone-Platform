"""
Print the CRC-16 lookup table for the ESC bridge firmware
(crc16_table in Seeed_XIAO/Jetson_ESC_Bridge/lib/Jetson_SPI/Jetson_SPI.c):
    python3 tools/gen_crc_table.py

Only needed if the CRC polynomial changes; tests/test_esc_bridge_contract.py
checks the firmware table against generate_crc_table(esc_bridge.CRC_POLY).
"""

import os
import sys


def generate_crc_table(poly: int) -> list[int]:
    """256-entry lookup table for an MSB-first (non-reflected) CRC-16."""
    table = []
    for byte in range(256):
        remainder = byte << 8
        for _ in range(8):
            remainder = ((remainder << 1) ^ poly) & 0xFFFF if remainder & 0x8000 else (remainder << 1) & 0xFFFF
        table.append(remainder)
    return table


def main() -> None:
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    from models.esc_bridge import CRC_POLY

    table = generate_crc_table(CRC_POLY)
    print("static const uint16_t crc16_table[256] = {")
    for i in range(0, 256, 8):
        print("    " + ", ".join(f"0x{v:04X}" for v in table[i:i + 8]) + ",")
    print("};")


if __name__ == "__main__":
    main()
