#!/usr/bin/env python3
"""Create or check an image of the EEPROM flash area (0x080C0000, 256 KB).

Writes configuration values as the firmware's EEPROM file system does
(lib/Persistent_Data/persistent_data_file.h): one node per value on page 0,
the rest erased (0xFF). Used by the Renode start-up test to give the
emulated sensor a configuration, e.g. a GNSS type.

    python3 scripts/make_eeprom_image.py --defaults -o eeprom.bin GNSS_CONFIGURATION=1
    python3 scripts/make_eeprom_image.py --check eeprom.bin

Values are stored as 32-bit floats, as write_EEPROM_value() does.
--defaults writes every parameter of PERSISTENT_DATA (persistent_data.cpp)
with its default value first: otherwise the firmware writes the missing
ones at start-up, and Renode's flash controller does not complete
interrupt-driven programming (ASSERT in FLASH_write()).
"""

import argparse
import re
import struct
import sys
from pathlib import Path

SW_STM32_DIR = Path(__file__).resolve().parent.parent
PERSISTENT_DATA = SW_STM32_DIR / "lib" / "Persistent_Data"
AREA_BYTES = 0x40000   # PAGE_0_HEAD 0x080C0000 .. PAGE_1_HEAD + PAGE_SIZE_BYTES
PAGE_BYTES = 0x20000


def crc_table():
    text = (PERSISTENT_DATA / "CRC16_table.cpp").read_text()
    body = text[text.index("CRCtable[]"):]
    table = [int(x, 16) for x in re.findall(r"0x[0-9a-fA-F]{4}", body[:body.index("}")])]
    assert len(table) == 256, len(table)
    return table


TABLE = crc_table()


def crc16(value, crc):
    """CRC16() of CRC16.h: uses the low byte of value only"""
    carry = ((crc >> 8) ^ value) & 0xFF
    return ((crc << 8) ^ TABLE[carry]) & 0xFFFF


def crc16_block(halfwords):
    crc = 0
    for h in halfwords:
        crc = crc16(h, crc)
    return crc


def parameter_ids():
    """EEPROM_PARAMETER_ID names from persistent_data.h"""
    text = (PERSISTENT_DATA / "persistent_data.h").read_text()
    body = re.search(r"enum\s+EEPROM_PARAMETER_ID\s*\{(.*?)\}", text, re.S).group(1)
    ids, value = {}, -1
    for item in re.sub(r"//[^\n]*|/\*.*?\*/", "", body, flags=re.S).split(","):
        item = item.strip()
        if not item:
            continue
        name, _, explicit = item.partition("=")
        value = int(explicit, 0) if explicit.strip() else value + 1
        ids[name.strip()] = value
    return ids


def parameter_defaults():
    """(name, default value) of PERSISTENT_DATA in persistent_data.cpp"""
    text = (PERSISTENT_DATA / "persistent_data.cpp").read_text()
    body = text[text.index("PERSISTENT_DATA[]"):]
    body = body[:body.index("};")]
    entries = re.findall(r'\{\s*(\w+)\s*,\s*"[^"]*"\s*,\s*(?:true|false)\s*,\s*([-+0-9.eE]+)f?\s*,', body)
    assert entries, "PERSISTENT_DATA not found"
    return [(name, float(value)) for name, value in entries]


def float_node(node_id, value):
    data = struct.pack("<f", value)
    size = 2  # node word + one data word
    crc = crc16_block(struct.unpack("<2H", data))
    crc = crc16((node_id + (size << 8)) & 0xFFFF, crc)
    return struct.pack("<BBH", node_id, size, crc) + data


def nodes(page):
    """(id, words, valid) of the nodes on one page"""
    words = struct.unpack(f"<{len(page) // 4}I", page)
    i = 0
    while i < len(words):
        node_id, size, check = words[i] & 0xFF, (words[i] >> 8) & 0xFF, words[i] >> 16
        if size in (0, 0xFF):
            return
        data = words[i + 1:i + size]
        complete = i + size <= len(words)  # a node must not run past the page end
        if size == 1:  # direct 8 bit: datum | folded crc << 8
            crc = crc16(check & 0xFF, 0)
            crc = crc16((node_id + (size << 8)) & 0xFFFF, crc)
            valid = (check >> 8) == ((crc ^ (crc >> 8)) & 0xFF)
        else:
            halfwords = []
            for w in data:
                halfwords += [w & 0xFFFF, w >> 16]
            valid = complete and check == crc16((node_id + (size << 8)) & 0xFFFF, crc16_block(halfwords))
        yield node_id, ([check & 0xFF] if size == 1 else list(data)), valid
        i += size


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("values", nargs="*", metavar="NAME=VALUE", help="e.g. GNSS_CONFIGURATION=1")
    ap.add_argument("--defaults", action="store_true",
                    help="write all parameters with their default values first")
    ap.add_argument("-o", "--output", type=Path)
    ap.add_argument("--check", type=Path, help="check the nodes of an existing image")
    args = ap.parse_args(argv)

    if args.check:
        image = args.check.read_bytes()
        if len(image) != AREA_BYTES:
            print(f"ERROR: {len(image)} bytes, the EEPROM area has {AREA_BYTES}")
            return 1
        bad = 0
        for page in range(len(image) // PAGE_BYTES):
            found = list(nodes(image[page * PAGE_BYTES:(page + 1) * PAGE_BYTES]))
            bad += sum(1 for *_, valid in found if not valid)
            print(f"page {page}: {len(found)} nodes, {sum(1 for *_, v in found if not v)} with a wrong checksum")
        return 1 if bad else 0

    if not args.output:
        ap.error("--output or --check required")
    ids = parameter_ids()
    values = dict(parameter_defaults()) if args.defaults else {}
    for item in args.values:
        name, _, value = item.partition("=")
        if name not in ids:
            ap.error(f"unknown parameter {name}")
        values[name] = float(value)
    image = b"".join(float_node(ids[name], value) for name, value in values.items())
    args.output.write_bytes(image + b"\xff" * (AREA_BYTES - len(image)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
