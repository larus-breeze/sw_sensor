"""Tests for scripts/make_eeprom_image.py and the checks of
scripts/renode_smoke_test.py. They do not need Renode."""

import os
import struct
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, os.environ.get("SW_STM32_SCRIPTS",
                                  str(Path(__file__).resolve().parents[2] / "scripts")))
import make_eeprom_image as mei  # noqa: E402
import renode_smoke_test as rst  # noqa: E402


class EepromImage(unittest.TestCase):
    def test_crc_matches_the_firmware(self):
        # GNSS_CONFIGURATION (id 40) = 1.0f as the firmware wrote it on a sensor
        self.assertEqual(mei.float_node(40, 1.0).hex(), "2802f2be0000803f")

    def test_parameters_from_the_sources(self):
        ids = mei.parameter_ids()
        self.assertEqual(ids["GNSS_CONFIGURATION"], 40)
        defaults = dict(mei.parameter_defaults())
        self.assertEqual(defaults["GNSS_CONFIGURATION"], 1.0)
        self.assertEqual(defaults["PITOT_SPAN"], 1.0)
        self.assertTrue(set(defaults) <= set(ids))

    def write(self, *args):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        path = Path(tmp.name, "eeprom.bin")
        self.assertEqual(mei.main(["-o", str(path), *args]), 0)
        return path, path.read_bytes()

    def test_image_with_defaults_and_override(self):
        path, image = self.write("--defaults", "GNSS_CONFIGURATION=4")
        self.assertEqual(len(image), mei.AREA_BYTES)
        found = {}
        for node_id, data, valid in mei.nodes(image[:mei.PAGE_BYTES]):
            self.assertTrue(valid, node_id)
            found[node_id] = data
        self.assertEqual(len(found), len(mei.parameter_defaults()))
        self.assertEqual(struct.unpack("<f", struct.pack("<I", found[40][0]))[0], 4.0)
        self.assertEqual(image[mei.PAGE_BYTES:], b"\xff" * mei.PAGE_BYTES)  # page 1 erased
        self.assertEqual(mei.main(["--check", str(path)]), 0)

    def test_check_finds_a_wrong_checksum(self):
        path, image = self.write("GNSS_CONFIGURATION=1")
        path.write_bytes(image[:4] + b"\x00\x00\x00\x40" + image[8:])  # value changed, CRC not
        self.assertEqual(mei.main(["--check", str(path)]), 1)

    def test_check_rejects_an_image_of_the_wrong_size(self):
        path, image = self.write("GNSS_CONFIGURATION=1")
        for size in (0, mei.PAGE_BYTES, mei.AREA_BYTES - 4):
            path.write_bytes(image[:size])
            self.assertEqual(mei.main(["--check", str(path)]), 1, size)

    def test_node_running_past_the_page_end_is_invalid(self):
        # header says 3 words, only 1 data word follows; the checksum is the
        # one of that word, so without the length check the node looks valid
        data = struct.pack("<f", 1.0)
        crc = mei.crc16_block(struct.unpack("<2H", data))
        crc = mei.crc16((40 + (3 << 8)) & 0xFFFF, crc)
        truncated = struct.pack("<BBH", 40, 3, crc) + data
        self.assertEqual([valid for *_, valid in mei.nodes(truncated)], [False])

    def test_unknown_parameter(self):
        with self.assertRaises(SystemExit):
            mei.main(["-o", os.devnull, "NO_SUCH_PARAMETER=1"])


def crash_report(file, task, line=0):
    c = bytearray(rst.CRASH_BYTES)
    struct.pack_into("<I", c, 0, rst.CRASH_MAGIC)
    struct.pack_into("<I", c, rst.CRASH_LINE, line)
    c[rst.CRASH_FILE:rst.CRASH_FILE + len(file)] = file.encode()
    c[rst.CRASH_TASK:rst.CRASH_TASK + len(task)] = task.encode()
    return bytes(c)


def values(**changes):
    v = {"CFSR": 0, "HFSR": 0, "MMFAR": 0, "BFAR": 0, "ticks": 2500,
         "GNSS_task": 0x1000D5A0, "crash": bytes(rst.CRASH_BYTES), "PC": "vApplicationIdleHook"}
    v.update(changes)
    return v


class SmokeTestChecks(unittest.TestCase):
    def test_ok(self):
        self.assertEqual(rst.check(values(), 1000), ([], []))

    def test_mpu_fault_of_334(self):
        errors, _ = rst.check(values(CFSR=0x82, MMFAR=0x20018AC0,
                                     crash=crash_report("EXCEPTION", "USART3")), 1000)
        self.assertEqual(len(errors), 2)
        self.assertIn("MMFAR 0x20018ac0", errors[0])
        self.assertIn("EXCEPTION:0 task USART3", errors[1])

    def test_hard_fault(self):
        self.assertEqual(len(rst.check(values(HFSR=0x40000000), 1000)[0]), 1)

    def test_watchdog(self):
        errors, _ = rst.check(values(crash=crash_report("WATCHDOG", "uSD")), 1000)
        self.assertEqual(len(errors), 1)

    def test_scheduler_and_gnss_task(self):
        errors, _ = rst.check(values(ticks=10, GNSS_task=0), 1000)
        self.assertEqual(len(errors), 2)

    def test_assert_of_a_missing_peripheral_is_a_note(self):
        errors, notes = rst.check(values(crash=crash_report("../Drivers/Custom/uart6.cpp", "BT_HM19", 77)), 1000)
        self.assertEqual(errors, [])
        self.assertEqual(notes, ["crash report: ../Drivers/Custom/uart6.cpp:77 task BT_HM19"])

    def test_parse_renode_output(self):
        out = "\n".join([
            f"{rst.MARK}CFSR", "0x00000082", f"{rst.MARK}ticks", "0x00000254",
            f"{rst.MARK}crash", "[", "0x53, 0x41, 0x52, 0x43, " + "0x00, " * 116, "]",
            f"{rst.MARK}PC", "_ZL5fnv1aPKvjm", f"{rst.MARK}end"])
        v = rst.parse(out, ["CFSR", "ticks"])
        self.assertEqual((v["CFSR"], v["ticks"], v["PC"]), (0x82, 0x254, "_ZL5fnv1aPKvjm"))
        self.assertEqual(struct.unpack_from("<I", v["crash"])[0], rst.CRASH_MAGIC)


if __name__ == "__main__":
    unittest.main()
