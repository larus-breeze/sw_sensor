#!/usr/bin/env python3
"""Start the firmware in the Renode emulator and check that it runs.

    python3 scripts/renode_smoke_test.py --renode ~/renode/renode Release/sw_sensor.elf

Loads the ELF file and an EEPROM image with the default configuration and
GNSS type M9N (make_eeprom_image.py), runs it for a few seconds of emulated
time and fails if
- a fault was raised (CFSR or HFSR set, e.g. an MPU violation as in
  larus-breeze/sw_sensor#334),
- the scheduler did not run (FreeRTOS tick count too low),
- the GNSS task was not created (then the test would miss the tasks
  started by the communicator),
- a crash report of an exception or the watchdog was saved.

Renode does not emulate the GNSS receiver, the SD card, the sensors and
the Bluetooth module; assertions in their drivers are only reported.
"""

import argparse
import re
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPTS))
import make_eeprom_image  # noqa: E402

PLATFORM = SCRIPTS.parent / "tests" / "renode" / "larus.repl"
EEPROM_AREA = 0x080C0000
CFSR, HFSR, MMFAR, BFAR = 0xE000ED28, 0xE000ED2C, 0xE000ED34, 0xE000ED38
MARK = "SMOKE_TEST_"  # prefix of the echo lines that label Renode's output
CRASH_MAGIC = 0x43524153  # CRASH_REPORT_MAGIC, uSD_helpers.cpp
# crash_report_t (uSD_helpers.cpp): magic, firmware_id, user_initiated,
# reason[40], line, file[48], task[configMAX_TASK_NAME_LEN]
CRASH_LINE, CRASH_FILE, CRASH_TASK, CRASH_BYTES = 52, 56, 104, 120


def symbols(elf, nm):
    """address of every data symbol with a size (mangled names)"""
    out = subprocess.run([nm, "-S", "--defined-only", str(elf)],
                         capture_output=True, text=True, check=True).stdout
    syms = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 4:
            syms[parts[3]] = int(parts[0], 16)
    return syms


def find(syms, *names):
    for name in names:
        if name in syms:
            return syms[name]
    raise SystemExit(f"ERROR: none of {names} in the ELF file")


def run(args):
    syms = symbols(args.elf, args.nm)
    reads = {
        "CFSR": CFSR, "HFSR": HFSR, "MMFAR": MMFAR, "BFAR": BFAR,
        "ticks": find(syms, "xTickCount"),
        "GNSS_task": find(syms, "_ZL14USART3_task_Id", "USART3_task_Id"),
    }
    crash = find(syms, "_ZL12crash_report", "crash_report")

    with tempfile.TemporaryDirectory() as tmp:
        eeprom = Path(tmp, "eeprom.bin")
        make_eeprom_image.main(["--defaults", "-o", str(eeprom), f"GNSS_CONFIGURATION={args.gnss}"])
        # paths in double quotes: an @path ends at the first space
        script = [
            'mach create "larus"',
            f'machine LoadPlatformDescription "{PLATFORM}"',
            f'sysbus LoadELF "{Path(args.elf).resolve()}"',
            f'sysbus LoadBinary "{eeprom}" {EEPROM_AREA:#x}',
            "logLevel 3",
            f'emulation RunFor "{args.seconds // 3600:02d}:{args.seconds // 60 % 60:02d}:{args.seconds % 60:02d}"',
        ]
        for name, address in reads.items():
            script += [f"echo \"{MARK}{name}\"", f"sysbus ReadDoubleWord {address:#x}"]
        script += [f"echo \"{MARK}crash\"", f"sysbus ReadBytes {crash:#x} {CRASH_BYTES}",
                   f"echo \"{MARK}PC\"", "sysbus FindSymbolAt `cpu PC`", f"echo \"{MARK}end\"", "quit"]
        resc = Path(tmp, "smoke_test.resc")
        resc.write_text("\n".join(script) + "\n")
        r = subprocess.run([args.renode, "--disable-gui", "--console", "-e", f'include "{resc}"'],
                           capture_output=True, text=True, timeout=args.timeout)
    out = re.sub(r"\x1b\[[0-9;]*m", "", r.stdout + r.stderr)
    if f"{MARK}end" not in out:
        print(out[-3000:])
        raise SystemExit("ERROR: Renode did not complete the script")
    return out, reads


def parse(out, names):
    values, current = {}, None
    for line in out.splitlines():
        line = line.strip()
        if line.startswith(MARK):
            current = line[len(MARK):]
            values[current] = []
        elif current and line and not line.startswith("("):
            values[current].append(line)
    result = {n: int(values[n][0], 16) for n in names}
    hexbytes = re.findall(r"0x([0-9A-Fa-f]{2})\b", " ".join(values["crash"]))
    result["crash"] = bytes(int(b, 16) for b in hexbytes)
    result["PC"] = values["PC"][0] if values.get("PC") else "?"
    return result


def check(v, min_ticks):
    errors, notes = [], []
    if v["CFSR"] or v["HFSR"]:
        errors.append(f"fault: CFSR {v['CFSR']:#010x} HFSR {v['HFSR']:#010x} "
                      f"MMFAR {v['MMFAR']:#010x} BFAR {v['BFAR']:#010x}")
    if v["ticks"] < min_ticks:
        errors.append(f"scheduler: tick count {v['ticks']} < {min_ticks}")
    if not v["GNSS_task"]:
        errors.append("the GNSS task (USART3) was not created")
    c = v["crash"]
    if len(c) == CRASH_BYTES and struct.unpack_from("<I", c)[0] == CRASH_MAGIC:
        text = lambda o, n: c[o:o + n].split(b"\0")[0].decode(errors="replace")
        report = (f"crash report: {text(CRASH_FILE, 48)}:{struct.unpack_from('<I', c, CRASH_LINE)[0]} "
                  f"task {text(CRASH_TASK, 16)}")
        (errors if text(CRASH_FILE, 48) in ("EXCEPTION", "WATCHDOG") else notes).append(report)
    return errors, notes


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("elf")
    ap.add_argument("--renode", default="renode", help="Renode executable")
    ap.add_argument("--nm", default="arm-none-eabi-nm")
    ap.add_argument("--seconds", type=int, default=6, help="emulated run time")
    ap.add_argument("--gnss", type=int, default=1, help="GNSS_CONFIGURATION (1 = M9N)")
    ap.add_argument("--min-ticks", type=int, default=1000)
    ap.add_argument("--timeout", type=int, default=600, help="wall clock limit in seconds")
    args = ap.parse_args(argv)

    out, reads = run(args)
    v = parse(out, reads)
    errors, notes = check(v, args.min_ticks)
    print(f"{'ERROR' if errors else 'OK'}: {args.seconds} s emulated, tick count {v['ticks']}, "
          f"GNSS task {'created' if v['GNSS_task'] else 'missing'}, CFSR {v['CFSR']:#x}, "
          f"HFSR {v['HFSR']:#x}, PC in {v['PC']}")
    for e in errors:
        print("  ERROR:", e)
    for n in notes:
        print("  note:", n, "(peripheral not emulated?)")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
