#!/usr/bin/env python3
"""Check the worst-case stack usage of tasks against their stack size.

Reads the call graph files (*.ci) that GCC writes with
-fcallgraph-info=su (ci_build.py --callgraph) and adds up the frames along
the deepest call chain from each task's entry function. The task's stack
size comes from the size of its stack buffer in the ELF file.

    python3 scripts/check_stack_usage.py Release [--elf Release/sw_sensor.elf]

Exit status 1 if a task needs more than its stack minus --reserve bytes,
2 if the input is incomplete (no call graph, unknown entry function).

Limits of the analysis, see also README.md:
- Calls through function pointers and virtual functions are not in the
  call graph. The FatFs disk driver calls are added from INDIRECT_CALLS;
  other indirect calls are listed, their callees are not counted.
- Functions without a call graph (libc, libgcc, precompiled libraries)
  count as 0 bytes and are listed. The reserve covers them.
- Recursion is cut at the first repeated function and reported.
"""

import argparse
import re
import subprocess
import sys
from pathlib import Path

PREFIX = "arm-none-eabi-"

# Task entry function -> stack buffer (symbol name in the ELF file).
# Add a task here to check it, too.
TASKS = {
    "_Z20uSD_handler_runnablePv": "uSD_stack_buffer",  # uSD_handler.cpp
}

# Indirect calls the call graph cannot see: caller -> possible callees.
# FatFs reaches the SD card driver through the Diskio_drvTypeDef table
# (FATFS/Target/sd_diskio.c).
INDIRECT_CALLS = {
    "disk_initialize": ["SD_initialize"],
    "disk_status": ["SD_status"],
    "disk_read": ["SD_read"],
    "disk_write": ["SD_write"],
    "disk_ioctl": ["SD_ioctl"],
}

# Stacked on the task stack on top of the deepest frame:
# exception entry with FPU context (26 words + alignment word) and the
# FreeRTOS context switch (s16-s31, r1, r4-r11, r14), see port.c.
CONTEXT_BYTES = 27 * 4 + 26 * 4

NODE = re.compile(r'node: \{ title: "([^"]+)" label: "([^"]*)"')
EDGE = re.compile(r'edge: \{ sourcename: "([^"]+)" targetname: "([^"]+)"')
SIZE = re.compile(r"\\n(\d+) bytes \((static|dynamic|dynamic,bounded)\)")


def short(title):
    """'../FATFS/Target/sd_diskio.c:SD_read' -> 'SD_read'"""
    return title.rsplit(":", 1)[-1]


class CallGraph:
    def __init__(self):
        self.size = {}      # title -> bytes, None if unknown
        self.kind = {}      # title -> static / dynamic / dynamic,bounded
        self.label = {}     # title -> readable name
        self.calls = {}     # title -> set of titles
        self.by_name = {}   # short name -> titles that have a size

    def read(self, text):
        for title, label in NODE.findall(text):
            m = SIZE.search(label)
            self.label.setdefault(title, label.split("\\n")[0])
            if m:
                self.size[title] = int(m.group(1))
                self.kind[title] = m.group(2)
                self.label[title] = label.split("\\n")[0]
                self.by_name.setdefault(short(title), set()).add(title)
            else:
                self.size.setdefault(title, None)
        for src, dst in EDGE.findall(text):
            self.calls.setdefault(src, set()).add(dst)

    def finish(self):
        # A call can name a title without a frame size while the definition
        # has another title: weak functions get the file name as prefix, and
        # the complete-object constructor/destructor (C1/D1) is an alias of
        # the base one (C2/D2). Link such a title to its definition: the one
        # in the same file (inline functions are emitted per file), else the
        # only one. Such titles may appear only as a call target.
        for callees in list(self.calls.values()):
            for title in callees:
                self.size.setdefault(title, None)
        for title, size in list(self.size.items()):
            if size is not None or title == "__indirect_call":
                continue
            name = short(title)
            prefix = title[:-len(name)]
            for candidate in (name, re.sub(r"([CD])1E", r"\g<1>2E", name)):
                defs = self.by_name.get(candidate, set())
                same_file = {d for d in defs if d == prefix + candidate}
                if same_file:
                    defs = same_file
                if len(defs) == 1:
                    self.calls.setdefault(title, set()).update(defs)
                    self.size[title] = 0
                    break
        for caller, callees in INDIRECT_CALLS.items():
            for title in self.by_name.get(caller, ()):
                for callee in callees:
                    self.calls.setdefault(title, set()).update(self.by_name.get(callee, ()))

    def worst(self, entry):
        """Deepest call chain from entry: (bytes, [titles], notes)"""
        memo = {}
        notes = {"unknown": set(), "indirect": set(), "recursion": set(), "dynamic": set()}

        def visit(title, active):
            if title in active:
                notes["recursion"].add(self.label.get(title, title))
                return 0, []
            if title in memo:
                return memo[title]
            own = self.size.get(title)
            if own is None:
                if title == "__indirect_call":
                    return 0, []
                notes["unknown"].add(self.label.get(title, title))
                own = 0
            if self.kind.get(title, "static") != "static":
                notes["dynamic"].add(self.label[title])
            best = (0, [])
            for callee in self.calls.get(title, ()):
                if callee == "__indirect_call" and short(title) not in INDIRECT_CALLS:
                    notes["indirect"].add(self.label.get(title, title))
                r = visit(callee, active | {title})
                if r[0] > best[0]:
                    best = r
            result = (own + best[0], [title] + best[1])
            if not (active & set(result[1])):
                memo[title] = result
            return result

        total, chain = visit(entry, frozenset())
        return total, chain, notes


def symbol_sizes(elf, names):
    out = subprocess.run([PREFIX + "nm", "-S", "-C", "--defined-only", str(elf)],
                         capture_output=True, text=True, check=True).stdout
    sizes = {}
    for line in out.splitlines():
        parts = line.split(maxsplit=3)
        if len(parts) == 4 and parts[3] in names:
            sizes[parts[3]] = int(parts[1], 16)
    return sizes


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("build_dir", type=Path, help="build directory with the *.ci files")
    ap.add_argument("--elf", type=Path, help="default: <build_dir>/sw_sensor.elf")
    ap.add_argument("--reserve", type=int, default=512,
                    help="bytes that must stay free on each stack (default: 512)")
    ap.add_argument("--stack-size", action="append", default=[], metavar="SYMBOL=BYTES",
                    help="stack size instead of reading it from the ELF file")
    args = ap.parse_args(argv)

    files = sorted(args.build_dir.rglob("*.ci"))
    if not files:
        print(f"ERROR: no *.ci files in {args.build_dir} - build with ci_build.py --callgraph")
        return 2
    graph = CallGraph()
    for f in files:
        graph.read(f.read_text(errors="replace"))
    graph.finish()

    sizes = {k: int(v) for k, v in (x.split("=", 1) for x in args.stack_size)}
    missing = [s for s in TASKS.values() if s not in sizes]
    if missing:
        sizes.update(symbol_sizes(args.elf or args.build_dir / "sw_sensor.elf", missing))

    status = 0
    for entry, buffer in TASKS.items():
        if entry not in graph.size or buffer not in sizes:
            print(f"ERROR: {entry if entry not in graph.size else buffer} not found")
            status = max(status, 2)
            continue
        frames, chain, notes = graph.worst(entry)
        need = frames + CONTEXT_BYTES
        have = sizes[buffer]
        ok = need + args.reserve <= have
        print(f"{'OK' if ok else 'ERROR'}: {graph.label[entry]}: worst case {need} bytes "
              f"({frames} frames + {CONTEXT_BYTES} context) of {have} ({buffer}), "
              f"{have - need} free, reserve {args.reserve}")
        for title in chain:
            print(f"  {graph.size.get(title) or 0:6}  {graph.label.get(title, title)}")
        for key, text in (("recursion", "recursion cut at"),
                          ("dynamic", "dynamic frame size (alloca/VLA) in"),
                          ("indirect", "indirect calls not followed in"),
                          ("unknown", "no stack information for")):
            if notes[key]:
                print(f"  note: {text}: " + ", ".join(sorted(notes[key])))
        if not ok:
            status = max(status, 1)
    return status


if __name__ == "__main__":
    sys.exit(main())
