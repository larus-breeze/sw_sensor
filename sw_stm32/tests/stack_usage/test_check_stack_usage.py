"""Tests for scripts/check_stack_usage.py with hand-written call graphs.

The frame sizes of the uSD task cases are those gcc 14.3 reported for
master c97e4ea (before and after the fix for #331).
"""

import contextlib
import io
import os
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, os.environ.get("SW_STM32_SCRIPTS",
                                  str(Path(__file__).resolve().parents[2] / "scripts")))
import check_stack_usage as csu  # noqa: E402

ENTRY = "_Z20uSD_handler_runnablePv"
CONTEXT = csu.CONTEXT_BYTES


def node(title, size=None, label=None, kind="static"):
    label = label or title.rsplit(":", 1)[-1]
    text = f"{label}\\nfile.c:1:1"
    if size is not None:
        text += f"\\n{size} bytes ({kind})"
    return f'node: {{ title: "{title}" label: "{text}" }}\n'


def edge(src, dst):
    return f'edge: {{ sourcename: "{src}" targetname: "{dst}" label: "file.c:2:3" }}\n'


def chain(*frames):
    """Call graph of one file: frames[0] calls frames[1] calls ..."""
    text = "graph: { title: \"file.c\"\n"
    for name, size in frames:
        text += node(name, size)
    for (a, _), (b, _) in zip(frames, frames[1:]):
        text += edge(a, b)
    return text + "}\n"


class CheckStackUsage(unittest.TestCase):

    def run_check(self, files, stack=8192, reserve=512):
        with tempfile.TemporaryDirectory() as d:
            for i, text in enumerate(files):
                Path(d, f"f{i}.c.ci").write_text(text)
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                status = csu.main([d, "--stack-size", f"uSD_stack_buffer={stack}",
                                   "--reserve", str(reserve)])
            return status, out.getvalue()

    def test_fits(self):
        status, out = self.run_check([chain((ENTRY, 1000), ("f_open", 600))])
        self.assertEqual(status, 0, out)
        self.assertIn(f"worst case {1600 + CONTEXT} bytes", out)

    def test_overflow_fails(self):
        status, out = self.run_check([chain((ENTRY, 5000), ("read_init_file", 3000))])
        self.assertEqual(status, 1, out)
        self.assertIn("ERROR", out)

    def test_reserve_counts(self):
        need = 7000 + CONTEXT
        self.assertEqual(self.run_check([chain((ENTRY, 7000))], reserve=8192 - need)[0], 0)
        self.assertEqual(self.run_check([chain((ENTRY, 7000))], reserve=8192 - need + 4)[0], 1)

    def test_deepest_branch_counts(self):
        text = chain((ENTRY, 100), ("small", 50))
        text += node("big", 7900) + edge(ENTRY, "big")
        status, out = self.run_check([text])
        self.assertEqual(status, 1, out)
        self.assertIn("big", out)

    def test_global_callee_from_other_file(self):
        caller = chain((ENTRY, 4000)) + node("helper") + edge(ENTRY, "helper")
        callee = chain(("helper", 4000))
        self.assertEqual(self.run_check([caller, callee])[0], 1)

    def test_static_functions_are_per_file(self):
        # same static name in two files: only the one in the task's file is called
        a = chain((ENTRY, 100), ("a.c:helper", 100))
        b = chain(("b.c:helper", 8000))
        self.assertEqual(self.run_check([a, b])[0], 0)

    def test_sd_driver_through_function_pointer(self):
        # disk_read calls SD_read through the FatFs driver table
        fatfs = chain((ENTRY, 7000), ("disk_read", 8)) + node("__indirect_call") \
            + edge("disk_read", "__indirect_call")
        driver = chain(("sd_diskio.c:SD_read", 600))
        status, out = self.run_check([fatfs, driver])
        self.assertEqual(status, 1, out)
        self.assertIn("SD_read", out)

    def test_other_indirect_calls_are_listed(self):
        text = chain((ENTRY, 100), ("write_block", 32)) + node("__indirect_call") \
            + edge("write_block", "__indirect_call")
        status, out = self.run_check([text])
        self.assertEqual(status, 0, out)
        self.assertIn("indirect calls not followed in: write_block", out)

    def test_weak_definition_is_found(self):
        # a weak function's definition is titled with its file name
        caller = chain((ENTRY, 100)) + node("BSP_SD_GetCardState") + edge(ENTRY, "BSP_SD_GetCardState")
        weak = chain(("bsp_driver_sd.c:BSP_SD_GetCardState", 8000))
        status, out = self.run_check([caller, weak])
        self.assertEqual(status, 1, out)
        self.assertNotIn("no stack information", out)

    def test_constructor_alias_is_found(self):
        # calls name the C1 constructor, gcc emits the C2 one with the frame
        # (the C1 title appears only as a call target, without a node)
        caller = chain((ENTRY, 100)) + edge(ENTRY, "x.cpp:_ZN1AC1Ev")
        ctor = chain(("x.cpp:_ZN1AC2Ev", 8000))
        self.assertEqual(self.run_check([caller, ctor])[0], 1)

    def test_inline_function_of_the_same_file(self):
        # inline functions are emitted in every file that uses them
        a = chain((ENTRY, 100)) + node("a.cpp:_ZN4LockC1Ev") + edge(ENTRY, "a.cpp:_ZN4LockC1Ev") \
            + node("a.cpp:_ZN4LockC2Ev", 8000)
        b = chain(("b.cpp:_ZN4LockC2Ev", 16))
        self.assertEqual(self.run_check([a, b])[0], 1)

    def test_recursion_terminates(self):
        text = chain((ENTRY, 100), ("a", 100), ("b", 100)) + edge("b", "a")
        status, out = self.run_check([text])
        self.assertEqual(status, 0, out)
        self.assertIn("recursion cut at", out)

    def test_unknown_functions_are_listed(self):
        text = chain((ENTRY, 100)) + node("memcpy") + edge(ENTRY, "memcpy")
        status, out = self.run_check([text])
        self.assertEqual(status, 0, out)
        self.assertIn("no stack information for: memcpy", out)

    def test_dynamic_frames_are_listed(self):
        text = "graph: {\n" + node(ENTRY, 100, kind="dynamic") + "}\n"
        self.assertIn("dynamic frame size", self.run_check([text])[1])

    def test_missing_call_graph(self):
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(csu.main([d, "--stack-size", "uSD_stack_buffer=8192"]), 2)

    def test_missing_entry(self):
        self.assertEqual(self.run_check([chain(("other_task", 100))])[0], 2)

    # The two worst paths of #331, frame sizes from master c97e4ea.
    SD = [("disk_read", 8), ("sd_diskio.c:SD_read", 56), ("BSP_SD_GetCardState", 8),
          ("osMessageGet", 56), ("MPU_xQueueReceive", 16), ("xQueueReceive", 56),
          ("prvTraceStoreKernelCall", 48), ("prvTraceGetDTS", 32)]
    FOPEN = [("f_open", 632), ("follow_path", 48), ("dir_find", 64), ("move_window", 24)]

    def task(self, runnable, path):
        frames = [(ENTRY, runnable)] + path + self.FOPEN
        text = chain(*frames) + node("__indirect_call") + edge("move_window", "disk_read")
        return text + chain(*self.SD)

    def test_issue_331_boot_path_before_fix(self):
        status, out = self.run_check([self.task(4544, [("read_init_file", 3200),
                                                       ("ASCII_file_reader", 24)])])
        self.assertEqual(status, 1, out)

    def test_issue_331_update_path_before_fix(self):
        status, out = self.run_check([self.task(4544, [("read_software_update", 2768),
                                                       ("delete_installed_firmware_images", 8),
                                                       ("delete_installed_firmware_images_locked", 2448)])])
        self.assertEqual(status, 1, out)

    def test_issue_331_after_fix(self):
        status, out = self.run_check([self.task(352, [("read_init_file", 3200),
                                                      ("ASCII_file_reader", 24)])])
        self.assertEqual(status, 0, out)


if __name__ == "__main__":
    unittest.main()
