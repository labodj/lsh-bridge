"""Exercise the GCC report format and the failure seen with preallocated queues."""

import tempfile
import unittest
from pathlib import Path

from check_stack_usage import check


class StackUsageTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.directory = Path(tmp.name)
        self.report = self.directory / "firmware.elf.ltrans0.ltrans.su"

    def test_requires_link_time_reports(self):
        with self.assertRaisesRegex(ValueError, "Missing"):
            check(self.directory)

    def test_inlined_and_separate_frames(self):
        self.report.write_text(
            "src/main.cpp:25:6:loop\t368\tstatic\n"
            "src/Homie/Boot/BootNormal.cpp:537:6:loop\t560\tstatic\n"
            "src/Homie/ConfigJson.ipp:44:7:getSafeConfigFile.isra\t1056\tstatic\n",
            encoding="utf-8",
        )
        check(self.directory)
        other = self.directory / "firmware.elf.ltrans1.ltrans.su"
        for frame, error in (
            ("lsh_bridge.cpp:1:6:loop.constprop\t720\tstatic", "Bridge loop"),
            ("BootNormal.cpp:1:6:loop\t3472\tstatic", "Homie normal loop"),
            ("BootNormal.cpp:1:6:_advertise\t2048\tstatic", "Selected advertisement"),
            ("main.cpp:1:6:loop\t32\tdynamic", "dynamic"),
        ):
            with self.subTest(frame=frame), self.assertRaisesRegex(ValueError, error):
                other.write_text(frame + "\n", encoding="utf-8")
                check(self.directory)
