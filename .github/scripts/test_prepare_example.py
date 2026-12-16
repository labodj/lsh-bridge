"""Refuse ambiguous examples before creating the temporary consumer."""

import tempfile
import unittest
from pathlib import Path

from prepare_example import EXAMPLE, prepare_example


class PrepareExampleTest(unittest.TestCase):
    def test_requires_exactly_one_registry_dependency(self):
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp)
            destination = source / "consumer"
            for count in (0, 2):
                with self.subTest(count=count):
                    (source / "platformio.ini").write_text(
                        "    labodj/lsh-bridge@^1.0\n" * count, encoding="utf-8"
                    )
                    with self.assertRaisesRegex(ValueError, f"found {count}$"):
                        prepare_example(source, destination, source)
                    self.assertFalse(destination.exists())

    def test_only_the_ci_copy_tracks_stable(self):
        with tempfile.TemporaryDirectory() as tmp:
            checkout = EXAMPLE.parents[1]
            consumer = Path(tmp) / "consumer"
            prepare_example(EXAMPLE, consumer, checkout, stable=True)
            ini = (consumer / "platformio.ini").read_text(encoding="utf-8")
            self.assertIn(f"lsh-bridge=symlink://{checkout}", ini)
            self.assertIn("/download/stable/platform-espressif32.zip", ini)
            self.assertNotIn("/download/stable/", (EXAMPLE / "platformio.ini").read_text())

    def test_archive_path_preserves_spaces(self):
        with tempfile.TemporaryDirectory() as tmp:
            archive = Path(tmp) / "tested library.tar.gz"
            archive.touch()
            destination = Path(tmp) / "consumer"
            prepare_example(EXAMPLE, destination, archive)
            deps = (destination / "platformio.ini").read_text(encoding="utf-8").splitlines()
            self.assertIn(f"    file://{archive}", deps)
