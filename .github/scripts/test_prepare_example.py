"""Refuse ambiguous examples before creating the temporary consumer."""

import tempfile
import unittest
from pathlib import Path

from prepare_example import prepare_example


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
