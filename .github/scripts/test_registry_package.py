"""A forbidden tar member must make the release check fail."""

import tarfile
import tempfile
import unittest
from pathlib import Path

from check_registry_package import REQUIRED_FILES, verify


class PackageContentsTest(unittest.TestCase):
    def test_forbidden_entries_in_otherwise_valid_package(self):
        for extra in (None, "nested/vendor/extra", "tools/unexpected.py"):
            with self.subTest(extra=extra), tempfile.TemporaryDirectory() as tmp:
                archive = Path(tmp) / "library.tar.gz"
                with tarfile.open(archive, "w:gz") as package:
                    for name in REQUIRED_FILES:
                        package.addfile(tarfile.TarInfo(name))
                    if extra:
                        package.addfile(tarfile.TarInfo(extra))
                if extra:
                    with self.assertRaisesRegex(SystemExit, extra):
                        verify(str(archive))
                else:
                    verify(str(archive))
