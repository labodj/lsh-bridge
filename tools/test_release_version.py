"""Keep the default advertised firmware version aligned with the package."""

import json
import re
import unittest
from pathlib import Path


class ReleaseVersionTest(unittest.TestCase):
    def test_default_firmware_version_matches_manifest(self):
        root = Path(__file__).resolve().parents[1]
        version = json.loads((root / "library.json").read_text())["version"]
        header = (root / "src/constants/configs/homie_identity.hpp").read_text()
        self.assertEqual(
            re.findall(r'^#define CONFIG_HOMIE_FIRMWARE_VERSION "([^"]+)"$', header, re.MULTILINE),
            [version],
        )
