"""The manifest covers both vendored and consumer-specific outputs."""

import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import shutil

from tools import check_consumer_drift as drift
from tools import generate_lsh_protocol as generator


class ConsumerDrift(unittest.TestCase):
    def test_both_targets_package_the_canonical_reader(self):
        manifest = json.loads((drift.PROTOCOL / drift.MANIFEST).read_text())
        spec = generator.load_spec()
        source = generator.FRAME_READER.read_bytes()
        digest = hashlib.sha256(source).hexdigest()
        self.assertEqual(manifest["inputs"]["frameReader"]["sha256"], digest)
        for target in ("core", "bridge"):
            path = "src/communication/frame_reader.hpp"
            content = generator.render_consumer_files(spec, target)[path]
            self.assertEqual(content.encode(), source)
            entry, = [item for item in manifest["consumerArtifacts"]
                      if item["target"] == target and item["path"].endswith(path)]
            self.assertEqual(entry["sha256"], digest)

    def test_all_vendored_inputs_and_rendered_outputs_must_match(self):
        manifest = json.loads((drift.PROTOCOL / drift.MANIFEST).read_text())
        spec = generator.load_spec()
        with TemporaryDirectory() as root:
            workspace = Path(root)
            for target in {item["target"] for item in manifest["consumerArtifacts"]}:
                consumer = next(item["consumer"] for item in manifest["consumerArtifacts"]
                                if item["target"] == target)
                project = workspace / consumer
                vendor = project / "vendor/lsh-protocol"
                for folder in ("shared", "tools"):
                    shutil.copytree(drift.PROTOCOL / folder, vendor / folder)
                for name, content in generator.render_consumer_files(spec, target).items():
                    path = project / name
                    path.parent.mkdir(parents=True, exist_ok=True)
                    path.write_bytes(content.encode())

                def issues():
                    return drift.mismatches(workspace, consumer, manifest)

                self.assertEqual(issues(), [])
                for changed in (
                    vendor / drift.MANIFEST,
                    vendor / "shared/lsh_protocol.schema.json",
                    vendor / "shared/lsh_protocol.md",
                    vendor / "shared/frame_reader.hpp",
                    path,
                ):
                    with self.subTest(path=changed):
                        original = changed.read_bytes()
                        changed.write_bytes(b"outdated")
                        self.assertEqual(issues(), [str(changed)])
                        changed.unlink()
                        self.assertEqual(issues(), [str(changed)])
                        changed.write_bytes(original)
