"""The manifest covers both vendored and consumer-specific outputs."""

import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from tools import check_consumer_drift as drift


class ConsumerDrift(unittest.TestCase):
    def test_frame_readers_must_exist_and_match(self):
        with TemporaryDirectory() as root:
            workspace = Path(root)
            with self.assertRaisesRegex(SystemExit, "Missing frame reader"):
                drift.check_frame_readers(workspace)
            for name in ("lsh-core", "lsh-bridge"):
                reader = workspace / name / "src/communication/frame_reader.hpp"
                reader.parent.mkdir(parents=True)
                reader.write_bytes(b"shared")
            drift.check_frame_readers(workspace)
            reader.write_bytes(b"diverged")
            with self.assertRaisesRegex(SystemExit, "Frame reader drift"):
                drift.check_frame_readers(workspace)

    def test_previous_manifest_includes_generator_only_change(self):
        current = {"specRevision": 3, "inputs": {"generator": "b"}}
        older = {"specRevision": 3, "inputs": {"generator": "a"}}
        with patch.object(drift.subprocess, "check_output", side_effect=[
            "new\nold", json.dumps(current), json.dumps(older)
        ]):
            self.assertEqual(drift.previous_manifest(current), older)

    def test_changed_generated_schema_or_missing_reference_rejects_each_revision(self):
        with TemporaryDirectory() as directory:
            workspace = Path(directory)
            vendor = workspace / "example" / "vendor/lsh-protocol"
            vendor.mkdir(parents=True)

            def item(path, content):
                return {"path": path, "sha256": hashlib.sha256(content).hexdigest()}

            def manifest(revision):
                return {
                    "specRevision": revision,
                    "inputs": {"spec": item("spec", str(revision).encode())},
                    "generatedArtifacts": [
                        item("reference.md", b"reference"),
                        item("schema.json", b"schema"),
                    ],
                    "consumerArtifacts": [
                        {"consumer": "example", **item("example/header", b"output")}
                    ],
                }

            current, previous = manifest(2), manifest(1)
            (workspace / drift.MANIFEST).parent.mkdir()
            (workspace / drift.MANIFEST).write_text(json.dumps(current))
            (workspace / "example/header").write_bytes(b"output")
            with (
                patch.object(drift, "PROTOCOL", workspace),
                patch.object(drift, "previous_manifest", return_value=previous),
            ):
                for revision, args in ((2, []), (1, ["--allow-previous"])):
                    with (
                        self.subTest(revision=revision),
                        patch(
                            "sys.argv", ["check", "--workspace", str(workspace), *args]
                        ),
                    ):
                        manifest_path = vendor / drift.MANIFEST
                        manifest_path.parent.mkdir(exist_ok=True)
                        manifest_path.write_text(
                            json.dumps(manifest(revision), indent=2, sort_keys=True)
                            + "\n"
                        )
                        (vendor / "spec").write_text(str(revision))
                        (vendor / "reference.md").write_bytes(b"reference")
                        (vendor / "schema.json").write_bytes(b"schema")
                        drift.main()
                        (vendor / "schema.json").write_bytes(b"outdated")
                        with self.assertRaises(SystemExit):
                            drift.main()
                        (vendor / "schema.json").write_bytes(b"schema")
                        (vendor / "reference.md").unlink()
                        with self.assertRaises(SystemExit):
                            drift.main()
                        (vendor / "reference.md").write_bytes(b"reference")
                        manifest_path.write_text("{}")
                        with self.assertRaises(SystemExit):
                            drift.main()
