"""Verify each public consumer against one complete upstream protocol manifest."""

import argparse
import hashlib
import json
from pathlib import Path

PROTOCOL = Path(__file__).resolve().parents[1]
MANIFEST = "shared/lsh_protocol_manifest.json"


def mismatches(workspace, consumer, manifest):
    vendor = workspace / consumer / "vendor/lsh-protocol"
    files = [(vendor / item["path"], item) for item in manifest["inputs"].values()]
    files.extend((vendor / item["path"], item) for item in manifest["generatedArtifacts"])
    # The vendored manifest is also shipped to package users; it cannot hash itself.
    manifest_bytes = (json.dumps(manifest, indent=2, sort_keys=True) + "\n").encode()
    files.append((vendor / MANIFEST, {"sha256": hashlib.sha256(manifest_bytes).hexdigest()}))
    files.extend((workspace / item["path"], item) for item in manifest["consumerArtifacts"]
                 if item["consumer"] == consumer)
    return [str(path) for path, item in files
            if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != item["sha256"]]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workspace", type=Path, default=PROTOCOL.parent)
    args = parser.parse_args()
    current = json.loads((PROTOCOL / MANIFEST).read_text())
    consumers = sorted({item["consumer"] for item in current["consumerArtifacts"]})
    for consumer in consumers:
        errors = mismatches(args.workspace, consumer, current)
        if errors:
            raise SystemExit(f"{consumer}: protocol drift: {', '.join(errors)}")
        print(f"{consumer}: current revision {current['specRevision']}")


if __name__ == "__main__":
    main()
