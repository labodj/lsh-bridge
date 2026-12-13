"""Verify each public consumer against one complete upstream protocol manifest."""

import argparse
import hashlib
import json
import subprocess
from pathlib import Path

PROTOCOL = Path(__file__).resolve().parents[1]
MANIFEST = "shared/lsh_protocol_manifest.json"


def previous_manifest(current):
    """Allow one complete prior snapshot, including generator-only revisions."""
    commits = subprocess.check_output(
        ["git", "log", "--first-parent", "--format=%H", "--", MANIFEST], cwd=PROTOCOL, text=True
    ).splitlines()
    for commit in commits:
        manifest = json.loads(subprocess.check_output(["git", "show", f"{commit}:{MANIFEST}"], cwd=PROTOCOL))
        if manifest != current:
            return manifest
    return None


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


def check_frame_readers(workspace):
    """The two independent transports share the same frame reader contract."""
    relative = Path("src/communication/frame_reader.hpp")
    readers = [workspace / name / relative for name in ("lsh-core", "lsh-bridge")]
    for reader in readers:
        if not reader.is_file():
            raise SystemExit(f"Missing frame reader: {reader}")
    if readers[0].read_bytes() != readers[1].read_bytes():
        raise SystemExit(f"Frame reader drift: {readers[0]} != {readers[1]}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workspace", type=Path, default=PROTOCOL.parent)
    parser.add_argument("--allow-previous", action="store_true")
    args = parser.parse_args()
    current = json.loads((PROTOCOL / MANIFEST).read_text())
    previous = previous_manifest(current) if args.allow_previous else None
    consumers = sorted({item["consumer"] for item in current["consumerArtifacts"]})
    if {"lsh-core", "lsh-bridge"}.issubset(consumers):
        check_frame_readers(args.workspace)
    for consumer in consumers:
        errors = mismatches(args.workspace, consumer, current)
        if not errors:
            print(f"{consumer}: current revision {current['specRevision']}")
        elif previous and any(a["consumer"] == consumer for a in previous["consumerArtifacts"]) and not mismatches(args.workspace, consumer, previous):
            print(f"{consumer}: awaiting adoption, verified revision {previous['specRevision']}")
        else:
            raise SystemExit(f"{consumer}: protocol drift: {', '.join(errors)}")


if __name__ == "__main__":
    main()
