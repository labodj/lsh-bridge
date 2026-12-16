"""Validate the exact archive used by the PlatformIO consumer smoke test."""

import re
from pathlib import PurePosixPath
import sys
import tarfile
from urllib.parse import urlsplit

REQUIRED_FILES = {
    "docs/runtime-behavior.md",
    "examples/basic-homie-bridge/platformio.ini",
    "examples/basic-homie-bridge/profiles.ini",
    "examples/basic-homie-bridge/README.md",
    "src/lsh_bridge.hpp",
    "tools/mqtt_diagnostics.py",
}
FORBIDDEN_DIRS = {".github", ".pio", "vendor"}

inline_link = re.compile(r"!?\[[^\]]+\]\(([^)\s]+)(?:\s+\"[^\"]*\")?\)")
reference_link = re.compile(r"^\s*\[[^\]]+\]:\s*(\S+)", re.MULTILINE)


def is_external(url: str) -> bool:
    parsed = urlsplit(url)
    return bool(parsed.scheme) or url.startswith("#")


def markdown_links(markdown: str):
    yield from (match.group(1) for match in inline_link.finditer(markdown))
    yield from (match.group(1) for match in reference_link.finditer(markdown))


def verify(package_path: str) -> None:
    errors: list[str] = []
    with tarfile.open(package_path, "r:gz") as package:
        files = {member.name for member in package.getmembers() if member.isfile()}
        for missing in sorted(REQUIRED_FILES - files):
            errors.append(f"missing package file: {missing}")
        for member in package.getmembers():
            path = PurePosixPath(member.name)
            if FORBIDDEN_DIRS.intersection(path.parts):
                errors.append(f"forbidden package path: {path}")
            elif (
                path.parts[:1] == ("tools",)
                and not (member.isdir() and path.parts == ("tools",))
                and path.as_posix() != "tools/mqtt_diagnostics.py"
            ):
                errors.append(f"unexpected packaged tool: {path}")
        markdown_members = sorted(name for name in files if name.endswith(".md"))
        for name in markdown_members:
            content = package.extractfile(name).read().decode("utf-8")
            for raw_url in markdown_links(content):
                url = raw_url.strip("<>")
                if is_external(url):
                    continue
                parsed = urlsplit(url)
                if not parsed.path:
                    continue
                errors.append(f"{name}: registry markdown uses relative link {raw_url}")

        if errors:
            raise SystemExit("\n".join(errors))


if __name__ == "__main__":
    verify(sys.argv[1])
