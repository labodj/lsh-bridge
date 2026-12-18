"""Export the ESP32 project from the registry package without local overrides."""

import json
import sys
import tarfile
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

FILES = (
    "README.md",
    "include/lsh_etl_profile_override.h",
    "platformio.ini",
    "profiles.ini",
    "src/main.cpp",
)


def build(package: tarfile.TarFile, output: Path) -> None:
    """Reject project-local paths that would break after extracting the ZIP."""

    def read(name: str) -> bytes:
        member = package.extractfile(name)
        if member is None:
            raise ValueError(name)
        return member.read()

    version = json.loads(read("library.json"))["version"]
    files = {name: read("examples/basic-homie-bridge/" + name) for name in FILES}
    settings = files["platformio.ini"] + files["profiles.ini"]
    if any(path in settings for path in (b"file://", b"symlink://", b"../", b"..\\")):
        raise ValueError("The ESP32 starter references a local path")
    pins = [
        line.strip()
        for line in files["platformio.ini"].decode("utf-8").splitlines()
        if line.strip().startswith("labodj/lsh-bridge@")
    ]
    if pins != [f"labodj/lsh-bridge@{version}"]:
        raise ValueError(f"Expected an independent ESP32 project pinned to {version}")
    output.mkdir(parents=True, exist_ok=True)
    with ZipFile(output / "lsh-bridge-esp32.zip", "w") as archive:
        for name, data in files.items():
            archive.writestr(ZipInfo("lsh-bridge-esp32/" + name), data, ZIP_DEFLATED)


if __name__ == "__main__":
    with tarfile.open(sys.argv[1], "r:gz") as archive:
        build(archive, Path(sys.argv[2]))
