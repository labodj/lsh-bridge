"""Copy the public example and point it at the checkout or a packed library."""

import re
import shutil
from argparse import ArgumentParser
from pathlib import Path

EXAMPLE = Path(__file__).resolve().parents[2] / "examples/basic-homie-bridge"


def prepare_example(
    source: Path, destination: Path, library: Path, *, stable: bool = False
) -> None:
    library = library.resolve(strict=True)
    # PlatformIO treats the path after file:// literally, including spaces.
    prefix = "lsh-bridge=symlink://" if library.is_dir() else "file://"
    dependency = f"{prefix}{library}"
    ini, matches = re.subn(
        r"^([ \t]*)labodj/lsh-bridge@[^\r\n]*$",
        lambda match: match[1] + dependency,
        (source / "platformio.ini").read_text(encoding="utf-8"),
        flags=re.MULTILINE,
    )
    if matches != 1:
        raise ValueError(f"Expected one lsh-bridge registry dependency, found {matches}")
    if stable:
        # Keep the copy shipped to users pinned, even when testing the next toolchain.
        ini, matches = re.subn(
            r"/download/[0-9.]+/platform-espressif32\.zip$",
            "/download/stable/platform-espressif32.zip",
            ini,
            flags=re.MULTILINE,
        )
        if matches != 1:
            raise ValueError(f"Expected one pinned ESP32 platform, found {matches}")
    shutil.copytree(source, destination, ignore=shutil.ignore_patterns(".pio"))
    (destination / "platformio.ini").write_text(ini, encoding="utf-8")


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("destination", type=Path)
    parser.add_argument("library", type=Path)
    parser.add_argument("--source", type=Path, default=EXAMPLE)
    parser.add_argument("--stable", action="store_true")
    args = parser.parse_args()
    prepare_example(args.source, args.destination, args.library, stable=args.stable)
