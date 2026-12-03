"""Copy the public example and point it at the checkout or a packed library."""

import re
import shutil
import sys
from pathlib import Path

EXAMPLE = Path(__file__).resolve().parents[2] / "examples/basic-homie-bridge"


def prepare_example(source: Path, destination: Path, library: Path) -> None:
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
    shutil.copytree(source, destination, ignore=shutil.ignore_patterns(".pio"))
    (destination / "platformio.ini").write_text(ini, encoding="utf-8")


if __name__ == "__main__":
    destination, library = map(Path, sys.argv[1:])
    prepare_example(EXAMPLE, destination, library)
