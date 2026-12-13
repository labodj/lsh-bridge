"""Check selected GCC frames on the Homie advertisement path after LTO.

This is a regression test, not a bound on total stack use. Filesystem, RTOS
and other nested calls still need headroom and an on-device measurement.
"""

import sys
from pathlib import Path

MAIN = "main.cpp:loop"
BRIDGE = "lsh_bridge.cpp:loop"
NORMAL = "BootNormal.cpp:loop"
ADVERTISE = "BootNormal.cpp:_advertise"
CONFIG = "ConfigJson.ipp:getSafeConfigFile"
REQUIRED = {MAIN, NORMAL, CONFIG}
# GCC may inline the other stages into their callers.
TRACKED = REQUIRED | {
    BRIDGE,
    ADVERTISE,
    "BootNormal.cpp:_advertiseFirmware",
    "Homie.cpp:loop",
}


def check(directory: Path) -> None:
    sizes = {}
    for report in directory.glob("firmware.elf.ltrans*.su"):
        for record in report.read_text(encoding="utf-8").splitlines():
            source, size, kind = record.split("\t")
            if source.startswith("<built-in>:"):
                continue
            path, _, _, name = source.rsplit(":", 3)
            key = f"{Path(path).name}:{name.partition('.')[0]}"
            if key in TRACKED:
                if kind != "static":
                    raise ValueError(f"{key} has {kind} stack usage")
                sizes[key] = max(sizes.get(key, 0), int(size))

    missing = REQUIRED - sizes.keys()
    if missing:
        raise ValueError(
            f"Missing LTO stack reports for {sorted(missing)} in {directory}"
        )

    # The public example also builds with the published Homie dependency.
    # Check individual loops so a smaller callee cannot hide a larger caller.
    app = sizes[MAIN] + sizes.get(BRIDGE, 0)
    for label, used, limit in (
        ("Bridge loop", app, 512),
        ("Homie normal loop", sizes[NORMAL], 1024),
        ("Selected advertisement frames", sum(sizes.values()), 3584),
    ):
        print(f"{label} uses {used} of {limit} bytes")
        if used > limit:
            raise ValueError(f"{label} exceeds stack budget by {used - limit} bytes")


if __name__ == "__main__":
    try:
        check(Path(sys.argv[1]))
    except ValueError as error:
        sys.exit(str(error))
