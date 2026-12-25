# /// script
# requires-python = ">=3.10"
# dependencies = ["ziglang"]
# ///
"""Compiles and runs the simulation of all sketches: "uv run tests/host/run.py"."""

import json
import re
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
SKETCHES = {
    "aquarioino/aquarioino.ino": "mocks.h",
    "bettaino/bettaino/bettaino.ino": "mocks_esp8266.h",
    "wellspring/wellspring/wellspring.ino": "mocks_esp8266.h",
}
# headers of the host itself
STANDARD_HEADERS = {"time.h"}


def simulate(sketch: Path, mocks: str) -> bool:
    """Builds and runs the simulation of a sketch, returns True if there are no failures."""
    print(f"\n{sketch.stem}", flush=True)
    with tempfile.TemporaryDirectory() as folder:
        build = Path(folder)
        source = sketch.read_text(encoding="utf-8")
        (build / sketch.name).write_text(source, encoding="utf-8")
        # all libraries are replaced by the mocks
        for header in set(re.findall(r"#include <(.+?)>", source)) - STANDARD_HEADERS:
            (build / header).write_text(f'#include "{mocks}"\n', encoding="utf-8")

        program = build / "simulation.exe"
        compiler = [sys.executable, "-m", "ziglang", "c++", "-std=c++17", "-O1", "-Wall", "-Wno-date-time", "-fsanitize=undefined"]
        subprocess.run(
            [*compiler, f"-I{build}", f"-I{HERE}", str(HERE / f"test_{sketch.stem}.cpp"), "-o", str(program)],
            check=True,
        )
        result = subprocess.run([program], capture_output=True, text=True, encoding="utf-8", check=False)

    messages = 0
    for line in result.stdout.splitlines():
        if line.startswith("JSON "):
            states = json.loads(line[5:])
            assert states["relays"]["sump"] == "on", states
            assert states["timers"]["timer_00"]["turn on"] == "06:00:00", states
            messages += 1
        else:
            print(line)
    print(result.stderr, end="", flush=True)
    if result.returncode != 0:
        print(f"exit code: {result.returncode}")
    return result.returncode == 0 and (sketch.stem != "aquarioino" or messages == 1)


def main() -> int:
    """Runs all simulations and returns the exit code."""
    results = [simulate(ROOT / sketch, mocks) for sketch, mocks in SKETCHES.items()]
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
