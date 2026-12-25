# /// script
# requires-python = ">=3.10"
# dependencies = ["ziglang"]
# ///
"""Compiles and runs the aquarioino simulation: "uv run tests/host/run.py"."""

import json
import re
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
SKETCH = HERE.parents[1] / "aquarioino" / "aquarioino.ino"


def main() -> int:
    """Builds the simulation and returns its exit code."""
    with tempfile.TemporaryDirectory() as folder:
        build = Path(folder)
        source = SKETCH.read_text(encoding="utf-8")
        (build / SKETCH.name).write_text(source, encoding="utf-8")
        # all libraries are replaced by "mocks.h"
        for header in re.findall(r"#include <(.+?)>", source):
            (build / header).write_text('#include "mocks.h"\n', encoding="utf-8")

        program = build / "simulation.exe"
        compiler = [sys.executable, "-m", "ziglang", "c++", "-std=c++17", "-O1", "-Wall", "-Wno-date-time", "-fsanitize=undefined"]
        subprocess.run(
            [*compiler, f"-I{build}", f"-I{HERE}", str(HERE / "test_aquarioino.cpp"), "-o", str(program)],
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
    print(result.stderr, end="")
    return result.returncode or (messages != 1)


if __name__ == "__main__":
    sys.exit(main())
