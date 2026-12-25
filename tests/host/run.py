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
AQUARIOINO = "aquarioino/aquarioino.ino"
WIFI_MODULE = "aquarioino_wifi/aquarioino_wifi.ino"
# test, mocks, sketches and flags to change
SIMULATIONS = [
    ("test_aquarioino", "mocks.h", [AQUARIOINO], {}),
    # both sketches connected by the serial link
    ("test_aquarioino", "mocks_esp32.h", [AQUARIOINO, WIFI_MODULE], {"USE_WIFI_MODULE": "true"}),
    ("test_aquarioino_link", "mocks.h", [AQUARIOINO], {"USE_WIFI_MODULE": "true"}),
    ("test_aquarioino_wifi", "mocks_esp32.h", [WIFI_MODULE], {}),
    ("test_bettaino", "mocks_esp8266.h", ["bettaino/bettaino/bettaino.ino"], {}),
    ("test_wellspring", "mocks_esp8266.h", ["wellspring/wellspring/wellspring.ino"], {}),
]
# tests that print a "states" message
JSON_TESTS = {"test_aquarioino", "test_aquarioino_link"}
# headers of the host itself
STANDARD_HEADERS = {"time.h"}


def simulate(test: str, mocks: str, sketches: list[str], flags: dict[str, str]) -> bool:
    """Builds and runs a simulation, returns True if there are no failures."""
    print(f"\n{test} {flags or ''}", flush=True)
    with tempfile.TemporaryDirectory() as folder:
        build = Path(folder)
        changed = 0
        for sketch in sketches:
            source = (ROOT / sketch).read_text(encoding="utf-8")
            for flag, value in flags.items():
                source, count = re.subn(rf"^(#define {flag}) +\S+", rf"\1 {value}", source, flags=re.MULTILINE)
                changed += count
            (build / Path(sketch).name).write_text(source, encoding="utf-8")
            # all libraries are replaced by the mocks
            for header in set(re.findall(r"#include <(.+?)>", source)) - STANDARD_HEADERS:
                (build / header).write_text(f'#include "{mocks}"\n', encoding="utf-8")
        assert changed == len(flags), f"flags not found: {flags}"

        program = build / "simulation.exe"
        compiler = [sys.executable, "-m", "ziglang", "c++", "-std=c++17", "-O1", "-Wall", "-Wno-date-time", "-Werror=macro-redefined", "-fsanitize=undefined"]
        subprocess.run(
            [*compiler, f"-I{build}", f"-I{HERE}", str(HERE / f"{test}.cpp"), "-o", str(program)],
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
    return result.returncode == 0 and (test not in JSON_TESTS or messages == 1)


def entities(sketch: str) -> set[str]:
    """Returns the home assistant declarations of a sketch (device id, entities, names and limits)."""
    source = (ROOT / sketch).read_text(encoding="utf-8")
    lines = [line.split("//")[0].strip() for line in source.splitlines()]
    pattern = r"(byte _mac|HA\w+ \w+\(|setup(Sensor|Switch|Button|Number)\(\w+, \"|\w+\.set(Name|DeviceClass)\(\"|#define (NUMBER_STEP|TEMP_|PH_M|FEEDER_TURNS_MAX|LINK_BAUD_RATE|MQTT_\w+_TOPIC))"
    return {re.sub(r"\s+", " ", line) for line in lines if re.match(pattern, line)}


def same_entities() -> bool:
    """Checks if the LAN and wi-fi versions have the same entities: automations should not notice the difference."""
    lan, wifi = entities(AQUARIOINO), entities(WIFI_MODULE)
    print(f"\nentities of LAN and wi-fi: {len(lan)}")
    for line in sorted(lan ^ wifi):
        print(f"  FAIL only on {'LAN' if line in lan else 'wi-fi'}: {line}")
    return lan == wifi and len(lan) > 60


def main() -> int:
    """Runs all simulations and returns the exit code."""
    results = [same_entities(), *(simulate(*simulation) for simulation in SIMULATIONS)]
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
