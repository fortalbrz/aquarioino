# Wi-fi module (ESP32) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** choose between the RJ45 LAN module and an ESP32 Wi-fi module to connect *aquarioino* to home assistant.

**Architecture:** the Mega keeps all the control and safety rules and speaks a small text protocol on Serial1. A new ESP32 sketch owns Wi-fi, MQTT and the home assistant entities. The LAN code does not change.

**Tech Stack:** Arduino Mega 2560, ESP32 (arduino-esp32), home-assistant-integration 2.1.0, host simulation (zig c++ through uv).

**Spec:** `docs/superpowers/specs/2026-12-25-wifi-module-design.md`

## Global Constraints

- `USE_WIFI_MODULE` is `false` by default; LAN pins, wiring and behaviour do not change.
- Safety values do not change. The Mega never waits for the ESP32.
- Wi-fi pins: lights 33, UV filter 34, Serial1 on 18 (TX) and 19 (RX), 57600 baud. ESP32: RX GPIO 16, TX GPIO 17.
- Same device id (F024AFE632A4), entity ids and topics of the LAN way.
- Lines: `<content>*<crc8, 2 hex digits>\n`, CRC-8 polynomial 0x07, initial value 0. Maximum of 63 characters, line end included.
- Placeholders only for network names and passwords. No upload, no serial port, no MQTT publish.
- Checks before each commit: `uv run tests/host/run.py` with 0 failures, and all sketches compiled.

## Protocol details (complements the spec)

- Mega -> ESP32: `v <name> <value>` (`-` when not available), `a <id> ok|invalid`, and the json as `b <size>`, `j <piece>` (up to 50 characters), `e`. The ESP32 discards a json with another size.
- ESP32 -> Mega: `c <id> <text>`, id 0 to 255, text up to 52 characters.
- Value names: `state alarm forecast temp ph air_temp humidity pressure drain_low sump_low light filter heater cooler sump repo drain timers feeder temp_max temp_min ph_max ph_min turns`.
- The Mega forgets the last id after 10 s, so a restarted ESP32 can reuse it.
- The ESP32 queues up to 8 commands. Each one is discarded after 3 attempts of 1 s, or 5 s after its arrival.

## Review Focus

1. Several switches changed at once (home assistant scene): all commands are executed, in order. Task 3.
2. ESP32 restarts and uses the same id again: the command is executed. Task 2.
3. A line cut in the middle, joined to the next one: both discarded, the following one is accepted. Task 2.
4. Mega restarts while the ESP32 is connected: entities show the new states in up to 10 s. Task 3.
5. Text sensors after a broker restart: state, alarm and forecast are published again. Task 3.

---

### Task 1: "set" and "time" commands (both ways)

**Files:** Modify `aquarioino/aquarioino.ino`, `Readme.md` (MQTT topics); Test `tests/host/test_aquarioino.cpp`

**Interfaces:** Produces `enum Setting : byte {SETTING_TEMP_MAX, SETTING_TEMP_MIN, SETTING_PH_MAX, SETTING_PH_MIN, SETTING_FEEDER_TURNS}` and `bool changeSetting(Setting setting, float value)`, that returns false for refused values. `onNumberChange` calls it.

- [ ] Failing test `testSetCommands`: `set temp max: 30.5` -> `_temperatureMax` 30.5; `set temp max: 40`, `set temp max: abc`, `set temp max: 25` (below the minimum) and `set color: 1` change nothing; `set ph min: 7`, `set feeder turns: 3`; `time: 25 12 2026 21 43 07` -> clock 21:43
- [ ] Implement on `executeMqttCommand`; numbers with `strtod`, the whole text must be a number
- [ ] Simulation passes, README lists the commands, commit `feat(aquarioino): add set and time commands`

### Task 2: Mega side of the link

**Files:** Modify `aquarioino/aquarioino.ino`, `tests/host/mocks.h` (Serial1), `tests/host/run.py` (sketch flags), `tests/host/test_aquarioino.cpp`; Create `tests/host/link_shim.h`

**Interfaces:** Consumes `changeSetting`. Produces the protocol above, and `handleNetwork()` for the Wi-fi mode.

- [ ] `run.py`: a simulation is (sketch, mocks, test, flags); adds `aquarioino` with `USE_WIFI_MODULE=true`
- [ ] `link_shim.h`: gives the names of the LAN entities (`sensorAlarm.state`, `chkDrainSwitch.command(...)`) on top of the link, so all current tests run in both modes
- [ ] Failing tests: `testLinkValues` (all 24 names received in 12 s, a change is sent in 1 s), `testLinkCommands` (answers `ok` and `invalid`, a repeated id feeds once, the same id 11 s later feeds again), `testLinkNoise` (wrong checksum, 200 characters without a line end, cut line), `testLinkFullBuffer` (`availableForWrite` always 0: control goes on)
- [ ] Implement: flag, conditional pins, `static_assert` for pins 18 and 19, `uint8_t crc8(const char* text)`, sender of one line for each loop, receiver without waits
- [ ] Simulations pass, Mega compiles in both ways, commit `feat(aquarioino): add serial link for the wi-fi module`

### Task 3: ESP32 sketch

**Files:** Create `aquarioino_wifi/aquarioino_wifi.ino`, `tests/host/mocks_esp32.h`, `tests/host/test_aquarioino_wifi.cpp`; Modify `tests/host/run.py`

**Interfaces:** Consumes the protocol. Entity variables have the same names of the LAN code.

- [ ] Failing tests: values reach the entities; each switch, button and number sends its command; unavailable after 30 s of silence and back with the next line; retries at 1 s, 3 attempts; nothing is sent while the Mega is silent; scene with 5 switches; json published on `aquarioino/state`, and discarded with another size; text sensors published again after a reconnection; `ha/datetime` becomes `time: ...`
- [ ] Implement the sketch
- [ ] Both ends on `run.py`: lines written by the Mega simulation are read by the ESP32 one, and the commands of the ESP32 are executed by the Mega with the answer `ok`
- [ ] Simulations pass, ESP32 compiles, commit `feat(aquarioino_wifi): add ESP32 wi-fi module`

### Task 4: CI and docs

**Files:** Modify `.github/workflows/build.yml`, `Readme.md`

- [ ] CI compiles `aquarioino` with `USE_WIFI_MODULE=true`, and `aquarioino_wifi`
- [ ] README: "LAN or Wi-fi" section (choice, wiring, divider, relay wires, flashing order), flags of both sketches, change log
- [ ] Links and flags checked, commit `docs: explain how to choose LAN or wi-fi`, push, pull request on top of `fix/firmware-review`

### Task 5: independent review

- [ ] A fresh reviewer reads the whole branch; confirmed findings are fixed, each one with a test
