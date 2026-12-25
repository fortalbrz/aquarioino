# Wi-fi module (ESP32) for aquarioino: design

Status: approved by the author on 2026-12-25.

## Intent

The author wants two ways to connect *aquarioino* to home assistant, chosen before flashing:

1. **LAN**: RJ45 cable and ethernet module, as it is today;
2. **Wi-fi**: an ESP32 connected to the Mega, with its own sketch in another *.ino* file.

## Goals

- Home assistant shows the same device, entities and MQTT topics in both ways: automations do not change.
- LAN stays the default, and its behaviour, pins and wiring do not change.
- On Wi-fi, no network problem reaches the pumps control. The Mega never waits for the ESP32.
- Without the ESP32 (off, frozen or unplugged) the aquarium keeps working: timers, levels, safety rules, buttons and LCD.

## Non-goals

- Both ways at the same time, or automatic change from one to the other.
- Safety rules on the ESP32: all of them stay on the Mega.
- Web page, Wi-fi setup portal, updates over the air, NTP. They can come later.

## Approaches

| Approach | Trade-off |
|---|---|
| **A. ESP32 speaks to home assistant, Mega speaks to the ESP32 (chosen by the builder)** | the network cannot freeze the Mega, and the Mega gets ~4 KB of RAM back. Costs a small serial protocol, and the entities are declared on both sketches |
| B. ESP32 as a transparent modem, Mega keeps the MQTT client | less new code, but the Mega still waits for the network and still has little RAM |
| C. Everything on an ESP32 | one board, but new wiring and mostly new code. Does not keep the LAN option |

The author asked for both options and a separate sketch for the ESP32. A and B fit; A is recommended for the reasons above.

## Configuration

New flag on `aquarioino.ino`, next to `USE_ETHERNET_ENC28J60`:

```cpp
#define USE_WIFI_MODULE false    // false: LAN (RJ45 ethernet module), true: Wi-fi (ESP32 module, see docs)
```

| `USE_HOME_ASSISTANT` | `USE_WIFI_MODULE` | Result |
|---|---|---|
| true | false | LAN (default) |
| true | true | Wi-fi. Ethernet and MQTT libraries are not compiled on the Mega |
| false | any | standalone |

Wi-fi and MQTT settings (network name, passwords, broker) are on the ESP32 sketch, with placeholder values.

## Files

| File | Content |
|---|---|
| `aquarioino/aquarioino.ino` | the flag, the serial link and the new "set" commands |
| `aquarioino_wifi/aquarioino_wifi.ino` | new: ESP32 sketch (Wi-fi, MQTT, home assistant entities, serial link) |
| `tests/host/` | simulation of both sketches, and of the link between them |
| `.github/workflows/build.yml` | compiles the Mega with Wi-fi, and the ESP32 sketch |
| `Readme.md` | choosing LAN or Wi-fi, wiring, flashing the ESP32 |

## Wiring (Wi-fi only)

All free serial ports of the Mega share pins with relays. Serial1 (pins 18 and 19) is the least critical, so two relay
wires move **only when Wi-fi is used**:

| Relay | LAN | Wi-fi |
|---|---|---|
| lights | 19 | 33 |
| UV filter | 18 | 34 |

| Mega | ESP32 | Remark |
|---|---|---|
| pin 18 (TX1) | GPIO 16 (RX2) | through a divider: 1k in series, 2k from the ESP32 pin to GND (5 V -> 3.3 V) |
| pin 19 (RX1) | GPIO 17 (TX2) | through a 1k resistor in series |
| GND | GND | required |
| - | USB port | power from a 5 V USB phone charger (peaks of ~500 mA), not from the Mega 5 V pin |

The sketch refuses to compile if a relay uses pin 18 or 19 with Wi-fi. Boards with an ESP32-WROVER use GPIO 16 and 17
for memory: the pins are flags on the ESP32 sketch.

## Serial link

Text lines, 38400 baud (57600 has an error of 2.1% on the Mega), `<content>*<checksum>\n`, where the checksum is a CRC-8 as two hexadecimal digits. Lines with a
wrong checksum are discarded. A line has at most 63 characters from ESP32 to Mega, because the Mega only stores 64
received bytes.

**Mega -> ESP32**

- `v <name> <value>`: one value (e.g., `v temp 26.3`, `v light on`, `v alarm ok`). Sent when it changes, and all of them
  every 10 s. One line for each main loop, and only if it fits on the transmission buffer: it never waits.
- `v temp -`: the sensor is not available.
- `a <id> ok` / `a <id> invalid`: answer to a command.
- `j <piece>`: the json of the "states" command, in pieces. It is the only slow message (~0.4 s with the default
  timers, ~1.8 s with 50), so it waits while the drain or reposition pumps are running.

**ESP32 -> Mega**

- `c <id> <text>`: a command, with the same text of the topic *aquarioino/cmd*.
  - Just one at a time. Without an answer in 1 s it is sent again, up to 3 times.
  - The Mega does not execute the same id twice (just answers it again): "feed" never feeds twice.
  - The Mega ignores commands during its first 6 s: a command executed just before a restart is not repeated.
  - Commands received while the Mega does not answer are discarded, not stored: an old "turn on" must not run later.

New commands, also available on LAN: `set temp max: 29.1`, `set temp min: 26`, `set ph max: 8.9`, `set ph min: 7.5`,
`set feeder turns: 2` and `time: 31 12 2026 23 59 00`. They follow the limits that already exist (temperature up to 32 C).

## ESP32 behaviour

- Same library (*home-assistant-integration*), device id, entity ids and topics of the LAN way.
- Entities become "unavailable" after 30 s without any valid line from the Mega, and come back when all values are
  received again.
- Reconnects to Wi-fi and MQTT by itself.
- Switches show the state reported by the Mega, never the one that was asked.
- *ha/datetime* is sent to the Mega as the "time" command.

## Failures

| Failure | Result |
|---|---|
| Wi-fi, router or broker is off | aquarium keeps working, entities "unavailable" |
| ESP32 is off or frozen | same as above |
| Mega is off or frozen | entities "unavailable" after 30 s. The Mega timer interruption turns off pumps and heater |
| noise on the wires | line discarded, command sent again |
| relay wires were not moved | lights and UV filter do not follow the commands. README warns before flashing |

## Tests

- Mega with Wi-fi: values, commands, repeated ids, wrong checksums, long lines, ESP32 missing. All current tests also run
  in this mode.
- ESP32: entities, availability, retries, discarded commands, json.
- Both ends: the lines written by one simulation are read by the other.
- Not covered: electrical levels and real Wi-fi. They need the boards.

## Decided by the builder (please check)

Approach A, pins 33 and 34, Serial1, 38400 baud, 30 s to become unavailable, and entities declared on both sketches
instead of a shared file (each sketch is still a single file, easy to flash).

## Delivery

Branch `feat/wifi-module`, on top of `fix/firmware-review`, with its own pull request. It is merged after PR #1.
