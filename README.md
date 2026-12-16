# Labo Smart Home · Bridge

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/labodj/lsh-bridge/main/assets/lsh-bridge-dark.webp">
  <img align="right" width="100" height="100" alt="" src="https://raw.githubusercontent.com/labodj/lsh-bridge/main/assets/lsh-bridge.webp">
</picture>

[![PlatformIO Registry](https://badges.registry.platformio.org/packages/labodj/library/lsh-bridge.svg)](https://registry.platformio.org/libraries/labodj/lsh-bridge)
[![CI](https://github.com/labodj/lsh-bridge/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/labodj/lsh-bridge/actions/workflows/ci.yml)
[![Latest Release](https://img.shields.io/github/v/release/labodj/lsh-bridge?display_name=tag&sort=semver)](https://github.com/labodj/lsh-bridge/releases/latest)

**[Build the ESP32 on its own](#first-build)** ·
[Optional launcher](https://github.com/labodj/labo-smart-home#quick-start) ·
[Serial protocol](https://github.com/labodj/lsh-protocol)

An ESP32 Bridge exposes a compatible wired controller over Homie and MQTT. It learns the
topology over serial. A local switch can keep working without the Bridge. Changing its
relay assignment usually requires rebuilding just the Core.

**Using the launcher?** In an existing installation, preview
`python lsh-stack.pyz bridge add --dry-run`. Run `python lsh-stack.pyz bridge add` then
`python lsh-stack.pyz setup`. To connect only one controller, pass its key to
`bridge add`. The launcher keeps existing files and IDs in place.

Before pairing, check [UART levels and wiring](#hardware-integration).
[Upload and provision the ESP32](https://github.com/labodj/labo-smart-home/blob/main/GETTING_STARTED.md#connect-one-controller-and-bridge).
Match its Device ID to the controller name. For `kitchen`, watch
`homie/5/kitchen/$state` reach `ready`. With broker settings configured, the launcher
can also check synchronization using `python lsh-stack.pyz bridge verify kitchen`.

The `main` branch can move ahead of tagged releases. For downstream projects, prefer
released tags unless you are intentionally testing coordinated unreleased work across
the LSH repos.

## What lsh-bridge Owns

`lsh-bridge` is intentionally narrow:

- it reads and writes the controller serial protocol
- it rebuilds the MQTT and Homie model from controller `DEVICE_DETAILS`
- it publishes controller state, events and bridge diagnostics
- it coalesces actuator command bursts and preserves the scope of each write on the
  controller
- it keeps a validated controller topology cache in ESP32 NVS
- it asks the controller to resync after boot, MQTT recovery or topology changes

The bridge does not own physical I/O. Buttons, relays, indicators and local fallback
remain controller responsibilities.

## What You Need

For the documented bridge path:

- PlatformIO
- a C++20-compatible toolchain
- an ESP32 board supported by `pioarduino/platform-espressif32`
- a controller running `lsh-core` or an implementation of the same serial protocol
- a hardware UART between controller and ESP32
- a 5 V / 3.3 V level shifter when the controller UART is 5 V
- an MQTT broker; the bridge publishes Homie v5 metadata from the controller topology

The bridge is optimized for a static controller topology. It can recover from a changed
topology, but topology changes are expected to come from controller firmware updates or
reboots rather than from devices appearing dynamically at runtime.

## First Build

Copy the
[example folder](https://github.com/labodj/lsh-bridge/tree/main/examples/basic-homie-bridge),
open it in PlatformIO and select **Build**. You can compile without hardware, a broker
or other LSH checkouts. From the repository root, run

```bash
platformio run -d examples/basic-homie-bridge -e release
```

On success, find `firmware.bin` under `examples/basic-homie-bridge/.pio/build/release/`.
CI builds the packaged example plus four checkout profiles covering every codec
combination and the optimized build. Run **Actions → CI & Release → Run workflow** to
include the zero-capacity build and the default profile on `stable`. Tags run the same
full matrix. Manual runs only verify the project. Publication requires a version tag
push.

- `release`: conservative first build
- `release_zero_capacity`: compile-check profile with no actuators or buttons
- `release_aggressive`: more aggressive optimization profile
- `release_json_serial`: JSON on the controller UART
- `release_msgpack_mqtt`: MessagePack on serial and MQTT
- `release_json_serial_msgpack_mqtt`: JSON on serial, MessagePack on MQTT

Before pairing this binary with a controller,
[match its name length, capacities and UART settings](https://github.com/labodj/lsh-bridge/blob/main/docs/compile-time-configuration.md#first-bring-up-baseline).
The example accepts names up to seven characters, including `panel` and `kitchen`. Edit
`platformio.ini` in the copy and rebuild. Optional profiles live in `profiles.ini`.

### Use another ESP32

In the example's `platformio.ini` set `board` to the PlatformIO ID of your Wi-Fi board.
Match `CONFIG_ARDCOM_SERIAL_RX_PIN` and `CONFIG_ARDCOM_SERIAL_TX_PIN` to its wiring. The
values in this example are for `esp32dev`. For a launcher project use
[the board and pin settings](https://github.com/labodj/labo-smart-home/blob/main/STACK_CONFIG.md#choose-an-esp32)
in `lsh_stack.toml` instead.

## Embed the Library

Install from the PlatformIO Registry:

```ini
lib_deps =
    ESP32Async/AsyncTCP@3.6.1
    labodj/homie-v5@4.2.0
    labodj/lsh-bridge@2.0.0
```

`AsyncTCP` is also a transitive dependency of the MQTT backend. Listing it in the
firmware project makes its conditional ESP32 transport header visible to PlatformIO's
Library Dependency Finder; PlatformIO still resolves a single installed copy.

The embedding firmware owns board choice, serial pins, topic names, firmware identity
and deployment policy. A minimal Arduino entry point looks like this:

```cpp
#include <Arduino.h>
#include <lsh_bridge.hpp>

lsh::bridge::LSHBridge bridge;

void setup() {
  bridge.begin();
}

void loop() {
  bridge.loop();
}
```

The library selects `Serial2` on chips with at least three high-performance UARTs and
`Serial1` otherwise. This leaves UART0 available and avoids assigning the controller to
a low-power UART with restricted pin routing. To use another hardware port, set
`BridgeOptions::serial` explicitly. The defaults disable Homie LED feedback and ESP32
Wi-Fi modem sleep. Build settings control logging.

The full example lives in
[examples/basic-homie-bridge](https://github.com/labodj/lsh-bridge/tree/main/examples/basic-homie-bridge).

### First Wi-Fi and MQTT configuration

After flashing the bridge for the first time, join its `LaboSmartHome-<hardware ID>`
Wi-Fi network. Open `http://192.168.123.1` and enter the Wi-Fi and MQTT settings. For
the public starter, set **Device ID** to `panel`, the controller's configured public
name. With the default base topic, the bridge publishes `ready` to
`homie/5/panel/$state` when Homie startup completes. A fresh service ping reply on
`LSH/panel/bridge` should also report `controller_connected=true` and
`runtime_synchronized=true` before you rely on the controller state.

The
[Homie setup portal guide](https://github.com/labodj/homie-esp8266/blob/develop/docs/advanced-usage/ui-bundle.md)
explains the fields. Follow the
[first controller connection checks](https://github.com/labodj/labo-smart-home/blob/main/GETTING_STARTED.md#connect-one-controller-and-bridge)
to verify that the UART link is synchronized and read the first relay state.

## Hardware Integration

In the public panel pattern, the ESP32 bridge is paired one-to-one with the controller:

```text
12/24 VDC supply
        |
        +-------------------------------> Controllino / lsh-core
        |
        +--> 5 V buck converter -------> ESP32 / lsh-bridge

Controller TTL UART
        |
        +--> 5 V / 3.3 V level shifter --> ESP32 UART

Common ground shared by controller, buck converter, level shifter and ESP32.
```

The bridge usually talks to the controller over a hardware UART rather than USB. On
Controllino-style panels, the controller side is 5 V logic and the ESP32 side is 3.3 V
logic, so the UART path needs a proper level shifter.

For panel-level power and wiring context, read the
[Labo Smart Home hardware overview](https://github.com/labodj/labo-smart-home/blob/main/HARDWARE_OVERVIEW.md).

## Runtime Shape

```text
+-------------+    serial    +------------+    MQTT    +--------------+
| lsh-core    | <----------> | lsh-bridge | <--------> | coordinator  |
| controller  |              | ESP32      |            | or Node-RED  |
+-------------+              +------------+            +--------------+
```

Runtime rules:

- the controller remains authoritative for actuator state
- the bridge caches only validated topology, never runtime actuator state
- startup uses cached topology when available, then asks the controller for fresh
  details and state
- device-topic `PING` answers controller reachability only when the runtime is
  synchronized
- service-topic `PING` answers bridge reachability on the bridge-local topic
- topology changes are saved to NVS and followed by one controlled reboot
- retained, oversize, malformed or inconsistently fragmented MQTT commands are rejected
  and diagnosed; valid fragments are reassembled before execution

For the detailed runtime story, read
[docs/runtime-behavior.md](https://github.com/labodj/lsh-bridge/blob/main/docs/runtime-behavior.md).

## Configuration

Most bridge choices are compile-time PlatformIO flags because they affect fixed buffers,
topic sizes, protocol codecs or Homie identity. The most common groups are:

- capacities: `CONFIG_MAX_ACTUATORS`, `CONFIG_MAX_BUTTONS`, `CONFIG_MAX_NAME_LENGTH`
- serial: `CONFIG_ARDCOM_SERIAL_RX_PIN`, `CONFIG_ARDCOM_SERIAL_TX_PIN`,
  `CONFIG_ARDCOM_SERIAL_BAUD`
- MQTT topics: `CONFIG_MQTT_TOPIC_BASE`, `CONFIG_MQTT_TOPIC_EVENTS`,
  `CONFIG_MQTT_TOPIC_BRIDGE`, `CONFIG_MQTT_TOPIC_SERVICE`
- Homie: `HOMIE_CONVENTION_VERSION=5`, `CONFIG_HOMIE_FIRMWARE_NAME`,
  `CONFIG_HOMIE_FIRMWARE_VERSION`, `CONFIG_HOMIE_BRAND`
- runtime policy: queue capacity, command coalescing windows, topology reboot timing and
  reset-trigger policy
- codecs: `CONFIG_MSG_PACK_ARDUINO` and `CONFIG_MSG_PACK_MQTT`

Use the bundled example as the starting point. The complete reference lives in
[docs/compile-time-configuration.md](https://github.com/labodj/lsh-bridge/blob/main/docs/compile-time-configuration.md).

In a launcher-created installation, `lsh_stack.toml` selects the bridge profile. The
launcher adds the generated PlatformIO configuration for you. From the installation
directory, build the starter profile with:

```bash
platformio run -d bridge -e bridge_release
```

Bridges with the same profile share a binary. Use `python lsh-stack.pyz commands` to see
device-specific USB commands. Once it has joined Wi-Fi and MQTT, the
[bridge upload guide](https://github.com/labodj/labo-smart-home/blob/main/STACK_CONFIG.md#bridge-uploads)
covers subsequent OTA updates.

## Documentation

- [DOCS.md](https://github.com/labodj/lsh-bridge/blob/main/DOCS.md): repository
  documentation map
- [docs/runtime-behavior.md](https://github.com/labodj/lsh-bridge/blob/main/docs/runtime-behavior.md):
  startup, synchronization, diagnostics and MQTT behavior
- [docs/compile-time-configuration.md](https://github.com/labodj/lsh-bridge/blob/main/docs/compile-time-configuration.md):
  build flags and capacity policy
- [LSH reference stack](https://github.com/labodj/labo-smart-home/blob/main/REFERENCE_STACK.md):
  cross-repo runtime model

## Compatibility

Validated baseline:

- ESP32
- Arduino framework
- `pioarduino/platform-espressif32`
- Homie convention v5 through `labodj/homie-v5` 4.2.0 and its maintained
  `bertmelis/espMqttClient` backend

Recommended PlatformIO platform:

```ini
platform = https://github.com/pioarduino/platform-espressif32/releases/download/61.04.00/platform-espressif32.zip
framework = arduino
board = esp32dev
```

The example pins its build platform. CI also checks the moving `stable` alias with the
checkout, so platform changes can be tested independently.

OTA updates only the application image (`firmware.bin`). It does not update bootloader,
partition table or other full-flash artifacts. If the ESP32 platform update changes
those artifacts, validate them explicitly and use a full USB/serial flash when required.

This repository targets ESP32. ESP8266 support would need separate validation and
support work.

## MQTT Diagnostics

The optional host-side tool observes Homie state, heap, uptime and MQTT queue counters.
It is independent of the firmware build and requires Python 3.11+ and Paho MQTT 2.1;
`uv run` supplies the Python dependency without changing system Python:

```bash
uv run tools/mqtt_diagnostics.py panel --broker-host localhost
uv run tools/mqtt_diagnostics.py panel --config /path/to/generated/bridge-ota.json
```

No device or broker is selected implicitly. Passwords come from the generated OTA
configuration or `--password-env VARIABLE`, not command-line literals. For a broker
requiring authentication, supply `--username USER` as well. The tool never prints
credentials. TLS settings in the OTA config are supported, but insecure TLS is rejected.

For a device ID starting with a hyphen, put the options first and use `--` before the
ID, for example `uv run tools/mqtt_diagnostics.py --broker-host localhost -- -hall`.

The default observation is passive and lasts 30 seconds. Retained and live samples are
labelled separately; a retained `ready` is not proof that a device is currently
reachable. Increase `--duration` to cover the device's statistics interval when checking
heap, drop counters or restarts. A missing/not-ready device, observed restart,
increasing drop counter, subscription rejection or broker disconnection returns a
nonzero exit code.

For an explicitly selected test bridge running lsh-bridge, an optional bounded probe
sends invalid boolean payloads to one Homie node:

```bash
uv run tools/mqtt_diagnostics.py panel --broker-host localhost --burst 20 --node 1
```

This verifies broker acknowledgments, not physical I/O or firmware consumption. It
requires the target to advertise `ready` and a settable boolean property. No valid
actuation, retained publication, state restoration, OTA or reboot is implemented. Even
invalid traffic adds load: use a recoverable test bridge. Installation wrappers can add
`--protected-device DEVICE`; bypassing that policy requires `--allow-protected`.

The script is included in the PlatformIO library package under `tools/`. Its tests run
with `npm run test:tools`; when Mosquitto is available they also start and stop a
dedicated loopback-only broker on a temporary port. No test connects to an installation
broker.

## Maintainer Notes

Maintainer workflow notes live in
[DOCS.md](https://github.com/labodj/lsh-bridge/blob/main/DOCS.md#maintainer-notes).
Package smoke and release publishing use `platformio pkg pack`, so exported Markdown
uses absolute links rather than repository-relative links.
