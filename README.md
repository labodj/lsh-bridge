<h1 align="center">
  <img width="96" height="96" alt=""
    src="https://raw.githubusercontent.com/labodj/lsh-bridge/main/assets/lsh-bridge.svg"><br>
  Labo Smart Home Bridge
</h1>

<p align="center">
  <a href="https://homieiot.github.io/"><img
    width="147" height="45" alt="Works with MQTT Homie" src="https://homieiot.github.io/img/works-with-homie.svg"></a>
</p>

<p align="center">
  <a href="https://registry.platformio.org/libraries/labodj/lsh-bridge"><img
    alt="PlatformIO Registry" src="https://badges.registry.platformio.org/packages/labodj/library/lsh-bridge.svg"></a>
  <a href="https://github.com/labodj/lsh-bridge/actions/workflows/ci.yml"><img
    alt="CI" src="https://github.com/labodj/lsh-bridge/actions/workflows/ci.yml/badge.svg?branch=main"></a>
  <a href="https://github.com/labodj/lsh-bridge/releases/latest"><img
    alt="Latest Release" src="https://img.shields.io/github/v/release/labodj/lsh-bridge?display_name=tag&amp;sort=semver"></a>
</p>

**See a light turn on in your app when someone presses the wall button.** The Bridge
connects a wired controller to Wi-Fi through an ESP32. The wall button keeps working if
Wi-Fi goes down.

The Bridge learns the buttons and relays from
[Labo Smart Home Core](https://github.com/labodj/lsh-core) or any controller that speaks
the [same serial protocol](https://github.com/labodj/lsh-protocol). It describes them to
other apps using Homie 5 over MQTT.

**[Build the Bridge](#first-build)** ·
[Expand a project](https://github.com/labodj/labo-smart-home/blob/main/GETTING_STARTED.md#add-a-bridge-later)
· [Choose a board](#use-another-esp32)

## What You Need

To compile the example, install [PlatformIO](https://platformio.org/install). It
downloads the ESP32 toolchain with C++20 support. You can build the Bridge separately
from the controller firmware.

For a working installation, add these three parts.

- A Wi-Fi board supported by `pioarduino/platform-espressif32`.
- A [serial connection](#hardware-integration) between the controller and the ESP32.
  Check the voltage levels before wiring. A 5 V controller needs a level shifter for the
  ESP32's 3.3 V serial port.
- An MQTT broker, the service that passes messages between the Bridge and your apps. The
  Bridge describes the controller using the Homie 5 convention.

## First Build

Download
[lsh-bridge-esp32.zip](https://github.com/labodj/lsh-bridge/releases/latest/download/lsh-bridge-esp32.zip).
Extract the ZIP and open the folder containing `platformio.ini`. In PlatformIO select
**Build**. The first build downloads the pinned packages. You can compile without
hardware, a broker, a launcher or any LSH checkout.

```bash
platformio run
```

Look for `.pio/build/release/firmware.bin`. The board remains untouched.

First test the button and relay on the local Core. For a launcher project, use
`explain NAME` with the controller's local key to check the current mapping. Use the
listed Homie Device ID on the ESP32, even when it differs from that key.

Before pairing this binary with a controller,
[match its name length, capacities and UART settings](https://github.com/labodj/lsh-bridge/blob/main/docs/compile-time-configuration.md#first-bring-up-baseline).
The example accepts names up to seven characters, including `panel` and `kitchen`. Edit
`platformio.ini` in the copy and rebuild. The Core Maxi starter matches these defaults.
For the Mega 2560, Uno and Nano starters, set `CONFIG_MAX_NAME_LENGTH` to at least
`16U`, set `CONFIG_ARDCOM_SERIAL_BAUD` to `115200U` and remove
`-D CONFIG_MSG_PACK_ARDUINO` for JSON on the serial link. Then follow the
[first connection guide](https://github.com/labodj/labo-smart-home/blob/main/GETTING_STARTED.md#connect-one-controller-and-bridge).

### Use another ESP32

The standalone example defaults to `esp32-s3-devkitc1-n16r2`. Set `board`, `rx_pin` and
`tx_pin` in `[hardware]` in the Bridge project's `platformio.local.ini`. See the
[example for a classic ESP32](https://github.com/labodj/lsh-bridge/blob/main/examples/basic-homie-bridge/README.md).
New launcher projects use
[the same local settings](https://github.com/labodj/labo-smart-home/blob/main/STACK_CONFIG.md#choose-an-esp32).

## Embed the Library

Install from the PlatformIO Registry:

```ini
lib_deps =
    ESP32Async/AsyncTCP@3.6.1
    labodj/homie-v5@4.2.2
    labodj/lsh-bridge@4.0.1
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
From a source checkout, run `platformio run -d examples/basic-homie-bridge -e release`.

### First Wi-Fi and MQTT configuration

After flashing the bridge for the first time, join its `LaboSmartHome-<hardware ID>`
Wi-Fi network. Open `http://192.168.123.1` and enter the Wi-Fi and MQTT settings. Set
**Device ID** to the controller's public `name` in `lsh_devices.toml`. The standalone
Maxi uses `kitchen`, Mega 2560 uses `mega2560-fast` and Uno and Nano use
`atmega328p-basic`. The launcher starter uses `panel`. Give each controller a unique
name before connecting more than one.

With the standalone Maxi and the default base topic, the bridge publishes `ready` to
`homie/5/kitchen/$state` when Homie startup completes. For another name, replace
`kitchen` in both topics. A fresh service ping reply on `LSH/kitchen/bridge` should also
report `controller_connected=true` and `runtime_synchronized=true` before you rely on
the controller state.

The
[Homie setup portal guide](https://github.com/labodj/homie-esp8266/blob/develop/docs/advanced-usage/ui-bundle.md)
explains the fields. Follow the
[first controller connection checks](https://github.com/labodj/labo-smart-home/blob/main/GETTING_STARTED.md#connect-one-controller-and-bridge)
to verify that the UART link is synchronized and read the first relay state.

## Hardware Integration

In the
[reference panel](https://github.com/labodj/labo-smart-home/blob/main/HARDWARE_OVERVIEW.md#installation-pattern),
each controller has its own ESP32. They exchange data over a hardware serial port
(UART). The Controllino uses 5 V logic and the ESP32 uses 3.3 V, so a level shifter sits
between the two. The panel guide shows the power supplies and common ground.

## How it works

The Core controls the light locally. The Bridge reads the controller state over serial
and sends it to an MQTT broker. A command from an app travels back over the same
connection.

<picture>
  <source media="(max-width: 640px)" srcset="https://raw.githubusercontent.com/labodj/labo-smart-home/main/assets/how-it-works-mobile.svg">
  <img src="https://raw.githubusercontent.com/labodj/labo-smart-home/main/assets/how-it-works.svg"
    alt="The Core switches a light locally. The optional Bridge adds MQTT.">
</picture>

### Bridge behavior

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

Bridges with the same profile share a binary. Use `python3 lsh-stack.pyz commands`
(Windows `py -3 lsh-stack.pyz commands`) to see device-specific USB commands. Once it
has joined Wi-Fi and MQTT, the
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
- Homie convention v5 through `labodj/homie-v5` 4.2.2 and its maintained
  `bertmelis/espMqttClient` backend

Recommended PlatformIO platform:

```ini
platform = https://github.com/pioarduino/platform-espressif32/releases/download/61.04.00/platform-espressif32.zip
framework = arduino
board = esp32-s3-devkitc1-n16r2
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

## Verify a download

For an immutable [release](https://github.com/labodj/lsh-bridge/releases), follow
**Verify the download** in its notes before using the file. The commands check the
starter ZIP or the attached library archive against the tag, public commit and release
workflow. CI compares the library contents with a fresh PlatformIO installation.

## Maintainer Notes

The example's `profiles.ini` contains the optional build profiles.

- `release` is the starting profile.
- `release_zero_capacity` checks compilation with no actuators or buttons.
- `release_aggressive` uses more aggressive optimization.
- `release_json_serial` uses JSON on the controller UART.
- `release_msgpack_mqtt` uses MessagePack on serial and MQTT.
- `release_json_serial_msgpack_mqtt` uses JSON on serial and MessagePack on MQTT.

The short CI run builds the pinned standalone project and checks `release_json_serial`
and `release_msgpack_mqtt` on `stable`. Critical or mixed changes and **Actions → CI &
Release → Run workflow** test all six profiles on `stable`. Only a version tag starts
publication. The release ZIP waits for its library to be installable from the PlatformIO
Registry.

Maintainer workflow notes live in
[DOCS.md](https://github.com/labodj/lsh-bridge/blob/main/DOCS.md#maintainer-notes).
Package smoke and release publishing use `platformio pkg pack`, so exported Markdown
uses absolute links rather than repository-relative links.
