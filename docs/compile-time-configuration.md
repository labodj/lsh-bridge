# Compile-time Configuration

`lsh-bridge` is built for small ESP32 firmware images, fixed buffers and predictable
runtime behavior. Because of that, capacities, topic names, serial settings, codecs and
Homie identity are compile-time choices passed through PlatformIO `build_flags`.

Start from the bundled
[basic Homie bridge example](https://github.com/labodj/lsh-bridge/tree/main/examples/basic-homie-bridge)
and change one category at a time. For runtime behavior, startup semantics and
diagnostics, read
[docs/runtime-behavior.md](https://github.com/labodj/lsh-bridge/blob/main/docs/runtime-behavior.md).

## First Bring-up Baseline

The bundled `release` matches the public multi-device controller example (`j1` and
`j2`): UART at 250000 baud with MsgPack, MQTT with JSON, and room for 12 actuators, 12
buttons and a 7-character device name.

For an installation made with the
[stack launcher](https://github.com/labodj/labo-smart-home#quick-start), run
`python lsh-stack.pyz setup` from its root. The launcher derives the bridge flags for
your controllers. For a manually configured bridge:

1. Open the controller's `lsh_devices.toml`. Read the public `name` under
   `[devices.<key>]` and count its actuators and buttons. Across all controllers sharing
   this bridge binary, allow for the longest name and the largest of each count.
2. In
   [the example's build flags](https://github.com/labodj/lsh-bridge/blob/main/examples/basic-homie-bridge/platformio.ini),
   check the three limits before compiling. The example uses `CONFIG_MAX_NAME_LENGTH=7U`
   so that `panel` and `kitchen` both fit. An embedding with no flag defaults to `4U`.
3. Match the controller's serial baud and codec to the bridge. Keep the example MQTT
   topics and codec unless your MQTT client or coordinator uses different settings.

If the bridge logs `Device name is too long for this bridge build.`, check the public
name against the compiled limit. After provisioning, request a
[service ping](https://github.com/labodj/labo-smart-home/blob/main/TROUBLESHOOTING.md#send-a-service-ping).
A fresh reply with both `controller_connected=true` and `runtime_synchronized=true`
confirms that the bridge has received the controller's topology and state. See
[runtime behavior](https://github.com/labodj/lsh-bridge/blob/main/docs/runtime-behavior.md#service_ping_reply)
for the reply fields.

## Board and UART

A Wi-Fi ESP32 board needs Arduino support in your PlatformIO platform and a free UART.
In the example, set `board`, `rx_pin` and `tx_pin` together under `[hardware]` in
`platformio.local.ini`. The base file supplies the ESP32-S3 N16R2 defaults and passes
the pin values to `CONFIG_ARDCOM_SERIAL_RX_PIN` and `CONFIG_ARDCOM_SERIAL_TX_PIN`. Use
Arduino pin numbers. The pins must differ. On boards using GPIO numbering the compiler
also checks input and output capability. Check your module's pinout for flash, PSRAM,
USB, strapping and other board-specific uses before connecting anything.

The example uses LittleFS. `min_spiffs.csv` is the name of the partition table provided
by the platform. Keep the table consistent with the bootloader and existing flash layout
on the target.

## Capacity and Validation

| Macro                    | Default | What it affects                                                                                         |
| ------------------------ | ------- | ------------------------------------------------------------------------------------------------------- |
| `CONFIG_MAX_ACTUATORS`   | `12U`   | Maximum actuators accepted from the controller; sizes static ETL containers, state buffers and payloads |
| `CONFIG_MAX_BUTTONS`     | `12U`   | Maximum buttons or clickables accepted from the controller                                              |
| `CONFIG_MAX_NAME_LENGTH` | `4U`    | Maximum controller device-name length; also contributes to MQTT topic buffer sizing                     |

These limits are validation rules, not display-only settings. If the controller reports
more resources than the bridge was compiled for, or a longer device name than
`CONFIG_MAX_NAME_LENGTH`, the bridge rejects the topology.

`CONFIG_MAX_ACTUATORS` and `CONFIG_MAX_BUTTONS` may be zero for controller profiles
without that resource type. The bridge keeps the logical capacity at zero while
reserving the single internal slot required by ETL's fixed-capacity vector
implementation.

Controller names are also MQTT topic segments. The bridge therefore accepts only ASCII
letters, digits, `_` and `-`. For projects created with the LSH launcher, use a unique
Homie ID of 1–32 lowercase letters, digits or hyphens. The local Core key can be
different.

## Serial Bridge Settings

| Macro                                                | Default      | What it affects                                             |
| ---------------------------------------------------- | ------------ | ----------------------------------------------------------- |
| `CONFIG_ARDCOM_SERIAL_RX_PIN`                        | `16U`        | ESP32 RX pin used by `ControllerSerialLink::begin()`        |
| `CONFIG_ARDCOM_SERIAL_TX_PIN`                        | `17U`        | ESP32 TX pin used by `ControllerSerialLink::begin()`        |
| `CONFIG_ARDCOM_SERIAL_BAUD`                          | `250000U`    | Fixed positive UART baud rate shared with the controller    |
| `CONFIG_ARDCOM_SERIAL_MSGPACK_FRAME_IDLE_TIMEOUT_MS` | `5U`         | Positive silence limit for incomplete MsgPack frames        |
| `CONFIG_ARDCOM_SERIAL_MAX_RX_BYTES_PER_LOOP`         | mode-derived | Raw UART byte budget consumed by one serial-processing pass |

Internally the bridge keeps two serial size classes:

- `SERIAL_RX_BUFFER_SIZE`: enough for one complete inbound controller payload
- `SERIAL_MAX_RX_BYTES_PER_LOOP`: fairness budget for one bridge loop iteration

The receive buffer follows the capacity limits and selected codec. Set
`CONFIG_ARDCOM_SERIAL_MAX_RX_BYTES_PER_LOOP` to adjust the byte budget. The two ends of
the link share only the baud rate, codec, ping interval and connection timeout. Each
receiver controls its own frame recovery and retries.

## MQTT Topic Layout

| Macro                       | Default              | What it affects                                                         |
| --------------------------- | -------------------- | ----------------------------------------------------------------------- |
| `CONFIG_MQTT_TOPIC_BASE`    | `"LSH"`              | Root prefix for device-scoped topics                                    |
| `CONFIG_MQTT_TOPIC_INPUT`   | `"IN"`               | Device-specific inbound command suffix                                  |
| `CONFIG_MQTT_TOPIC_STATE`   | `"state"`            | Authoritative compact state publish suffix                              |
| `CONFIG_MQTT_TOPIC_CONF`    | `"conf"`             | Controller topology/configuration publish suffix                        |
| `CONFIG_MQTT_TOPIC_EVENTS`  | `"events"`           | Controller-backed runtime events, including device-level `PING` replies |
| `CONFIG_MQTT_TOPIC_BRIDGE`  | `"bridge"`           | Bridge-local diagnostics and service-level replies                      |
| `CONFIG_MQTT_TOPIC_SERVICE` | `"LSH/Node-RED/SRV"` | Broadcast/service topic subscribed independently from device name       |

| QoS Macro                          | Default | What it affects                             |
| ---------------------------------- | ------- | ------------------------------------------- |
| `CONFIG_MQTT_QOS_DEVICE_COMMANDS`  | `2U`    | Device-scoped command subscription QoS      |
| `CONFIG_MQTT_QOS_SERVICE_COMMANDS` | `1U`    | Bridge service-topic subscription QoS       |
| `CONFIG_MQTT_QOS_CONF`             | `1U`    | Retained topology/configuration publish QoS |
| `CONFIG_MQTT_QOS_STATE`            | `1U`    | Retained actuator-state publish QoS         |
| `CONFIG_MQTT_QOS_EVENTS`           | `2U`    | Controller-backed runtime event publish QoS |
| `CONFIG_MQTT_QOS_BRIDGE`           | `1U`    | Bridge-local diagnostic/service-reply QoS   |

Topic buffer sizes are derived from these strings plus `CONFIG_MAX_NAME_LENGTH`.
`lsh-bridge` does not expose public `CONFIG_MQTT_*_LENGTH` settings.

## Homie Convention and Identity

| Macro                           | Default           | What it affects                                               |
| ------------------------------- | ----------------- | ------------------------------------------------------------- |
| `HOMIE_CONVENTION_VERSION`      | required `5`      | Homie convention compiled by the `labodj/homie-v5` dependency |
| `CONFIG_HOMIE_FIRMWARE_NAME`    | `"lsh-homie"`     | Firmware name exposed through Homie                           |
| `CONFIG_HOMIE_FIRMWARE_VERSION` | Library version   | Firmware version exposed through Homie                        |
| `CONFIG_HOMIE_BRAND`            | `"LaboSmartHome"` | Homie brand string exposed by the bridge                      |

`HOMIE_CONVENTION_VERSION=5` must be passed by the embedding PlatformIO environment. The
Homie dependency compiles its own translation units, so it must see the same convention
selector as `lsh-bridge`. The Bridge validates this at compile time and pins
`labodj/homie-v5` to `4.2.1` in
[`library.json`](https://github.com/labodj/lsh-bridge/blob/main/library.json).

The embedding firmware should list `ESP32Async/AsyncTCP@3.6.1` directly in `lib_deps`.
The MQTT backend already depends on it transitively, but the direct firmware entry makes
the backend's conditional ESP32 transport header visible to PlatformIO's Library
Dependency Finder. PlatformIO resolves both declarations to one installed package.

The identity macros must expand to string literals because the Homie dependency builds
its firmware identity through macro concatenation.

## Liveness Timers

| Macro                                      | Default                                      | What it affects                                                         |
| ------------------------------------------ | -------------------------------------------- | ----------------------------------------------------------------------- |
| `CONFIG_PING_INTERVAL_CONTROLLINO_MS`      | `10000U`                                     | Minimum spacing between `PING_` frames sent to the controller           |
| `CONFIG_CONNECTION_TIMEOUT_CONTROLLINO_MS` | `CONFIG_PING_INTERVAL_CONTROLLINO_MS + 200U` | Time after the last controller frame before the link is considered lost |

Match both values to the Core. Use a positive ping interval and a longer connection
timeout, up to 65,535 ms. Allow time for transmission and other work on each board.

## Runtime Policy Settings

The Bridge checks elapsed time on a 32-bit clock. Keep runtime intervals and the MsgPack
frame idle timeout in 1..2,147,483,647 ms so a slow iteration can still notice a
deadline after the clock wraps. The state publish window supports 0..536,870,911 ms
because a burst can delay publication for up to four windows. Use zero for immediate
state publication.

| Macro                                        | Default  | What it affects                                                                |
| -------------------------------------------- | -------- | ------------------------------------------------------------------------------ |
| `CONFIG_BOOTSTRAP_REQUEST_INTERVAL_MS`       | `500U`   | Wait after a successful request during startup or recovery                     |
| `CONFIG_SERIAL_REQUEST_TX_RETRY_MS`          | `250U`   | Wait after an incomplete or refused details or state request on the UART       |
| `CONFIG_STATE_REFRESH_TIMEOUT_MS`            | `500U`   | Reply deadline for one complete state request while synchronized               |
| `CONFIG_MQTT_RETRY_INTERVAL_MS`              | `500U`   | Delay before retrying failed subscriptions and retained publications           |
| `CONFIG_TOPOLOGY_SAVE_RETRY_INTERVAL_MS`     | `500U`   | Delay from completion of a failed NVS save to the next attempt                 |
| `CONFIG_TOPOLOGY_REBOOT_GRACE_MS`            | `500U`   | Maximum time from a successful save to the reboot request                      |
| `CONFIG_STATE_RECONCILE_INTERVAL_MS`         | `60000U` | Request a fresh snapshot after this long without STATE, even if PINGs continue |
| `CONFIG_STATE_PUBLISH_SETTLE_INTERVAL_MS`    | `40U`    | Quiet window before received authoritative state is mirrored to MQTT and Homie |
| `CONFIG_MQTT_COMMAND_QUEUE_CAPACITY`         | `8U`     | Complete MQTT frames buffered while the serial side is busy                    |
| `CONFIG_MQTT_MAX_COMMANDS_PER_LOOP`          | `8U`     | Queued MQTT commands drained in one loop iteration while the UART is idle      |
| `CONFIG_ACTUATOR_COMMAND_SETTLE_INTERVAL_MS` | `50U`    | Quiet window used to coalesce actuator writes before transmission              |
| `CONFIG_ACTUATOR_COMMAND_MIN_INTERVAL_MS`    | Unset    | Optional per-output write spacing and priority for local changes               |
| `CONFIG_ACTUATOR_COMMAND_MAX_PENDING_MS`     | `1000U`  | Maximum lifetime of one unstable pending actuator batch                        |
| `CONFIG_ACTUATOR_COMMAND_MAX_MUTATION_COUNT` | `32U`    | Maximum accepted mutations merged into one pending actuator batch              |
| `CONFIG_LSH_BRIDGE_DISABLE_RESET_TRIGGER`    | `0`      | Default for `BridgeOptions::disableResetTrigger`                               |

These deadlines are independent. Changing bootstrap to `250U` leaves the reconciliation
interval at 60 seconds and the reply deadline at 500 ms. A longer reply deadline gives a
slow controller more time to respond and extends the window during which the bridge may
still accept actuator writes. See
[state recovery](https://github.com/labodj/lsh-bridge/blob/main/docs/runtime-behavior.md#recovering-a-missing-state).

Leave `CONFIG_ACTUATOR_COMMAND_MIN_INTERVAL_MS` unset to keep the default timing and
memory layout. For controllers with a relay debounce, choose a positive interval
slightly longer than that debounce and shorter than
`CONFIG_ACTUATOR_COMMAND_MAX_PENDING_MS`. For example, try `105U` for a 100 ms debounce
on a test bench. This enables
[local priority](https://github.com/labodj/lsh-bridge/blob/main/docs/runtime-behavior.md#optional-local-priority-for-debounced-outputs).
Budget two 32-bit timestamps per configured actuator slot, three actuator masks, one
32-bit timestamp per MQTT queue slot and two more for assembly and processing, plus
alignment. Check the implementation storage limit and measure switching times before
deployment.

`CONFIG_MQTT_COMMAND_QUEUE_CAPACITY` costs RAM directly because each queued command owns
one fixed-size command buffer. `CONFIG_MQTT_MAX_COMMANDS_PER_LOOP` is a fairness
setting, not a capacity setting.

Leave Homie's physical reset trigger enabled for workbench bring-up. For unattended
bridge boards where GPIO0/BOOT must not open configuration or factory-reset the device,
set `CONFIG_LSH_BRIDGE_DISABLE_RESET_TRIGGER=1` or configure
`BridgeOptions::disableResetTrigger`.

## Implementation Storage

| Macro                                 | Default | What it affects                                                   |
| ------------------------------------- | ------- | ----------------------------------------------------------------- |
| `CONFIG_LSH_BRIDGE_IMPL_STORAGE_SIZE` | `3072U` | Static byte storage reserved inside the public `LSHBridge` facade |

The bridge keeps its implementation opaque without heap allocation. Most projects can
leave this unset. If an unusual capacity profile makes the hidden implementation larger
than the default storage, compilation fails with a clear `static_assert` and the
embedding project can raise this value.

The default reservation is 3072 bytes. In the public ESP32 release example, the
implementation occupies 2328 bytes in 1.9.3, down from 2496 bytes in 1.9.2. The
remaining space accommodates different capacity profiles. Homie's metadata copies use
heap storage when nodes are constructed.

The MQTT side also keeps two size classes:

- `MQTT_COMMAND_MESSAGE_MAX_SIZE`: queue slot size for inbound commands
- `MQTT_PUBLISH_MESSAGE_MAX_SIZE`: temporary buffer for outbound MQTT payloads,
  including retained `conf` topology publishes

The outbound publish buffer is the only buffer that scales with worst-case
`DEVICE_DETAILS`; inbound commands do not pay that topology worst-case cost.

## Built-in Topology Cache

`lsh-bridge` persists the last validated controller `DEVICE_DETAILS` snapshot in ESP32
NVS. This behavior is built in and does not currently expose public `CONFIG_*` settings.

Important details:

- only topology is persisted: device name, actuator IDs and button IDs
- the stored record uses an explicit byte format with magic, version and checksum
- invalid cache records are rebuilt from the controller
- runtime actuator `STATE` is never written to flash
- the cache is written only after the controller confirms a real topology change
- the controller remains authoritative on every boot

The compile-time limits that constrain this cache are `CONFIG_MAX_ACTUATORS`,
`CONFIG_MAX_BUTTONS` and `CONFIG_MAX_NAME_LENGTH`.

## Codec and Behavior Flags

| Macro                     | Default   | What it affects                                                                  |
| ------------------------- | --------- | -------------------------------------------------------------------------------- |
| `CONFIG_MSG_PACK_ARDUINO` | undefined | Controller serial side uses framed MessagePack instead of newline-delimited JSON |
| `CONFIG_MSG_PACK_MQTT`    | undefined | MQTT payloads use MessagePack instead of JSON text                               |
| `LSH_DEBUG`               | undefined | Enables debug logging when `BridgeOptions::loggingMode` is `AutoFromBuild`       |
| `HOMIE_RESET`             | undefined | Erases a valid Homie configuration once, then reboots into setup/AP mode         |

If serial and MQTT use the same codec, the bridge can forward some inbound command
payloads without re-encoding. If only one side uses MessagePack, the bridge deserializes
and serializes again between formats.

Serial MessagePack framing affects only the controller link. MQTT payloads are not
framed, and the logical LSH payload format stays the same.

## ETL Profile Override

`lsh-bridge` ships with a default
[`include/etl_profile.h`](https://github.com/labodj/lsh-bridge/blob/main/include/etl_profile.h)
for the standard Arduino/PlatformIO case. It keeps ETL compiler/platform detection on
the normal auto-detect path and applies only the bridge's default ETL policy flags.

If an embedding project needs different ETL behavior:

1. Create a small project-local override header, for example
   `include/lsh_etl_profile_override.h`.
2. Pass `-D LSH_ETL_PROFILE_OVERRIDE_HEADER=\"lsh_etl_profile_override.h\"`.
3. Redefine only the ETL macros that must change.

Example:

```cpp
// include/lsh_etl_profile_override.h
#pragma once

#undef ETL_VERBOSE_ERRORS
#define ETL_THROW_EXCEPTIONS
```

The bundled example demonstrates this hook through
[examples/basic-homie-bridge/include/lsh_etl_profile_override.h](https://github.com/labodj/lsh-bridge/blob/main/examples/basic-homie-bridge/include/lsh_etl_profile_override.h)
and the matching PlatformIO build flag.

## Runtime Behaviors Outside `CONFIG_*`

Some bridge behavior is runtime-managed rather than compile-time configured:

- bridge-local diagnostics published on the MQTT `bridge` topic
- diagnostic payload shapes and aggregation policy
- the NVS-backed `DEVICE_DETAILS` cache write policy
- queue indexing, critical sections and document pool sizing

Those behaviors are documented in
[docs/runtime-behavior.md](https://github.com/labodj/lsh-bridge/blob/main/docs/runtime-behavior.md).

## PlatformIO Example

The `release_aggressive` example uses link-time optimization (LTO). On Arduino-ESP32
4.0.0, the order of TLS headers can give the same Mbed TLS fields different names in
different translation units. The example sets `-DMBEDTLS_ALLOW_PRIVATE_ACCESS=` for the
whole firmware to match ESP-IDF's empty definition before any header is read. Keep the
trailing `=`. CI treats inconsistent type definitions as link errors (`-Werror=odr`) in
this profile. The library does not export the flag to consumers.

Use the runnable
[platformio.ini](https://github.com/labodj/lsh-bridge/blob/main/examples/basic-homie-bridge/platformio.ini)
for a first build. The
[extra profiles](https://github.com/labodj/lsh-bridge/blob/main/examples/basic-homie-bridge/profiles.ini)
inherit the same settings. To override a default for all profiles, add its `-D`
definition to `[base_configs]`. For example, to move the service topic to
`house/control`, add `-D CONFIG_MQTT_TOPIC_SERVICE=\"house/control\"` and set the
Coordinator or Node-RED service topic to match.
