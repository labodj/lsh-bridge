# Runtime Behavior

This is the operational reference for `lsh-bridge`: startup, topology recovery, MQTT
command handling, diagnostics and Homie integration.

For exact build flags and capacity settings, read
[docs/compile-time-configuration.md](https://github.com/labodj/lsh-bridge/blob/main/docs/compile-time-configuration.md).
For the first-use path and public example, start from the
[README](https://github.com/labodj/lsh-bridge/blob/main/README.md).

## Mental Model

At runtime, the bridge keeps the network view aligned with the controller view without
taking ownership of the physical panel.

That leads to a few rules:

- the controller remains authoritative for runtime actuator state
- MQTT and Homie writes are treated as remote intent until they are valid to send
- cached topology helps the bridge start quickly, but fresh controller details take
  precedence after boot
- bridge-local diagnostics are published separately from controller-backed events
- malformed or stale commands are rejected instead of being replayed later

## Controller Bootstrap and Topology Cache

Startup is non-blocking. If a validated `DEVICE_DETAILS` snapshot is available in ESP32
NVS, the bridge uses it immediately to rebuild MQTT topics and Homie nodes. It still
asks the controller for fresh details and state before treating the runtime as fully
synchronized.

During startup:

- only controller `DEVICE_DETAILS` are cached in NVS
- the cache record uses an explicit byte format with magic, version and checksum
- old or invalid cache records are ignored and rebuilt from the controller
- actuator runtime `STATE` is never persisted
- the bridge requests details immediately, then state as soon as details are confirmed
- while waiting for either reply it repeats a complete request at the bootstrap interval
  (500 ms by default)
- the bridge is fully synchronized only after both phases complete
- device-level `SET_*` writes are rejected while the runtime is not synchronized

If no valid cache is present yet:

- Homie still starts, so setup and OTA remain available
- device-scoped LSH topics are not published until the controller identity is known
- service-topic commands are accepted, but service `PING` cannot be published under a
  device-scoped `bridge` topic until the first validated topology exists

If the controller later reports a different topology:

- the bridge stops trusting runtime state immediately
- controller-backed event payloads are dropped while the old MQTT topology is pending
  replacement
- the new topology is saved to NVS from the main loop
- a `topology_changed` diagnostic is queued when possible
- repeated details, reads, controller BOOT and MQTT reconnects cannot cancel a staged
  migration or restart its deadline
- after the save succeeds, the bridge requests one controlled reboot
- on the next boot, MQTT topics and Homie nodes are rebuilt from the new topology

After a failed save the bridge waits 500 ms by default before trying again. Only a
successful save starts the reboot window (500 ms by default). During this window the
bridge retries the diagnostic at most every 50 ms and allows up to 150 ms for an
accepted publish to drain. The hard deadline applies even if MQTT disconnects.
Acceptance by the client does not guarantee delivery. The next boot queries the
controller again before accepting writes.

### Recovering a missing state

Each valid `STATE` restarts the reconciliation interval, even if its bits are unchanged.
`PING` only updates connectivity. After the link expires, even a ping waiting in the
serial buffer cannot restore writes. A fresh snapshot can restore synchronization in the
same loop that detected a bad frame. Commands queued before the error are still
discarded. After 60 seconds of silence from `STATE` the synchronized bridge requests one
snapshot. A read preserves pending writes. The following defaults govern what happens
next.

- A complete request starts a 500 ms reply deadline. Serial input is processed first, so
  a valid state handled at the deadline wins. Otherwise the bridge suspends writes,
  discards pending batches and immediately requests recovery.
- A partial or refused UART request starts a separate 250 ms retry delay, including
  during startup and recovery. The reply timer starts only after a complete write. Two
  consecutive refusals while synchronized suspend writes even if pings continue. On
  ESP32 with the built-in `Serial1` or `Serial2` the bridge checks the byte count from
  the UART driver, including delimiters and escape sequences. A custom serial object
  must report short writes itself. An accepted write can still lose its reply.
- A valid snapshot restores synchronization once topology is confirmed. An undecodable
  frame also triggers recovery. Each frame must contain one complete object, with only
  whitespace permitted after JSON.

MQTT reconnects leave serial deadlines intact. A queued publication can satisfy a read.
Duplicate snapshots do not restart the publication delay. Continuous changes are
published after at most four settle windows (160 ms by default) while connected. After a
refusal the bridge retries just the outstanding subscriptions or retained destinations
every 500 ms by default, using the latest state. A failed cached `REQUEST_DETAILS` or
`REQUEST_STATE` reply can therefore wait for MQTT without extra serial traffic.

The bridge waits for a successful MQTT SUBACK on both its device and service filters
before accepting LSH actuator writes. It retries only refused filters. The client
handles retransmission of a pending request. A command that started before confirmation
is discarded even if its last fragment arrives later. Check the broker permissions on
both filters if reads work but LSH writes do not. A missing subscription or a failed
`conf` publication does not delay a valid state update. Homie manages its own property
subscriptions.

## Actuator Command Coalescing

The bridge waits for a quiet window before forwarding MQTT or Homie actuator writes. The
default is `50 ms`, set by `CONFIG_ACTUATOR_COMMAND_SETTLE_INTERVAL_MS`. A repeated
pending value does not restart the window.

For a single relay, the bridge sends `SET_SINGLE_ACTUATOR` with its logical ID. A local
button or an active pulse on another relay keeps control of that output. When multiple
writes target one ID before transmission, the latest value wins. An OFF received after
an ON was sent still reaches the controller even if the bridge is waiting for the ON
feedback.

An explicit packed `SET_STATE` replaces all preceding pending writes. Subsequent per-ID
writes update their positions in that pending snapshot. The bridge sends at most one
frame per loop and retries a frame refused by the UART. Reported state always comes from
the controller.

### Optional local priority for debounced outputs

With `CONFIG_ACTUATOR_COMMAND_MIN_INTERVAL_MS` set, each output has its own interval.
The bridge spaces remote writes from the last successful UART write or confirmed
transition. A remote reversal can therefore extend a short pulse. Other eligible outputs
remain independent.

When a synchronized controller reports a local change, that value wins. The bridge
discards any pending request for the same output and ignores requests received before
the interval expires. They never replay. Raw MQTT commands use the first fragment's
arrival time, even if the queue drains later. Homie uses the start of the callback. A
new request at the deadline is eligible. A packed write preserves protected positions
and sends the remaining changes together once every position is eligible.

The interval starts when the bridge observes the change. The first snapshot and
duplicate reports do not start it. A `STATE` frame carries no origin. The bridge treats
the next transition as remote feedback only if a successful write requested that change
on the same output within the interval. An identical local action during that time is
indistinguishable. A command already sent over UART cannot be recalled. Loss of
synchronization clears pending writes and timing history.

## Unstable Command Storm Protection

The bridge forwards stable intent, not endless toggles. A producer cannot keep one
actuator batch open forever by continuously changing desired states.

Stability limits:

- maximum pending batch duration defaults to `1000 ms`
- `CONFIG_ACTUATOR_COMMAND_MAX_PENDING_MS` controls that duration
- maximum accepted mutations in one batch defaults to `32`
- `CONFIG_ACTUATOR_COMMAND_MAX_MUTATION_COUNT` controls that mutation limit

When either limit is exceeded:

- the pending batch is dropped
- desired state is realigned with the last authoritative controller state
- no further frame is sent for that unstable batch
- a bridge-local diagnostic is queued on the MQTT `bridge` topic

## MQTT Inbound Queue Behavior

The espMqttClient callback does not parse and route commands immediately. It validates
complete frames and copies accepted commands into a small bridge-side queue. The main
loop drains that queue with a bounded fairness policy.

Queue behavior:

- queue capacity defaults to `8` complete MQTT frames
- `CONFIG_MQTT_COMMAND_QUEUE_CAPACITY` controls that capacity
- valid fragments are reassembled in one fixed-size buffer before enqueueing
- a SET belongs to the controller session active at its first fragment. It is rejected
  if that session was unsynchronized or ended before processing
- retained commands are ignored
- queue overflow drops the new command instead of blocking the callback
- `CONFIG_MQTT_MAX_COMMANDS_PER_LOOP` controls the idle-UART drain budget

Queue overflow is reported as a bridge-local diagnostic. It is treated as a producer or
backpressure problem, not as a reason to block MQTT callbacks.

Fragment assembly uses the existing maximum command size, with no heap allocation.
Fragments must be contiguous and keep the same total length and topic family. A new
message replaces any incomplete assembly; disconnect requests its reset in the receive
callback, so the main loop never modifies a buffer while it is being copied. No partial
command reaches the decoder or UART. This applies to both JSON and MessagePack.

The bridge yields after Homie, after processing incoming serial data, after the MQTT
command batch and after state publication. This preserves scheduling opportunities
during I/O without yielding between each idle maintenance check. The UART and MQTT work
limits still apply to every iteration.

## Stack use during Homie discovery

The bridge runs Homie, serial decoding, MQTT commands and diagnostics in sequence. With
link-time optimization (LTO), the compiler can reserve local buffers for several of
these operations in the same stack frame. The separate function calls marked `noinline`
keep those buffers out of the discovery path while Homie opens the configuration file.

The `release_aggressive` CI build enables the preallocated Homie MQTT queue and checks
the final GCC stack reports with `.github/scripts/check_stack_usage.py`. It covers
selected frames on that path. Measure the remaining stack on the intended board as well,
including startup, reconnection and normal traffic. The filesystem and application
callbacks use additional stack, and changing queue sizes or compiler options can change
the result.

## Optional Serial MessagePack Framing

When `CONFIG_MSG_PACK_ARDUINO` is enabled, serial MessagePack uses a framed transport.
The LSH payload stays unchanged; the bridge only wraps the serial payload so the UART
receiver can recover frames without relying on stream timeouts.

Framing rules:

- each frame starts with `0xC0`
- the payload escapes `0xC0` and `0xDB`
- each frame ends with `0xC0`

This transport layer is local to the controller UART:

- MQTT payloads are never serial-framed
- ArduinoJson sees only the recovered MessagePack payload
- raw-forwarded serial MessagePack payloads are framed only when they cross the
  controller UART

Serial MessagePack is wire-compatible only with a peer that uses the same framed
transport.

## Homie v5 Model

`lsh-bridge` requires `HOMIE_CONVENTION_VERSION=5` at build time. With the
`labodj/homie-v5` PlatformIO package, the Homie model is published as one retained JSON
document:

```text
homie/5/<device>/$description
```

Each cached controller actuator becomes one Homie node. Its canonical property is
`state`, which is boolean, retained and settable. On the LSH device command topic
`LSH/<device>/IN`, `SET_SINGLE_ACTUATOR` uses integer `0` or `1` for `s` in both JSON
and MsgPack. If an integration publishes `true` or `false` on that topic, send integers
instead. Homie clients keep using the boolean property.

Retention is declared on the advertised Homie property metadata. State publishes rely on
that property metadata instead of overriding the retain flag per message.

Actuator commands are received on:

```text
homie/5/<device>/<actuator-id>/state/set
```

Controller-backed state is mirrored to:

```text
homie/5/<device>/<actuator-id>/state
```

The bridge does not build the `$description` JSON manually. It declares nodes and
properties through the Homie dependency, which owns convention-specific serialization.

## MQTT Topic Split: `events` vs `bridge`

The bridge separates controller-backed traffic from bridge-local traffic:

- `LSH/<device>/events`: controller-backed runtime events such as `NETWORK_CLICK_*`
  payloads and device-level `PING` replies
- `LSH/<device>/bridge`: bridge-local runtime events such as service-level ping replies
  and diagnostics

This prevents an MQTT-side consumer from mistaking a live bridge for a live downstream
controller.

Device-level `PING` is answered on `events` only when both conditions are true:

- the controller link is currently considered connected
- the bridge runtime cache is synchronized with the controller

Service-topic `PING` is answered on `bridge`, never on `events`, whenever the bridge has
a valid device-scoped `bridge` topic. Before the first validated topology is cached, the
service command is accepted but there is no authoritative device identity to publish
under.

Service-topic `BOOT` refreshes the MQTT-side retained mirror from the current controller
cache. Repeated requests share the pending retry and are suppressed once the mirror is
fresh. Reconnecting restores the complete mirror. Ordinary state changes update the
retained state and just the affected Homie properties.

The `controller_connected` field becomes `true` only after the bridge has decoded at
least one valid controller frame in the current boot session and that frame is inside
the configured liveness timeout. Unknown payloads can still be forwarded as events. Only
validated controller messages refresh the timeout.

## Homie Setup Mode and `HOMIE_RESET`

Homie already enters configuration/setup mode when its stored configuration is invalid
or missing. `lsh-bridge` uses that behavior directly.

Setup behavior:

- brand-new or already-reset devices enter setup/AP mode through `Homie.setup()`
- Homie serves its built-in offline configuration page; no filesystem or UI upload is
  needed
- setup tests Wi-Fi and MQTT before saving and preserves the logical device ID during
  reconfiguration
- Homie's physical reset trigger remains enabled by default
- hold the default trigger for at least 5 seconds and release before 15 seconds to
  reopen configuration without erasing the saved settings
- hold for at least 15 seconds and release to factory-reset the Homie configuration
- unattended ESP32 bridge boards can disable that trigger through
  `BridgeOptions::disableResetTrigger` or `CONFIG_LSH_BRIDGE_DISABLE_RESET_TRIGGER=1`
- `BridgeOptions::disableWifiSleep` disables ESP32 Wi-Fi modem sleep by default
- `BridgeOptions::disableLedFeedback` disables Homie LED feedback by default
- when `HOMIE_RESET` is defined, the bridge calls `Homie.reset()` only if a valid stored
  Homie configuration exists

`HOMIE_RESET` and the MQTT `SYSTEM_RESET` command remain destructive factory resets;
they must not be used merely to change Wi-Fi or MQTT credentials. After onboarding, the
hotspot and web server close in normal mode. Losing Wi-Fi alone does not reopen setup.

Homie owns copies of node and property metadata, so the bridge only needs a temporary
decimal ID while constructing each actuator node. Registered nodes still live for the
whole boot session; topology changes continue to use the controlled reboot workflow.

## Bridge-local Diagnostics on `bridge`

Diagnostics are emitted from the main loop, not directly from callbacks. The bridge does
not publish MQTT while already inside the MQTT client's message callback.

Diagnostic kinds currently emitted:

- `stale_command_dropped`
- `actuator_batch_cancelled`
- `serial_request_failed`
- `state_refresh_timeout`
- `actuator_command_storm_dropped`
- `mqtt_queue_overflow`
- `mqtt_command_rejected`
- `homie_command_rejected`
- `topology_changed`
- `last_reset_phase`

### `stale_command_dropped`

The `count` field reports SET commands rejected because their original controller
session was unavailable or had already ended. A service-topic request remains
independent of this check.

### Synchronization faults

The `count` field in `actuator_batch_cancelled` counts pending batches discarded on
session loss or desynchronization. One batch can contain several commands.
`serial_request_failed` counts incomplete UART requests for details or state.
`state_refresh_timeout` counts complete refresh requests that received no valid reply by
the deadline while synchronized.

The bridge aggregates these counts and `stale_command_dropped`, with at most one
publication attempt per kind per second. Counts saturate at 65,535. The three
synchronization counts survive MQTT reconnects until the local client accepts them or
the bridge reboots.

### `actuator_command_storm_dropped`

Logical payload shape:

```json
{
  "event": "diagnostic",
  "kind": "actuator_command_storm_dropped",
  "pending_ms": 1000,
  "mutation_count": 32
}
```

Fields:

- `pending_ms`: how long the unstable actuator batch stayed open
- `mutation_count`: accepted command changes merged into the dropped batch

### `mqtt_queue_overflow`

Logical payload shape:

```json
{
  "event": "diagnostic",
  "kind": "mqtt_queue_overflow",
  "dropped_device_commands": 7,
  "dropped_service_commands": 2
}
```

Fields:

- `dropped_device_commands`: device-topic commands dropped because the inbound queue was
  full
- `dropped_service_commands`: service-topic commands dropped because the inbound queue
  was full

### `mqtt_command_rejected`

Logical payload shape:

```json
{
  "event": "diagnostic",
  "kind": "mqtt_command_rejected",
  "rejected_retained_commands": 3,
  "rejected_oversize_commands": 1,
  "rejected_fragmented_commands": 2,
  "rejected_malformed_commands": 4,
  "rejected_controller_event_commands": 1,
  "rejected_unsupported_forward_commands": 1
}
```

Fields:

- `rejected_retained_commands`: retained MQTT commands rejected because replaying them
  after reconnect could apply stale intent
- `rejected_oversize_commands`: MQTT commands rejected before enqueue because they
  exceeded the fixed inbound command buffer
- `rejected_fragmented_commands`: MQTT commands rejected because fragment offsets,
  lengths, total size or topic family are inconsistent; normal fragmentation is accepted
- `rejected_malformed_commands`: MQTT commands whose delivery shape was acceptable but
  whose payload was not valid JSON/MessagePack for the active codec or did not contain a
  valid `p` command id
- `rejected_controller_event_commands`: controller-originated event commands rejected
  from MQTT command topics
- `rejected_unsupported_forward_commands`: unsupported MQTT commands dropped because
  they could not be forwarded safely to the controller

Notes:

- when MQTT uses MessagePack, the wire encoding is MessagePack but the logical structure
  is the same
- queue overflow and command-rejection diagnostics are aggregated before publish
- session-specific command warnings are cleared when MQTT disconnects

### `homie_command_rejected`

Logical payload shape:

```json
{
  "event": "diagnostic",
  "kind": "homie_command_rejected",
  "rejected_homie_desync_commands": 1,
  "rejected_homie_invalid_payload_commands": 2,
  "rejected_homie_stage_failed_commands": 3
}
```

Fields:

- `rejected_homie_desync_commands`: Homie actuator writes consumed while the bridge was
  not synchronized with the controller
- `rejected_homie_invalid_payload_commands`: Homie actuator writes rejected because the
  value was not a valid boolean command
- `rejected_homie_stage_failed_commands`: valid Homie actuator writes that could not be
  staged into the pending actuator batch

Homie property callbacks intentionally continue to consume these writes. The diagnostic
lets a caller observe the rejection without making Homie redeliver stale writes.

### `service_ping_reply`

Logical payload shape:

```json
{
  "event": "service_ping_reply",
  "controller_connected": true,
  "runtime_synchronized": true,
  "bootstrap_phase": "synced"
}
```

Fields:

- `controller_connected`: whether the bridge currently sees the downstream controller as
  alive
- `runtime_synchronized`: whether the bridge runtime cache is synchronized with the
  controller
- `bootstrap_phase`: high-level bridge sync phase

Current `bootstrap_phase` values:

- `waiting_details`
- `waiting_state`
- `synced`
- `topology_migration_pending_reboot`

### `last_reset_phase`

Logical payload shape:

```json
{
  "event": "diagnostic",
  "kind": "last_reset_phase",
  "phase": "homie_loop",
  "phase_ms": 2593000,
  "boot_count": 6
}
```

Fields:

- `phase`: bridge loop phase last recorded in RTC memory before this boot
- `phase_ms`: `millis()` value captured with that phase
- `boot_count`: bridge-local RTC boot counter captured before the current boot
  increments it

This diagnostic is retained by design. It describes the previous boot, not a
current-session warning, so late subscribers can still inspect the last observed reset
phase after recovery.

## What May Evolve

The diagnostic examples above describe the current logical payloads. Treat them as
operational signals rather than a versioned API. These details may evolve:

- exact diagnostic field set
- when pending diagnostics are aggregated, cleared or reset
- queue indexing and critical-section implementation details
- internal document pool sizing

Consumers can rely on the documented high-level behavior rather than internal scheduling
details.

## Read Next

- [Compile-time configuration](https://github.com/labodj/lsh-bridge/blob/main/docs/compile-time-configuration.md)
- [Bridge README](https://github.com/labodj/lsh-bridge/blob/main/README.md)
- [LSH reference stack](https://github.com/labodj/labo-smart-home/blob/main/REFERENCE_STACK.md)
- [LSH troubleshooting guide](https://github.com/labodj/labo-smart-home/blob/main/TROUBLESHOOTING.md)
