<h1 align="center">
  <img width="96" height="96" alt=""
    src="https://raw.githubusercontent.com/labodj/lsh-protocol/main/assets/lsh-protocol.svg"><br>
  Labo Smart Home Protocol
</h1>

<p align="center">
  <a href="https://github.com/labodj/lsh-protocol/actions/workflows/ci.yml"><img
    alt="CI" src="https://github.com/labodj/lsh-protocol/actions/workflows/ci.yml/badge.svg"></a>
  <a href="https://github.com/labodj/lsh-protocol/releases/latest"><img
    alt="Latest Release" src="https://img.shields.io/github/v/release/labodj/lsh-protocol?display_name=tag&amp;sort=semver"></a>
</p>

**Build your own controller, bridge or integration.** This specification
describes how [Labo Smart Home](https://github.com/labodj/labo-smart-home)
devices exchange messages, from listing the relays to switching one on.

Compare the bytes your code sends with the reference examples in any language.
If you use the standard firmware, the message definitions are already included.

**[See an exchange](#a-complete-two-relay-exchange)** ·
[Look up a message](./shared/lsh_protocol.md) ·
[Check your encoding](./shared/lsh_protocol_golden_payloads.json)

## Where This Fits

The controller and bridge exchange messages over a serial connection. The bridge
also carries messages over MQTT, so software on another computer can participate.
The [roles guide](./docs/profiles-and-roles.md) explains what each participant
sends and when.

### A complete two-relay exchange

This example uses newline-delimited JSON on the controller UART. The details
declare actuator IDs 1 and 5 in that order. In each state byte, bit 0 therefore
belongs to ID 1 and bit 1 to ID 5.

| Sender     | Payload                                      | What the receiver learns or does   |
| ---------- | -------------------------------------------- | ---------------------------------- |
| Controller | `{"p":4}`                                    | The controller has restarted.      |
| Bridge     | `{"p":10}`                                   | Ask for the device details.        |
| Controller | `{"p":1,"v":3,"n":"panel","a":[1,5],"b":[]}` | IDs 1 and 5 are present.           |
| Bridge     | `{"p":11}`                                   | Ask for the current outputs.       |
| Controller | `{"p":2,"s":[2]}`                            | Only relay 5 is on.                |
| Bridge     | `{"p":13,"i":1,"s":1}`                       | Turn on relay 1.                   |
| Controller | `{"p":2,"s":[3]}`                            | Both relays are now on.            |

The same logical payloads can use framed MsgPack. The
[golden vectors](./shared/lsh_protocol_golden_payloads.json) give individual
byte-level examples for testing a codec.

### Implementations

The protocol is shared by these repositories:

- `lsh-core`: the firmware-side controller implementation
- `lsh-bridge`: the serial-to-MQTT bridge implementation
- `labo-smart-home-coordinator`: the standalone automation coordinator
- `node-red-contrib-lsh-logic`: the Node-RED package built around the coordinator

The current public stack is documented from the user-facing side here:

- [LSH reference stack](https://github.com/labodj/labo-smart-home/blob/main/REFERENCE_STACK.md)
- [LSH glossary](https://github.com/labodj/labo-smart-home/blob/main/GLOSSARY.md)
- [LSH FAQ](https://github.com/labodj/labo-smart-home/blob/main/FAQ.md)

This repository stays lower level. It explains the contract and gives maintainers
one place to update it before regenerating the consumer-specific outputs.

## Documentation

The full documentation map lives in [DOCS.md](./DOCS.md). Start there when you
need to choose between the generated wire reference, the hand-written roles
guide, and the consumer integration flow.

For a practical reading path:

- read [profiles and roles](./docs/profiles-and-roles.md) before designing a
  bridge, gateway, or coordinator;
- keep [the generated reference](./shared/lsh_protocol.md) open when writing
  encoders, decoders, tests, or generated constants;
- use [the generated JSON Schema](./shared/lsh_protocol.schema.json) when
  validating payload fixtures or external integrations;
- use the
  [LSH reference stack](https://github.com/labodj/labo-smart-home/blob/main/REFERENCE_STACK.md)
  for the current public MQTT/Homie orchestration profile.

## Repository Contents

- `shared/lsh_protocol.json`
  The compact protocol specification. Edit this when the wire contract changes.
- [`shared/frame_reader.hpp`](https://github.com/labodj/lsh-protocol/blob/main/shared/frame_reader.hpp)
  The reference ArduinoJson adapter. Core and Bridge ship local copies generated
  by their update command. Other implementations can use any compatible decoder.
- [`shared/msgpack_frame_receiver.hpp`](./shared/msgpack_frame_receiver.hpp)
  A standalone C++17 UART receiver for the escaped MsgPack stream. Supply the
  four delimiter and escape constants and a caller-owned buffer. Feed bytes
  with `consumeByte`. On `FrameComplete`, read `frameLength()` bytes and call
  `reset()`. An invalid escape or overflow discards the frame at the closing
  delimiter. `resetIfIdle` abandons an unfinished frame on timeout. UART reads,
  timeouts and payload decoding remain under the implementation's control.
- `shared/lsh_protocol_golden_payloads.json`
  Human-readable examples plus `wireVectors` with logical payload, raw MQTT MsgPack
  and escaped UART bytes (hex). The native core receiver, native bridge writers and
  command decoders, and coordinator codec all replay the same vectors.
- `shared/lsh_protocol.md`
  Generated reference documentation. Do not edit it by hand.
- `shared/lsh_protocol.schema.json`
  Generated JSON Schema for base protocol payload validation. Do not edit it by
  hand.
- `shared/lsh_protocol_manifest.json`
  Generated drift manifest containing input, shared artifact, and expected
  consumer artifact SHA-256 hashes. Do not edit it by hand.
- `DOCS.md`
  The documentation map for this repository.
- `docs/profiles-and-roles.md`
  Hand-written guidance for implementers. This is where the protocol semantics
  are explained in normal language.
- `tools/generate_lsh_protocol.py`
  The generator used by this repository and by vendored consumer copies.

## Scope

This repo owns:

- wire command IDs
- compact JSON keys
- click type IDs
- protocol compatibility metadata
- golden payload examples
- generated protocol documentation
- role-neutral guidance for implementers

This repo does not own:

- firmware behavior
- bridge policy
- Node-RED business logic
- Homie projection or Home Assistant discovery
- physical device configuration

That separation matters. A protocol repository should be predictable, stable, and
easy to audit. Runtime behavior belongs in the repositories that implement the
protocol.

## Compatibility Model

The compatibility agreement is intentionally simple.

`BOOT` is a re-sync signal. It does not negotiate protocol versions. Runtime
compatibility is checked later, when a peer receives `DEVICE_DETAILS`.

`DEVICE_DETAILS.v` carries the wire protocol major. If it matches the locally
compiled `wireProtocolMajor`, the peers may continue the handshake. If it does
not match, the payload must be rejected.

Keep these two values separate:

- `wireProtocolMajor` decides runtime wire compatibility.
- `specRevision` tracks the source-of-truth revision used to generate docs and
  code.

`specRevision` is useful for humans, CI, and vendoring checks. It is not a wire
negotiation mechanism.

## Transport Model

LSH logical payloads are transport-agnostic. The same command can travel over
serial, MQTT, or another profile-defined transport as long as the payload shape
stays valid.

The current shared transport rules are:

- JSON over serial: newline-delimited JSON
- MsgPack over serial: `END + escaped(payload) + END`, with `END = 0xC0`,
  `ESC = 0xDB`, `ESC_END = 0xDC`, and `ESC_ESC = 0xDD`
- MQTT JSON: raw JSON payload
- MQTT MsgPack: raw MsgPack payload

The base protocol does not decide how many hops a deployment has, whether a
bridge exists, whether commands are forwarded, how state is projected into
Homie, or how Home Assistant discovery is handled. Those are profile decisions.

## Trusted Environment

The LSH payload format assumes a trusted environment and a cooperative broker.
It does not provide authentication, encryption, replay protection, or integrity
checks inside the payload itself.

Use the security mechanisms of the transport and deployment: MQTT users and ACLs,
TLS, network isolation, serial trust boundaries, and operating-system controls.

## Consumer Integration

Core, Bridge and Coordinator each ship a complete copy in `vendor/lsh-protocol`.
Ordinary builds and local checks need only the consumer repository. Updating
a copy and regenerating the files used by that consumer are separate steps.

### Choose the revision once

In a clean protocol checkout at the chosen release, run the checks below with
the [test dependencies](#generator-usage) installed. Use the protocol's own
tag. A tag with the same name in a consumer can refer to a different commit.

```bash
tag=v3.0.2
protocol=$(git rev-parse --show-toplevel)
revision=$(git rev-parse --verify "refs/tags/$tag^{commit}")
tree=$(git rev-parse "$revision^{tree}")
git status --short --untracked-files=all
test "$(git rev-parse HEAD)" = "$revision"
python3 tools/generate_lsh_protocol.py --check
python3 -m unittest discover -s tests
```

Keep this shell open and reuse the same absolute path, commit and tree for
every consumer. Stop on any failed check or unexpected local change. For
coordinated work before a release, select one reviewed commit instead of a
tag and run the same checks from that revision.

### Import into each selected consumer

From the consumer root, inspect `git status --short --untracked-files=all`.
Use a clean checkout to keep personal edits separate. A subtree merge creates
a local commit. Skip the import if the recorded tree already matches.

```bash
git fetch --no-tags "$protocol" "$revision"
git subtree merge --prefix=vendor/lsh-protocol --squash "$revision"
```

For the first import into a new repository, use `git subtree add` in place of
`git subtree merge`. Check the complete committed tree and the working copy
separately. The following comparison must succeed and the status must be empty.

```bash
test "$(git rev-parse HEAD:vendor/lsh-protocol)" = "$tree"
git status --short --untracked-files=all -- vendor/lsh-protocol
```

### Regenerate from the imported copy

Run both commands from the consumer root. The explicit path takes precedence
over `LSH_PROTOCOL_ROOT`. A check against a different checkout can otherwise
accept files that are stale relative to the vendored copy.

```bash
python3 tools/update_lsh_protocol.py --protocol-root vendor/lsh-protocol
python3 tools/update_lsh_protocol.py --protocol-root vendor/lsh-protocol --check
git diff
git status --short --untracked-files=all
```

Review new files and any leftovers from other revisions. The check verifies
expected outputs only. A second generation should leave the files unchanged.
Run the consumer tests. For coordinated updates, also run
`python3 tools/check_consumer_drift.py` from the selected protocol checkout
with all three consumers alongside it, or pass `--workspace /path/to/parent`.
That comparison covers the manifest, while the tree comparison above includes
documentation and every other tracked file.

To experiment in one consumer, point the generator at another checkout with
`--protocol-root ../lsh-protocol`. This leaves the subtree intact. To return,
repeat the commands in this section and review any remaining files before
deciding which to keep.

## Generator Usage

Generate the shared Markdown reference in this repository:

```bash
python3 tools/generate_lsh_protocol.py
```

The default `shared-doc` target writes these generated files:

- `shared/lsh_protocol.md`
- `shared/lsh_protocol.schema.json`
- `shared/lsh_protocol_manifest.json`

Check that generated files are up to date:

```bash
python3 tools/generate_lsh_protocol.py --check
```

To replay the examples against the schema and an independent MsgPack implementation,
install the pinned dependencies with `python -m pip install -r tests/requirements.txt`
in your test environment and run
`python -m unittest discover -s tests`. With a C++20 host compiler available,
this also compiles both sets of generated constants and compares the static
payloads with independent JSON and MessagePack encoders. The test uses a host
array in place of ETL. Firmware builds cover the target libraries.

The regular CI runs independently. It builds every output from this repository
and checks the schema, golden payloads and wire framing. For a third-party decoder,
start with the golden payloads and use the schema for the decoded data. You can
implement the protocol without this generator or any other LSH project.

To check the three official consumers together, run
`python tools/check_consumer_drift.py` from this checkout with all three siblings
present, or run the manual comparison in CI. The summary records the
consumer commits. Enter those SHAs as `core_ref`, `bridge_ref` and `coordinator_ref`
to repeat the comparison. The check verifies the vendored inputs and generated
outputs against `shared/lsh_protocol_manifest.json`.

Each comparison uses the exact manifest from this checkout. Consumers can adopt a
new revision independently. The manual check reports which files still differ.

Generate outputs for the public consumers:

```bash
python3 tools/generate_lsh_protocol.py \
  --target shared-doc \
  --target core \
  --target bridge \
  --target coordinator \
  --core-root /path/to/lsh-core \
  --bridge-root /path/to/lsh-bridge \
  --coordinator-root /path/to/labo-smart-home-coordinator
```

Target meanings:

- `shared-doc` writes the generated Markdown reference.
- `core` writes C++ headers and `tools/lsh_static_config/protocol_manifest.py`
  for `lsh-core`. The packaged TOML generator imports the wire major, command
  IDs and framing bytes directly. Both languages use the same source values.
- `bridge` writes C++ headers for `lsh-bridge`.
- `coordinator` writes TypeScript protocol constants for the standalone
  coordinator package.

Node-RED integration intentionally consumes `labo-smart-home-coordinator`
instead of generating its own protocol copy.

## Maintainer Flow

When the wire contract changes:

1. Edit `shared/lsh_protocol.json`.
2. Update `shared/lsh_protocol_golden_payloads.json` if examples changed.
3. Run `python3 tools/generate_lsh_protocol.py`.
4. Run `python3 tools/generate_lsh_protocol.py --check`.
5. Confirm the manifest changed only because the spec, golden examples, shared
   artifacts, or expected consumer artifacts changed.
6. Record the spec, generated docs, schema and manifest together in the
   protocol repository. Follow [consumer integration](#consumer-integration)
   for that revision and review each consumer's generated changes separately.

## Verify a download

For an immutable [release](https://github.com/labodj/lsh-protocol/releases),
follow **Verify the download** in its notes before using the file.
Choose the attached `lsh-protocol.tar.gz`, manifest or JSON schema. The
commands verify the file against the tag, source commit and release
workflow. The automatic source archives are separate.

## Versioning

Use these concepts precisely:

- `wireProtocolMajor`: runtime wire compatibility
- `specRevision`: source-of-truth revision for generated code and documentation
- git tags: released protocol milestones

Small documentation or generator-quality changes do not necessarily imply a new
wire protocol major. Any payload shape or command meaning change must be handled
with the same care as a firmware/API compatibility change.

### Serial recovery fixtures

The `uartRecovery` cases in `shared/lsh_protocol_golden_payloads.json` use a
two-byte receive buffer. Each byte in `uart` produces one event. A dot means
incomplete, `D` discards a malformed frame and `F` completes the frame in
`recovered`. These short traces exercise framing independently of MessagePack
decoding. Both firmware receivers replay them.

The manifest hashes the generator separately from the wire specification.
A comment-only change can therefore produce a new manifest with the same
`specRevision`.
