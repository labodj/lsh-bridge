"""Shared wire representations and naming conventions."""

from __future__ import annotations

import json
from typing import Sequence


MSGPACK_FRAME_END = 0xC0
MSGPACK_FRAME_ESCAPE = 0xDB
MSGPACK_FRAME_ESCAPED_END = 0xDC
MSGPACK_FRAME_ESCAPED_ESCAPE = 0xDD


def char_literal(char: str) -> str:
    """Render a single character as a safe C++ character literal."""

    if char == "\n":
        return r"'\n'"
    if char == "\r":
        return r"'\r'"
    if char == "\t":
        return r"'\t'"
    if char == "\\":
        return r"'\\'"
    if char == "'":
        return r"'\''"
    return f"'{char}'"


def json_static_payload(command_value: int) -> str:
    """Return the compact logical JSON string for a static `{ "p": value }` payload."""

    return json.dumps({"p": command_value}, separators=(",", ":"))


def json_payload_literal(payload: str) -> str:
    """Render one JSON byte string as safe C++ character literals."""

    return ", ".join(char_literal(char) for char in payload)


def json_raw_static_payload_literal(command_value: int) -> str:
    """Render the raw JSON transport bytes for a static `{ "p": value }` payload."""

    return json_payload_literal(json_static_payload(command_value))


def json_serial_static_payload_literal(command_value: int) -> str:
    """Render the newline-delimited serial JSON bytes for a static payload."""

    return json_payload_literal(json_static_payload(command_value) + "\n")


def msgpack_static_payload_bytes(command_value: int) -> list[int]:
    """Build the raw MsgPack payload bytes for a static `{ "p": value }` payload."""

    bytes_ = [0x81, 0xA1, 0x70]
    if command_value <= 0x7F:
        bytes_.append(command_value)
    else:
        bytes_.extend([0xCC, command_value])
    return bytes_


def msgpack_static_payload_literal(command_value: int) -> str:
    """Render the raw MsgPack bytes for a static `{ "p": value }` payload."""

    return ", ".join(f"0x{byte:02X}" for byte in msgpack_static_payload_bytes(command_value))


def msgpack_static_payload_size(command_value: int) -> int:
    """Return the raw MsgPack size for a static payload."""

    return len(msgpack_static_payload_bytes(command_value))


def msgpack_serial_frame_bytes(payload_bytes: Sequence[int]) -> list[int]:
    """Wrap one raw MsgPack payload in the framed serial transport bytes.

    The serial transport is `END + escaped(payload) + END`.
    Only the transport layer sees these delimiters and escape markers; the
    logical LSH payload itself stays unchanged.
    """

    framed_bytes = [MSGPACK_FRAME_END]
    for byte in payload_bytes:
        if byte == MSGPACK_FRAME_END:
            framed_bytes.extend((MSGPACK_FRAME_ESCAPE, MSGPACK_FRAME_ESCAPED_END))
        elif byte == MSGPACK_FRAME_ESCAPE:
            framed_bytes.extend((MSGPACK_FRAME_ESCAPE, MSGPACK_FRAME_ESCAPED_ESCAPE))
        else:
            framed_bytes.append(byte)
    framed_bytes.append(MSGPACK_FRAME_END)
    return framed_bytes


def msgpack_serial_static_payload_literal(command_value: int) -> str:
    """Render the final framed serial MsgPack bytes for a static payload."""

    return ", ".join(
        f"0x{byte:02X}" for byte in msgpack_serial_frame_bytes(msgpack_static_payload_bytes(command_value))
    )


def msgpack_serial_static_payload_size(command_value: int) -> int:
    """Return the final serial-framed MsgPack size for a static payload."""

    return len(msgpack_serial_frame_bytes(msgpack_static_payload_bytes(command_value)))


def msgpack_payload_literal(command_value: int) -> str:
    """Render the raw, unframed MsgPack payload bytes for documentation."""

    return ", ".join(f"0x{byte:02X}" for byte in msgpack_static_payload_bytes(command_value))


def lower_camel_case(identifier: str) -> str:
    """Convert an upper-snake identifier to lowerCamelCase."""

    parts = identifier.lower().split("_")
    return parts[0] + "".join(part.capitalize() for part in parts[1:])


def protocol_key_description(key_name: str) -> str:
    """Return a human-readable description for a compact wire key."""

    descriptions = {
        "KEY_PAYLOAD": "Command discriminator.",
        "KEY_PROTOCOL_MAJOR": "Handshake-only protocol major used for wire compatibility checks.",
        "KEY_NAME": "Device name.",
        "KEY_ACTUATORS_ARRAY": "Actuator ID array.",
        "KEY_BUTTONS_ARRAY": "Button ID array.",
        "KEY_CORRELATION_ID": "Click correlation ID.",
        "KEY_ID": "Numeric actuator or button ID.",
        "KEY_STATE": "Actuator state or bit-packed state bytes.",
        "KEY_TYPE": "Click type discriminator.",
    }
    return descriptions.get(key_name, "")
