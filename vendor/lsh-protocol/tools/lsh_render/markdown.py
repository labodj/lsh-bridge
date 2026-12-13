"""Render the wire reference from the same payloads as the headers."""

from __future__ import annotations

import json
from typing import TYPE_CHECKING, Sequence

from .common import (
    json_raw_static_payload_literal,
    json_serial_static_payload_literal,
    lower_camel_case,
    msgpack_payload_literal,
    msgpack_serial_static_payload_literal,
    protocol_key_description,
)

if TYPE_CHECKING:
    from generate_lsh_protocol import GoldenPayloads, ProtocolSpec


def markdown_escape(value: str) -> str:
    """Escape Markdown table separators to keep generated tables valid."""

    return value.replace("|", r"\|")


def markdown_code_span(value: str) -> str:
    """Render inline code spans compatibly with older Doxygen Markdown parsers."""

    if "`" in value:
        return f"``{value}``"
    return f"`{value}`"


def markdown_table(headers: Sequence[str], rows: Sequence[Sequence[str]]) -> str:
    """Render a stable, Prettier-compatible Markdown table.

    The generator keeps generated docs reproducible without depending on a Node
    toolchain. Padding the table here makes the output pleasant to read in raw
    Markdown and avoids formatter drift in repositories that do run Prettier.
    """

    widths = [
        max(len(header), 3, *(len(row[index]) for row in rows))
        for index, header in enumerate(headers)
    ]

    def render_row(values: Sequence[str]) -> str:
        return "| " + " | ".join(value.ljust(widths[index]) for index, value in enumerate(values)) + " |"

    separator = "| " + " | ".join("-" * width for width in widths) + " |"
    return "\n".join([render_row(headers), separator, *(render_row(row) for row in rows)])


def render_protocol_markdown(spec: ProtocolSpec, golden_payloads: GoldenPayloads) -> str:
    """Render a human-readable Markdown protocol reference."""

    key_table = markdown_table(
        ("Constant", "Wire Key", "Meaning"),
        tuple(
            (
                markdown_code_span(name),
                markdown_code_span(value),
                markdown_escape(protocol_key_description(name)),
            )
            for name, value in spec.keys.items()
        ),
    )

    command_rows: list[tuple[str, str, str, str, str]] = []
    for command in spec.commands:
        example = golden_payloads.payloads.get(lower_camel_case(command.name))
        json_example = (
            markdown_code_span(json.dumps(example, separators=(",", ":")))
            if example is not None
            else ""
        )
        command_rows.append(
            (
                str(command.value),
                markdown_code_span(command.cpp_name),
                markdown_code_span(command.ts_name),
                json_example,
                markdown_escape(command.description),
            )
        )
    command_table = markdown_table(
        ("Value", "C++", "TypeScript", "Golden JSON Example", "Description"),
        tuple(command_rows),
    )

    click_table = markdown_table(
        ("Value", "C++", "TypeScript"),
        tuple(
            (
                str(click_type.value),
                markdown_code_span(click_type.cpp_name),
                markdown_code_span(click_type.ts_name),
            )
            for click_type in spec.click_types
        ),
    )

    static_payload_table = markdown_table(
        (
            "Name",
            "Command",
            "C++ Enum",
            "C++ Symbol",
            "Targets",
            "JSON Raw Bytes",
            "JSON Serial Bytes",
            "MsgPack Raw Bytes",
            "MsgPack Serial Bytes",
        ),
        tuple(
            (
                markdown_code_span(payload.name),
                markdown_code_span(payload.command),
                markdown_code_span(payload.cpp_name),
                markdown_code_span(payload.symbol_name),
                ", ".join(markdown_code_span(target) for target in payload.targets),
                markdown_code_span(
                    json_raw_static_payload_literal(spec.command_by_name()[payload.command].value)
                ),
                markdown_code_span(
                    json_serial_static_payload_literal(spec.command_by_name()[payload.command].value)
                ),
                markdown_code_span(
                    msgpack_payload_literal(spec.command_by_name()[payload.command].value)
                ),
                markdown_code_span(
                    msgpack_serial_static_payload_literal(spec.command_by_name()[payload.command].value)
                ),
            )
            for payload in spec.static_payloads
        ),
    )

    trust_lines = ""
    if spec.documentation.trusted_environment:
        trust_lines = (
            "## Trusted Environment\n\n"
            f"{spec.documentation.trusted_environment}\n\n"
        )

    handshake_lines = ""
    if spec.documentation.handshake:
        handshake_lines = "## Handshake Contract\n\n" + "\n".join(
            f"- {line}" for line in spec.documentation.handshake
        ) + "\n\n"

    compatibility_lines = ""
    if spec.documentation.compatibility:
        compatibility_lines = "## Compatibility Contract\n\n" + "\n".join(
            f"- {line}" for line in spec.documentation.compatibility
        ) + "\n\n"

    transport_lines = ""
    if spec.documentation.transport:
        transport_lines = "## Transport Encoding\n\n" + "\n".join(
            f"- {line}" for line in spec.documentation.transport
        ) + "\n\n"

    constraints_lines = ""
    if spec.documentation.constraints:
        constraints_lines = "## Wire Constraints\n\n" + "\n".join(
            f"- {line}" for line in spec.documentation.constraints
        ) + "\n\n"

    return f"""# {spec.name}

This is the generated wire reference for LSH. It is the page to keep open when
you need exact command IDs, compact JSON keys, golden payload examples, or the
pre-serialized bytes used by firmware and bridge hot paths.

The source of truth is `shared/lsh_protocol.json`; this file is generated by
`tools/generate_lsh_protocol.py`. Do not edit it manually.

Quick facts:

- Spec revision: `{spec.spec_revision}`
- Wire protocol major: `{spec.wire_protocol_major}`
- Revision note: {spec.notes}
- Wire goal: compact payloads with single-character keys and numeric command IDs

How to read this page:

- Start with the compatibility and transport sections when implementing a peer.
- Use `docs/profiles-and-roles.md` for roles, forwarding, caching, and profile decisions.
- Use the JSON key and command tables when writing encoders or decoders.
- Use the golden examples as sanity checks for tests and troubleshooting.
- Use the static payload table only when you need the exact generated byte arrays.

{trust_lines}{handshake_lines}{compatibility_lines}{transport_lines}{constraints_lines}## JSON Keys

LSH uses compact single-character keys on the wire. Generated code may expose
clearer constant names, but the payload itself must use the wire keys shown here.

{key_table}

## Commands

Every logical LSH payload has a command discriminator in the `p` key. The value
is numeric on the wire; the C++ and TypeScript names are generated conveniences
for each target repository.

{command_table}

## Click Types

Click types are used by network-click request, acknowledgement, confirmation,
and failover payloads.

{click_table}

## Pre-serialized Static Payloads

These payloads are generated as compile-time byte arrays for zero-allocation hot
paths. Each row shows both the logical raw payload bytes and the final serial
transport bytes. The raw forms are used by transports that carry bare payloads,
while the serial forms are already encoded exactly as they should appear on the
controller link.

{static_payload_table}
"""
