"""Render the coordinator protocol module."""

from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from generate_lsh_protocol import ProtocolSpec


def render_ts_protocol(spec: ProtocolSpec) -> str:
    """Render the TypeScript protocol module."""

    key_lines = "\n".join(
        f'  {name.removeprefix("KEY_")}: "{value}",' for name, value in spec.keys.items()
    )

    command_lines: list[str] = []
    for command in spec.commands:
        command_lines.append(f"  {command.ts_name} = {command.value},")
        for alias, target_name in spec.ts_aliases.items():
            if target_name == command.name:
                command_lines.append(f"  {alias} = {command.value},")

    click_lines = "\n".join(
        f"  {click_type.ts_name} = {click_type.value}," for click_type in spec.click_types
    )

    return f"""/**
 * Auto-generated from shared/lsh_protocol.json.
 * Do not edit manually. Run python3 tools/update_lsh_protocol.py from the consumer root.
 */

export const LSH_PROTOCOL_SPEC_REVISION = {spec.spec_revision} as const;
export const LSH_WIRE_PROTOCOL_MAJOR = {spec.wire_protocol_major} as const;

export const LSH_PROTOCOL_KEYS = {{
{key_lines}
}} as const;

export enum ClickType {{
{click_lines}
}}

export enum LshProtocol {{
{chr(10).join(command_lines)}
}}
"""
