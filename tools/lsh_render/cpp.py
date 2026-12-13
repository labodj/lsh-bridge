"""Render protocol, transport and static payload headers."""

from __future__ import annotations

from typing import TYPE_CHECKING

from .common import (
    MSGPACK_FRAME_END,
    MSGPACK_FRAME_ESCAPE,
    MSGPACK_FRAME_ESCAPED_END,
    MSGPACK_FRAME_ESCAPED_ESCAPE,
    json_raw_static_payload_literal,
    json_serial_static_payload_literal,
    json_static_payload,
    msgpack_serial_static_payload_literal,
    msgpack_serial_static_payload_size,
    msgpack_static_payload_literal,
    msgpack_static_payload_size,
    protocol_key_description,
)

if TYPE_CHECKING:
    from generate_lsh_protocol import ProtocolSpec


def cpp_comment(text: str) -> str:
    """Escape comment terminators to keep generated headers valid."""

    return text.replace("*/", "* /")


def render_cpp_protocol(
    spec: ProtocolSpec,
    header_guard: str,
    cpp_namespace: str,
    *,
    file_name: str,
) -> str:
    """Render the shared command/key header used by C++ targets."""

    key_lines = "\n".join(
        f'        inline constexpr char {name}[] = "{value}"; //!< {protocol_key_description(name)}'
        for name, value in spec.keys.items()
    )
    command_lines = "\n".join(
        f"            {command.cpp_name} = {command.value}, //!< {cpp_comment(command.description)}"
        for command in spec.commands
    )
    click_lines = "\n".join(
        f"            {click_type.cpp_name} = {click_type.value},"
        for click_type in spec.click_types
    )

    return f"""/**
 * @file    {file_name}
 * @author  Jacopo Labardi (labodj)
 * @brief Defines the communication protocol contract (JSON keys and command IDs).
 * @note Do not edit manually. Run python3 tools/update_lsh_protocol.py from the consumer root.
 *
 * Copyright 2026 Jacopo Labardi
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef {header_guard}
#define {header_guard}

#include <stdint.h>

namespace {cpp_namespace}
{{
    namespace protocol
    {{
        inline constexpr uint32_t SPEC_REVISION = {spec.spec_revision}U; //!< Metadata-only revision, never transmitted on wire.
        inline constexpr uint8_t WIRE_PROTOCOL_MAJOR = {spec.wire_protocol_major}U; //!< Handshake-only protocol major, transmitted only in DEVICE_DETAILS.

        // === JSON KEYS ===
{key_lines}

        /**
         * @brief Valid command types for the 'p' (payload) key.
         */
        enum class Command : uint8_t
        {{
{command_lines}
        }};

        /**
         * @brief Valid click types for the 't' (type) key.
         */
        enum class ProtocolClickType : uint8_t
        {{
{click_lines}
        }};

    }} // namespace protocol
}} // namespace {cpp_namespace}

#endif // {header_guard}
"""


def render_cpp_transport(header_guard: str, cpp_namespace: str, *, file_name: str) -> str:
    """Render the shared serial transport constants used by C++ targets."""

    return f"""/**
 * @file    {file_name}
 * @author  Jacopo Labardi (labodj)
 * @brief Defines the serial MsgPack frame transport byte contract.
 * @note Do not edit manually. Run python3 tools/update_lsh_protocol.py from the consumer root.
 *
 * Copyright 2026 Jacopo Labardi
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef {header_guard}
#define {header_guard}

#include <stdint.h>

namespace {cpp_namespace}
{{
namespace transport
{{
inline constexpr uint8_t MSGPACK_FRAME_END = 0x{MSGPACK_FRAME_END:02X}U;             //!< Delimiter byte that starts and ends each framed MsgPack payload.
inline constexpr uint8_t MSGPACK_FRAME_ESCAPE = 0x{MSGPACK_FRAME_ESCAPE:02X}U;          //!< Escape marker emitted before reserved payload bytes.
inline constexpr uint8_t MSGPACK_FRAME_ESCAPED_END = 0x{MSGPACK_FRAME_ESCAPED_END:02X}U;     //!< Escaped representation of MSGPACK_FRAME_END.
inline constexpr uint8_t MSGPACK_FRAME_ESCAPED_ESCAPE = 0x{MSGPACK_FRAME_ESCAPED_ESCAPE:02X}U;  //!< Escaped representation of MSGPACK_FRAME_ESCAPE.

}}  // namespace transport
}}  // namespace {cpp_namespace}

#endif  // {header_guard}
"""


def render_cpp_static_payloads(
    spec: ProtocolSpec,
    *,
    target: str,
    header_guard: str,
    include_directive: str,
    array_type: str,
    file_name: str,
) -> str:
    """Render a target-specific header with pre-serialized static payload bytes."""

    command_values = {command.name: command.value for command in spec.commands}
    target_payloads = spec.static_payloads_for(target)

    payload_lines = []
    for payload in target_payloads:
        command_value = command_values[payload.command]
        json_raw_bytes = json_raw_static_payload_literal(command_value)
        json_serial_bytes = json_serial_static_payload_literal(command_value)
        msgpack_raw_bytes = msgpack_static_payload_literal(command_value)
        msgpack_serial_bytes = msgpack_serial_static_payload_literal(command_value)
        json_raw_size = len(json_static_payload(command_value))
        json_serial_size = len(json_static_payload(command_value) + "\n")
        msgpack_raw_size = msgpack_static_payload_size(command_value)
        msgpack_serial_size = msgpack_serial_static_payload_size(command_value)

        payload_lines.append(
            f"    // --- {payload.name} ---\n"
            f"    inline constexpr {array_type}<uint8_t, {json_raw_size}> JSON_RAW_{payload.symbol_name}_BYTES = "
            f"{{{json_raw_bytes}}}; //!< JSON for MQTT, without a line terminator.\n"
            f"    inline constexpr {array_type}<uint8_t, {json_serial_size}> JSON_SERIAL_{payload.symbol_name}_BYTES = "
            f"{{{json_serial_bytes}}}; //!< JSON for UART, including the terminating newline.\n"
            f"    inline constexpr {array_type}<uint8_t, {msgpack_raw_size}> MSGPACK_RAW_{payload.symbol_name}_BYTES = "
            f"{{{msgpack_raw_bytes}}}; //!< MessagePack for MQTT, without serial framing.\n"
            f"    inline constexpr {array_type}<uint8_t, {msgpack_serial_size}> MSGPACK_SERIAL_{payload.symbol_name}_BYTES = "
            f"{{{msgpack_serial_bytes}}}; //!< Escaped MessagePack with UART frame delimiters."
        )

    enum_lines = "\n".join(f"        {payload.cpp_name}," for payload in target_payloads)
    joined_payloads = "\n\n".join(payload_lines)

    return f"""/**
 * @file    {file_name}
 * @author  Jacopo Labardi (labodj)
 * @brief Defines target-specific pre-serialized static payload bytes for raw and serial transports.
 * @note Do not edit manually. Run python3 tools/update_lsh_protocol.py from the consumer root.
 *
 * Copyright 2026 Jacopo Labardi
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef {header_guard}
#define {header_guard}

#include <stdint.h>
{include_directive}

namespace constants::payloads
{{
    /// Index into the fixed command payloads available on this target.
    enum class StaticType : uint8_t
    {{
{enum_lines}
    }};

{joined_payloads}

}} // namespace constants::payloads

#endif // {header_guard}
"""
