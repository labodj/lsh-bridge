/**
 * @file    payloads.hpp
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

#ifndef LSH_BRIDGE_CONSTANTS_PAYLOADS_HPP
#define LSH_BRIDGE_CONSTANTS_PAYLOADS_HPP

#include <stdint.h>
#include <array>

namespace constants::payloads
{
    /// Index into the fixed command payloads available on this target.
    enum class StaticType : uint8_t
    {
        BOOT,
        PING_,
        ASK_DETAILS,
        ASK_STATE,
        GENERAL_FAILOVER,
    };

    // --- BOOT ---
    inline constexpr std::array<uint8_t, 7> JSON_RAW_BOOT_BYTES = {'{', '"', 'p', '"', ':', '4', '}'}; //!< JSON for MQTT, without a line terminator.
    inline constexpr std::array<uint8_t, 8> JSON_SERIAL_BOOT_BYTES = {'{', '"', 'p', '"', ':', '4', '}', '\n'}; //!< JSON for UART, including the terminating newline.
    inline constexpr std::array<uint8_t, 4> MSGPACK_RAW_BOOT_BYTES = {0x81, 0xA1, 0x70, 0x04}; //!< MessagePack for MQTT, without serial framing.
    inline constexpr std::array<uint8_t, 6> MSGPACK_SERIAL_BOOT_BYTES = {0xC0, 0x81, 0xA1, 0x70, 0x04, 0xC0}; //!< Escaped MessagePack with UART frame delimiters.

    // --- PING ---
    inline constexpr std::array<uint8_t, 7> JSON_RAW_PING_BYTES = {'{', '"', 'p', '"', ':', '5', '}'}; //!< JSON for MQTT, without a line terminator.
    inline constexpr std::array<uint8_t, 8> JSON_SERIAL_PING_BYTES = {'{', '"', 'p', '"', ':', '5', '}', '\n'}; //!< JSON for UART, including the terminating newline.
    inline constexpr std::array<uint8_t, 4> MSGPACK_RAW_PING_BYTES = {0x81, 0xA1, 0x70, 0x05}; //!< MessagePack for MQTT, without serial framing.
    inline constexpr std::array<uint8_t, 6> MSGPACK_SERIAL_PING_BYTES = {0xC0, 0x81, 0xA1, 0x70, 0x05, 0xC0}; //!< Escaped MessagePack with UART frame delimiters.

    // --- ASK_DETAILS ---
    inline constexpr std::array<uint8_t, 8> JSON_RAW_ASK_DETAILS_BYTES = {'{', '"', 'p', '"', ':', '1', '0', '}'}; //!< JSON for MQTT, without a line terminator.
    inline constexpr std::array<uint8_t, 9> JSON_SERIAL_ASK_DETAILS_BYTES = {'{', '"', 'p', '"', ':', '1', '0', '}', '\n'}; //!< JSON for UART, including the terminating newline.
    inline constexpr std::array<uint8_t, 4> MSGPACK_RAW_ASK_DETAILS_BYTES = {0x81, 0xA1, 0x70, 0x0A}; //!< MessagePack for MQTT, without serial framing.
    inline constexpr std::array<uint8_t, 6> MSGPACK_SERIAL_ASK_DETAILS_BYTES = {0xC0, 0x81, 0xA1, 0x70, 0x0A, 0xC0}; //!< Escaped MessagePack with UART frame delimiters.

    // --- ASK_STATE ---
    inline constexpr std::array<uint8_t, 8> JSON_RAW_ASK_STATE_BYTES = {'{', '"', 'p', '"', ':', '1', '1', '}'}; //!< JSON for MQTT, without a line terminator.
    inline constexpr std::array<uint8_t, 9> JSON_SERIAL_ASK_STATE_BYTES = {'{', '"', 'p', '"', ':', '1', '1', '}', '\n'}; //!< JSON for UART, including the terminating newline.
    inline constexpr std::array<uint8_t, 4> MSGPACK_RAW_ASK_STATE_BYTES = {0x81, 0xA1, 0x70, 0x0B}; //!< MessagePack for MQTT, without serial framing.
    inline constexpr std::array<uint8_t, 6> MSGPACK_SERIAL_ASK_STATE_BYTES = {0xC0, 0x81, 0xA1, 0x70, 0x0B, 0xC0}; //!< Escaped MessagePack with UART frame delimiters.

    // --- GENERAL_FAILOVER ---
    inline constexpr std::array<uint8_t, 8> JSON_RAW_GENERAL_FAILOVER_BYTES = {'{', '"', 'p', '"', ':', '1', '5', '}'}; //!< JSON for MQTT, without a line terminator.
    inline constexpr std::array<uint8_t, 9> JSON_SERIAL_GENERAL_FAILOVER_BYTES = {'{', '"', 'p', '"', ':', '1', '5', '}', '\n'}; //!< JSON for UART, including the terminating newline.
    inline constexpr std::array<uint8_t, 4> MSGPACK_RAW_GENERAL_FAILOVER_BYTES = {0x81, 0xA1, 0x70, 0x0F}; //!< MessagePack for MQTT, without serial framing.
    inline constexpr std::array<uint8_t, 6> MSGPACK_SERIAL_GENERAL_FAILOVER_BYTES = {0xC0, 0x81, 0xA1, 0x70, 0x0F, 0xC0}; //!< Escaped MessagePack with UART frame delimiters.

} // namespace constants::payloads

#endif // LSH_BRIDGE_CONSTANTS_PAYLOADS_HPP
