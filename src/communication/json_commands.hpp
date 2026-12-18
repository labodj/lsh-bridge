// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstddef>
#include <cstdint>

#include "constants/communication_protocol.hpp"

namespace lsh::bridge::communication
{
template <typename Writer, std::size_t Length> void writeAsciiLiteral(Writer &writer, const char (&literal)[Length])
{
    static_assert(Length > 0U);
    (void)writer.write(reinterpret_cast<const std::uint8_t *>(literal), Length - 1U);
}

/**
 * @brief Write one uint8 value as decimal ASCII without pulling in printf.
 */
template <typename Writer> void writeUint8Decimal(Writer &writer, std::uint8_t value)
{
    char digits[3]{};
    std::uint8_t length = 0U;
    if (value >= 100U)
    {
        digits[length++] = static_cast<char>('0' + (value / 100U));
        value %= 100U;
        digits[length++] = static_cast<char>('0' + (value / 10U));
        digits[length++] = static_cast<char>('0' + (value % 10U));
    }
    else if (value >= 10U)
    {
        digits[length++] = static_cast<char>('0' + (value / 10U));
        digits[length++] = static_cast<char>('0' + (value % 10U));
    }
    else
    {
        digits[length++] = static_cast<char>('0' + value);
    }

    (void)writer.write(reinterpret_cast<const std::uint8_t *>(digits), length);
}

// Serial adds a newline after the object. MQTT publishes just the JSON bytes.
template <typename Writer, typename PackedByte>
void writeJsonPackedState(Writer &writer, protocol::Command command, std::uint8_t byteCount, PackedByte packedByte)
{
    writeAsciiLiteral(writer, "{\"p\":");
    writeUint8Decimal(writer, static_cast<std::uint8_t>(command));
    writeAsciiLiteral(writer, ",\"s\":[");
    for (std::uint8_t i = 0U; i < byteCount; ++i)
    {
        if (i != 0U)
        {
            (void)writer.write(static_cast<std::uint8_t>(','));
        }
        writeUint8Decimal(writer, packedByte(i));
    }
    writeAsciiLiteral(writer, "]}");
}
}  // namespace lsh::bridge::communication
