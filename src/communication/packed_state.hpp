// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstddef>
#include <cstdint>

#include "actuator_state_mask.hpp"
#include "utils/json_scalars.hpp"

namespace lsh::bridge::communication
{
[[nodiscard]] constexpr auto packedStateByteCount(std::uint8_t count) -> std::uint8_t
{
    return static_cast<std::uint8_t>((static_cast<std::size_t>(count) + 7U) / 8U);
}

[[nodiscard]] inline auto packedStateByteFromBits(const ActuatorStateMask &state, std::uint8_t index, std::uint8_t total) -> std::uint8_t
{
    const std::size_t offset = static_cast<std::size_t>(index) * 8U;
    const std::size_t remaining = total - offset;
    return state.extract<std::uint8_t>(offset, remaining < 8U ? remaining : 8U);
}

inline bool readPackedByte(JsonVariantConst value, std::uint8_t &byte)
{
    return utils::json::tryGetUint8Scalar(value, byte);
}

inline bool readPackedByte(std::uint8_t value, std::uint8_t &byte)
{
    byte = value;
    return true;
}

/// Both MQTT commands and controller reports use low-bit-first order. Walk
/// ArduinoJson arrays sequentially. Indexed lookups would rescan the list.
/// Only publish the new mask after the last byte and its padding are valid.
template <typename Iterator>
[[nodiscard]] bool decodePackedState(Iterator first, std::size_t count, std::uint8_t total, ActuatorStateMask &out)
{
    if (total > constants::virtualDevice::MAX_ACTUATORS || count != packedStateByteCount(total))
    {
        return false;
    }

    ActuatorStateMask candidate{};
    std::uint8_t index = 0U;
    for (std::size_t i = 0; i < count; ++i, ++first)
    {
        std::uint8_t byte = 0U;
        if (!readPackedByte(*first, byte))
        {
            return false;
        }
        for (std::uint8_t bit = 0U; bit < 8U && index < total; ++bit, ++index)
        {
            candidate.set(index, (byte & 1U) != 0U);
            byte >>= 1U;
        }
        if (byte != 0U)
        {
            return false;
        }
    }
    out = candidate;
    return true;
}
}  // namespace lsh::bridge::communication
