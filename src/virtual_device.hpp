/**
 * @file    virtual_device.hpp
 * @author  Jacopo Labardi (labodj)
 * @brief   Declares the cached bridge-side model of the attached controller device.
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

#ifndef LSH_BRIDGE_VIRTUAL_DEVICE_HPP
#define LSH_BRIDGE_VIRTUAL_DEVICE_HPP

#include <cstdint>
#include <string_view>

#include <ArduinoJson.h>
#include <etl/string.h>
#include <etl/vector.h>

#include "actuator_state_mask.hpp"
#include "constants/configs/virtual_device.hpp"

/** @brief Return whether a controller name is safe as one MQTT topic segment. */
[[nodiscard]] constexpr auto isValidDeviceName(std::string_view name) noexcept -> bool
{
    if (name.empty())
    {
        return false;
    }

    for (const char character : name)
    {
        const bool isAsciiLetter = (character >= 'A' && character <= 'Z') || (character >= 'a' && character <= 'z');
        const bool isDigit = character >= '0' && character <= '9';
        if (!isAsciiLetter && !isDigit && character != '_' && character != '-')
        {
            return false;
        }
    }
    return true;
}

static_assert(isValidDeviceName("bridge_1-A"));
static_assert(!isValidDeviceName(""));
static_assert(!isValidDeviceName("bridge/name"));

/**
 * @brief Plain validated snapshot of controller topology details.
 */
struct DeviceDetailsSnapshot
{
    etl::string<constants::virtualDevice::MAX_NAME_LENGTH> name{};                                   //!< Validated controller name.
    etl::vector<std::uint8_t, constants::virtualDevice::ACTUATOR_CONTAINER_CAPACITY> actuatorIds{};  //!< Validated logical actuator IDs.
    etl::vector<std::uint8_t, constants::virtualDevice::BUTTON_CONTAINER_CAPACITY> buttonIds{};      //!< Validated logical button IDs.

    /** @brief Reset the snapshot to an empty invalid state. */
    void clear() noexcept
    {
        name.clear();
        actuatorIds.clear();
        buttonIds.clear();
    }
};

/**
 * @brief Validated authoritative actuator-state snapshot materialized as bits.
 * @details The parser owns the responsibility of decoding and validating the
 *          inbound packed bytes. The runtime model only receives this canonical
 *          bitset form and applies it.
 */
using ActuatorStateBitset = ActuatorStateMask;

/**
 * @brief Holds the cached bridge-side model of the attached physical device.
 */
class VirtualDevice
{
private:
    // Hot runtime state kept at the front: these fields are touched repeatedly by
    // publish loops, batch coalescing and cache-backed state serving.
    std::uint8_t totalActuators = 0U;         //!< Total number of actuators.
    ActuatorStateBitset actuatorsState{};     //!< Real-time state of all actuators.
    ActuatorStateBitset dirtyActuators{};     //!< Union of actuator changes not yet mirrored to Homie since the last publish window.
    bool detailsCached = false;               //!< True after a validated details payload has been cached.
    bool runtimeSynchronized = false;         //!< False until a fresh authoritative state arrives from the controller.
    bool fullStatePublishPending = true;      //!< Forces a full Homie snapshot after the next authoritative state sync.
    bool actuatorIdsAreDenseOrdered = false;  //!< True when logical actuator IDs are exactly 1..N in runtime order.

    // Cold topology/caching data.
    etl::string<constants::virtualDevice::MAX_NAME_LENGTH> name{};  //!< Device name, populated from the serial device.

    // Stores the original actuator UUIDs. This is necessary for initializing Homie nodes,
    // building MQTT/Homie topology and mapping state indexes back to logical IDs.
    etl::vector<std::uint8_t, constants::virtualDevice::ACTUATOR_CONTAINER_CAPACITY> actuatorIds{};
    etl::vector<std::uint8_t, constants::virtualDevice::BUTTON_CONTAINER_CAPACITY>
        buttonIds{};  //!< Stores original button IDs for cache-backed `DEVICE_DETAILS` replies.

public:
    VirtualDevice() noexcept {};
    ~VirtualDevice() = default;

    // --- Deleted copy/move constructors and assignment operators to prevent accidental copies ---
    VirtualDevice(const VirtualDevice &) = delete;
    VirtualDevice(VirtualDevice &&) = delete;
    auto operator=(const VirtualDevice &) -> VirtualDevice & = delete;
    auto operator=(VirtualDevice &&) -> VirtualDevice & = delete;

    // --- Setters ---

    void setDetails(const DeviceDetailsSnapshot &details);

    void applyAuthoritativeState(const ActuatorStateBitset &newState) noexcept;

    void invalidateRuntimeModel() noexcept;

    auto getName() const -> const etl::istring &;

    [[nodiscard]] auto hasCachedDetails() const noexcept -> bool;

    [[nodiscard]] auto populateDetailsDocument(JsonDocument &doc) const -> bool;

    [[nodiscard]] auto exportDetailsSnapshot(DeviceDetailsSnapshot &out) const noexcept -> bool;

    [[nodiscard]] auto matchesDetails(const DeviceDetailsSnapshot &details) const noexcept -> bool;

    auto getActuatorId(std::uint8_t index) const -> std::uint8_t;

    [[nodiscard]] auto tryGetActuatorIndex(std::uint8_t actuatorId, std::uint8_t &outIndex) const noexcept -> bool;

    auto getTotalActuators() const noexcept -> std::uint8_t;

    auto getTotalButtons() const noexcept -> std::uint8_t;

    auto getStateByIndex(std::uint8_t index) const noexcept -> bool;

    [[nodiscard]] inline auto getStateByIndexUnchecked(std::uint8_t index) const noexcept -> bool
    {
        return this->actuatorsState[index];
    }

    /**
     * @brief Expose the canonical authoritative state bitset.
     * @details Used by hot bridge-side paths that compare or repack state
     *          without paying repeated per-actuator accessor overhead.
     */
    [[nodiscard]] inline auto getStateBits() const noexcept -> const ActuatorStateBitset &
    {
        return this->actuatorsState;
    }

    /**
     * @brief Return the number of packed state bytes required by the active topology.
     */
    [[nodiscard]] inline auto getPackedStateByteCount() const noexcept -> std::uint8_t
    {
        return static_cast<std::uint8_t>((static_cast<std::size_t>(this->totalActuators) + 7U) / 8U);
    }

    /**
     * @brief Return one authoritative packed state byte in protocol wire order.
     *
     * @param byteIndex packed byte index inside the compact `ACTUATORS_STATE` payload.
     * @return std::uint8_t packed state byte, or zero when `byteIndex` is out of range.
     */
    [[nodiscard]] auto getPackedStateByte(std::uint8_t byteIndex) const noexcept -> std::uint8_t;

    auto isActuatorDirty(std::uint8_t index) const noexcept -> bool;

    [[nodiscard]] auto hasDirtyActuators() const noexcept -> bool;

    [[nodiscard]] inline auto isActuatorDirtyUnchecked(std::uint8_t index) const noexcept -> bool
    {
        return this->dirtyActuators.test(index);
    }

    void clearDirtyActuators() noexcept;
    void clearActuatorDirty(std::uint8_t index) noexcept
    {
        dirtyActuators.reset(index);
    }
    void markActuatorDirty(std::uint8_t index) noexcept
    {
        dirtyActuators.set(index);
    }

    auto isRuntimeSynchronized() const noexcept -> bool;

    auto isFullStatePublishPending() const noexcept -> bool;

    void requestFullStatePublish() noexcept
    {
        fullStatePublishPending = true;
    }
    void clearFullStatePublishPending() noexcept;
};

#endif  // LSH_BRIDGE_VIRTUAL_DEVICE_HPP
