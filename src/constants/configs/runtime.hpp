/**
 * @file    runtime.hpp
 * @author  Jacopo Labardi (labodj)
 * @brief   Defines compile-time runtime-policy knobs for lsh-bridge.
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

#ifndef LSH_BRIDGE_CONSTANTS_CONFIGS_RUNTIME_HPP
#define LSH_BRIDGE_CONSTANTS_CONFIGS_RUNTIME_HPP

#include <cstdint>

namespace constants
{
namespace runtime
{
// Keep at least half the clock cycle available to observe an elapsed deadline.
// Brace initialization also rejects overrides that would narrow before these checks.
#ifndef CONFIG_BOOTSTRAP_REQUEST_INTERVAL_MS
inline constexpr std::uint32_t BOOTSTRAP_REQUEST_INTERVAL_MS = 500U;
#else
inline constexpr std::uint32_t BOOTSTRAP_REQUEST_INTERVAL_MS{CONFIG_BOOTSTRAP_REQUEST_INTERVAL_MS};
#endif
static_assert(BOOTSTRAP_REQUEST_INTERVAL_MS > 0U && BOOTSTRAP_REQUEST_INTERVAL_MS <= INT32_MAX);

// A read is either awaiting a response or waiting for the UART to accept a complete frame.
#ifndef CONFIG_STATE_REFRESH_TIMEOUT_MS
inline constexpr std::uint32_t STATE_REFRESH_TIMEOUT_MS = 500U;
#else
inline constexpr std::uint32_t STATE_REFRESH_TIMEOUT_MS{CONFIG_STATE_REFRESH_TIMEOUT_MS};
#endif
static_assert(STATE_REFRESH_TIMEOUT_MS > 0U && STATE_REFRESH_TIMEOUT_MS <= INT32_MAX);

#ifndef CONFIG_SERIAL_REQUEST_TX_RETRY_MS
inline constexpr std::uint32_t SERIAL_REQUEST_TX_RETRY_MS = 250U;
#else
inline constexpr std::uint32_t SERIAL_REQUEST_TX_RETRY_MS{CONFIG_SERIAL_REQUEST_TX_RETRY_MS};
#endif
static_assert(SERIAL_REQUEST_TX_RETRY_MS > 0U && SERIAL_REQUEST_TX_RETRY_MS <= INT32_MAX);

#ifndef CONFIG_MQTT_RETRY_INTERVAL_MS
inline constexpr std::uint32_t MQTT_RETRY_INTERVAL_MS = 500U;
#else
inline constexpr std::uint32_t MQTT_RETRY_INTERVAL_MS{CONFIG_MQTT_RETRY_INTERVAL_MS};
#endif
static_assert(MQTT_RETRY_INTERVAL_MS > 0U && MQTT_RETRY_INTERVAL_MS <= INT32_MAX);

#ifndef CONFIG_TOPOLOGY_SAVE_RETRY_INTERVAL_MS
inline constexpr std::uint32_t TOPOLOGY_SAVE_RETRY_INTERVAL_MS = 500U;
#else
inline constexpr std::uint32_t TOPOLOGY_SAVE_RETRY_INTERVAL_MS{CONFIG_TOPOLOGY_SAVE_RETRY_INTERVAL_MS};
#endif
static_assert(TOPOLOGY_SAVE_RETRY_INTERVAL_MS > 0U && TOPOLOGY_SAVE_RETRY_INTERVAL_MS <= INT32_MAX);

#ifndef CONFIG_TOPOLOGY_REBOOT_GRACE_MS
inline constexpr std::uint32_t TOPOLOGY_REBOOT_GRACE_MS = 500U;
#else
inline constexpr std::uint32_t TOPOLOGY_REBOOT_GRACE_MS{CONFIG_TOPOLOGY_REBOOT_GRACE_MS};
#endif
static_assert(TOPOLOGY_REBOOT_GRACE_MS > 0U && TOPOLOGY_REBOOT_GRACE_MS <= INT32_MAX);

// Silence is not proof of an unchanged controller: a complete STATE may have been lost.
#ifndef CONFIG_STATE_RECONCILE_INTERVAL_MS
inline constexpr std::uint32_t STATE_RECONCILE_INTERVAL_MS = 60000U;
#else
inline constexpr std::uint32_t STATE_RECONCILE_INTERVAL_MS{CONFIG_STATE_RECONCILE_INTERVAL_MS};
#endif
static_assert(STATE_RECONCILE_INTERVAL_MS > 0U && STATE_RECONCILE_INTERVAL_MS <= INT32_MAX);

// A burst may delay publishing for at most four quiet windows. Zero publishes immediately.
#ifndef CONFIG_STATE_PUBLISH_SETTLE_INTERVAL_MS
inline constexpr std::uint32_t STATE_PUBLISH_SETTLE_INTERVAL_MS = 40U;
#else
inline constexpr std::uint32_t STATE_PUBLISH_SETTLE_INTERVAL_MS{CONFIG_STATE_PUBLISH_SETTLE_INTERVAL_MS};
#endif
static_assert(STATE_PUBLISH_SETTLE_INTERVAL_MS <= INT32_MAX / 4U);

#ifndef CONFIG_MQTT_COMMAND_QUEUE_CAPACITY
inline constexpr std::uint8_t MQTT_COMMAND_QUEUE_CAPACITY = 8U;
#else
inline constexpr std::uint8_t MQTT_COMMAND_QUEUE_CAPACITY{CONFIG_MQTT_COMMAND_QUEUE_CAPACITY};
#endif
static_assert(MQTT_COMMAND_QUEUE_CAPACITY > 0U);

#ifndef CONFIG_MQTT_MAX_COMMANDS_PER_LOOP
inline constexpr std::uint8_t MQTT_MAX_COMMANDS_PER_LOOP = 8U;
#else
inline constexpr std::uint8_t MQTT_MAX_COMMANDS_PER_LOOP{CONFIG_MQTT_MAX_COMMANDS_PER_LOOP};
#endif
static_assert(MQTT_MAX_COMMANDS_PER_LOOP > 0U);

// Coalesce repeated writes per ID. Only a full-state request replaces the entire batch.
#ifndef CONFIG_ACTUATOR_COMMAND_SETTLE_INTERVAL_MS
inline constexpr std::uint32_t ACTUATOR_COMMAND_SETTLE_INTERVAL_MS = 50U;
#else
inline constexpr std::uint32_t ACTUATOR_COMMAND_SETTLE_INTERVAL_MS{CONFIG_ACTUATOR_COMMAND_SETTLE_INTERVAL_MS};
#endif
static_assert(ACTUATOR_COMMAND_SETTLE_INTERVAL_MS > 0U && ACTUATOR_COMMAND_SETTLE_INTERVAL_MS <= INT32_MAX);

#ifndef CONFIG_ACTUATOR_COMMAND_MAX_PENDING_MS
inline constexpr std::uint32_t ACTUATOR_COMMAND_MAX_PENDING_MS = 1000U;
#else
inline constexpr std::uint32_t ACTUATOR_COMMAND_MAX_PENDING_MS{CONFIG_ACTUATOR_COMMAND_MAX_PENDING_MS};
#endif
static_assert(ACTUATOR_COMMAND_MAX_PENDING_MS > 0U && ACTUATOR_COMMAND_MAX_PENDING_MS <= INT32_MAX);

#ifndef CONFIG_ACTUATOR_COMMAND_MAX_MUTATION_COUNT
inline constexpr std::uint16_t ACTUATOR_COMMAND_MAX_MUTATION_COUNT = 32U;
#else
inline constexpr std::uint16_t ACTUATOR_COMMAND_MAX_MUTATION_COUNT{CONFIG_ACTUATOR_COMMAND_MAX_MUTATION_COUNT};
#endif
static_assert(ACTUATOR_COMMAND_MAX_MUTATION_COUNT > 0U);
}  // namespace runtime
}  // namespace constants

#endif  // LSH_BRIDGE_CONSTANTS_CONFIGS_RUNTIME_HPP
