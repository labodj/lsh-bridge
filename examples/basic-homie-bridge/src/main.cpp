/**
 * @file    main.cpp
 * @author  Jacopo Labardi (labodj)
 * @brief   Minimal Arduino entry point for the basic Homie bridge example.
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

#include <Arduino.h>

#include <lsh_bridge.hpp>

#if !defined(LSH_BRIDGE_HAS_INDEPENDENT_TIMERS) && \
    (defined(CONFIG_STATE_REFRESH_TIMEOUT_MS) || defined(CONFIG_SERIAL_REQUEST_TX_RETRY_MS) || defined(CONFIG_MQTT_RETRY_INTERVAL_MS))
#error "This build requires a Bridge with independent timers. Check the lsh-bridge version."
#endif

// Keep the board and both UART pins together in [hardware] in platformio.local.ini.
lsh::bridge::LSHBridge bridge;

void setup()
{
    bridge.begin();
}

void loop()
{
    bridge.loop();
}
