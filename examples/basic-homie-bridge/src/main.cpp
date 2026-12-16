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

// The library selects a hardware UART. Set the two pins in platformio.ini.
lsh::bridge::LSHBridge bridge;

void setup()
{
    bridge.begin();
}

void loop()
{
    bridge.loop();
}
