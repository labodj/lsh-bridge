/**
 * @file    msgpack_serial_framing.hpp
 * @author  Jacopo Labardi (labodj)
 * @brief   Declares the serial framing helpers used for MsgPack payloads on the controller link.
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

#ifndef LSH_BRIDGE_COMMUNICATION_MSGPACK_SERIAL_FRAMING_HPP
#define LSH_BRIDGE_COMMUNICATION_MSGPACK_SERIAL_FRAMING_HPP

#include <cstddef>
#include <cstdint>

#include <Arduino.h>

#include "constants/transport.hpp"
#include "communication/msgpack_frame_receiver.hpp"
#include "communication/uart_writer.hpp"

namespace lsh::bridge::transport
{
using lsh::transport::MsgPackFrameConsumeResult;
using MsgPackFrameReceiver =
    lsh::transport::MsgPackFrameReceiver<MSGPACK_FRAME_END, MSGPACK_FRAME_ESCAPE, MSGPACK_FRAME_ESCAPED_END, MSGPACK_FRAME_ESCAPED_ESCAPE>;

/**
 * @brief Streaming writer that applies the MsgPack serial framing while bytes are sent to UART.
 */
class MsgPackFrameWriter final : public Print
{
private:
    UartWriter serial;  //!< Use the same byte-count checks for framing and payload.

    [[nodiscard]] auto writeEscapedByte(std::uint8_t byte) -> bool;

public:
    explicit MsgPackFrameWriter(HardwareSerial &serialPort) noexcept;

    auto beginFrame() -> bool;
    auto endFrame() -> bool;
    auto write(std::uint8_t byte) -> std::size_t override;
    auto write(const std::uint8_t *buffer, std::size_t size) -> std::size_t override;
};

}  // namespace lsh::bridge::transport

#endif  // LSH_BRIDGE_COMMUNICATION_MSGPACK_SERIAL_FRAMING_HPP
