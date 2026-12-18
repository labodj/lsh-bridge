/**
 * @file    msgpack_serial_framing.cpp
 * @author  Jacopo Labardi (labodj)
 * @brief   Implements the serial framing helpers used for MsgPack payloads on the controller link.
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

#include "communication/msgpack_serial_framing.hpp"

namespace lsh::bridge::transport
{
/**
 * @brief Construct one streaming MsgPack frame writer around a UART.
 *
 * @param serialPort UART used to send the framed payload.
 */
MsgPackFrameWriter::MsgPackFrameWriter(HardwareSerial &serialPort) noexcept : serial(serialPort)
{}

/**
 * @brief Emit the frame delimiter that starts one new MsgPack transport frame.
 * @details The opening delimiter also flushes any stale partial state that may
 *          still exist on the receiver after line noise or a peer reset.
 *
 * @return true if the delimiter byte has been accepted by the UART driver.
 * @return false otherwise.
 */
auto MsgPackFrameWriter::beginFrame() -> bool
{
    return this->serial.write(MSGPACK_FRAME_END) == 1U;
}

/**
 * @brief Emit the frame delimiter that terminates one MsgPack transport frame.
 *
 * @return true if the delimiter byte has been accepted by the UART driver.
 * @return false otherwise.
 */
auto MsgPackFrameWriter::endFrame() -> bool
{
    return this->serial.write(MSGPACK_FRAME_END) == 1U;
}

/**
 * @brief Write one payload byte, escaping reserved transport markers when needed.
 *
 * @param byte raw MsgPack payload byte to send.
 * @return true if the byte, or its escaped representation, has been accepted.
 * @return false if the UART driver rejected part of the write.
 */
auto MsgPackFrameWriter::writeEscapedByte(std::uint8_t byte) -> bool
{
    if (byte == MSGPACK_FRAME_END)
    {
        return this->serial.write(MSGPACK_FRAME_ESCAPE) == 1U && this->serial.write(MSGPACK_FRAME_ESCAPED_END) == 1U;
    }

    if (byte == MSGPACK_FRAME_ESCAPE)
    {
        return this->serial.write(MSGPACK_FRAME_ESCAPE) == 1U && this->serial.write(MSGPACK_FRAME_ESCAPED_ESCAPE) == 1U;
    }

    return this->serial.write(byte) == 1U;
}

/**
 * @brief Write one raw payload byte through the framed MsgPack transport.
 *
 * @param byte raw MsgPack payload byte.
 * @return std::size_t `1` if the payload byte was accepted, `0` otherwise.
 */
auto MsgPackFrameWriter::write(std::uint8_t byte) -> std::size_t
{
    return this->writeEscapedByte(byte) ? 1U : 0U;
}

/**
 * @brief Write a contiguous raw payload buffer through the framed MsgPack transport.
 *
 * @param buffer pointer to the raw MsgPack payload bytes.
 * @param size number of payload bytes available in `buffer`.
 * @return std::size_t number of payload bytes accepted from `buffer`.
 */
auto MsgPackFrameWriter::write(const std::uint8_t *buffer, std::size_t size) -> std::size_t
{
    if (buffer == nullptr)
    {
        return 0U;
    }

    std::size_t writtenPayloadBytes = 0U;
    while (writtenPayloadBytes < size)
    {
        std::size_t contiguousSafeBytes = 0U;
        while ((writtenPayloadBytes + contiguousSafeBytes) < size)
        {
            const std::uint8_t byte = buffer[writtenPayloadBytes + contiguousSafeBytes];
            if (byte == MSGPACK_FRAME_END || byte == MSGPACK_FRAME_ESCAPE)
            {
                break;
            }
            ++contiguousSafeBytes;
        }

        if (contiguousSafeBytes > 0U)
        {
            const std::size_t writtenChunkBytes = this->serial.write(buffer + writtenPayloadBytes, contiguousSafeBytes);
            writtenPayloadBytes += writtenChunkBytes;
            if (writtenChunkBytes != contiguousSafeBytes)
            {
                break;
            }

            if (writtenPayloadBytes == size)
            {
                break;
            }
        }

        if (!this->writeEscapedByte(buffer[writtenPayloadBytes]))
        {
            break;
        }

        ++writtenPayloadBytes;
    }

    return writtenPayloadBytes;
}

}  // namespace lsh::bridge::transport
