// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <Arduino.h>
#include <cstddef>
#include <cstdint>
#ifdef ARDUINO_ARCH_ESP32
#include <driver/uart.h>
#endif

namespace lsh::bridge::transport
{
/** Arduino-ESP32 HardwareSerial::write returns the requested length even on
 * driver failure. Use the actual count on the dedicated controller UART,
 * including delimiters, escaping and recovery writes. A successful write
 * only means the driver accepted these bytes. The Core still owes a reply.
 */
class UartWriter
{
public:
    explicit UartWriter(HardwareSerial &port) noexcept : serial(port)
    {}

    auto write(std::uint8_t byte) const -> std::size_t
    {
        return write(&byte, 1U);
    }

    auto write(const std::uint8_t *data, std::size_t size) const -> std::size_t
    {
#ifdef ARDUINO_ARCH_ESP32
        if (&serial == &Serial1)
        {
            return transmit(UART_NUM_1, data, size);
        }
#if SOC_UART_HP_NUM >= 3 || (!defined(SOC_UART_HP_NUM) && SOC_UART_NUM >= 3)
        if (&serial == &Serial2)
        {
            return transmit(UART_NUM_2, data, size);
        }
#endif
#endif
        // A caller-supplied HardwareSerial need not refer to a built-in port.
        // Never guess a driver index from its pins.
        return serial.write(data, size);
    }

private:
    HardwareSerial &serial;
#ifdef ARDUINO_ARCH_ESP32
    static auto transmit(uart_port_t port, const std::uint8_t *data, std::size_t size) -> std::size_t
    {
        const int sent = uart_write_bytes(port, data, size);
        return sent > 0 ? static_cast<std::size_t>(sent) : 0U;
    }
#endif
};
}  // namespace lsh::bridge::transport
