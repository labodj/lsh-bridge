// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <Arduino.h>

#define SOC_UART_HP_NUM 3
enum uart_port_t
{
    UART_NUM_1 = 1,
    UART_NUM_2 = 2
};
inline HardwareSerial Serial1;

inline int uart_write_bytes(uart_port_t port, const void *data, std::size_t size)
{
    auto &serial = port == UART_NUM_1 ? Serial1 : Serial2;
    return serial.transmit(static_cast<const std::uint8_t *>(data), size);
}
