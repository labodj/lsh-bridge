#pragma once

#include <cstdint>
#include <cstddef>
#include <deque>
#include <vector>

// Native sink for exercising the production UART writer without Arduino hardware.
class Print
{
public:
    virtual std::size_t write(std::uint8_t byte) = 0;
    virtual std::size_t write(const std::uint8_t *bytes, std::size_t size) = 0;
    virtual ~Print() = default;
};

#define SERIAL_8N1 1
inline unsigned long fakeTick = 0;
inline unsigned long millis()
{
    return fakeTick;
}

class HardwareSerial : public Print
{
public:
    std::vector<std::uint8_t> bytes;
    std::deque<std::uint8_t> rxBytes;
    unsigned long baud = 0;
    void begin(unsigned long rate, std::uint32_t = SERIAL_8N1, int = -1, int = -1)
    {
        baud = rate;
    }
    int available()
    {
        return static_cast<int>(rxBytes.size());
    }
    int read()
    {
        if (rxBytes.empty())
        {
            return -1;
        }
        const auto byte = rxBytes.front();
        rxBytes.pop_front();
        return byte;
    }
    std::size_t write(const char *data, std::size_t size)
    {
        return write(reinterpret_cast<const std::uint8_t *>(data), size);
    }
    std::size_t write(std::uint8_t byte) override
    {
        bytes.push_back(byte);
        return 1;
    }
    std::size_t write(const std::uint8_t *data, std::size_t size) override
    {
        bytes.insert(bytes.end(), data, data + size);
        return size;
    }
};

inline HardwareSerial Serial;

#include <string>
#include <cstdio>
using String = std::string;
inline HardwareSerial Serial2;
inline void yield()
{}
inline void utoa(unsigned i, char *out, int)
{
    std::sprintf(out, "%u", i);
}
