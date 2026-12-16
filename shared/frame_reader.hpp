#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace lsh::transport
{
/// ArduinoJson stops after the first object. Track its cursor so a second
/// object or a corrupt suffix cannot turn a damaged frame into a command.
class FrameReader
{
public:
    /// Borrow the frame for the duration of a single decode.
    FrameReader(const void *data, size_t length) : cursor(static_cast<const uint8_t *>(data)), remaining(length)
    {}

    /// Read one unsigned byte or return -1 at the frame boundary.
    int read()
    {
        if (remaining == 0U)
        {
            return -1;
        }
        --remaining;
        return *cursor++;
    }

    /// Copy at most the remaining payload and return the actual byte count.
    size_t readBytes(char *destination, size_t length)
    {
        const size_t count = length < remaining ? length : remaining;
        memcpy(destination, cursor, count);
        cursor += count;
        remaining -= count;
        return count;
    }

    /// MsgPack must consume the entire frame, including the last byte.
    bool empty() const
    {
        return remaining == 0U;
    }

    /// Consume trailing JSON whitespace and reject any other suffix.
    bool jsonComplete()
    {
        while (!empty())
        {
            const int c = read();
            if (c != ' ' && c != '\t' && c != '\r' && c != '\n')
            {
                return false;
            }
        }
        return true;
    }

private:
    const uint8_t *cursor;
    size_t remaining;
};
}  // namespace lsh::transport
