#pragma once
#include <Arduino.h>
#include <cstdint>
#include <vector>
#include <cstring>
struct Preferences
{
    inline static std::vector<std::uint8_t> bytes;
    inline static int writes = 0;
    inline static std::uint32_t writeDelay = 0;
    inline static bool rejectWrites = false;
    bool begin(const char *, bool)
    {
        return true;
    }
    void end()
    {}
    std::size_t putBytes(const char *, const void *data, size_t sz)
    {
        ++writes;
        fakeTick += writeDelay;
        if (rejectWrites)
            return 0;
        auto p = (const uint8_t *)data;
        bytes.assign(p, p + sz);
        return sz;
    }
    std::size_t getBytesLength(const char *)
    {
        return bytes.size();
    }
    std::size_t getBytes(const char *, void *data, size_t sz)
    {
        if (bytes.size() > sz)
            return 0;
        memcpy(data, bytes.data(), bytes.size());
        return bytes.size();
    }
    bool remove(const char *)
    {
        bytes.clear();
        return true;
    }
};
