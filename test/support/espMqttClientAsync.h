#pragma once
#include <Arduino.h>
#include <map>
namespace espMqttClientTypes
{
struct MessageProperties
{
    bool retain = false;
};
}  // namespace espMqttClientTypes
struct espMqttClientAsync
{
    std::map<std::string, unsigned> publishes;
    int subscriptions = 0;
    bool reject = false;
    unsigned publish(const char *topic, unsigned, bool, const std::uint8_t *, std::size_t)
    {
        ++publishes[topic];
        return !reject;
    }
    unsigned subscribe(const char *, unsigned)
    {
        ++subscriptions;
        return 1;
    }
    unsigned unsubscribe(const char *)
    {
        return 1;
    }
};
