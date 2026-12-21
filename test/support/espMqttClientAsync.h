#pragma once
#include <Arduino.h>
#include <map>
namespace espMqttClientTypes
{
enum class SubscribeReturncode : std::uint8_t
{
    QOS1 = 1U,
    FAIL = 0x80U
};
struct MessageProperties
{
    bool retain = false;
};
}  // namespace espMqttClientTypes
struct espMqttClientAsync
{
    std::map<std::string, unsigned> publishes;
    std::vector<std::string> payloads;
    std::string rejectSubscription;
    std::string rejectPublication;
    int subscriptions = 0;
    using Code = espMqttClientTypes::SubscribeReturncode;
    void (*onAck)(std::uint16_t, const Code *, std::size_t) = nullptr;
    bool autoAck = true;
    std::vector<std::uint16_t> queued;
    void onSubscribe(auto callback)
    {
        onAck = callback;
    }
    void acknowledge(std::uint16_t id, Code code = Code::QOS1)
    {
        onAck(id, &code, 1U);
    }
    void drain()
    {
        if (autoAck)
        {
            for (const auto id : queued)
                acknowledge(id);
            queued.clear();
        }
    }
    bool reject = false;
    unsigned publish(const char *topic, unsigned, bool, const std::uint8_t *payload, std::size_t size)
    {
        ++publishes[topic];
        if (!reject && rejectPublication != topic)
        {
            payloads.emplace_back(reinterpret_cast<const char *>(payload), size);
            return 1U;
        }
        return 0U;
    }
    std::uint16_t subscribe(const char *topic, unsigned)
    {
        ++subscriptions;
        if (rejectSubscription == topic)
            return 0U;
        queued.push_back(static_cast<std::uint16_t>(subscriptions));
        return queued.back();
    }
    unsigned unsubscribe(const char *)
    {
        return 1;
    }
};
