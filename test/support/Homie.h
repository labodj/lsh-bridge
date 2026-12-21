#pragma once
#include <espMqttClientAsync.h>
#include <HomieNode.hpp>
#include <iostream>
using std::endl;
enum class HomieEventType
{
    WIFI_DISCONNECTED,
    MQTT_DISCONNECTED,
    MQTT_READY
};
struct HomieEvent
{
    HomieEventType type;
};
struct FakeHomie
{
    int reboots = 0;
    bool connected = true;
    espMqttClientAsync client;
    void (*event)(const HomieEvent &) = nullptr;
    void (*onMsg)(const espMqttClientTypes::MessageProperties &, const char *, const std::uint8_t *, size_t, size_t, size_t) = nullptr;
    void onEvent(auto f)
    {
        event = f;
    }
    void setMqttMessageHandler(auto f)
    {
        onMsg = f;
    }
    auto &getMqttClient()
    {
        return client;
    }
    auto &getLogger()
    {
        return std::cerr;
    }
    bool isConnected() const
    {
        return connected;
    }
    void disableLedFeedback()
    {}
    void disableResetTrigger()
    {}
    void disableLogging()
    {}
    void reboot()
    {
        ++reboots;
    }
    void reset()
    {}
    void setIdle(bool)
    {}
    void loop()
    {
        client.drain();
    }
    void setup()
    {
        if (connected)
            event({HomieEventType::MQTT_READY});
    }
};
inline FakeHomie Homie;
#define Homie_setFirmware(...)
#define Homie_setBrand(...)
