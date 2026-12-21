// Run the public bridge loop with deterministic clock, serial, MQTT and NVS.
#include <algorithm>
#include <unity.h>
#include <Homie.h>
#include <Preferences.h>
#include "lsh_bridge.hpp"
#include "details_cache_store.hpp"
#include "virtual_device.hpp"
#include "communication/controller_serial_link.hpp"
#include "communication/mqtt_topics_builder.hpp"
#include "communication/mqtt_publisher.hpp"
#include "mqtt_command_queue.hpp"
#include "bridge_runtime_diagnostics.hpp"
#include "constants/configs/ping.hpp"
#include "constants/configs/runtime.hpp"
#include "utils/time_keeper.hpp"

using namespace lsh::bridge;
namespace
{
using namespace constants::runtime;
constexpr auto base = R"({"p":1,"v":3,"n":"base","a":[7,42],"b":[]})";
constexpr auto changed = R"({"p":1,"v":3,"n":"new","a":[8,43],"b":[]})";
constexpr auto state = R"({"p":2,"s":[1]})";
constexpr auto set = R"({"p":13,"i":42,"s":1})";

void uart(const char *json, bool corrupt = false)
{
    StaticJsonDocument<512> doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, json));
    HardwareSerial wire;
    VirtualDevice device;
    ControllerSerialLink sender{&wire, device};
    TEST_ASSERT_TRUE(sender.sendJson(doc));
    if (corrupt)
    {
        wire.bytes.insert(wire.bytes.end() - 1, '!');
    }
    Serial2.rxBytes.insert(Serial2.rxBytes.end(), wire.bytes.begin(), wire.bytes.end());
}

std::string encode(const char *json)
{
#ifdef CONFIG_MSG_PACK_MQTT
    StaticJsonDocument<256> doc;
    if (deserializeJson(doc, json))
    {
        return {};
    }
    std::string result;
    serializeMsgPack(doc, result);
    return result;
#else
    return json;
#endif
}

void mqtt(const char *json, bool service = false)
{
    const auto payload = encode(json);
    const auto *topic = service ? constants::mqtt::MQTT_TOPIC_SERVICE : MqttTopicsBuilder::mqttInTopic.c_str();
    Homie.onMsg({}, topic, reinterpret_cast<const uint8_t *>(payload.data()), payload.size(), 0, payload.size());
}

void step(LSHBridge &bridge, uint32_t tick)
{
    fakeTick = tick;
    Serial2.bytes.clear();
    bridge.loop();
}

void start(LSHBridge &bridge, uint32_t offset = 0U)
{
    fakeTick = offset + 100U;
    bridge.begin();
    uart(base);
    step(bridge, offset + 100U);
    uart(R"({"p":2,"s":[0]})");
    step(bridge, offset + 110U);
    step(bridge, offset + 160U);
    TEST_ASSERT_TRUE(bridge.isRuntimeSynchronized());
}

void pingIsDueAtTheConfiguredInterval()
{
    using constants::payloads::StaticType;
    constexpr auto interval = constants::ping::PING_INTERVAL_CONTROLLINO_MS;
    HardwareSerial wire;
    VirtualDevice device;
    ControllerSerialLink link{&wire, device};

    // Let the idle interval cross the 32-bit clock wrap.
    fakeTick = UINT32_MAX - interval / 2U;
    timeKeeper::update();
    TEST_ASSERT_TRUE(link.sendJson(StaticType::PING_));
    fakeTick += interval - 1U;
    timeKeeper::update();
    TEST_ASSERT_FALSE(link.sendJson(StaticType::PING_));
    ++fakeTick;
    timeKeeper::update();
    TEST_ASSERT_TRUE(link.sendJson(StaticType::PING_));
}

void migrationIsExclusive()
{
    LSHBridge bridge;
    start(bridge);
    uart(changed);
    mqtt(R"({"p":11})");
    step(bridge, 170);
    uart(R"({"p":4})");
    mqtt(R"({"p":11})");
    step(bridge, 180);
    uart(state);
    step(bridge, 190);
    TEST_ASSERT_FALSE(bridge.isRuntimeSynchronized());
    for (unsigned tick = 200; tick < 800; tick += 100)
    {
        uart(changed);
        step(bridge, tick);
    }
    TEST_ASSERT_EQUAL(1, Preferences::writes);
    TEST_ASSERT_EQUAL(1, Homie.reboots);
    DeviceDetailsSnapshot saved;
    TEST_ASSERT_TRUE(DetailsCacheStore::load(saved));
    TEST_ASSERT_EQUAL(8, saved.actuatorIds[0]);
}

void coldMigrationSurvivesTickZero()
{
    Preferences::bytes.clear();
    Homie.connected = false;
    LSHBridge bridge;
    bridge.begin();
    uart(changed);
    step(bridge, 0);
    Homie.connected = true;
    Homie.event({HomieEventType::MQTT_READY});
    step(bridge, TOPOLOGY_REBOOT_GRACE_MS - 1U);
    TEST_ASSERT_EQUAL(0, Homie.reboots);
    step(bridge, TOPOLOGY_REBOOT_GRACE_MS);
    TEST_ASSERT_EQUAL(1, Homie.reboots);
    TEST_ASSERT_EQUAL(1, Preferences::writes);
}

void bootstrapIsImmediateAndPaced()
{
    Preferences::bytes.clear();
    fakeTick = 0;
    LSHBridge bridge;
    bridge.begin();
    step(bridge, 0);
    TEST_ASSERT_EQUAL(250000, Serial2.baud);
    const auto request = Serial2.bytes;
    TEST_ASSERT_FALSE(request.empty());
    uart(R"({"p":5})");  // First sign of life must not advance a pending details request.
    mqtt(R"({"p":4})", true);
    step(bridge, 1);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
    step(bridge, BOOTSTRAP_REQUEST_INTERVAL_MS - 1U);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
    step(bridge, BOOTSTRAP_REQUEST_INTERVAL_MS);
    TEST_ASSERT_TRUE(Serial2.bytes == request);
}

void mqttResyncIsPacedEvenAtTickZero()
{
    fakeTick = 0;
    Homie.client.reject = true;
    LSHBridge bridge;
    bridge.begin();
    step(bridge, 0);
    auto &conf = Homie.client.publishes[MqttTopicsBuilder::mqttOutConfTopic.c_str()];
    TEST_ASSERT_EQUAL(1, conf);
    TEST_ASSERT_EQUAL(2, Homie.client.subscriptions);
    mqtt(R"({"p":4})", true);
    step(bridge, MQTT_RETRY_INTERVAL_MS - 1U);
    TEST_ASSERT_EQUAL(1, conf);
    Homie.client.reject = false;
    step(bridge, MQTT_RETRY_INTERVAL_MS);
    TEST_ASSERT_EQUAL(2, conf);
    TEST_ASSERT_EQUAL(2, Homie.client.subscriptions);
}

void retryOnlyFailedSubscription()
{
    Homie.client.rejectSubscription = constants::mqtt::MQTT_TOPIC_SERVICE;
    LSHBridge bridge;
    bridge.begin();
    step(bridge, 100);
    TEST_ASSERT_EQUAL(2, Homie.client.subscriptions);
    Homie.client.rejectSubscription.clear();
    step(bridge, 100 + MQTT_RETRY_INTERVAL_MS - 1U);
    TEST_ASSERT_EQUAL(2, Homie.client.subscriptions);
    step(bridge, 100 + MQTT_RETRY_INTERVAL_MS);
    TEST_ASSERT_EQUAL(3, Homie.client.subscriptions);
}

void stateIsIndependentOfMissingSubscriptions()
{
    Homie.client.rejectSubscription = constants::mqtt::MQTT_TOPIC_SERVICE;
    LSHBridge bridge;
    start(bridge);
    auto &sent = Homie.client.publishes[MqttTopicsBuilder::mqttOutStateTopic.c_str()];
    TEST_ASSERT_EQUAL(1, sent);
    const int properties = attempted;
    uart(state);
    mqtt(set);
    step(bridge, 170);
    step(bridge, 230);
    TEST_ASSERT_EQUAL(2, sent);
    TEST_ASSERT_GREATER_THAN(properties, attempted);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
    step(bridge, 100 + MQTT_RETRY_INTERVAL_MS);
    TEST_ASSERT_EQUAL(3, Homie.client.subscriptions);
    Homie.client.rejectSubscription.clear();
    constexpr auto retry = 100 + 2 * MQTT_RETRY_INTERVAL_MS;
    step(bridge, retry);
    step(bridge, retry + 1U);
    TEST_ASSERT_EQUAL(4, Homie.client.subscriptions);
    TEST_ASSERT_EQUAL(2, sent);
    mqtt(set);
    step(bridge, retry + 2U);
    step(bridge, retry + 62U);
    TEST_ASSERT_FALSE(Serial2.bytes.empty());
}

void onlyCurrentSubscriptionAcksEnableWrites()
{
    auto &client = Homie.client;
    client.autoAck = false;
    LSHBridge bridge;
    start(bridge);
    client.acknowledge(1);
    client.acknowledge(42);  // Homie's own subscription.
    step(bridge, 100 + MQTT_RETRY_INTERVAL_MS);
    TEST_ASSERT_EQUAL(2, client.subscriptions);  // No duplicate while waiting for SUBACK.
    client.acknowledge(2, espMqttClientAsync::Code::FAIL);
    client.acknowledge(2);
    constexpr auto retry = 100 + 2 * MQTT_RETRY_INTERVAL_MS;
    step(bridge, retry);
    TEST_ASSERT_EQUAL(3, client.subscriptions);
    Homie.event({HomieEventType::MQTT_DISCONNECTED});
    Homie.event({HomieEventType::MQTT_READY});
    step(bridge, retry + 1U);
    TEST_ASSERT_EQUAL(5, client.subscriptions);
    client.acknowledge(4);
    client.acknowledge(3);  // Previous connection, same filter.
    mqtt(set);
    step(bridge, retry + 2U);
    step(bridge, retry + 62U);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
    client.acknowledge(5);
    mqtt(set);  // The broker can send a command before the next loop tick.
    step(bridge, retry + 63U);
    step(bridge, retry + 123U);
    TEST_ASSERT_FALSE(Serial2.bytes.empty());
}

void serviceBootCannotPostponeFirstState()
{
    LSHBridge bridge;
    bridge.begin();
    uart(base);
    step(bridge, 100);
    auto &details = Homie.client.publishes[MqttTopicsBuilder::mqttOutConfTopic.c_str()];
    auto &states = Homie.client.publishes[MqttTopicsBuilder::mqttOutStateTopic.c_str()];
    mqtt(R"({"p":4})", true);
    step(bridge, 101);
    uart(state);
    step(bridge, 110);
    step(bridge, 110 + STATE_PUBLISH_SETTLE_INTERVAL_MS);
    TEST_ASSERT_EQUAL(1, states);
    TEST_ASSERT_EQUAL(1, details);
}

void refusedDetailsCannotPostponeFirstState()
{
    LSHBridge bridge;
    bridge.begin();
    Homie.client.rejectPublication = MqttTopicsBuilder::mqttOutConfTopic.c_str();
    uart(base);
    step(bridge, 100);
    uart(state);
    step(bridge, 110);
    step(bridge, 160);
    auto &details = Homie.client.publishes[MqttTopicsBuilder::mqttOutConfTopic.c_str()];
    auto &states = Homie.client.publishes[MqttTopicsBuilder::mqttOutStateTopic.c_str()];
    TEST_ASSERT_EQUAL(1, states);
    TEST_ASSERT_EQUAL(1, details);
    Homie.client.rejectPublication.clear();
    step(bridge, 100 + MQTT_RETRY_INTERVAL_MS);
    TEST_ASSERT_EQUAL(2, details);
    TEST_ASSERT_EQUAL(1, states);
}

void failedSaveAtTickZeroIsPaced()
{
    Preferences::bytes.clear();
    LSHBridge bridge;
    bridge.begin();
    Preferences::rejectWrites = true;
    Preferences::writeDelay = 37U;
    uart(changed);
    step(bridge, 0);
    Preferences::rejectWrites = false;
    constexpr auto retry = 37U + TOPOLOGY_SAVE_RETRY_INTERVAL_MS;
    step(bridge, retry - 1U);
    TEST_ASSERT_EQUAL(1, Preferences::writes);
    TEST_ASSERT_EQUAL(0, Homie.reboots);
    step(bridge, retry);
    TEST_ASSERT_EQUAL(2, Preferences::writes);
    Homie.connected = false;
    constexpr auto deadline = retry + 37U + TOPOLOGY_REBOOT_GRACE_MS;
    step(bridge, deadline - 1U);
    TEST_ASSERT_EQUAL(0, Homie.reboots);
    step(bridge, deadline);
    TEST_ASSERT_EQUAL(1, Homie.reboots);
}

void readPreservesPendingWrite()
{
    LSHBridge bridge;
    start(bridge);
    uart(state);
    mqtt(set);
    mqtt(R"({"p":11})");
    step(bridge, 170);
    step(bridge, 230);
    TEST_ASSERT_TRUE(bridge.isRuntimeSynchronized());
    TEST_ASSERT_FALSE(Serial2.bytes.empty());
    TEST_ASSERT_TRUE(Serial2.bytes.size() > 10);
}

void staleWritesCannotCrossBoot()
{
    LSHBridge bridge;
    start(bridge);
    mqtt(R"({"p":5})", true);
    mqtt(R"({"p":5})", true);
    mqtt(set);
    uart(R"({"p":4})");
    uart(base);
    uart(state);
    step(bridge, 170);
    step(bridge, 180);
    mqtt(set);  // Arrived before the fresh STATE, but will be dequeued after it.
    step(bridge, 190);
    step(bridge, 250);
    TEST_ASSERT_TRUE(bridge.isRuntimeSynchronized());
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
    mqtt(set);
    step(bridge, 300);
    step(bridge, 360);
    TEST_ASSERT_FALSE(Serial2.bytes.empty());
}

void rejectsFragmentFromPreviousSession()
{
    LSHBridge bridge;
    start(bridge);
    const auto payload = encode(set);
    const auto *bytes = reinterpret_cast<const uint8_t *>(payload.data());
    const auto *topic = MqttTopicsBuilder::mqttInTopic.c_str();
    Homie.onMsg({}, topic, bytes, 1, 0, payload.size());
    uart(R"({"p":4})");
    step(bridge, 170);
    uart(base);
    step(bridge, 180);
    uart(state);
    step(bridge, 190);
    Homie.onMsg({}, topic, bytes + 1, payload.size() - 1, 1, payload.size());
    step(bridge, 200);
    step(bridge, 260);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
}

constexpr uint32_t firstRead = 110U + STATE_RECONCILE_INTERVAL_MS;

bool sentStateRequest()
{
#ifdef CONFIG_MSG_PACK_ARDUINO
    const auto &request = constants::payloads::MSGPACK_SERIAL_ASK_STATE_BYTES;
#else
    const auto &request = constants::payloads::JSON_SERIAL_ASK_STATE_BYTES;
#endif
    const auto &data = Serial2.bytes;
    return std::search(data.begin(), data.end(), request.begin(), request.end()) != data.end();
}

void keepLinkAlive(LSHBridge &bridge, uint32_t from)
{
    constexpr auto ping = constants::ping::PING_INTERVAL_CONTROLLINO_MS;
    for (uint32_t delta = ping; delta < STATE_RECONCILE_INTERVAL_MS; delta += ping)
    {
        uart(R"({"p":5})");
        step(bridge, from + delta);
        TEST_ASSERT_TRUE(bridge.isRuntimeSynchronized());
        TEST_ASSERT_FALSE(sentStateRequest());
    }
}

void prepareReconciliation(LSHBridge &bridge)
{
    start(bridge);
    keepLinkAlive(bridge, 110U);
    step(bridge, firstRead - 1U);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
    uart(R"({"p":5})");
}

void reconcilesLostState()
{
    LSHBridge bridge;
    prepareReconciliation(bridge);
    step(bridge, firstRead);
    TEST_ASSERT_TRUE(sentStateRequest());
    uart(state);
    step(bridge, firstRead + 10);
    TEST_ASSERT_TRUE(bridge.isRuntimeSynchronized());
    uart(state, true);
    step(bridge, firstRead + 20);
    TEST_ASSERT_FALSE(bridge.isRuntimeSynchronized());
    uart(state);
    step(bridge, firstRead + 30);
    TEST_ASSERT_TRUE(bridge.isRuntimeSynchronized());
}

unsigned diagnosticCount(const char *kind)
{
    unsigned count = 0;
    for (const auto &payload : Homie.client.payloads)
    {
        StaticJsonDocument<512> doc;
#ifdef CONFIG_MSG_PACK_MQTT
        const auto error = deserializeMsgPack(doc, payload.data(), payload.size());
#else
        const auto error = deserializeJson(doc, payload);
#endif
        if (!error && doc["kind"] == kind)
        {
            count += doc["count"].as<unsigned>();
        }
    }
    return count;
}

void checkQueuedWriteAfterError(const char *snapshot, bool corruptFrame)
{
    LSHBridge bridge;
    start(bridge);
    mqtt(set);
    // Transport errors can be skipped within the same loop. A decoded
    // but invalid STATE ends the read and requires a fresh snapshot.
    uart(snapshot, corruptFrame);
    uart(state);
    step(bridge, 170);
    if (!corruptFrame)
    {
        TEST_ASSERT_FALSE(bridge.isRuntimeSynchronized());
        TEST_ASSERT_TRUE(sentStateRequest());
    }
    step(bridge, 171);
    TEST_ASSERT_TRUE(bridge.isRuntimeSynchronized());
    step(bridge, 320);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
    TEST_ASSERT_EQUAL(1, diagnosticCount("stale_command_dropped"));
}

void queuedWriteCannotCrossAFrameError()
{
    checkQueuedWriteAfterError(state, true);
}

void queuedWriteCannotCrossAnInvalidSnapshot()
{
    // The transport accepts the envelope. The controller state has no mask.
    checkQueuedWriteAfterError(R"({"p":2})", false);
}

void latePingCannotRenewAnExpiredWriteSession()
{
    LSHBridge bridge;
    start(bridge);
    mqtt(set);
    uart(R"({"p":5})");
    constexpr auto expired = 110U + constants::ping::CONNECTION_TIMEOUT_CONTROLLINO_MS;
    step(bridge, expired);
    TEST_ASSERT_FALSE(bridge.isRuntimeSynchronized());
    TEST_ASSERT_TRUE(sentStateRequest());
    uart(state);
    step(bridge, expired + 1U);
    step(bridge, expired + 200U);
    TEST_ASSERT_TRUE(bridge.isRuntimeSynchronized());
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
    TEST_ASSERT_EQUAL(1, diagnosticCount("stale_command_dropped"));
}

void missingReplyInvalidatesState()
{
    LSHBridge bridge;
    prepareReconciliation(bridge);
    step(bridge, firstRead);
    const auto request = Serial2.bytes;
    constexpr auto deadline = firstRead + STATE_REFRESH_TIMEOUT_MS;
    mqtt(set);
    step(bridge, deadline - 1U);
    TEST_ASSERT_TRUE(bridge.isRuntimeSynchronized());
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
    step(bridge, deadline);
    TEST_ASSERT_FALSE(bridge.isRuntimeSynchronized());
    TEST_ASSERT_TRUE(Serial2.bytes == request);
    TEST_ASSERT_EQUAL(1, diagnosticCount("state_refresh_timeout"));
    TEST_ASSERT_EQUAL(1, diagnosticCount("actuator_batch_cancelled"));
    uart(state);
    step(bridge, deadline + 1U);
    step(bridge, deadline + 200U);
    TEST_ASSERT_TRUE(bridge.isRuntimeSynchronized());
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
}

void replyAtDeadlineSurvivesNetworkLoss()
{
    LSHBridge bridge;
    prepareReconciliation(bridge);
    Serial2.writeDelay = 23U;
    step(bridge, firstRead);
    Serial2.writeDelay = 0;
    constexpr auto deadline = firstRead + 23U + STATE_REFRESH_TIMEOUT_MS;
    Homie.connected = false;
    Homie.event({HomieEventType::MQTT_DISCONNECTED});
    step(bridge, deadline - 1U);
    TEST_ASSERT_TRUE(bridge.isRuntimeSynchronized());
    uart(R"({"p":2,"s":[0]})");
    step(bridge, deadline);
    TEST_ASSERT_TRUE(bridge.isRuntimeSynchronized());
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
}

void unchangedStateRearmsReadAcrossRollover()
{
    LSHBridge bridge;
    constexpr auto due = UINT32_MAX - STATE_REFRESH_TIMEOUT_MS / 2U;
    constexpr auto unchanged = due - STATE_RECONCILE_INTERVAL_MS;
    start(bridge, unchanged - 170U);
    uart(R"({"p":2,"s":[0]})");
    step(bridge, unchanged);
    TEST_ASSERT_FALSE(sentStateRequest());
    keepLinkAlive(bridge, unchanged);
    uart(R"({"p":5})");
    step(bridge, due - 1U);
    TEST_ASSERT_FALSE(sentStateRequest());
    step(bridge, due);
    TEST_ASSERT_TRUE(sentStateRequest());
    Homie.connected = false;
    Homie.event({HomieEventType::MQTT_DISCONNECTED});
    step(bridge, 0);
    Homie.connected = true;
    Homie.event({HomieEventType::MQTT_READY});
    constexpr uint32_t deadline = due + STATE_REFRESH_TIMEOUT_MS;
    step(bridge, deadline - 1U);
    TEST_ASSERT_TRUE(bridge.isRuntimeSynchronized());
    TEST_ASSERT_FALSE(sentStateRequest());
    step(bridge, deadline);
    TEST_ASSERT_FALSE(bridge.isRuntimeSynchronized());
    TEST_ASSERT_TRUE(sentStateRequest());
    TEST_ASSERT_EQUAL(1, diagnosticCount("state_refresh_timeout"));
}

void partialRequestRetriesBeforeWaitingForReply()
{
    LSHBridge bridge;
    prepareReconciliation(bridge);
    Serial2.writeLimit = 1U;
    step(bridge, firstRead);
    Serial2.writeLimit = SIZE_MAX;
    constexpr auto retry = firstRead + SERIAL_REQUEST_TX_RETRY_MS;
    step(bridge, retry - 1U);
    // A due PING can already have terminated the partial frame before the read retry.
    TEST_ASSERT_FALSE(sentStateRequest());
    step(bridge, retry);
    TEST_ASSERT_TRUE(sentStateRequest());
    step(bridge, retry + STATE_REFRESH_TIMEOUT_MS - 1U);
    TEST_ASSERT_TRUE(bridge.isRuntimeSynchronized());
    step(bridge, retry + STATE_REFRESH_TIMEOUT_MS);
    TEST_ASSERT_FALSE(bridge.isRuntimeSynchronized());
    TEST_ASSERT_EQUAL(1, diagnosticCount("serial_request_failed"));
}

void driverErrorStartsRetryClock()
{
    LSHBridge bridge;
    prepareReconciliation(bridge);
    Serial2.driverResults = {-1};
    step(bridge, firstRead);
    TEST_ASSERT_EQUAL(1, diagnosticCount("serial_request_failed"));
    constexpr auto retry = firstRead + SERIAL_REQUEST_TX_RETRY_MS;
    step(bridge, retry - 1U);
    TEST_ASSERT_FALSE(sentStateRequest());
    step(bridge, retry);
    TEST_ASSERT_TRUE(sentStateRequest());
}

void delimiterAndRecoveryUseDriverCounts()
{
    VirtualDevice device;
    ControllerSerialLink link{&Serial2, device};
#ifdef CONFIG_MSG_PACK_ARDUINO
    // Fail on the second byte of an escaped delimiter.
    const char payload[] = "\xC0";
    Serial2.driverResults = {1, 1, 0};
#else
    const char payload[] = "1";
    Serial2.driverResults = {1, 0};
#endif
    TEST_ASSERT_FALSE(link.sendJson(payload, 1U));
    Serial2.driverResults = {1};  // Only part of the abort sequence fits.
    TEST_ASSERT_FALSE(link.sendJson(payload, 1U));
    TEST_ASSERT_TRUE(link.sendJson(payload, 1U));
#ifdef CONFIG_MSG_PACK_ARDUINO
    Serial2.driverResults = {1, 1, 1, -1};
    TEST_ASSERT_FALSE(link.sendJson(payload, 1U));  // Closing delimiter.
    TEST_ASSERT_TRUE(link.sendJson(payload, 1U));
    Serial2.driverResults = {0};
    TEST_ASSERT_FALSE(link.sendJson(payload, 1U));  // Opening delimiter.
#endif
}

void repeatedRefusalSuspendsWritesDespitePings()
{
    LSHBridge bridge;
    prepareReconciliation(bridge);
    Serial2.writeLimit = 0;
    step(bridge, firstRead);
    constexpr auto retry = firstRead + SERIAL_REQUEST_TX_RETRY_MS;
    mqtt(set);
    step(bridge, retry - 1U);
    TEST_ASSERT_TRUE(bridge.isRuntimeSynchronized());
    uart(R"({"p":5})");
    step(bridge, retry);
    TEST_ASSERT_FALSE(bridge.isRuntimeSynchronized());
    Serial2.writeLimit = SIZE_MAX;
    step(bridge, retry + SERIAL_REQUEST_TX_RETRY_MS);
    TEST_ASSERT_TRUE(sentStateRequest());
    uart(state);
    step(bridge, retry + SERIAL_REQUEST_TX_RETRY_MS + 1U);
    step(bridge, firstRead + 999U);
    TEST_ASSERT_EQUAL(1, diagnosticCount("serial_request_failed"));
    // The failed request has its own rate limit. Cancellation is a new event.
    TEST_ASSERT_EQUAL(1, diagnosticCount("actuator_batch_cancelled"));
    step(bridge, firstRead + 1000U);
    TEST_ASSERT_TRUE(bridge.isRuntimeSynchronized());
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
    TEST_ASSERT_EQUAL(2, diagnosticCount("serial_request_failed"));
    TEST_ASSERT_EQUAL(1, diagnosticCount("actuator_batch_cancelled"));
    TEST_ASSERT_EQUAL(0, diagnosticCount("state_refresh_timeout"));
}

void failedCachedReplyRetriesOnlyMqtt()
{
    LSHBridge bridge;
    start(bridge);
    auto &sent = Homie.client.publishes[MqttTopicsBuilder::mqttOutStateTopic.c_str()];
    const auto before = sent;
    Homie.client.reject = true;
    for (uint32_t t = 170; t < 170 + MQTT_RETRY_INTERVAL_MS; ++t)
    {
        mqtt(R"({"p":11})");
        mqtt(R"({"p":4})", true);
        step(bridge, t);
        TEST_ASSERT_TRUE(Serial2.bytes.empty());
    }
    TEST_ASSERT_EQUAL(before + 1, sent);
    Homie.client.reject = false;
    step(bridge, 170 + MQTT_RETRY_INTERVAL_MS);
    TEST_ASSERT_EQUAL(before + 2, sent);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
}

void retryCachedDetailsWithoutReplayingState()
{
    LSHBridge bridge;
    start(bridge);
    auto &details = Homie.client.publishes[MqttTopicsBuilder::mqttOutConfTopic.c_str()];
    auto &states = Homie.client.publishes[MqttTopicsBuilder::mqttOutStateTopic.c_str()];
    const auto previousDetails = details;
    const auto previousStates = states;
    Homie.client.reject = true;
    mqtt(R"({"p":10})");
    step(bridge, 170);
    mqtt(R"({"p":10})");
    step(bridge, 170 + MQTT_RETRY_INTERVAL_MS - 1U);
    TEST_ASSERT_EQUAL(previousDetails + 1, details);
    Homie.client.reject = false;
    step(bridge, 170 + MQTT_RETRY_INTERVAL_MS);
    TEST_ASSERT_EQUAL(previousDetails + 2, details);
    TEST_ASSERT_EQUAL(previousStates, states);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
}

void retryOnlyMissingDestinations()
{
    LSHBridge bridge;
    start(bridge);
    auto &sent = Homie.client.publishes[MqttTopicsBuilder::mqttOutStateTopic.c_str()];
    const auto before = sent;
    rejectHomie = "7";
    const int previous = attempted;
    for (unsigned t = 170; t < 1190; t += 10)
    {
        uart(state);
        step(bridge, t);
    }
    TEST_ASSERT_EQUAL(before + 1, sent);
    TEST_ASSERT_TRUE(attempted > previous && attempted <= previous + 3);
    TEST_ASSERT_EQUAL_STRING("7/state", lastProperty.c_str());
    TEST_ASSERT_TRUE(lastRetained);
    TEST_ASSERT_EQUAL(1, lastQos);
    rejectHomie.clear();
    step(bridge, 1800);
    TEST_ASSERT_EQUAL(before + 1, sent);
}

void diagnosticsFitSmallProfiles()
{
    LSHBridge bridge;
    start(bridge);
    const auto *topic = MqttTopicsBuilder::mqttOutBridgeTopic.c_str();
    auto &published = Homie.client.publishes[topic];
    const auto before = published;
    mqtt(R"({"p":5})", true);
    step(bridge, 170);
    TEST_ASSERT_EQUAL(before + 1, published);
    MqttCommandQueue queue;
    using Reason = MqttRejectedCommandReason;
    for (auto reason : {Reason::Retained, Reason::Oversize, Reason::Fragmented, Reason::ControllerEvent, Reason::Malformed,
                        Reason::UnsupportedForwardFailed})
    {
        // Exercise the full decimal and MsgPack widths of all six counters.
        for (uint32_t count = 0; count <= UINT16_MAX; ++count)
        {
            queue.recordRejectedCommand(reason);
        }
    }
    HardwareSerial wire;
    VirtualDevice device;
    ControllerSerialLink link{&wire, device};
    runtime::publishPendingBridgeDiagnostics(link, queue, true, true, topic);
    runtime::publishPendingBridgeDiagnostics(link, queue, true, true, topic);
    TEST_ASSERT_EQUAL(before + 2, published);
}

#if CONFIG_ACTUATOR_COMMAND_MIN_INTERVAL_MS == 105U
void expectCommand(const char *json)
{
    StaticJsonDocument<256> doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, json));
    HardwareSerial wire;
    VirtualDevice device;
    ControllerSerialLink sender{&wire, device};
    TEST_ASSERT_TRUE(sender.sendJson(doc));
    TEST_ASSERT_TRUE(wire.bytes == Serial2.bytes);
}

void spacesWritesWithoutBlockingOtherIds()
{
    LSHBridge bridge;
    start(bridge);
    constexpr auto on = R"({"p":13,"i":7,"s":1})";
    constexpr auto off = R"({"p":13,"i":7,"s":0})";
    constexpr auto all = R"({"p":12,"s":[1]})";
    mqtt(on);
    step(bridge, 200);
    step(bridge, 250);
    expectCommand(on);
    mqtt(off);
    mqtt(set);
    step(bridge, 260);
    step(bridge, 310);
    expectCommand(set);  // ID 42 is free even though ID 7 comes first.
    step(bridge, 354);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
    step(bridge, 355);
    expectCommand(off);
    mqtt(all);
    step(bridge, 365);
    step(bridge, 459);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
    step(bridge, 460);
    expectCommand(all);
    mqtt(set);
    step(bridge, 470);
    step(bridge, 564);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
    step(bridge, 565);
    expectCommand(set);
    step(bridge, 680);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
}

void localChangeDiscardsConflictsOnlyOnThatOutput()
{
    LSHBridge bridge;
    start(bridge);
    constexpr auto off = R"({"p":13,"i":7,"s":0})";
    mqtt(off);
    mqtt(set);
    step(bridge, 170);
    uart(state);
    step(bridge, 180);
    step(bridge, 220);
    expectCommand(set);
    uart(state);  // Duplicate reports do not extend local priority.
    step(bridge, 284);
    mqtt(off);  // Arrived inside the window, processed after it.
    step(bridge, 285);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
    step(bridge, 335);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
    step(bridge, 500);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
}

void newCommandAtLocalDeadlineIsEligible()
{
    LSHBridge bridge;
    start(bridge);
    constexpr auto off = R"({"p":13,"i":7,"s":0})";
    uart(state);
    step(bridge, 180);
    uart(state);
    step(bridge, 284);
    step(bridge, 285);
    mqtt(off);
    step(bridge, 285);
    step(bridge, 335);
    expectCommand(off);
}

void localPrioritySurvivesFragmentation()
{
    LSHBridge bridge;
    start(bridge);
    uart(state);
    step(bridge, 200);
    const auto payload = encode(R"({"p":13,"i":7,"s":0})");
    const auto *bytes = reinterpret_cast<const uint8_t *>(payload.data());
    const auto *topic = MqttTopicsBuilder::mqttInTopic.c_str();
    Homie.onMsg({}, topic, bytes, 1, 0, payload.size());
    step(bridge, 350);
    Homie.onMsg({}, topic, bytes + 1, payload.size() - 1, 1, payload.size());
    step(bridge, 360);
    step(bridge, 420);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
}

void localChangeProtectsOneBitOfAPackedCommand()
{
    LSHBridge bridge;
    start(bridge);
    mqtt(R"({"p":12,"s":[2]})");
    step(bridge, 170);
    uart(state);
    step(bridge, 180);
    mqtt(R"({"p":12,"s":[2]})");  // Do not restore the superseded bit.
    step(bridge, 200);
    step(bridge, 285);
    expectCommand(R"({"p":12,"s":[3]})");
    step(bridge, 500);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
}

void ownFeedbackKeepsTheNextRemoteReversal()
{
    LSHBridge bridge;
    start(bridge);
    constexpr auto off = R"({"p":13,"i":42,"s":0})";
    mqtt(set);
    step(bridge, 170);
    step(bridge, 220);
    expectCommand(set);
    mqtt(off);
    step(bridge, 225);
    uart(R"({"p":2,"s":[2]})");
    step(bridge, 240);
    step(bridge, 344);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
    step(bridge, 345);
    expectCommand(off);
}

void redundantWriteCannotClaimALocalEdge()
{
    LSHBridge bridge;
    start(bridge);
    constexpr auto on = R"({"p":13,"i":7,"s":1})";
    uart(state);
    step(bridge, 180);
    step(bridge, 285);
    mqtt(on);
    step(bridge, 290);
    step(bridge, 340);
    expectCommand(on);  // ID 7 was already on.
    mqtt(on);
    step(bridge, 345);
    uart(R"({"p":2,"s":[2]})");  // Local OFF on 7 and ON on 42.
    step(bridge, 350);
    mqtt(R"({"p":12,"s":[1]})");  // Both positions are protected.
    step(bridge, 360);
    step(bridge, 455);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
    step(bridge, 600);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
}

void bootDiscardsDeferredReversal()
{
    LSHBridge bridge;
    start(bridge);
    mqtt(set);
    step(bridge, 200);
    step(bridge, 250);
    expectCommand(set);
    mqtt(R"({"p":13,"i":42,"s":0})");
    step(bridge, 260);
    step(bridge, 310);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
    uart(R"({"p":4})");
    step(bridge, 315);
    uart(base);
    step(bridge, 320);
    uart(state);
    step(bridge, 330);
    TEST_ASSERT_TRUE(bridge.isRuntimeSynchronized());
    step(bridge, 400);
    TEST_ASSERT_TRUE(Serial2.bytes.empty());
}
#endif

void rejectsTruncatedDeviceName()
{
    LSHBridge bridge;
    start(bridge);
    uart(R"({"p":1,"v":3,"n":"b\u0000x","a":[7,42],"b":[]})");
    step(bridge, 180);
    TEST_ASSERT_EQUAL(0, Preferences::writes);
    TEST_ASSERT_FALSE(bridge.isRuntimeSynchronized());
}
}  // namespace

void setUp()
{
    Preferences::rejectWrites = false;
    Preferences::writeDelay = 0;
    fakeTick = 100;
    Serial2 = {};
    Homie = {};
    rejectHomie.clear();
    attempted = 0;
    DeviceDetailsSnapshot snapshot;
    snapshot.name.assign("base");
    snapshot.actuatorIds.push_back(7);
    snapshot.actuatorIds.push_back(42);
    TEST_ASSERT_TRUE(DetailsCacheStore::save(snapshot));
    Preferences::writes = 0;
}
void tearDown()
{}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(pingIsDueAtTheConfiguredInterval);
    RUN_TEST(migrationIsExclusive);
    RUN_TEST(coldMigrationSurvivesTickZero);
    RUN_TEST(bootstrapIsImmediateAndPaced);
    RUN_TEST(mqttResyncIsPacedEvenAtTickZero);
    RUN_TEST(retryOnlyFailedSubscription);
    RUN_TEST(stateIsIndependentOfMissingSubscriptions);
    RUN_TEST(onlyCurrentSubscriptionAcksEnableWrites);
    RUN_TEST(serviceBootCannotPostponeFirstState);
    RUN_TEST(refusedDetailsCannotPostponeFirstState);
    RUN_TEST(failedSaveAtTickZeroIsPaced);
    RUN_TEST(readPreservesPendingWrite);
    RUN_TEST(staleWritesCannotCrossBoot);
    RUN_TEST(rejectsFragmentFromPreviousSession);
    RUN_TEST(queuedWriteCannotCrossAFrameError);
    RUN_TEST(queuedWriteCannotCrossAnInvalidSnapshot);
    RUN_TEST(latePingCannotRenewAnExpiredWriteSession);
    RUN_TEST(reconcilesLostState);
    RUN_TEST(missingReplyInvalidatesState);
    RUN_TEST(replyAtDeadlineSurvivesNetworkLoss);
    RUN_TEST(unchangedStateRearmsReadAcrossRollover);
    RUN_TEST(partialRequestRetriesBeforeWaitingForReply);
    RUN_TEST(driverErrorStartsRetryClock);
    RUN_TEST(delimiterAndRecoveryUseDriverCounts);
    RUN_TEST(repeatedRefusalSuspendsWritesDespitePings);
    RUN_TEST(failedCachedReplyRetriesOnlyMqtt);
    RUN_TEST(retryCachedDetailsWithoutReplayingState);
    RUN_TEST(retryOnlyMissingDestinations);
    RUN_TEST(diagnosticsFitSmallProfiles);
    RUN_TEST(rejectsTruncatedDeviceName);
#if CONFIG_ACTUATOR_COMMAND_MIN_INTERVAL_MS == 105U
    RUN_TEST(spacesWritesWithoutBlockingOtherIds);
    RUN_TEST(localChangeDiscardsConflictsOnlyOnThatOutput);
    RUN_TEST(newCommandAtLocalDeadlineIsEligible);
    RUN_TEST(localPrioritySurvivesFragmentation);
    RUN_TEST(localChangeProtectsOneBitOfAPackedCommand);
    RUN_TEST(ownFeedbackKeepsTheNextRemoteReversal);
    RUN_TEST(redundantWriteCannotClaimALocalEdge);
    RUN_TEST(bootDiscardsDeferredReversal);
#endif
    return UNITY_END();
}
