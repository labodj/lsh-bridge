#include <unity.h>
#include <functional>
#include <initializer_list>
#include <string>
#include <utility>
#include "bridge_runtime_sync.hpp"
#include "communication/controller_serial_link.hpp"
#include "constants/configs/ping.hpp"
#include "utils/time_keeper.hpp"
#include "virtual_device.hpp"

namespace
{
namespace runtime = lsh::bridge::runtime;
using runtime::BootstrapPhase;
using Code = constants::DeserializeExitCode;

class TestSerial : public HardwareSerial
{
public:
    bool reject = false;
    std::function<void()> duringWrite;
    void beforeWrite()
    {
        if (duringWrite)
        {
            const auto action = std::move(duringWrite);
            duringWrite = {};
            action();
        }
    }
    std::size_t write(std::uint8_t byte) override
    {
        beforeWrite();
        return reject ? 0U : HardwareSerial::write(byte);
    }
    std::size_t write(const std::uint8_t *data, std::size_t size) override
    {
        beforeWrite();
        return reject ? 0U : HardwareSerial::write(data, size);
    }
};
struct Fixture
{
    TestSerial uart;
    VirtualDevice device;
    ControllerSerialLink link{&uart, device};
    runtime::RuntimeHotState runtimeState;
    Code lastStateResult = Code::ERR;
    unsigned receivedStates = 0;
    bool connectedDuringCallback = false;

    explicit Fixture(std::initializer_list<std::uint8_t> actuatorIds = {7, 42})
    {
        DeviceDetailsSnapshot topology;
        topology.name.assign("base");
        for (const auto id : actuatorIds)
        {
            topology.actuatorIds.push_back(id);
        }
        device.setDetails(topology);
        runtimeState.bootstrapPhase = BootstrapPhase::WAITING_FOR_STATE;
        timeKeeper::now = 123U;
        link.onMessage(ControllerSerialLink::MessageCallback::create<Fixture, &Fixture::onMessage>(*this));
    }

    void onMessage(Code message, const JsonDocument &, const ControllerSerialLink::ReceivedState &decoded)
    {
        TEST_ASSERT_TRUE(message == Code::OK_STATE);
        ++receivedStates;
        connectedDuringCallback = link.isConnected();
        lastStateResult = decoded.result;
        runtime::handleControllerStateMessage(link, device, runtimeState, decoded);
    }

    void receiveState(const char *payload, Code expectedResult = Code::OK_STATE)
    {
        StaticJsonDocument<256> document;
        TEST_ASSERT_FALSE(deserializeJson(document, payload));
        HardwareSerial wire;
        ControllerSerialLink sender{&wire, device};
        TEST_ASSERT_TRUE(sender.sendJson(document));
        uart.rxBytes.insert(uart.rxBytes.end(), wire.bytes.begin(), wire.bytes.end());

        const auto previousCount = receivedStates;
        link.processSerialBuffer();
        TEST_ASSERT_EQUAL_UINT(previousCount + 1U, receivedStates);
        TEST_ASSERT_TRUE(lastStateResult == expectedResult);
        TEST_ASSERT_TRUE(uart.rxBytes.empty());
    }
    void settle()
    {
        timeKeeper::now += constants::runtime::ACTUATOR_COMMAND_SETTLE_INTERVAL_MS;
        link.processPendingActuatorBatch();
    }
    void expect(const char *expected)
    {
        StaticJsonDocument<256> decoded;
#ifdef CONFIG_MSG_PACK_ARDUINO
        char buffer[64];
        using namespace lsh::bridge::transport;
        MsgPackFrameReceiver receiver(buffer, sizeof(buffer));
        unsigned frames = 0;
        for (auto byte : uart.bytes)
        {
            if (receiver.consumeByte(byte, timeKeeper::now) == MsgPackFrameConsumeResult::FrameComplete)
            {
                TEST_ASSERT_FALSE(deserializeMsgPack(decoded, receiver.frameData(), receiver.frameLength()));
                ++frames;
            }
        }
        TEST_ASSERT_EQUAL_UINT(1, frames);
#else
        TEST_ASSERT_FALSE(uart.bytes.empty());
        TEST_ASSERT_EQUAL('\n', uart.bytes.back());
        TEST_ASSERT_FALSE(deserializeJson(decoded, uart.bytes.data(), uart.bytes.size()));
#endif
        std::string json;
        serializeJson(decoded, json);
        TEST_ASSERT_EQUAL_STRING(expected, json.c_str());
        uart.bytes.clear();
    }
};
void testSerialFrameIdleBoundary()
{
    for (const auto gap : {4U, 5U})
    {
        Fixture f;
        StaticJsonDocument<128> doc;
        TEST_ASSERT_FALSE(deserializeJson(doc, R"({"p":2,"s":[1]})"));
        TEST_ASSERT_TRUE(f.link.sendJson(doc));
        auto &wire = f.uart.bytes;
        f.uart.rxBytes.insert(f.uart.rxBytes.end(), wire.begin(), wire.end() - 1);
        f.link.processSerialBuffer();
        TEST_ASSERT_EQUAL(0, f.receivedStates);
        timeKeeper::now += gap;
        f.uart.rxBytes.push_back(wire.back());
        f.link.processSerialBuffer();
#ifdef CONFIG_MSG_PACK_ARDUINO
        TEST_ASSERT_EQUAL(gap < 5U ? 1 : 0, f.receivedStates);
#else
        TEST_ASSERT_EQUAL(1, f.receivedStates);
#endif
        f.receiveState(R"({"p":2,"s":[0]})");
    }
}

void testDelayedFeedbackAndIndependentLocalOutput()
{
    Fixture f;
    TEST_ASSERT_TRUE(f.link.stageSingleActuatorCommand(7, true));
    f.settle();
    f.expect(R"({"p":13,"i":7,"s":1})");
    TEST_ASSERT_TRUE(f.link.stageSingleActuatorCommand(7, false));
    // A local pulse on 42 and the previous ON on 7 are reported before OFF is sent.
    f.receiveState(R"({"p":2,"s":[3]})");
    TEST_ASSERT_TRUE(f.device.getStateByIndex(1));
    f.settle();
    f.expect(R"({"p":13,"i":7,"s":0})");
    f.settle();
    TEST_ASSERT_TRUE(f.uart.bytes.empty());
}

void testStateValidationLivenessAndRecovery()
{
    Fixture f({1, 2, 3, 4, 5, 6, 7, 8, 9});
    TEST_ASSERT_FALSE(f.link.isConnected());
    f.receiveState(R"({"p":2,"s":[5,1]})");
    TEST_ASSERT_TRUE(f.connectedDuringCallback);
    TEST_ASSERT_TRUE(f.device.getStateByIndex(0));
    TEST_ASSERT_TRUE(f.device.getStateByIndex(2));
    TEST_ASSERT_TRUE(f.device.getStateByIndex(8));
    TEST_ASSERT_TRUE(f.runtimeState.bootstrapPhase == BootstrapPhase::SYNCED);

    // A valid first byte followed by invalid padding must never partially update the cached state.
    timeKeeper::now += constants::ping::CONNECTION_TIMEOUT_CONTROLLINO_MS;
    f.receiveState(R"({"p":2,"s":[0,2]})", Code::ERR_STATE_VALUE_IMPLAUSIBLE);
    TEST_ASSERT_FALSE(f.connectedDuringCallback);
    TEST_ASSERT_FALSE(f.device.isRuntimeSynchronized());
    TEST_ASSERT_TRUE(f.device.getStateByIndex(0));
    TEST_ASSERT_TRUE(f.device.getStateByIndex(8));
    TEST_ASSERT_TRUE(f.runtimeState.bootstrapPhase == BootstrapPhase::WAITING_FOR_STATE);

    f.receiveState(R"({"p":2,"s":[false,0]})", Code::ERR_STATE_VALUE_IMPLAUSIBLE);
    f.receiveState(R"({"p":2})", Code::ERR_MISSING_KEY_STATE);
    f.receiveState(R"({"p":2,"s":[0,1]})");
    TEST_ASSERT_TRUE(f.connectedDuringCallback);
    TEST_ASSERT_FALSE(f.device.getStateByIndex(0));
    TEST_ASSERT_TRUE(f.device.getStateByIndex(8));
    TEST_ASSERT_TRUE(f.device.isRuntimeSynchronized());
    TEST_ASSERT_TRUE(f.runtimeState.bootstrapPhase == BootstrapPhase::SYNCED);

    // A length mismatch takes precedence over an invalid element: the topology must be fetched again.
    f.receiveState(R"({"p":2,"s":[false]})", Code::ERR_ACTUATORS_MISMATCH);
    TEST_ASSERT_TRUE(f.runtimeState.bootstrapPhase == BootstrapPhase::WAITING_FOR_DETAILS);
    TEST_ASSERT_FALSE(f.device.isRuntimeSynchronized());
    f.receiveState(R"({"p":2,"s":[0,0]})");
    TEST_ASSERT_TRUE(f.runtimeState.bootstrapPhase == BootstrapPhase::WAITING_FOR_DETAILS);
    TEST_ASSERT_TRUE(f.device.getStateByIndex(8));
}

void testStateDuringTopologyMigrationOnlyRefreshesLink()
{
    Fixture f;
    f.receiveState(R"({"p":2,"s":[1]})");
    DeviceDetailsSnapshot pending;
    DeviceDetailsSnapshot replacement;
    replacement.name.assign("new");
    replacement.actuatorIds.push_back(42);
    runtime::stageTopologyMigration(f.link, f.device, f.runtimeState, pending, replacement);

    timeKeeper::now += constants::ping::CONNECTION_TIMEOUT_CONTROLLINO_MS;
    TEST_ASSERT_FALSE(f.link.isConnected());
    f.receiveState(R"({"p":2,"s":[2]})");
    TEST_ASSERT_TRUE(f.connectedDuringCallback);
    f.receiveState(R"({"p":2,"s":[]})", Code::ERR_ACTUATORS_MISMATCH);
    TEST_ASSERT_TRUE(f.runtimeState.bootstrapPhase == BootstrapPhase::TOPOLOGY_MIGRATION_PENDING_REBOOT);
    TEST_ASSERT_FALSE(f.device.isRuntimeSynchronized());
    TEST_ASSERT_TRUE(f.device.getStateByIndex(0));
    TEST_ASSERT_FALSE(f.device.getStateByIndex(1));
    TEST_ASSERT_FALSE(f.runtimeState.isAuthoritativeStateDirty);
    TEST_ASSERT_FALSE(f.runtimeState.canServeCachedStateRequests);
}

void testStateWithNoActuatorsAndUnchangedMirror()
{
    Fixture f({});
    f.receiveState(R"({"p":2,"s":[]})");
    TEST_ASSERT_TRUE(f.device.isRuntimeSynchronized());
    TEST_ASSERT_TRUE(f.runtimeState.isAuthoritativeStateDirty);

    f.device.clearFullStatePublishPending();
    f.runtimeState.isAuthoritativeStateDirty = false;
    f.runtimeState.mqttMirrorFreshThisSession = true;
    f.receiveState(R"({"p":2,"s":[]})");
    TEST_ASSERT_FALSE(f.runtimeState.isAuthoritativeStateDirty);
    TEST_ASSERT_TRUE(f.runtimeState.canServeCachedStateRequests);
    TEST_ASSERT_TRUE(f.runtimeState.mqttMirrorFreshThisSession);
}
void testMultipleIdsCoalesceAndRetryIndependently()
{
    Fixture f;
    TEST_ASSERT_FALSE(f.link.stageSingleActuatorCommand(1, true));
    TEST_ASSERT_TRUE(f.link.stageSingleActuatorCommand(42, true));
    TEST_ASSERT_TRUE(f.link.stageSingleActuatorCommand(7, false));
    TEST_ASSERT_TRUE(f.link.stageSingleActuatorCommand(42, false));
    ++timeKeeper::now;
    TEST_ASSERT_TRUE(f.link.stageSingleActuatorCommand(42, false));
    f.uart.reject = true;
    f.settle();
    TEST_ASSERT_TRUE(f.uart.bytes.empty());
    f.uart.reject = false;
    f.link.processPendingActuatorBatch();
    f.expect(R"({"p":13,"i":7,"s":0})");
    f.link.processPendingActuatorBatch();
    f.expect(R"({"p":13,"i":42,"s":0})");
    f.settle();
    TEST_ASSERT_TRUE(f.uart.bytes.empty());
}
void testFullCommandFollowedBySingleWhileSending()
{
    Fixture f;
    TEST_ASSERT_TRUE(f.link.stageSingleActuatorCommand(42, true));
    const std::uint8_t packed[]{0};
    TEST_ASSERT_TRUE(f.link.stageDesiredPackedStateBytes(packed, 1));
    TEST_ASSERT_TRUE(f.link.stageSingleActuatorCommand(7, true));
    f.uart.duringWrite = [&] { TEST_ASSERT_TRUE(f.link.stageSingleActuatorCommand(42, true)); };
    f.settle();
    f.expect(R"({"p":12,"s":[1]})");
    f.settle();
    f.expect(R"({"p":13,"i":42,"s":1})");
}
void testRequestReplacedDuringSingleSend()
{
    Fixture f;
    TEST_ASSERT_TRUE(f.link.stageSingleActuatorCommand(7, true));
    f.uart.duringWrite = [&] { TEST_ASSERT_TRUE(f.link.stageSingleActuatorCommand(7, false)); };
    f.settle();
    f.expect(R"({"p":13,"i":7,"s":1})");
    StaticJsonDocument<64> doc;
    auto packed = doc.to<JsonArray>();
    packed.add(3);
    f.uart.duringWrite = [&] { TEST_ASSERT_TRUE(f.link.stageDesiredPackedState(packed)); };
    f.settle();
    f.expect(R"({"p":13,"i":7,"s":0})");
    f.settle();
    f.expect(R"({"p":12,"s":[3]})");
}
void testDuplicateFullStateKeepsItsOriginalDeadline()
{
    Fixture f;
    const std::uint8_t off[]{0};
    // The controller cache also says OFF. An explicit full write still owns both IDs.
    TEST_ASSERT_TRUE(f.link.stageDesiredPackedStateBytes(off, 1));
    timeKeeper::now += constants::runtime::ACTUATOR_COMMAND_SETTLE_INTERVAL_MS - 1U;
    TEST_ASSERT_TRUE(f.link.stageDesiredPackedStateBytes(off, 1));
    f.link.processPendingActuatorBatch();
    TEST_ASSERT_TRUE(f.uart.bytes.empty());
    ++timeKeeper::now;
    f.link.processPendingActuatorBatch();
    f.expect(R"({"p":12,"s":[0]})");
}
void testStormTimeoutAndSlowSerialRetry()
{
    Fixture f;
    TEST_ASSERT_TRUE(f.link.stageSingleActuatorCommand(7, true));
    timeKeeper::now += constants::runtime::ACTUATOR_COMMAND_MAX_PENDING_MS - 1U;
    TEST_ASSERT_TRUE(f.link.stageSingleActuatorCommand(7, false));
    ++timeKeeper::now;
    f.link.processPendingActuatorBatch();
    ControllerSerialLink::ActuatorStormDiagnostic diagnostic{};
    TEST_ASSERT_TRUE(f.link.peekPendingActuatorStormDiagnostic(diagnostic));
    TEST_ASSERT_EQUAL_UINT32(constants::runtime::ACTUATOR_COMMAND_MAX_PENDING_MS, diagnostic.pendingDurationMs);
    TEST_ASSERT_TRUE(f.uart.bytes.empty());

    f.link.clearPendingActuatorStormDiagnostic();
    f.uart.reject = true;
    TEST_ASSERT_TRUE(f.link.stageSingleActuatorCommand(42, true));
    f.settle();
    f.uart.reject = false;
    timeKeeper::now += constants::runtime::ACTUATOR_COMMAND_MAX_PENDING_MS;
    f.link.processPendingActuatorBatch();
    f.expect(R"({"p":13,"i":42,"s":1})");
    TEST_ASSERT_FALSE(f.link.peekPendingActuatorStormDiagnostic(diagnostic));
}
void testStormAndResynchronizationDiscardIntents()
{
    Fixture f;
    for (unsigned i = 0; i < constants::runtime::ACTUATOR_COMMAND_MAX_MUTATION_COUNT; ++i)
        TEST_ASSERT_TRUE(f.link.stageSingleActuatorCommand(7, i % 2 == 0));
    f.settle();
    ControllerSerialLink::ActuatorStormDiagnostic diagnostic{};
    TEST_ASSERT_TRUE(f.link.peekPendingActuatorStormDiagnostic(diagnostic));
    TEST_ASSERT_EQUAL_UINT(constants::runtime::ACTUATOR_COMMAND_MAX_MUTATION_COUNT, diagnostic.mutationCount);
    TEST_ASSERT_TRUE(f.uart.bytes.empty());
    TEST_ASSERT_TRUE(f.link.stageSingleActuatorCommand(42, true));
    f.link.clearPendingActuatorBatch();
    f.settle();
    TEST_ASSERT_TRUE(f.uart.bytes.empty());
}
}  // namespace
int main()
{
    UNITY_BEGIN();
    RUN_TEST(testDelayedFeedbackAndIndependentLocalOutput);
    RUN_TEST(testSerialFrameIdleBoundary);
    RUN_TEST(testStateValidationLivenessAndRecovery);
    RUN_TEST(testStateDuringTopologyMigrationOnlyRefreshesLink);
    RUN_TEST(testStateWithNoActuatorsAndUnchangedMirror);
    RUN_TEST(testMultipleIdsCoalesceAndRetryIndependently);
    RUN_TEST(testFullCommandFollowedBySingleWhileSending);
    RUN_TEST(testRequestReplacedDuringSingleSend);
    RUN_TEST(testDuplicateFullStateKeepsItsOriginalDeadline);
    RUN_TEST(testStormTimeoutAndSlowSerialRetry);
    RUN_TEST(testStormAndResynchronizationDiscardIntents);
    return UNITY_END();
}
