#include <unity.h>
#include <functional>
#include <string>
#include <utility>
#include "communication/controller_serial_link.hpp"
#include "utils/time_keeper.hpp"
#include "virtual_device.hpp"

namespace
{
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
    Fixture()
    {
        DeviceDetailsSnapshot topology;
        topology.name.assign("panel");
        topology.actuatorIds.push_back(7);
        topology.actuatorIds.push_back(42);
        device.setDetails(topology);
        timeKeeper::now = 123U;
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
void testDelayedFeedbackAndIndependentLocalOutput()
{
    Fixture f;
    TEST_ASSERT_TRUE(f.link.stageSingleActuatorCommand(7, true));
    f.settle();
    f.expect(R"({"p":13,"i":7,"s":1})");
    TEST_ASSERT_TRUE(f.link.stageSingleActuatorCommand(7, false));
    // A local pulse on 42 and the previous ON on 7 are reported before OFF is sent.
    ActuatorStateBitset state;
    state.set(0);
    state.set(1);
    f.device.applyAuthoritativeState(state);
    f.link.reconcileDesiredActuatorStatesFromAuthoritative();
    f.settle();
    f.expect(R"({"p":13,"i":7,"s":0})");
    f.settle();
    TEST_ASSERT_TRUE(f.uart.bytes.empty());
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
    RUN_TEST(testMultipleIdsCoalesceAndRetryIndependently);
    RUN_TEST(testFullCommandFollowedBySingleWhileSending);
    RUN_TEST(testRequestReplacedDuringSingleSend);
    RUN_TEST(testDuplicateFullStateKeepsItsOriginalDeadline);
    RUN_TEST(testStormTimeoutAndSlowSerialRetry);
    RUN_TEST(testStormAndResynchronizationDiscardIntents);
    return UNITY_END();
}
