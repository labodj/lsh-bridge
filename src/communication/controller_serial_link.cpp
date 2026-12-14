/**
 * @file    controller_serial_link.cpp
 * @author  Jacopo Labardi (labodj)
 * @brief   Implements the serial transport layer between the bridge and the
 * controller.
 *
 * Copyright 2026 Jacopo Labardi
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "communication/controller_serial_link.hpp"

#include <cstddef>
#include <cstring>
#include <string_view>

#include <Print.h>

#include <ArduinoJson.h>
#include <etl/bitset.h>

#include "communication/checked_writer.hpp"
#include "communication/frame_reader.hpp"
#include "constants/transport.hpp"
#include "communication/msgpack_commands.hpp"
#include "constants/controller_serial.hpp"
#include "constants/communication_protocol.hpp"
#include "constants/configs/ping.hpp"
#include "constants/payloads.hpp"
#include "debug/debug.hpp"
#include "utils/json_scalars.hpp"
#include "utils/payloads.hpp"
#include "utils/time_keeper.hpp"
#include "virtual_device.hpp"

using namespace constants::payloads;
using constants::DeserializeExitCode;
#ifdef CONFIG_MSG_PACK_ARDUINO
using lsh::bridge::transport::MsgPackFrameConsumeResult;
using lsh::bridge::transport::MsgPackFrameWriter;
#endif

namespace
{
/**
 * @brief Validated scalar view of one controller-side network click payload.
 */
struct ValidatedNetworkClickPayload
{
    std::uint8_t clickType = 0U;
    std::uint8_t clickableId = 0U;
    std::uint8_t correlationId = 0U;
};

using DesiredActuatorStateBitset = ControllerSerialLink::DesiredActuatorStateBitset;

[[nodiscard]] constexpr auto isLivenessEligibleFrameType(DeserializeExitCode code) noexcept -> bool
{
    switch (code)
    {
    case DeserializeExitCode::OK_DETAILS:
    case DeserializeExitCode::OK_STATE:
    case DeserializeExitCode::OK_PING:
    case DeserializeExitCode::OK_BOOT:
    case DeserializeExitCode::OK_NETWORK_CLICK_REQUEST:
    case DeserializeExitCode::OK_NETWORK_CLICK_CONFIRM:
        return true;

    default:
        return false;
    }
}

static_assert(isLivenessEligibleFrameType(DeserializeExitCode::OK_DETAILS));
static_assert(!isLivenessEligibleFrameType(DeserializeExitCode::OK_OTHER_PAYLOAD));
static_assert(!isLivenessEligibleFrameType(DeserializeExitCode::ERR_UNKNOWN_PAYLOAD));

/**
 * @brief Return the bit mask used to unpack one packed state bit.
 */
[[nodiscard]] constexpr auto packedBitMask(std::uint8_t bitIndex) -> std::uint8_t
{
    return static_cast<std::uint8_t>(1U << bitIndex);
}

/**
 * @brief Return the number of bytes used by one packed state payload.
 */
[[nodiscard]] constexpr auto packedStateByteCount(std::uint8_t totalActuators) -> std::uint8_t
{
    return static_cast<std::uint8_t>((static_cast<std::size_t>(totalActuators) + 7U) / 8U);
}

/**
 * @brief Return the bit mask that is allowed in the final packed state byte.
 * @details When the actuator count is not a multiple of eight, the unused tail
 *          bits must stay zero. Rejecting non-zero padding prevents stale or
 *          malformed intent from hiding in bits the controller will ignore.
 */
[[nodiscard]] constexpr auto lastPackedStateByteMask(std::uint8_t totalActuators) -> std::uint8_t
{
    const std::uint8_t liveTailBits = static_cast<std::uint8_t>(totalActuators & 0x07U);
    if (liveTailBits == 0U)
    {
        return 0xFFU;
    }
    return static_cast<std::uint8_t>((1U << liveTailBits) - 1U);
}

/**
 * @brief Validate that one packed byte does not set ignored tail bits.
 */
[[nodiscard]] constexpr auto
packedStateByteHasValidTail(std::uint8_t packedByte, std::uint8_t byteIndex, std::uint8_t byteCount, std::uint8_t totalActuators) -> bool
{
    if (byteCount == 0U || byteIndex != static_cast<std::uint8_t>(byteCount - 1U))
    {
        return true;
    }
    return (packedByte & static_cast<std::uint8_t>(~lastPackedStateByteMask(totalActuators))) == 0U;
}

/**
 * @brief Increment one diagnostic counter without wrapping.
 */
void incrementDiagnosticCounter(std::uint16_t &counter) noexcept
{
    constexpr std::uint16_t diagnosticCounterMax = 0xFFFFU;
    if (counter < diagnosticCounterMax)
    {
        ++counter;
    }
}

/**
 * @brief Return one packed state byte from a dense state bitset.
 */
template <typename TBitset>
[[nodiscard]] auto packedStateByteFromBits(const TBitset &stateBits, std::uint8_t byteIndex, std::uint8_t totalActuators) -> std::uint8_t
{
    const std::size_t bitOffset = static_cast<std::size_t>(byteIndex) * 8U;
    const std::size_t remainingBits = static_cast<std::size_t>(totalActuators) - bitOffset;
    const std::size_t extractedBits = remainingBits < 8U ? remainingBits : 8U;
    return stateBits.template extract<std::uint8_t>(bitOffset, extractedBits);
}

/**
 * @brief Append one packed state snapshot to a JSON array in protocol wire order.
 * @details Both authoritative state and desired-state shadow already live as
 *          dense bitsets, so outbound `SET_STATE` and MQTT `ACTUATORS_STATE`
 *          frames can emit byte slices directly instead of repacking per actuator.
 */
template <typename TBitset> void appendPackedStateBytes(const TBitset &stateBits, std::uint8_t totalActuators, JsonArray packedStates)
{
    const std::uint8_t byteCount = packedStateByteCount(totalActuators);
    for (std::uint8_t byteIndex = 0U; byteIndex < byteCount; ++byteIndex)
    {
        packedStates.add(packedStateByteFromBits(stateBits, byteIndex, totalActuators));
    }
}

/**
 * @brief Write a string literal without its terminating null byte.
 */
template <typename Writer, std::size_t Length> void writeAsciiLiteral(Writer &writer, const char (&literal)[Length])
{
    static_assert(Length > 0U);
    (void)writer.write(reinterpret_cast<const std::uint8_t *>(literal), Length - 1U);
}

/**
 * @brief Write one uint8 value as decimal ASCII without pulling in printf.
 */
template <typename Writer> void writeUint8Decimal(Writer &writer, std::uint8_t value)
{
    char digits[3]{};
    std::uint8_t length = 0U;
    if (value >= 100U)
    {
        digits[length++] = static_cast<char>('0' + (value / 100U));
        value %= 100U;
        digits[length++] = static_cast<char>('0' + (value / 10U));
        digits[length++] = static_cast<char>('0' + (value % 10U));
    }
    else if (value >= 10U)
    {
        digits[length++] = static_cast<char>('0' + (value / 10U));
        digits[length++] = static_cast<char>('0' + (value % 10U));
    }
    else
    {
        digits[length++] = static_cast<char>('0' + value);
    }

    (void)writer.write(reinterpret_cast<const std::uint8_t *>(digits), length);
}

/**
 * @brief Decode one packed desired-state payload into the bridge-side desired shadow form.
 *
 * @param packedBytes inbound packed bytes from MQTT `SET_STATE`.
 * @param totalActuators actuator count expected by the current cached topology.
 * @param outState destination desired-state bitset populated only on success.
 * @return true if every packed byte is a valid uint8 scalar and the payload shape matches the topology.
 * @return false otherwise.
 */
auto decodeDesiredPackedState(const JsonArrayConst &packedBytes, std::uint8_t totalActuators, DesiredActuatorStateBitset &outState) -> bool
{
    const std::uint8_t expectedByteCount = packedStateByteCount(totalActuators);
    if (packedBytes.size() != expectedByteCount)
    {
        return false;
    }

    outState.reset();
    std::uint8_t actuatorIndex = 0U;
    std::uint8_t byteIndex = 0U;

    for (const JsonVariantConst packedByteVariant : packedBytes)
    {
        std::uint8_t packedByte = 0U;
        if (!utils::json::tryGetUint8Scalar(packedByteVariant, packedByte))
        {
            outState.reset();
            return false;
        }

        if (!packedStateByteHasValidTail(packedByte, byteIndex, expectedByteCount, totalActuators))
        {
            outState.reset();
            return false;
        }

        for (std::uint8_t bitIndex = 0U; bitIndex < 8U && actuatorIndex < totalActuators; ++bitIndex)
        {
            outState.set(actuatorIndex, (packedByte & packedBitMask(bitIndex)) != 0U);
            ++actuatorIndex;
        }
        ++byteIndex;
    }

    return true;
}

/**
 * @brief Decode already-materialized packed desired-state bytes.
 */
auto decodeDesiredPackedStateBytes(const std::uint8_t *packedBytes,
                                   std::uint8_t packedByteCount,
                                   std::uint8_t totalActuators,
                                   DesiredActuatorStateBitset &outState) -> bool
{
    const std::uint8_t expectedByteCount = packedStateByteCount(totalActuators);
    if (packedBytes == nullptr || packedByteCount != expectedByteCount)
    {
        return false;
    }

    outState.reset();
    std::uint8_t actuatorIndex = 0U;
    for (std::uint8_t byteIndex = 0U; byteIndex < packedByteCount; ++byteIndex)
    {
        const std::uint8_t packedByte = packedBytes[byteIndex];
        if (!packedStateByteHasValidTail(packedByte, byteIndex, expectedByteCount, totalActuators))
        {
            outState.reset();
            return false;
        }

        for (std::uint8_t bitIndex = 0U; bitIndex < 8U && actuatorIndex < totalActuators; ++bitIndex)
        {
            outState.set(actuatorIndex, (packedByte & packedBitMask(bitIndex)) != 0U);
            ++actuatorIndex;
        }
    }

    return true;
}

/**
 * @brief Copy one JSON ID array into an ETL vector while validating every element.
 *
 * @tparam Capacity ETL vector capacity.
 * @param idList JSON array to decode.
 * @param target ETL vector that receives the validated IDs.
 * @return true if `idList` contains only unique IDs in the range `[1, 255]`.
 * @return false if the array is too large or contains invalid/duplicate IDs.
 */
template <std::size_t Capacity>
auto copyValidatedPositiveUniqueIds(const JsonArrayConst &idList, etl::vector<std::uint8_t, Capacity> &target) -> bool
{
    if (idList.size() > Capacity)
    {
        return false;
    }

    target.clear();
    etl::bitset<256U> seenIds;
    for (const JsonVariantConst idVariant : idList)
    {
        std::uint8_t validatedId = 0U;
        if (!utils::json::tryGetUint8Scalar(idVariant, validatedId))
        {
            return false;
        }
        if (validatedId == 0U || seenIds.test(validatedId))
        {
            return false;
        }
        seenIds.set(validatedId);
        target.push_back(validatedId);
    }

    return true;
}

/**
 * @brief Validate and materialize the last received `DEVICE_DETAILS` payload.
 *
 * @param receivedDoc decoded controller frame to validate.
 * @param outDetails destination snapshot populated only on success.
 * @return DeserializeExitCode::OK_DETAILS if the payload is structurally valid.
 * @return any other `DeserializeExitCode` if a required field is missing or invalid.
 */
auto parseReceivedDetailsSnapshot(const JsonDocument &receivedDoc, DeviceDetailsSnapshot &outDetails) -> DeserializeExitCode
{
    using namespace lsh::bridge::protocol;
    outDetails.clear();
    DeviceDetailsSnapshot candidate{};

    const JsonVariantConst protocolMajor = receivedDoc[KEY_PROTOCOL_MAJOR];
    std::uint8_t validatedProtocolMajor = 0U;
    if (!utils::json::tryGetUint8Scalar(protocolMajor, validatedProtocolMajor))
    {
        DPL("Error: Missing or invalid 'v' key in device details JSON.");
        return DeserializeExitCode::ERR_MISSING_KEY_PROTOCOL_MAJOR;
    }

    if (validatedProtocolMajor != WIRE_PROTOCOL_MAJOR)
    {
        DPL("Error: Protocol major mismatch. Received ", validatedProtocolMajor, ", expected ", WIRE_PROTOCOL_MAJOR, ".");
        return DeserializeExitCode::ERR_PROTOCOL_MAJOR_MISMATCH;
    }

    const auto name = receivedDoc[KEY_NAME].as<JsonString>();
    const char *const deviceName = name.c_str();
    if (deviceName == nullptr)
    {
        return DeserializeExitCode::ERR_NO_NAME;
    }

    const std::size_t deviceNameLength = name.size();
    if (deviceNameLength == 0U)
    {
        return DeserializeExitCode::ERR_NO_NAME;
    }

    if (deviceNameLength > constants::virtualDevice::MAX_NAME_LENGTH)
    {
        DPL("Error: Device name is too long for this bridge build.");
        return DeserializeExitCode::ERR_NAME_TOO_LONG;
    }
    if (!isValidDeviceName(std::string_view(deviceName, deviceNameLength)))
    {
        DPL("Error: Device name is not a safe MQTT topic segment.");
        return DeserializeExitCode::ERR_INVALID_NAME;
    }
    candidate.name.assign(deviceName);

    const JsonArrayConst actuatorIds = receivedDoc[KEY_ACTUATORS_ARRAY].as<JsonArrayConst>();
    if (actuatorIds.isNull())
    {
        DPL("Error: Missing 'a' key in device details JSON.");
        return DeserializeExitCode::ERR_MISSING_KEY_ACTUATORS_IDS;
    }

    const JsonArrayConst buttonIds = receivedDoc[KEY_BUTTONS_ARRAY].as<JsonArrayConst>();
    if (buttonIds.isNull())
    {
        DPL("Error: Missing 'b' key in device details JSON.");
        return DeserializeExitCode::ERR_MISSING_KEY_BUTTONS_IDS;
    }

    if (actuatorIds.size() > constants::virtualDevice::MAX_ACTUATORS || !copyValidatedPositiveUniqueIds(actuatorIds, candidate.actuatorIds))
    {
        DPL("Error: Invalid actuator IDs in device details JSON.");
        return DeserializeExitCode::ERR_ACTUATOR_ID_IMPLAUSIBLE;
    }

    if (buttonIds.size() > constants::virtualDevice::MAX_BUTTONS || !copyValidatedPositiveUniqueIds(buttonIds, candidate.buttonIds))
    {
        DPL("Error: Invalid button IDs in device details JSON.");
        return DeserializeExitCode::ERR_BUTTON_ID_IMPLAUSIBLE;
    }

    outDetails = candidate;
    return DeserializeExitCode::OK_DETAILS;
}

/**
 * @brief Validate and decode the last received packed actuator-state payload.
 * @details This helper keeps JSON-bound validation at the transport boundary
 *          and returns the authoritative state in the canonical bitset form
 *          expected by the runtime model.
 *
 * @param receivedDoc decoded controller frame to validate.
 * @param totalActuators number of actuators expected by the current runtime topology.
 * @param outState destination bitset populated only on success.
 * @return DeserializeExitCode::OK_STATE if the packed state is structurally valid.
 * @return any other `DeserializeExitCode` if the payload shape or any packed byte is invalid.
 */
auto decodeReceivedPackedState(const JsonDocument &receivedDoc, std::uint8_t totalActuators, ActuatorStateBitset &outState)
    -> DeserializeExitCode
{
    using namespace lsh::bridge::protocol;

    const JsonArrayConst packedBytes = receivedDoc[KEY_STATE].as<JsonArrayConst>();
    if (packedBytes.isNull())
    {
        return DeserializeExitCode::ERR_MISSING_KEY_STATE;
    }

    const std::uint8_t expectedByteCount = packedStateByteCount(totalActuators);
    if (packedBytes.size() != expectedByteCount)
    {
        return DeserializeExitCode::ERR_ACTUATORS_MISMATCH;
    }

    ActuatorStateBitset decodedState{};
    std::uint8_t actuatorIndex = 0U;
    std::uint8_t byteIndex = 0U;
    for (const JsonVariantConst packedByteVariant : packedBytes)
    {
        std::uint8_t validatedPackedByte = 0U;
        if (!utils::json::tryGetUint8Scalar(packedByteVariant, validatedPackedByte))
        {
            return DeserializeExitCode::ERR_STATE_VALUE_IMPLAUSIBLE;
        }

        if (!packedStateByteHasValidTail(validatedPackedByte, byteIndex, expectedByteCount, totalActuators))
        {
            return DeserializeExitCode::ERR_STATE_VALUE_IMPLAUSIBLE;
        }

        for (std::uint8_t bitIndex = 0U; bitIndex < 8U && actuatorIndex < totalActuators; ++bitIndex)
        {
            decodedState.set(actuatorIndex, (validatedPackedByte & packedBitMask(bitIndex)) != 0U);
            ++actuatorIndex;
        }
        ++byteIndex;
    }

    outState = decodedState;
    return DeserializeExitCode::OK_STATE;
}

/**
 * @brief Validate one controller-side `NETWORK_CLICK_*` payload.
 *
 * @param receivedDoc decoded controller frame to validate.
 * @param outPayload destination populated only when validation succeeds.
 * @return DeserializeExitCode::OK_NETWORK_CLICK_REQUEST when the payload is a valid request.
 * @return DeserializeExitCode::OK_NETWORK_CLICK_CONFIRM when the payload is a valid confirm.
 * @return another click-specific `DeserializeExitCode` when required fields are missing or malformed.
 */
auto validateReceivedNetworkClickPayload(const JsonDocument &receivedDoc, ValidatedNetworkClickPayload &outPayload) -> DeserializeExitCode
{
    using namespace lsh::bridge::protocol;

    std::uint8_t rawCommandId = 0U;
    if (!utils::json::tryGetUint8Scalar(receivedDoc[KEY_PAYLOAD], rawCommandId))
    {
        return DeserializeExitCode::ERR_UNKNOWN_PAYLOAD;
    }

    const auto command = static_cast<Command>(rawCommandId);
    if (command != Command::NETWORK_CLICK_REQUEST && command != Command::NETWORK_CLICK_CONFIRM)
    {
        return DeserializeExitCode::ERR_UNKNOWN_PAYLOAD;
    }

    if (!utils::json::tryGetUint8Scalar(receivedDoc[KEY_TYPE], outPayload.clickType))
    {
        return DeserializeExitCode::ERR_NO_CLICK_TYPE;
    }

    switch (static_cast<ProtocolClickType>(outPayload.clickType))
    {
    case ProtocolClickType::LONG:
    case ProtocolClickType::SUPER_LONG:
        break;

    default:
        return DeserializeExitCode::ERR_UNKNOWN_CLICK_TYPE;
    }

    if (!utils::json::tryGetUint8Scalar(receivedDoc[KEY_ID], outPayload.clickableId) || outPayload.clickableId == 0U)
    {
        return DeserializeExitCode::ERR_LONG_CLICKED_BUTTON_IMPLAUSIBLE;
    }

    if (!utils::json::tryGetUint8Scalar(receivedDoc[KEY_CORRELATION_ID], outPayload.correlationId) || outPayload.correlationId == 0U)
    {
        return DeserializeExitCode::ERR_CLICK_CORRELATION_ID_IMPLAUSIBLE;
    }

    return command == Command::NETWORK_CLICK_REQUEST ? DeserializeExitCode::OK_NETWORK_CLICK_REQUEST
                                                     : DeserializeExitCode::OK_NETWORK_CLICK_CONFIRM;
}

}  // namespace

#ifdef CONFIG_MSG_PACK_ARDUINO
/**
 * @brief Send one raw MsgPack payload through the framed serial transport.
 * @details The framing layer is transport-only: callers still pass the pure
 *          MsgPack payload bytes, while this helper adds the opening delimiter,
 *          escapes reserved bytes on the fly and closes the frame.
 *
 * @param buffer pointer to the pure MsgPack payload bytes.
 * @param length number of payload bytes available in `buffer`.
 * @return true if the full payload and both frame delimiters were accepted by the UART driver.
 * @return false if the UART driver rejected part of the frame.
 */
auto ControllerSerialLink::sendFramedMsgPackBuffer(const std::uint8_t *buffer, std::size_t length) -> bool
{
    if (buffer == nullptr || length == 0U)
    {
        return false;
    }

    MsgPackFrameWriter framedWriter(*this->serial);
    if (!framedWriter.beginFrame())
    {
        return false;
    }

    const std::size_t writtenPayloadBytes = framedWriter.write(buffer, length);
    return writtenPayloadBytes == length && framedWriter.endFrame();
}
#endif

/**
 * @brief Send one compile-time pre-serialized static control payload.
 * @details This path is used for tiny pre-generated bridge/control payloads
 *          such as `PING`, `ASK_DETAILS`, `ASK_STATE` and the generic
 *          failover frame. No temporary JSON document is built at runtime.
 *
 * @param payloadType semantic identifier of the pre-generated payload bytes to
 *        send over the active serial codec.
 * @return true if the UART accepted the complete pre-generated payload.
 * @return false if throttling or a partial UART write prevented a full send.
 */
auto ControllerSerialLink::sendJson(constants::payloads::StaticType payloadType) -> bool
{
    using constants::payloads::StaticType;
    if (payloadType == StaticType::PING_ && !this->canPing())
    {
        return false;
    }

    // Select the prebuilt static payload table that matches the active wire format.
#ifdef CONFIG_MSG_PACK_ARDUINO
    constexpr bool useMsgPack = true;
#else
    constexpr bool useMsgPack = false;
#endif

    const auto payloadToSend = utils::payloads::getSerial<useMsgPack>(payloadType);

    if (!payloadToSend.empty())
    {
        if (!beginTransmission())
        {
            return false;
        }
        const std::size_t writtenBytes = this->serial->write(payloadToSend.data(), payloadToSend.size());
        if (writtenBytes != payloadToSend.size())
        {
            txIncomplete = writtenBytes != 0U;
            return false;
        }
        this->updateLastSentTime();
        return true;
    }

    return false;
}

/**
 * @brief Serialize and send one ArduinoJson document over the controller link.
 * @details The active wire codec is selected at build time. JSON builds
 *          serialize newline-delimited text frames, while MsgPack builds emit
 *          the compact binary representation through the framed serial
 *          transport used on the controller link.
 *
 * @param json document to serialize and send over the active serial codec.
 * @return true if the full serialized payload has been accepted by the UART.
 * @return false if serialization produced no bytes or the UART accepted only a
 *         partial frame.
 */
auto ControllerSerialLink::sendJson(const JsonDocument &json) -> bool
{
    DP_CONTEXT();
    DP("↑ Document to send: ");
    DPJ(json);
    if (!beginTransmission())
    {
        return false;
    }
#ifdef CONFIG_MSG_PACK_ARDUINO
    MsgPackFrameWriter framedWriter(*this->serial);
    if (!framedWriter.beginFrame())
    {
        return false;
    }

    lsh::bridge::communication::CheckedWriter<Print> checkedWriter(framedWriter);
    const std::size_t writtenPayloadBytes = serializeMsgPack(json, checkedWriter);
    const bool frameEnded = !checkedWriter.failed() && framedWriter.endFrame();
    if (writtenPayloadBytes == 0U || checkedWriter.failed() || !frameEnded)
    {
        return false;
    }
#else
    lsh::bridge::communication::CheckedWriter<Print> checkedWriter(*this->serial);
    const std::size_t writtenPayloadBytes = serializeJson(json, checkedWriter);
    // Append the newline delimiter ONLY for JSON-based communication.
    // MsgPack doesn't need it.
    const std::size_t writtenDelimiterBytes = checkedWriter.write(static_cast<std::uint8_t>('\n'));
    if (writtenPayloadBytes == 0U || writtenDelimiterBytes != 1U || checkedWriter.failed())
    {
        txIncomplete = writtenPayloadBytes != 0U;
        return false;
    }
#endif  // CONFIG_MSG_PACK_ARDUINO
    this->updateLastSentTime();
    return true;
}

/**
 * @brief Forwards a raw buffer of a known size using the active serial codec.
 * @details This is the most efficient method for forwarding payloads (like from
 * MQTT) as it uses a single, non-iterative `write()` operation and doesn't rely
 * on null-termination.
 * @param buffer A constant pointer to the start of the buffer.
 * @param length The number of bytes to write from the buffer.
 * @return true if the full raw payload frame has been accepted by the UART.
 * @return false if the buffer is invalid or the UART accepted only part of the frame.
 */
auto ControllerSerialLink::sendJson(const char *buffer, size_t length) -> bool
{
    DP_CONTEXT();
    if (!buffer || length == 0 || !beginTransmission())
        return false;
#ifdef CONFIG_MSG_PACK_ARDUINO
    if (!this->sendFramedMsgPackBuffer(reinterpret_cast<const std::uint8_t *>(buffer), length))
    {
        return false;
    }
#else
    const std::size_t writtenPayloadBytes = this->serial->write(reinterpret_cast<const uint8_t *>(buffer), length);
    // Append the newline delimiter ONLY for JSON-based communication.
    const std::size_t writtenDelimiterBytes = writtenPayloadBytes == length ? this->serial->write("\n", 1) : 0U;
    if (writtenPayloadBytes != length || writtenDelimiterBytes != 1U)
    {
        txIncomplete = writtenPayloadBytes != 0U;
        return false;
    }
#endif
    this->updateLastSentTime();
    return true;
}

/**
 * @brief Send one coalesced `SET_STATE` command without building a JsonDocument.
 * @details The shape is fixed by the LSH wire protocol, so this path writes the
 *          exact JSON or MsgPack bytes for `{"p":12,"s":[...]}` directly to
 *          the active serial transport.
 */
auto ControllerSerialLink::sendSetStateCommand(const DesiredActuatorStateBitset &desiredSnapshot, std::uint8_t totalActuators) -> bool
{
    DP_CONTEXT();
    using namespace lsh::bridge::protocol;

    if (!beginTransmission())
    {
        return false;
    }
    const std::uint8_t byteCount = packedStateByteCount(totalActuators);
#ifdef CONFIG_MSG_PACK_ARDUINO
    MsgPackFrameWriter framedWriter(*this->serial);
    if (!framedWriter.beginFrame())
    {
        return false;
    }

    lsh::bridge::communication::CheckedWriter<Print> checkedWriter(framedWriter);
    lsh::bridge::communication::writePackedState(checkedWriter, byteCount, [&](std::uint8_t index)
                                                 { return packedStateByteFromBits(desiredSnapshot, index, totalActuators); });

    const bool frameEnded = !checkedWriter.failed() && framedWriter.endFrame();
    if (checkedWriter.failed() || !frameEnded)
    {
        return false;
    }
#else
    lsh::bridge::communication::CheckedWriter<Print> checkedWriter(*this->serial);
    writeAsciiLiteral(checkedWriter, "{\"p\":12,\"s\":[");
    for (std::uint8_t byteIndex = 0U; byteIndex < byteCount; ++byteIndex)
    {
        if (byteIndex != 0U)
        {
            (void)checkedWriter.write(static_cast<std::uint8_t>(','));
        }
        writeUint8Decimal(checkedWriter, packedStateByteFromBits(desiredSnapshot, byteIndex, totalActuators));
    }
    writeAsciiLiteral(checkedWriter, "]}\n");
    if (checkedWriter.failed())
    {
        return false;
    }
#endif

    this->updateLastSentTime();
    return true;
}

/**
 * @brief Send one fixed-shape click command without building a JsonDocument.
 */
auto ControllerSerialLink::sendClickCommand(lsh::bridge::protocol::Command command,
                                            std::uint8_t clickType,
                                            std::uint8_t clickableId,
                                            std::uint8_t correlationId) -> bool
{
    DP_CONTEXT();
    using namespace lsh::bridge::protocol;
    if (!beginTransmission())
    {
        return false;
    }

#ifdef CONFIG_MSG_PACK_ARDUINO
    MsgPackFrameWriter framedWriter(*this->serial);
    if (!framedWriter.beginFrame())
    {
        return false;
    }

    lsh::bridge::communication::CheckedWriter<Print> checkedWriter(framedWriter);
    lsh::bridge::communication::writeClick(checkedWriter, command, clickType, clickableId, correlationId);

    const bool frameEnded = !checkedWriter.failed() && framedWriter.endFrame();
    if (checkedWriter.failed() || !frameEnded)
    {
        return false;
    }
#else
    lsh::bridge::communication::CheckedWriter<Print> checkedWriter(*this->serial);
    writeAsciiLiteral(checkedWriter, "{\"p\":");
    writeUint8Decimal(checkedWriter, static_cast<std::uint8_t>(command));
    writeAsciiLiteral(checkedWriter, ",\"t\":");
    writeUint8Decimal(checkedWriter, clickType);
    writeAsciiLiteral(checkedWriter, ",\"i\":");
    writeUint8Decimal(checkedWriter, clickableId);
    writeAsciiLiteral(checkedWriter, ",\"c\":");
    writeUint8Decimal(checkedWriter, correlationId);
    writeAsciiLiteral(checkedWriter, "}\n");
    if (checkedWriter.failed())
    {
        return false;
    }
#endif

    this->updateLastSentTime();
    return true;
}

/**
 * @brief Copy the last controller-confirmed state into the desired-state shadow.
 * @details The bridge uses this helper when it decides that pending MQTT-side
 *          intent must be discarded, for example after a command storm
 *          or after losing runtime synchronization.
 */
void ControllerSerialLink::realignDesiredStateShadowWithAuthoritativeLocked()
{
    this->desiredActuatorStates = this->virtualDevice.getStateBits();
}

/**
 * @brief Forget every pending desired-state change and reset batch bookkeeping.
 * @details This helper is the "safe abort" path for the coalescing logic. It
 *          drops unconfirmed remote intent, realigns the desired-state shadow
 *          with the last authoritative controller snapshot, and clears all
 *          batch timers/counters.
 *
 */
void ControllerSerialLink::clearPendingActuatorBatchLocked()
{
    this->realignDesiredStateShadowWithAuthoritativeLocked();
    this->fullActuatorStatePending = false;
    this->desiredDirtyActuators.reset();
    this->refreshPendingActuatorBatchStateLocked();
    this->bumpActuatorCommandBatchRevisionLocked();
}

/**
 * @brief Update the settle window and storm counters for the pending actuator commands.
 *
 * @param restartSettleWindow if true, restart the quiet window from the
 *        current real time.
 * @param markNewMutation if true, count this refresh as one newly accepted
 *        command change merged into the current batch.
 */
void ControllerSerialLink::refreshPendingActuatorBatchStateLocked(bool restartSettleWindow, bool markNewMutation)
{
    const bool wasBatchPending = this->actuatorCommandBatchPending;
    this->actuatorCommandBatchPending = this->fullActuatorStatePending || this->desiredDirtyActuators.any();
    if (!this->actuatorCommandBatchPending)
    {
        this->firstDesiredActuatorUpdate_ms = 0U;
        this->lastDesiredActuatorUpdate_ms = 0U;
        this->pendingActuatorMutationCount = 0U;
    }
    else if (!wasBatchPending)
    {
        const auto now = timeKeeper::getTime();
        this->firstDesiredActuatorUpdate_ms = now;
        this->lastDesiredActuatorUpdate_ms = now;
        this->pendingActuatorMutationCount = markNewMutation ? 1U : 0U;
    }
    else if (restartSettleWindow)
    {
        this->lastDesiredActuatorUpdate_ms = timeKeeper::getTime();
    }

    if (this->actuatorCommandBatchPending && markNewMutation && wasBatchPending &&
        this->pendingActuatorMutationCount < constants::runtime::ACTUATOR_COMMAND_MAX_MUTATION_COUNT)
    {
        ++this->pendingActuatorMutationCount;
    }
}

/**
 * @brief Invalidate serial completions after clearing or replacing the whole batch.
 */
void ControllerSerialLink::bumpActuatorCommandBatchRevisionLocked() noexcept
{
    ++this->actuatorCommandBatchRevision;
}

/**
 * @brief Stage one actuator command inside the desired-state shadow.
 *
 * @param actuatorId logical actuator ID received from MQTT/Homie.
 * @param state desired actuator state.
 * @param receivedMs first fragment or Homie callback time, before waiting for the lock.
 * @return true if the command was consumed, including duplicates and local overrides.
 * @return false if the actuator ID does not exist in the cached topology.
 */
#ifdef CONFIG_ACTUATOR_COMMAND_MIN_INTERVAL_MS
auto ControllerSerialLink::stageSingleActuatorCommand(uint8_t actuatorId, bool state, std::uint32_t receivedMs) -> bool
#else
auto ControllerSerialLink::stageSingleActuatorCommand(uint8_t actuatorId, bool state) -> bool
#endif
{
    DP_CONTEXT();
    DPL("↑ ID: ", actuatorId, " | state: ", state);

    // MQTT and Homie address actuators by logical wire ID, while internal arrays
    // are indexed by compact position. Resolve the ID once before touching the
    // desired-state shadow.
    std::uint8_t actuatorIndex = 0U;
    if (!this->virtualDevice.tryGetActuatorIndex(actuatorId, actuatorIndex))
    {
        return false;
    }

    this->lockActuatorCommandState();
#ifdef CONFIG_ACTUATOR_COMMAND_MIN_INTERVAL_MS
    if (this->localHasPriorityLocked(actuatorIndex, receivedMs, timeKeeper::getRealTime()))
    {
        this->unlockActuatorCommandState();
        return true;
    }
#endif
    // If this exact actuator already has the same target value staged in the
    // currently pending batch, treat the repeat as a no-op so it doesn't keep
    // stretching the settle window for everyone else.
    if ((this->fullActuatorStatePending || this->desiredDirtyActuators.test(actuatorIndex)) &&
        this->desiredActuatorStates.test(actuatorIndex) == state)
    {
        DPL("Ignoring duplicate pending actuator command for ID ", actuatorId);
        this->unlockActuatorCommandState();
        return true;
    }

    this->desiredActuatorStates.set(actuatorIndex, state);
    // An older controller snapshot cannot acknowledge a command that has not left the bridge.
    this->desiredDirtyActuators.set(actuatorIndex);
    this->refreshPendingActuatorBatchStateLocked(true, true);
    this->unlockActuatorCommandState();
    return true;
}

/**
 * @brief Stage a full packed SET_STATE request inside the desired-state shadow.
 * @param packedBytes packed actuator-state bytes.
 * @return true if the payload is valid and has been staged.
 * @return false if the payload shape or contents are invalid.
 */
auto ControllerSerialLink::stageDesiredPackedState(const JsonArrayConst &packedBytes) -> bool
{
    const auto totalActuators = this->virtualDevice.getTotalActuators();
    const std::uint8_t expectedBytes = packedStateByteCount(totalActuators);
    if (packedBytes.isNull() || packedBytes.size() != expectedBytes)
    {
        return false;
    }

    if (totalActuators == 0U)
    {
        return true;
    }

    DesiredActuatorStateBitset desiredSnapshot{};
    if (!decodeDesiredPackedState(packedBytes, totalActuators, desiredSnapshot))
    {
        return false;
    }

    this->stageFullActuatorState(desiredSnapshot);
    return true;
}

/**
 * @brief Stage a full packed SET_STATE request from raw validated MQTT bytes.
 */
auto ControllerSerialLink::stageDesiredPackedStateBytes(const std::uint8_t *packedBytes, std::uint8_t packedByteCount) -> bool
{
    const auto totalActuators = this->virtualDevice.getTotalActuators();
    const std::uint8_t expectedBytes = packedStateByteCount(totalActuators);
    if (packedBytes == nullptr || packedByteCount != expectedBytes)
    {
        return false;
    }

    if (totalActuators == 0U)
    {
        return true;
    }

    DesiredActuatorStateBitset desiredSnapshot{};
    if (!decodeDesiredPackedStateBytes(packedBytes, packedByteCount, totalActuators, desiredSnapshot))
    {
        return false;
    }

    this->stageFullActuatorState(desiredSnapshot);
    return true;
}

void ControllerSerialLink::stageFullActuatorState(const DesiredActuatorStateBitset &requested)
{
    this->lockActuatorCommandState();
#ifdef CONFIG_ACTUATOR_COMMAND_MIN_INTERVAL_MS
    // Keep SET_STATE atomic. Protected positions inherit the local state or
    // a newer, already eligible intent instead of replaying the old request.
    auto desiredSnapshot = requested;
    const auto now = timeKeeper::getRealTime();
    const auto total = this->virtualDevice.getTotalActuators();
    std::uint8_t protectedCount = 0U;
    for (std::uint8_t index = 0U; index < total; ++index)
    {
        if (this->localHasPriorityLocked(index, this->queuedCommandTimeMs, now))
        {
            desiredSnapshot.set(index, this->desiredActuatorStates.test(index));
            ++protectedCount;
        }
    }
    if (protectedCount == total)
    {
        this->unlockActuatorCommandState();
        return;
    }
#else
    const auto &desiredSnapshot = requested;
#endif
    if (!this->fullActuatorStatePending || this->desiredActuatorStates != desiredSnapshot)
    {
        // An explicit full write supersedes all earlier per-ID intents.
        this->fullActuatorStatePending = true;
        this->desiredActuatorStates = desiredSnapshot;
        this->desiredDirtyActuators.reset();
        this->bumpActuatorCommandBatchRevisionLocked();
        this->refreshPendingActuatorBatchStateLocked(true, true);
    }
    this->unlockActuatorCommandState();
}

#ifdef CONFIG_ACTUATOR_COMMAND_MIN_INTERVAL_MS
// STATE has no origin tag. Only a recent successful write that actually
// requested a change can explain the next binary edge on that same output.
void ControllerSerialLink::noteActuatorTransitions(const ActuatorStateMask &confirmed)
{
    this->lockActuatorCommandState();
    const auto now = timeKeeper::getTime();
    const auto changed = this->virtualDevice.getStateBits() ^ confirmed;
    const auto total = this->virtualDevice.getTotalActuators();
    for (std::uint8_t index = 0U; index < total; ++index)
    {
        if (!changed.test(index))
        {
            continue;
        }
        const bool remote =
            this->awaitingRemoteChange.test(index) && now - this->lastActuatorActivityMs[index] < CONFIG_ACTUATOR_COMMAND_MIN_INTERVAL_MS;
        this->awaitingRemoteChange.reset(index);
        this->recordActuatorActivityLocked(index, now);
        if (remote)
        {
            continue;
        }

        // Discard the conflicting intent now. Merely delaying it would undo
        // the local operation when the controller debounce expires.
        this->lastLocalChangeMs[index] = now;
        this->localChangeSeen.set(index);
        this->desiredActuatorStates.set(index, confirmed.test(index));
        this->desiredDirtyActuators.reset(index);
    }
    this->refreshPendingActuatorBatchStateLocked();
    this->unlockActuatorCommandState();
}
#endif

/**
 * @brief Send at most one settled command per loop. Single writes keep their wire IDs.
 * @details Producers can stage newer commands while the main loop writes the UART.
 *          Only consume the targets actually written; a replacement full command or
 *          a loss of synchronization invalidates the entire in-flight snapshot.
 */
void ControllerSerialLink::processPendingActuatorBatch()
{
    using namespace lsh::bridge::protocol;
    this->lockActuatorCommandState();
    if (!this->actuatorCommandBatchPending)
    {
        this->unlockActuatorCommandState();
        return;
    }

    const auto now = timeKeeper::getTime();
    const bool settled = now - this->lastDesiredActuatorUpdate_ms >= constants::runtime::ACTUATOR_COMMAND_SETTLE_INTERVAL_MS;
    // Once settled, a slow UART must not turn the retry or remaining IDs into a command storm.
    const auto activeDuration = (settled ? this->lastDesiredActuatorUpdate_ms : now) - this->firstDesiredActuatorUpdate_ms;
    if (activeDuration >= constants::runtime::ACTUATOR_COMMAND_MAX_PENDING_MS ||
        this->pendingActuatorMutationCount >= constants::runtime::ACTUATOR_COMMAND_MAX_MUTATION_COUNT)
    {
        this->pendingActuatorStormDiagnostic.pendingDurationMs = now - this->firstDesiredActuatorUpdate_ms;
        this->pendingActuatorStormDiagnostic.mutationCount = this->pendingActuatorMutationCount;
        this->hasPendingActuatorStormDiagnostic = true;
        this->clearPendingActuatorBatchLocked();
        this->unlockActuatorCommandState();
        return;
    }
    if (!settled)
    {
        this->unlockActuatorCommandState();
        return;
    }

    const bool sendFull = this->fullActuatorStatePending;
    const auto snapshotRevision = this->actuatorCommandBatchRevision;
    const auto desiredSnapshot = this->desiredActuatorStates;
    const auto totalActuators = this->virtualDevice.getTotalActuators();
    std::uint8_t index = 0U;
    // Keep a newer intent in the existing batch until it can be written.
    // Other IDs remain independent. A packed snapshot must stay atomic.
    const auto waiting = [&](std::uint8_t target)
    {
#ifdef CONFIG_ACTUATOR_COMMAND_MIN_INTERVAL_MS
        return this->actuatorActivitySeen.test(target) &&
               now - this->lastActuatorActivityMs[target] < CONFIG_ACTUATOR_COMMAND_MIN_INTERVAL_MS;
#else
        (void)target;
        return false;
#endif
    };
    if (sendFull)
    {
        for (std::uint8_t target = 0U; target < totalActuators; ++target)
        {
            if (waiting(target))
            {
                this->unlockActuatorCommandState();
                return;
            }
        }
    }
    else
    {
        while (index < totalActuators && (!this->desiredDirtyActuators.test(index) || waiting(index)))
        {
            ++index;
        }
    }
    if (index == totalActuators)
    {
        this->unlockActuatorCommandState();
        return;
    }
    this->unlockActuatorCommandState();

    if (sendFull)
    {
        if (!this->sendSetStateCommand(desiredSnapshot, totalActuators))
        {
            return;
        }
    }
    else
    {
        StaticJsonDocument<JSON_OBJECT_SIZE(3)> command;
        command[KEY_PAYLOAD] = static_cast<std::uint8_t>(Command::SET_SINGLE_ACTUATOR);
        command[KEY_ID] = this->virtualDevice.getActuatorId(index);
        command[KEY_STATE] = desiredSnapshot.test(index) ? 1U : 0U;
        if (!this->sendJson(command))
        {
            return;
        }
    }

    this->lockActuatorCommandState();
#ifdef CONFIG_ACTUATOR_COMMAND_MIN_INTERVAL_MS
    // A successful write starts the interval even if a newer intent arrived during TX.
    const auto sent = timeKeeper::getRealTime();
    const auto recordWrite = [&](std::uint8_t target)
    {
        this->recordActuatorActivityLocked(target, sent);
        this->awaitingRemoteChange.set(target, desiredSnapshot.test(target) != this->virtualDevice.getStateBits().test(target));
    };
    if (sendFull)
    {
        for (std::uint8_t target = 0U; target < totalActuators; ++target)
        {
            recordWrite(target);
        }
    }
    else
    {
        recordWrite(index);
    }
#endif
    if (this->actuatorCommandBatchRevision == snapshotRevision)
    {
        if (sendFull)
        {
            this->fullActuatorStatePending = false;
            this->desiredDirtyActuators &= (this->desiredActuatorStates ^ desiredSnapshot);
        }
        else if (this->desiredActuatorStates.test(index) == desiredSnapshot.test(index))
        {
            this->desiredDirtyActuators.reset(index);
        }
        this->refreshPendingActuatorBatchStateLocked();
    }
    this->unlockActuatorCommandState();
}

/**
 * @brief Drop every pending desired-state change and realign the shadow.
 * @details This is used when the runtime loses authoritative synchronization
 *          and must forget any MQTT-side desired state until a fresh
 *          controller-backed snapshot is available again.
 */
void ControllerSerialLink::clearPendingActuatorBatch()
{
    this->lockActuatorCommandState();
#ifdef CONFIG_ACTUATOR_COMMAND_MIN_INTERVAL_MS
    // A replacement topology may reuse a compact index for another output.
    this->actuatorActivitySeen.reset();
    this->localChangeSeen.reset();
    this->awaitingRemoteChange.reset();
#endif
    this->clearPendingActuatorBatchLocked();
    this->unlockActuatorCommandState();
}

/**
 * @brief Refresh untouched positions while preserving every outstanding explicit target.
 */
void ControllerSerialLink::reconcileDesiredActuatorStatesFromAuthoritative()
{
    this->lockActuatorCommandState();
    if (!this->fullActuatorStatePending)
    {
        this->desiredActuatorStates = (this->desiredActuatorStates & this->desiredDirtyActuators) |
                                      (this->virtualDevice.getStateBits() & ~this->desiredDirtyActuators);
    }
    this->unlockActuatorCommandState();
}

/**
 * @brief Copy the last pending unstable-batch diagnostic without clearing it.
 * @details The outer bridge runtime uses this method to build a bridge-local
 *          MQTT diagnostic event on the `bridge` topic only after publishing is
 *          known to be possible.
 *
 * @param outDiagnostic destination structure that receives the diagnostic.
 * @return true if a diagnostic was available.
 * @return false if no unstable batch has been dropped since the last clear.
 */
auto ControllerSerialLink::peekPendingActuatorStormDiagnostic(ActuatorStormDiagnostic &outDiagnostic) -> bool
{
    bool hasDiagnostic = false;
    this->lockActuatorCommandState();
    if (this->hasPendingActuatorStormDiagnostic)
    {
        outDiagnostic = this->pendingActuatorStormDiagnostic;
        hasDiagnostic = true;
    }
    this->unlockActuatorCommandState();
    return hasDiagnostic;
}

/**
 * @brief Clear the last unstable-batch diagnostic after the outer bridge has
 *        reported it.
 */
void ControllerSerialLink::clearPendingActuatorStormDiagnostic()
{
    this->lockActuatorCommandState();
    this->hasPendingActuatorStormDiagnostic = false;
    this->pendingActuatorStormDiagnostic = ActuatorStormDiagnostic{};
    this->unlockActuatorCommandState();
}

/**
 * @brief Count one Homie command that was consumed locally but not staged.
 *
 * @param reason why the Homie `/set` value could not become controller intent.
 */
void ControllerSerialLink::recordRejectedHomieCommand(HomieRejectedCommandReason reason)
{
    this->lockActuatorCommandState();
    switch (reason)
    {
    case HomieRejectedCommandReason::RuntimeDesynchronized:
        incrementDiagnosticCounter(this->rejectedHomieDesyncCommandCount);
        break;

    case HomieRejectedCommandReason::InvalidPayload:
        incrementDiagnosticCounter(this->rejectedHomieInvalidPayloadCommandCount);
        break;

    case HomieRejectedCommandReason::StageFailed:
        incrementDiagnosticCounter(this->rejectedHomieStageFailedCommandCount);
        break;
    }
    this->unlockActuatorCommandState();
}

/**
 * @brief Clear accumulated Homie rejected-command counters.
 */
void ControllerSerialLink::clearRejectedHomieCounters()
{
    this->lockActuatorCommandState();
    this->rejectedHomieDesyncCommandCount = 0U;
    this->rejectedHomieInvalidPayloadCommandCount = 0U;
    this->rejectedHomieStageFailedCommandCount = 0U;
    this->unlockActuatorCommandState();
}

/**
 * @brief Snapshot accumulated Homie rejected-command counters.
 */
void ControllerSerialLink::snapshotRejectedHomieCounters(std::uint16_t &outRejectedDesyncCommands,
                                                         std::uint16_t &outRejectedInvalidPayloadCommands,
                                                         std::uint16_t &outRejectedStageFailedCommands)
{
    this->lockActuatorCommandState();
    outRejectedDesyncCommands = this->rejectedHomieDesyncCommandCount;
    outRejectedInvalidPayloadCommands = this->rejectedHomieInvalidPayloadCommandCount;
    outRejectedStageFailedCommands = this->rejectedHomieStageFailedCommandCount;
    this->unlockActuatorCommandState();
}

/**
 * @brief Consume Homie rejected-command counters after a successful diagnostic publish.
 */
void ControllerSerialLink::consumeRejectedHomieCounters(std::uint16_t rejectedDesyncCommands,
                                                        std::uint16_t rejectedInvalidPayloadCommands,
                                                        std::uint16_t rejectedStageFailedCommands)
{
    this->lockActuatorCommandState();
    this->rejectedHomieDesyncCommandCount =
        rejectedDesyncCommands >= this->rejectedHomieDesyncCommandCount
            ? 0U
            : static_cast<std::uint16_t>(this->rejectedHomieDesyncCommandCount - rejectedDesyncCommands);
    this->rejectedHomieInvalidPayloadCommandCount =
        rejectedInvalidPayloadCommands >= this->rejectedHomieInvalidPayloadCommandCount
            ? 0U
            : static_cast<std::uint16_t>(this->rejectedHomieInvalidPayloadCommandCount - rejectedInvalidPayloadCommands);
    this->rejectedHomieStageFailedCommandCount =
        rejectedStageFailedCommands >= this->rejectedHomieStageFailedCommandCount
            ? 0U
            : static_cast<std::uint16_t>(this->rejectedHomieStageFailedCommandCount - rejectedStageFailedCommands);
    this->unlockActuatorCommandState();
}

/**
 * @brief Register the high-level payload callback used by the outer bridge runtime.
 *
 * @param callback delegate invoked after one complete controller frame has been
 *        decoded and classified.
 */
void ControllerSerialLink::onMessage(MessageCallback callback)
{
    this->messageCallback = callback;
}

// Keep the wire type for observers, but only validated frames refresh liveness.
void ControllerSerialLink::deliverFrame(DeserializeExitCode messageType, DeserializeExitCode validationResult, const ReceivedState &state)
{
    if (isLivenessEligibleFrameType(validationResult))
    {
        this->updateLastReceivedTime();
    }
    if (this->messageCallback.is_valid())
    {
        this->messageCallback(messageType, this->receivedDoc, state);
    }
}

/**
 * @brief Validate a parsed frame before refreshing liveness; dispatch its original type even on a semantic error.
 * @details The runtime uses the STATE validation result to choose its recovery request. A valid mask can be applied
 *          immediately if the current bootstrap phase allows it.
 */
void ControllerSerialLink::dispatchReceivedMessage()
{
    const auto messageType = this->deserialize();
    ReceivedState state{};
    if (messageType == DeserializeExitCode::OK_DETAILS)
    {
        // Only DETAILS needs a topology snapshot. Dispatch while the borrowed pointer is valid.
        DeviceDetailsSnapshot details{};
        const auto result = parseReceivedDetailsSnapshot(this->receivedDoc, details);
        if (result == DeserializeExitCode::OK_DETAILS)
        {
            state.details = &details;
        }
        this->deliverFrame(messageType, result, state);
        return;
    }
    if (messageType == DeserializeExitCode::OK_STATE)
    {
        state.result = decodeReceivedPackedState(this->receivedDoc, this->virtualDevice.getTotalActuators(), state.mask);
        this->deliverFrame(messageType, state.result, state);
        return;
    }
    this->deliverFrame(messageType, messageType, state);
}

/**
 * @brief Reads the serial buffer, processes at most one complete message, and invokes
 *        the registered callback for it.
 * @details JSON transport uses newline-delimited text frames. MsgPack
 *          transport uses a SLIP-like delimiter-and-escape layer on top of the
 *          pure MsgPack payload, so the serial path never relies on stream
 *          timeouts as implicit framing. Each call also obeys a raw-byte
 *          fairness budget so noisy UART traffic cannot monopolize one bridge
 *          loop iteration. Complete decoded payloads reach the runtime callback,
 *          while only semantically valid frames refresh serial liveness.
 * @note Keep decoder scratch space off the stack until serial input arrives.
 */
__attribute__((noinline)) void ControllerSerialLink::processSerialBuffer()
{
    std::uint16_t consumedBytes = 0U;

#ifdef CONFIG_MSG_PACK_ARDUINO
    const std::uint32_t nowRealTime_ms = timeKeeper::getTime();
    this->msgPackFrameReceiver.resetIfIdle(nowRealTime_ms, constants::controllerSerial::ARDCOM_SERIAL_MSGPACK_FRAME_IDLE_TIMEOUT_MS);

    while (this->serial->available() && consumedBytes < constants::controllerSerial::SERIAL_MAX_RX_BYTES_PER_LOOP)
    {
        const int rawByte = this->serial->read();
        if (rawByte < 0)
        {
            break;
        }
        ++consumedBytes;

        const auto consumeResult = this->msgPackFrameReceiver.consumeByte(static_cast<std::uint8_t>(rawByte), nowRealTime_ms);
        if (consumeResult == MsgPackFrameConsumeResult::FrameDiscarded)
        {
            reportFrameError();
            DPL("Discarded malformed framed MsgPack controller payload.");
            continue;
        }

        if (consumeResult != MsgPackFrameConsumeResult::FrameComplete)
        {
            continue;
        }

        this->receivedDoc.clear();
        lsh::transport::FrameReader reader(this->msgPackFrameReceiver.frameData(), this->msgPackFrameReceiver.frameLength());
        const DeserializationError deserializationError = deserializeMsgPack(this->receivedDoc, reader);
        this->msgPackFrameReceiver.reset();
        if (deserializationError != DeserializationError::Ok || !reader.empty())
        {
            reportFrameError();
            DPL("MsgPack deserialization error: ", deserializationError.c_str());
            return;
        }

        this->dispatchReceivedMessage();
        return;
    }
    return;

#else
    while (this->serial->available() && consumedBytes < constants::controllerSerial::SERIAL_MAX_RX_BYTES_PER_LOOP)
    {
        const int rawByte = this->serial->read();
        if (rawByte < 0)
        {
            break;
        }
        ++consumedBytes;

        char receivedChar = static_cast<char>(rawByte);

        if (this->discardInputUntilNewline)
        {
            if (receivedChar == '\n')
            {
                this->discardInputUntilNewline = false;
            }
            continue;
        }

        if (receivedChar == '\n')
        {
            if (this->rxBufferIndex == 0)
            {
                continue;
            }

            this->rxBuffer[this->rxBufferIndex] = '\0';
            this->receivedDoc.clear();
            lsh::transport::FrameReader reader(this->rxBuffer, this->rxBufferIndex);
            const auto deserializationError = deserializeJson(this->receivedDoc, reader);
            this->rxBufferIndex = 0;

            if (deserializationError == DeserializationError::Ok && reader.jsonComplete())
            {
                this->dispatchReceivedMessage();
                return;
            }
            else
            {
                reportFrameError();
                DPL("Deserialization err: ", deserializationError.c_str(), " on message: ", this->rxBuffer);
            }
        }
        else
        {
            if (this->rxBufferIndex < sizeof(this->rxBuffer) - 1)
            {
                this->rxBuffer[this->rxBufferIndex++] = receivedChar;
            }
            else
            {
                // Ignore the rest of the oversized frame until its newline arrives,
                // otherwise the payload tail could be mistaken for a new command.
                this->rxBufferIndex = 0;
                this->discardInputUntilNewline = true;
                reportFrameError();
                DPL("Buffer overflow during serial read! Message discarded.");
            }
        }
    }
#endif
}

/**
 * @brief Identify the payload type of the last decoded controller document.
 * @details Classification remains separate from serial-liveness validation so
 *          the application callback can preserve its type-specific recovery
 *          policy for malformed details and state frames.
 * @return A DeserializeExitCode representing the received message type.
 */
auto ControllerSerialLink::deserialize() -> constants::DeserializeExitCode
{
    DP_CONTEXT();
    using namespace lsh::bridge::protocol;

    std::uint8_t rawCommandId = 0U;
    if (!utils::json::tryGetUint8Scalar(this->receivedDoc[KEY_PAYLOAD], rawCommandId))
    {
        return this->receivedDoc[KEY_PAYLOAD].isNull() ? DeserializeExitCode::ERR_MISSING_KEY_PAYLOAD
                                                       : DeserializeExitCode::ERR_UNKNOWN_PAYLOAD;
    }

    switch (static_cast<Command>(rawCommandId))
    {
    case Command::DEVICE_DETAILS:
        return DeserializeExitCode::OK_DETAILS;
    case Command::ACTUATORS_STATE:
        return DeserializeExitCode::OK_STATE;
    case Command::NETWORK_CLICK_REQUEST:
    case Command::NETWORK_CLICK_CONFIRM:
    {
        ValidatedNetworkClickPayload clickPayload{};
        return validateReceivedNetworkClickPayload(this->receivedDoc, clickPayload);
    }
    case Command::BOOT:
        return DeserializeExitCode::OK_BOOT;
    case Command::PING_:
        return DeserializeExitCode::OK_PING;
    default:
        return DeserializeExitCode::OK_OTHER_PAYLOAD;
    }
}

/**
 * @brief Validate and materialize received details without mutating the active model.
 * @details The bridge uses this method when it must compare a fresh controller
 *          topology against the currently cached one before deciding whether a
 *          reboot is required.
 *
 * @param outDetails destination snapshot that receives the validated topology.
 * @return constants::DeserializeExitCode::OK_DETAILS if the last received
 *         payload is a valid `DEVICE_DETAILS` frame and has been copied into
 *         `outDetails`.
 * @return any other `DeserializeExitCode` if validation fails; in that case the
 *         caller must treat `outDetails` as cleared/transient data only.
 */
auto ControllerSerialLink::parseDetailsFromReceived(DeviceDetailsSnapshot &outDetails) const -> constants::DeserializeExitCode
{
    DP_CONTEXT();
    outDetails.clear();
    return parseReceivedDetailsSnapshot(this->receivedDoc, outDetails);
}

/**
 * @brief Return if device can ping (minimum interval check).
 *
 * @return true if device can ping.
 * @return false if device can't ping.
 */
auto ControllerSerialLink::canPing() const -> bool
{
    // DP_CONTEXT(); // Bloats the serial
    using constants::ping::PING_INTERVAL_CONTROLLINO_MS;
    return (timeKeeper::getTime() - this->lastSentPayloadTime_ms > PING_INTERVAL_CONTROLLINO_MS);
}

/**
 * @brief Set last time payload has been sent to now.
 *
 */
void ControllerSerialLink::updateLastSentTime()
{
    // DP_CONTEXT(); pollutes serial
    txIncomplete = false;
    this->lastSentPayloadTime_ms = timeKeeper::getTime();
}

/**
 * @brief Cache the receive timestamp of the most recent valid controller frame.
 * @details This is also the moment from which the bridge may honestly claim
 *          that the controller link is alive for this boot session.
 */
void ControllerSerialLink::updateLastReceivedTime()
{
    // DP_CONTEXT(); pollutes serial
    this->hasSeenControllerTraffic = true;
    this->lastReceivedPayloadTime_ms = timeKeeper::getTime();
}

/**
 * @brief Creates and sends a "failover" command for a specific click.
 * @details This function is called when a network click cannot be forwarded to
 * MQTT. It reuses the information (click type, button ID) from the last
 * received click message (`receivedDoc`) to construct and send a specific
 * failover command back to the Controllino.
 * @return DeserializeExitCode::ERR_NOT_CONNECTED_FAILOVER_SENT if the specific
 *         click failover command has been accepted by the UART.
 * @return DeserializeExitCode::ERR_NOT_CONNECTED_GENERAL_FAILOVER_SENT if the
 *         bridge could not build the specific click payload but a generic
 *         failover command has been accepted by the UART.
 * @return DeserializeExitCode::ERR_NOT_FORWARDED_OTHER_PROBLEM if the UART did
 *         not accept the fallback command and the click could therefore not be
 *         forwarded nor failed over safely.
 */
auto ControllerSerialLink::triggerFailoverFromReceivedClick() -> constants::DeserializeExitCode
{
    DP_CONTEXT();
    using namespace lsh::bridge::protocol;

    ValidatedNetworkClickPayload clickPayload{};
    const auto validationResult = validateReceivedNetworkClickPayload(this->receivedDoc, clickPayload);
    if (validationResult != DeserializeExitCode::OK_NETWORK_CLICK_REQUEST)
    {
        DPL("Cannot create specific failover, sending general failover.");
        return this->sendJson(StaticType::GENERAL_FAILOVER) ? DeserializeExitCode::ERR_NOT_CONNECTED_GENERAL_FAILOVER_SENT
                                                            : DeserializeExitCode::ERR_NOT_FORWARDED_OTHER_PROBLEM;
    }

    return this->sendClickCommand(Command::FAILOVER_CLICK, clickPayload.clickType, clickPayload.clickableId, clickPayload.correlationId)
               ? DeserializeExitCode::ERR_NOT_CONNECTED_FAILOVER_SENT
               : DeserializeExitCode::ERR_NOT_FORWARDED_OTHER_PROBLEM;
}

/**
 * @brief Return whether the controller is considered connected right now.
 * @details The bridge reports the controller as connected only after it has
 *          decoded at least one valid frame in this boot session and that frame
 *          is inside the configured liveness timeout window. The explicit
 *          `hasSeenControllerTraffic` gate prevents the runtime from treating
 *          a never-seen controller as connected.
 *
 * @return true if attached device is connected.
 * @return false if attached device isn't connected.
 */
auto ControllerSerialLink::isConnected() const -> bool
{
    using constants::ping::CONNECTION_TIMEOUT_CONTROLLINO_MS;
    return this->hasSeenControllerTraffic &&
           ((timeKeeper::getTime() - this->lastReceivedPayloadTime_ms) < CONNECTION_TIMEOUT_CONTROLLINO_MS);
}

// A short write may have stopped halfway through a number or an escape.
// Abort that frame before the next attempt. Only a completed send clears the flag.
bool ControllerSerialLink::beginTransmission()
{
    if (txIncomplete)
    {
#ifdef CONFIG_MSG_PACK_ARDUINO
        using namespace lsh::bridge::transport;
        constexpr std::uint8_t abortFrame[] = {MSGPACK_FRAME_ESCAPE, 0U, MSGPACK_FRAME_END};
#else
        constexpr std::uint8_t abortFrame[] = {'!', '\n'};
#endif
        if (serial->write(abortFrame, sizeof(abortFrame)) != sizeof(abortFrame))
        {
            return false;
        }
    }
    txIncomplete = true;
    return true;
}

void ControllerSerialLink::reportFrameError()
{
    if (messageCallback.is_valid())
    {
        receivedDoc.clear();
        messageCallback(constants::DeserializeExitCode::ERR_JSON_ERROR, receivedDoc, ReceivedState{});
    }
}
