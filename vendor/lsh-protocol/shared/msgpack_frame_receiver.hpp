// Copyright 2026 Jacopo Labardi
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdint.h>

namespace lsh::transport
{
/// Only a closing delimiter can deliver or reject a frame.
enum class MsgPackFrameConsumeResult : uint8_t
{
    Incomplete,
    FrameComplete,
    FrameDiscarded
};

/// Incrementally unescape one serial frame in caller-owned storage. The codec
/// and the UART driver stay outside this class. Read the payload on FrameComplete
/// and call reset() before feeding the next byte.
template <uint8_t End, uint8_t Escape, uint8_t EscapedEnd, uint8_t EscapedEscape> class MsgPackFrameReceiver
{
    enum class State : uint8_t
    {
        Idle,
        Payload,
        Escaped,
        Discarding
    };

    char *const frameBuffer;
    const uint16_t frameCapacity;
    uint16_t length = 0U;
    uint32_t lastByteTimeMs = 0U;
    State state = State::Idle;

public:
    /// Keep the buffer alive for the lifetime of the receiver. Capacity counts
    /// decoded bytes, excluding serial delimiters and escape overhead.
    MsgPackFrameReceiver(char *buffer, uint16_t capacity) noexcept : frameBuffer(buffer), frameCapacity(capacity)
    {}

    /// Wait for a new opening delimiter. The caller still owns the old bytes.
    void reset() noexcept
    {
        length = 0U;
        state = State::Idle;
    }

    /// Silence can abandon a partial frame, never complete one. Unsigned
    /// subtraction also handles a clock tick wrapping through zero.
    void resetIfIdle(uint32_t nowMs, uint32_t idleTimeoutMs) noexcept
    {
        if (state != State::Idle && idleTimeoutMs != 0U && nowMs - lastByteTimeMs >= idleTimeoutMs)
        {
            reset();
        }
    }

    /// Supply the current millisecond tick for idle detection. After an overflow
    /// or invalid escape, ignore the rest of the frame up to its delimiter.
    [[nodiscard]] auto consumeByte(uint8_t byte, uint32_t nowMs) -> MsgPackFrameConsumeResult
    {
        using Result = MsgPackFrameConsumeResult;
        lastByteTimeMs = nowMs;

        if (byte == End)
        {
            // Report one error at the closing delimiter. A dangling escape
            // also invalidates the frame, even when the prefix was valid.
            if (state == State::Escaped || state == State::Discarding)
            {
                reset();
                return Result::FrameDiscarded;
            }
            state = State::Payload;
            return length == 0U ? Result::Incomplete : Result::FrameComplete;
        }
        if (state == State::Idle || state == State::Discarding)
        {
            return Result::Incomplete;
        }
        if (state == State::Payload && byte == Escape)
        {
            state = State::Escaped;
            return Result::Incomplete;
        }
        if (length == frameCapacity || (state == State::Escaped && byte != EscapedEnd && byte != EscapedEscape))
        {
            length = 0U;
            state = State::Discarding;
            return Result::Incomplete;
        }
        if (state == State::Escaped)
        {
            byte = byte == EscapedEnd ? End : Escape;
            state = State::Payload;
        }
        frameBuffer[length++] = static_cast<char>(byte);
        return Result::Incomplete;
    }

    /// Borrow the binary payload until the buffer is reused. It may contain zeros.
    [[nodiscard]] auto frameData() const -> const uint8_t *
    {
        return reinterpret_cast<const uint8_t *>(frameBuffer);
    }

    /// Read this many bytes after FrameComplete and before reset().
    [[nodiscard]] auto frameLength() const -> uint16_t
    {
        return length;
    }
};
}  // namespace lsh::transport
