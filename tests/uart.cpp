// Exercise the public receiver without an Arduino toolchain.
#include "msgpack_frame_receiver.hpp"

#include <cassert>
#include <cstdio>

using Result = lsh::transport::MsgPackFrameConsumeResult;
using Receiver = lsh::transport::MsgPackFrameReceiver<0xC0, 0xDB, 0xDC, 0xDD>;

int main()
{
    char buffer[2];  // The third unescaped byte must trigger overflow recovery.
    Receiver receiver(buffer, sizeof(buffer));
    uint32_t tick = 0;
    for (int c = getchar(); c != EOF; c = getchar())
    {
        const auto result = receiver.consumeByte(static_cast<uint8_t>(c), tick++);
        putchar(result == Result::Incomplete ? '.' : result == Result::FrameDiscarded ? 'D' : 'F');
        if (result == Result::FrameComplete)
        {
            fwrite(receiver.frameData(), 1, receiver.frameLength(), stdout);
            receiver.reset();
        }
    }

    // At the timeout boundary an unfinished escape may no longer continue,
    // including across the clock wrap. A disabled timeout preserves the frame.
    receiver.reset();
    assert(receiver.consumeByte(0xC0, UINT32_MAX - 2) == Result::Incomplete);
    assert(receiver.consumeByte(0xDB, UINT32_MAX - 1) == Result::Incomplete);
    receiver.resetIfIdle(2U, 4U);
    assert(receiver.consumeByte(0xDC, 2U) == Result::Incomplete);
    assert(receiver.consumeByte(0xC0, 3U) == Result::Incomplete);
    assert(receiver.consumeByte(0x01, 4U) == Result::Incomplete);
    receiver.resetIfIdle(100U, 0U);
    assert(receiver.consumeByte(0xC0, 101U) == Result::FrameComplete);
    assert(receiver.frameLength() == 1 && receiver.frameData()[0] == 1);
}
