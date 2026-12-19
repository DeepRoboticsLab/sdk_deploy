#include <cassert>
#include <cstring>
#include "common_types.h"
using namespace types;
#include "multi_pkt_frame.hpp"

static bool append(MultiPktFrame &frames, int frame, int packet, const char *body) {
    frameInfo_t info{};
    info.frameLen = 4;
    info.packetLen = kHeaderSize + 2;
    info.frameId = frame;
    info.packetId = packet;
    std::shared_ptr<char> data(new char[info.packetLen](), std::default_delete<char[]>());
    std::memcpy(data.get() + kHeaderSize, body, 2);
    return frames.dealMultiPacket(info, data);
}

int main() {
    for (int i = 0; i < 100; ++i) {
        MultiPktFrame frames;
        assert(!append(frames, 1, 0, "ab"));
    }
    MultiPktFrame frames;
    assert(!append(frames, 2, 1, "cd"));
    assert(!append(frames, 2, 1, "cd"));
    assert(append(frames, 2, 0, "ab"));
    auto data = frames.assembleAndProcessFrame(2);
    assert(data && std::memcmp(data.get() + kHeaderSize, "abcd", 4) == 0);
    frames.clearFrameBuffer(2);
    assert(!frames.assembleAndProcessFrame(2));
    assert(!append(frames, 3, 0, "ab"));
    std::this_thread::sleep_for(std::chrono::seconds(6));
    assert(!append(frames, 3, 1, "cd"));
    assert(append(frames, 3, 0, "ab"));
    std::cout << "PASS 100 early exits, out-of-order assembly, duplicate rejection, expiry and frame ID reuse\n";
}
