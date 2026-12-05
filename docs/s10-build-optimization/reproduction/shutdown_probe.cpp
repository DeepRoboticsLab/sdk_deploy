#include <chrono>
#include <cstring>
#include <iostream>
#include <memory>
#include "command_types.h"
using namespace types;
#include "multi_pkt_frame.hpp"
int main() {
  const auto start = std::chrono::steady_clock::now();
  for (int i=0;i<100;++i) {
    MultiPktFrame frame;
    frameInfo_t part{};
    part.frameId=i; part.frameLen=32; part.packetLen=types::kHeaderSize+8; part.packetId=0;
    auto bytes=std::shared_ptr<char>(new char[part.packetLen](),std::default_delete<char[]>());
    if (frame.dealMultiPacket(part,bytes)) return 2;
    // Destroy with a partial frame and a live cleaner thread.
  }
  double seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
  std::cout << "{\"partial_frame_shutdowns\":100,\"seconds\":" << seconds << "}\n";
  return seconds<2?0:3;
}
