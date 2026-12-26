#pragma once

#include "protocol_types.h"
#include <atomic>
#include <memory>
#include <netinet/in.h>
#include <thread>
#include <vector>

class ThreadPool;
class MultiPktFrame;
class GamepadInterface;

class UdpServer {
public:
    explicit UdpServer(GamepadInterface* gp);
    ~UdpServer();

private:
    bool Init();
    void RecvLoop();
    void dealMultiPacket(int socket, types::frameInfo_t& frameInfo,
                         std::shared_ptr<std::vector<char>> data,
                         const sockaddr_in& clientAddr);
    void dataHandle(int socket, std::shared_ptr<std::vector<char>> data, int dataLen,
                    const sockaddr_in& clientAddr);
    void sendData(int socket, const char* data, int dataLen, const sockaddr_in& clientAddr);

    int mFd = -1;
    std::atomic<bool> mIsRunning_{false};
    std::thread mServerThread_;

    std::unique_ptr<ThreadPool> mThreadPool_;
    std::unique_ptr<MultiPktFrame> mPktFrame_;
    GamepadInterface* mGamepadInterface_{nullptr};
};
