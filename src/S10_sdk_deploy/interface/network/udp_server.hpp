/**
 * @file udp_server.hpp
 * @brief udp server
 * @author DeepRobotics
 * @version 1.0
 * @date 2026-01-07
 *
 * @copyright Copyright (c) 2025  DeepRobotics
 *
 */

#pragma once

#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include "basic_types.h"
#include "posix_sync.hpp"

#define UDP_PORT 30004
#define IP "0.0.0.0"
#define UDP_BUFFER_SIZE 1024 * 32

struct sockaddr_in;
class ThreadPool;
class MultiPktFrame;
class GamepadInterface;

class UdpServer {
public:
    UdpServer(GamepadInterface* gp);
    ~UdpServer();
    void Stop();

private:
    bool Init();
    void RecvLoop();
    void dealMultiPacket(int socket, types::frameInfo_t& frameInfo, std::shared_ptr<std::vector<char>> data,
                         const sockaddr_in& clientAddr);
    void dataHandle(int socket, std::shared_ptr<std::vector<char>> data, int dataLen,
                    const sockaddr_in& clientAddr);
    void sendData(int socket, const char* data, int dataLen, const sockaddr_in& clientAddr);

    int mFd{-1};
    std::atomic<bool> mIsRunning_{false};
    s10_sync::PosixThread mServerThread_;
    std::unique_ptr<ThreadPool> mThreadPool_;
    std::unique_ptr<MultiPktFrame> mPktFrame_;
    GamepadInterface* mGamepadInterface_{nullptr};
};
