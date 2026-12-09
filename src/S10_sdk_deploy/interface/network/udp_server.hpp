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

#include <memory>

#define UDP_PORT 30004
#define IP "0.0.0.0"
#define UDP_BUFFER_SIZE 1024 * 32

class GamepadInterface;

class UdpServer {
public:
    UdpServer(GamepadInterface* gp);
    ~UdpServer();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
