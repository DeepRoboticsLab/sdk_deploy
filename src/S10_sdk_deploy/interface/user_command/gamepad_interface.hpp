/**
 * @file gamepad_interface.hpp
 * @brief gamepad
 * @author DeepRobotics
 * @version 1.0
 * @date 2026-01-07
 *
 * @copyright Copyright (c) 2025  DeepRobotics
 *
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "basic_types.h"
#include "custom_types.h"
#include "user_command_interface.h"

class Heartbeat;

class GamepadInterface : public interface::UserCommandInterface {
public:
    GamepadInterface(RobotName robot_name);
    ~GamepadInterface() override;

    void Start() override;
    void Stop() override;
    UserCommand* GetUserCommand() override;

    int ParseHeader(const char* buffer, int len);
    frameInfo_t ParseHeaderInfo(const char* buffer, int len);
    bool ParseHeader(const char* buffer, int len, int& data_id, char* body, FromType& fromType);
    bool ParseData(const DataInfo& dataInfo, std::string& response);
    void PackingHeaderWithData(const std::string& in, std::string& out, int data_id = 0,
                               NetInfo perNetInfo = {}, size_t totalSize = 0, uint8_t packetId = 0);
    void SplitRes(const std::string& in, std::vector<std::string>& out, size_t max_packet_size = 32 * 1024);

private:
    std::unique_ptr<Heartbeat> mHeartbeat_;

    void TouchHeartbeat();
    void WakeupHeartbeat(const NetInfo& netInfo);
    bool CheckSteerIpConflict(const std::string& ip);
    void ApplyKeyCommand(const std::string& keyStr);
};
