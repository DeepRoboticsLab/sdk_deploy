#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "protocol_types.h"
#include "custom_types.h"
#include "heartbeat.hpp"
#include "user_command_interface.h"

using namespace interface;
using namespace types;

class GamepadInterface : public UserCommandInterface {
public:
    explicit GamepadInterface(RobotName robot_name);
    ~GamepadInterface() override;

    void Start() override;
    void Stop() override;
    UserCommand* GetUserCommand() override;

    int ParseHeader(const char* buffer, int len);
    frameInfo_t ParseHeaderInfo(const char* buffer, int len);
    bool ParseHeader(const char* buffer, int len, int& data_id, char* body, FromType& fromType);
    bool ParseData(const DataInfo& dataInfo, std::string& response);
    void PackingHeaderWithData(const std::string& in, std::string& out, int data_id = 0,
                               NetInfo perNetInfo = {0}, size_t totalSize = 0, uint8_t packetId = 0);
    void SplitRes(const std::string& in, std::vector<std::string>& out, size_t max_packet_size = 32 * 1024);

private:
    struct Impl;
    std::unique_ptr<Heartbeat> mHeartbeat_;
    std::unique_ptr<Impl> impl_;
};
