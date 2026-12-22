#include "gamepad_interface.hpp"
#include "heartbeat.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <iostream>

GamepadInterface::GamepadInterface(RobotName robot_name)
    : UserCommandInterface(robot_name), mHeartbeat_(std::make_unique<Heartbeat>()) {}

GamepadInterface::~GamepadInterface() = default;

void GamepadInterface::Start() {
    std::cout << "\n╔════════════════════════════════════════════════╗\n"
              << "║                GAMEPAD TELEOP                  ║\n"
              << "╚════════════════════════════════════════════════╝\n"
              << "  Movement:  Left joystick\n"
              << "  Rotation:  Right joystick\n"
              << "  Mode:      R2 (damping)  L1 (stand)  L2 (control)\n"
              << "\n";
}

void GamepadInterface::Stop() {}
UserCommand* GamepadInterface::GetUserCommand() { return usr_cmd_; }

void GamepadInterface::TouchHeartbeat() {
    mHeartbeat_->isConntected_ = true;
    mHeartbeat_->lastHeartbeatTime_ = std::chrono::steady_clock::now();
}

void GamepadInterface::WakeupHeartbeat(const NetInfo& netInfo) {
    mHeartbeat_->wakeUp(netInfo);
}

bool GamepadInterface::CheckSteerIpConflict(const std::string& ip) {
    static std::string LastPerIp = "";
    static int64_t LastPerTime = 0;
    auto now = std::chrono::steady_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    if (LastPerIp.empty() || LastPerIp == ip) {
        LastPerIp = ip;
        LastPerTime = timestamp;
        return true;
    }
    if (timestamp - LastPerTime > 2) {
        LastPerIp = ip;
        LastPerTime = timestamp;
        return true;
    }
    return false;
}

void GamepadInterface::ApplyKeyCommand(const std::string& keyStr) {
    KeyCode code;
    if (keyStr == "G12_KEY_C") {
        code = KeyCode::L1;
    } else if (keyStr == "G12_KEY_A") {
        code = KeyCode::L2;
    } else if (keyStr == "G12_KEY_B") {
        code = KeyCode::R1;
    } else if (keyStr == "G12_KEY_D") {
        code = KeyCode::R2;
    } else {
        return;
    }
    switch (code) {
        case KeyCode::L1:
            if (GetCurrentMotionState() == RobotMotionState::WaitingForStand
                || GetCurrentMotionState() == RobotMotionState::LieDown) {
                usr_cmd_->target_mode = uint8_t(RobotMotionState::StandingUp);
                std::cout << "[MODE] Standing Up\n";
            }
            break;
        case KeyCode::L2:
            if (GetCurrentMotionState() == RobotMotionState::StandingUp) {
                usr_cmd_->target_mode = uint8_t(RobotMotionState::RLControlMode);
                std::cout << "[MODE] RL Control\n";
            }
            break;
        case KeyCode::R1:
            if (GetCurrentMotionState() == RobotMotionState::StandingUp
                || GetCurrentMotionState() == RobotMotionState::RLControlMode) {
                usr_cmd_->target_mode = uint8_t(RobotMotionState::LieDown);
                std::cout << "[MODE] Lie Down\n";
            }
            break;
        case KeyCode::R2:
            usr_cmd_->target_mode = uint8_t(RobotMotionState::JointDamping);
            std::cout << "[MODE] Joint Damping\n";
            break;
        default:
            break;
    }
}

int GamepadInterface::ParseHeader(const char* buffer, int len) {
    if (len < kHeaderSize) return -1;

    if ((uint8_t)buffer[IDX_MAGIC0] != kMagicByte0 ||
        (uint8_t)buffer[IDX_MAGIC1] != kMagicByte2 ||
        (uint8_t)buffer[IDX_MAGIC2] != kMagicByte3) {
        return -1;
    }

    if ((uint8_t)buffer[IDX_FROM_TYPE_BYTE] != kFromTypeInside &&
        (uint8_t)buffer[IDX_FROM_TYPE_BYTE] != kFromTypeUser) {
        return -1;
    }

    int bodyLen = ((uint16_t)buffer[IDX_BODYLEN_HI] << 8) | (uint8_t)buffer[IDX_BODYLEN_LO];
    return bodyLen + kHeaderSize;
}

frameInfo_t GamepadInterface::ParseHeaderInfo(const char* buffer, int len) {
    frameInfo_t info;
    if (len < kHeaderSize) {
        info.frameLen = -1;
        return info;
    }

    if ((uint8_t)buffer[IDX_MAGIC0] != kMagicByte0 ||
        (uint8_t)buffer[IDX_MAGIC1] != kMagicByte2 ||
        (uint8_t)buffer[IDX_MAGIC2] != kMagicByte3) {
        info.frameLen = -1;
        return info;
    }

    if ((uint8_t)buffer[IDX_FROM_TYPE_BYTE] != kFromTypeInside &&
        (uint8_t)buffer[IDX_FROM_TYPE_BYTE] != kFromTypeUser) {
        info.frameLen = -1;
        return info;
    }

    int bodyLen = ((uint16_t)buffer[IDX_BODYLEN_HI] << 8) | (uint8_t)buffer[IDX_BODYLEN_LO];
    int data_id = ((uint16_t)buffer[IDX_DATAID_HI] << 8) | (uint8_t)buffer[IDX_DATAID_LO];

    info.frameLen = bodyLen;
    info.frameId = static_cast<uint16_t>(data_id);
    info.packetLen = len;
    info.packetId = static_cast<uint8_t>(buffer[IDX_FRAME_PACKETID]);
    return info;
}

bool GamepadInterface::ParseHeader(const char* buffer, int len, int& data_id, char* body, FromType& fromType) {
    if (len < kHeaderSize) return false;

    if ((uint8_t)buffer[IDX_MAGIC0] != kMagicByte0 ||
        (uint8_t)buffer[IDX_MAGIC1] != kMagicByte2 ||
        (uint8_t)buffer[IDX_MAGIC2] != kMagicByte3) {
        return false;
    }

    if ((uint8_t)buffer[IDX_FROM_TYPE_BYTE] == kFromTypeInside) {
        fromType = FromType::inside;
    } else if ((uint8_t)buffer[IDX_FROM_TYPE_BYTE] == kFromTypeUser) {
        fromType = FromType::user;
    } else {
        return false;
    }

    int bodyLen = ((uint16_t)buffer[IDX_BODYLEN_HI] << 8) | (uint8_t)buffer[IDX_BODYLEN_LO];
    data_id = ((uint16_t)buffer[IDX_DATAID_HI] << 8) | (uint8_t)buffer[IDX_DATAID_LO];

    if (bodyLen != len - kHeaderSize) {
        return false;
    }

    std::memcpy(body, buffer + kHeaderSize, bodyLen);
    body[bodyLen] = '\0';

    return true;
}

void GamepadInterface::PackingHeaderWithData(const std::string& in, std::string& out, int data_id,
                                             NetInfo perNetInfo, size_t totalSize, uint8_t packetId) {
    (void)packetId;
    out.resize(kHeaderSize);

    out[IDX_MAGIC0] = kMagicByte0;
    out[IDX_MAGIC1] = kMagicByte2;
    out[IDX_MAGIC2] = kMagicByte3;

    if (perNetInfo.fromType == FromType::inside) {
        out[IDX_FROM_TYPE_BYTE] = kFromTypeInside;
    } else {
        out[IDX_FROM_TYPE_BYTE] = kFromTypeUser;
    }

    size_t size = (totalSize > 0) ? totalSize : in.size();
    out[IDX_BODYLEN_LO] = (uint8_t)(size & 0xFF);
    out[IDX_BODYLEN_HI] = (uint8_t)((size >> 8) & 0xFF);

    out[IDX_DATAID_LO] = (uint8_t)(data_id & 0xFF);
    out[IDX_DATAID_HI] = (uint8_t)((data_id >> 8) & 0xFF);

    out[IDX_DATATYPE] = 0x01;

    for (int i = IDX_FRAME_PACKETID; i < kHeaderSize; i++) {
        out[i] = 0x00;
    }

    out += in;
}

void GamepadInterface::SplitRes(const std::string& in, std::vector<std::string>& out, size_t max_packet_size) {
    out.clear();
    if (in.size() <= max_packet_size) {
        out.push_back(in);
        return;
    }
    size_t offset = 0;
    while (offset < in.size()) {
        size_t chunkLen = std::min(max_packet_size, in.size() - offset);
        out.push_back(in.substr(offset, chunkLen));
        offset += chunkLen;
    }
}
