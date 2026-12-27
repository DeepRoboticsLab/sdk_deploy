/**
 * @file gamepad_interface_impl.cpp
 * @brief Zero-Eigen out-of-line implementation of GamepadInterface using official nlohmann::json.
 */
#define JSON_NO_IO 1
#define JSON_DIAGNOSTICS 0
#include "gamepad_interface.hpp"
#include <iostream>
#include "heartbeat.hpp"
#include "json.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <iostream>
#include <string>
#include <vector>

using json = nlohmann::json;

namespace {

std::string GetCurrentDateTimeFast() {
    auto now = std::chrono::system_clock::now();
    std::time_t currentTime = std::chrono::system_clock::to_time_t(now);
    std::tm localTime{};
    localtime_r(&currentTime, &localTime);
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000;
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d.%03lld",
                  localTime.tm_year + 1900, localTime.tm_mon + 1, localTime.tm_mday,
                  localTime.tm_hour, localTime.tm_min, localTime.tm_sec,
                  static_cast<long long>(ms));
    return std::string(buf);
}

std::string BuildGamepadJsonResponse(const CmdInfo& cmd_info, int errorCode, const std::string& errorMsg) {
    char buf[256];
    const std::string ts = GetCurrentDateTimeFast();
    if (errorMsg.empty()) {
        std::snprintf(buf, sizeof(buf),
            "{\"PatrolDevice\":{\"Command\":%d,\"Items\":{\"ErrorCode\":%d},\"Time\":\"%s\",\"Type\":%d}}",
            cmd_info.command, errorCode, ts.c_str(), cmd_info.type);
    } else {
        std::snprintf(buf, sizeof(buf),
            "{\"PatrolDevice\":{\"Command\":%d,\"Items\":{\"ErrorCode\":%d,\"ErrorMessage\":\"%s\"},\"Time\":\"%s\",\"Type\":%d}}",
            cmd_info.command, errorCode, errorMsg.c_str(), ts.c_str(), cmd_info.type);
    }
    return std::string(buf);
}

const json* ParseJsonPacket(const char* buf, int len, json& document, int& type, int& command) {
    if (!buf || len == 0) return nullptr;
    try {
        document = json::parse(buf, buf + len);

        if (!document.is_object()) throw std::runtime_error("No PatrolDevice");
        auto it_pd = document.find("PatrolDevice");
        if (it_pd == document.end() || !it_pd->is_object())
            throw std::runtime_error("PatrolDevice not object");

        const json& root = *it_pd;
        auto it_items = root.find("Items");
        if (it_items == root.end()) throw std::runtime_error("No Items");

        auto it_type = root.find("Type");
        auto it_cmd = root.find("Command");
        if (it_type == root.end() || it_cmd == root.end())
            throw std::runtime_error("No Type/Command");
        if (!it_type->is_number_integer() || !it_cmd->is_number_integer())
            throw std::runtime_error("Type/Command not Int");

        type = static_cast<int>(it_type->get<double>());
        command = static_cast<int>(it_cmd->get<double>());
        return &(*it_items);
    } catch (const json::parse_error& e) {
        std::cerr << "JSON Parse Error: " << e.what() << std::endl;
        return nullptr;
    } catch (const std::exception& e) {
        std::cerr << "JSON Logic Error: " << e.what() << std::endl;
        return nullptr;
    }
}

void HandleHeartbeat(GamepadInterface* owner, Heartbeat* hb, std::string& res, const CmdInfo& cmd_info) {
    (void)owner;
    NetInfo netInfo;
    netInfo.ip = cmd_info.ip;
    netInfo.port = cmd_info.port;
    netInfo.fromType = cmd_info.fromType;
    hb->wakeUp(netInfo);
    res = BuildGamepadJsonResponse(cmd_info, 0, "");
}

void HandleSteer(GamepadInterface* owner, const json& items, std::string& res, const CmdInfo& cmd_info) {
    auto it_x = items.find("X");
    auto it_y = items.find("Y");
    if (it_x == items.end() || it_y == items.end()) {
        res = BuildGamepadJsonResponse(cmd_info, 2, "Missing fields");
        return;
    }
    try {
        if (it_x->is_number()) owner->usr_cmd_->forward_vel_scale = static_cast<float>(it_x->get<double>());
        if (it_y->is_number()) owner->usr_cmd_->side_vel_scale = static_cast<float>(it_y->get<double>());
        auto it_yaw = items.find("Yaw");
        if (it_yaw != items.end() && it_yaw->is_number())
            owner->usr_cmd_->turnning_vel_scale = static_cast<float>(it_yaw->get<double>());
    } catch (const std::exception&) {
        res = BuildGamepadJsonResponse(cmd_info, 3, "Data type error");
        return;
    }

    std::cout << "[CMD] Steer from " << cmd_info.ip
              << " X=" << owner->usr_cmd_->forward_vel_scale
              << " Y=" << owner->usr_cmd_->side_vel_scale
              << " Yaw=" << owner->usr_cmd_->turnning_vel_scale << std::endl;

    static std::string LastPerIp = "";
    static int64_t LastPerTime = 0;
    auto now = std::chrono::steady_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    if (LastPerIp == "" || LastPerIp == cmd_info.ip) {
        LastPerIp = cmd_info.ip;
        LastPerTime = timestamp;
    } else if (timestamp - LastPerTime > 2) {
        LastPerIp = cmd_info.ip;
        LastPerTime = timestamp;
    } else {
        std::cout << "IP Conflict" << std::endl;
        res = BuildGamepadJsonResponse(cmd_info, 4, "IP Conflict");
        return;
    }
}

void HandleKey(GamepadInterface* owner, const json& items, std::string& res, const CmdInfo& cmd_info) {
    auto it_kl = items.find("KeyList");
    if (it_kl != items.end() && it_kl->is_array()) {
        const json& key_list = *it_kl;
        std::cout << "[CMD] Key from " << cmd_info.ip << " keys=[";
        for (size_t i = 0; i < key_list.size(); i++) {
            if (i > 0) std::cout << ",";
            std::cout << key_list[i].get_ref<const std::string&>();
        }
        std::cout << "]" << std::endl;

        for (const auto& key : key_list) {
            if (!key.is_string()) continue;
            const std::string& keyStr = key.get_ref<const std::string&>();
            uint8_t cur_state = interface::GetMotionFeedbackCurrentState(owner->msfb_);
            if (keyStr == "G12_KEY_C") {
                if (cur_state == uint8_t(RobotMotionState::WaitingForStand)
                    || cur_state == uint8_t(RobotMotionState::LieDown)) {
                    owner->usr_cmd_->target_mode = uint8_t(RobotMotionState::StandingUp);
                    std::cout << "[MODE] Standing Up\n";
                }
            } else if (keyStr == "G12_KEY_A") {
                if (cur_state == uint8_t(RobotMotionState::StandingUp)) {
                    owner->usr_cmd_->target_mode = uint8_t(RobotMotionState::RLControlMode);
                    std::cout << "[MODE] RL Control\n";
                }
            } else if (keyStr == "G12_KEY_B") {
                if (cur_state == uint8_t(RobotMotionState::StandingUp)
                    || cur_state == uint8_t(RobotMotionState::RLControlMode)) {
                    owner->usr_cmd_->target_mode = uint8_t(RobotMotionState::LieDown);
                    std::cout << "[MODE] Lie Down\n";
                }
            } else if (keyStr == "G12_KEY_D") {
                owner->usr_cmd_->target_mode = uint8_t(RobotMotionState::JointDamping);
                std::cout << "[MODE] Joint Damping\n";
            }
        }
    }
    res = BuildGamepadJsonResponse(cmd_info, 0, "");
}

}  // namespace

struct GamepadInterface::JsonImpl {};

GamepadInterface::GamepadInterface(RobotName robot_name)
    : UserCommandInterface(robot_name),
      mHeartbeat_(std::make_unique<Heartbeat>()),
      impl_(nullptr) {}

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

bool GamepadInterface::ParseData(const DataInfo& dataInfo, std::string& response) {
    int type = 0, command = 0;
    mHeartbeat_->isConntected_ = true;
    mHeartbeat_->lastHeartbeatTime_ = std::chrono::steady_clock::now();

    json document;
    const json* items_ptr = ParseJsonPacket(dataInfo.buffer, dataInfo.len, document, type, command);
    if (!items_ptr) {
        response = "JSON format parsing failed";
        return false;
    }

    CmdInfo cmd_info;
    cmd_info.ip = dataInfo.ip;
    cmd_info.port = dataInfo.port;
    cmd_info.fromType = dataInfo.fromType;
    cmd_info.type = type;
    cmd_info.command = command;

    constexpr int kCA9BasicType  = static_cast<int>((CA9TypeHigh << 16) | BasicTypeLow);
    constexpr int kCA9MotionType = static_cast<int>((CA9TypeHigh << 16) | MotionTypeLow);
    constexpr int kCA9SDKType    = static_cast<int>((CA9TypeHigh << 16) | SDKTypeLow);

    if (type == kCA9BasicType && command == static_cast<int>(kCmdHeartbeat)) {
        HandleHeartbeat(this, mHeartbeat_.get(), response, cmd_info);
    } else if (type == kCA9MotionType && command == static_cast<int>(kCmdSteer)) {
        HandleSteer(this, *items_ptr, response, cmd_info);
    } else if (type == kCA9SDKType && command == static_cast<int>(kCmdSteer)) {
        HandleKey(this, *items_ptr, response, cmd_info);
    } else {
        response = BuildGamepadJsonResponse(cmd_info, 1, "Unknown command");
    }
    return true;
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
                                             NetInfo perNetInfo, size_t totalSize, uint8_t /*packetId*/) {
    out.resize(kHeaderSize);
    out[IDX_MAGIC0] = kMagicByte0;
    out[IDX_MAGIC1] = kMagicByte2;
    out[IDX_MAGIC2] = kMagicByte3;
    out[IDX_FROM_TYPE_BYTE] = (perNetInfo.fromType == FromType::inside) ? kFromTypeInside : kFromTypeUser;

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
