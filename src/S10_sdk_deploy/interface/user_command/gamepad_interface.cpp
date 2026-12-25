#define JSON_NO_IO 1
#define JSON_USE_IMPLICIT_CONVERSIONS 0

#include "gamepad_interface.hpp"
#include "json.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <iostream>

using json = nlohmann::json;

struct GamepadInterface::Impl {
    GamepadInterface* owner;

    explicit Impl(GamepadInterface* self) : owner(self) {}

    static std::string getCurrentDateTime() {
        auto now = std::chrono::system_clock::now();
        std::time_t currentTime = std::chrono::system_clock::to_time_t(now);
        std::tm localTime{};
        localtime_r(&currentTime, &localTime);
        auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d.%03lld",
                      localTime.tm_year + 1900, localTime.tm_mon + 1, localTime.tm_mday,
                      localTime.tm_hour, localTime.tm_min, localTime.tm_sec,
                      static_cast<long long>(ms.count()));
        return std::string(buf);
    }

    static void JSONRootToBroker(int type, int command, json& root, bool isNew = false) {
        if (isNew) {
            root = json::object();
            auto& pd = root["PatrolDevice"];
            pd = json::object();
            pd["Items"] = json::object();
            pd["Type"] = type;
            pd["Command"] = command;
            pd["Time"] = getCurrentDateTime();
        } else {
            auto& pd = root["PatrolDevice"];
            pd["Type"] = type;
            pd["Command"] = command;
            pd["Time"] = getCurrentDateTime();
        }
    }

    static std::string buildResponse(const CmdInfo& cmd_info, int errorCode, const char* errorMsg = "") {
        json document;
        JSONRootToBroker(cmd_info.type, cmd_info.command, document, true);
        document["PatrolDevice"]["Items"]["ErrorCode"] = errorCode;
        if (errorMsg && errorMsg[0] != '\0') {
            document["PatrolDevice"]["Items"]["ErrorMessage"] = errorMsg;
        }
        return document.dump();
    }

    static bool ParseJson(const char* buf, int len, json& document, int& type, int& command, json& items) {
        if (!buf || len == 0) return false;
        try {
            document = json::parse(buf, buf + len);
            if (!document.is_object() || !document.contains("PatrolDevice"))
                throw std::runtime_error("No PatrolDevice");
            json& root = document["PatrolDevice"];
            if (!root.is_object()) throw std::runtime_error("PatrolDevice not object");
            if (!root.contains("Items")) throw std::runtime_error("No Items");
            items = root["Items"];
            if (!root.contains("Type") || !root.contains("Command")) throw std::runtime_error("No Type/Command");
            if (!root["Type"].is_number_integer() || !root["Command"].is_number_integer())
                throw std::runtime_error("Type/Command not Int");
            type = root["Type"].get<int>();
            command = root["Command"].get<int>();
        } catch (const json::parse_error& e) {
            std::cerr << "JSON Parse Error: " << e.what() << std::endl;
            return false;
        } catch (const std::exception& e) {
            std::cerr << "JSON Logic Error: " << e.what() << std::endl;
            return false;
        }
        return true;
    }

    void Handle_Heartbeat(json&, std::string& res, const CmdInfo& cmd_info) {
        NetInfo netInfo{cmd_info.ip, cmd_info.port, cmd_info.fromType};
        owner->mHeartbeat_->wakeUp(netInfo);
        res = buildResponse(cmd_info, 0);
    }

    void Handle_Steer(json& items, std::string& res, const CmdInfo& cmd_info) {
        if (!items.contains("X") || !items.contains("Y")) {
            res = buildResponse(cmd_info, 2, "Missing fields");
            return;
        }
        try {
            if (items["X"].is_number()) owner->usr_cmd_->forward_vel_scale = items["X"].get<float>();
            if (items["Y"].is_number()) owner->usr_cmd_->side_vel_scale = items["Y"].get<float>();
            if (items.contains("Yaw") && items["Yaw"].is_number())
                owner->usr_cmd_->turnning_vel_scale = items["Yaw"].get<float>();
        } catch (const std::exception&) {
            res = buildResponse(cmd_info, 3, "Data type error");
            return;
        }
        std::cout << "[CMD] Steer from " << cmd_info.ip
                  << " X=" << owner->usr_cmd_->forward_vel_scale
                  << " Y=" << owner->usr_cmd_->side_vel_scale
                  << " Yaw=" << owner->usr_cmd_->turnning_vel_scale << std::endl;

        static std::string LastPerIp;
        static int64_t LastPerTime = 0;
        auto now = std::chrono::steady_clock::now();
        auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();
        if (LastPerIp.empty() || LastPerIp == cmd_info.ip || (timestamp - LastPerTime > 2)) {
            LastPerIp = cmd_info.ip;
            LastPerTime = timestamp;
        } else {
            std::cout << "IP Conflict" << std::endl;
            res = buildResponse(cmd_info, 4, "IP Conflict");
            return;
        }
    }

    void Handle_Key(json& items, std::string& res, const CmdInfo& cmd_info) {
        if (items.contains("KeyList") && items["KeyList"].is_array()) {
            std::cout << "[CMD] Key from " << cmd_info.ip << " keys=[";
            for (size_t i = 0; i < items["KeyList"].size(); i++) {
                if (i > 0) std::cout << ",";
                std::cout << items["KeyList"][i].get<std::string>();
            }
            std::cout << "]" << std::endl;
            for (const auto& key : items["KeyList"]) {
                if (!key.is_string()) continue;
                const std::string keyStr = key.get<std::string>();
                if (keyStr == "G12_KEY_C") {
                    if (owner->msfb_->GetCurrentState() == RobotMotionState::WaitingForStand
                        || owner->msfb_->GetCurrentState() == RobotMotionState::LieDown) {
                        owner->usr_cmd_->target_mode = uint8_t(RobotMotionState::StandingUp);
                        std::cout << "[MODE] Standing Up\n";
                    }
                } else if (keyStr == "G12_KEY_A") {
                    if (owner->msfb_->GetCurrentState() == RobotMotionState::StandingUp) {
                        owner->usr_cmd_->target_mode = uint8_t(RobotMotionState::RLControlMode);
                        std::cout << "[MODE] RL Control\n";
                    }
                } else if (keyStr == "G12_KEY_B") {
                    if (owner->msfb_->GetCurrentState() == RobotMotionState::StandingUp
                        || owner->msfb_->GetCurrentState() == RobotMotionState::RLControlMode) {
                        owner->usr_cmd_->target_mode = uint8_t(RobotMotionState::LieDown);
                        std::cout << "[MODE] Lie Down\n";
                    }
                } else if (keyStr == "G12_KEY_D") {
                    owner->usr_cmd_->target_mode = uint8_t(RobotMotionState::JointDamping);
                    std::cout << "[MODE] Joint Damping\n";
                }
            }
        }
        res = buildResponse(cmd_info, 0);
    }

    void Dispatch(int type, int command, json& items, std::string& response, const CmdInfo& cmd_info) {
        constexpr int kCA9BasicType  = static_cast<int>((CA9TypeHigh << 16) | BasicTypeLow);
        constexpr int kCA9MotionType = static_cast<int>((CA9TypeHigh << 16) | MotionTypeLow);
        constexpr int kCA9SDKType    = static_cast<int>((CA9TypeHigh << 16) | SDKTypeLow);
        if (type == kCA9BasicType && command == static_cast<int>(kCmdHeartbeat)) {
            Handle_Heartbeat(items, response, cmd_info);
        } else if (type == kCA9MotionType && command == static_cast<int>(kCmdSteer)) {
            Handle_Steer(items, response, cmd_info);
        } else if (type == kCA9SDKType && command == static_cast<int>(kCmdSteer)) {
            Handle_Key(items, response, cmd_info);
        } else {
            response = buildResponse(cmd_info, 1, "Unknown command");
        }
    }
};

GamepadInterface::GamepadInterface(RobotName robot_name)
    : UserCommandInterface(robot_name),
      mHeartbeat_(std::make_unique<Heartbeat>()),
      impl_(std::make_unique<Impl>(this)) {}
GamepadInterface::~GamepadInterface() = default;
void GamepadInterface::Start() {
    std::cout << "\n╔════════════════════════════════════════════════╗\n"
              << "║                GAMEPAD TELEOP                  ║\n"
              << "╚════════════════════════════════════════════════╝\n"
              << "  Movement:  Left joystick\n"
              << "  Rotation:  Right joystick\n"
              << "  Mode:      R2 (damping)  L1 (stand)  L2 (control)\n\n";
}
void GamepadInterface::Stop() {}
UserCommand* GamepadInterface::GetUserCommand() { return usr_cmd_; }

int GamepadInterface::ParseHeader(const char* buffer, int len) {
    if (len < kHeaderSize) return -1;
    if ((uint8_t)buffer[IDX_MAGIC0] != kMagicByte0 || (uint8_t)buffer[IDX_MAGIC1] != kMagicByte2 ||
        (uint8_t)buffer[IDX_MAGIC2] != kMagicByte3) return -1;
    if ((uint8_t)buffer[IDX_FROM_TYPE_BYTE] != kFromTypeInside &&
        (uint8_t)buffer[IDX_FROM_TYPE_BYTE] != kFromTypeUser) return -1;
    return (((uint16_t)buffer[IDX_BODYLEN_HI] << 8) | (uint8_t)buffer[IDX_BODYLEN_LO]) + kHeaderSize;
}

frameInfo_t GamepadInterface::ParseHeaderInfo(const char* buffer, int len) {
    frameInfo_t info;
    if (len < kHeaderSize || (uint8_t)buffer[IDX_MAGIC0] != kMagicByte0 ||
        (uint8_t)buffer[IDX_MAGIC1] != kMagicByte2 || (uint8_t)buffer[IDX_MAGIC2] != kMagicByte3 ||
        ((uint8_t)buffer[IDX_FROM_TYPE_BYTE] != kFromTypeInside &&
         (uint8_t)buffer[IDX_FROM_TYPE_BYTE] != kFromTypeUser)) {
        info.frameLen = -1; return info;
    }
    info.frameLen = ((uint16_t)buffer[IDX_BODYLEN_HI] << 8) | (uint8_t)buffer[IDX_BODYLEN_LO];
    info.frameId = static_cast<uint16_t>(((uint16_t)buffer[IDX_DATAID_HI] << 8) | (uint8_t)buffer[IDX_DATAID_LO]);
    info.packetLen = len;
    info.packetId = static_cast<uint8_t>(buffer[IDX_FRAME_PACKETID]);
    return info;
}

bool GamepadInterface::ParseHeader(const char* buffer, int len, int& data_id, char* body, FromType& fromType) {
    if (len < kHeaderSize || (uint8_t)buffer[IDX_MAGIC0] != kMagicByte0 ||
        (uint8_t)buffer[IDX_MAGIC1] != kMagicByte2 || (uint8_t)buffer[IDX_MAGIC2] != kMagicByte3) return false;
    if ((uint8_t)buffer[IDX_FROM_TYPE_BYTE] == kFromTypeInside) fromType = FromType::inside;
    else if ((uint8_t)buffer[IDX_FROM_TYPE_BYTE] == kFromTypeUser) fromType = FromType::user;
    else return false;
    int bodyLen = ((uint16_t)buffer[IDX_BODYLEN_HI] << 8) | (uint8_t)buffer[IDX_BODYLEN_LO];
    data_id = ((uint16_t)buffer[IDX_DATAID_HI] << 8) | (uint8_t)buffer[IDX_DATAID_LO];
    if (bodyLen != len - kHeaderSize) return false;
    std::memcpy(body, buffer + kHeaderSize, bodyLen);
    body[bodyLen] = '\0';
    return true;
}

bool GamepadInterface::ParseData(const DataInfo& dataInfo, std::string& response) {
    int type = 0, command = 0;
    mHeartbeat_->isConntected_ = true;
    mHeartbeat_->lastHeartbeatTime_ = std::chrono::steady_clock::now();
    json document, items;
    if (!Impl::ParseJson(dataInfo.buffer, dataInfo.len, document, type, command, items)) {
        response = "JSON format parsing failed"; return false;
    }
    CmdInfo cmd_info;
    cmd_info.ip = dataInfo.ip; cmd_info.port = dataInfo.port; cmd_info.fromType = dataInfo.fromType;
    cmd_info.type = type; cmd_info.command = command;
    impl_->Dispatch(type, command, items, response, cmd_info);
    return true;
}

void GamepadInterface::PackingHeaderWithData(const std::string& in, std::string& out, int data_id,
                                             NetInfo perNetInfo, size_t totalSize, uint8_t packetId) {
    (void)packetId;
    out.resize(kHeaderSize);
    out[IDX_MAGIC0] = kMagicByte0; out[IDX_MAGIC1] = kMagicByte2; out[IDX_MAGIC2] = kMagicByte3;
    out[IDX_FROM_TYPE_BYTE] = (perNetInfo.fromType == FromType::inside) ? kFromTypeInside : kFromTypeUser;
    size_t size = (totalSize > 0) ? totalSize : in.size();
    out[IDX_BODYLEN_LO] = (uint8_t)(size & 0xFF); out[IDX_BODYLEN_HI] = (uint8_t)((size >> 8) & 0xFF);
    out[IDX_DATAID_LO] = (uint8_t)(data_id & 0xFF); out[IDX_DATAID_HI] = (uint8_t)((data_id >> 8) & 0xFF);
    out[IDX_DATATYPE] = 0x01;
    for (int i = IDX_FRAME_PACKETID; i < kHeaderSize; i++) out[i] = 0x00;
    out += in;
}

void GamepadInterface::SplitRes(const std::string& in, std::vector<std::string>& out, size_t max_packet_size) {
    out.clear();
    if (in.size() <= max_packet_size) { out.push_back(in); return; }
    size_t offset = 0;
    while (offset < in.size()) {
        size_t chunkLen = std::min(max_packet_size, in.size() - offset);
        out.push_back(in.substr(offset, chunkLen));
        offset += chunkLen;
    }
}
