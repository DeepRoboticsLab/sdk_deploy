#include "gamepad_interface.hpp"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include "custom_types.h"
#include "heartbeat.hpp"
#include "mini_json.hpp"

class GamepadInterface::Impl {
public:
    explicit Impl(UserCommand* usr_cmd) : usr_cmd_(usr_cmd) {
        mHeartbeat_ = std::make_unique<Heartbeat>();
    }

    void SetMotionStateFeedback(MotionStateFeedback* msfb) { msfb_ = msfb; }

    bool ParseData(const DataInfo& dataInfo, std::string& response) {
        int type = 0, command = 0;
        bool ret = false;

        mHeartbeat_->isConntected_ = true;
        mHeartbeat_->lastHeartbeatTime_ = std::chrono::steady_clock::now();

        mini_json::Value document;
        mini_json::Value items;

        ret = ParseJson(dataInfo.buffer, dataInfo.len, document, type, command, items);
        if (!ret) {
            response = "JSON format parsing failed";
            return false;
        }

        CmdInfo cmd_info;
        cmd_info.ip = dataInfo.ip;
        cmd_info.port = dataInfo.port;
        cmd_info.fromType = dataInfo.fromType;
        cmd_info.type = type;
        cmd_info.command = command;

        if (type == kCA9BasicType && command == kCmdHeartbeat) {
            Handle_Heartbeat(items, response, cmd_info);
        } else if (type == kCA9MotionType && command == kCmdSteer) {
            Handle_Steer(items, response, cmd_info);
        } else if (type == kCA9SDKType && command == kCmdSteer) {
            Handle_Key(items, response, cmd_info);
        } else {
            response = buildResponse(cmd_info, 1, "Unknown command");
        }
        return true;
    }

private:
    // 实际手柄设备使用 M系列 ProductID(0x0010) 作为 Type 高位
    static constexpr int kCA9BasicType = (CA9TypeHigh << 16) | BasicTypeLow;   // 1048676
    static constexpr int kCA9MotionType = (CA9TypeHigh << 16) | MotionTypeLow; // 1048577
    static constexpr int kCA9SDKType = (CA9TypeHigh << 16) | SDKTypeLow;       // 1048581

    MotionStateFeedback* msfb_ = nullptr;
    UserCommand* usr_cmd_;
    std::unique_ptr<Heartbeat> mHeartbeat_;

    bool ParseJson(const char* buf, int len, mini_json::Value& document, int& type, int& command,
                   mini_json::Value& items) {
        if (!buf || len == 0) return false;

        try {
            document = mini_json::Value::parse(buf, buf + len);

            if (!document.is_object() || !document.contains("PatrolDevice"))
                throw std::runtime_error("No PatrolDevice");

            const mini_json::Value& root = document["PatrolDevice"];
            if (!root.is_object()) throw std::runtime_error("PatrolDevice not object");

            if (!root.contains("Items")) throw std::runtime_error("No Items");

            items = root["Items"];

            if (!root.contains("Type") || !root.contains("Command"))
                throw std::runtime_error("No Type/Command");

            if (!root["Type"].is_integer() || !root["Command"].is_integer())
                throw std::runtime_error("Type/Command not Int");

            type = root["Type"].as_int();
            command = root["Command"].as_int();

        } catch (const mini_json::ParseError& e) {
            std::fprintf(stderr, "JSON Parse Error: %s\n", e.what());
            std::fflush(stderr);
            return false;
        } catch (const std::exception& e) {
            std::fprintf(stderr, "JSON Logic Error: %s\n", e.what());
            std::fflush(stderr);
            return false;
        }
        return true;
    }

    void JSONRootToBroker(const int& type, const int& command, mini_json::Value& root,
                          bool isNew = false) {
        if (isNew) {
            root = mini_json::Value::Object{};
            root["PatrolDevice"] = mini_json::Value::Object{};
            root["PatrolDevice"]["Items"] = mini_json::Value::Object{};
        }
        root["PatrolDevice"]["Type"] = type;
        root["PatrolDevice"]["Command"] = command;
        root["PatrolDevice"]["Time"] = getCurrentDateTime();
    }

    std::string buildResponse(const CmdInfo& cmd_info, const int& errorCode,
                              std::string errorMsg = "") {
        mini_json::Value document;
        JSONRootToBroker(cmd_info.type, cmd_info.command, document, true);

        document["PatrolDevice"]["Items"]["ErrorCode"] = errorCode;
        if (!errorMsg.empty()) {
            document["PatrolDevice"]["Items"]["ErrorMessage"] = errorMsg;
        }
        return document.dump();
    }

    void Handle_Heartbeat(mini_json::Value& items, std::string& res, const CmdInfo& cmd_info) {
        NetInfo netInfo;
        netInfo.ip = cmd_info.ip;
        netInfo.port = cmd_info.port;
        netInfo.fromType = cmd_info.fromType;
        mHeartbeat_->wakeUp(netInfo);
        res = buildResponse(cmd_info, 0);
    }

    void Handle_SteerOrKey(mini_json::Value& items, std::string& res, const CmdInfo& cmd_info) {
        if (items.contains("KeyList")) {
            Handle_Key(items, res, cmd_info);
        } else {
            Handle_Steer(items, res, cmd_info);
        }
    }

    void Handle_Steer(mini_json::Value& items, std::string& res, const CmdInfo& cmd_info) {
        if (!items.contains("X") || !items.contains("Y")) {
            res = buildResponse(cmd_info, 2, "Missing fields");
            return;
        }

        try {
            if (items["X"].is_number()) usr_cmd_->forward_vel_scale = items["X"].as_float();
            if (items["Y"].is_number()) usr_cmd_->side_vel_scale = items["Y"].as_float();
            if (items.contains("Yaw") && items["Yaw"].is_number())
                usr_cmd_->turnning_vel_scale = items["Yaw"].as_float();
        } catch (const std::exception& e) {
            res = buildResponse(cmd_info, 3, "Data type error");
            return;
        }

        std::printf("[CMD] Steer from %s X=%g Y=%g Yaw=%g\n", cmd_info.ip.c_str(),
                    usr_cmd_->forward_vel_scale, usr_cmd_->side_vel_scale, usr_cmd_->turnning_vel_scale);
        std::fflush(stdout);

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
            std::puts("IP Conflict");
            std::fflush(stdout);
            res = buildResponse(cmd_info, 4, "IP Conflict");
            return;
        }
    }

    void Handle_Key(mini_json::Value& items, std::string& res, const CmdInfo& cmd_info) {
        if (items.contains("KeyList") && items["KeyList"].is_array()) {
            std::printf("[CMD] Key from %s keys=[", cmd_info.ip.c_str());
            for (size_t i = 0; i < items["KeyList"].size(); i++) {
                if (i > 0) std::putchar(',');
                const auto& key = items["KeyList"][i].as_string();
                std::fwrite(key.data(), 1, key.size(), stdout);
            }
            std::puts("]");
            std::fflush(stdout);

            const auto& keys = items["KeyList"];
            for (std::size_t i = 0; i < keys.size(); ++i) {
                const auto& key = keys[i];
                if (key.is_string()) {
                    std::string keyStr = key.as_string();
                    KeyCode code = KeyCode::UNKNOWN;
                    if (keyStr == "G12_KEY_C") {
                        code = KeyCode::L1;
                    } else if (keyStr == "G12_KEY_A") {
                        code = KeyCode::L2;
                    } else if (keyStr == "G12_KEY_B") {
                        code = KeyCode::R1;
                    } else if (keyStr == "G12_KEY_D") {
                        code = KeyCode::R2;
                    }
                    if (code != KeyCode::UNKNOWN) {
                        switch (code) {
                            case KeyCode::L1:
                                if (msfb_ && (msfb_->GetCurrentState() == RobotMotionState::WaitingForStand
                                    || msfb_->GetCurrentState() == RobotMotionState::LieDown)) {
                                    usr_cmd_->target_mode = uint8_t(RobotMotionState::StandingUp);
                                    std::puts("[MODE] Standing Up");
                                }
                                break;
                            case KeyCode::L2:
                                if (msfb_ && msfb_->GetCurrentState() == RobotMotionState::StandingUp) {
                                    usr_cmd_->target_mode = uint8_t(RobotMotionState::RLControlMode);
                                    std::puts("[MODE] RL Control");
                                }
                                break;
                            case KeyCode::R1:
                                if (msfb_ && (msfb_->GetCurrentState() == RobotMotionState::StandingUp
                                    || msfb_->GetCurrentState() == RobotMotionState::RLControlMode)) {
                                    usr_cmd_->target_mode = uint8_t(RobotMotionState::LieDown);
                                    std::puts("[MODE] Lie Down");
                                }
                                break;
                            case KeyCode::R2:
                                usr_cmd_->target_mode = uint8_t(RobotMotionState::JointDamping);
                                std::puts("[MODE] Joint Damping");
                                break;
                            default:
                                break;
                        }
                    }
                }
            }
        }
        res = buildResponse(cmd_info, 0);
    }

    std::string getCurrentDateTime() {
        auto now = std::chrono::system_clock::now();
        const auto seconds = std::chrono::floor<std::chrono::seconds>(now);
        std::time_t currentTime = std::chrono::system_clock::to_time_t(seconds);
        std::tm tm_buf{};
        if (!localtime_r(&currentTime, &tm_buf)) return {};
        char timestamp[24];
        const auto len = std::strftime(timestamp, sizeof(timestamp) - 4, "%Y-%m-%d %H:%M:%S", &tm_buf);
        if (!len) return {};
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - seconds).count();
        std::snprintf(timestamp + len, sizeof(timestamp) - len, ".%03d", static_cast<int>(ms));
        return timestamp;
    }
};

GamepadInterface::GamepadInterface(RobotName robot_name)
    : interface::UserCommandInterface(robot_name), impl_(std::make_unique<Impl>(this->usr_cmd_)) {
    this->msfb_ = nullptr;
}

GamepadInterface::~GamepadInterface() = default;

void GamepadInterface::Start() {
    std::puts("\n╔════════════════════════════════════════════════╗\n"
              "║                GAMEPAD TELEOP                  ║\n"
              "╚════════════════════════════════════════════════╝\n"
              "  Movement:  Left joystick\n"
              "  Rotation:  Right joystick\n"
              "  Mode:      R2 (damping)  L1 (stand)  L2 (control)\n");
}

void GamepadInterface::Stop() {}

UserCommand* GamepadInterface::GetUserCommand() { return usr_cmd_; }

void GamepadInterface::SetMotionStateFeedback(MotionStateFeedback* msfb) {
    interface::UserCommandInterface::SetMotionStateFeedback(msfb);
    impl_->SetMotionStateFeedback(msfb);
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

bool GamepadInterface::ParseHeader(const char* buffer, int len, int& data_id, char* body,
                                   FromType& fromType) {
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

    if (bodyLen != len - kHeaderSize) return false;

    memcpy(body, buffer + kHeaderSize, bodyLen);
    body[bodyLen] = '\0';
    return true;
}

bool GamepadInterface::ParseData(const DataInfo& dataInfo, std::string& response) {
    return impl_->ParseData(dataInfo, response);
}

void GamepadInterface::PackingHeaderWithData(const std::string& in, std::string& out, int data_id,
                                             NetInfo perNetInfo, size_t totalSize,
                                             uint8_t packetId) {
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

void GamepadInterface::SplitRes(const std::string& in, std::vector<std::string>& out,
                                size_t max_packet_size) {
    out.clear();
    if (in.size() <= max_packet_size) {
        out.push_back(in);
        return;
    }
    size_t offset = 0;
    while (offset < in.size()) {
        size_t chunkLen = (max_packet_size < in.size() - offset) ? max_packet_size : (in.size() - offset);
        out.push_back(in.substr(offset, chunkLen));
        offset += chunkLen;
    }
}
