#include "gamepad_interface.hpp"
#include "heartbeat.hpp"
#ifndef JSON_DIAGNOSTICS
#define JSON_DIAGNOSTICS 0
#endif
#ifndef JSON_NO_IO
#define JSON_NO_IO 1
#endif
#ifndef JSON_HAS_FILESYSTEM
#define JSON_HAS_FILESYSTEM 0
#endif
#ifndef JSON_USE_IMPLICIT_CONVERSIONS
#define JSON_USE_IMPLICIT_CONVERSIONS 0
#endif
#ifndef JSON_USE_GLOBAL_UDLS
#define JSON_USE_GLOBAL_UDLS 0
#endif
#include "json.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <ctime>

using json = nlohmann::json;

struct GamepadInterface::Impl {
    GamepadInterface* owner;
    std::unique_ptr<Heartbeat> mHeartbeat;

    explicit Impl(GamepadInterface* o) : owner(o) {
        mHeartbeat = std::make_unique<Heartbeat>();
    }

    static constexpr uint32_t kCA9BasicType  = (CA9TypeHigh << 16) | BasicTypeLow;
    static constexpr uint32_t kCA9MotionType = (CA9TypeHigh << 16) | MotionTypeLow;
    static constexpr uint32_t kCA9SDKType    = (CA9TypeHigh << 16) | SDKTypeLow;

    bool Dispatch(int type, int command, json& items, std::string& res, const CmdInfo& info) {
        const uint32_t utype = static_cast<uint32_t>(type);
        const uint32_t ucmd = static_cast<uint32_t>(command);
        if (utype == kCA9BasicType && ucmd == kCmdHeartbeat) {
            Handle_Heartbeat(items, res, info);
            return true;
        }
        if (utype == kCA9MotionType && ucmd == kCmdSteer) {
            Handle_Steer(items, res, info);
            return true;
        }
        if (utype == kCA9SDKType && ucmd == kCmdSteer) {
            Handle_Key(items, res, info);
            return true;
        }
        return false;
    }

    static std::string getCurrentDateTime() {
        auto now = std::chrono::system_clock::now();
        std::time_t currentTime = std::chrono::system_clock::to_time_t(now);
        std::tm* localTime = std::localtime(&currentTime);
        auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d.%03lld",
                      localTime->tm_year + 1900, localTime->tm_mon + 1, localTime->tm_mday,
                      localTime->tm_hour, localTime->tm_min, localTime->tm_sec,
                      static_cast<long long>(ms.count()));
        return std::string(buf);
    }

    bool ParseJson(const char* buf, int len, json& document, int& type, int& command, json& items) {
        if (!buf || len == 0) return false;
        try {
            document = json::parse(buf, buf + len);
            if (!document.is_object() || !document.contains("PatrolDevice"))
                throw std::runtime_error("No PatrolDevice");

            json& root = document["PatrolDevice"];
            if (!root.is_object()) throw std::runtime_error("PatrolDevice not object");
            if (!root.contains("Items")) throw std::runtime_error("No Items");
            items = root["Items"];

            if (!root.contains("Type") || !root.contains("Command"))
                throw std::runtime_error("No Type/Command");
            if (!root["Type"].is_number_integer() || !root["Command"].is_number_integer())
                throw std::runtime_error("Type/Command not Int");

            type = root["Type"].get<int>();
            command = root["Command"].get<int>();
        } catch (const json::parse_error& e) {
            std::fprintf(stderr, "JSON Parse Error: %s\n", e.what());
            return false;
        } catch (const std::exception& e) {
            std::fprintf(stderr, "JSON Logic Error: %s\n", e.what());
            return false;
        }
        return true;
    }

    void JSONRootToBroker(const int& type, const int& command, json& root, bool isNew = false) {
        if (isNew) {
            root = json::object();
            json pd = json::object();
            pd["Items"] = json::object();
            pd["Type"] = type;
            pd["Command"] = command;
            pd["Time"] = getCurrentDateTime();
            root["PatrolDevice"] = std::move(pd);
        } else {
            root["PatrolDevice"]["Type"] = type;
            root["PatrolDevice"]["Command"] = command;
            root["PatrolDevice"]["Time"] = getCurrentDateTime();
        }
    }

    std::string buildResponse(const CmdInfo& cmd_info, const int& errorCode, const std::string& errorMsg = "") {
        json document;
        JSONRootToBroker(cmd_info.type, cmd_info.command, document, true);
        document["PatrolDevice"]["Items"]["ErrorCode"] = errorCode;
        if (!errorMsg.empty()) {
            document["PatrolDevice"]["Items"]["ErrorMessage"] = errorMsg;
        }
        return document.dump();
    }

    void Handle_Heartbeat(json& /*items*/, std::string& res, const CmdInfo& cmd_info) {
        NetInfo netInfo;
        netInfo.ip = cmd_info.ip;
        netInfo.port = cmd_info.port;
        netInfo.fromType = cmd_info.fromType;
        mHeartbeat->wakeUp(netInfo);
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

        std::printf("[CMD] Steer from %s X=%g Y=%g Yaw=%g\n",
                    cmd_info.ip.c_str(),
                    owner->usr_cmd_->forward_vel_scale,
                    owner->usr_cmd_->side_vel_scale,
                    owner->usr_cmd_->turnning_vel_scale);

        static std::string LastPerIp;
        static int64_t LastPerTime = 0;
        auto now = std::chrono::steady_clock::now();
        auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

        if (LastPerIp.empty() || LastPerIp == cmd_info.ip) {
            LastPerIp = cmd_info.ip;
            LastPerTime = timestamp;
        } else if (timestamp - LastPerTime > 2) {
            LastPerIp = cmd_info.ip;
            LastPerTime = timestamp;
        } else {
            std::puts("IP Conflict");
            res = buildResponse(cmd_info, 4, "IP Conflict");
            return;
        }
    }

    static KeyCode LookupGamepadKey(const std::string& keyStr) {
        if (keyStr == "G12_KEY_C") return KeyCode::L1;
        if (keyStr == "G12_KEY_A") return KeyCode::L2;
        if (keyStr == "G12_KEY_B") return KeyCode::R1;
        if (keyStr == "G12_KEY_D") return KeyCode::R2;
        return KeyCode::UNKNOWN;
    }

    void Handle_Key(json& items, std::string& res, const CmdInfo& cmd_info) {
        if (items.contains("KeyList") && items["KeyList"].is_array()) {
            std::printf("[CMD] Key from %s keys=[", cmd_info.ip.c_str());
            for (size_t i = 0; i < items["KeyList"].size(); i++) {
                if (i > 0) std::putchar(',');
                std::fputs(items["KeyList"][i].get<std::string>().c_str(), stdout);
            }
            std::puts("]");

            for (const auto& key : items["KeyList"]) {
                if (key.is_string()) {
                    switch (LookupGamepadKey(key.get<std::string>())) {
                        case KeyCode::L1:
                            if (owner->msfb_->GetCurrentState() == RobotMotionState::WaitingForStand ||
                                owner->msfb_->GetCurrentState() == RobotMotionState::LieDown) {
                                owner->usr_cmd_->target_mode = uint8_t(RobotMotionState::StandingUp);
                                std::puts("[MODE] Standing Up");
                            }
                            break;
                        case KeyCode::L2:
                            if (owner->msfb_->GetCurrentState() == RobotMotionState::StandingUp) {
                                owner->usr_cmd_->target_mode = uint8_t(RobotMotionState::RLControlMode);
                                std::puts("[MODE] RL Control");
                            }
                            break;
                        case KeyCode::R1:
                            if (owner->msfb_->GetCurrentState() == RobotMotionState::StandingUp ||
                                owner->msfb_->GetCurrentState() == RobotMotionState::RLControlMode) {
                                owner->usr_cmd_->target_mode = uint8_t(RobotMotionState::LieDown);
                                std::puts("[MODE] Lie Down");
                            }
                            break;
                        case KeyCode::R2:
                            owner->usr_cmd_->target_mode = uint8_t(RobotMotionState::JointDamping);
                            std::puts("[MODE] Joint Damping");
                            break;
                        default:
                            break;
                    }
                }
            }
        }
        res = buildResponse(cmd_info, 0);
    }
};

GamepadInterface::GamepadInterface(RobotName robot_name)
    : UserCommandInterface(robot_name), impl_(std::make_unique<Impl>(this)) {}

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

UserCommand* GamepadInterface::GetUserCommand() {
    return usr_cmd_;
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
    if (bodyLen != len - kHeaderSize) return false;
    std::memcpy(body, buffer + kHeaderSize, bodyLen);
    body[bodyLen] = '\0';
    return true;
}

bool GamepadInterface::ParseData(const DataInfo& dataInfo, std::string& response) {
    int type = 0, command = 0;
    impl_->mHeartbeat->isConntected_ = true;
    impl_->mHeartbeat->lastHeartbeatTime_ = std::chrono::steady_clock::now();

    json document;
    json items;
    if (!impl_->ParseJson(dataInfo.buffer, static_cast<int>(dataInfo.len), document, type, command, items)) {
        response = "JSON format parsing failed";
        return false;
    }

    CmdInfo cmd_info;
    cmd_info.ip = dataInfo.ip;
    cmd_info.port = dataInfo.port;
    cmd_info.fromType = dataInfo.fromType;
    cmd_info.type = type;
    cmd_info.command = command;

    if (!impl_->Dispatch(type, command, items, response, cmd_info)) {
        response = impl_->buildResponse(cmd_info, 1, "Unknown command");
    }
    return true;
}

void GamepadInterface::PackingHeaderWithData(const std::string& in, std::string& out, int data_id,
                                             NetInfo perNetInfo, size_t totalSize, uint8_t /*packetId*/) {
    out.resize(kHeaderSize);
    out[IDX_MAGIC0] = static_cast<char>(kMagicByte0);
    out[IDX_MAGIC1] = static_cast<char>(kMagicByte2);
    out[IDX_MAGIC2] = static_cast<char>(kMagicByte3);
    out[IDX_FROM_TYPE_BYTE] = static_cast<char>(
        (perNetInfo.fromType == FromType::inside) ? kFromTypeInside : kFromTypeUser);

    size_t size = (totalSize > 0) ? totalSize : in.size();
    out[IDX_BODYLEN_LO] = static_cast<char>(size & 0xFF);
    out[IDX_BODYLEN_HI] = static_cast<char>((size >> 8) & 0xFF);
    out[IDX_DATAID_LO] = static_cast<char>(data_id & 0xFF);
    out[IDX_DATAID_HI] = static_cast<char>((data_id >> 8) & 0xFF);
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
