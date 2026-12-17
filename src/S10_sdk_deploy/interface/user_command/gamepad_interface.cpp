/**
 * @file gamepad_interface.cpp
 * @brief GamepadInterface implementation isolating nlohmann/json.hpp into its own TU.
 */

#include "gamepad_interface.hpp"

#include <arpa/inet.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cstdlib>
#include <ctime>
#include <cstring>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

#include "heartbeat.hpp"

namespace {

// Lightweight zero-dependency JSON parser replacing 25,000-line nlohmann/json.hpp
// to slash ARM compile time and Peak RSS while preserving 100% protocol compatibility.
struct MiniJson {
    enum class Kind { Null, Bool, Int, Double, String, Array, Object };

    Kind kind = Kind::Null;
    bool bval = false;
    int64_t ival = 0;
    double dval = 0.0;
    std::string sval;
    std::vector<MiniJson> aval;
    std::map<std::string, MiniJson> oval;

    bool is_object() const { return kind == Kind::Object; }
    bool is_array() const { return kind == Kind::Array; }
    bool is_string() const { return kind == Kind::String; }
    bool is_number() const { return kind == Kind::Int || kind == Kind::Double; }
    bool is_number_integer() const { return kind == Kind::Int; }

    bool contains(const std::string& k) const {
        return kind == Kind::Object && oval.find(k) != oval.end();
    }

    MiniJson& operator[](const std::string& k) {
        if (kind != Kind::Object) {
            kind = Kind::Object;
            oval.clear();
        }
        return oval[k];
    }

    const MiniJson& operator[](size_t idx) const { return aval.at(idx); }
    size_t size() const { return kind == Kind::Array ? aval.size() : oval.size(); }

    std::vector<MiniJson>::const_iterator begin() const { return aval.begin(); }
    std::vector<MiniJson>::const_iterator end() const { return aval.end(); }

    template <typename T>
    T get() const;

    static std::string escape(const std::string& s) {
        std::string out;
        out.reserve(s.size() + 2);
        out.push_back('"');
        for (unsigned char c : s) {
            switch (c) {
                case '"': out += "\\\""; break;
                case '\\': out += "\\\\"; break;
                case '\b': out += "\\b"; break;
                case '\f': out += "\\f"; break;
                case '\n': out += "\\n"; break;
                case '\r': out += "\\r"; break;
                case '\t': out += "\\t"; break;
                default: out.push_back(static_cast<char>(c)); break;
            }
        }
        out.push_back('"');
        return out;
    }

    static MiniJson parse(const char* first, const char* last) {
        struct Parser {
            const char* p;
            const char* end;

            void skipWs() {
                while (p < end && std::isspace(static_cast<unsigned char>(*p))) ++p;
            }

            MiniJson parseVal() {
                skipWs();
                if (p >= end) throw std::runtime_error("Unexpected end of JSON");
                char c = *p;
                if (c == '{') return parseObj();
                if (c == '[') return parseArr();
                if (c == '"') {
                    MiniJson v;
                    v.kind = Kind::String;
                    v.sval = parseStr();
                    return v;
                }
                if (c == 't' && end - p >= 4 && std::memcmp(p, "true", 4) == 0) {
                    p += 4;
                    MiniJson v;
                    v.kind = Kind::Bool;
                    v.bval = true;
                    return v;
                }
                if (c == 'f' && end - p >= 5 && std::memcmp(p, "false", 5) == 0) {
                    p += 5;
                    MiniJson v;
                    v.kind = Kind::Bool;
                    v.bval = false;
                    return v;
                }
                if (c == 'n' && end - p >= 4 && std::memcmp(p, "null", 4) == 0) {
                    p += 4;
                    return MiniJson{};
                }
                if (c == '-' || std::isdigit(static_cast<unsigned char>(c))) {
                    return parseNum();
                }
                throw std::runtime_error("Invalid JSON token");
            }

            std::string parseStr() {
                if (p >= end || *p != '"') throw std::runtime_error("Expected '\"'");
                ++p;
                std::string s;
                while (p < end) {
                    char c = *p++;
                    if (c == '"') return s;
                    if (c == '\\') {
                        if (p >= end) throw std::runtime_error("Invalid escape");
                        char e = *p++;
                        switch (e) {
                            case '"': s.push_back('"'); break;
                            case '\\': s.push_back('\\'); break;
                            case '/': s.push_back('/'); break;
                            case 'b': s.push_back('\b'); break;
                            case 'f': s.push_back('\f'); break;
                            case 'n': s.push_back('\n'); break;
                            case 'r': s.push_back('\r'); break;
                            case 't': s.push_back('\t'); break;
                            default: s.push_back(e); break;
                        }
                    } else {
                        s.push_back(c);
                    }
                }
                throw std::runtime_error("Unterminated string");
            }

            MiniJson parseNum() {
                const char* start = p;
                if (*p == '-') ++p;
                bool isFloat = false;
                while (p < end && std::isdigit(static_cast<unsigned char>(*p))) ++p;
                if (p < end && *p == '.') {
                    isFloat = true;
                    ++p;
                    while (p < end && std::isdigit(static_cast<unsigned char>(*p))) ++p;
                }
                if (p < end && (*p == 'e' || *p == 'E')) {
                    isFloat = true;
                    ++p;
                    if (p < end && (*p == '+' || *p == '-')) ++p;
                    while (p < end && std::isdigit(static_cast<unsigned char>(*p))) ++p;
                }
                std::string tok(start, p);
                MiniJson v;
                if (isFloat) {
                    v.kind = Kind::Double;
                    v.dval = std::stod(tok);
                } else {
                    v.kind = Kind::Int;
                    v.ival = std::stoll(tok);
                    v.dval = static_cast<double>(v.ival);
                }
                return v;
            }

            MiniJson parseArr() {
                ++p;  // '['
                MiniJson v;
                v.kind = Kind::Array;
                skipWs();
                if (p < end && *p == ']') {
                    ++p;
                    return v;
                }
                while (p < end) {
                    v.aval.push_back(parseVal());
                    skipWs();
                    if (p < end && *p == ',') {
                        ++p;
                    } else if (p < end && *p == ']') {
                        ++p;
                        return v;
                    } else {
                        throw std::runtime_error("Expected ',' or ']'");
                    }
                }
                throw std::runtime_error("Unterminated array");
            }

            MiniJson parseObj() {
                ++p;  // '{'
                MiniJson v;
                v.kind = Kind::Object;
                skipWs();
                if (p < end && *p == '}') {
                    ++p;
                    return v;
                }
                while (p < end) {
                    skipWs();
                    std::string k = parseStr();
                    skipWs();
                    if (p >= end || *p != ':') throw std::runtime_error("Expected ':'");
                    ++p;
                    v.oval[std::move(k)] = parseVal();
                    skipWs();
                    if (p < end && *p == ',') {
                        ++p;
                    } else if (p < end && *p == '}') {
                        ++p;
                        return v;
                    } else {
                        throw std::runtime_error("Expected ',' or '}'");
                    }
                }
                throw std::runtime_error("Unterminated object");
            }
        };

        Parser parser{first, last};
        MiniJson root = parser.parseVal();
        parser.skipWs();
        if (parser.p != parser.end) throw std::runtime_error("Trailing characters in JSON");
        return root;
    }
};

template <>
inline int MiniJson::get<int>() const {
    if (kind == Kind::Int) return static_cast<int>(ival);
    if (kind == Kind::Double) return static_cast<int>(dval);
    throw std::runtime_error("Not a number");
}

template <>
inline float MiniJson::get<float>() const {
    if (kind == Kind::Int) return static_cast<float>(ival);
    if (kind == Kind::Double) return static_cast<float>(dval);
    throw std::runtime_error("Not a number");
}

template <>
inline std::string MiniJson::get<std::string>() const {
    if (kind == Kind::String) return sval;
    throw std::runtime_error("Not a string");
}

using json = MiniJson;

}  // namespace

struct GamepadInterface::Impl {
    using HANDLE_FUNC = std::function<void(json& item, std::string& res, const CmdInfo& cmd_info)>;

    GamepadInterface* owner;
    std::unique_ptr<Heartbeat> mHeartbeat_;
    std::unordered_map<int, std::unordered_map<int, HANDLE_FUNC>> mHandleMap_;

    explicit Impl(GamepadInterface* parent) : owner(parent) {
        mHeartbeat_ = std::make_unique<Heartbeat>();

        // 实际手柄设备使用 M系列 ProductID(0x0010) 作为 Type 高位
        constexpr uint32_t kCA9BasicType = (CA9TypeHigh << 16) | BasicTypeLow;    // 1048676
        constexpr uint32_t kCA9MotionType = (CA9TypeHigh << 16) | MotionTypeLow;  // 1048577
        constexpr uint32_t kCA9SDKType = (CA9TypeHigh << 16) | SDKTypeLow;        // 1048581

        // === 心跳 === type=1048676, command=5
        mHandleMap_[kCA9BasicType][kCmdHeartbeat] = std::bind(
            &Impl::Handle_Heartbeat, this, std::placeholders::_1,
            std::placeholders::_2, std::placeholders::_3);

        // === 摇杆(轴指令) === type=1048577(运动模块), command=1048578
        mHandleMap_[kCA9MotionType][kCmdSteer] = std::bind(
            &Impl::Handle_Steer, this, std::placeholders::_1,
            std::placeholders::_2, std::placeholders::_3);

        // === 按键 === type=1048581(SDK模块), command=1048578
        mHandleMap_[kCA9SDKType][kCmdSteer] = std::bind(
            &Impl::Handle_Key, this, std::placeholders::_1,
            std::placeholders::_2, std::placeholders::_3);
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

            if (!root.contains("Type") || !root.contains("Command")) throw std::runtime_error("No Type/Command");

            if (!root["Type"].is_number_integer() || !root["Command"].is_number_integer())
                throw std::runtime_error("Type/Command not Int");

            type = root["Type"].get<int>();
            command = root["Command"].get<int>();

        } catch (const std::exception& e) {
            std::cerr << "JSON Parse/Logic Error: " << e.what() << std::endl;
            return false;
        }
        return true;
    }

    std::string buildResponse(const CmdInfo& cmd_info, const int& errorCode, std::string errorMsg = "") {
        std::ostringstream oss;
        oss << "{\"PatrolDevice\":{\"Command\":" << cmd_info.command
            << ",\"Items\":{\"ErrorCode\":" << errorCode;
        if (!errorMsg.empty()) {
            oss << ",\"ErrorMessage\":" << MiniJson::escape(errorMsg);
        }
        oss << "},\"Time\":" << MiniJson::escape(getCurrentDateTime())
            << ",\"Type\":" << cmd_info.type << "}}";
        return oss.str();
    }

    void Handle_Heartbeat(json& /*items*/, std::string& res, const CmdInfo& cmd_info) {
        NetInfo netInfo;
        netInfo.ip = cmd_info.ip;
        netInfo.port = cmd_info.port;
        netInfo.fromType = cmd_info.fromType;
        mHeartbeat_->wakeUp(netInfo);

        res = buildResponse(cmd_info, 0);
    }

    void Handle_SteerOrKey(json& items, std::string& res, const CmdInfo& cmd_info) {
        if (items.contains("KeyList")) {
            Handle_Key(items, res, cmd_info);
        } else {
            Handle_Steer(items, res, cmd_info);
        }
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
        } catch (const std::exception& /*e*/) {
            res = buildResponse(cmd_info, 3, "Data type error");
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
            res = buildResponse(cmd_info, 4, "IP Conflict");
            return;
        }
    }

    void Handle_Key(json& items, std::string& res, const CmdInfo& cmd_info) {
        static std::unordered_map<std::string, KeyCode> keyMap = {{"G12_KEY_C", KeyCode::L1},
                                                                  {"G12_KEY_A", KeyCode::L2},
                                                                  {"G12_KEY_B", KeyCode::R1},
                                                                  {"G12_KEY_D", KeyCode::R2}};

        if (items.contains("KeyList") && items["KeyList"].is_array()) {
            std::cout << "[CMD] Key from " << cmd_info.ip << " keys=[";
            for (size_t i = 0; i < items["KeyList"].size(); i++) {
                if (i > 0) std::cout << ",";
                std::cout << items["KeyList"][i].get<std::string>();
            }
            std::cout << "]" << std::endl;

            for (const auto& key : items["KeyList"]) {
                if (key.is_string()) {
                    std::string keyStr = key.get<std::string>();

                    if (keyMap.count(keyStr)) {
                        KeyCode code = keyMap[keyStr];
                        switch (code) {
                            case KeyCode::L1:
                                if (owner->msfb_->GetCurrentState() == RobotMotionState::WaitingForStand ||
                                    owner->msfb_->GetCurrentState() == RobotMotionState::LieDown) {
                                    owner->usr_cmd_->target_mode = uint8_t(RobotMotionState::StandingUp);
                                    std::cout << "[MODE] Standing Up\n";
                                }
                                break;
                            case KeyCode::L2:
                                if (owner->msfb_->GetCurrentState() == RobotMotionState::StandingUp) {
                                    owner->usr_cmd_->target_mode = uint8_t(RobotMotionState::RLControlMode);
                                    std::cout << "[MODE] RL Control\n";
                                }
                                break;
                            case KeyCode::R1:
                                if (owner->msfb_->GetCurrentState() == RobotMotionState::StandingUp ||
                                    owner->msfb_->GetCurrentState() == RobotMotionState::RLControlMode) {
                                    owner->usr_cmd_->target_mode = uint8_t(RobotMotionState::LieDown);
                                    std::cout << "[MODE] Lie Down\n";
                                }
                                break;
                            case KeyCode::R2:
                                owner->usr_cmd_->target_mode = uint8_t(RobotMotionState::JointDamping);
                                std::cout << "[MODE] Joint Damping\n";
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
        std::time_t currentTime = std::chrono::system_clock::to_time_t(now);
        std::tm* localTime = std::localtime(&currentTime);
        auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;
        std::stringstream ss;
        ss << std::put_time(localTime, "%Y-%m-%d %H:%M:%S") << "." << std::setw(3) << std::setfill('0') << ms.count();
        return ss.str();
    }
};

GamepadInterface::GamepadInterface(RobotName robot_name)
    : UserCommandInterface(robot_name), impl_(std::make_unique<Impl>(this)) {}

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

    if (bodyLen != len - kHeaderSize) {
        return false;
    }

    memcpy(body, buffer + kHeaderSize, bodyLen);
    body[bodyLen] = '\0';

    return true;
}

bool GamepadInterface::ParseData(const DataInfo& dataInfo, std::string& response) {
    int type = 0, command = 0;
    bool ret = false;

    impl_->mHeartbeat_->isConntected_ = true;
    impl_->mHeartbeat_->lastHeartbeatTime_ = std::chrono::steady_clock::now();

    json document;
    json items;

    ret = impl_->ParseJson(dataInfo.buffer, dataInfo.len, document, type, command, items);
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

    if (impl_->mHandleMap_[type][command]) {
        impl_->mHandleMap_[type][command](items, response, cmd_info);
    } else {
        response = impl_->buildResponse(cmd_info, 1, "Unknown command");
    }
    return true;
}

void GamepadInterface::PackingHeaderWithData(const std::string& in, std::string& out, int data_id,
                                             NetInfo perNetInfo, size_t totalSize, uint8_t /*packetId*/) {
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
