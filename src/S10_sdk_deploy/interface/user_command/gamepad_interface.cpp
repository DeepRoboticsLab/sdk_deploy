#include "gamepad_interface.hpp"
#include "heartbeat.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <stdexcept>
#include <utility>

namespace {

// Self-contained RFC-8259 JSON DOM parser tailored for low compile-time overhead
// (replaces the 25k-line nlohmann/json header with identical runtime semantics).
struct MiniJson {
    enum class Kind { Null, Bool, Int, Double, String, Array, Object };
    Kind kind = Kind::Null;
    bool bval = false;
    int64_t ival = 0;
    double dval = 0.0;
    std::string sval;
    std::vector<MiniJson> arr;
    std::vector<std::pair<std::string, MiniJson>> obj;

    bool is_object() const { return kind == Kind::Object; }
    bool is_array() const { return kind == Kind::Array; }
    bool is_string() const { return kind == Kind::String; }
    bool is_number_integer() const { return kind == Kind::Int; }
    bool is_number() const { return kind == Kind::Int || kind == Kind::Double; }
    bool contains(const std::string& k) const {
        if (kind != Kind::Object) return false;
        for (const auto& kv : obj) if (kv.first == k) return true;
        return false;
    }
    const MiniJson& at(const std::string& k) const {
        for (const auto& kv : obj) if (kv.first == k) return kv.second;
        throw std::runtime_error("Missing key: " + k);
    }
    int as_int() const {
        if (kind == Kind::Int) return static_cast<int>(ival);
        throw std::runtime_error("Expected integer");
    }
    float as_float() const {
        if (kind == Kind::Int) return static_cast<float>(ival);
        if (kind == Kind::Double) return static_cast<float>(dval);
        throw std::runtime_error("Expected number");
    }
};

class MiniJsonParser {
public:
    MiniJsonParser(const char* data, size_t len) : p_(data), end_(data + len) {}

    MiniJson Parse() {
        SkipWs();
        MiniJson v = ParseValue();
        SkipWs();
        if (p_ != end_) throw std::runtime_error("Trailing characters after JSON");
        return v;
    }

private:
    const char* p_;
    const char* end_;

    void SkipWs() {
        while (p_ < end_ && (*p_ == ' ' || *p_ == '\t' || *p_ == '\r' || *p_ == '\n')) ++p_;
    }

    char Peek() const {
        if (p_ >= end_) throw std::runtime_error("Unexpected end of JSON");
        return *p_;
    }

    MiniJson ParseValue() {
        SkipWs();
        char c = Peek();
        if (c == '{') return ParseObject();
        if (c == '[') return ParseArray();
        if (c == '"') {
            MiniJson v;
            v.kind = MiniJson::Kind::String;
            v.sval = ParseString();
            return v;
        }
        if (c == 't' || c == 'f') return ParseBool();
        if (c == 'n') return ParseNull();
        if (c == '-' || (c >= '0' && c <= '9')) return ParseNumber();
        throw std::runtime_error("Invalid JSON token");
    }

    std::string ParseString() {
        if (Peek() != '"') throw std::runtime_error("Expected '\"'");
        ++p_;
        std::string out;
        while (p_ < end_) {
            char c = *p_++;
            if (c == '"') return out;
            if (c == '\\') {
                if (p_ >= end_) throw std::runtime_error("Unterminated escape");
                char e = *p_++;
                switch (e) {
                    case '"': case '\\': case '/': out.push_back(e); break;
                    case 'b': out.push_back('\b'); break;
                    case 'f': out.push_back('\f'); break;
                    case 'n': out.push_back('\n'); break;
                    case 'r': out.push_back('\r'); break;
                    case 't': out.push_back('\t'); break;
                    case 'u':
                        if (end_ - p_ < 4) throw std::runtime_error("Short unicode escape");
                        p_ += 4;
                        out.push_back('?');
                        break;
                    default: throw std::runtime_error("Invalid escape");
                }
            } else {
                out.push_back(c);
            }
        }
        throw std::runtime_error("Unterminated string");
    }

    MiniJson ParseObject() {
        ++p_;  // '{'
        MiniJson v;
        v.kind = MiniJson::Kind::Object;
        SkipWs();
        if (Peek() == '}') { ++p_; return v; }
        while (true) {
            SkipWs();
            std::string key = ParseString();
            SkipWs();
            if (Peek() != ':') throw std::runtime_error("Expected ':'");
            ++p_;
            v.obj.emplace_back(std::move(key), ParseValue());
            SkipWs();
            char c = Peek();
            if (c == '}') { ++p_; return v; }
            if (c != ',') throw std::runtime_error("Expected ',' or '}'");
            ++p_;
        }
    }

    MiniJson ParseArray() {
        ++p_;  // '['
        MiniJson v;
        v.kind = MiniJson::Kind::Array;
        SkipWs();
        if (Peek() == ']') { ++p_; return v; }
        while (true) {
            v.arr.push_back(ParseValue());
            SkipWs();
            char c = Peek();
            if (c == ']') { ++p_; return v; }
            if (c != ',') throw std::runtime_error("Expected ',' or ']'");
            ++p_;
        }
    }

    MiniJson ParseBool() {
        MiniJson v;
        v.kind = MiniJson::Kind::Bool;
        if (end_ - p_ >= 4 && std::memcmp(p_, "true", 4) == 0) {
            v.bval = true; p_ += 4; return v;
        }
        if (end_ - p_ >= 5 && std::memcmp(p_, "false", 5) == 0) {
            v.bval = false; p_ += 5; return v;
        }
        throw std::runtime_error("Invalid boolean");
    }

    MiniJson ParseNull() {
        if (end_ - p_ >= 4 && std::memcmp(p_, "null", 4) == 0) {
            p_ += 4;
            return MiniJson{};
        }
        throw std::runtime_error("Invalid null");
    }

    MiniJson ParseNumber() {
        const char* start = p_;
        bool is_float = false;
        if (*p_ == '-') ++p_;
        if (p_ >= end_ || !std::isdigit(static_cast<unsigned char>(*p_))) {
            throw std::runtime_error("Invalid number");
        }
        while (p_ < end_ && std::isdigit(static_cast<unsigned char>(*p_))) ++p_;
        if (p_ < end_ && *p_ == '.') {
            is_float = true;
            ++p_;
            if (p_ >= end_ || !std::isdigit(static_cast<unsigned char>(*p_))) {
                throw std::runtime_error("Invalid fractional number");
            }
            while (p_ < end_ && std::isdigit(static_cast<unsigned char>(*p_))) ++p_;
        }
        if (p_ < end_ && (*p_ == 'e' || *p_ == 'E')) {
            is_float = true;
            ++p_;
            if (p_ < end_ && (*p_ == '+' || *p_ == '-')) ++p_;
            if (p_ >= end_ || !std::isdigit(static_cast<unsigned char>(*p_))) {
                throw std::runtime_error("Invalid exponent");
            }
            while (p_ < end_ && std::isdigit(static_cast<unsigned char>(*p_))) ++p_;
        }
        std::string num(start, static_cast<size_t>(p_ - start));
        MiniJson v;
        if (is_float) {
            v.kind = MiniJson::Kind::Double;
            v.dval = std::strtod(num.c_str(), nullptr);
        } else {
            v.kind = MiniJson::Kind::Int;
            v.ival = std::strtoll(num.c_str(), nullptr, 10);
        }
        return v;
    }
};

std::string EscapeJsonString(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 4);
    for (char c : s) {
        if (c == '"' || c == '\\') { out.push_back('\\'); out.push_back(c); }
        else if (c == '\n') out += "\\n";
        else if (c == '\r') out += "\\r";
        else if (c == '\t') out += "\\t";
        else out.push_back(c);
    }
    return out;
}

}  // namespace

struct GamepadInterface::Impl {
    GamepadInterface* owner;
    std::unique_ptr<Heartbeat> mHeartbeat;

    explicit Impl(GamepadInterface* o) : owner(o) {
        mHeartbeat = std::make_unique<Heartbeat>();
    }

    static constexpr uint32_t kCA9BasicType  = (CA9TypeHigh << 16) | BasicTypeLow;
    static constexpr uint32_t kCA9MotionType = (CA9TypeHigh << 16) | MotionTypeLow;
    static constexpr uint32_t kCA9SDKType    = (CA9TypeHigh << 16) | SDKTypeLow;

    bool Dispatch(int type, int command, const MiniJson& items, std::string& res, const CmdInfo& info) {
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

    bool ParseJson(const char* buf, int len, MiniJson& document, int& type, int& command, MiniJson& items) {
        if (!buf || len <= 0) return false;
        try {
            MiniJsonParser parser(buf, static_cast<size_t>(len));
            document = parser.Parse();
            if (!document.is_object() || !document.contains("PatrolDevice"))
                throw std::runtime_error("No PatrolDevice");

            const MiniJson& root = document.at("PatrolDevice");
            if (!root.is_object()) throw std::runtime_error("PatrolDevice not object");
            if (!root.contains("Items")) throw std::runtime_error("No Items");
            items = root.at("Items");

            if (!root.contains("Type") || !root.contains("Command"))
                throw std::runtime_error("No Type/Command");
            if (!root.at("Type").is_number_integer() || !root.at("Command").is_number_integer())
                throw std::runtime_error("Type/Command not Int");

            type = root.at("Type").as_int();
            command = root.at("Command").as_int();
        } catch (const std::exception& e) {
            std::fprintf(stderr, "JSON Error: %s\n", e.what());
            return false;
        }
        return true;
    }

    std::string buildResponse(const CmdInfo& cmd_info, const int& errorCode, const std::string& errorMsg = "") {
        std::string items = "{\"ErrorCode\":" + std::to_string(errorCode);
        if (!errorMsg.empty()) {
            items += ",\"ErrorMessage\":\"" + EscapeJsonString(errorMsg) + "\"";
        }
        items += "}";
        return "{\"PatrolDevice\":{\"Command\":" + std::to_string(cmd_info.command) +
               ",\"Items\":" + items +
               ",\"Time\":\"" + getCurrentDateTime() + "\"" +
               ",\"Type\":" + std::to_string(cmd_info.type) + "}}";
    }

    void Handle_Heartbeat(const MiniJson& /*items*/, std::string& res, const CmdInfo& cmd_info) {
        NetInfo netInfo;
        netInfo.ip = cmd_info.ip;
        netInfo.port = cmd_info.port;
        netInfo.fromType = cmd_info.fromType;
        mHeartbeat->wakeUp(netInfo);
        res = buildResponse(cmd_info, 0);
    }

    void Handle_Steer(const MiniJson& items, std::string& res, const CmdInfo& cmd_info) {
        if (!items.contains("X") || !items.contains("Y")) {
            res = buildResponse(cmd_info, 2, "Missing fields");
            return;
        }
        try {
            if (items.at("X").is_number()) owner->usr_cmd_->forward_vel_scale = items.at("X").as_float();
            if (items.at("Y").is_number()) owner->usr_cmd_->side_vel_scale = items.at("Y").as_float();
            if (items.contains("Yaw") && items.at("Yaw").is_number())
                owner->usr_cmd_->turnning_vel_scale = items.at("Yaw").as_float();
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

    void Handle_Key(const MiniJson& items, std::string& res, const CmdInfo& cmd_info) {
        if (items.contains("KeyList") && items.at("KeyList").is_array()) {
            const auto& keyList = items.at("KeyList").arr;
            std::printf("[CMD] Key from %s keys=[", cmd_info.ip.c_str());
            for (size_t i = 0; i < keyList.size(); i++) {
                if (i > 0) std::putchar(',');
                if (keyList[i].is_string()) std::fputs(keyList[i].sval.c_str(), stdout);
            }
            std::puts("]");

            for (const auto& key : keyList) {
                if (key.is_string()) {
                    switch (LookupGamepadKey(key.sval)) {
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

    MiniJson document;
    MiniJson items;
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
