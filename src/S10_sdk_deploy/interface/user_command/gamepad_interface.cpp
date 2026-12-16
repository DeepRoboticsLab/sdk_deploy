#include "gamepad_interface.hpp"
#include "heartbeat.hpp"
#include "posix_sync.hpp"
#include "s10_math.h"

#include <cerrno>
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <utility>

namespace {

#if defined(__GNUC__) || defined(__clang__)
#define S10_NOINLINE __attribute__((noinline))
#else
#define S10_NOINLINE
#endif

// Lightweight strict RFC 8259 JSON parser & serializer tailored for PatrolDevice UDP protocol.
struct JsonValue {
    enum class Type { Null, Bool, Int, UInt, Double, String, Array, Object };

    Type type = Type::Null;
    bool bool_val = false;
    int64_t int_val = 0;
    uint64_t uint_val = 0;
    double double_val = 0.0;
    std::string str_val;
    std::vector<JsonValue> array_val;
    std::vector<std::pair<std::string, JsonValue>> object_val;

    JsonValue() = default;
    S10_NOINLINE ~JsonValue() = default;
    S10_NOINLINE JsonValue(JsonValue&&) noexcept = default;
    S10_NOINLINE JsonValue& operator=(JsonValue&&) noexcept = default;
    JsonValue(const JsonValue&) = delete;
    JsonValue& operator=(const JsonValue&) = delete;

    bool is_object() const { return type == Type::Object; }
    bool is_array() const { return type == Type::Array; }
    bool is_string() const { return type == Type::String; }
    bool is_number_integer() const { return type == Type::Int || type == Type::UInt; }
    bool is_number() const {
        return type == Type::Int || type == Type::UInt || type == Type::Double;
    }

    const JsonValue* find(const char* key) const {
        if (type != Type::Object) return nullptr;
        for (const auto& kv : object_val) {
            if (kv.first == key) return &kv.second;
        }
        return nullptr;
    }

    S10_NOINLINE void set_member(std::string&& key, JsonValue&& val) {
        for (auto& kv : object_val) {
            if (kv.first == key) {
                kv.second = std::move(val);
                return;
            }
        }
        object_val.emplace_back(std::move(key), std::move(val));
    }

    bool get_int(int& out) const {
        if (type == Type::Int) {
            if (int_val < static_cast<int64_t>(INT_MIN) ||
                int_val > static_cast<int64_t>(INT_MAX)) {
                return false;
            }
            out = static_cast<int>(int_val);
            return true;
        }
        if (type == Type::UInt) {
            if (uint_val > static_cast<uint64_t>(INT_MAX)) {
                return false;
            }
            out = static_cast<int>(uint_val);
            return true;
        }
        return false;
    }

    float get_float() const {
        if (type == Type::Int) return static_cast<float>(int_val);
        if (type == Type::UInt) return static_cast<float>(uint_val);
        if (type == Type::Double) return static_cast<float>(double_val);
        return 0.0f;
    }
};

class JsonParser {
public:
    JsonParser(const char* data, size_t len) : data_(data), len_(len), pos_(0) {}

    bool parse(JsonValue& out, std::string& err) {
        skip_ws();
        if (!parse_value(out, 0, err)) {
            return false;
        }
        skip_ws();
        if (pos_ != len_) {
            err = "unexpected trailing characters";
            return false;
        }
        return true;
    }

private:
    static constexpr int kMaxDepth = 128;

    const char* data_;
    size_t len_;
    size_t pos_;

    void skip_ws() {
        while (pos_ < len_) {
            char c = data_[pos_];
            if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
                ++pos_;
            } else {
                break;
            }
        }
    }

    S10_NOINLINE bool parse_value(JsonValue& out, int depth, std::string& err) {
        if (depth > kMaxDepth) {
            err = "max nesting depth exceeded";
            return false;
        }
        if (pos_ >= len_) {
            err = "unexpected end of input";
            return false;
        }
        char c = data_[pos_];
        if (c == '{') return parse_object(out, depth + 1, err);
        if (c == '[') return parse_array(out, depth + 1, err);
        if (c == '"') {
            out.type = JsonValue::Type::String;
            return parse_string(out.str_val, err);
        }
        if (c == 't') return parse_literal("true", JsonValue::Type::Bool, true, out, err);
        if (c == 'f') return parse_literal("false", JsonValue::Type::Bool, false, out, err);
        if (c == 'n') return parse_literal("null", JsonValue::Type::Null, false, out, err);
        if (c == '-' || (c >= '0' && c <= '9')) return parse_number(out, err);
        err = "unexpected character";
        return false;
    }

    bool parse_literal(const char* lit, JsonValue::Type t, bool bval, JsonValue& out, std::string& err) {
        size_t n = std::strlen(lit);
        if (pos_ + n > len_ || std::memcmp(data_ + pos_, lit, n) != 0) {
            err = "invalid literal";
            return false;
        }
        pos_ += n;
        out.type = t;
        out.bool_val = bval;
        return true;
    }

    static bool decode_hex4(const char* p, uint32_t& code) {
        code = 0;
        for (int i = 0; i < 4; ++i) {
            char c = p[i];
            code <<= 4;
            if (c >= '0' && c <= '9') code |= static_cast<uint32_t>(c - '0');
            else if (c >= 'a' && c <= 'f') code |= static_cast<uint32_t>(10 + (c - 'a'));
            else if (c >= 'A' && c <= 'F') code |= static_cast<uint32_t>(10 + (c - 'A'));
            else return false;
        }
        return true;
    }

    static void append_utf8(std::string& out, uint32_t cp) {
        if (cp <= 0x7F) {
            out.push_back(static_cast<char>(cp));
        } else if (cp <= 0x7FF) {
            out.push_back(static_cast<char>(0xC0 | (cp >> 6)));
            out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
        } else if (cp <= 0xFFFF) {
            out.push_back(static_cast<char>(0xE0 | (cp >> 12)));
            out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
            out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
        } else {
            out.push_back(static_cast<char>(0xF0 | (cp >> 18)));
            out.push_back(static_cast<char>(0x80 | ((cp >> 12) & 0x3F)));
            out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
            out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
        }
    }

    S10_NOINLINE bool parse_string(std::string& out, std::string& err) {
        if (pos_ >= len_ || data_[pos_] != '"') {
            err = "expected '\"'";
            return false;
        }
        ++pos_;
        out.clear();
        while (pos_ < len_) {
            unsigned char uc = static_cast<unsigned char>(data_[pos_++]);
            if (uc == '"') {
                return true;
            }
            if (uc < 0x20) {
                err = "unescaped control character in string";
                return false;
            }
            if (uc == '\\') {
                if (pos_ >= len_) {
                    err = "truncated escape sequence";
                    return false;
                }
                char esc = data_[pos_++];
                switch (esc) {
                    case '"': out.push_back('"'); break;
                    case '\\': out.push_back('\\'); break;
                    case '/': out.push_back('/'); break;
                    case 'b': out.push_back('\b'); break;
                    case 'f': out.push_back('\f'); break;
                    case 'n': out.push_back('\n'); break;
                    case 'r': out.push_back('\r'); break;
                    case 't': out.push_back('\t'); break;
                    case 'u': {
                        if (pos_ + 4 > len_) {
                            err = "truncated \\u escape";
                            return false;
                        }
                        uint32_t cp = 0;
                        if (!decode_hex4(data_ + pos_, cp)) {
                            err = "invalid \\u hex digits";
                            return false;
                        }
                        pos_ += 4;
                        if (cp >= 0xD800 && cp <= 0xDBFF) {
                            if (pos_ + 6 > len_ || data_[pos_] != '\\' || data_[pos_ + 1] != 'u') {
                                err = "missing low surrogate";
                                return false;
                            }
                            uint32_t low = 0;
                            if (!decode_hex4(data_ + pos_ + 2, low) || low < 0xDC00 || low > 0xDFFF) {
                                err = "invalid low surrogate";
                                return false;
                            }
                            pos_ += 6;
                            cp = 0x10000 + (((cp - 0xD800) << 10) | (low - 0xDC00));
                        } else if (cp >= 0xDC00 && cp <= 0xDFFF) {
                            err = "unexpected low surrogate";
                            return false;
                        }
                        append_utf8(out, cp);
                        break;
                    }
                    default:
                        err = "invalid escape character";
                        return false;
                }
            } else {
                out.push_back(static_cast<char>(uc));
            }
        }
        err = "unterminated string";
        return false;
    }

    S10_NOINLINE bool parse_number(JsonValue& out, std::string& err) {
        size_t start = pos_;
        bool neg = false;
        if (pos_ < len_ && data_[pos_] == '-') {
            neg = true;
            ++pos_;
        }
        if (pos_ >= len_) {
            err = "invalid number";
            return false;
        }
        if (data_[pos_] == '0') {
            ++pos_;
            if (pos_ < len_ && data_[pos_] >= '0' && data_[pos_] <= '9') {
                err = "leading zeros not allowed";
                return false;
            }
        } else if (data_[pos_] >= '1' && data_[pos_] <= '9') {
            while (pos_ < len_ && data_[pos_] >= '0' && data_[pos_] <= '9') {
                ++pos_;
            }
        } else {
            err = "invalid number";
            return false;
        }

        bool is_float = false;
        if (pos_ < len_ && data_[pos_] == '.') {
            is_float = true;
            ++pos_;
            if (pos_ >= len_ || data_[pos_] < '0' || data_[pos_] > '9') {
                err = "invalid fractional part";
                return false;
            }
            while (pos_ < len_ && data_[pos_] >= '0' && data_[pos_] <= '9') {
                ++pos_;
            }
        }
        if (pos_ < len_ && (data_[pos_] == 'e' || data_[pos_] == 'E')) {
            is_float = true;
            ++pos_;
            if (pos_ < len_ && (data_[pos_] == '+' || data_[pos_] == '-')) {
                ++pos_;
            }
            if (pos_ >= len_ || data_[pos_] < '0' || data_[pos_] > '9') {
                err = "invalid exponent";
                return false;
            }
            while (pos_ < len_ && data_[pos_] >= '0' && data_[pos_] <= '9') {
                ++pos_;
            }
        }

        std::string token(data_ + start, pos_ - start);
        if (!is_float) {
            errno = 0;
            char* endp = nullptr;
            if (neg) {
                long long v = std::strtoll(token.c_str(), &endp, 10);
                if (errno == 0 && endp == token.c_str() + token.size()) {
                    out.type = JsonValue::Type::Int;
                    out.int_val = static_cast<int64_t>(v);
                    return true;
                }
            } else {
                unsigned long long v = std::strtoull(token.c_str(), &endp, 10);
                if (errno == 0 && endp == token.c_str() + token.size()) {
                    if (v <= static_cast<unsigned long long>(INT64_MAX)) {
                        out.type = JsonValue::Type::Int;
                        out.int_val = static_cast<int64_t>(v);
                    } else {
                        out.type = JsonValue::Type::UInt;
                        out.uint_val = static_cast<uint64_t>(v);
                    }
                    return true;
                }
            }
        }

        errno = 0;
        char* endp = nullptr;
        double d = std::strtod(token.c_str(), &endp);
        if ((errno == ERANGE && d != 0.0) || endp != token.c_str() + token.size() || !s10_math::is_finite(d)) {
            err = "number out of range";
            return false;
        }
        out.type = JsonValue::Type::Double;
        out.double_val = d;
        return true;
    }

    S10_NOINLINE bool parse_array(JsonValue& out, int depth, std::string& err) {
        ++pos_;  // skip '['
        out.type = JsonValue::Type::Array;
        out.array_val.clear();
        skip_ws();
        if (pos_ < len_ && data_[pos_] == ']') {
            ++pos_;
            return true;
        }
        while (true) {
            skip_ws();
            JsonValue elem;
            if (!parse_value(elem, depth, err)) return false;
            out.array_val.push_back(std::move(elem));
            skip_ws();
            if (pos_ >= len_) {
                err = "unterminated array";
                return false;
            }
            if (data_[pos_] == ']') {
                ++pos_;
                return true;
            }
            if (data_[pos_] != ',') {
                err = "expected ',' or ']' in array";
                return false;
            }
            ++pos_;
        }
    }

    S10_NOINLINE bool parse_object(JsonValue& out, int depth, std::string& err) {
        ++pos_;  // skip '{'
        out.type = JsonValue::Type::Object;
        out.object_val.clear();
        skip_ws();
        if (pos_ < len_ && data_[pos_] == '}') {
            ++pos_;
            return true;
        }
        while (true) {
            skip_ws();
            std::string key;
            if (!parse_string(key, err)) return false;
            skip_ws();
            if (pos_ >= len_ || data_[pos_] != ':') {
                err = "expected ':' after object key";
                return false;
            }
            ++pos_;
            skip_ws();
            JsonValue val;
            if (!parse_value(val, depth, err)) return false;
            out.set_member(std::move(key), std::move(val));
            skip_ws();
            if (pos_ >= len_) {
                err = "unterminated object";
                return false;
            }
            if (data_[pos_] == '}') {
                ++pos_;
                return true;
            }
            if (data_[pos_] != ',') {
                err = "expected ',' or '}' in object";
                return false;
            }
            ++pos_;
        }
    }
};

S10_NOINLINE std::string escape_json_string(const std::string& s) {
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
            default:
                if (c < 0x20) {
                    char buf[7];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned int>(c));
                    out += buf;
                } else {
                    out.push_back(static_cast<char>(c));
                }
                break;
        }
    }
    out.push_back('"');
    return out;
}

std::string getCurrentDateTime() {
    return s10_sync::FormatLocalDateTimeMs();
}

KeyCode LookupGamepadKey(const std::string& keyStr) {
    if (keyStr == "G12_KEY_C") return KeyCode::L1;
    if (keyStr == "G12_KEY_A") return KeyCode::L2;
    if (keyStr == "G12_KEY_B") return KeyCode::R1;
    if (keyStr == "G12_KEY_D") return KeyCode::R2;
    return KeyCode::UNKNOWN;
}

}  // namespace

struct GamepadInterface::Impl {
    static bool ParseJson(const char* buf, int len, JsonValue& document, int& type, int& command,
                          const JsonValue*& items) {
        items = nullptr;
        if (!buf || len <= 0) return false;

        std::string parse_err;
        JsonParser parser(buf, static_cast<size_t>(len));
        if (!parser.parse(document, parse_err)) {
            std::fprintf(stderr, "JSON Parse Error: %s\n", parse_err.c_str());
            return false;
        }

        const JsonValue* root = document.find("PatrolDevice");
        if (!root) {
            std::fprintf(stderr, "JSON Logic Error: No PatrolDevice\n");
            return false;
        }
        if (!root->is_object()) {
            std::fprintf(stderr, "JSON Logic Error: PatrolDevice not object\n");
            return false;
        }

        items = root->find("Items");
        if (!items) {
            std::fprintf(stderr, "JSON Logic Error: No Items\n");
            return false;
        }

        const JsonValue* type_v = root->find("Type");
        const JsonValue* cmd_v = root->find("Command");
        if (!type_v || !cmd_v) {
            std::fprintf(stderr, "JSON Logic Error: No Type/Command\n");
            return false;
        }

        if (!type_v->is_number_integer() || !cmd_v->is_number_integer()) {
            std::fprintf(stderr, "JSON Logic Error: Type/Command not Int\n");
            return false;
        }

        if (!type_v->get_int(type) || !cmd_v->get_int(command)) {
            std::fprintf(stderr, "JSON Logic Error: Type/Command not Int\n");
            return false;
        }

        return true;
    }

    S10_NOINLINE static std::string buildResponse(const CmdInfo& cmd_info, const int& errorCode, const std::string& errorMsg = "") {
        std::string dt_esc = escape_json_string(getCurrentDateTime());
        char buf[512];
        if (errorMsg.empty()) {
            static constexpr const char* kFmtOk =
                "{\"PatrolDevice\":{\"Command\":%d,\"Items\":{\"ErrorCode\":%d},\"Time\":%s,\"Type\":%d}}";
            int n = std::snprintf(buf, sizeof(buf), kFmtOk,
                                  cmd_info.command, errorCode, dt_esc.c_str(), cmd_info.type);
            if (n > 0 && static_cast<size_t>(n) < sizeof(buf)) {
                return std::string(buf, static_cast<size_t>(n));
            }
            if (n > 0) {
                std::string res(static_cast<size_t>(n), '\0');
                std::snprintf(&res[0], static_cast<size_t>(n) + 1, kFmtOk,
                              cmd_info.command, errorCode, dt_esc.c_str(), cmd_info.type);
                return res;
            }
            return std::string();
        }
        std::string err_esc = escape_json_string(errorMsg);
        static constexpr const char* kFmtErr =
            "{\"PatrolDevice\":{\"Command\":%d,\"Items\":{\"ErrorCode\":%d,\"ErrorMessage\":%s},\"Time\":%s,\"Type\":%d}}";
        int n = std::snprintf(buf, sizeof(buf), kFmtErr,
                              cmd_info.command, errorCode, err_esc.c_str(), dt_esc.c_str(), cmd_info.type);
        if (n > 0 && static_cast<size_t>(n) < sizeof(buf)) {
            return std::string(buf, static_cast<size_t>(n));
        }
        if (n > 0) {
            std::string res(static_cast<size_t>(n), '\0');
            std::snprintf(&res[0], static_cast<size_t>(n) + 1, kFmtErr,
                          cmd_info.command, errorCode, err_esc.c_str(), dt_esc.c_str(), cmd_info.type);
            return res;
        }
        return std::string();
    }
};

GamepadInterface::GamepadInterface(RobotName robot_name)
    : UserCommandInterface(robot_name), impl_(std::make_unique<Impl>()) {
    mHeartbeat_ = std::make_unique<Heartbeat>();
}

GamepadInterface::~GamepadInterface() = default;

void GamepadInterface::Start() {
    std::printf("\n╔════════════════════════════════════════════════╗\n"
                "║                GAMEPAD TELEOP                  ║\n"
                "╚════════════════════════════════════════════════╝\n"
                "  Movement:  Left joystick\n"
                "  Rotation:  Right joystick\n"
                "  Mode:      R2 (damping)  L1 (stand)  L2 (control)\n\n");
    std::fflush(stdout);
}

void GamepadInterface::Stop() {}

UserCommand* GamepadInterface::GetUserCommand() { return usr_cmd_; }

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

    mHeartbeat_->isConntected_ = true;
    mHeartbeat_->lastHeartbeatSec_.store(s10_sync::MonotonicWholeSec());

    JsonValue document;
    const JsonValue* items = nullptr;

    if (!Impl::ParseJson(dataInfo.buffer, static_cast<int>(dataInfo.len), document, type, command, items)) {
        response = "JSON format parsing failed";
        return false;
    }

    CmdInfo cmd_info;
    cmd_info.ip = dataInfo.ip;
    cmd_info.port = dataInfo.port;
    cmd_info.fromType = dataInfo.fromType;
    cmd_info.type = type;
    cmd_info.command = command;

    constexpr int kCA9BasicType  = static_cast<int>((CA9TypeHigh << 16) | BasicTypeLow);   // 1048676
    constexpr int kCA9MotionType = static_cast<int>((CA9TypeHigh << 16) | MotionTypeLow);  // 1048577
    constexpr int kCA9SDKType    = static_cast<int>((CA9TypeHigh << 16) | SDKTypeLow);     // 1048581

    // === 心跳 === type=1048676, command=5
    if (type == kCA9BasicType && command == static_cast<int>(kCmdHeartbeat)) {
        NetInfo netInfo;
        netInfo.ip = cmd_info.ip;
        netInfo.port = cmd_info.port;
        netInfo.fromType = cmd_info.fromType;
        mHeartbeat_->wakeUp(netInfo);
        response = Impl::buildResponse(cmd_info, 0);
        return true;
    }

    // === 摇杆(轴指令) === type=1048577(运动模块), command=1048578
    if (type == kCA9MotionType && command == static_cast<int>(kCmdSteer)) {
        const JsonValue* x_v = items->find("X");
        const JsonValue* y_v = items->find("Y");
        if (!x_v || !y_v) {
            response = Impl::buildResponse(cmd_info, 2, "Missing fields");
            return true;
        }

        if (x_v->is_number()) usr_cmd_->forward_vel_scale = x_v->get_float();
        if (y_v->is_number()) usr_cmd_->side_vel_scale = y_v->get_float();
        const JsonValue* yaw_v = items->find("Yaw");
        if (yaw_v && yaw_v->is_number()) {
            usr_cmd_->turnning_vel_scale = yaw_v->get_float();
        }

        std::printf("[CMD] Steer from %s X=%g Y=%g Yaw=%g\n",
                    cmd_info.ip.c_str(),
                    usr_cmd_->forward_vel_scale,
                    usr_cmd_->side_vel_scale,
                    usr_cmd_->turnning_vel_scale);
        std::fflush(stdout);

        static std::string LastPerIp = "";
        static int64_t LastPerTime = 0;
        int64_t timestamp = s10_sync::MonotonicWholeSec();

        if (LastPerIp.empty() || LastPerIp == cmd_info.ip) {
            LastPerIp = cmd_info.ip;
            LastPerTime = timestamp;
        } else if (timestamp - LastPerTime > 2) {
            LastPerIp = cmd_info.ip;
            LastPerTime = timestamp;
        } else {
            std::printf("IP Conflict\n");
            std::fflush(stdout);
            response = Impl::buildResponse(cmd_info, 4, "IP Conflict");
            return true;
        }
        return true;
    }

    // === 按键 === type=1048581(SDK模块), command=1048578
    if (type == kCA9SDKType && command == static_cast<int>(kCmdSteer)) {
        const JsonValue* kl_v = items->find("KeyList");
        if (kl_v && kl_v->is_array()) {
            const auto& key_list = kl_v->array_val;
            std::printf("[CMD] Key from %s keys=[", cmd_info.ip.c_str());
            for (size_t i = 0; i < key_list.size(); i++) {
                if (i > 0) std::printf(",");
                if (key_list[i].is_string()) {
                    std::printf("%s", key_list[i].str_val.c_str());
                }
            }
            std::printf("]\n");

            for (const auto& key : key_list) {
                if (key.is_string()) {
                    KeyCode code = LookupGamepadKey(key.str_val);
                    switch (code) {
                        case KeyCode::L1:
                            if (msfb_->GetCurrentState() == RobotMotionState::WaitingForStand
                                || msfb_->GetCurrentState() == RobotMotionState::LieDown) {
                                usr_cmd_->target_mode = uint8_t(RobotMotionState::StandingUp);
                                std::printf("[MODE] Standing Up\n");
                            }
                            break;
                        case KeyCode::L2:
                            if (msfb_->GetCurrentState() == RobotMotionState::StandingUp) {
                                usr_cmd_->target_mode = uint8_t(RobotMotionState::RLControlMode);
                                std::printf("[MODE] RL Control\n");
                            }
                            break;
                        case KeyCode::R1:
                            if (msfb_->GetCurrentState() == RobotMotionState::StandingUp
                                || msfb_->GetCurrentState() == RobotMotionState::RLControlMode) {
                                usr_cmd_->target_mode = uint8_t(RobotMotionState::LieDown);
                                std::printf("[MODE] Lie Down\n");
                            }
                            break;
                        case KeyCode::R2:
                            usr_cmd_->target_mode = uint8_t(RobotMotionState::JointDamping);
                            std::printf("[MODE] Joint Damping\n");
                            break;
                        default:
                            break;
                    }
                }
            }
            std::fflush(stdout);
        }
        response = Impl::buildResponse(cmd_info, 0);
        return true;
    }

    response = Impl::buildResponse(cmd_info, 1, "Unknown command");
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
        size_t rem = in.size() - offset;
        size_t chunkLen = (max_packet_size < rem) ? max_packet_size : rem;
        out.push_back(in.substr(offset, chunkLen));
        offset += chunkLen;
    }
}
