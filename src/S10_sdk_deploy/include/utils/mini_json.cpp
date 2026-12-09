#include "mini_json.hpp"

#include <cerrno>
#include <climits>
#include <clocale>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace mini_json {
namespace {

class Parser {
public:
    Parser(const char* first, const char* last) : current_(first), end_(last), begin_(first) {}

    Value parse() {
        // Match the accepted UTF-8 BOM behavior of the previous JSON parser.
        if (end_ - current_ >= 3 && static_cast<unsigned char>(current_[0]) == 0xEF &&
            static_cast<unsigned char>(current_[1]) == 0xBB &&
            static_cast<unsigned char>(current_[2]) == 0xBF) {
            current_ += 3;
        }
        skip_whitespace();
        Value value = parse_value(0);
        skip_whitespace();
        if (current_ != end_) fail("trailing characters");
        return value;
    }

private:
    static constexpr std::size_t kMaxDepth = 1024;

    const char* current_;
    const char* end_;
    const char* begin_;

    [[noreturn]] void fail(const char* message) const {
        throw ParseError(std::string(message) + " at byte " + std::to_string(current_ - begin_));
    }

    void skip_whitespace() {
        while (current_ != end_) {
            const char c = *current_;
            if (c != ' ' && c != '\t' && c != '\n' && c != '\r') break;
            ++current_;
        }
    }

    bool consume(char expected) {
        if (current_ != end_ && *current_ == expected) {
            ++current_;
            return true;
        }
        return false;
    }

    void require(char expected) {
        if (!consume(expected)) fail("unexpected character");
    }

    void consume_literal(const char* literal, std::size_t length) {
        if (end_ - current_ < static_cast<std::ptrdiff_t>(length) ||
            std::char_traits<char>::compare(current_, literal, length) != 0) {
            fail("invalid literal");
        }
        current_ += length;
    }

    Value parse_value(std::size_t depth) {
        if (depth > kMaxDepth) fail("maximum nesting depth exceeded");
        if (current_ == end_) fail("unexpected end of input");

        switch (*current_) {
            case '{': return parse_object(depth);
            case '[': return parse_array(depth);
            case '"': return Value(parse_string());
            case 't':
                consume_literal("true", 4);
                return Value(true);
            case 'f':
                consume_literal("false", 5);
                return Value(false);
            case 'n':
                consume_literal("null", 4);
                return Value();
            default:
                if (*current_ == '-' || (*current_ >= '0' && *current_ <= '9')) {
                    return parse_number();
                }
                fail("unexpected token");
        }
    }

    Value parse_object(std::size_t depth) {
        require('{');
        skip_whitespace();
        Value::Object object;
        if (consume('}')) return Value(std::move(object));

        while (true) {
            if (current_ == end_ || *current_ != '"') fail("expected object key");
            std::string key = parse_string();
            skip_whitespace();
            require(':');
            skip_whitespace();
            Value value = parse_value(depth + 1);
            object.insert_or_assign(std::move(key), std::move(value));
            skip_whitespace();
            if (consume('}')) break;
            require(',');
            skip_whitespace();
        }
        return Value(std::move(object));
    }

    Value parse_array(std::size_t depth) {
        require('[');
        skip_whitespace();
        Value::Array array;
        if (consume(']')) return Value(std::move(array));

        while (true) {
            array.push_back(parse_value(depth + 1));
            skip_whitespace();
            if (consume(']')) break;
            require(',');
            skip_whitespace();
        }
        return Value(std::move(array));
    }

    static int hex_value(char c) {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        return -1;
    }

    uint32_t parse_hex_quad() {
        if (end_ - current_ < 4) fail("incomplete Unicode escape");
        uint32_t value = 0;
        for (int i = 0; i < 4; ++i) {
            const int digit = hex_value(*current_++);
            if (digit < 0) fail("invalid Unicode escape");
            value = (value << 4) | static_cast<uint32_t>(digit);
        }
        return value;
    }

    static void append_utf8(std::string& output, uint32_t codepoint) {
        if (codepoint <= 0x7F) {
            output.push_back(static_cast<char>(codepoint));
        } else if (codepoint <= 0x7FF) {
            output.push_back(static_cast<char>(0xC0 | (codepoint >> 6)));
            output.push_back(static_cast<char>(0x80 | (codepoint & 0x3F)));
        } else if (codepoint <= 0xFFFF) {
            output.push_back(static_cast<char>(0xE0 | (codepoint >> 12)));
            output.push_back(static_cast<char>(0x80 | ((codepoint >> 6) & 0x3F)));
            output.push_back(static_cast<char>(0x80 | (codepoint & 0x3F)));
        } else {
            output.push_back(static_cast<char>(0xF0 | (codepoint >> 18)));
            output.push_back(static_cast<char>(0x80 | ((codepoint >> 12) & 0x3F)));
            output.push_back(static_cast<char>(0x80 | ((codepoint >> 6) & 0x3F)));
            output.push_back(static_cast<char>(0x80 | (codepoint & 0x3F)));
        }
    }

    void parse_utf8_sequence(std::string& output) {
        const unsigned char lead = static_cast<unsigned char>(*current_);
        std::size_t length = 0;
        uint32_t codepoint = 0;
        uint32_t minimum = 0;
        if (lead >= 0xC2 && lead <= 0xDF) {
            length = 2;
            codepoint = lead & 0x1F;
            minimum = 0x80;
        } else if (lead >= 0xE0 && lead <= 0xEF) {
            length = 3;
            codepoint = lead & 0x0F;
            minimum = 0x800;
        } else if (lead >= 0xF0 && lead <= 0xF4) {
            length = 4;
            codepoint = lead & 0x07;
            minimum = 0x10000;
        } else {
            fail("invalid UTF-8");
        }
        if (end_ - current_ < static_cast<std::ptrdiff_t>(length)) fail("incomplete UTF-8");
        for (std::size_t i = 1; i < length; ++i) {
            const unsigned char continuation = static_cast<unsigned char>(current_[i]);
            if ((continuation & 0xC0) != 0x80) fail("invalid UTF-8 continuation");
            codepoint = (codepoint << 6) | (continuation & 0x3F);
        }
        if (codepoint < minimum || codepoint > 0x10FFFF ||
            (codepoint >= 0xD800 && codepoint <= 0xDFFF)) {
            fail("invalid UTF-8 codepoint");
        }
        output.append(current_, length);
        current_ += length;
    }

    std::string parse_string() {
        require('"');
        std::string output;
        while (current_ != end_) {
            const unsigned char c = static_cast<unsigned char>(*current_++);
            if (c == '"') return output;
            if (c == '\\') {
                if (current_ == end_) fail("incomplete escape");
                const char escape = *current_++;
                switch (escape) {
                    case '"': output.push_back('"'); break;
                    case '\\': output.push_back('\\'); break;
                    case '/': output.push_back('/'); break;
                    case 'b': output.push_back('\b'); break;
                    case 'f': output.push_back('\f'); break;
                    case 'n': output.push_back('\n'); break;
                    case 'r': output.push_back('\r'); break;
                    case 't': output.push_back('\t'); break;
                    case 'u': {
                        uint32_t codepoint = parse_hex_quad();
                        if (codepoint >= 0xD800 && codepoint <= 0xDBFF) {
                            if (end_ - current_ < 2 || current_[0] != '\\' || current_[1] != 'u') {
                                fail("missing low surrogate");
                            }
                            current_ += 2;
                            const uint32_t low = parse_hex_quad();
                            if (low < 0xDC00 || low > 0xDFFF) fail("invalid low surrogate");
                            codepoint = 0x10000 + ((codepoint - 0xD800) << 10) + (low - 0xDC00);
                        } else if (codepoint >= 0xDC00 && codepoint <= 0xDFFF) {
                            fail("unexpected low surrogate");
                        }
                        append_utf8(output, codepoint);
                        break;
                    }
                    default: fail("invalid escape");
                }
            } else if (c < 0x20) {
                fail("unescaped control character");
            } else if (c < 0x80) {
                output.push_back(static_cast<char>(c));
            } else {
                --current_;
                parse_utf8_sequence(output);
            }
        }
        fail("unterminated string");
    }

    Value parse_number() {
        const char* start = current_;
        const bool negative = consume('-');
        if (current_ == end_) fail("incomplete number");

        if (consume('0')) {
            if (current_ != end_ && *current_ >= '0' && *current_ <= '9') {
                fail("leading zero in number");
            }
        } else {
            if (*current_ < '1' || *current_ > '9') fail("invalid number");
            while (current_ != end_ && *current_ >= '0' && *current_ <= '9') ++current_;
        }

        bool floating = false;
        if (consume('.')) {
            floating = true;
            if (current_ == end_ || *current_ < '0' || *current_ > '9') {
                fail("missing fraction digits");
            }
            while (current_ != end_ && *current_ >= '0' && *current_ <= '9') ++current_;
        }
        if (current_ != end_ && (*current_ == 'e' || *current_ == 'E')) {
            floating = true;
            ++current_;
            if (current_ != end_ && (*current_ == '+' || *current_ == '-')) ++current_;
            if (current_ == end_ || *current_ < '0' || *current_ > '9') {
                fail("missing exponent digits");
            }
            while (current_ != end_ && *current_ >= '0' && *current_ <= '9') ++current_;
        }

        char integer_token[21];  // 20 characters for a 64-bit integer, plus NUL.
        const auto length = static_cast<std::size_t>(current_ - start);
        if (!floating && length < sizeof(integer_token)) {
            std::memcpy(integer_token, start, length);
            integer_token[length] = '\0';
            char* parsed_end = nullptr;
            const int saved_errno = errno;
            errno = 0;
            if (negative) {
                const auto value = std::strtoll(integer_token, &parsed_end, 10);
                const bool valid = parsed_end == integer_token + length && errno == 0;
                errno = saved_errno;
                if (valid) return Value(static_cast<int64_t>(value));
            } else {
                const auto value = std::strtoull(integer_token, &parsed_end, 10);
                const bool valid = parsed_end == integer_token + length && errno == 0;
                errno = saved_errno;
                if (valid) return Value(static_cast<uint64_t>(value));
            }
        }

        std::string token(start, current_);
        const char* decimal_point = std::localeconv()->decimal_point;
        if (decimal_point[0] != '\0' && decimal_point[0] != '.') {
            if (token.find(decimal_point) != std::string::npos) fail("invalid decimal point");
            const auto dot = token.find('.');
            if (dot != std::string::npos) token.replace(dot, 1, decimal_point);
        }
        char* parsed_end = nullptr;
        const double value = std::strtod(token.c_str(), &parsed_end);
        if (parsed_end != token.c_str() + token.size() || !std::isfinite(value)) {
            fail("number out of range");
        }
        return Value(value);
    }
};

void dump_string(const std::string& value, std::string& output) {
    static constexpr char kHex[] = "0123456789abcdef";
    output.push_back('"');
    for (const unsigned char c : value) {
        switch (c) {
            case '"': output += "\\\""; break;
            case '\\': output += "\\\\"; break;
            case '\b': output += "\\b"; break;
            case '\f': output += "\\f"; break;
            case '\n': output += "\\n"; break;
            case '\r': output += "\\r"; break;
            case '\t': output += "\\t"; break;
            default:
                if (c < 0x20) {
                    output += "\\u00";
                    output.push_back(kHex[c >> 4]);
                    output.push_back(kHex[c & 0x0F]);
                } else {
                    output.push_back(static_cast<char>(c));
                }
        }
    }
    output.push_back('"');
}

}  // namespace

bool Value::contains(const std::string& key) const {
    return kind_ == Kind::Object && object_.find(key) != object_.end();
}

std::size_t Value::size() const {
    return kind_ == Kind::Array ? array_.size() : 0;
}

const Value& Value::at(const std::string& key) const {
    if (kind_ != Kind::Object) throw std::logic_error("JSON value is not an object");
    const auto it = object_.find(key);
    if (it == object_.end()) throw std::out_of_range("JSON key not found: " + key);
    return it->second;
}

Value& Value::operator[](const std::string& key) {
    if (kind_ == Kind::Null) kind_ = Kind::Object;
    if (kind_ != Kind::Object) throw std::logic_error("JSON value is not an object");
    return object_[key];
}

const Value& Value::operator[](const std::string& key) const { return at(key); }

const Value& Value::operator[](std::size_t index) const {
    if (kind_ != Kind::Array) throw std::logic_error("JSON value is not an array");
    return array_.at(index);
}

int Value::as_int() const {
    switch (kind_) {
        case Kind::Signed:
            if (signed_ < INT_MIN || signed_ > INT_MAX) break;
            return static_cast<int>(signed_);
        case Kind::Unsigned:
            if (unsigned_ > INT_MAX) break;
            return static_cast<int>(unsigned_);
        case Kind::Floating:
            if (!std::isfinite(floating_) || floating_ < INT_MIN || floating_ > INT_MAX) break;
            return static_cast<int>(floating_);
        default: throw std::logic_error("JSON value is not a number");
    }
    throw std::out_of_range("JSON number out of int range");
}

float Value::as_float() const {
    switch (kind_) {
        case Kind::Signed: return static_cast<float>(signed_);
        case Kind::Unsigned: return static_cast<float>(unsigned_);
        case Kind::Floating: return static_cast<float>(floating_);
        default: throw std::logic_error("JSON value is not a number");
    }
}

const std::string& Value::as_string() const {
    if (kind_ != Kind::String) throw std::logic_error("JSON value is not a string");
    return string_;
}

void Value::dump_to(std::string& output) const {
    switch (kind_) {
        case Kind::Null: output += "null"; break;
        case Kind::Boolean: output += boolean_ ? "true" : "false"; break;
        case Kind::Signed: output += std::to_string(signed_); break;
        case Kind::Unsigned: output += std::to_string(unsigned_); break;
        case Kind::Floating: {
            if (!std::isfinite(floating_)) {
                output += "null";
                break;
            }
            char buf[64];
            std::snprintf(buf, sizeof(buf), "%.17g", floating_);
            const char* decimal_point = std::localeconv()->decimal_point;
            if (std::strcmp(decimal_point, ".") != 0) {
                if (char* point = std::strstr(buf, decimal_point)) {
                    const char* suffix = point + std::strlen(decimal_point);
                    std::memmove(point + 1, suffix, std::strlen(suffix) + 1);
                    *point = '.';
                }
            }
            output += buf;
            if (!std::strpbrk(buf, ".eE")) output += ".0";
            break;
        }
        case Kind::String: dump_string(string_, output); break;
        case Kind::Array: {
            output.push_back('[');
            for (std::size_t i = 0; i < array_.size(); ++i) {
                if (i != 0) output.push_back(',');
                array_[i].dump_to(output);
            }
            output.push_back(']');
            break;
        }
        case Kind::Object: {
            output.push_back('{');
            bool first = true;
            for (const auto& entry : object_) {
                if (!first) output.push_back(',');
                first = false;
                dump_string(entry.first, output);
                output.push_back(':');
                entry.second.dump_to(output);
            }
            output.push_back('}');
            break;
        }
    }
}

std::string Value::dump() const {
    std::string output;
    dump_to(output);
    return output;
}

Value Value::parse(const char* first, const char* last) {
    if (first == nullptr || last == nullptr || first == last) {
        throw ParseError("empty JSON input");
    }
    return Parser(first, last).parse();
}

}  // namespace mini_json
