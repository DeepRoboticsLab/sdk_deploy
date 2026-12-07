#pragma once

#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace mini_json {

class parse_error : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

class json {
public:
    enum class Type { Null, Bool, Int, Float, String, Array, Object };

    Type type_ = Type::Null;
    bool b_ = false;
    int64_t i_ = 0;
    double f_ = 0.0;
    std::string s_;
    std::vector<json> arr_;
    std::vector<std::pair<std::string, json>> obj_;

    json() = default;
    json(std::nullptr_t) : type_(Type::Null) {}
    json(bool b) : type_(Type::Bool), b_(b) {}
    json(int v) : type_(Type::Int), i_(v) {}
    json(int64_t v) : type_(Type::Int), i_(v) {}
    json(double v) : type_(Type::Float), f_(v) {}
    json(float v) : type_(Type::Float), f_(v) {}
    json(const char* s) : type_(Type::String), s_(s ? s : "") {}
    json(std::string s) : type_(Type::String), s_(std::move(s)) {}

    static json object() { json j; j.type_ = Type::Object; return j; }
    static json array() { json j; j.type_ = Type::Array; return j; }

    bool is_object() const { return type_ == Type::Object; }
    bool is_array() const { return type_ == Type::Array; }
    bool is_string() const { return type_ == Type::String; }
    bool is_number_integer() const { return type_ == Type::Int; }
    bool is_number() const { return type_ == Type::Int || type_ == Type::Float; }

    bool contains(const std::string& k) const {
        if (type_ != Type::Object) return false;
        for (const auto& kv : obj_) {
            if (kv.first == k) return true;
        }
        return false;
    }

    json& operator[](const std::string& k) {
        if (type_ == Type::Null) type_ = Type::Object;
        if (type_ != Type::Object) throw std::runtime_error("Not an object");
        for (auto& kv : obj_) {
            if (kv.first == k) return kv.second;
        }
        obj_.emplace_back(k, json());
        return obj_.back().second;
    }
    const json& operator[](const std::string& k) const {
        if (type_ == Type::Object) {
            for (const auto& kv : obj_) {
                if (kv.first == k) return kv.second;
            }
        }
        throw std::runtime_error("Missing key: " + k);
    }

    json& operator[](size_t idx) { return arr_.at(idx); }
    const json& operator[](size_t idx) const { return arr_.at(idx); }

    size_t size() const {
        if (type_ == Type::Array) return arr_.size();
        if (type_ == Type::Object) return obj_.size();
        return 0;
    }

    std::vector<json>::iterator begin() { return arr_.begin(); }
    std::vector<json>::iterator end() { return arr_.end(); }
    std::vector<json>::const_iterator begin() const { return arr_.begin(); }
    std::vector<json>::const_iterator end() const { return arr_.end(); }

    template <typename T>
    T get() const;

    static void append_escaped(std::string& out, const std::string& s) {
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
                        char buf[8];
                        std::snprintf(buf, sizeof(buf), "\\u%04x", c);
                        out += buf;
                    } else {
                        out.push_back(static_cast<char>(c));
                    }
            }
        }
        out.push_back('"');
    }

    void dump_to(std::string& out) const {
        switch (type_) {
            case Type::Null: out += "null"; break;
            case Type::Bool: out += (b_ ? "true" : "false"); break;
            case Type::Int: out += std::to_string(i_); break;
            case Type::Float: {
                char buf[48];
                std::snprintf(buf, sizeof(buf), "%.9g", f_);
                out += buf;
                break;
            }
            case Type::String: append_escaped(out, s_); break;
            case Type::Array: {
                out.push_back('[');
                for (size_t i = 0; i < arr_.size(); ++i) {
                    if (i > 0) out.push_back(',');
                    arr_[i].dump_to(out);
                }
                out.push_back(']');
                break;
            }
            case Type::Object: {
                out.push_back('{');
                bool first = true;
                for (const auto& kv : obj_) {
                    if (!first) out.push_back(',');
                    first = false;
                    append_escaped(out, kv.first);
                    out.push_back(':');
                    kv.second.dump_to(out);
                }
                out.push_back('}');
                break;
            }
        }
    }

    std::string dump() const {
        std::string out;
        out.reserve(128);
        dump_to(out);
        return out;
    }

    static json parse(const char* begin, const char* end) {
        Parser p{begin, end};
        json v = p.parse_value();
        p.skip_ws();
        if (p.cur != p.end) throw parse_error("Trailing characters in JSON");
        return v;
    }

private:
    struct Parser {
        const char* cur;
        const char* end;

        void skip_ws() {
            while (cur < end && (*cur == ' ' || *cur == '\t' || *cur == '\r' || *cur == '\n')) ++cur;
        }
        char peek() const {
            if (cur >= end) throw parse_error("Unexpected end of JSON");
            return *cur;
        }
        void expect(char c) {
            if (peek() != c) throw parse_error(std::string("Expected '") + c + "'");
            ++cur;
        }

        json parse_value() {
            skip_ws();
            char c = peek();
            if (c == '{') return parse_object();
            if (c == '[') return parse_array();
            if (c == '"') return json(parse_string());
            if (c == 't') { match("true"); return json(true); }
            if (c == 'f') { match("false"); return json(false); }
            if (c == 'n') { match("null"); return json(nullptr); }
            if (c == '-' || (c >= '0' && c <= '9')) return parse_number();
            throw parse_error("Invalid JSON value");
        }

        void match(const char* lit) {
            while (*lit) {
                if (cur >= end || *cur != *lit) throw parse_error("Invalid literal");
                ++cur; ++lit;
            }
        }

        std::string parse_string() {
            expect('"');
            std::string out;
            while (cur < end) {
                char c = *cur++;
                if (c == '"') return out;
                if (c == '\\') {
                    if (cur >= end) throw parse_error("Unterminated escape");
                    char e = *cur++;
                    switch (e) {
                        case '"': out.push_back('"'); break;
                        case '\\': out.push_back('\\'); break;
                        case '/': out.push_back('/'); break;
                        case 'b': out.push_back('\b'); break;
                        case 'f': out.push_back('\f'); break;
                        case 'n': out.push_back('\n'); break;
                        case 'r': out.push_back('\r'); break;
                        case 't': out.push_back('\t'); break;
                        case 'u': {
                            if (end - cur < 4) throw parse_error("Short unicode escape");
                            unsigned code = 0;
                            for (int k = 0; k < 4; ++k) {
                                char h = cur[k];
                                code <<= 4;
                                if (h >= '0' && h <= '9') code |= (h - '0');
                                else if (h >= 'a' && h <= 'f') code |= (h - 'a' + 10);
                                else if (h >= 'A' && h <= 'F') code |= (h - 'A' + 10);
                                else throw parse_error("Bad hex digit");
                            }
                            cur += 4;
                            if (code < 0x80) {
                                out.push_back(static_cast<char>(code));
                            } else if (code < 0x800) {
                                out.push_back(static_cast<char>(0xC0 | (code >> 6)));
                                out.push_back(static_cast<char>(0x80 | (code & 0x3F)));
                            } else {
                                out.push_back(static_cast<char>(0xE0 | (code >> 12)));
                                out.push_back(static_cast<char>(0x80 | ((code >> 6) & 0x3F)));
                                out.push_back(static_cast<char>(0x80 | (code & 0x3F)));
                            }
                            break;
                        }
                        default: throw parse_error("Invalid escape");
                    }
                } else {
                    out.push_back(c);
                }
            }
            throw parse_error("Unterminated string");
        }

        json parse_number() {
            const char* start = cur;
            bool is_float = false;
            if (*cur == '-') ++cur;
            if (cur >= end || !std::isdigit(static_cast<unsigned char>(*cur)))
                throw parse_error("Invalid number");
            while (cur < end && std::isdigit(static_cast<unsigned char>(*cur))) ++cur;
            if (cur < end && *cur == '.') {
                is_float = true;
                ++cur;
                if (cur >= end || !std::isdigit(static_cast<unsigned char>(*cur)))
                    throw parse_error("Invalid fraction");
                while (cur < end && std::isdigit(static_cast<unsigned char>(*cur))) ++cur;
            }
            if (cur < end && (*cur == 'e' || *cur == 'E')) {
                is_float = true;
                ++cur;
                if (cur < end && (*cur == '+' || *cur == '-')) ++cur;
                if (cur >= end || !std::isdigit(static_cast<unsigned char>(*cur)))
                    throw parse_error("Invalid exponent");
                while (cur < end && std::isdigit(static_cast<unsigned char>(*cur))) ++cur;
            }
            std::string tok(start, cur);
            char* ep = nullptr;
            if (!is_float) {
                long long v = std::strtoll(tok.c_str(), &ep, 10);
                if (ep && *ep == '\0') return json(static_cast<int64_t>(v));
            }
            double dv = std::strtod(tok.c_str(), &ep);
            if (!ep || *ep != '\0') throw parse_error("Number conversion error");
            return json(dv);
        }

        json parse_array() {
            expect('[');
            json a = json::array();
            skip_ws();
            if (peek() == ']') { ++cur; return a; }
            for (;;) {
                a.arr_.push_back(parse_value());
                skip_ws();
                char c = peek();
                if (c == ']') { ++cur; return a; }
                expect(',');
            }
        }

        json parse_object() {
            expect('{');
            json o = json::object();
            skip_ws();
            if (peek() == '}') { ++cur; return o; }
            for (;;) {
                skip_ws();
                std::string k = parse_string();
                skip_ws();
                expect(':');
                o[k] = parse_value();
                skip_ws();
                char c = peek();
                if (c == '}') { ++cur; return o; }
                expect(',');
            }
        }
    };
};

template <>
inline int json::get<int>() const {
    if (type_ == Type::Int) return static_cast<int>(i_);
    if (type_ == Type::Float) return static_cast<int>(f_);
    throw std::runtime_error("Type is not int");
}

template <>
inline float json::get<float>() const {
    if (type_ == Type::Float) return static_cast<float>(f_);
    if (type_ == Type::Int) return static_cast<float>(i_);
    throw std::runtime_error("Type is not float");
}

template <>
inline std::string json::get<std::string>() const {
    if (type_ == Type::String) return s_;
    throw std::runtime_error("Type is not string");
}

}  // namespace mini_json
