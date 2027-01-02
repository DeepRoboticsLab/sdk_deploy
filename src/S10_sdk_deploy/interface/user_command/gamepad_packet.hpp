#pragma once
#include <cstddef>
#include <string>
#include <utility>
#include <vector>
#include "json.hpp"

// Project only the paths consumed by GamepadInterface. The JSON library
// validates every token, including ignored values and deeply nested arrays.
struct GamepadPacket {
    using Json = nlohmann::json;
    using Kind = Json::value_t;
    struct Value {
        Kind kind = Kind::discarded;  // missing, distinct from JSON null
        Json::number_integer_t i = 0;
        Json::number_unsigned_t u = 0;
        Json::number_float_t f = 0;
        bool present() const { return kind != Kind::discarded; }
        bool integer() const { return kind == Kind::number_integer || kind == Kind::number_unsigned; }
        bool number() const { return integer() || kind == Kind::number_float; }

        // Match get<T>() conversion from the original numeric type. In
        // particular, preserve uint64_t inputs without rounding via double.
        template<class T>
        T get() const {
            if (kind == Kind::number_integer) return static_cast<T>(i);
            if (kind == Kind::number_unsigned) return static_cast<T>(u);
            return static_cast<T>(f);
        }
    };
    struct KeyList {
        bool array = false;
        std::vector<std::string> names;
        const char* bad_type = nullptr;
    };
    struct Items {
        bool present = false;
        Value x, y, yaw;
        KeyList keys;
    };
    struct Device {
        Kind kind = Kind::discarded;
        Value type, command;
        Items items;
    } device;

    bool read(const char* first, const char* last) {
#if NLOHMANN_JSON_VERSION_MAJOR == 3 && NLOHMANN_JSON_VERSION_MINOR == 11 && NLOHMANN_JSON_VERSION_PATCH == 3
        auto input = nlohmann::detail::input_adapter(first, last);
        nlohmann::detail::parser<Json, decltype(input)> parser(std::move(input));
        return parser.sax_parse(this, true);
#else
        return Json::sax_parse(first, last, this, Json::input_format_t::json, true);
#endif
    }

    bool null() { return consume({Kind::null}); }
    bool boolean(bool) { return consume({Kind::boolean}); }
    bool number_integer(Json::number_integer_t v) { return consume({Kind::number_integer, v}); }
    bool number_unsigned(Json::number_unsigned_t v) { return consume({Kind::number_unsigned, 0, v}); }
    bool number_float(Json::number_float_t v, const std::string&) { return consume({Kind::number_float, 0, 0, v}); }
    bool string(std::string& text) { return consume({Kind::string}, &text); }
    bool binary(Json::binary_t&) { return false; }  // JSON text has no binary tokens
    bool start_object(std::size_t) { return consume({Kind::object}); }
    bool start_array(std::size_t) { return consume({Kind::array}); }
    bool end_object() { --depth; return true; }
    bool end_array() { --depth; return true; }
    template<class Exception>
    bool parse_error(std::size_t, const std::string&, const Exception& e) { throw e; }

    bool key(std::string& name) {
        pending = Field::ignore;
        if (parent() == Field::root && name == "PatrolDevice") {
            pending = Field::device;
        } else if (parent() == Field::device) {
            if (name == "Type") pending = Field::type;
            if (name == "Command") pending = Field::command;
            if (name == "Items") pending = Field::items;
        } else if (parent() == Field::items) {
            if (name == "X") pending = Field::x;
            if (name == "Y") pending = Field::y;
            if (name == "Yaw") pending = Field::yaw;
            if (name == "KeyList") pending = Field::keys;
        }
        return true;
    }

private:
    enum class Field { ignore, root, device, type, command, items, x, y, yaw, keys };
    Field pending = Field::root;
    // At most four containers can be relevant: root, device, items, keys.
    // Track deeper nesting with a counter only, without truncating input.
    Field path[5]{};
    std::size_t depth = 0;
    Field parent() const { return depth < 5 ? path[depth] : Field::ignore; }

    bool consume(const Value& value, std::string* text = nullptr) {
        const Field field = std::exchange(pending, Field::ignore);
        auto& items = device.items;
        auto& keys = items.keys;
        if (parent() == Field::keys && !keys.bad_type) {
            // A non-string element raises type_error during key dispatch only.
            // A later duplicate can still replace this list before dispatch.
            if (text) keys.names.emplace_back(std::move(*text));
            else if (value.kind == Kind::object) keys.bad_type = "object";
            else if (value.kind == Kind::array) keys.bad_type = "array";
            else if (value.kind == Kind::boolean) keys.bad_type = "boolean";
            else if (value.kind == Kind::null) keys.bad_type = "null";
            else keys.bad_type = "number";
        }
        // Assignment of a duplicate object member replaces its entire subtree.
        switch (field) {
            case Field::device: device = {}; device.kind = value.kind; break;
            case Field::items: items = {}; items.present = true; break;
            case Field::keys: keys = {}; keys.array = value.kind == Kind::array; break;
            case Field::type: device.type = value; break;
            case Field::command: device.command = value; break;
            case Field::x: items.x = value; break;
            case Field::y: items.y = value; break;
            case Field::yaw: items.yaw = value; break;
            default: break;
        }
        if (value.kind == Kind::object || value.kind == Kind::array) {
            const bool expected = field == Field::keys ? value.kind == Kind::array : value.kind == Kind::object;
            if (++depth < 5) path[depth] = expected ? field : Field::ignore;
        }
        return true;
    }
};
