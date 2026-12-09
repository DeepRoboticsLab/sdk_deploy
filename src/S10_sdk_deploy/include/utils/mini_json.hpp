#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace mini_json {

class ParseError final : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

class Value {
public:
    using Array = std::vector<Value>;
    using Object = std::map<std::string, Value>;

    Value() = default;
    Value(bool value) : kind_(Kind::Boolean), boolean_(value) {}
    Value(int value) : kind_(Kind::Signed), signed_(value) {}
    Value(int64_t value) : kind_(Kind::Signed), signed_(value) {}
    Value(uint64_t value) : kind_(Kind::Unsigned), unsigned_(value) {}
    Value(double value) : kind_(Kind::Floating), floating_(value) {}
    Value(const char* value) : kind_(Kind::String), string_(value) {}
    Value(std::string value) : kind_(Kind::String), string_(std::move(value)) {}
    Value(Array value) : kind_(Kind::Array), array_(std::move(value)) {}
    Value(Object value) : kind_(Kind::Object), object_(std::move(value)) {}

    bool is_null() const noexcept { return kind_ == Kind::Null; }
    bool is_bool() const noexcept { return kind_ == Kind::Boolean; }
    bool is_number() const noexcept {
        return kind_ == Kind::Signed || kind_ == Kind::Unsigned || kind_ == Kind::Floating;
    }
    bool is_integer() const noexcept { return kind_ == Kind::Signed || kind_ == Kind::Unsigned; }
    bool is_string() const noexcept { return kind_ == Kind::String; }
    bool is_array() const noexcept { return kind_ == Kind::Array; }
    bool is_object() const noexcept { return kind_ == Kind::Object; }

    bool contains(const std::string& key) const;
    std::size_t size() const;

    const Value& at(const std::string& key) const;
    Value& operator[](const std::string& key);
    const Value& operator[](const std::string& key) const;
    const Value& operator[](std::size_t index) const;

    int as_int() const;
    float as_float() const;
    const std::string& as_string() const;

    std::string dump() const;

    // Parses exactly [first, last), including its terminating boundary check.
    static Value parse(const char* first, const char* last);

private:
    enum class Kind { Null, Boolean, Signed, Unsigned, Floating, String, Array, Object };

    Kind kind_ = Kind::Null;
    bool boolean_ = false;
    int64_t signed_ = 0;
    uint64_t unsigned_ = 0;
    double floating_ = 0.0;
    std::string string_;
    Array array_;
    Object object_;

    void dump_to(std::string& output) const;
};

}  // namespace mini_json
