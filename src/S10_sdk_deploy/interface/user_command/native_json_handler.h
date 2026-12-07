#pragma once
#include "gamepad_json.h"
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <stdexcept>

namespace gamepad_json {
enum class Kind { Missing, Null, Boolean, Number, String, Object, Array };
struct Axis { bool present=false, number=false; float value=0; };
struct KeyValue { Kind kind; std::string value; };
struct Items {
  Axis x,y,yaw;
  bool has_keys=false, keys_array=false;
  std::vector<KeyValue> keys;
};
namespace detail {
enum class Field { Other, Patrol, Items, Type, Command, X, Y, Yaw, KeyList };
enum class Role { Other, Root, Patrol, Items, Keys };
struct Frame { Role role; Field key=Field::Other; };
struct Integer { bool present=false, integer=false; int value=0; };

struct Handler {
  explicit Handler(Items &items):items(items) {}
  Items &items;
  Kind patrol=Kind::Missing, items_kind=Kind::Missing;
  Integer type,command;
  std::vector<Frame> stack;
  bool root_started=false;

Role Value(Kind kind,bool integer=false,int number=0,float axis=0,
             const char *text=nullptr,std::size_t length=0);
  bool Null() { Value(Kind::Null);return true; }
  bool Bool(bool) { Value(Kind::Boolean);return true; }
  bool Int(int v) { Value(Kind::Number,true,v,static_cast<float>(v));return true; }
  bool Uint(unsigned v) { Value(Kind::Number,true,static_cast<int>(v),static_cast<float>(v));return true; }
  bool Int64(int64_t v) { Value(Kind::Number,true,static_cast<int>(v),static_cast<float>(v));return true; }
  bool Uint64(uint64_t v) { Value(Kind::Number,true,static_cast<int>(v),static_cast<float>(v));return true; }
  bool Double(double v) { Value(Kind::Number,false,0,static_cast<float>(v));return true; }
  bool String(const char *s,std::size_t n,bool) { Value(Kind::String,false,0,0,s,n);return true; }
  bool Key(const char *s,std::size_t n,bool) {
    Field key=Field::Other;
    const auto equal=[&](const char *literal){return std::strlen(literal)==n && std::memcmp(s,literal,n)==0;};
    if(equal("PatrolDevice"))key=Field::Patrol;
    else if(equal("Items"))key=Field::Items;
    else if(equal("Type"))key=Field::Type;
    else if(equal("Command"))key=Field::Command;
    else if(equal("X"))key=Field::X;
    else if(equal("Y"))key=Field::Y;
    else if(equal("Yaw"))key=Field::Yaw;
    else if(equal("KeyList"))key=Field::KeyList;
    stack.back().key=key;return true;
  }
  bool StartObject() { const Role r=Value(Kind::Object);stack.push_back({r});return true; }
  bool EndObject(std::size_t) { stack.pop_back();return true; }
  bool StartArray() { const Role r=Value(Kind::Array);stack.push_back({r});return true; }
  bool EndArray(std::size_t) { stack.pop_back();return true; }
};
inline const char *TypeName(Kind kind) {
  if(kind==Kind::Number)return "number";
  if(kind==Kind::Boolean)return "boolean";
  if(kind==Kind::Array)return "array";
  if(kind==Kind::Object)return "object";
  return "null";
}
}
}
