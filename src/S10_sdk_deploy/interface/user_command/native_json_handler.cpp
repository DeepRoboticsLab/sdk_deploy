#include "native_json_handler.h"
namespace gamepad_json { namespace detail {
Role Handler::Value(Kind kind,bool integer,int number,float axis,
             const char *text,std::size_t length) {
    if(!root_started) {
      root_started=true;
      return kind==Kind::Object ? Role::Root : Role::Other;
    }
    if(stack.empty())return Role::Other;
    const Frame &parent=stack.back();
    if(parent.role==Role::Root && parent.key==Field::Patrol) {
      patrol=kind; items_kind=Kind::Missing;
      type=Integer{};command=Integer{};items=Items{};
      return kind==Kind::Object ? Role::Patrol : Role::Other;
    }
    if(parent.role==Role::Patrol) {
      if(parent.key==Field::Items) {
        items_kind=kind;items=Items{};
        return kind==Kind::Object ? Role::Items : Role::Other;
      }
      if(parent.key==Field::Type)type={true,integer,number};
      if(parent.key==Field::Command)command={true,integer,number};
    }
    if(parent.role==Role::Items) {
      Axis *target=nullptr;
      if(parent.key==Field::X)target=&items.x;
      if(parent.key==Field::Y)target=&items.y;
      if(parent.key==Field::Yaw)target=&items.yaw;
      if(target)*target={true,kind==Kind::Number,axis};
      if(parent.key==Field::KeyList) {
        items.has_keys=true;items.keys_array=kind==Kind::Array;items.keys.clear();
        return kind==Kind::Array ? Role::Keys : Role::Other;
      }
    }
    if(parent.role==Role::Keys) {
      items.keys.push_back({kind,kind==Kind::String ? std::string(text,length):std::string()});
    }
    return Role::Other;
  }
}}
