#include "native_json_handler.h"
#include "native_json_reader_split.hpp"
namespace gamepad_json {
using namespace detail;
bool Parse(const char *data,int length,Packet &packet) {
  if(!data || length<=0)return false;
  if(static_cast<unsigned char>(data[0])==0xef &&
      (length<3 || static_cast<unsigned char>(data[1])!=0xbb ||
       static_cast<unsigned char>(data[2])!=0xbf))return false;
  try {
    auto parsed=std::make_shared<Items>();Handler handler(*parsed);
    Reader reader(data,static_cast<std::size_t>(length),handler);
    if(!reader.Parse()) {
      std::cerr<<"JSON Parse Error: invalid JSON"<<std::endl;
      return false;
    }
    if(handler.patrol==Kind::Missing)throw std::runtime_error("No PatrolDevice");
    if(handler.patrol!=Kind::Object)throw std::runtime_error("PatrolDevice not object");
    if(handler.items_kind==Kind::Missing)throw std::runtime_error("No Items");
    if(!handler.type.present || !handler.command.present)throw std::runtime_error("No Type/Command");
    if(!handler.type.integer || !handler.command.integer)throw std::runtime_error("Type/Command not Int");
    packet.type=handler.type.value;packet.command=handler.command.value;packet.items=std::move(parsed);
    return true;
  } catch(const std::exception &e) { std::cerr<<"JSON Logic Error: "<<e.what()<<std::endl; }
  return false;
}
bool HasKeyList(const Packet &packet) { return packet.items->has_keys; }
bool ReadKeys(const Packet &packet,std::vector<std::string> &keys) {
  if(!packet.items->has_keys || !packet.items->keys_array)return false;
  for(const auto &key:packet.items->keys) {
    if(key.kind!=Kind::String)
      throw std::runtime_error(std::string("[json.exception.type_error.302] type must be string, but is ")+TypeName(key.kind));
    keys.push_back(key.value);
  }
  return true;
}
int ReadAxes(const Packet &packet,float &x,float &y,float &yaw) {
  const auto &items=*packet.items;
  if(!items.x.present || !items.y.present)return 2;
  if(items.x.number)x=items.x.value;
  if(items.y.number)y=items.y.value;
  if(items.yaw.number)yaw=items.yaw.value;
  return 0;
}
}
