#include "gamepad_json.h"
#include <iomanip>
#include <iostream>
#include <string>
static std::string Hex(const std::string& s) {
  const char* d="0123456789abcdef"; std::string r;
  for(unsigned char c:s){r+=d[c>>4];r+=d[c&15];} return r;
}
int main() {
  std::string line;
  while(std::getline(std::cin,line)) {
    std::string bytes; for(size_t i=0;i+1<line.size();i+=2)bytes.push_back(static_cast<char>(std::stoul(line.substr(i,2),nullptr,16)));
    gamepad_json::Packet p; bool ok=gamepad_json::Parse(bytes.data(),static_cast<int>(bytes.size()),p);
    std::cout<<ok;
    if(ok){
      std::cout<<'|'<<p.type<<'|'<<p.command<<'|'<<gamepad_json::HasKeyList(p);
      std::vector<std::string> keys;
      try{bool k=gamepad_json::ReadKeys(p,keys); std::cout<<"|K"<<k;}
      catch(const std::exception&e){std::cout<<"|E"<<Hex(e.what());}
      for(const auto& k:keys)std::cout<<':'<<Hex(k);
      float x=.125f,y=.25f,z=.5f;int a=gamepad_json::ReadAxes(p,x,y,z);
      std::cout<<'|'<<a<<'|'<<std::hexfloat<<x<<','<<y<<','<<z;
    }
    std::cout<<'\n';
  }
}
