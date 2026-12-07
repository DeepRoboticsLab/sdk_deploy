#pragma once
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <limits>
#include <locale.h>
#include <stdexcept>
#include <string>
#include <vector>

namespace gamepad_json {
namespace {
using detail::Handler;
// Non-template JSON reader for the existing private packet handler. Validate
// the entire input, including ignored values, and preserve decoded byte strings.
class Reader {
  enum State { ObjectFirst, ObjectKey, ObjectValue, ObjectComma,
               ArrayFirst, ArrayValue, ArrayComma };
  struct Frame { State state; };
  const char *at_,*end_;
  Handler &handler_;
  std::vector<Frame> frames_;
  void Space() {
    while(at_<end_ && (*at_==' ' || *at_=='\t' || *at_=='\r' || *at_=='\n'))++at_;
  }
  bool Take(char c) { if(at_==end_ || *at_!=c)return false;++at_;return true; }
  static int Hex(unsigned char c) {
    if(c>='0' && c<='9')return c-'0';
    if(c>='a' && c<='f')return c-'a'+10;
    if(c>='A' && c<='F')return c-'A'+10;
    return -1;
  }
  bool Unit(unsigned &value) {
    if(end_-at_<4)return false;
    value=0;
    for(int i=0;i<4;++i) {const int h=Hex(*at_++);if(h<0)return false;value=value*16+h;}
    return true;
  }
  static void Encode(unsigned cp,std::string &s) {
    if(cp<0x80)s.push_back(static_cast<char>(cp));
    else if(cp<0x800) {s.push_back(static_cast<char>(0xc0|(cp>>6)));s.push_back(static_cast<char>(0x80|(cp&63)));}
    else if(cp<0x10000) {s.push_back(static_cast<char>(0xe0|(cp>>12)));s.push_back(static_cast<char>(0x80|((cp>>6)&63)));s.push_back(static_cast<char>(0x80|(cp&63)));}
    else {s.push_back(static_cast<char>(0xf0|(cp>>18)));s.push_back(static_cast<char>(0x80|((cp>>12)&63)));s.push_back(static_cast<char>(0x80|((cp>>6)&63)));s.push_back(static_cast<char>(0x80|(cp&63)));}
  }
  bool String(std::string &s) {
    if(!Take('"'))return false;
    while(at_<end_) {
      const unsigned char c=*at_++;
      if(c=='"')return true;
      if(c<0x20)return false;
      if(c=='\\') {
        if(at_==end_)return false;
        switch(*at_++) {
          case '"':s.push_back('"');break;
          case '\\':s.push_back('\\');break;
          case '/':s.push_back('/');break;
          case 'b':s.push_back('\b');break;
          case 'f':s.push_back('\f');break;
          case 'n':s.push_back('\n');break;
          case 'r':s.push_back('\r');break;
          case 't':s.push_back('\t');break;
          case 'u': {
            unsigned cp;
            if(!Unit(cp))return false;
            if(cp>=0xd800 && cp<=0xdbff) {
              if(!Take('\\') || !Take('u'))return false;
              unsigned low;if(!Unit(low) || low<0xdc00 || low>0xdfff)return false;
              cp=0x10000+((cp-0xd800)<<10)+(low-0xdc00);
            } else if(cp>=0xdc00 && cp<=0xdfff)return false;
            Encode(cp,s);break;
          }
          default:return false;
        }
      } else if(c<0x80) s.push_back(static_cast<char>(c));
      else {
        int continuation;
        unsigned char minimum=0x80,maximum=0xbf;
        if(c>=0xc2 && c<=0xdf)continuation=1;
        else if(c>=0xe0 && c<=0xef) {
          continuation=2;
          if(c==0xe0)minimum=0xa0;
          if(c==0xed)maximum=0x9f;
        } else if(c>=0xf0 && c<=0xf4) {
          continuation=3;
          if(c==0xf0)minimum=0x90;
          if(c==0xf4)maximum=0x8f;
        } else return false;
        if(end_-at_<continuation)return false;
        const unsigned char second=*at_;
        if(second<minimum || second>maximum)return false;
        s.push_back(static_cast<char>(c));
        for(int i=0;i<continuation;++i) {
          const unsigned char next=*at_++;
          if(next<0x80 || next>0xbf)return false;
          s.push_back(static_cast<char>(next));
        }
      }
    }
    return false;
  }
  static bool Digit(char c) { return c>='0' && c<='9'; }
  bool Number() {
    const char *start=at_;
    const bool negative=Take('-');
    if(at_==end_)return false;
    const char *digits=at_;
    if(*at_=='0')++at_;
    else {
      if(*at_<'1' || *at_>'9')return false;
      do {++at_;}while(at_<end_ && Digit(*at_));
    }
    const char *integer_end=at_;
    bool integer=true;
    if(at_<end_ && *at_=='.') {
      integer=false;++at_;
      if(at_==end_ || !Digit(*at_))return false;
      do {++at_;}while(at_<end_ && Digit(*at_));
    }
    if(at_<end_ && (*at_=='e' || *at_=='E')) {
      integer=false;++at_;
      if(at_<end_ && (*at_=='+' || *at_=='-'))++at_;
      if(at_==end_ || !Digit(*at_))return false;
      do {++at_;}while(at_<end_ && Digit(*at_));
    }
    if(integer) {
      uint64_t magnitude=0;
      for(const char *p=digits;p<integer_end;++p) {
        const unsigned digit=*p-'0';
        if(magnitude>(std::numeric_limits<uint64_t>::max()-digit)/10) {integer=false;break;}
        magnitude=magnitude*10+digit;
      }
      if(integer && !negative)return handler_.Uint64(magnitude);
      if(integer && magnitude<=(uint64_t(1)<<63)) {
        const int64_t value=magnitude==(uint64_t(1)<<63) ? std::numeric_limits<int64_t>::min() : -static_cast<int64_t>(magnitude);
        return handler_.Int64(value);
      }
    }
    struct NumericLocale {
      locale_t value;
      NumericLocale():value(newlocale(LC_NUMERIC_MASK,"C",nullptr)) {
        if(!value)throw std::runtime_error("JSON numeric locale initialization failed");
      }
      ~NumericLocale() {freelocale(value);}
    };
    const int saved_errno=errno;
    static const NumericLocale locale;
    const std::string text(start,at_);
    char *finish=nullptr;
    const double value=strtod_l(text.c_str(),&finish,locale.value);
    errno=saved_errno;
    if(finish!=text.c_str()+text.size() || !std::isfinite(value))return false;
    return handler_.Double(value);
  }
  bool Literal(const char *text,std::size_t n) {
    if(static_cast<std::size_t>(end_-at_)<n || std::memcmp(at_,text,n)!=0)return false;
    at_+=n;return true;
  }
  bool Value() {
    Space();if(at_==end_)return false;
    switch(*at_) {
      case '{':++at_;handler_.StartObject();frames_.push_back({ObjectFirst});return true;
      case '[':++at_;handler_.StartArray();frames_.push_back({ArrayFirst});return true;
      case '"': {std::string s;if(!String(s))return false;return handler_.String(s.data(),s.size(),true);}
      case 'n':return Literal("null",4) && handler_.Null();
      case 't':return Literal("true",4) && handler_.Bool(true);
      case 'f':return Literal("false",5) && handler_.Bool(false);
      default:return Number();
    }
  }
 public:
  Reader(const char *data,std::size_t length,Handler &handler):at_(data),end_(data+length),handler_(handler) {
    if(const void *zero=std::memchr(data,0,length))end_=static_cast<const char *>(zero);
    if(end_-at_>=3 && static_cast<unsigned char>(at_[0])==0xef &&
       static_cast<unsigned char>(at_[1])==0xbb && static_cast<unsigned char>(at_[2])==0xbf)at_+=3;
  }
  bool Parse() {
    if(!Value())return false;
    while(!frames_.empty()) {
      Space();if(at_==end_)return false;
      const State state=frames_.back().state;
      if(state==ObjectFirst || state==ObjectKey) {
        if(state==ObjectFirst && Take('}')) {frames_.pop_back();handler_.EndObject(0);continue;}
        std::string key;
        if(!String(key))return false;
        handler_.Key(key.data(),key.size(),true);Space();
        if(!Take(':'))return false;
        frames_.back().state=ObjectValue;
      } else if(state==ObjectValue) {
        frames_.back().state=ObjectComma;if(!Value())return false;
      } else if(state==ObjectComma) {
        if(Take(','))frames_.back().state=ObjectKey;
        else if(Take('}')) {frames_.pop_back();handler_.EndObject(0);}
        else return false;
      } else if(state==ArrayFirst || state==ArrayValue) {
        if(state==ArrayFirst && Take(']')) {frames_.pop_back();handler_.EndArray(0);continue;}
        frames_.back().state=ArrayComma;if(!Value())return false;
      } else {
        if(Take(','))frames_.back().state=ArrayValue;
        else if(Take(']')) {frames_.pop_back();handler_.EndArray(0);}
        else return false;
      }
    }
    Space();return at_==end_;
  }
};
}
}
