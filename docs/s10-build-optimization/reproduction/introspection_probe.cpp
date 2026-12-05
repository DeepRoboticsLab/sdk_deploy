#include <rosidl_typesupport_introspection_cpp/message_introspection.hpp>
#include <rosidl_typesupport_introspection_cpp/service_introspection.hpp>
#include <rosidl_runtime_c/message_type_support_struct.h>
#include <rosidl_runtime_c/service_type_support_struct.h>
#include <dlfcn.h>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace rosidl_typesupport_introspection_cpp;
void Inspect(const MessageMembers *m, int depth=0) {
  if (!m || !m->init_function || !m->fini_function || depth>8) throw std::runtime_error("invalid metadata");
  std::cout << m->message_namespace_ << ':' << m->message_name_ << ':' << m->member_count_ << ':' << m->size_of_ << '\n';
  for(unsigned i=0;i<m->member_count_;++i) {
    const auto &f=m->members_[i];
    std::cout << f.name_ << ':' << int(f.type_id_) << ':' << f.string_upper_bound_ << ':'
      << f.is_array_ << ':' << f.array_size_ << ':' << f.is_upper_bound_ << ':' << f.offset_ << ':'
      << bool(f.size_function) << bool(f.get_const_function) << bool(f.get_function)
      << bool(f.fetch_function) << bool(f.assign_function) << bool(f.resize_function) << '\n';
    if(f.members_) Inspect(static_cast<const MessageMembers *>(f.members_->data),depth+1);
  }
}
int main(int argc,char **argv) {
  if(argc<3)return 2;
  auto handle=dlopen(argv[1],RTLD_NOW|RTLD_LOCAL);
  if(!handle)throw std::runtime_error(dlerror());
  for(int i=2;i<argc;++i) {
    std::string name=argv[i];
    const auto group=name.find("_Request")!=std::string::npos || name.find("_Response")!=std::string::npos ? "srv" : "msg";
    auto symbol="rosidl_typesupport_introspection_cpp__get_message_type_support_handle__drdds__"+std::string(group)+"__"+name;
    auto fn=reinterpret_cast<const rosidl_message_type_support_t *(*)()>(dlsym(handle,symbol.c_str()));
    if(!fn)throw std::runtime_error(symbol);
    Inspect(static_cast<const MessageMembers *>(fn()->data));
  }
  auto service=reinterpret_cast<const rosidl_service_type_support_t *(*)()>(dlsym(handle,
    "rosidl_typesupport_introspection_cpp__get_service_type_support_handle__drdds__srv__StdSrvInt32"));
  if(!service)throw std::runtime_error("service missing");
  auto members=static_cast<const ServiceMembers *>(service()->data);
  std::cout << members->service_namespace_ << ':' << members->service_name_ << '\n';
  Inspect(members->request_members_);Inspect(members->response_members_);
  dlclose(handle);
}
