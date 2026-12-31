cmake_minimum_required(VERSION 3.10)
project(s10_control LANGUAGES CXX)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(BUILD_PLATFORM "x86" CACHE STRING "Target platform (x86 or arm)")
find_package(ament_cmake REQUIRED)
find_package(jsoncpp CONFIG REQUIRED)
set(root ${CMAKE_CURRENT_SOURCE_DIR}/..)
set(THIRD_PARTY ${root}/third_party)
include_directories(
  ${root}/include/types ${root}/include/utils
  ${root}/interface/robot ${root}/interface/user_command ${root}/interface/network
  ${root}/state_machine ${root}/run_policy
  ${THIRD_PARTY}/eigen ${THIRD_PARTY}/gamepad/include
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/include)
add_compile_options(-w -fPIC)
add_library(s10_control STATIC
  ${root}/main.cpp policy.cpp gamepad.cpp hardware.cpp
  ${root}/state_machine/parameters/s10_control_parameters.cpp)
target_link_libraries(s10_control PRIVATE jsoncpp_lib)
add_subdirectory(${root}/interface interface)
install(TARGETS s10_control interface ARCHIVE DESTINATION lib)
ament_export_libraries(s10_control interface)

if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.18")
  set_target_properties(s10_control PROPERTIES UNITY_BUILD ON UNITY_BUILD_MODE GROUP)
  set_source_files_properties(hardware.cpp gamepad.cpp ${root}/state_machine/parameters/s10_control_parameters.cpp
    PROPERTIES UNITY_GROUP hardware)
  set_target_properties(interface PROPERTIES UNITY_BUILD ON)
endif()

ament_package()
