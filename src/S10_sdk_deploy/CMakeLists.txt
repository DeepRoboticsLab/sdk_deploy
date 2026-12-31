cmake_minimum_required(VERSION 3.10)

project(s10_sdk_deploy LANGUAGES CXX)

# 设置C++标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 默认构建类型
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
# 警告忽略和编译选项
add_definitions(-w)
add_compile_options(-fPIC)

# 配置选项
set(BUILD_PLATFORM "x86" CACHE STRING "Target platform (x86 or arm)")

if(BUILD_PLATFORM STREQUAL "arm")
  set(CMAKE_C_COMPILER "aarch64-linux-gnu-gcc")
  set(CMAKE_CXX_COMPILER "aarch64-linux-gnu-g++") 
endif()

# 查找依赖包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl REQUIRED)
find_package(rosidl_typesupport_cpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(drdds REQUIRED)
find_package(jsoncpp CONFIG REQUIRED)

set(THIRD_PARTY ${CMAKE_CURRENT_SOURCE_DIR}/third_party)

include_directories(
  include/types
  include/utils
  interface/robot
  interface/user_command
  interface/network
  state_machine
  run_policy
  ${THIRD_PARTY}/eigen/
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/include
)

# 子目录
# The optional standalone gamepad SDK is independent of S10's UDP server.
add_subdirectory(interface EXCLUDE_FROM_ALL)

# 运行时路径设置
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -Wl,--disable-new-dtags")
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)


set(CMAKE_INSTALL_RPATH 
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/
  ../lib/onnxruntime/
)

add_executable(rl_deploy
  main.cpp
  interface/robot/ros_node.cpp
  state_machine/quadruped_wheel/posture_states.cpp
  interface/user_command/gamepad.cpp
  run_policy/s10_policy_runner.cpp
  interface/robot/hardware/s10_interface.cpp
  interface/user_command/command_sources.cpp
  state_machine/parameters/s10_control_parameters.cpp
  run_policy/policy_gains.cpp
)

add_library(onnxruntime SHARED IMPORTED)
set_target_properties(onnxruntime PROPERTIES
  IMPORTED_LOCATION "${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/libonnxruntime.so")

ament_target_dependencies(rl_deploy rclcpp rcl rosidl_typesupport_cpp std_msgs drdds)
target_link_libraries(rl_deploy jsoncpp_lib onnxruntime pthread m rt dl)

# A gain edit can relink in the same second. CMake 3.22 may then
# consider a stale executable up to date based on its coarse timestamp.
install(CODE [[
  set(_previous_install_always "$ENV{CMAKE_INSTALL_ALWAYS}")
  set(ENV{CMAKE_INSTALL_ALWAYS} 1)
]])
install(TARGETS rl_deploy
  DESTINATION lib/${PROJECT_NAME}
)

install(CODE [[
  set(ENV{CMAKE_INSTALL_ALWAYS} "${_previous_install_always}")
  unset(_previous_install_always)
]])

ament_package()
