cmake_minimum_required(VERSION 3.16)

set(BUILD_PLATFORM "x86" CACHE STRING "Target platform (x86 or arm)")
if(BUILD_PLATFORM STREQUAL "arm" AND NOT CMAKE_CXX_COMPILER)
  set(CMAKE_CXX_COMPILER "aarch64-linux-gnu-g++")
endif()

project(s10_sdk_deploy LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_OPTIMIZE_DEPENDENCIES ON)
set(CMAKE_INSTALL_MESSAGE LAZY)

add_definitions(-w)
add_compile_options(-fPIC -pipe)

find_program(S10_FAST_LINKER NAMES ld.lld lld ld.gold)
if(S10_FAST_LINKER)
  if(S10_FAST_LINKER MATCHES "lld")
    add_link_options(-fuse-ld=lld)
  elseif(S10_FAST_LINKER MATCHES "gold")
    add_link_options(-fuse-ld=gold)
  endif()
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(drdds REQUIRED)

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
  ${THIRD_PARTY}/gamepad/include
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/include
)

add_subdirectory(interface)
set_source_files_properties(
  "${THIRD_PARTY}/gamepad/src/gamepad.cpp"
  "${THIRD_PARTY}/gamepad/src/retroid_gamepad.cpp"
  "${THIRD_PARTY}/gamepad/src/skydroid_gamepad.cpp"
  "${THIRD_PARTY}/gamepad/src/udp_receiver.cpp"
  PROPERTIES UNITY_GROUP "gamepad_sdk"
)

set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -Wl,--disable-new-dtags")
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)
set(CMAKE_INSTALL_RPATH
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/
  ../lib/onnxruntime/
)

# Zero serial target barriers: ALL TUs (including gamepad SDK) compile in one flat parallel wave!
# kp/kd isolated in run_policy/s10_policy_params.cpp (0.05s incremental compile at -O3).
add_executable(rl_deploy
  interface/user_command/gamepad_interface.cpp
  interface/robot/hardware/dds_endpoints.cpp
  interface/robot/robot_interface.cpp
  interface/robot/hardware/dds_s10_interface.cpp
  state_machine/state_machine_base.cpp
  main.cpp
  run_policy/s10_policy_runner.cpp
  state_machine/quadruped_wheel/qw_state_machine.cpp
  interface/user_command/dds_command_interface.cpp
  state_machine/parameters/s10_control_parameters.cpp
  run_policy/s10_policy_params.cpp
)

set_target_properties(rl_deploy PROPERTIES
  UNITY_BUILD ON
  UNITY_BUILD_MODE GROUP
)

# Core 1: nlohmann/json (GamepadInterface)
set_source_files_properties(
  interface/user_command/gamepad_interface.cpp
  PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON
)

# Core 2: rclcpp Generic pub/sub + Serialization for all 6 ROS 2 topics
set_source_files_properties(
  interface/robot/hardware/dds_endpoints.cpp
  PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON
)

# Core 3: rclcpp node/executor + main
set_source_files_properties(
  interface/robot/robot_interface.cpp
  state_machine/state_machine_base.cpp
  main.cpp
  PROPERTIES UNITY_GROUP "ros_runtime"
)

# Core 4: DdsInterface + S10Interface
set_source_files_properties(
  interface/robot/hardware/dds_s10_interface.cpp
  PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON
)

# Core 5: ONNXRuntime C++ API + S10PolicyRunner
set_source_files_properties(
  run_policy/s10_policy_runner.cpp
  PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON
)

# Core 6: QwStateMachine + FSM states
set_source_files_properties(
  state_machine/quadruped_wheel/qw_state_machine.cpp
  PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON
)

# Core 7: DdsCommandInterface + S10 ControlParameters
set_source_files_properties(
  interface/user_command/dds_command_interface.cpp
  state_machine/parameters/s10_control_parameters.cpp
  PROPERTIES UNITY_GROUP "cmd_params"
)

# Standalone: kp/kd policy params — 0.05s incremental rebuild!
set_source_files_properties(
  run_policy/s10_policy_params.cpp
  PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON
)

add_library(onnxruntime SHARED IMPORTED)
set_target_properties(onnxruntime PROPERTIES
  IMPORTED_LOCATION "${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/libonnxruntime.so"
)

ament_target_dependencies(rl_deploy rclcpp std_msgs drdds)

target_link_libraries(rl_deploy
  interface
  onnxruntime
  -lpthread
  -lm
  -lrt
  -ldl
  -lstdc++
)

install(TARGETS rl_deploy DESTINATION lib/${PROJECT_NAME})

ament_package()
