cmake_minimum_required(VERSION 3.16)

# Platform cross-compilation option (must be evaluated before project() compiler probe)
set(BUILD_PLATFORM "x86" CACHE STRING "Target platform (x86 or arm)")
if(BUILD_PLATFORM STREQUAL "arm")
  set(CMAKE_CXX_COMPILER "aarch64-linux-gnu-g++")
endif()

project(s10_core LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_FLAGS_RELEASE "-O2 -DNDEBUG")
add_definitions(-w)
add_compile_options(-fPIC -pipe)

get_filename_component(S10_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../S10_sdk_deploy" ABSOLUTE)
set(THIRD_PARTY "${S10_SDK_DIR}/third_party")

include_directories(
  "${S10_SDK_DIR}/include/types"
  "${S10_SDK_DIR}/include/utils"
  "${S10_SDK_DIR}/interface/robot"
  "${S10_SDK_DIR}/interface/user_command"
  "${S10_SDK_DIR}/interface/network"
  "${S10_SDK_DIR}/state_machine"
  "${S10_SDK_DIR}/run_policy"
  "${THIRD_PARTY}/eigen"
  "${THIRD_PARTY}/gamepad/include"
  "${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/include"
)

# Split pure-C++ control/state-machine/hardware core into balanced Unity Build
# OBJECT groups so all cores saturate immediately in parallel with drdds codegen.
add_library(s10_core_math_obj OBJECT
  "${S10_SDK_DIR}/include/utils/basic_function.cpp"
  "${S10_SDK_DIR}/include/utils/safe_controller.cpp"
  "${S10_SDK_DIR}/state_machine/quadruped_wheel/rl_control_state.cpp"
  "${S10_SDK_DIR}/interface/robot/robot_interface.cpp"
  "${S10_SDK_DIR}/interface/robot/hardware/dds_interface.cpp"
  "${S10_SDK_DIR}/interface/robot/hardware/s10_interface.cpp"
)
set_target_properties(s10_core_math_obj PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 0)
target_compile_options(s10_core_math_obj PRIVATE -O2 -g0)

add_library(s10_core_fsm_obj OBJECT
  "${S10_SDK_DIR}/state_machine/state_machine_base.cpp"
  "${S10_SDK_DIR}/state_machine/parameters/s10_control_parameters.cpp"
  "${S10_SDK_DIR}/state_machine/quadruped_wheel/qw_state_machine.cpp"
  "${S10_SDK_DIR}/state_machine/quadruped_wheel/idle_state.cpp"
  "${S10_SDK_DIR}/state_machine/quadruped_wheel/standup_state.cpp"
  "${S10_SDK_DIR}/state_machine/quadruped_wheel/liedown_state.cpp"
  "${S10_SDK_DIR}/state_machine/quadruped_wheel/joint_damping_state.cpp"
)
set_target_properties(s10_core_fsm_obj PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 0)
target_compile_options(s10_core_fsm_obj PRIVATE -O2 -g0)

add_library(s10_core_io_obj OBJECT
  "${S10_SDK_DIR}/interface/user_command/gamepad_interface.cpp"
  "${S10_SDK_DIR}/interface/user_command/keyboard_interface.cpp"
  "${S10_SDK_DIR}/interface/network/udp_server.cpp"
)
set_target_properties(s10_core_io_obj PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 0)
target_compile_options(s10_core_io_obj PRIVATE -O0 -g0)

# Keep third_party/gamepad in its own Unity TU (avoids kHeaderSize collision with protocol_types.h)
add_library(s10_core_gamepad_obj OBJECT
  "${THIRD_PARTY}/gamepad/src/gamepad.cpp"
  "${THIRD_PARTY}/gamepad/src/retroid_gamepad.cpp"
  "${THIRD_PARTY}/gamepad/src/skydroid_gamepad.cpp"
  "${THIRD_PARTY}/gamepad/src/udp_receiver.cpp"
)
set_target_properties(s10_core_gamepad_obj PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 0)
target_compile_options(s10_core_gamepad_obj PRIVATE -O0 -g0)

add_library(s10_core STATIC
  $<TARGET_OBJECTS:s10_core_math_obj>
  $<TARGET_OBJECTS:s10_core_fsm_obj>
  $<TARGET_OBJECTS:s10_core_io_obj>
  $<TARGET_OBJECTS:s10_core_gamepad_obj>
)

install(TARGETS s10_core
  ARCHIVE DESTINATION lib
)

configure_file(
  "${CMAKE_CURRENT_SOURCE_DIR}/s10_coreConfig.cmake.in"
  "${CMAKE_CURRENT_BINARY_DIR}/s10_coreConfig.cmake"
  @ONLY
)

install(FILES "${CMAKE_CURRENT_BINARY_DIR}/s10_coreConfig.cmake"
  DESTINATION share/s10_core/cmake
)
