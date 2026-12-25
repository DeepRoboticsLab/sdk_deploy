cmake_minimum_required(VERSION 3.10)

# Build complete interface library: user_command (with nlohmann/json.hpp isolated via Pimpl)
# and full third_party/gamepad SDK sources.
set(USER_COMMAND_SRC
  user_command/gamepad_interface.cpp
)

set(GAMEPAD_SDK_PATH "${THIRD_PARTY}/gamepad")
file(GLOB_RECURSE GAMEPAD_SDK_SRC "${GAMEPAD_SDK_PATH}/src/*.cpp")

add_library(interface STATIC ${USER_COMMAND_SRC} ${GAMEPAD_SDK_SRC})

target_compile_features(interface PUBLIC cxx_std_17)
target_compile_options(interface PRIVATE -w -fPIC)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(interface PRIVATE -pipe)
endif()

target_include_directories(interface
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/robot
    ${CMAKE_CURRENT_SOURCE_DIR}/user_command
    ${CMAKE_CURRENT_SOURCE_DIR}/network
    ${GAMEPAD_SDK_PATH}/include
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/types
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/utils
    ${THIRD_PARTY}/eigen
)

target_link_libraries(interface PUBLIC pthread m rt dl)

# Share precompiled STL headers across all 5 TUs in interface (CMake >= 3.16).
# Keep UNITY_BUILD OFF because custom_types.h and third_party/gamepad/include/gamepad_keys.h
# both define kHeaderSize.
if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.16)
  set_target_properties(interface PROPERTIES UNITY_BUILD OFF)
  if(S10_ENABLE_PCH)
    target_precompile_headers(interface PRIVATE
      <iostream>
      <vector>
      <string>
      <memory>
      <chrono>
      <functional>
    )
    message(STATUS "[s10_sdk_deploy/interface] PCH enabled")
  endif()
endif()
