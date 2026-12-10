cmake_minimum_required(VERSION 3.10)

option(S10_BUILD_LEGACY_GAMEPAD "Build legacy third_party/gamepad SDK sources" OFF)

set(USER_COMMAND_SRC
  user_command/gamepad_interface.cpp
)

set(GAMEPAD_SDK_SRC "")
if(S10_BUILD_LEGACY_GAMEPAD)
  set(GAMEPAD_SDK_PATH "${THIRD_PARTY}/gamepad")
  file(GLOB_RECURSE GAMEPAD_SDK_SRC "${GAMEPAD_SDK_PATH}/src/*.cpp")
endif()

add_library(interface STATIC ${USER_COMMAND_SRC} ${GAMEPAD_SDK_SRC})

target_compile_features(interface PUBLIC cxx_std_17)
target_compile_options(interface PRIVATE -w -fPIC)

# nlohmann/json.hpp is template-heavy; -O1 avoids -O3 compile-time and RSS blowup
# while keeping UDP JSON telemetry parsing well within real-time bounds.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  set_source_files_properties(
    user_command/gamepad_interface.cpp
    PROPERTIES COMPILE_OPTIONS "-O1;-g0"
  )
endif()

target_include_directories(interface
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/robot
    ${CMAKE_CURRENT_SOURCE_DIR}/user_command
    ${CMAKE_CURRENT_SOURCE_DIR}/network
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/types
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/utils
    ${THIRD_PARTY}/eigen
)

if(S10_BUILD_LEGACY_GAMEPAD)
  target_include_directories(interface PUBLIC "${THIRD_PARTY}/gamepad/include")
endif()

target_link_libraries(interface PUBLIC pthread m rt dl)
