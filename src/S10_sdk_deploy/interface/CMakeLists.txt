cmake_minimum_required(VERSION 3.10)

# project(interface)

set(CMAKE_BUILD_TYPE Release)
add_definitions(-w) # warning ignore
add_compile_options(-fPIC)
set(CMAKE_CXX_STANDARD 17)

include_directories(
    ./robot
    ./user_command
)
# user_command is header-only; no .cpp sources to compile.
# Explicit source list (replaces file(GLOB_RECURSE)) for correct, minimal
# incremental rebuilds.
set(GAMEPAD_SDK_PATH "${THIRD_PARTY}/gamepad")
include_directories(${GAMEPAD_SDK_PATH}/include)
set(GAMEPAD_SDK_SRC
  ${GAMEPAD_SDK_PATH}/src/gamepad.cpp
  ${GAMEPAD_SDK_PATH}/src/retroid_gamepad.cpp
  ${GAMEPAD_SDK_PATH}/src/skydroid_gamepad.cpp
  ${GAMEPAD_SDK_PATH}/src/udp_receiver.cpp
)

add_library(interface STATIC ${GAMEPAD_SDK_SRC})
target_link_libraries(interface PUBLIC -lpthread -lm -lrt -ldl -lstdc++)



# add_library(user_command SHARED ${USER_COMMAND_SRC})
# target_link_libraries(user_command gamepad_sdk)

# add_executable(test ./test.cpp)
# target_link_libraries(test  simulation gamepad_sdk)
# add_subdirectory(simulation)