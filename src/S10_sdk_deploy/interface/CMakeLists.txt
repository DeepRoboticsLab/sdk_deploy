cmake_minimum_required(VERSION 3.16)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_definitions(-w)
add_compile_options(-fPIC -pipe)
set(CMAKE_CXX_STANDARD 17)

include_directories(
    ./robot
    ./user_command
)

set(GAMEPAD_SDK_PATH "${THIRD_PARTY}/gamepad")
include_directories(${GAMEPAD_SDK_PATH}/include)
set(GAMEPAD_SDK_SRC
    "${GAMEPAD_SDK_PATH}/src/gamepad.cpp"
    "${GAMEPAD_SDK_PATH}/src/retroid_gamepad.cpp"
    "${GAMEPAD_SDK_PATH}/src/skydroid_gamepad.cpp"
    "${GAMEPAD_SDK_PATH}/src/udp_receiver.cpp"
)

add_library(interface STATIC ${GAMEPAD_SDK_SRC})
set_target_properties(interface PROPERTIES
    UNITY_BUILD ON
    UNITY_BUILD_BATCH_SIZE 0
)
target_compile_options(interface PRIVATE -O0)
target_link_libraries(interface PUBLIC -lpthread -lm -lrt -ldl -lstdc++)
