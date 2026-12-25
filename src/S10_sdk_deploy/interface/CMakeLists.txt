cmake_minimum_required(VERSION 3.16)

set(GAMEPAD_SDK_PATH "${THIRD_PARTY}/gamepad")
set(GAMEPAD_SDK_SRC
    "${GAMEPAD_SDK_PATH}/src/gamepad.cpp"
    "${GAMEPAD_SDK_PATH}/src/retroid_gamepad.cpp"
    "${GAMEPAD_SDK_PATH}/src/skydroid_gamepad.cpp"
    "${GAMEPAD_SDK_PATH}/src/udp_receiver.cpp"
)

add_library(interface INTERFACE)
target_include_directories(interface INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/robot"
    "${CMAKE_CURRENT_SOURCE_DIR}/user_command"
    "${GAMEPAD_SDK_PATH}/include"
)
target_sources(interface INTERFACE ${GAMEPAD_SDK_SRC})
set_source_files_properties(${GAMEPAD_SDK_SRC} PROPERTIES UNITY_GROUP "gamepad_sdk")
target_link_libraries(interface INTERFACE -lpthread -lm -lrt -ldl -lstdc++)
