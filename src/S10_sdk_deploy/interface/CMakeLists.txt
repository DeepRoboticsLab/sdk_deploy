cmake_minimum_required(VERSION 3.10)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_definitions(-w) # warning ignore
add_compile_options(-fPIC -pipe -fno-canonical-system-headers)
set(CMAKE_CXX_STANDARD 17)

set(GAMEPAD_SDK_PATH "${THIRD_PARTY}/gamepad")
set(GAMEPAD_SDK_SRC
  "${GAMEPAD_SDK_PATH}/src/gamepad.cpp"
  "${GAMEPAD_SDK_PATH}/src/retroid_gamepad.cpp"
  "${GAMEPAD_SDK_PATH}/src/skydroid_gamepad.cpp"
  "${GAMEPAD_SDK_PATH}/src/udp_receiver.cpp"
)

add_library(interface STATIC ${GAMEPAD_SDK_SRC})
target_include_directories(interface PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/robot"
  "${CMAKE_CURRENT_SOURCE_DIR}/user_command"
  "${GAMEPAD_SDK_PATH}/include"
)
target_link_libraries(interface PUBLIC -lpthread -lm -lrt -ldl -lstdc++)
set_target_properties(interface PROPERTIES
  UNITY_BUILD ON
  UNITY_BUILD_BATCH_SIZE 4
)
