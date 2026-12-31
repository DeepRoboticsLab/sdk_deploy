# Optional standalone device drivers. S10 uses its own UDP protocol.
file(GLOB_RECURSE GAMEPAD_SDK_SRC "${THIRD_PARTY}/gamepad/src/*.cpp")
add_library(interface STATIC ${GAMEPAD_SDK_SRC})
target_include_directories(interface PUBLIC "${THIRD_PARTY}/gamepad/include")
target_link_libraries(interface PUBLIC pthread m rt dl)
