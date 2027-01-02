# These translation units include no ROS or generated message headers.
include(../Settings.cmake)
include(../Independent.cmake)
file(GENERATE OUTPUT "${CMAKE_BINARY_DIR}/s10-native.cmake" CONTENT
"add_library(s10_controller OBJECT IMPORTED)
set_property(TARGET s10_controller PROPERTY IMPORTED_OBJECTS [[$<TARGET_OBJECTS:s10_controller>]])
add_library(s10_gamepad OBJECT IMPORTED)
set_property(TARGET s10_gamepad PROPERTY IMPORTED_OBJECTS [[$<TARGET_OBJECTS:s10_gamepad>]])
add_library(interface STATIC IMPORTED)
set_property(TARGET interface PROPERTY IMPORTED_LOCATION [[$<TARGET_FILE:interface>]])
")
