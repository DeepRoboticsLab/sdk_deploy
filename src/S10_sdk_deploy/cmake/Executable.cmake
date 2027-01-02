# 运行时路径设置
set(CMAKE_EXE_LINKER_FLAGS "-Wl,--disable-new-dtags")
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)


set(CMAKE_INSTALL_RPATH
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/
  ../lib/onnxruntime/
)

add_executable(rl_deploy
  "${s10_root}/run_policy/policy_gains.cpp"
  $<TARGET_OBJECTS:s10_controller>
  $<TARGET_OBJECTS:s10_gamepad>
  $<TARGET_OBJECTS:s10_channels>
  $<TARGET_OBJECTS:s10_transport>
)

# The native Jazzy link scans a large list of transitive shared libraries.
# Prefer the GNU gold linker supplied with binutils when available. Leave
# cross builds, other linkers and ROSIDL libraries on their normal path.
if(DEFINED S10_OUTER_DIR AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU"
    AND NOT DEFINED CMAKE_LINKER_TYPE AND NOT DEFINED ENV{LDFLAGS})
  find_program(s10_gold NAMES aarch64-linux-gnu-ld.gold ld.gold NO_CACHE)
  if(s10_gold)
    target_link_options(rl_deploy PRIVATE -fuse-ld=gold)
  endif()
endif()

add_library(onnxruntime SHARED IMPORTED)
set_target_properties(onnxruntime PROPERTIES IMPORTED_LOCATION "${THIRD_PARTY}/onnxruntime//${BUILD_PLATFORM}/lib/libonnxruntime.so")

if(PROJECT_NAME STREQUAL "drdds")
  set_property(TARGET rl_deploy PROPERTY EXCLUDE_FROM_ALL TRUE)
  set_property(TARGET rl_deploy APPEND PROPERTY INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/lib")
  ament_target_dependencies(rl_deploy rclcpp std_msgs)
  target_link_libraries(rl_deploy drdds__rosidl_typesupport_cpp)
else()
  ament_target_dependencies(rl_deploy rclcpp std_msgs drdds)
endif()
target_link_libraries(rl_deploy
  interface onnxruntime -lpthread -lm -lrt -ldl -lstdc++
)
