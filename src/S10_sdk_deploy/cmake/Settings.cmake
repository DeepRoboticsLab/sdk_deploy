# 设置C++标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 默认构建类型
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
# 警告忽略和编译选项
add_definitions(-w)
add_compile_options(-fPIC)
# On the default ARM build keep release code generation intact. There is no
# use for GCC's expanded macro locations in these warning-suppressed objects.
if((s10_pipeline_active OR DEFINED S10_OUTER_DIR) AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  add_compile_options(-pipe -ftrack-macro-expansion=0)
endif()

# 配置选项
set(BUILD_PLATFORM "x86" CACHE STRING "Target platform (x86 or arm)")

if(BUILD_PLATFORM STREQUAL "arm")
  set(CMAKE_C_COMPILER "aarch64-linux-gnu-gcc")
  set(CMAKE_CXX_COMPILER "aarch64-linux-gnu-g++")
endif()

set(THIRD_PARTY ${s10_root}/third_party)

set(s10_includes
  components
  include/types
  include/utils
  interface/robot
  interface/user_command
  interface/network
  state_machine
  run_policy
)
list(TRANSFORM s10_includes PREPEND "${s10_root}/")
include_directories(
  ${s10_includes}
  ${THIRD_PARTY}/eigen/
  ${THIRD_PARTY}/gamepad/include
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/include
)

# The outer project has no ROS targets. The inner project chooses this
# option after discovering the actual rclcpp version.
if(s10_pipeline_active)
  return()
endif()
set(compact_default OFF)
if(rclcpp_VERSION VERSION_GREATER_EQUAL "28.1.23" AND rclcpp_VERSION VERSION_LESS "29")
  set(compact_default ON)
endif()
option(S10_COMPACT_ROS "Share typed dispatch for the default Jazzy node" ${compact_default})
