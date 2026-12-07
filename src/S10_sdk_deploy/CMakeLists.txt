cmake_minimum_required(VERSION 3.10)

include("${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/ReuseWorkspaceCompiler.cmake" OPTIONAL)
include("${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/ConfigureFastCpus.cmake" OPTIONAL)
project(s10_sdk_deploy LANGUAGES CXX)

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

# 配置选项
set(BUILD_PLATFORM "x86" CACHE STRING "Target platform (x86 or arm)")

if(BUILD_PLATFORM STREQUAL "arm")
  set(CMAKE_C_COMPILER "aarch64-linux-gnu-gcc")
  set(CMAKE_CXX_COMPILER "aarch64-linux-gnu-g++")
endif()

# 查找依赖包
find_package(ament_cmake REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/FastNormalize.cmake" OPTIONAL)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(drdds REQUIRED)

set(THIRD_PARTY ${CMAKE_CURRENT_SOURCE_DIR}/third_party)

include_directories(
  interface
  include/types
  include/utils
  interface/robot
  interface/user_command
  interface/network
  state_machine
  run_policy
  ${THIRD_PARTY}/eigen/
  ${THIRD_PARTY}/gamepad/include
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/include
)

# Reuse the same ROS usage requirements for the SDK object groups.
add_library(s10_ros_usage INTERFACE)
ament_target_dependencies(s10_ros_usage INTERFACE rclcpp std_msgs)
add_library(s10_robot_usage INTERFACE)
ament_target_dependencies(s10_robot_usage INTERFACE rclcpp std_msgs drdds)

# 子目录
option(S10_UNITY_BUILD "Batch compatible SDK sources" ON)
if(CMAKE_GENERATOR STREQUAL "Unix Makefiles")
  # Visit the long transport/JSON objects before Make descends into the final
  # link's generated-library prerequisites. This is an empty order-only target.
  add_custom_target(s10_compile_first ALL)
endif()
add_subdirectory(interface)
if(TARGET s10_compile_first)
  add_dependencies(s10_compile_first interface_core interface_ros)
endif()

# These sources do not consume generated drdds headers. Keep their compilation
# independent of interface's generated-header dependencies.
file(GLOB_RECURSE STATE_MACHINE_SRC "state_machine/*.c*")
# The private rotation kernel keeps control_states light enough to share the
# policy implementation's Eigen/ORT headers, without changing public helpers.
set(_s10_shared_control FALSE)
if(S10_UNITY_BUILD AND CMAKE_VERSION VERSION_GREATER_EQUAL "3.16"
   AND CMAKE_GENERATOR STREQUAL "Unix Makefiles")
  set(_s10_shared_control TRUE)
  list(REMOVE_ITEM STATE_MACHINE_SRC
    "${CMAKE_CURRENT_SOURCE_DIR}/state_machine/quadruped_wheel/control_states.cpp")
endif()
add_library(s10_policy OBJECT run_policy/policy_factory.cpp)
if(_s10_shared_control)
  target_sources(s10_policy PRIVATE state_machine/quadruped_wheel/control_states.cpp)
  set_target_properties(s10_policy PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 64)
endif()
target_link_libraries(s10_policy s10_ros_usage)
add_library(s10_application STATIC ${STATE_MACHINE_SRC}
  run_policy/policy_gains.cpp)
target_link_libraries(s10_application s10_ros_usage)
if(S10_UNITY_BUILD AND CMAKE_VERSION VERSION_GREATER_EQUAL "3.16")
  set_target_properties(s10_application PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 64)
  set_source_files_properties(run_policy/policy_factory.cpp run_policy/policy_gains.cpp
    PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON)
  set_source_files_properties(state_machine/quadruped_wheel/control_states.cpp
    state_machine/quadruped_wheel/posture_states.cpp
    PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON)
endif()
if(_s10_shared_control)
  set_source_files_properties(run_policy/policy_factory.cpp
    state_machine/quadruped_wheel/control_states.cpp
    state_machine/quadruped_wheel/posture_states.cpp
    PROPERTIES SKIP_UNITY_BUILD_INCLUSION OFF)
endif()


# 运行时路径设置
set(CMAKE_EXE_LINKER_FLAGS "-Wl,--disable-new-dtags")
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)


set(CMAKE_INSTALL_RPATH
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/
  ../lib/onnxruntime/
)

add_library(s10_entry OBJECT main.cpp)
target_link_libraries(s10_entry s10_robot_usage)
add_executable(rl_deploy $<TARGET_OBJECTS:s10_entry> $<TARGET_OBJECTS:s10_policy>)
target_link_libraries(rl_deploy s10_application)

add_library(onnxruntime SHARED IMPORTED)
set_target_properties(onnxruntime PROPERTIES IMPORTED_LOCATION "${THIRD_PARTY}/onnxruntime//${BUILD_PLATFORM}/lib/libonnxruntime.so")

target_link_libraries(rl_deploy s10_robot_usage)
if(BUILD_PLATFORM STREQUAL "arm")
  target_link_libraries(rl_deploy
    interface
    onnxruntime
    -lpthread
    -lm
    -lrt
    -ldl
    -lstdc++
  )
else()
  target_link_libraries(rl_deploy
    interface
    onnxruntime
    -lpthread
    -lm
    -lrt
    -ldl
    -lstdc++
  )
endif()


install(TARGETS rl_deploy
  DESTINATION lib/${PROJECT_NAME}
)

# A sub-second gain rebuild can produce a same-size binary with the same
# whole-second timestamp. CMake's normal install check may retain the old gains.
# Compare contents for every entry point, including colcon and staged installs.
if(POLICY CMP0087)
  cmake_policy(SET CMP0087 NEW)
  set(_s10_install_source "$<TARGET_FILE:rl_deploy>")
else()
  set(_s10_install_source "${CMAKE_CURRENT_BINARY_DIR}/rl_deploy")
endif()
install(CODE "
  execute_process(COMMAND \"${CMAKE_COMMAND}\" -E copy_if_different
    \"${_s10_install_source}\"
    \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}/rl_deploy\"
    RESULT_VARIABLE _s10_copy_result)
  if(NOT _s10_copy_result EQUAL 0)
    message(FATAL_ERROR \"Failed to install the current rl_deploy executable\")
  endif()
  if(CMAKE_INSTALL_DO_STRIP)
    execute_process(COMMAND \"${CMAKE_STRIP}\"
      \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}/rl_deploy\"
      RESULT_VARIABLE _s10_strip_result)
    if(NOT _s10_strip_result EQUAL 0)
      message(FATAL_ERROR \"Failed to strip the installed rl_deploy executable\")
    endif()
  endif()
")

ament_package()

if(COMMAND s10_restore_configure_cpus)
  s10_restore_configure_cpus()
endif()
include(NativeCompileScheduling.cmake)
s10_schedule_native_compilation(s10_policy s10_application)

set_property(GLOBAL PROPERTY RULE_MESSAGES OFF)
