cmake_minimum_required(VERSION 3.10)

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
if(NOT S10_DRDDS_IN_TREE AND NOT TARGET drdds__rosidl_typesupport_cpp)
  find_package(drdds REQUIRED)
  set(S10_DRDDS_DEPENDENCY drdds)
else()
  set(S10_DRDDS_IN_TREE TRUE)
endif()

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
add_library(s10_policy OBJECT run_policy/policy_factory.cpp)
ament_target_dependencies(s10_policy rclcpp std_msgs)
add_library(s10_application STATIC ${STATE_MACHINE_SRC}
  run_policy/policy_gains.cpp)
set_target_properties(s10_application PROPERTIES JOB_POOL_COMPILE "")
ament_target_dependencies(s10_application rclcpp std_msgs)
if(S10_UNITY_BUILD AND CMAKE_VERSION VERSION_GREATER_EQUAL "3.16")
  set_target_properties(s10_application PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 64)
  set_source_files_properties(run_policy/policy_factory.cpp run_policy/policy_gains.cpp
    PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON)
  if(NOT S10_DRDDS_IN_TREE OR CMAKE_GENERATOR STREQUAL "Unix Makefiles")
    set_source_files_properties(state_machine/quadruped_wheel/control_states.cpp
      state_machine/quadruped_wheel/posture_states.cpp
      PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON)
  endif()
endif()


# 运行时路径设置
set(CMAKE_EXE_LINKER_FLAGS "-Wl,--disable-new-dtags")
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)


set(CMAKE_INSTALL_RPATH 
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/
  ../lib/onnxruntime/
)

add_executable(rl_deploy main.cpp $<TARGET_OBJECTS:s10_policy>)
target_link_libraries(rl_deploy s10_application)

add_library(onnxruntime SHARED IMPORTED)
set_target_properties(onnxruntime PROPERTIES IMPORTED_LOCATION "${THIRD_PARTY}/onnxruntime//${BUILD_PLATFORM}/lib/libonnxruntime.so")

ament_target_dependencies(rl_deploy
  rclcpp
  std_msgs
  ${S10_DRDDS_DEPENDENCY}
)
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
