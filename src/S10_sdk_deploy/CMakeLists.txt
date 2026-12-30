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
include("${CMAKE_CURRENT_SOURCE_DIR}/../drdds/cmake/interpreter.cmake" OPTIONAL)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(drdds REQUIRED)

set(THIRD_PARTY ${CMAKE_CURRENT_SOURCE_DIR}/third_party)

include_directories(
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


# 运行时路径设置
set(CMAKE_EXE_LINKER_FLAGS "-Wl,--disable-new-dtags")
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)


set(CMAKE_INSTALL_RPATH 
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/
  ../lib/onnxruntime/
)

file(GLOB_RECURSE STATE_MACHINE_SRC "state_machine/*.c*")

# Compile the expensive typed endpoints immediately. Do not wait for
# the unrelated gamepad archive, which is needed only at link time.
set(QW "${CMAKE_CURRENT_SOURCE_DIR}/state_machine/quadruped_wheel")
set(ENDPOINTS
  ${QW}/qw_transport.cpp
  ${QW}/qw_robot_factory.cpp
  ${QW}/qw_user_factory.cpp
  ${QW}/qw_gamepad_factory.cpp)
list(REMOVE_ITEM STATE_MACHINE_SRC ${ENDPOINTS})
if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.18")
  list(REMOVE_ITEM ENDPOINTS ${QW}/qw_gamepad_factory.cpp)
endif()
add_library(s10_units OBJECT ${ENDPOINTS} main.cpp ${STATE_MACHINE_SRC})
target_compile_definitions(s10_units PRIVATE S10_BUILD_INTERNAL_LIGHT_QW_HEADER)
option(S10_DEFAULT_NODE_FAST_PATH "Use typed fixed-signature callbacks on ROS 2 Humble" ON)
if(S10_DEFAULT_NODE_FAST_PATH AND "$ENV{ROS_DISTRO}" STREQUAL "humble")
  target_compile_definitions(s10_units PRIVATE S10_FIXED_CALLBACK)
endif()
ament_target_dependencies(s10_units rclcpp std_msgs drdds)
if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.18")
  set_target_properties(s10_units PROPERTIES UNITY_BUILD ON UNITY_BUILD_MODE GROUP)
  # Start long endpoint compiles alongside the short vendor library.
  set_source_files_properties(${QW}/qw_transport.cpp PROPERTIES UNITY_GROUP channels)
  set_source_files_properties(main.cpp ${QW}/qw_state_machine.cpp ${QW}/qw_passive_states.cpp
    state_machine/parameters/s10_control_parameters.cpp PROPERTIES UNITY_GROUP bootstrap)
  if(S10_DEFAULT_NODE_FAST_PATH AND "$ENV{ROS_DISTRO}" STREQUAL "humble")
    set_source_files_properties(${QW}/qw_user_factory.cpp ${QW}/qw_robot_factory.cpp
      PROPERTIES UNITY_GROUP bootstrap)
  else()
    set_source_files_properties(${QW}/qw_robot_factory.cpp PROPERTIES UNITY_GROUP endpoints)
    set_source_files_properties(${QW}/qw_user_factory.cpp PROPERTIES UNITY_GROUP commands)
  endif()
  set_source_files_properties(${QW}/qw_rl_state_factory.cpp ${QW}/qw_basic_state_factory.cpp
    PROPERTIES UNITY_GROUP states)
endif()
add_subdirectory(interface)
if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.18")
  # Compile the packet parser and gamepad driver in the same interface archive.
  target_sources(interface PRIVATE ${QW}/qw_gamepad_factory.cpp)
  target_compile_definitions(interface PRIVATE S10_BUILD_INTERNAL_LIGHT_QW_HEADER)
endif()
if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.16")
  set_target_properties(interface PROPERTIES UNITY_BUILD ON)
endif()
add_executable(rl_deploy $<TARGET_OBJECTS:s10_units> run_policy/s10_policy_gains.cpp)
set_source_files_properties(run_policy/s10_policy_gains.cpp PROPERTIES SKIP_UNITY_BUILD_INCLUSION TRUE)

add_library(onnxruntime SHARED IMPORTED)
set_target_properties(onnxruntime PROPERTIES IMPORTED_LOCATION "${THIRD_PARTY}/onnxruntime//${BUILD_PLATFORM}/lib/libonnxruntime.so")

ament_target_dependencies(rl_deploy
  rclcpp
  std_msgs
  drdds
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


# CMake 3.22 can consider a new binary up to date within the same second.
# Limit forced copying to rl_deploy, preserving the caller's setting.
install(CODE [[
  set(_s10_copy_mode "$ENV{CMAKE_INSTALL_ALWAYS}")
  set(ENV{CMAKE_INSTALL_ALWAYS} 1)
]])
install(TARGETS rl_deploy
  DESTINATION lib/${PROJECT_NAME}
)
install(CODE [[
  set(ENV{CMAKE_INSTALL_ALWAYS} "${_s10_copy_mode}")
]])

ament_package()
