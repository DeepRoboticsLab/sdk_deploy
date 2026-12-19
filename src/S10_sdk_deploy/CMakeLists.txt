cmake_minimum_required(VERSION 3.10)

if(S10_FRONT)
  project(s10_front CXX)
  include(build_tools/parallel.cmake)
  return()
elseif(S10_COMPILE_WITH_MESSAGES)
  include(build_tools/parallel.cmake)
  return()
elseif(S10_PIPELINE)
  project(s10_sdk_deploy NONE)
  find_package(ament_cmake REQUIRED)
  if(NOT BUILD_PLATFORM MATCHES "^(x86|arm)$")
    message(FATAL_ERROR "Expected native S10 platform")
  endif()
  add_custom_target(check_s10_build ALL
    COMMAND bash "${CMAKE_CURRENT_SOURCE_DIR}/build_tools/wait-front.sh" VERBATIM)
  install(PROGRAMS "${CMAKE_BINARY_DIR}/../drdds/s10/rl_deploy" DESTINATION lib/s10_sdk_deploy)
  ament_package()
  return()
endif()

project(s10_sdk_deploy)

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

# 子目录
add_subdirectory(interface)

# 运行时路径设置
set(CMAKE_EXE_LINKER_FLAGS "-Wl,--disable-new-dtags")
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)


set(CMAKE_INSTALL_RPATH 
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/
  ../lib/onnxruntime/
)

# Queue the template-heavy adapters first on parallel Make builds.
add_executable(rl_deploy
  state_machine/quadruped_wheel/s10_robot.cpp
  state_machine/quadruped_wheel/s10_command.cpp
  state_machine/quadruped_wheel/s10_gamepad.cpp
  interface/network/s10_json.cpp
  main.cpp
  state_machine/parameters/s10_control_parameters.cpp
  run_policy/s10_gains.cpp
)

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


install(TARGETS rl_deploy
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
