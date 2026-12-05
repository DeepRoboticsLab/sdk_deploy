cmake_minimum_required(VERSION 3.10)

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
if(NOT TARGET drdds__rosidl_typesupport_cpp)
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
# These sources do not consume generated drdds headers. Keep their compilation
# independent of interface's generated-header dependencies.
file(GLOB_RECURSE STATE_MACHINE_SRC "state_machine/*.c*")
add_library(s10_application STATIC ${STATE_MACHINE_SRC}
  run_policy/policy_factory.cpp
  run_policy/policy_gains.cpp)
set_target_properties(s10_application PROPERTIES JOB_POOL_COMPILE "")
ament_target_dependencies(s10_application rclcpp std_msgs)
option(S10_UNITY_BUILD "Batch compatible SDK sources" ON)
if(S10_UNITY_BUILD AND CMAKE_VERSION VERSION_GREATER_EQUAL "3.16")
  set_target_properties(s10_application PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 64)
  set_source_files_properties(run_policy/policy_factory.cpp run_policy/policy_gains.cpp
    PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON)
endif()

add_subdirectory(interface)

# 运行时路径设置
set(CMAKE_EXE_LINKER_FLAGS "-Wl,--disable-new-dtags")
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)


set(CMAKE_INSTALL_RPATH 
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/
  ../lib/onnxruntime/
)

add_executable(rl_deploy main.cpp)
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

ament_package()
