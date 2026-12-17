cmake_minimum_required(VERSION 3.10)

project(s10_sdk_deploy)

# C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Default build type
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Platform and build-acceleration options
set(BUILD_PLATFORM "x86" CACHE STRING "Target platform (x86 or arm)")
option(S10_ENABLE_CCACHE "Use ccache compiler launcher if available" ON)
option(S10_ENABLE_FAST_LINKER "Use mold/lld fast linker if available" ON)
option(S10_ENABLE_PCH "Enable precompiled headers on rl_deploy (CMake >= 3.16)" OFF)
option(S10_ENABLE_UNITY_BUILD "Enable CMake Unity Build where safe (CMake >= 3.16)" OFF)

if(BUILD_PLATFORM STREQUAL "arm")
  set(CMAKE_C_COMPILER "aarch64-linux-gnu-gcc")
  set(CMAKE_CXX_COMPILER "aarch64-linux-gnu-g++")
endif()

# Auto-enable ccache unless user already configured a launcher
if(S10_ENABLE_CCACHE AND NOT CMAKE_CXX_COMPILER_LAUNCHER)
  find_program(CCACHE_PROGRAM ccache)
  if(CCACHE_PROGRAM)
    set(CMAKE_C_COMPILER_LAUNCHER "${CCACHE_PROGRAM}")
    set(CMAKE_CXX_COMPILER_LAUNCHER "${CCACHE_PROGRAM}")
    message(STATUS "[s10_sdk_deploy] ccache enabled: ${CCACHE_PROGRAM}")
  endif()
endif()

# Use -O1 -g0 for Release ROS 2 / state-machine glue to slash ARM compile time & Peak RSS,
# while keeping -O2 -g0 explicitly on the hot RL policy inference library (s10_policy_runner).
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  set(CMAKE_CXX_FLAGS_RELEASE "-O1 -DNDEBUG -g0")
  set(CMAKE_C_FLAGS_RELEASE "-O1 -DNDEBUG -g0")
endif()

# Auto-enable fast linker (mold > lld) for sub-second incremental relinks
set(S10_FAST_LINKER_FLAG "")
if(S10_ENABLE_FAST_LINKER AND (CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang"))
  find_program(MOLD_LINKER mold)
  if(MOLD_LINKER)
    set(S10_FAST_LINKER_FLAG "-fuse-ld=mold")
  else()
    find_program(LLD_LINKER ld.lld)
    if(LLD_LINKER)
      set(S10_FAST_LINKER_FLAG "-fuse-ld=lld")
    endif()
  endif()
  if(S10_FAST_LINKER_FLAG)
    message(STATUS "[s10_sdk_deploy] fast linker enabled: ${S10_FAST_LINKER_FLAG}")
  endif()
endif()

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(drdds REQUIRED)

set(THIRD_PARTY ${CMAKE_CURRENT_SOURCE_DIR}/third_party)

# Imported ONNX Runtime library
add_library(onnxruntime SHARED IMPORTED)
set_target_properties(onnxruntime PROPERTIES
  IMPORTED_LOCATION "${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/libonnxruntime.so"
)

# 1) Pure POD leaf library for RL policy kp/kd parameters.
#    Zero heavy headers (no Eigen, no ONNX Runtime, no ROS 2, no JSON).
#    Editing kp/kd in run_policy/s10_policy_gains.cpp recompiles ONLY this 1 tiny .o file.
add_library(s10_policy_gains STATIC
  run_policy/s10_policy_gains.cpp
)
target_compile_features(s10_policy_gains PUBLIC cxx_std_17)
target_compile_options(s10_policy_gains PRIVATE -w -fPIC)
target_include_directories(s10_policy_gains PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/run_policy
)
if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.16)
  set_target_properties(s10_policy_gains PROPERTIES
    DISABLE_PRECOMPILE_HEADERS ON
    UNITY_BUILD OFF
  )
endif()

# 2) Isolated ONNX Runtime policy runner library (no ROS 2 / drdds / json.hpp).
add_library(s10_policy_runner STATIC
  run_policy/s10_policy_runner.cpp
)
target_compile_features(s10_policy_runner PUBLIC cxx_std_17)
target_compile_options(s10_policy_runner PRIVATE -w -fPIC -O2 -g0)
target_include_directories(s10_policy_runner
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/run_policy
    ${CMAKE_CURRENT_SOURCE_DIR}/include/types
    ${CMAKE_CURRENT_SOURCE_DIR}/include/utils
    ${THIRD_PARTY}/eigen
  PRIVATE
    ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/include
)
target_link_libraries(s10_policy_runner PUBLIC
  s10_policy_gains
  onnxruntime
)

# 3) Decoupled user command / gamepad interface library (isolates nlohmann/json.hpp).
add_subdirectory(interface)

# Runtime RPATH configuration
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -Wl,--disable-new-dtags ${S10_FAST_LINKER_FLAG}")
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)
set(CMAKE_INSTALL_RPATH
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/
  ../lib/onnxruntime/
)

# 4) Main executable (no json.hpp, no ONNX Runtime headers, no Eigen/Dense).
add_executable(rl_deploy
  main.cpp
  state_machine/parameters/s10_control_parameters.cpp
)
target_compile_features(rl_deploy PRIVATE cxx_std_17)
target_compile_options(rl_deploy PRIVATE -w -fPIC)
target_include_directories(rl_deploy PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include/types
  ${CMAKE_CURRENT_SOURCE_DIR}/include/utils
  ${CMAKE_CURRENT_SOURCE_DIR}/interface/robot
  ${CMAKE_CURRENT_SOURCE_DIR}/interface/user_command
  ${CMAKE_CURRENT_SOURCE_DIR}/interface/network
  ${CMAKE_CURRENT_SOURCE_DIR}/state_machine
  ${CMAKE_CURRENT_SOURCE_DIR}/run_policy
  ${THIRD_PARTY}/eigen
)

ament_target_dependencies(rl_deploy
  rclcpp
  std_msgs
  drdds
)

target_link_libraries(rl_deploy
  s10_policy_runner
  s10_policy_gains
  interface
  onnxruntime
  pthread
  m
  rt
  dl
)

# Optional PCH and Unity Build switches (CMake >= 3.16)
if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.16)
  if(S10_ENABLE_PCH)
    target_precompile_headers(rl_deploy PRIVATE
      <Eigen/Core>
      <memory>
      <string>
      <vector>
    )
    message(STATUS "[s10_sdk_deploy] PCH enabled on rl_deploy")
  endif()

  if(S10_ENABLE_UNITY_BUILD)
    set_target_properties(rl_deploy PROPERTIES UNITY_BUILD ON)
    message(STATUS "[s10_sdk_deploy] Unity Build enabled on rl_deploy")
  endif()
endif()

install(TARGETS rl_deploy
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
