cmake_minimum_required(VERSION 3.16)

# Configure target platform & compiler BEFORE project() to avoid double-configure
# on native/cross ARM64 builds (e.g. RK3588 with -DBUILD_PLATFORM=arm).
set(BUILD_PLATFORM "x86" CACHE STRING "Target platform (x86 or arm)")
if(BUILD_PLATFORM STREQUAL "arm")
  if(NOT DEFINED CMAKE_C_COMPILER)
    set(CMAKE_C_COMPILER "aarch64-linux-gnu-gcc")
  endif()
  if(NOT DEFINED CMAKE_CXX_COMPILER)
    set(CMAKE_CXX_COMPILER "aarch64-linux-gnu-g++")
  endif()
endif()

# s10_sdk_deploy compiles C++ only -> LANGUAGES CXX avoids probing an unused C compiler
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

if(NOT DEFINED Python3_EXECUTABLE)
  find_program(Python3_EXECUTABLE NAMES python3)
endif()
if(Python3_EXECUTABLE AND NOT CMAKE_CROSSCOMPILING)
  execute_process(
    COMMAND "${Python3_EXECUTABLE}" -c "import sys; vi=sys.version_info; print(f'{vi.major}.{vi.minor}.{vi.micro};{vi.major};{vi.minor};{vi.micro}')"
    OUTPUT_VARIABLE _s10_py3_v
    RESULT_VARIABLE _s10_py3_rc
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
  )
  if(_s10_py3_rc EQUAL 0 AND _s10_py3_v)
    list(GET _s10_py3_v 0 Python3_VERSION)
    list(GET _s10_py3_v 1 Python3_VERSION_MAJOR)
    list(GET _s10_py3_v 2 Python3_VERSION_MINOR)
    list(GET _s10_py3_v 3 Python3_VERSION_PATCH)
    set(Python3_FOUND TRUE)
    set(Python3_Interpreter_FOUND TRUE)
    if(NOT TARGET Python3::Interpreter)
      add_executable(Python3::Interpreter IMPORTED)
      set_target_properties(Python3::Interpreter PROPERTIES IMPORTED_LOCATION "${Python3_EXECUTABLE}")
    endif()
    macro(find_package _pkg)
      set(_s10_skip FALSE)
      if("${_pkg}" STREQUAL "Python3")
        set(_s10_skip TRUE)
        foreach(_t IN LISTS ARGN)
          if(_t MATCHES "^(Development|Development\.Module|NumPy|Compiler)$")
            set(_s10_skip FALSE)
          endif()
        endforeach()
      endif()
      if(NOT _s10_skip)
        _find_package(${_pkg} ${ARGN})
      endif()
    endmacro()
  endif()
endif()

# 查找依赖包
find_package(ament_cmake REQUIRED)
if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.20")
  function(normalize_path var path)
    list(LENGTH path _np_len)
    if(NOT _np_len EQUAL 1)
      message(FATAL_ERROR "normalize_path() the path '${path}' must neither be empty nor contain semicolons")
    endif()
    set(_np "${path}")
    cmake_path(NORMAL_PATH _np)
    if(NOT _np STREQUAL "/")
      string(REGEX REPLACE "/+$" "" _np "${_np}")
    endif()
    if(_np STREQUAL "")
      set(_np ".")
    endif()
    set(${var} "${_np}" PARENT_SCOPE)
  endfunction()
endif()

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

# 子目录 (builds third_party/gamepad into libinterface.a as 1 Unity TU concurrently from t=0)
add_subdirectory(interface)

# 运行时路径设置
set(CMAKE_EXE_LINKER_FLAGS "-Wl,--disable-new-dtags")
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

set(CMAKE_INSTALL_RPATH
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/
  ../lib/onnxruntime/
)

# Sibling OBJECT library #1: 2 zero-Eigen TUs (Gamepad JSON + ROS 2 DDS endpoints),
# starting at t=0 concurrently with libinterface.a and s10_eigen_objs!
add_library(s10_noeigen_objs OBJECT
  interface/robot/hardware/gamepad_interface_impl.cpp
  interface/robot/hardware/dds_ros2_node.cpp
)
target_link_libraries(s10_noeigen_objs PRIVATE
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${drdds_TARGETS}
)

# Sibling OBJECT library #2: 7 Eigen TUs grouped into 3 balanced Unity TUs
# (NO PCH barrier! Parses <Eigen/Dense> only 3x instead of 7x, all starting at t=0!).
add_library(s10_eigen_objs OBJECT
  run_policy/s10_policy_runner.cpp
  state_machine/parameters/s10_control_parameters.cpp
  main.cpp
  state_machine/quadruped_wheel/qw_states_rl.cpp
  interface/robot/hardware/dds_interface.cpp
  state_machine/quadruped_wheel/qw_state_machine.cpp
  state_machine/quadruped_wheel/qw_support_ifaces.cpp
)
set_source_files_properties(
  run_policy/s10_policy_runner.cpp
  interface/robot/hardware/dds_interface.cpp
  state_machine/quadruped_wheel/qw_state_machine.cpp
  state_machine/parameters/s10_control_parameters.cpp
  main.cpp
  PROPERTIES UNITY_GROUP "g1_policy_dds_sm_main"
)
set_source_files_properties(
  state_machine/quadruped_wheel/qw_states_rl.cpp
  state_machine/quadruped_wheel/qw_support_ifaces.cpp
  PROPERTIES UNITY_GROUP "g2_rl_support"
)
set_target_properties(s10_eigen_objs PROPERTIES
  UNITY_BUILD ON
  UNITY_BUILD_MODE GROUP
)
target_link_libraries(s10_eigen_objs PRIVATE
  rclcpp::rclcpp
)

# Keep tiny standalone s10_policy_gains.cpp (~0.06s, <array> only, NO Unity, NO PCH)
# directly on rl_deploy so kp/kd tuning recompiles only 1 tiny TU and links immediately.
add_executable(rl_deploy
  run_policy/s10_policy_gains.cpp
  $<TARGET_OBJECTS:s10_noeigen_objs>
  $<TARGET_OBJECTS:s10_eigen_objs>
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
