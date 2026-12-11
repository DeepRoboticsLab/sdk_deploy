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
set(S10_USE_FAST_LINKER OFF CACHE BOOL "Use mold/lld/gold when available for faster developer iteration")
option(S10_FAST_INTERFACE_SET "Build only interfaces required by the S10 SDK" OFF)
option(S10_FAST_DEPLOY_MODE "Deployment-only build that skips optional Python/introspection generators" OFF)

if(S10_FAST_DEPLOY_MODE)
  # Deployment glue is compiled without expensive optimizer passes; ONNX Runtime and
  # ROS/rmw shared libraries remain independently optimized. This trades glue-loop
  # headroom for a much lower cold-build latency.
  set(CMAKE_C_FLAGS_RELEASE "-O0 -DNDEBUG")
  set(CMAKE_CXX_FLAGS_RELEASE "-O0 -DNDEBUG")
endif()

if(S10_USE_FAST_LINKER)
  find_program(S10_MOLD_LINKER mold)
  find_program(S10_LLD_LINKER ld.lld)
  find_program(S10_GOLD_LINKER ld.gold)
  if(S10_MOLD_LINKER)
    add_link_options(-fuse-ld=mold)
    message(STATUS "S10 developer build: using mold linker")
  elseif(S10_LLD_LINKER)
    add_link_options(-fuse-ld=lld)
    message(STATUS "S10 developer build: using lld linker")
  elseif(S10_GOLD_LINKER)
    add_link_options(-fuse-ld=gold)
    message(STATUS "S10 developer build: using gold linker")
  else()
    message(STATUS "S10 developer build: mold/lld/gold not found; using default linker")
  endif()
endif()

if(BUILD_PLATFORM STREQUAL "arm")
  set(CMAKE_C_COMPILER "aarch64-linux-gnu-gcc")
  set(CMAKE_CXX_COMPILER "aarch64-linux-gnu-g++") 
endif()

# Fast single-probe Python3 interpreter resolution before find_package(ament_cmake)
# to avoid redundant FindPython3 / py3versions subprocess probes during configure.
set(_s10_orig_module_path "${CMAKE_MODULE_PATH}")
if(POLICY CMP0094)
  cmake_policy(SET CMP0094 NEW)
endif()
set(Python3_FIND_UNVERSIONED_NAMES FIRST)
if(Python3_EXECUTABLE AND EXISTS "${Python3_EXECUTABLE}")
  set(_s10_py3_exe "${Python3_EXECUTABLE}")
else()
  find_program(_s10_py3_exe NAMES python3)
endif()
if(_s10_py3_exe)
  execute_process(
    COMMAND "${_s10_py3_exe}" -c "import sys; v=sys.version_info; print(f'{v.major}.{v.minor}.{v.micro};{v.major};{v.minor};{v.micro}')"
    OUTPUT_VARIABLE _s10_py_info
    OUTPUT_STRIP_TRAILING_WHITESPACE
    RESULT_VARIABLE _s10_py_rc
    ERROR_QUIET
  )
  if(_s10_py_rc EQUAL 0 AND _s10_py_info)
    list(LENGTH _s10_py_info _s10_py_len)
    if(_s10_py_len EQUAL 4)
      list(GET _s10_py_info 0 Python3_VERSION)
      list(GET _s10_py_info 1 Python3_VERSION_MAJOR)
      list(GET _s10_py_info 2 Python3_VERSION_MINOR)
      list(GET _s10_py_info 3 Python3_VERSION_PATCH)
      set(Python3_FOUND TRUE)
      set(Python3_Interpreter_FOUND TRUE)
      set(Python3_EXECUTABLE "${_s10_py3_exe}" CACHE FILEPATH "Path to Python3 interpreter" FORCE)
      set(PYTHON_EXECUTABLE "${_s10_py3_exe}" CACHE FILEPATH "Path to Python interpreter" FORCE)
      if(NOT TARGET Python3::Interpreter)
        add_executable(Python3::Interpreter IMPORTED)
        set_target_properties(Python3::Interpreter PROPERTIES IMPORTED_LOCATION "${_s10_py3_exe}")
      endif()
      set(_s10_cmake_dir "${CMAKE_CURRENT_BINARY_DIR}/_s10_cmake")
      file(MAKE_DIRECTORY "${_s10_cmake_dir}")
      file(WRITE "${_s10_cmake_dir}/FindPython3.cmake"
        "if(NOT Python3_FIND_VERSION AND Python3_Interpreter_FOUND AND TARGET Python3::Interpreter\n"
        "   AND (NOT Python3_FIND_COMPONENTS OR \"\${Python3_FIND_COMPONENTS}\" STREQUAL \"Interpreter\"))\n"
        "  set(Python3_FOUND TRUE)\n"
        "  return()\n"
        "endif()\n"
        "include(\"\${CMAKE_ROOT}/Modules/FindPython3.cmake\")\n"
      )
      file(WRITE "${_s10_cmake_dir}/FindOpenSSL.cmake"
        "if(NOT OpenSSL_FIND_VERSION AND OpenSSL_FOUND AND TARGET OpenSSL::SSL AND TARGET OpenSSL::Crypto)\n"
        "  return()\n"
        "endif()\n"
        "include(\"\${CMAKE_ROOT}/Modules/FindOpenSSL.cmake\")\n"
      )
      file(WRITE "${_s10_cmake_dir}/FindPkgConfig.cmake"
        "if(NOT PkgConfig_FIND_VERSION AND PKG_CONFIG_FOUND AND COMMAND pkg_check_modules)\n"
        "  return()\n"
        "endif()\n"
        "include(\"\${CMAKE_ROOT}/Modules/FindPkgConfig.cmake\")\n"
      )
      list(PREPEND CMAKE_MODULE_PATH "${_s10_cmake_dir}")
    endif()
  endif()
endif()

# 查找依赖包
find_package(ament_cmake REQUIRED)

if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.20")
  function(normalize_path var path)
    list(LENGTH path length)
    if(NOT length EQUAL 1)
      message(FATAL_ERROR "normalize_path() the path '${path}' must neither be empty nor contain semicolons")
    endif()
    file(TO_CMAKE_PATH "${path}" _p)
    cmake_path(SET _cp NORMALIZE "${_p}")
    string(REGEX REPLACE "(.+)/$" "\\1" _cp "${_cp}")
    if(_cp STREQUAL "")
      set(_cp ".")
    endif()
    set(${var} "${_cp}" PARENT_SCOPE)
  endfunction()
endif()

find_package(rcl REQUIRED)
find_package(std_msgs REQUIRED)
find_package(drdds REQUIRED)
set(CMAKE_MODULE_PATH "${_s10_orig_module_path}")

set(THIRD_PARTY ${CMAKE_CURRENT_SOURCE_DIR}/third_party)

include_directories(
  include/types
  include/utils
  interface/robot
  interface/ros
  interface/user_command
  interface/network
  state_machine
  run_policy
  ${THIRD_PARTY}/eigen/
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

set(RL_DEPLOY_SOURCES
  main.cpp
  include/utils/safe_controller.cpp
  interface/network/udp_server.cpp
  interface/robot/hardware/dds_interface.cpp
  interface/ros/ros_node.cpp
  interface/user_command/dds_command_interface.cpp
  interface/user_command/gamepad_interface.cpp
  interface/user_command/keyboard_interface.cpp
  run_policy/s10_policy_gains.cpp
  run_policy/s10_policy_runner.cpp
  state_machine/parameters/s10_control_parameters.cpp
  state_machine/quadruped_wheel/qw_state_machine.cpp
  state_machine/quadruped_wheel/qw_states.cpp
  state_machine/quadruped_wheel/rl_control_state.cpp
)

add_executable(rl_deploy ${RL_DEPLOY_SOURCES})

# Group TUs via CMake UNITY_BUILD (GROUP mode) into 5 evenly balanced parallel TUs
# (minimizing redundant C++17 STL reparsing and hyperthreading contention on 4-core/8-vCPU
# hosts) while keeping run_policy/s10_policy_gains.cpp completely isolated for near-instant
# incremental kp/kd rebuilds.
if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.18")
  set_target_properties(rl_deploy PROPERTIES
    UNITY_BUILD ON
    UNITY_BUILD_MODE GROUP
  )
  set_source_files_properties(
    run_policy/s10_policy_gains.cpp
    PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON
  )
  set_source_files_properties(
    interface/user_command/gamepad_interface.cpp
    interface/user_command/keyboard_interface.cpp
    PROPERTIES UNITY_GROUP "gamepad_io"
  )
  set_source_files_properties(
    include/utils/safe_controller.cpp
    state_machine/parameters/s10_control_parameters.cpp
    state_machine/quadruped_wheel/qw_states.cpp
    PROPERTIES UNITY_GROUP "states_core"
  )
  set_source_files_properties(
    main.cpp
    state_machine/quadruped_wheel/qw_state_machine.cpp
    state_machine/quadruped_wheel/rl_control_state.cpp
    PROPERTIES UNITY_GROUP "fsm_rl"
  )
  set_source_files_properties(
    interface/network/udp_server.cpp
    run_policy/s10_policy_runner.cpp
    PROPERTIES UNITY_GROUP "policy_net"
  )
  set_source_files_properties(
    interface/robot/hardware/dds_interface.cpp
    interface/ros/ros_node.cpp
    interface/user_command/dds_command_interface.cpp
    PROPERTIES UNITY_GROUP "ros_dds_io"
  )
endif()

add_library(onnxruntime SHARED IMPORTED)
set_target_properties(onnxruntime PROPERTIES IMPORTED_LOCATION "${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/libonnxruntime.so")

ament_target_dependencies(rl_deploy
  rcl
  std_msgs
  drdds
)
if(BUILD_PLATFORM STREQUAL "arm")
  target_link_libraries(rl_deploy
    onnxruntime
    -lpthread
    -lm
    -lrt
    -ldl
    -lstdc++
  )
else()
  target_link_libraries(rl_deploy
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
