cmake_minimum_required(VERSION 3.10)

# 配置选项（在 project() 之前配置 ARM 交叉编译器）
set(BUILD_PLATFORM "x86" CACHE STRING "Target platform (x86 or arm)")

if(BUILD_PLATFORM STREQUAL "arm")
  if(NOT CMAKE_C_COMPILER)
    set(CMAKE_C_COMPILER "aarch64-linux-gnu-gcc")
  endif()
  if(NOT CMAKE_CXX_COMPILER)
    set(CMAKE_CXX_COMPILER "aarch64-linux-gnu-g++")
  endif()
endif()

# Safe sibling compiler-probe reuse: when building in a colcon workspace right
# after drdds on native Linux + Unix Makefiles with identical CMake version,
# identical compiler realpath, identical CXXFLAGS, and non-cross-compiling,
# reuse drdds's verified CMakeCXXCompiler.cmake & CMakeSystem.cmake to avoid
# repeating the C++ compiler ID/ABI probe (~140ms). Falls back 100% automatically
# to standard project() probing whenever ../drdds is absent or any check differs.
set(_s10_self_cmf "${CMAKE_CURRENT_BINARY_DIR}/CMakeFiles/${CMAKE_VERSION}")
set(_s10_sib_cmf "${CMAKE_CURRENT_BINARY_DIR}/../drdds/CMakeFiles/${CMAKE_VERSION}")
if(EXISTS "/proc/version"
   AND CMAKE_GENERATOR STREQUAL "Unix Makefiles"
   AND NOT CMAKE_TOOLCHAIN_FILE
   AND NOT CMAKE_CROSSCOMPILING
   AND NOT EXISTS "${_s10_self_cmf}/CMakeCXXCompiler.cmake"
   AND EXISTS "${_s10_sib_cmf}/CMakeCXXCompiler.cmake"
   AND EXISTS "${_s10_sib_cmf}/CMakeSystem.cmake")
  file(READ "${_s10_sib_cmf}/CMakeSystem.cmake" _s10_sib_sys_txt)
  set(_s10_arch_ok FALSE)
  if(_s10_sib_sys_txt MATCHES "set\\(CMAKE_HOST_SYSTEM_NAME \"Linux\"\\)"
     AND _s10_sib_sys_txt MATCHES "set\\(CMAKE_CROSSCOMPILING \"FALSE\"\\)")
    if(BUILD_PLATFORM STREQUAL "x86" AND _s10_sib_sys_txt MATCHES "set\\(CMAKE_HOST_SYSTEM_PROCESSOR \"(x86_64|amd64|AMD64)\"\\)")
      set(_s10_arch_ok TRUE)
    elseif(BUILD_PLATFORM STREQUAL "arm" AND _s10_sib_sys_txt MATCHES "set\\(CMAKE_HOST_SYSTEM_PROCESSOR \"(aarch64|arm64|ARM64)\"\\)")
      set(_s10_arch_ok TRUE)
    endif()
  endif()
  if(_s10_arch_ok)
    file(READ "${_s10_sib_cmf}/CMakeCXXCompiler.cmake" _s10_sib_cxx_txt)
    set(_s10_sib_cxx "")
    if(_s10_sib_cxx_txt MATCHES "set\\(CMAKE_CXX_COMPILER \"([^\"]+)\"\\)")
      set(_s10_sib_cxx "${CMAKE_MATCH_1}")
    endif()
    set(_s10_cur_cxx "${CMAKE_CXX_COMPILER}")
    if(NOT _s10_cur_cxx AND DEFINED ENV{CXX} AND NOT "$ENV{CXX}" STREQUAL "")
      set(_s10_cur_cxx "$ENV{CXX}")
    endif()
    if(NOT _s10_cur_cxx)
      find_program(_s10_found_cxx NAMES c++ g++)
      if(_s10_found_cxx)
        set(_s10_cur_cxx "${_s10_found_cxx}")
      endif()
    elseif(NOT IS_ABSOLUTE "${_s10_cur_cxx}")
      find_program(_s10_cur_cxx_abs NAMES "${_s10_cur_cxx}")
      if(_s10_cur_cxx_abs)
        set(_s10_cur_cxx "${_s10_cur_cxx_abs}")
      endif()
    endif()
    set(_s10_cxx_match FALSE)
    if(_s10_sib_cxx AND _s10_cur_cxx AND EXISTS "${_s10_sib_cxx}" AND EXISTS "${_s10_cur_cxx}")
      get_filename_component(_s10_sib_real "${_s10_sib_cxx}" REALPATH)
      get_filename_component(_s10_cur_real "${_s10_cur_cxx}" REALPATH)
      if("${_s10_sib_real}" STREQUAL "${_s10_cur_real}")
        set(_s10_cxx_match TRUE)
      endif()
    endif()
    # Ensure CXXFLAGS env and -DCMAKE_CXX_FLAGS match sibling CMakeCache
    # and reject ABI-altering flags (fallback to full project() probe).
    set(_s10_flags_match TRUE)
    set(_s10_effective_cxx_flags "")
    if(DEFINED CMAKE_CXX_FLAGS AND NOT "${CMAKE_CXX_FLAGS}" STREQUAL "")
      set(_s10_effective_cxx_flags "${CMAKE_CXX_FLAGS}")
    elseif(DEFINED ENV{CXXFLAGS} AND NOT "$ENV{CXXFLAGS}" STREQUAL "")
      set(_s10_effective_cxx_flags "$ENV{CXXFLAGS}")
    endif()
    set(_s10_sib_cxx_flags "")
    if(EXISTS "${CMAKE_CURRENT_BINARY_DIR}/../drdds/CMakeCache.txt")
      file(READ "${CMAKE_CURRENT_BINARY_DIR}/../drdds/CMakeCache.txt" _s10_sib_cache)
      if(_s10_sib_cache MATCHES "CMAKE_CXX_FLAGS:STRING=([^\n]*)")
        set(_s10_sib_cxx_flags "${CMAKE_MATCH_1}")
      endif()
    endif()
    if(NOT "${_s10_effective_cxx_flags}" STREQUAL "${_s10_sib_cxx_flags}")
      set(_s10_flags_match FALSE)
    endif()
    if(_s10_effective_cxx_flags MATCHES "(-stdlib=|_GLIBCXX_USE_CXX11_ABI|-m32|-m64|-mabi=)")
      set(_s10_flags_match FALSE)
    endif()
    if(_s10_cxx_match AND _s10_flags_match AND _s10_sib_cxx_txt MATCHES "set\\(CMAKE_CXX_COMPILER_LOADED 1\\)")
      include("${_s10_sib_cmf}/CMakeCXXCompiler.cmake")
      set(CMAKE_CXX_COMPILER "${_s10_sib_cxx}" CACHE FILEPATH "CXX compiler" FORCE)
      set(CMAKE_CXX_COMPILER_ID_RUN TRUE)
      set(CMAKE_CXX_COMPILER_FORCED TRUE)
      set(CMAKE_CXX_COMPILER_WORKS 1 CACHE INTERNAL "")
    endif()
    if(NOT DEFINED Python3_EXECUTABLE AND EXISTS "${CMAKE_CURRENT_BINARY_DIR}/../drdds/CMakeCache.txt")
      file(READ "${CMAKE_CURRENT_BINARY_DIR}/../drdds/CMakeCache.txt" _s10_sib_py_cache)
      set(_s10_py_exe "")
      if(_s10_sib_py_cache MATCHES "PYTHON_EXECUTABLE:FILEPATH=([^\n]+)")
        set(_s10_py_exe "${CMAKE_MATCH_1}")
      elseif(_s10_sib_py_cache MATCHES "Python3_EXECUTABLE:FILEPATH=([^\n]+)")
        set(_s10_py_exe "${CMAKE_MATCH_1}")
      endif()
      set(_s10_py_ver "")
      set(_s10_py_maj "")
      set(_s10_py_min "")
      set(_s10_py_pat "")
      set(_s10_py_sitelib "")
      if(_s10_sib_py_cache MATCHES "Python3_VERSION:INTERNAL=([^\n]+)")
        set(_s10_py_ver "${CMAKE_MATCH_1}")
      endif()
      if(_s10_sib_py_cache MATCHES "Python3_VERSION_MAJOR:INTERNAL=([^\n]+)")
        set(_s10_py_maj "${CMAKE_MATCH_1}")
      endif()
      if(_s10_sib_py_cache MATCHES "Python3_VERSION_MINOR:INTERNAL=([^\n]+)")
        set(_s10_py_min "${CMAKE_MATCH_1}")
      endif()
      if(_s10_sib_py_cache MATCHES "Python3_VERSION_PATCH:INTERNAL=([^\n]+)")
        set(_s10_py_pat "${CMAKE_MATCH_1}")
      endif()
      if(_s10_sib_py_cache MATCHES "Python3_SITELIB:INTERNAL=([^\n]+)")
        set(_s10_py_sitelib "${CMAKE_MATCH_1}")
      endif()
      if(_s10_py_exe AND EXISTS "${_s10_py_exe}")
        set(Python3_EXECUTABLE "${_s10_py_exe}" CACHE FILEPATH "Python3 interpreter" FORCE)
        set(PYTHON_EXECUTABLE "${_s10_py_exe}" CACHE FILEPATH "Python executable" FORCE)
        set(_s10_py_mod_dir "${CMAKE_CURRENT_BINARY_DIR}/_s10_cmake_modules")
        file(MAKE_DIRECTORY "${_s10_py_mod_dir}")
        file(WRITE "${_s10_py_mod_dir}/FindPython3.cmake" "
set(_s10_py_interp_only TRUE)
if(Python3_FIND_VERSION AND NOT \"${_s10_py_ver}\" STREQUAL \"\" AND \"${_s10_py_ver}\" VERSION_LESS Python3_FIND_VERSION)
  set(_s10_py_interp_only FALSE)
endif()
foreach(_c IN LISTS Python3_FIND_COMPONENTS)
  if(NOT \"\${_c}\" STREQUAL \"Interpreter\")
    set(_s10_py_interp_only FALSE)
  endif()
endforeach()
if(_s10_py_interp_only AND EXISTS \"${_s10_py_exe}\")
  set(Python3_FOUND TRUE)
  set(Python3_Interpreter_FOUND TRUE)
  set(Python3_EXECUTABLE \"${_s10_py_exe}\")
  if(NOT \"${_s10_py_ver}\" STREQUAL \"\")
    set(Python3_VERSION \"${_s10_py_ver}\")
  endif()
  if(NOT \"${_s10_py_maj}\" STREQUAL \"\")
    set(Python3_VERSION_MAJOR \"${_s10_py_maj}\")
  endif()
  if(NOT \"${_s10_py_min}\" STREQUAL \"\")
    set(Python3_VERSION_MINOR \"${_s10_py_min}\")
  endif()
  if(NOT \"${_s10_py_pat}\" STREQUAL \"\")
    set(Python3_VERSION_PATCH \"${_s10_py_pat}\")
  endif()
  if(NOT \"${_s10_py_sitelib}\" STREQUAL \"\")
    set(Python3_SITELIB \"${_s10_py_sitelib}\")
  endif()
  if(NOT TARGET Python3::Interpreter)
    add_executable(Python3::Interpreter IMPORTED)
    set_target_properties(Python3::Interpreter PROPERTIES IMPORTED_LOCATION \"${_s10_py_exe}\")
  endif()
  return()
endif()
include(\"\${CMAKE_ROOT}/Modules/FindPython3.cmake\")
")
        list(PREPEND CMAKE_MODULE_PATH "${_s10_py_mod_dir}")
      endif()
    endif()
  endif()
endif()

project(s10_sdk_deploy LANGUAGES CXX)

# Scope-safe find_package memoization: avoid ~100 redundant disk searches for
# already-loaded transitive ROS packages inside find_package(rclcpp / drdds).
macro(find_package _fp_pkg)
  set(_fp_elig_${_fp_pkg} TRUE)
  if("${_fp_pkg}" STREQUAL "Python3" OR "${_fp_pkg}" STREQUAL "PythonInterp" OR "${_fp_pkg}" STREQUAL "PythonLibs")
    set(_fp_elig_${_fp_pkg} FALSE)
  else()
    foreach(_fp_arg IN ITEMS ${ARGN})
      if(NOT "${_fp_arg}" MATCHES "^(QUIET|REQUIRED|CONFIG|NO_MODULE)$")
        set(_fp_elig_${_fp_pkg} FALSE)
        break()
      endif()
    endforeach()
  endif()
  if(_fp_elig_${_fp_pkg} AND DEFINED _S10_FP_MEMO_${_fp_pkg} AND ${_fp_pkg}_FOUND)
    # Package already found in this lexical scope.
  else()
    _find_package("${_fp_pkg}" ${ARGN})
    if(_fp_elig_${_fp_pkg} AND ${_fp_pkg}_FOUND)
      set(_S10_FP_MEMO_${_fp_pkg} TRUE)
    endif()
  endif()
endmacro()

# 设置C++标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 默认构建类型
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# 警告忽略和编译选项（严格保持 -O3 -DNDEBUG -std=gnu++17 -w -fPIC）
add_definitions(-w)
add_compile_options(-fPIC -pipe -fno-canonical-system-headers)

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

# 子目录（完整保留 third_party/gamepad 全部 4 个 .cpp 编译为静态库 interface）
add_subdirectory(interface)

# 运行时路径设置
set(CMAKE_EXE_LINKER_FLAGS "-Wl,--disable-new-dtags")
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

set(CMAKE_INSTALL_RPATH
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/
  ../lib/onnxruntime/
)

# 按 4 物理核单波次 LPT 均衡拆分独立 OBJECT 编译单元，消除 libinterface.a 串行屏障：
#   核 0: rl_states_ctrl   (状态机、控制与 Eigen 适配层，零 rclcpp 头文件)
#   核 1: rl_dds           (纯 rclcpp::Node + PublisherBase/SubscriptionBase + link-time typesupport + Serialization<T>，零 Eigen 头文件)
#   核 2: rl_gamepad       (独占编译真实 include/utils/json.hpp / nlohmann::json) + interface(4 gamepad .cpp)
#   核 3: rl_policy_runner (真实 onnxruntime_cxx_api.h + <Eigen/LU>) + rl_io + rl_policy_gains
add_library(rl_states_ctrl OBJECT
  state_machine/quadruped_wheel/qw_states.cpp
  state_machine/quadruped_wheel/rl_control_state.cpp
  state_machine/quadruped_wheel/qw_state_machine.cpp
  state_machine/parameters/s10_control_parameters.cpp
  include/utils/safe_controller.cpp
  interface/robot/hardware/dds_interface.cpp
  main.cpp
)
set_target_properties(rl_states_ctrl PROPERTIES
  UNITY_BUILD ON
  UNITY_BUILD_BATCH_SIZE 8
)

add_library(rl_dds OBJECT
  interface/robot/hardware/dds_node_bridge.cpp
  interface/user_command/dds_command_interface.cpp
)
set_target_properties(rl_dds PROPERTIES
  UNITY_BUILD ON
  UNITY_BUILD_BATCH_SIZE 4
)
ament_target_dependencies(rl_dds rclcpp std_msgs drdds)

add_library(rl_gamepad OBJECT interface/user_command/gamepad_interface.cpp)

add_library(rl_policy_runner OBJECT run_policy/s10_policy_runner.cpp)

add_library(rl_io OBJECT
  interface/network/udp_server.cpp
  interface/user_command/keyboard_interface.cpp
  interface/user_command/gamepad_protocol.cpp
)
set_target_properties(rl_io PROPERTIES
  UNITY_BUILD ON
  UNITY_BUILD_BATCH_SIZE 4
)

# 独立 kp/kd 纯 POD 叶编译单元：跳过 PCH 与 Unity 合并，零重型头文件
add_library(rl_policy_gains OBJECT run_policy/s10_policy_gains.cpp)
set_source_files_properties(
  run_policy/s10_policy_gains.cpp
  PROPERTIES
    SKIP_PRECOMPILE_HEADERS ON
    SKIP_UNITY_BUILD_INCLUSION ON
)

add_executable(rl_deploy
  $<TARGET_OBJECTS:rl_states_ctrl>
  $<TARGET_OBJECTS:rl_dds>
  $<TARGET_OBJECTS:rl_gamepad>
  $<TARGET_OBJECTS:rl_policy_runner>
  $<TARGET_OBJECTS:rl_io>
  $<TARGET_OBJECTS:rl_policy_gains>
)

add_library(onnxruntime SHARED IMPORTED)
set_target_properties(onnxruntime PROPERTIES IMPORTED_LOCATION "${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/libonnxruntime.so")

ament_target_dependencies(rl_deploy
  rclcpp
  std_msgs
  drdds
)

target_link_libraries(rl_deploy
  interface
  onnxruntime
  -lpthread
  -lm
  -lrt
  -ldl
  -lstdc++
)

install(TARGETS rl_deploy
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
