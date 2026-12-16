cmake_minimum_required(VERSION 3.10)

# Configure platform & cross-compiler BEFORE project() so CMake detects the target
# compiler cleanly in one pass (without post-project() override bugs or double-configure).
set(BUILD_PLATFORM "x86" CACHE STRING "Target platform (x86 or arm)")
if(BUILD_PLATFORM STREQUAL "arm")
  if(NOT CMAKE_CXX_COMPILER)
    if(CMAKE_HOST_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$")
      find_program(_s10_arm_cxx NAMES g++ c++ aarch64-linux-gnu-g++)
    else()
      find_program(_s10_arm_cxx NAMES aarch64-linux-gnu-g++ g++)
    endif()
    if(_s10_arm_cxx)
      set(CMAKE_CXX_COMPILER "${_s10_arm_cxx}" CACHE FILEPATH "C++ compiler" FORCE)
    else()
      set(CMAKE_CXX_COMPILER "aarch64-linux-gnu-g++")
    endif()
  endif()
endif()

project(s10_sdk_deploy LANGUAGES CXX)

# 设置C++标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 默认构建类型
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
# 警告忽略和编译选项（严格保持 Release -O3 -DNDEBUG -std=gnu++17 -fPIC）
add_definitions(-w)
add_compile_options(-fPIC)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-fno-canonical-system-headers -pipe)
endif()

# ---------------------------------------------------------------------------
# Pure-CMake heterogeneous CPU topology detection (RK3588 4xA76 + 4xA55, etc.)
# Zero subprocesses; strictly respects existing taskset / Cpus_allowed_list.
# ---------------------------------------------------------------------------
set(_s10_is_hetero 0)
set(_s10_big_cpus "")
set(_s10_big_count 4)
set(_s10_eff_cpus 4)
set(_s10_allowed_cpus "")

if(EXISTS "/proc/self/status")
  file(READ "/proc/self/status" _s10_proc_status)
  if(_s10_proc_status MATCHES "Cpus_allowed_list:[ \t]*([0-9,\\-]+)")
    set(_s10_raw_list "${CMAKE_MATCH_1}")
    string(REPLACE "," ";" _s10_ranges "${_s10_raw_list}")
    foreach(_r IN LISTS _s10_ranges)
      if(_r MATCHES "^([0-9]+)-([0-9]+)$")
        set(_lo "${CMAKE_MATCH_1}")
        set(_hi "${CMAKE_MATCH_2}")
        foreach(_c RANGE ${_lo} ${_hi})
          list(APPEND _s10_allowed_cpus "${_c}")
        endforeach()
      elseif(_r MATCHES "^[0-9]+$")
        list(APPEND _s10_allowed_cpus "${_r}")
      endif()
    endforeach()
  endif()
endif()

list(LENGTH _s10_allowed_cpus _s10_allowed_len)
if(_s10_allowed_len GREATER 0)
  set(_s10_eff_cpus ${_s10_allowed_len})
  # Helper to count distinct physical cores among a list of logical CPU IDs
  macro(_s10_count_phys_cores out_var cpu_list_var)
    set(_s10_pkeys "")
    foreach(_pc IN LISTS ${cpu_list_var})
      set(_cid_f "/sys/devices/system/cpu/cpu${_pc}/topology/core_id")
      set(_pid_f "/sys/devices/system/cpu/cpu${_pc}/topology/physical_package_id")
      if(EXISTS "${_cid_f}")
        file(READ "${_cid_f}" _cid_v)
        string(STRIP "${_cid_v}" _cid_v)
        set(_pid_v "0")
        if(EXISTS "${_pid_f}")
          file(READ "${_pid_f}" _pid_v)
          string(STRIP "${_pid_v}" _pid_v)
        endif()
        list(APPEND _s10_pkeys "${_pid_v}:${_cid_v}")
      else()
        list(APPEND _s10_pkeys "cpu:${_pc}")
      endif()
    endforeach()
    if(_s10_pkeys)
      list(REMOVE_DUPLICATES _s10_pkeys)
      list(LENGTH _s10_pkeys ${out_var})
    else()
      set(${out_var} 1)
    endif()
  endmacro()

  _s10_count_phys_cores(_s10_big_count _s10_allowed_cpus)
  if(_s10_allowed_len GREATER 1)
    # Method 1: ARM64 MIDR_EL1 silicon part ID (Cortex-A76=0xd0b, Cortex-A55=0xd05, etc.)
    set(_s10_big_list "")
    set(_s10_little_list "")
    set(_s10_big_parts 3336 3337 3338 3339 3340 3341 3342 3392 3393 3396 3399 3400 3401 3402 3403 3404 3405 3406 3407 3456 3457 3458 3460 3461 3463)
    set(_s10_little_parts 3331 3332 3333 3335 3398)
    foreach(_c IN LISTS _s10_allowed_cpus)
      set(_midr_f "/sys/devices/system/cpu/cpu${_c}/regs/identification/midr_el1")
      if(EXISTS "${_midr_f}")
        file(READ "${_midr_f}" _midr_hex)
        string(STRIP "${_midr_hex}" _midr_hex)
        if(_midr_hex MATCHES "^0[xX][0-9a-fA-F]+$")
          math(EXPR _part "(${_midr_hex} >> 4) & 4095")
          if(_part IN_LIST _s10_big_parts)
            list(APPEND _s10_big_list "${_c}")
          elseif(_part IN_LIST _s10_little_parts)
            list(APPEND _s10_little_list "${_c}")
          endif()
        endif()
      endif()
    endforeach()
    list(LENGTH _s10_big_list _n_big)
    list(LENGTH _s10_little_list _n_lit)
    if(_n_big GREATER 0 AND _n_lit GREATER 0)
      set(_s10_is_hetero 1)
      string(REPLACE ";" "," _s10_big_cpus "${_s10_big_list}")
      _s10_count_phys_cores(_s10_big_count _s10_big_list)
    else()
      # Method 2: sysfs cpu_capacity fallback (require >= 1.5x ratio across >= 2 tiers)
      set(_cap_min 999999999)
      set(_cap_max 0)
      set(_cap_ok TRUE)
      foreach(_c IN LISTS _s10_allowed_cpus)
        set(_cap_f "/sys/devices/system/cpu/cpu${_c}/cpu_capacity")
        if(EXISTS "${_cap_f}")
          file(READ "${_cap_f}" _cap_val)
          string(STRIP "${_cap_val}" _cap_val)
          if(_cap_val MATCHES "^[0-9]+$")
            set(_s10_cap_${_c} ${_cap_val})
            if(_cap_val LESS _cap_min)
              set(_cap_min ${_cap_val})
            endif()
            if(_cap_val GREATER _cap_max)
              set(_cap_max ${_cap_val})
            endif()
          else()
            set(_cap_ok FALSE)
          endif()
        else()
          set(_cap_ok FALSE)
        endif()
      endforeach()
      if(_cap_ok AND _cap_min GREATER 0)
        math(EXPR _lhs "${_cap_max} * 2")
        math(EXPR _rhs "${_cap_min} * 3")
        if(_lhs GREATER_EQUAL _rhs)
          math(EXPR _thresh "(${_cap_min} + ${_cap_max}) / 2")
          set(_s10_big_list "")
          set(_s10_little_list "")
          foreach(_c IN LISTS _s10_allowed_cpus)
            if(_s10_cap_${_c} GREATER _thresh)
              list(APPEND _s10_big_list "${_c}")
            else()
              list(APPEND _s10_little_list "${_c}")
            endif()
          endforeach()
          list(LENGTH _s10_big_list _n_big)
          list(LENGTH _s10_little_list _n_lit)
          if(_n_big GREATER 0 AND _n_lit GREATER 0)
            set(_s10_is_hetero 1)
            string(REPLACE ";" "," _s10_big_cpus "${_s10_big_list}")
            _s10_count_phys_cores(_s10_big_count _s10_big_list)
          endif()
        endif()
      endif()
    endif()
  endif()
endif()

# ---------------------------------------------------------------------------
# Fast zero-subprocess ROS 2 C-API dependency resolver (Humble & Jazzy).
# Resolves only the 8 ROS 2 C libraries & header directories actually used by
# rl_deploy directly from CMAKE_PREFIX_PATH / AMENT_PREFIX_PATH (~5ms vs ~550ms
# for 201 transitive find_package calls + 60+ unused .so links).
# Falls back seamlessly to standard find_package(ament_cmake/rcl/std_msgs/drdds)
# if any required header or library is missing.
# ---------------------------------------------------------------------------
set(_s10_search_prefixes "")
foreach(_p IN LISTS CMAKE_PREFIX_PATH)
  if(_p AND EXISTS "${_p}")
    list(APPEND _s10_search_prefixes "${_p}")
  endif()
endforeach()
foreach(_env_var AMENT_PREFIX_PATH CMAKE_PREFIX_PATH)
  if(DEFINED ENV{${_env_var}})
    string(REPLACE ":" ";" _env_list "$ENV{${_env_var}}")
    foreach(_p IN LISTS _env_list)
      if(_p AND EXISTS "${_p}")
        list(APPEND _s10_search_prefixes "${_p}")
      endif()
    endforeach()
  endif()
endforeach()
if(_s10_search_prefixes)
  list(REMOVE_DUPLICATES _s10_search_prefixes)
endif()

set(_s10_fast_deps_ok TRUE)
set(_s10_ros_inc_dirs "")
set(_s10_ros_libs "")
set(_s10_ros_lib_dirs "")

# Required C-API headers (pkg:header)
foreach(_pair
  "rcl:rcl/rcl.h"
  "rcutils:rcutils/allocator.h"
  "rmw:rmw/rmw.h"
  "rosidl_runtime_c:rosidl_runtime_c/message_type_support_struct.h"
  "rosidl_typesupport_interface:rosidl_typesupport_interface/macros.h"
  "builtin_interfaces:builtin_interfaces/msg/time.h"
  "rcl_yaml_param_parser:rcl_yaml_param_parser/types.h"
  "std_msgs:std_msgs/msg/string.h"
  "drdds:drdds/msg/joints_data.h"
)
  string(REPLACE ":" ";" _kv "${_pair}")
  list(GET _kv 0 _pkg)
  list(GET _kv 1 _hdr)
  set(_found_inc "")
  foreach(_pfx IN LISTS _s10_search_prefixes)
    if(EXISTS "${_pfx}/include/${_pkg}/${_hdr}")
      set(_found_inc "${_pfx}/include/${_pkg}")
      break()
    elseif(EXISTS "${_pfx}/include/${_hdr}")
      set(_found_inc "${_pfx}/include")
      break()
    endif()
  endforeach()
  if(_found_inc)
    list(APPEND _s10_ros_inc_dirs "${_found_inc}")
  else()
    set(_s10_fast_deps_ok FALSE)
  endif()
endforeach()

# Optional Jazzy+ C-API headers referenced transitively by <rcl/rcl.h>
foreach(_pair
  "type_description_interfaces:type_description_interfaces/msg/type_description.h"
  "service_msgs:service_msgs/msg/service_event_info.h"
  "rosidl_dynamic_typesupport:rosidl_dynamic_typesupport/types.h"
)
  string(REPLACE ":" ";" _kv "${_pair}")
  list(GET _kv 0 _pkg)
  list(GET _kv 1 _hdr)
  foreach(_pfx IN LISTS _s10_search_prefixes)
    if(EXISTS "${_pfx}/include/${_pkg}/${_hdr}")
      list(APPEND _s10_ros_inc_dirs "${_pfx}/include/${_pkg}")
      break()
    elseif(EXISTS "${_pfx}/include/${_hdr}")
      list(APPEND _s10_ros_inc_dirs "${_pfx}/include")
      break()
    endif()
  endforeach()
endforeach()

# Required C-API shared libraries
foreach(_libname
  rcl
  rcutils
  rmw
  rosidl_runtime_c
  std_msgs__rosidl_generator_c
  std_msgs__rosidl_typesupport_c
  drdds__rosidl_generator_c
  drdds__rosidl_typesupport_c
)
  set(_found_lib "")
  foreach(_pfx IN LISTS _s10_search_prefixes)
    if(EXISTS "${_pfx}/lib/lib${_libname}.so")
      set(_found_lib "${_pfx}/lib/lib${_libname}.so")
      list(APPEND _s10_ros_lib_dirs "${_pfx}/lib")
      break()
    endif()
  endforeach()
  if(_found_lib)
    list(APPEND _s10_ros_libs "${_found_lib}")
  else()
    set(_s10_fast_deps_ok FALSE)
  endif()
endforeach()

if(_s10_ros_inc_dirs)
  list(REMOVE_DUPLICATES _s10_ros_inc_dirs)
endif()
if(_s10_ros_lib_dirs)
  list(REMOVE_DUPLICATES _s10_ros_lib_dirs)
endif()

# Locate ament_package templates for pure-CMake package metadata install when fast path is active
set(_s10_ament_pkg_tmpl_dir "")
if(_s10_fast_deps_ok)
  foreach(_pfx IN LISTS _s10_search_prefixes)
    file(GLOB _cand_tmpls "${_pfx}/lib/python*/site-packages/ament_package/template/package_level")
    if(_cand_tmpls)
      list(GET _cand_tmpls 0 _s10_ament_pkg_tmpl_dir)
      break()
    endif()
  endforeach()
  if(NOT _s10_ament_pkg_tmpl_dir OR NOT EXISTS "${_s10_ament_pkg_tmpl_dir}/local_setup.sh.in")
    set(_s10_fast_deps_ok FALSE)
  endif()
endif()

# Fallback to standard ament_cmake / find_package if fast path could not verify everything
if(NOT _s10_fast_deps_ok)
  find_package(ament_cmake REQUIRED)
  find_package(rcl REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(drdds REQUIRED)
endif()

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
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/include
)
if(_s10_fast_deps_ok)
  include_directories(SYSTEM ${_s10_ros_inc_dirs})
endif()

# 运行时路径设置
set(CMAKE_EXE_LINKER_FLAGS "-Wl,--disable-new-dtags")
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

set(CMAKE_INSTALL_RPATH
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/
  ../lib/onnxruntime/
  ${_s10_ros_lib_dirs}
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

# Balanced Unity grouping with run_policy/s10_policy_gains.cpp strictly isolated for
# near-instant incremental kp/kd rebuilds:
# - On 4-core / 4-big-core heterogeneous systems (RK3588 4xA76): 4 balanced Unity groups
#   complete in ONE single wave on the 4 big cores (eliminating Wave 2 tail completely).
# - On >=6 homogeneous cores: 6 balanced Unity groups maximize multi-core speed.
if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.18")
  set_target_properties(rl_deploy PROPERTIES
    UNITY_BUILD ON
    UNITY_BUILD_MODE GROUP
  )
  set_source_files_properties(
    run_policy/s10_policy_gains.cpp
    PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON
  )
  if(_s10_big_count GREATER_EQUAL 6)
    # 7 balanced LPT Unity groups (~650-800ms solo each) for 6-8+ homogeneous cores
    set_source_files_properties(
      interface/user_command/gamepad_interface.cpp
      PROPERTIES UNITY_GROUP "g0_gamepad"
    )
    set_source_files_properties(
      state_machine/quadruped_wheel/qw_states.cpp
      PROPERTIES UNITY_GROUP "g1_states"
    )
    set_source_files_properties(
      interface/robot/hardware/dds_interface.cpp
      interface/user_command/dds_command_interface.cpp
      state_machine/parameters/s10_control_parameters.cpp
      PROPERTIES UNITY_GROUP "g2_dds"
    )
    set_source_files_properties(
      run_policy/s10_policy_runner.cpp
      interface/user_command/keyboard_interface.cpp
      PROPERTIES UNITY_GROUP "g3_policy_kb"
    )
    set_source_files_properties(
      state_machine/quadruped_wheel/qw_state_machine.cpp
      main.cpp
      PROPERTIES UNITY_GROUP "g4_fsm_main"
    )
    set_source_files_properties(
      interface/network/udp_server.cpp
      interface/ros/ros_node.cpp
      PROPERTIES UNITY_GROUP "g5_net_ros"
    )
    set_source_files_properties(
      include/utils/safe_controller.cpp
      state_machine/quadruped_wheel/rl_control_state.cpp
      PROPERTIES UNITY_GROUP "g6_safe_rl"
    )
  else()
    # 4 tightly balanced LPT Unity groups (~1020ms solo each -> single wave on 4 big cores!).
    # Keeps all ROS 2 C-API files together in g3 so <rcl/rcl.h> (565 headers) is parsed only once.
    set_source_files_properties(
      interface/network/udp_server.cpp
      include/utils/safe_controller.cpp
      interface/user_command/keyboard_interface.cpp
      main.cpp
      state_machine/parameters/s10_control_parameters.cpp
      PROPERTIES UNITY_GROUP "g0_udp_safe_kb"
    )
    set_source_files_properties(
      interface/user_command/gamepad_interface.cpp
      state_machine/quadruped_wheel/qw_state_machine.cpp
      PROPERTIES UNITY_GROUP "g1_gamepad_fsm"
    )
    set_source_files_properties(
      state_machine/quadruped_wheel/qw_states.cpp
      run_policy/s10_policy_runner.cpp
      state_machine/quadruped_wheel/rl_control_state.cpp
      PROPERTIES UNITY_GROUP "g2_states_policy"
    )
    set_source_files_properties(
      interface/robot/hardware/dds_interface.cpp
      interface/ros/ros_node.cpp
      interface/user_command/dds_command_interface.cpp
      PROPERTIES UNITY_GROUP "g3_dds_ros"
    )
  endif()
endif()

# Pin rl_deploy compilation to big cores ONLY on heterogeneous SoCs (e.g., RK3588 4xA76+4xA55)
# when current taskset mask spans both big and little cores. Zero overhead on homogeneous CPUs.
if(_s10_is_hetero EQUAL 1 AND _s10_big_cpus)
  find_program(_s10_taskset_exe NAMES taskset)
  if(_s10_taskset_exe)
    execute_process(
      COMMAND "${_s10_taskset_exe}" -c "${_s10_big_cpus}" true
      RESULT_VARIABLE _s10_ts_rc
      OUTPUT_QUIET ERROR_QUIET
    )
    if(_s10_ts_rc EQUAL 0)
      set_target_properties(rl_deploy PROPERTIES
        CXX_COMPILER_LAUNCHER "${_s10_taskset_exe};-c;${_s10_big_cpus}"
      )
    endif()
  endif()
endif()

add_library(onnxruntime SHARED IMPORTED)
set_target_properties(onnxruntime PROPERTIES
  IMPORTED_LOCATION "${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/libonnxruntime.so"
)

if(_s10_fast_deps_ok)
  target_link_libraries(rl_deploy
    ${_s10_ros_libs}
    onnxruntime
    -lpthread
    -lm
    -lrt
    -ldl
    -lstdc++
  )
else()
  ament_target_dependencies(rl_deploy
    rcl
    std_msgs
    drdds
  )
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

if(_s10_fast_deps_ok)
  # Pure-CMake equivalent of ament_package() (installs exact same ament index, hooks,
  # local_setup.*, package.dsv, package.xml, and CMake config files with zero Python calls).
  set(_s10_pkg_ver "1.4.1")
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/package.xml")
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/package.xml" _s10_pkg_xml)
    if(_s10_pkg_xml MATCHES "<version>([^<]+)</version>")
      set(_s10_pkg_ver "${CMAKE_MATCH_1}")
    endif()
  endif()

  set(_s10_meta_dir "${CMAKE_CURRENT_BINARY_DIR}/_s10_ament")
  file(MAKE_DIRECTORY "${_s10_meta_dir}/index" "${_s10_meta_dir}/env" "${_s10_meta_dir}/cmake" "${_s10_meta_dir}/pkg")

  # 1. ament_index resources
  file(WRITE "${_s10_meta_dir}/index/packages_${PROJECT_NAME}" "")
  file(WRITE "${_s10_meta_dir}/index/run_deps_${PROJECT_NAME}"
    "rcl;rmw;rcutils;rosidl_runtime_c;std_msgs;drdds;ament_lint_auto;ament_lint_common")
  set(_s10_parent_pfx "$ENV{AMENT_PREFIX_PATH}")
  file(WRITE "${_s10_meta_dir}/index/parent_pfx_${PROJECT_NAME}" "${_s10_parent_pfx}")

  install(FILES "${_s10_meta_dir}/index/packages_${PROJECT_NAME}"
    DESTINATION "share/ament_index/resource_index/packages" RENAME "${PROJECT_NAME}")
  install(FILES "${_s10_meta_dir}/index/run_deps_${PROJECT_NAME}"
    DESTINATION "share/ament_index/resource_index/package_run_dependencies" RENAME "${PROJECT_NAME}")
  install(FILES "${_s10_meta_dir}/index/parent_pfx_${PROJECT_NAME}"
    DESTINATION "share/ament_index/resource_index/parent_prefix_path" RENAME "${PROJECT_NAME}")

  # 2. environment hooks
  file(WRITE "${_s10_meta_dir}/env/ament_prefix_path.sh"
    "ament_prepend_unique_value AMENT_PREFIX_PATH \"$AMENT_CURRENT_PREFIX\"\n")
  file(WRITE "${_s10_meta_dir}/env/ament_prefix_path.dsv"
    "prepend-non-duplicate;AMENT_PREFIX_PATH;\n")
  file(WRITE "${_s10_meta_dir}/env/path.sh"
    "if [ -d \"$AMENT_CURRENT_PREFIX/bin\" ]; then\n  ament_prepend_unique_value PATH \"$AMENT_CURRENT_PREFIX/bin\"\nfi\n")
  file(WRITE "${_s10_meta_dir}/env/path.dsv"
    "prepend-non-duplicate-if-exists;PATH;bin\n")
  install(FILES
    "${_s10_meta_dir}/env/ament_prefix_path.sh"
    "${_s10_meta_dir}/env/ament_prefix_path.dsv"
    "${_s10_meta_dir}/env/path.sh"
    "${_s10_meta_dir}/env/path.dsv"
    DESTINATION "share/${PROJECT_NAME}/environment"
  )

  # 3. local_setup.{sh,bash,zsh,dsv} & package.dsv
  set(AMENT_ENVIRONMENT_HOOKS
    "share/${PROJECT_NAME}/environment/ament_prefix_path.sh"
    "share/${PROJECT_NAME}/environment/path.sh")
  set(AMENT_ENVIRONMENT_HOOKS_SCRIPT "")
  foreach(_hk IN LISTS AMENT_ENVIRONMENT_HOOKS)
    set(AMENT_ENVIRONMENT_HOOKS_SCRIPT "${AMENT_ENVIRONMENT_HOOKS_SCRIPT}_ament_prefix_sh_source_script \"\$AMENT_CURRENT_PREFIX/${_hk}\"\n")
  endforeach()
  set(AMENT_ENVIRONMENT_HOOKS_SH "${AMENT_ENVIRONMENT_HOOKS_SCRIPT}")
  set(AMENT_ENVIRONMENT_HOOKS_BASH "")
  set(AMENT_ENVIRONMENT_HOOKS_ZSH "")
  set(AMENT_PACKAGE_ENVIRONMENT_HOOKS_SH "${AMENT_ENVIRONMENT_HOOKS_SCRIPT}")
  set(AMENT_PACKAGE_ENVIRONMENT_HOOKS_BASH "")
  set(AMENT_PACKAGE_ENVIRONMENT_HOOKS_ZSH "")
  set(AMENT_CURRENT_PREFIX "${CMAKE_INSTALL_PREFIX}")
  foreach(_ext sh bash zsh)
    if(EXISTS "${_s10_ament_pkg_tmpl_dir}/local_setup.${_ext}.in")
      configure_file(
        "${_s10_ament_pkg_tmpl_dir}/local_setup.${_ext}.in"
        "${_s10_meta_dir}/pkg/local_setup.${_ext}"
        @ONLY
      )
    endif()
  endforeach()
  file(WRITE "${_s10_meta_dir}/pkg/local_setup.dsv"
    "source;share/${PROJECT_NAME}/environment/ament_prefix_path.sh\n"
    "source;share/${PROJECT_NAME}/environment/path.sh\n")
  file(WRITE "${_s10_meta_dir}/pkg/package.dsv"
    "source;share/${PROJECT_NAME}/local_setup.bash\n"
    "source;share/${PROJECT_NAME}/local_setup.dsv\n"
    "source;share/${PROJECT_NAME}/local_setup.sh\n"
    "source;share/${PROJECT_NAME}/local_setup.zsh\n")
  install(FILES
    "${_s10_meta_dir}/pkg/local_setup.sh"
    "${_s10_meta_dir}/pkg/local_setup.bash"
    "${_s10_meta_dir}/pkg/local_setup.zsh"
    "${_s10_meta_dir}/pkg/local_setup.dsv"
    "${_s10_meta_dir}/pkg/package.dsv"
    "${CMAKE_CURRENT_SOURCE_DIR}/package.xml"
    DESTINATION "share/${PROJECT_NAME}"
  )

  # 4. CMake package config files
  file(WRITE "${_s10_meta_dir}/cmake/${PROJECT_NAME}Config.cmake"
    "if(_${PROJECT_NAME}_CONFIG_INCLUDED)\n  return()\nendif()\n"
    "set(_${PROJECT_NAME}_CONFIG_INCLUDED TRUE)\n"
    "set(${PROJECT_NAME}_FOUND TRUE)\n")
  file(WRITE "${_s10_meta_dir}/cmake/${PROJECT_NAME}Config-version.cmake"
    "set(PACKAGE_VERSION \"${_s10_pkg_ver}\")\n"
    "set(PACKAGE_VERSION_EXACT False)\n"
    "set(PACKAGE_VERSION_COMPATIBLE False)\n"
    "if(\"\${PACKAGE_FIND_VERSION}\" VERSION_EQUAL \"\${PACKAGE_VERSION}\")\n"
    "  set(PACKAGE_VERSION_EXACT True)\n  set(PACKAGE_VERSION_COMPATIBLE True)\nendif()\n"
    "if(\"\${PACKAGE_FIND_VERSION}\" VERSION_LESS \"\${PACKAGE_VERSION}\")\n"
    "  set(PACKAGE_VERSION_COMPATIBLE True)\nendif()\n")
  install(FILES
    "${_s10_meta_dir}/cmake/${PROJECT_NAME}Config.cmake"
    "${_s10_meta_dir}/cmake/${PROJECT_NAME}Config-version.cmake"
    DESTINATION "share/${PROJECT_NAME}/cmake"
  )
else()
  ament_package()
endif()
