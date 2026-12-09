cmake_minimum_required(VERSION 3.16)

# 配置选项
set(BUILD_PLATFORM "x86" CACHE STRING "Target platform (x86 or arm)")

if(BUILD_PLATFORM STREQUAL "arm")
  set(CMAKE_CXX_COMPILER "aarch64-linux-gnu-g++")
endif()

project(s10_sdk_deploy CXX)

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

# 查找依赖包
set(THREADS_PREFER_PTHREAD_FLAG TRUE)
find_package(ament_cmake_core REQUIRED)

set(THIRD_PARTY ${CMAKE_CURRENT_SOURCE_DIR}/third_party)

# 运行时路径设置
string(APPEND CMAKE_EXE_LINKER_FLAGS " -Wl,--disable-new-dtags")
find_program(_s10_ld_gold ld.gold)
if(_s10_ld_gold)
  execute_process(
    COMMAND "${CMAKE_CXX_COMPILER}" -fuse-ld=gold -Wl,--version
    RESULT_VARIABLE _s10_gold_rc
    OUTPUT_QUIET
    ERROR_QUIET
  )
  if(_s10_gold_rc EQUAL 0)
    string(APPEND CMAKE_EXE_LINKER_FLAGS " -fuse-ld=gold")
  endif()
endif()
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

set(CMAKE_INSTALL_RPATH
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/
  ../lib/onnxruntime/
)

option(CMAKE_UNITY_BUILD "Compile rl_deploy in balanced unity buckets" ON)
unset(_s10_jobs)
if("$ENV{CMAKE_BUILD_PARALLEL_LEVEL}" MATCHES "^[1-9][0-9]*$")
  set(_s10_jobs "$ENV{CMAKE_BUILD_PARALLEL_LEVEL}")
elseif("$ENV{MAKEFLAGS}" MATCHES "(^|[ \t])-j([1-9][0-9]*)")
  set(_s10_jobs "${CMAKE_MATCH_2}")
endif()

set(_s10_bucket_dds
  interface/rcl_node_wrapper.cpp
  interface/user_command/dds_command_interface.cpp
  interface/robot/hardware/dds_interface.cpp
)

if(DEFINED _s10_jobs AND _s10_jobs LESS_EQUAL 4)
  set(_s10_bucket_count 4)
  set(_s10_bucket_1
    interface/user_command/gamepad_interface.cpp
    state_machine/quadruped_wheel/standup_state.cpp
    state_machine/quadruped_wheel/liedown_state.cpp
  )
  set(_s10_bucket_2
    interface/network/udp_server.cpp
    run_policy/s10_policy_runner.cpp
    state_machine/quadruped_wheel/rl_control_state.cpp
  )
  set(_s10_bucket_3
    interface/user_command/keyboard_interface.cpp
    main.cpp
    include/utils/safe_controller.cpp
    state_machine/parameters/s10_control_parameters.cpp
    state_machine/state_base.cpp
    state_machine/state_machine_base.cpp
    state_machine/quadruped_wheel/qw_state_machine.cpp
    state_machine/quadruped_wheel/idle_state.cpp
    state_machine/quadruped_wheel/joint_damping_state.cpp
    interface/robot/hardware/s10_interface.cpp
  )
  set(_s10_bucket_4
    include/utils/mini_json.cpp
    ${_s10_bucket_dds}
  )
else()
  set(_s10_bucket_count 7)
  set(_s10_bucket_1
    interface/user_command/gamepad_interface.cpp
  )
  set(_s10_bucket_2
    include/utils/mini_json.cpp
    state_machine/parameters/s10_control_parameters.cpp
    state_machine/state_base.cpp
  )
  set(_s10_bucket_3
    interface/network/udp_server.cpp
  )
  set(_s10_bucket_4
    run_policy/s10_policy_runner.cpp
    state_machine/quadruped_wheel/rl_control_state.cpp
    interface/robot/hardware/s10_interface.cpp
  )
  set(_s10_bucket_5
    interface/user_command/keyboard_interface.cpp
    state_machine/quadruped_wheel/standup_state.cpp
    state_machine/quadruped_wheel/liedown_state.cpp
    state_machine/quadruped_wheel/idle_state.cpp
    state_machine/quadruped_wheel/joint_damping_state.cpp
  )
  set(_s10_bucket_6
    main.cpp
    include/utils/safe_controller.cpp
    state_machine/state_machine_base.cpp
    state_machine/quadruped_wheel/qw_state_machine.cpp
  )
  set(_s10_bucket_7 ${_s10_bucket_dds})
endif()

set(_s10_sources "")
if(CMAKE_UNITY_BUILD)
  set(_s10_unity_dir "${CMAKE_CURRENT_BINARY_DIR}/s10_unity")
  file(MAKE_DIRECTORY "${_s10_unity_dir}")
endif()
foreach(_bucket RANGE 1 ${_s10_bucket_count})
  if(CMAKE_UNITY_BUILD)
    set(_unity_file "${_s10_unity_dir}/s10_u${_bucket}.cxx")
    set(_unity_content "")
    foreach(_src IN LISTS _s10_bucket_${_bucket})
      string(APPEND _unity_content "#include \"${CMAKE_CURRENT_SOURCE_DIR}/${_src}\"\n")
    endforeach()
    set(_unity_previous "")
    if(EXISTS "${_unity_file}")
      file(READ "${_unity_file}" _unity_previous)
    endif()
    if(NOT "${_unity_previous}" STREQUAL "${_unity_content}")
      file(WRITE "${_unity_file}" "${_unity_content}")
    endif()
    list(APPEND _s10_sources "${_unity_file}")
  else()
    list(APPEND _s10_sources ${_s10_bucket_${_bucket}})
  endif()
endforeach()
list(APPEND _s10_sources run_policy/s10_policy_gains.cpp)

add_executable(rl_deploy ${_s10_sources})
set_target_properties(rl_deploy PROPERTIES UNITY_BUILD OFF)

target_include_directories(rl_deploy PRIVATE
  include/types
  include/utils
  interface/robot
  interface/robot/hardware
  interface/user_command
  interface/network
  state_machine
  state_machine/parameters
  run_policy
  ${THIRD_PARTY}/eigen/
  ${THIRD_PARTY}/gamepad/include
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/include
)

add_library(onnxruntime SHARED IMPORTED)
set_target_properties(onnxruntime PROPERTIES IMPORTED_LOCATION "${THIRD_PARTY}/onnxruntime//${BUILD_PLATFORM}/lib/libonnxruntime.so")

option(S10_FAST_C_DISCOVERY "Fast direct C dependency discovery" ON)

function(_s10_resolve_c_pkg out_ok out_inc out_libs out_libdir pkg hdr_rel)
  set(${out_ok} FALSE PARENT_SCOPE)
  foreach(_pfx IN LISTS _s10_prefixes)
    if(EXISTS "${_pfx}/include/${pkg}/${hdr_rel}")
      set(_inc "${_pfx}/include/${pkg}")
    elseif(EXISTS "${_pfx}/include/${hdr_rel}")
      set(_inc "${_pfx}/include")
    else()
      continue()
    endif()

    set(_libs "")
    foreach(_lib IN LISTS ARGN)
      set(_path "${_pfx}/lib/lib${_lib}.so")
      if(NOT EXISTS "${_path}")
        break()
      endif()
      list(APPEND _libs "${_path}")
    endforeach()
    list(LENGTH _libs _found)
    list(LENGTH ARGN _required)
    if(NOT _found EQUAL _required)
      continue()
    endif()

    set(${out_ok} TRUE PARENT_SCOPE)
    set(${out_inc} "${_inc}" PARENT_SCOPE)
    set(${out_libs} "${_libs}" PARENT_SCOPE)
    set(${out_libdir} "${_pfx}/lib" PARENT_SCOPE)
    if(EXISTS "${_pfx}/share/${pkg}/package.xml")
      set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
        "${_pfx}/share/${pkg}/package.xml")
    endif()
    return()
  endforeach()
endfunction()

if(S10_FAST_C_DISCOVERY AND NOT CMAKE_CROSSCOMPILING)
  if(UNIX)
    string(REPLACE ":" ";" _s10_ament_prefixes "$ENV{AMENT_PREFIX_PATH}")
  else()
    set(_s10_ament_prefixes "$ENV{AMENT_PREFIX_PATH}")
  endif()
  set(_s10_prefixes "${_s10_ament_prefixes};${CMAKE_PREFIX_PATH}")
  list(FILTER _s10_prefixes EXCLUDE REGEX "^$")
  list(REMOVE_DUPLICATES _s10_prefixes)

  set(_builtin_interfaces_hdr_ok FALSE)
  foreach(_pfx IN LISTS _s10_prefixes)
    if(EXISTS "${_pfx}/include/builtin_interfaces/builtin_interfaces/msg/time.h")
      set(_builtin_interfaces_inc "${_pfx}/include/builtin_interfaces")
    elseif(EXISTS "${_pfx}/include/builtin_interfaces/msg/time.h")
      set(_builtin_interfaces_inc "${_pfx}/include")
    else()
      continue()
    endif()
    set(_builtin_interfaces_hdr_ok TRUE)
    break()
  endforeach()

  _s10_resolve_c_pkg(_drdds_ok _drdds_inc _drdds_libs _drdds_libdir
    drdds drdds/msg/battery_data.h drdds__rosidl_typesupport_c drdds__rosidl_generator_c)
  _s10_resolve_c_pkg(_std_msgs_ok _std_msgs_inc _std_msgs_libs _std_msgs_libdir
    std_msgs std_msgs/msg/string.h std_msgs__rosidl_typesupport_c std_msgs__rosidl_generator_c)
  _s10_resolve_c_pkg(_rcl_ok _rcl_inc _rcl_libs _rcl_libdir rcl rcl/rcl.h rcl)
  _s10_resolve_c_pkg(_rmw_ok _rmw_inc _rmw_libs _rmw_libdir rmw rmw/rmw.h rmw)
  _s10_resolve_c_pkg(_rosidl_runtime_c_ok _rosidl_runtime_c_inc _rosidl_runtime_c_libs _rosidl_runtime_c_libdir
    rosidl_runtime_c rosidl_runtime_c/message_type_support_struct.h rosidl_runtime_c)
  _s10_resolve_c_pkg(_rcutils_ok _rcutils_inc _rcutils_libs _rcutils_libdir
    rcutils rcutils/allocator.h rcutils)
endif()

if(S10_FAST_C_DISCOVERY AND NOT CMAKE_CROSSCOMPILING AND _builtin_interfaces_hdr_ok
    AND _drdds_ok AND _std_msgs_ok AND _rcl_ok AND _rmw_ok AND _rosidl_runtime_c_ok AND _rcutils_ok)
  foreach(_pkg IN ITEMS drdds std_msgs rcl rmw rosidl_runtime_c rcutils)
    list(APPEND _s10_c_includes "${_${_pkg}_inc}")
    list(APPEND _s10_c_libs ${_${_pkg}_libs})
    list(APPEND _s10_c_libdirs "${_${_pkg}_libdir}")
  endforeach()

  list(APPEND _s10_c_includes "${_builtin_interfaces_inc}")
  foreach(_sub IN ITEMS
      rosidl_typesupport_interface rosidl_typesupport_c rosidl_dynamic_typesupport
      service_msgs type_description_interfaces geometry_msgs sensor_msgs
      tracetools rcl_yaml_param_parser)
    foreach(_pfx IN LISTS _s10_prefixes)
      if(IS_DIRECTORY "${_pfx}/include/${_sub}/${_sub}")
        list(APPEND _s10_c_includes "${_pfx}/include/${_sub}")
        break()
      elseif(IS_DIRECTORY "${_pfx}/include/${_sub}")
        list(APPEND _s10_c_includes "${_pfx}/include")
        break()
      endif()
    endforeach()
  endforeach()
  list(REMOVE_DUPLICATES _s10_c_includes)
  list(REMOVE_DUPLICATES _s10_c_libdirs)

  foreach(_dir IN LISTS _s10_c_libdirs)
    target_link_options(rl_deploy PRIVATE "-Wl,-rpath-link,${_dir}")
  endforeach()
  set_property(TARGET rl_deploy APPEND PROPERTY INSTALL_RPATH "${_s10_c_libdirs}")
  target_include_directories(rl_deploy SYSTEM PRIVATE ${_s10_c_includes})
  target_compile_definitions(rl_deploy PRIVATE DEFAULT_RMW_IMPLEMENTATION=rmw_fastrtps_cpp)
  target_link_libraries(rl_deploy onnxruntime ${_s10_c_libs} -lpthread -lm -lrt -ldl -lstdc++)
else()
  find_package(ament_cmake REQUIRED)
  find_package(rcl REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(drdds REQUIRED)
  ament_target_dependencies(rl_deploy rcl std_msgs drdds)
  target_link_libraries(rl_deploy onnxruntime -lpthread -lm -lrt -ldl -lstdc++)
endif()

install(TARGETS rl_deploy
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
