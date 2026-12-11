cmake_minimum_required(VERSION 3.10)
project(drdds)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(POLICY CMP0148)
  cmake_policy(SET CMP0148 OLD)
endif()

# Single-subprocess Python3 + NumPy discovery BEFORE find_package(ament_cmake):
# Respects active PATH (matching CMP0094 NEW + Python3_FIND_UNVERSIONED_NAMES FIRST)
# and eliminates ~10-15 redundant FindPython3 / py3versions / double-NumPy probes
# across ament_cmake_core and all ROSIDL generator extensions (falls back cleanly to
# standard FindPython3.cmake if any requested component is unresolved).
set(_drdds_orig_module_path "${CMAKE_MODULE_PATH}")
if(POLICY CMP0094)
  cmake_policy(SET CMP0094 NEW)
endif()
set(Python3_FIND_UNVERSIONED_NAMES FIRST)

if(Python3_EXECUTABLE AND EXISTS "${Python3_EXECUTABLE}")
  set(_drdds_py3_exe "${Python3_EXECUTABLE}")
else()
  find_program(_drdds_py3_exe NAMES python3)
endif()

if(_drdds_py3_exe)
  execute_process(
    COMMAND "${_drdds_py3_exe}" -c
      "import os,sys,sysconfig; v=sys.version_info; inc=sysconfig.get_path('include') or ''; soabi=sysconfig.get_config_var('SOABI') or ''; libdir=sysconfig.get_config_var('LIBDIR') or ''; libpl=sysconfig.get_config_var('LIBPL') or ''; ma=sysconfig.get_config_var('MULTIARCH') or ''; ldlib=sysconfig.get_config_var('LDLIBRARY') or ''; dirs=[libdir, os.path.join(libdir, ma) if (libdir and ma) else '', libpl]; cands=[os.path.join(d,ldlib) for d in dirs if d and ldlib]; libp=next((p for p in cands if os.path.exists(p)), ''); stdlib=sysconfig.get_path('stdlib') or ''; stdarch=sysconfig.get_path('platstdlib') or ''; sitelib=sysconfig.get_path('purelib') or ''; sitearch=sysconfig.get_path('platlib') or '';\ntry:\n import numpy; np_inc=numpy.get_include(); np_ver=numpy.__version__\nexcept Exception:\n np_inc=''; np_ver=''\nprint(';'.join([f'{v.major}.{v.minor}.{v.micro}',str(v.major),str(v.minor),str(v.micro),inc,soabi,libp,libdir,stdlib,stdarch,sitelib,sitearch,np_inc,np_ver]))"
    OUTPUT_VARIABLE _drdds_py_info
    OUTPUT_STRIP_TRAILING_WHITESPACE
    RESULT_VARIABLE _drdds_py_rc
    ERROR_QUIET
  )
  if(_drdds_py_rc EQUAL 0 AND _drdds_py_info)
    string(REPLACE ";" ";" _drdds_py_fields "${_drdds_py_info}")
    list(LENGTH _drdds_py_fields _drdds_py_len)
    if(_drdds_py_len EQUAL 14)
      list(GET _drdds_py_fields 0 _py_ver)
      list(GET _drdds_py_fields 1 _py_maj)
      list(GET _drdds_py_fields 2 _py_min)
      list(GET _drdds_py_fields 3 _py_pat)
      list(GET _drdds_py_fields 4 _py_inc)
      list(GET _drdds_py_fields 5 _py_soabi)
      list(GET _drdds_py_fields 6 _py_lib)
      list(GET _drdds_py_fields 7 _py_libdir)
      list(GET _drdds_py_fields 8 _py_stdlib)
      list(GET _drdds_py_fields 9 _py_stdarch)
      list(GET _drdds_py_fields 10 _py_sitelib)
      list(GET _drdds_py_fields 11 _py_sitearch)
      list(GET _drdds_py_fields 12 _py_np_inc)
      list(GET _drdds_py_fields 13 _py_np_ver)

      set(Python3_FOUND TRUE)
      set(Python3_EXECUTABLE "${_drdds_py3_exe}" CACHE FILEPATH "Path to Python3 interpreter" FORCE)
      set(PYTHON_EXECUTABLE "${_drdds_py3_exe}" CACHE FILEPATH "Path to Python interpreter" FORCE)
      set(Python3_VERSION "${_py_ver}")
      set(Python3_VERSION_MAJOR "${_py_maj}")
      set(Python3_VERSION_MINOR "${_py_min}")
      set(Python3_VERSION_PATCH "${_py_pat}")
      set(Python3_Interpreter_FOUND TRUE)
      set(Python3_SOABI "${_py_soabi}")
      set(Python3_STDLIB "${_py_stdlib}")
      set(Python3_STDARCH "${_py_stdarch}")
      set(Python3_SITELIB "${_py_sitelib}")
      set(Python3_SITEARCH "${_py_sitearch}")

      if(NOT TARGET Python3::Interpreter)
        add_executable(Python3::Interpreter IMPORTED)
        set_target_properties(Python3::Interpreter PROPERTIES IMPORTED_LOCATION "${_drdds_py3_exe}")
      endif()

      if(_py_inc AND EXISTS "${_py_inc}/Python.h")
        set(Python3_INCLUDE_DIRS "${_py_inc}")
        set(Python3_Development.Module_FOUND TRUE)
        if(NOT TARGET Python3::Module)
          add_library(Python3::Module INTERFACE IMPORTED)
          set_property(TARGET Python3::Module PROPERTY INTERFACE_INCLUDE_DIRECTORIES "${_py_inc}")
        endif()
        if(_py_lib AND EXISTS "${_py_lib}")
          set(Python3_LIBRARIES "${_py_lib}")
          set(Python3_LIBRARY_DIRS "${_py_libdir}")
          set(Python3_Development_FOUND TRUE)
          set(Python3_Development.Embed_FOUND TRUE)
          if(NOT TARGET Python3::Python)
            add_library(Python3::Python UNKNOWN IMPORTED)
            set_target_properties(Python3::Python PROPERTIES
              IMPORTED_LOCATION "${_py_lib}"
              INTERFACE_INCLUDE_DIRECTORIES "${_py_inc}"
            )
          endif()
        endif()
        if(NOT COMMAND Python3_add_library)
          function(Python3_add_library name)
            cmake_parse_arguments(PARSE_ARGV 1 _PY3_ADD_LIB "STATIC;SHARED;MODULE;WITH_SOABI" "" "")
            if(_PY3_ADD_LIB_STATIC)
              set(_py3_type STATIC)
            elseif(_PY3_ADD_LIB_SHARED)
              set(_py3_type SHARED)
            else()
              set(_py3_type MODULE)
            endif()
            if(_py3_type STREQUAL "MODULE" AND NOT TARGET Python3::Module)
              message(SEND_ERROR "Python3_add_library: dependent target 'Python3::Module' is not defined.")
              return()
            endif()
            if(NOT _py3_type STREQUAL "MODULE" AND NOT TARGET Python3::Python)
              message(SEND_ERROR "Python3_add_library: dependent target 'Python3::Python' is not defined.")
              return()
            endif()
            add_library(${name} ${_py3_type} ${_PY3_ADD_LIB_UNPARSED_ARGUMENTS})
            get_property(_py3_tgt_type TARGET ${name} PROPERTY TYPE)
            if(_py3_tgt_type STREQUAL "MODULE_LIBRARY")
              target_link_libraries(${name} PRIVATE Python3::Module)
              set_property(TARGET ${name} PROPERTY PREFIX "")
              if(CMAKE_SYSTEM_NAME STREQUAL "Windows")
                set_property(TARGET ${name} PROPERTY SUFFIX ".pyd")
              endif()
              if(_PY3_ADD_LIB_WITH_SOABI AND Python3_SOABI)
                get_property(_py3_sfx TARGET ${name} PROPERTY SUFFIX)
                if(NOT _py3_sfx)
                  set(_py3_sfx "${CMAKE_SHARED_MODULE_SUFFIX}")
                endif()
                set_property(TARGET ${name} PROPERTY SUFFIX ".${Python3_SOABI}${_py3_sfx}")
              endif()
            else()
              target_link_libraries(${name} PRIVATE Python3::Python)
            endif()
          endfunction()
        endif()
      endif()

      if(_py_np_inc AND EXISTS "${_py_np_inc}" AND TARGET Python3::Module)
        set(Python3_NumPy_FOUND TRUE)
        set(Python3_NumPy_INCLUDE_DIRS "${_py_np_inc}")
        set(Python3_NumPy_VERSION "${_py_np_ver}")
        if(NOT TARGET Python3::NumPy)
          add_library(Python3::NumPy INTERFACE IMPORTED)
          set_property(TARGET Python3::NumPy PROPERTY INTERFACE_INCLUDE_DIRECTORIES "${_py_np_inc}")
          target_link_libraries(Python3::NumPy INTERFACE Python3::Module)
        endif()
      endif()

      set(_drdds_cmake_dir "${CMAKE_CURRENT_BINARY_DIR}/_drdds_cmake")
      file(MAKE_DIRECTORY "${_drdds_cmake_dir}")
      file(WRITE "${_drdds_cmake_dir}/FindPython3.cmake"
        "set(_drdds_py3_ok TRUE)\n"
        "if(Python3_FIND_VERSION OR NOT TARGET Python3::Interpreter)\n"
        "  set(_drdds_py3_ok FALSE)\n"
        "endif()\n"
        "foreach(_drdds_c IN LISTS Python3_FIND_COMPONENTS)\n"
        "  if(NOT Python3_\${_drdds_c}_FOUND)\n"
        "    set(_drdds_py3_ok FALSE)\n"
        "  endif()\n"
        "  if((_drdds_c STREQUAL \"Development\" OR _drdds_c STREQUAL \"Development.Module\")\n"
        "     AND (NOT TARGET Python3::Module OR NOT COMMAND python3_add_library))\n"
        "    set(_drdds_py3_ok FALSE)\n"
        "  endif()\n"
        "  if((_drdds_c STREQUAL \"Development\" OR _drdds_c STREQUAL \"Development.Embed\")\n"
        "     AND NOT TARGET Python3::Python)\n"
        "    set(_drdds_py3_ok FALSE)\n"
        "  endif()\n"
        "  if(_drdds_c STREQUAL \"NumPy\" AND NOT TARGET Python3::NumPy)\n"
        "    set(_drdds_py3_ok FALSE)\n"
        "  endif()\n"
        "endforeach()\n"
        "if(_drdds_py3_ok)\n"
        "  set(Python3_FOUND TRUE)\n"
        "  return()\n"
        "endif()\n"
        "include(\"\${CMAKE_ROOT}/Modules/FindPython3.cmake\")\n"
      )
      list(PREPEND CMAKE_MODULE_PATH "${_drdds_cmake_dir}")
    endif()
  endif()
endif()

find_package(ament_cmake REQUIRED)

# Use CMake 3.20+ native cmake_path(NORMALIZE) for ament's normalize_path() helper instead
# of O(N^2) pure-CMake while-loops executed ~800+ times during rosidl_generate_interfaces().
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

find_package(rosidl_default_generators REQUIRED)
if(S10_FAST_INTERFACE_SET)
  find_package(builtin_interfaces REQUIRED)
  set(_drdds_interface_deps builtin_interfaces)
else()
  find_package(geometry_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  set(_drdds_interface_deps geometry_msgs std_msgs sensor_msgs)
endif()

# Ensure Python3 is resolved via standard FindPython3 if the single-probe fast path was skipped.
if(NOT TARGET Python3::Interpreter)
  find_package(Python3 REQUIRED COMPONENTS Interpreter OPTIONAL_COMPONENTS Development Development.Module NumPy)
endif()

# Skip extraneous third-party generators (e.g. Rust) unused by C++/Python SDK packages.
option(S10_FAST_INTERFACE_SET "Build only interfaces required by the S10 SDK" OFF)
option(S10_FAST_DEPLOY_MODE "Deployment-only build that keeps C support and skips optional Python/C++ generators" OFF)
if(DEFINED AMENT_EXTENSIONS_rosidl_generate_idl_interfaces)
  list(FILTER AMENT_EXTENSIONS_rosidl_generate_idl_interfaces EXCLUDE REGEX "^rosidl_generator_rs:")
endif()
if(S10_FAST_DEPLOY_MODE)
  # rl_deploy consumes the generated C type support through the rcl C API.
  # Python bindings, generic/C++ type support and C++ introspection remain available
  # in the default full build for simulation/tools.
  list(FILTER AMENT_EXTENSIONS_rosidl_generate_idl_interfaces EXCLUDE REGEX "^rosidl_generator_py:")
  list(FILTER AMENT_EXTENSIONS_rosidl_generate_idl_interfaces EXCLUDE REGEX "^rosidl_typesupport_introspection_cpp:")
  list(FILTER AMENT_EXTENSIONS_rosidl_generate_idl_interfaces EXCLUDE REGEX "^rosidl_typesupport_cpp:")
  list(FILTER AMENT_EXTENSIONS_rosidl_generate_idl_interfaces EXCLUDE REGEX "^rosidl_typesupport_fastrtps_cpp:")
endif()

# Unblock Python ROSIDL codegen from waiting on all C/C++ library links when only .msg/.srv
# IDL files (already adapted at configure time) are needed, so Python codegen overlaps C/C++.
set(_drdds_orig_py_dir "${rosidl_generator_py_DIR}")
if(EXISTS "${rosidl_generator_py_DIR}/custom_command.cmake")
  file(READ "${rosidl_generator_py_DIR}/custom_command.cmake" _drdds_py_cc)
  string(REGEX REPLACE
    "(DEPENDS[^\n]*)[ \t]+\\$\\{rosidl_generate_interfaces_TARGET\\}"
    "\\1"
    _drdds_py_cc_patched "${_drdds_py_cc}")
  if(NOT "${_drdds_py_cc_patched}" STREQUAL "${_drdds_py_cc}")
    set(_drdds_fast_py_dir "${CMAKE_CURRENT_BINARY_DIR}/_drdds_fast_py")
    file(MAKE_DIRECTORY "${_drdds_fast_py_dir}")
    file(WRITE "${_drdds_fast_py_dir}/custom_command.cmake" "${_drdds_py_cc_patched}")
    file(WRITE "${_drdds_fast_py_dir}/rosidl_generator_py_generate_interfaces.cmake"
      "include(\"${_drdds_orig_py_dir}/rosidl_generator_py_generate_interfaces.cmake\")\n")
    set(rosidl_generator_py_DIR "${_drdds_fast_py_dir}")
  endif()
endif()

if(S10_FAST_INTERFACE_SET)
  # Topologically ordered S10 deployment/simulation subset. Gamepad and generic
  # status interfaces stay available in the default full build.
  set(MSG_FILES
    "msg/MetaType.msg"
    "msg/BatteryDataValue.msg"
    "msg/ImuDataValue.msg"
    "msg/JointData.msg"
    "msg/JointDataCmd.msg"
    "msg/SteerValue.msg"
    "msg/JointsDataValue.msg"
    "msg/JointsDataCmdValue.msg"
    "msg/BatteryData.msg"
    "msg/ImuData.msg"
    "msg/Steer.msg"
    "msg/JointsData.msg"
    "msg/JointsDataCmd.msg"
  )
  set(SRV_FILES)
else()
  # Topologically ordered (leaf messages before composite messages) so CMake UNITY_BUILD
  # defines nested template specializations before parent messages instantiate them.
  set(MSG_FILES
    # Level 0: leaf messages (no intra-drdds dependencies)
    "msg/MetaType.msg"
    "msg/BatteryDataValue.msg"
    "msg/ImuDataValue.msg"
    "msg/JointCmdValue.msg"
    "msg/JointData.msg"
    "msg/JointDataCmd.msg"
    "msg/JointValue.msg"
    "msg/RobotStatus.msg"
    "msg/StdMsgFloat32.msg"
    "msg/StdMsgInt32.msg"
    "msg/StdStatus.msg"
    "msg/SteerValue.msg"
    # Level 1: depend only on Level 0
    "msg/JointsDataValue.msg"
    "msg/JointsDataCmdValue.msg"
    "msg/BatteryData.msg"
    "msg/GamepadData.msg"
    "msg/ImuData.msg"
    "msg/Steer.msg"
    # Level 2: depend on Level 0 & Level 1
    "msg/JointsData.msg"
    "msg/JointsDataCmd.msg"
  )

  set(SRV_FILES
    "srv/StdSrvInt32.srv"
  )
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  ${MSG_FILES}
  ${SRV_FILES}
  DEPENDENCIES ${_drdds_interface_deps}
)

set(rosidl_generator_py_DIR "${_drdds_orig_py_dir}")
set(CMAKE_MODULE_PATH "${_drdds_orig_module_path}")

# Single-interpreter forked batch ROSIDL codegen: imports empy/lark/rosidl_parser ONCE,
# parses all .idl files ONCE, overlaps Jazzy type_description with non-dependent generators,
# and shards py/c/cpp across copy-on-write fork workers (automatic upstream fallback).
set(_drdds_batch_script "${CMAKE_CURRENT_SOURCE_DIR}/cmake/batch_rosidl_codegen.py")
if(EXISTS "${_drdds_batch_script}" AND TARGET Python3::Interpreter)
  set(_drdds_batch_stamp "${CMAKE_CURRENT_BINARY_DIR}/_drdds_batch_codegen.stamp")
  set(_drdds_ts_c "")
  set(_drdds_ts_cpp "")
  set(_drdds_ts_py "")
  if(COMMAND get_used_typesupports)
    get_used_typesupports(_drdds_ts_c "rosidl_typesupport_c")
    get_used_typesupports(_drdds_ts_cpp "rosidl_typesupport_cpp")
  else()
    ament_index_get_resources(_drdds_ts_c "rosidl_typesupport_c")
    ament_index_get_resources(_drdds_ts_cpp "rosidl_typesupport_cpp")
  endif()
  if(NOT S10_FAST_DEPLOY_MODE AND COMMAND rosidl_generator_py_get_typesupports)
    rosidl_generator_py_get_typesupports(_drdds_ts_py)
  endif()
  string(REPLACE ";" "," _drdds_ts_c_csv "${_drdds_ts_c}")
  string(REPLACE ";" "," _drdds_ts_cpp_csv "${_drdds_ts_cpp}")
  string(REPLACE ";" "," _drdds_ts_py_csv "${_drdds_ts_py}")

  file(GLOB _drdds_arg_jsons "${CMAKE_CURRENT_BINARY_DIR}/rosidl_*__arguments.json")
  set(_drdds_batch_deps "${_drdds_batch_script}" ${_drdds_arg_jsons})
  foreach(_f IN LISTS MSG_FILES SRV_FILES)
    list(APPEND _drdds_batch_deps "${CMAKE_CURRENT_SOURCE_DIR}/${_f}")
  endforeach()

  add_custom_command(
    OUTPUT "${_drdds_batch_stamp}"
    COMMAND Python3::Interpreter "${_drdds_batch_script}"
      --build-dir "${CMAKE_CURRENT_BINARY_DIR}"
      --typesupports-c "${_drdds_ts_c_csv}"
      --typesupports-cpp "${_drdds_ts_cpp_csv}"
      --typesupports-py "${_drdds_ts_py_csv}"
      --stamp "${_drdds_batch_stamp}"
    DEPENDS ${_drdds_batch_deps}
    COMMENT "Batch generating ROS interfaces (single-interpreter sharded fork pool)"
    VERBATIM
  )
  add_custom_target(_drdds_batch_codegen DEPENDS "${_drdds_batch_stamp}")

  set(_drdds_codegen_consumers
    "${PROJECT_NAME}__rosidl_generator_type_description"
    "${PROJECT_NAME}__rosidl_generator_c"
    "${PROJECT_NAME}__cpp"
    "${PROJECT_NAME}__py"
    "${PROJECT_NAME}__rosidl_typesupport_c"
    "${PROJECT_NAME}__rosidl_typesupport_cpp"
    "${PROJECT_NAME}__rosidl_typesupport_fastrtps_c"
    "${PROJECT_NAME}__rosidl_typesupport_fastrtps_cpp"
    "${PROJECT_NAME}__rosidl_typesupport_introspection_c"
    "${PROJECT_NAME}__rosidl_typesupport_introspection_cpp"
  )
  foreach(_t IN LISTS _drdds_codegen_consumers)
    if(TARGET "${_t}")
      add_dependencies("${_t}" _drdds_batch_codegen)
    endif()
  endforeach()
endif()

# Tier 1 zero-behavioral-change acceleration: batch generated ROSIDL TUs via CMake UNITY_BUILD
# while preserving all public libraries, exported symbols, and Python bindings (Humble & Jazzy safe).
if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.16")
  set(DRDDS_UNITY_BATCH_SIZE 24 CACHE STRING "Unity build batch size for drdds generated targets")
  set(_drdds_unity_targets
    "${PROJECT_NAME}__rosidl_generator_c"
    "${PROJECT_NAME}__rosidl_typesupport_fastrtps_c"
    "${PROJECT_NAME}__rosidl_typesupport_fastrtps_cpp"
    "${PROJECT_NAME}__rosidl_typesupport_introspection_c"
    "${PROJECT_NAME}__rosidl_typesupport_introspection_cpp"
    "${PROJECT_NAME}__rosidl_typesupport_c"
    "${PROJECT_NAME}__rosidl_typesupport_cpp"
    "${PROJECT_NAME}__rosidl_generator_py"
  )
  # ROS 2 Jazzy's rosidl_generator_c emits *__description.c files with unprefixed file-scope
  # statics (toplevel_type_raw_source, msg_encoding) that collide if combined into a unity TU.
  if(TARGET "${PROJECT_NAME}__rosidl_generator_c")
    get_target_property(_drdds_gen_c_srcs "${PROJECT_NAME}__rosidl_generator_c" SOURCES)
    foreach(_src IN LISTS _drdds_gen_c_srcs)
      if(_src MATCHES "__description\\.c$")
        set_source_files_properties("${_src}" PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON)
      endif()
    endforeach()
  endif()
  foreach(_tgt ${_drdds_unity_targets})
    if(TARGET ${_tgt})
      set_target_properties(${_tgt} PROPERTIES
        UNITY_BUILD ON
        UNITY_BUILD_MODE BATCH
        UNITY_BUILD_BATCH_SIZE ${DRDDS_UNITY_BATCH_SIZE}
      )
    endif()
  endforeach()
  if(TARGET "${PROJECT_NAME}__rosidl_typesupport_fastrtps_c")
    set_target_properties("${PROJECT_NAME}__rosidl_typesupport_fastrtps_c" PROPERTIES
      UNITY_BUILD_BATCH_SIZE 11
    )
  endif()
  if(TARGET "${PROJECT_NAME}__rosidl_typesupport_fastrtps_cpp")
    set_target_properties("${PROJECT_NAME}__rosidl_typesupport_fastrtps_cpp" PROPERTIES
      UNITY_BUILD_BATCH_SIZE 11
    )
    target_compile_options("${PROJECT_NAME}__rosidl_typesupport_fastrtps_cpp" PRIVATE -Wno-redundant-decls)
  endif()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
