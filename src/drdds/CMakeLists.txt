cmake_minimum_required(VERSION 3.10)
project(drdds)

# Accept -DBUILD_PLATFORM passed at workspace level without triggering CMake's
# "Manually-specified variables were not used by the project" warning.
if(DEFINED BUILD_PLATFORM)
  set(_drdds_build_platform "${BUILD_PLATFORM}")
endif()

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -fno-canonical-system-headers -pipe)
endif()

if(POLICY CMP0148)
  cmake_policy(SET CMP0148 OLD)
endif()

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

# Single-subprocess configure helper BEFORE find_package(ament_cmake):
# 1) Discovers Python3 + NumPy (no `import numpy`) + PYTHON_INSTALL_DIR.
# 2) Detects heterogeneous big.LITTLE CPUs (e.g., RK3588 4xA76 + 4xA55) respecting taskset.
# 3) Parses package.xml -> ament_cmake_core/package.cmake (replaces parse_package_xml.py).
# 4) Adapts all .msg/.srv -> .idl in pure Python (replaces rosidl_adapter subprocess).
# Every fast path falls back cleanly to upstream ROS 2 behavior if anything is unresolved.
set(_drdds_orig_module_path "${CMAKE_MODULE_PATH}")
set(_drdds_pkg_cmake_ok 0)
set(_drdds_idl_fast_ok 0)
set(_drdds_is_hetero 0)
set(_drdds_big_cpus "")
set(_drdds_big_count 4)
set(_drdds_eff_cpus 4)

if(POLICY CMP0094)
  cmake_policy(SET CMP0094 NEW)
endif()
set(Python3_FIND_UNVERSIONED_NAMES FIRST)

if(Python3_EXECUTABLE AND EXISTS "${Python3_EXECUTABLE}")
  set(_drdds_py3_exe "${Python3_EXECUTABLE}")
else()
  find_program(_drdds_py3_exe NAMES python3)
endif()

set(_drdds_fast_cfg_script "${CMAKE_CURRENT_SOURCE_DIR}/cmake/fast_configure.py")
if(_drdds_py3_exe AND EXISTS "${_drdds_fast_cfg_script}")
  execute_process(
    COMMAND "${_drdds_py3_exe}" "${_drdds_fast_cfg_script}"
      --package-name "${PROJECT_NAME}"
      --source-dir "${CMAKE_CURRENT_SOURCE_DIR}"
      --binary-dir "${CMAKE_CURRENT_BINARY_DIR}"
      --install-prefix "${CMAKE_INSTALL_PREFIX}"
      --interfaces ${MSG_FILES} ${SRV_FILES}
    OUTPUT_VARIABLE _drdds_py_info
    OUTPUT_STRIP_TRAILING_WHITESPACE
    RESULT_VARIABLE _drdds_py_rc
    ERROR_QUIET
  )
  if(_drdds_py_rc EQUAL 0 AND _drdds_py_info)
    list(LENGTH _drdds_py_info _drdds_py_len)
    if(_drdds_py_len EQUAL 21)
      list(GET _drdds_py_info 0 _py_ver)
      list(GET _drdds_py_info 1 _py_maj)
      list(GET _drdds_py_info 2 _py_min)
      list(GET _drdds_py_info 3 _py_pat)
      list(GET _drdds_py_info 4 _py_inc)
      list(GET _drdds_py_info 5 _py_soabi)
      list(GET _drdds_py_info 6 _py_lib)
      list(GET _drdds_py_info 7 _py_libdir)
      list(GET _drdds_py_info 8 _py_stdlib)
      list(GET _drdds_py_info 9 _py_stdarch)
      list(GET _drdds_py_info 10 _py_sitelib)
      list(GET _drdds_py_info 11 _py_sitearch)
      list(GET _drdds_py_info 12 _py_np_inc)
      list(GET _drdds_py_info 13 _py_np_ver)
      list(GET _drdds_py_info 14 _py_install_dir)
      list(GET _drdds_py_info 15 _drdds_is_hetero)
      list(GET _drdds_py_info 16 _drdds_big_cpus)
      list(GET _drdds_py_info 17 _drdds_big_count)
      list(GET _drdds_py_info 18 _drdds_eff_cpus)
      list(GET _drdds_py_info 19 _drdds_pkg_cmake_ok)
      list(GET _drdds_py_info 20 _drdds_idl_fast_ok)

      if(_drdds_big_cpus STREQUAL "NONE")
        set(_drdds_big_cpus "")
      endif()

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

      if(_py_install_dir AND NOT DEFINED PYTHON_INSTALL_DIR)
        set(PYTHON_INSTALL_DIR "${_py_install_dir}" CACHE INTERNAL
          "The directory for Python library installation.")
      endif()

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
      # Deduplicate repeated find_package() calls across ament_cmake/rosidl config files.
      foreach(_dedup_pkg
        ament_cmake_core
        ament_cmake_libraries
        ament_cmake_include_directories
        ament_cmake_export_dependencies
        ament_cmake_export_include_directories
        ament_cmake_export_interfaces
        ament_cmake_export_libraries
        ament_cmake_export_targets
        ament_cmake_python
        ament_cmake_ros
        rosidl_runtime_c
        rosidl_runtime_cpp
        rosidl_typesupport_interface
        rosidl_cmake
        rosidl_generator_c
        rosidl_generator_cpp
        rosidl_typesupport_c
        rosidl_typesupport_cpp
        rosidl_typesupport_fastrtps_c
        rosidl_typesupport_fastrtps_cpp
        rosidl_typesupport_introspection_c
        rosidl_typesupport_introspection_cpp
        rmw
        rcutils
        fastrtps_cmake_module
        fastcdr
        builtin_interfaces
        std_msgs
        geometry_msgs
        service_msgs
        action_msgs
      )
        file(WRITE "${_drdds_cmake_dir}/Find${_dedup_pkg}.cmake"
          "if(_${_dedup_pkg}_CONFIG_INCLUDED OR ${_dedup_pkg}_FOUND)\n"
          "  set(${_dedup_pkg}_FOUND TRUE)\n"
          "  return()\n"
          "endif()\n"
          "if(${_dedup_pkg}_FIND_REQUIRED)\n"
          "  find_package(${_dedup_pkg} CONFIG QUIET REQUIRED)\n"
          "else()\n"
          "  find_package(${_dedup_pkg} CONFIG QUIET)\n"
          "endif()\n"
        )
      endforeach()
      list(PREPEND CMAKE_MODULE_PATH "${_drdds_cmake_dir}")
    endif()
  endif()
endif()

find_package(ament_cmake REQUIRED)

# Fast-path _ament_package_xml using package.cmake already parsed by fast_configure.py
if(_drdds_pkg_cmake_ok EQUAL 1 AND EXISTS "${CMAKE_CURRENT_BINARY_DIR}/ament_cmake_core/package.cmake")
  macro(_ament_package_xml dest_dir)
    cmake_parse_arguments(PACKAGE_XML "" "DIRECTORY" "" ${ARGN})
    if(NOT PACKAGE_XML_DIRECTORY)
      set(PACKAGE_XML_DIRECTORY ${PROJECT_SOURCE_DIR})
    endif()
    set(_PACKAGE_XML_DIRECTORY "${PACKAGE_XML_DIRECTORY}")
    if(PACKAGE_XML_DIRECTORY STREQUAL PROJECT_SOURCE_DIR
       AND EXISTS "${CMAKE_CURRENT_BINARY_DIR}/ament_cmake_core/package.cmake")
      stamp("${PACKAGE_XML_DIRECTORY}/package.xml")
      include("${CMAKE_CURRENT_BINARY_DIR}/ament_cmake_core/package.cmake")
    else()
      __ament_package_xml("${dest_dir}" ${ARGN})
    endif()
  endmacro()
endif()

# Use CMake 3.20+ native cmake_path(NORMALIZE) for ament's normalize_path() helper.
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
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ament_cmake_python QUIET)

# Fast-path rosidl_adapt_interfaces using .idl files already generated by fast_configure.py
if(_drdds_idl_fast_ok EQUAL 1 AND EXISTS "${CMAKE_CURRENT_BINARY_DIR}/rosidl_adapter/${PROJECT_NAME}.idls")
  function(rosidl_adapt_interfaces idl_var arguments_file)
    cmake_parse_arguments(ARG "" "TARGET" "" ${ARGN})
    set(_fast_idls "${CMAKE_CURRENT_BINARY_DIR}/rosidl_adapter/${ARG_TARGET}.idls")
    if(ARG_TARGET STREQUAL PROJECT_NAME AND EXISTS "${_fast_idls}")
      file(STRINGS "${_fast_idls}" idl_tuples)
      set(${idl_var} ${idl_tuples} PARENT_SCOPE)
    else()
      _rosidl_adapt_interfaces(${idl_var} "${arguments_file}" ${ARGN})
      set(${idl_var} ${${idl_var}} PARENT_SCOPE)
    endif()
  endfunction()
endif()

# Fast-path ament_python_install_package for drdds:
# Eliminates `python3 setup.py egg_info` (~210ms EVERY build, incl. incremental!) and
# `python3 -m compileall` during `make install` (~90ms) by writing identical egg-info
# metadata at configure time and installing pre-compiled .pyc produced during batch codegen.
if(COMMAND ament_python_install_package AND DEFINED PYTHON_INSTALL_DIR AND Python3_VERSION_MAJOR)
  macro(ament_python_install_package package_name)
    cmake_parse_arguments(_DPY "SKIP_COMPILE" "PACKAGE_DIR;DESTINATION;SCRIPTS_DESTINATION;SETUP_CFG" "" ${ARGN})
    if("${package_name}" STREQUAL "${PROJECT_NAME}" AND NOT _DPY_SCRIPTS_DESTINATION AND NOT _DPY_SETUP_CFG)
      _ament_cmake_python_register_environment_hook()
      if(NOT _DPY_PACKAGE_DIR)
        set(_DPY_PACKAGE_DIR "${package_name}")
      endif()
      if(NOT IS_ABSOLUTE "${_DPY_PACKAGE_DIR}")
        set(_DPY_PACKAGE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/${_DPY_PACKAGE_DIR}")
      endif()
      if(NOT _DPY_DESTINATION)
        set(_DPY_DESTINATION "${PYTHON_INSTALL_DIR}")
      endif()
      if(NOT DEFINED ${PROJECT_NAME}_VERSION)
        ament_package_xml()
      endif()
      set(_dpy_ver "${${PROJECT_NAME}_VERSION}")
      set(_dpy_egg_dir "${CMAKE_CURRENT_BINARY_DIR}/ament_cmake_python/${package_name}/${package_name}.egg-info")
      file(MAKE_DIRECTORY "${_dpy_egg_dir}")
      file(WRITE "${_dpy_egg_dir}/PKG-INFO" "Metadata-Version: 2.1\nName: ${package_name}\nVersion: ${_dpy_ver}\n")
      file(WRITE "${_dpy_egg_dir}/SOURCES.txt"
        "setup.py\n${package_name}/__init__.py\n${package_name}.egg-info/PKG-INFO\n"
        "${package_name}.egg-info/SOURCES.txt\n${package_name}.egg-info/dependency_links.txt\n"
        "${package_name}.egg-info/top_level.txt\n")
      file(WRITE "${_dpy_egg_dir}/dependency_links.txt" "\n")
      file(WRITE "${_dpy_egg_dir}/top_level.txt" "${package_name}\n")

      set(_dpy_egg_install_name "${package_name}-${_dpy_ver}-py${Python3_VERSION_MAJOR}.${Python3_VERSION_MINOR}")
      install(
        DIRECTORY "${_dpy_egg_dir}/"
        DESTINATION "${_DPY_DESTINATION}/${_dpy_egg_install_name}.egg-info"
      )
      install(
        DIRECTORY "${_DPY_PACKAGE_DIR}/"
        DESTINATION "${_DPY_DESTINATION}/${package_name}"
      )
      if(NOT "${package_name}" IN_LIST AMENT_CMAKE_PYTHON_INSTALL_INSTALLED_NAMES)
        list(APPEND AMENT_CMAKE_PYTHON_INSTALL_INSTALLED_NAMES "${package_name}")
      endif()
    else()
      _ament_python_install_package(${package_name} ${ARGN})
    endif()
  endmacro()
endif()

# Ensure Python3 is resolved via standard FindPython3 if the single-probe fast path was skipped.
if(NOT TARGET Python3::Interpreter)
  find_package(Python3 REQUIRED COMPONENTS Interpreter OPTIONAL_COMPONENTS Development Development.Module NumPy)
endif()

# Skip extraneous third-party generators (e.g. Rust) unused by C++/Python SDK packages.
if(DEFINED AMENT_EXTENSIONS_rosidl_generate_idl_interfaces)
  list(FILTER AMENT_EXTENSIONS_rosidl_generate_idl_interfaces EXCLUDE REGEX "^rosidl_generator_rs:")
endif()

# Unblock Python ROSIDL codegen from waiting on all C/C++ library links when only .msg/.srv
# IDL files (already adapted at configure time) are needed.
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

rosidl_generate_interfaces(${PROJECT_NAME}
  ${MSG_FILES}
  ${SRV_FILES}
  DEPENDENCIES geometry_msgs std_msgs sensor_msgs
)

set(rosidl_generator_py_DIR "${_drdds_orig_py_dir}")
set(CMAKE_MODULE_PATH "${_drdds_orig_module_path}")

# Jazzy *__description.c Unity wrapper: collapses 21 separate gcc invocations into 1 C TU
# by uniquely renaming colliding file-scope `static` symbols per included file (zero ABI change).
set(_drdds_desc_unity_file "")
if(TARGET "${PROJECT_NAME}__rosidl_generator_c")
  get_target_property(_drdds_gen_c_srcs "${PROJECT_NAME}__rosidl_generator_c" SOURCES)
  set(_drdds_desc_srcs "")
  set(_drdds_non_desc_srcs "")
  foreach(_src IN LISTS _drdds_gen_c_srcs)
    if(_src MATCHES "__description\\.c$")
      list(APPEND _drdds_desc_srcs "${_src}")
    else()
      list(APPEND _drdds_non_desc_srcs "${_src}")
    endif()
  endforeach()
  list(LENGTH _drdds_desc_srcs _drdds_desc_count)
  if(_drdds_desc_count GREATER 1)
    set(_drdds_desc_unity_file "${CMAKE_CURRENT_BINARY_DIR}/_drdds_descriptions_unity.c")
    set_source_files_properties("${_drdds_desc_unity_file}" PROPERTIES
      GENERATED TRUE
      SKIP_UNITY_BUILD_INCLUSION ON
      OBJECT_DEPENDS "${_drdds_desc_srcs}"
    )
    set_target_properties("${PROJECT_NAME}__rosidl_generator_c" PROPERTIES
      SOURCES "${_drdds_non_desc_srcs};${_drdds_desc_unity_file}"
    )
  endif()
endif()

# Single-interpreter compiled-EmPy + fast-IDL-parser batch ROSIDL codegen.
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
  if(COMMAND rosidl_generator_py_get_typesupports)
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

  set(_drdds_batch_outputs "${_drdds_batch_stamp}")
  set(_drdds_desc_arg "")
  if(_drdds_desc_unity_file)
    list(APPEND _drdds_batch_outputs "${_drdds_desc_unity_file}")
    set(_drdds_desc_arg --desc-unity "${_drdds_desc_unity_file}")
  endif()

  add_custom_command(
    OUTPUT ${_drdds_batch_outputs}
    COMMAND Python3::Interpreter "${_drdds_batch_script}"
      --build-dir "${CMAKE_CURRENT_BINARY_DIR}"
      --package-name "${PROJECT_NAME}"
      --typesupports-c "${_drdds_ts_c_csv}"
      --typesupports-cpp "${_drdds_ts_cpp_csv}"
      --typesupports-py "${_drdds_ts_py_csv}"
      ${_drdds_desc_arg}
      --stamp "${_drdds_batch_stamp}"
    DEPENDS ${_drdds_batch_deps}
    COMMENT "Batch generating ROS interfaces (fast IDL parser + compiled EmPy)"
    VERBATIM
  )
  add_custom_target(_drdds_batch_codegen DEPENDS ${_drdds_batch_outputs})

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

# Optional RK3588 / big.LITTLE affinity launcher for heavy C++ targets only when
# heterogeneous cores are detected AND current taskset mask spans both big and little cores.
set(_drdds_big_launcher "")
if(_drdds_is_hetero EQUAL 1 AND _drdds_big_cpus)
  find_program(_drdds_taskset_exe NAMES taskset)
  if(_drdds_taskset_exe)
    execute_process(
      COMMAND "${_drdds_taskset_exe}" -c "${_drdds_big_cpus}" true
      RESULT_VARIABLE _drdds_ts_rc
      OUTPUT_QUIET ERROR_QUIET
    )
    if(_drdds_ts_rc EQUAL 0)
      set(_drdds_big_launcher "${_drdds_taskset_exe};-c;${_drdds_big_cpus}")
    endif()
  endif()
endif()

# Helper to decouple compilation of a ROSIDL library from in-project link barriers using
# an OBJECT library that depends ONLY on _drdds_batch_codegen (so ALL C/C++/Py TUs start
# compiling simultaneously in Wave 1 right after codegen, with zero link stalls).
function(_drdds_decouple_compile_to_object tgt batch_size use_unity pin_big)
  if(NOT TARGET "${tgt}" OR NOT TARGET _drdds_batch_codegen)
    return()
  endif()
  get_target_property(_srcs "${tgt}" SOURCES)
  if(NOT _srcs)
    return()
  endif()
  set(_obj_tgt "_drdds_obj_${tgt}")
  add_library("${_obj_tgt}" OBJECT ${_srcs})
  add_dependencies("${_obj_tgt}" _drdds_batch_codegen)
  set_target_properties("${_obj_tgt}" PROPERTIES
    POSITION_INDEPENDENT_CODE ON
  )

  # Mirror standard, visibility, definitions, options, and include directories
  foreach(_prop C_STANDARD CXX_STANDARD C_STANDARD_REQUIRED CXX_STANDARD_REQUIRED
                C_VISIBILITY_PRESET CXX_VISIBILITY_PRESET VISIBILITY_INLINES_HIDDEN
                COMPILE_DEFINITIONS COMPILE_OPTIONS INCLUDE_DIRECTORIES)
    get_target_property(_val "${tgt}" "${_prop}")
    if(_val)
      set_target_properties("${_obj_tgt}" PROPERTIES "${_prop}" "${_val}")
    endif()
  endforeach()

  # Preserve CMake's automatic <target>_EXPORTS macro for SHARED/MODULE libraries
  target_compile_definitions("${_obj_tgt}" PRIVATE "${tgt}_EXPORTS")

  # Provide all in-project generated include dirs directly (without linking in-project targets!)
  target_include_directories("${_obj_tgt}" PRIVATE
    "${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_c"
    "${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp"
    "${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_py"
    "${CMAKE_CURRENT_BINARY_DIR}/rosidl_typesupport_fastrtps_c"
    "${CMAKE_CURRENT_BINARY_DIR}/rosidl_typesupport_fastrtps_cpp"
    "${CMAKE_CURRENT_BINARY_DIR}/rosidl_typesupport_introspection_c"
    "${CMAKE_CURRENT_BINARY_DIR}/rosidl_typesupport_introspection_cpp"
  )

  # Forward ONLY external/imported LINK_LIBRARIES (and external transitive deps of skipped
  # in-project targets) so INTERFACE_INCLUDE_DIRECTORIES and INTERFACE_COMPILE_DEFINITIONS
  # are preserved with zero dependency on in-project targets.
  get_target_property(_links "${tgt}" LINK_LIBRARIES)
  set(_ext_links "")
  foreach(_lib IN LISTS _links)
    if(_lib MATCHES "^\\$<")
      if(NOT _lib MATCHES "${PROJECT_NAME}__")
        list(APPEND _ext_links "${_lib}")
      endif()
    elseif(TARGET "${_lib}")
      get_target_property(_is_imp "${_lib}" IMPORTED)
      if(_is_imp)
        list(APPEND _ext_links "${_lib}")
      else()
        # Collect external imported targets from this in-project target's LINK_LIBRARIES
        get_target_property(_sub_links "${_lib}" LINK_LIBRARIES)
        foreach(_slib IN LISTS _sub_links)
          if(TARGET "${_slib}")
            get_target_property(_sub_imp "${_slib}" IMPORTED)
            if(_sub_imp)
              list(APPEND _ext_links "${_slib}")
            endif()
          endif()
        endforeach()
        get_target_property(_sub_iface_links "${_lib}" INTERFACE_LINK_LIBRARIES)
        foreach(_slib IN LISTS _sub_iface_links)
          if(TARGET "${_slib}")
            get_target_property(_sub_imp "${_slib}" IMPORTED)
            if(_sub_imp)
              list(APPEND _ext_links "${_slib}")
            endif()
          endif()
        endforeach()
      endif()
    else()
      list(APPEND _ext_links "${_lib}")
    endif()
  endforeach()
  # Also ensure ROS dependency message headers (geometry_msgs/std_msgs/sensor_msgs/builtin_interfaces) are visible
  foreach(_dep_pkg geometry_msgs std_msgs sensor_msgs)
    if(TARGET "${_dep_pkg}::${_dep_pkg}__rosidl_generator_c")
      list(APPEND _ext_links "${_dep_pkg}::${_dep_pkg}__rosidl_generator_c")
    endif()
  endforeach()
  if(_ext_links)
    list(REMOVE_DUPLICATES _ext_links)
    target_link_libraries("${_obj_tgt}" PRIVATE ${_ext_links})
  endif()

  if(use_unity AND CMAKE_VERSION VERSION_GREATER_EQUAL "3.16")
    set_target_properties("${_obj_tgt}" PROPERTIES
      UNITY_BUILD ON
      UNITY_BUILD_MODE BATCH
      UNITY_BUILD_BATCH_SIZE ${batch_size}
    )
  endif()

  if(pin_big AND _drdds_big_launcher)
    set_target_properties("${_obj_tgt}" PROPERTIES
      CXX_COMPILER_LAUNCHER "${_drdds_big_launcher}"
    )
  endif()

  # Replace shared/module library's sources with the decoupled object library's objects
  set_target_properties("${tgt}" PROPERTIES
    SOURCES "$<TARGET_OBJECTS:${_obj_tgt}>"
    UNITY_BUILD OFF
  )
endfunction()

# LPT-ordered Unity batch compilation + compile-barrier decoupling:
# Keep 1 Unity TU per library (batch=48) to eliminate redundant ~200ms C++ header reparses
# per extra shard while still providing 12 parallel TUs across all 11 libraries right at t=0.
if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.16")
  set(DRDDS_UNITY_BATCH_SIZE 48 CACHE STRING "Unity build batch size for drdds generated targets")

  # On >=8 physical big cores, split ONLY the single heaviest TU (fastrtps_cpp, ~675ms ->
  # 2x ~430ms) to trim the critical path without wasting CPU on redundant header reparsing;
  # on 4-core / 4-big-core (RK3588), 1 TU per target minimizes total compile CPU.
  if(_drdds_big_count GREATER_EQUAL 8)
    set(_drdds_fastrtps_cpp_batch 11)
    set(_drdds_fastrtps_c_batch 24)
    set(_drdds_intro_cpp_batch 24)
    set(_drdds_gen_py_batch 24)
  else()
    set(_drdds_fastrtps_cpp_batch 24)
    set(_drdds_fastrtps_c_batch 24)
    set(_drdds_intro_cpp_batch 24)
    set(_drdds_gen_py_batch 24)
  endif()

  if(TARGET "${PROJECT_NAME}__rosidl_typesupport_fastrtps_cpp")
    target_compile_options("${PROJECT_NAME}__rosidl_typesupport_fastrtps_cpp" PRIVATE -Wno-redundant-decls)
  endif()

  # Register OBJECT libraries in Longest-Processing-Time-First (LPT) order so Make launches
  # the heaviest C++ TUs + generator_c first, overlapping libdrdds__rosidl_generator_c.so
  # link early so downstream .so links do not pile up at the end.
  _drdds_decouple_compile_to_object("${PROJECT_NAME}__rosidl_generator_c" ${DRDDS_UNITY_BATCH_SIZE} TRUE FALSE)
  _drdds_decouple_compile_to_object("${PROJECT_NAME}__rosidl_typesupport_fastrtps_cpp" ${_drdds_fastrtps_cpp_batch} TRUE TRUE)
  _drdds_decouple_compile_to_object("${PROJECT_NAME}__rosidl_typesupport_fastrtps_c" ${_drdds_fastrtps_c_batch} TRUE TRUE)
  _drdds_decouple_compile_to_object("${PROJECT_NAME}__rosidl_typesupport_introspection_cpp" ${_drdds_intro_cpp_batch} TRUE TRUE)
  _drdds_decouple_compile_to_object("${PROJECT_NAME}__rosidl_generator_py" ${_drdds_gen_py_batch} TRUE FALSE)
  _drdds_decouple_compile_to_object("${PROJECT_NAME}__rosidl_typesupport_cpp" ${DRDDS_UNITY_BATCH_SIZE} TRUE TRUE)
  _drdds_decouple_compile_to_object("${PROJECT_NAME}__rosidl_typesupport_introspection_c" ${DRDDS_UNITY_BATCH_SIZE} TRUE FALSE)
  _drdds_decouple_compile_to_object("${PROJECT_NAME}__rosidl_typesupport_c" ${DRDDS_UNITY_BATCH_SIZE} TRUE FALSE)
  _drdds_decouple_compile_to_object("${PROJECT_NAME}_s__rosidl_typesupport_fastrtps_c" 1 FALSE FALSE)
  _drdds_decouple_compile_to_object("${PROJECT_NAME}_s__rosidl_typesupport_introspection_c" 1 FALSE FALSE)
  _drdds_decouple_compile_to_object("${PROJECT_NAME}_s__rosidl_typesupport_c" 1 FALSE FALSE)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
