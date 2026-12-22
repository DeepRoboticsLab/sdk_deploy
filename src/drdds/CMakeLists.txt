cmake_minimum_required(VERSION 3.5)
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
  add_compile_options(-Wall -Wextra -Wpedantic -pipe -fno-canonical-system-headers)
endif()

if(POLICY CMP0094)
  cmake_policy(SET CMP0094 NEW)
endif()

if(POLICY CMP0148)
  cmake_policy(SET CMP0148 OLD)
endif()

# Silence unused variable warning when colcon passes -DBUILD_PLATFORM=... globally
if(DEFINED BUILD_PLATFORM)
  set(_drdds_unused_build_platform "${BUILD_PLATFORM}")
endif()

# Enable CMake built-in dependency optimization so independent target compilations
# do not stall unnecessarily on link barriers.
set(CMAKE_OPTIMIZE_DEPENDENCIES ON)

# Scope-safe find_package memoization: skip redundant disk searches for idempotent
# no-component ROS/ament/rosidl packages already loaded in the current or enclosing
# CMake lexical scope (reduces ~180 repeated find_package calls inside
# ament_execute_extensions).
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
  if(_fp_elig_${_fp_pkg} AND DEFINED _DRDDS_FP_MEMO_${_fp_pkg} AND ${_fp_pkg}_FOUND)
    # Package already found in this lexical scope; targets and variables are active.
  else()
    _find_package("${_fp_pkg}" ${ARGN})
    if(_fp_elig_${_fp_pkg} AND ${_fp_pkg}_FOUND)
      set(_DRDDS_FP_MEMO_${_fp_pkg} TRUE)
    endif()
  endif()
endmacro()

# Single-shot native Python3 (>=3.8) + Development + NumPy probe BEFORE
# find_package(ament_cmake): queries interpreter, headers, shared library,
# sysconfig paths, and numpy.get_include() in ONE python3 invocation (~65ms)
# instead of CMake FindPython/Support.cmake spawning 2x numpy + ~8x sysconfig
# probes (~250ms), with 100% automatic fallback to system FindPython3.cmake if
# any component, version, or file check fails.
set(_drdds_py3_fast_ok FALSE)
if(NOT CMAKE_CROSSCOMPILING)
  set(_drdds_py3_cands "")
  if(DEFINED Python3_EXECUTABLE AND EXISTS "${Python3_EXECUTABLE}")
    list(APPEND _drdds_py3_cands "${Python3_EXECUTABLE}")
  endif()
  if(DEFINED PYTHON_EXECUTABLE AND EXISTS "${PYTHON_EXECUTABLE}")
    list(APPEND _drdds_py3_cands "${PYTHON_EXECUTABLE}")
  endif()
  find_program(_drdds_py3_path_exe NAMES python3)
  if(_drdds_py3_path_exe)
    list(APPEND _drdds_py3_cands "${_drdds_py3_path_exe}")
  endif()
  if(EXISTS "/usr/bin/python3")
    list(APPEND _drdds_py3_cands "/usr/bin/python3")
  endif()
  list(REMOVE_DUPLICATES _drdds_py3_cands)

  set(_drdds_py3_probe_code
    "import os, sys, sysconfig
v = sys.version_info
if v < (3, 8):
    sys.exit(2)
import numpy
inc = sysconfig.get_path('include') or ''
if not os.path.isfile(os.path.join(inc, 'Python.h')):
    sys.exit(3)
np_inc = numpy.get_include() or ''
if not os.path.isfile(os.path.join(np_inc, 'numpy', 'numpyconfig.h')):
    sys.exit(4)
ldlib = sysconfig.get_config_var('LDLIBRARY') or ''
instso = sysconfig.get_config_var('INSTSONAME') or ''
libdir = sysconfig.get_config_var('LIBDIR') or ''
libpl = sysconfig.get_config_var('LIBPL') or ''
m = sysconfig.get_config_var('MULTIARCH') or ''
lib_path = ''
for d in (libdir, libpl, os.path.join('/usr/lib', m) if m else ''):
    if not d:
        continue
    for name in (ldlib, instso):
        if name:
            p = os.path.join(d, name)
            if os.path.isfile(p):
                lib_path = p
                break
    if lib_path:
        break
if not lib_path:
    sys.exit(5)
fields = [
    f'{v.major}.{v.minor}.{v.micro}',
    str(v.major),
    str(v.minor),
    str(v.micro),
    inc,
    lib_path,
    np_inc,
    sysconfig.get_path('purelib') or '',
    sysconfig.get_path('platlib') or '',
    sysconfig.get_config_var('SOABI') or '',
    sysconfig.get_config_var('EXT_SUFFIX') or '',
]
print(';'.join(fields))
"
  )

  foreach(_py_cand IN LISTS _drdds_py3_cands)
    execute_process(
      COMMAND "${_py_cand}" -c "${_drdds_py3_probe_code}"
      RESULT_VARIABLE _py_rc
      OUTPUT_VARIABLE _py_out
      ERROR_QUIET
      OUTPUT_STRIP_TRAILING_WHITESPACE
    )
    if(_py_rc EQUAL 0)
      string(REPLACE ";" ";" _py_fields "${_py_out}")
      list(LENGTH _py_fields _py_nfields)
      if(_py_nfields EQUAL 11)
        list(GET _py_fields 0 _py_ver)
        list(GET _py_fields 1 _py_maj)
        list(GET _py_fields 2 _py_min)
        list(GET _py_fields 3 _py_pat)
        list(GET _py_fields 4 _py_inc)
        list(GET _py_fields 5 _py_lib)
        list(GET _py_fields 6 _py_np_inc)
        list(GET _py_fields 7 _py_sitelib)
        list(GET _py_fields 8 _py_sitearch)
        list(GET _py_fields 9 _py_soabi)
        list(GET _py_fields 10 _py_ext)
        if(EXISTS "${_py_inc}/Python.h" AND EXISTS "${_py_lib}" AND EXISTS "${_py_np_inc}/numpy/numpyconfig.h")
          set(Python3_FOUND TRUE)
          set(Python3_Interpreter_FOUND TRUE)
          set(Python3_Development_FOUND TRUE)
          set(Python3_Development.Module_FOUND TRUE)
          set(Python3_Development.Embed_FOUND TRUE)
          set(Python3_NumPy_FOUND TRUE)
          set(Python3_EXECUTABLE "${_py_cand}" CACHE FILEPATH "Python3 executable" FORCE)
          set(Python3_VERSION "${_py_ver}" CACHE INTERNAL "Python3 version")
          set(Python3_VERSION_MAJOR "${_py_maj}" CACHE INTERNAL "Python3 major version")
          set(Python3_VERSION_MINOR "${_py_min}" CACHE INTERNAL "Python3 minor version")
          set(Python3_VERSION_PATCH "${_py_pat}" CACHE INTERNAL "Python3 patch version")
          set(Python3_INCLUDE_DIRS "${_py_inc}")
          set(Python3_LIBRARIES "${_py_lib}")
          set(Python3_NumPy_INCLUDE_DIRS "${_py_np_inc}")
          set(Python3_SITELIB "${_py_sitelib}" CACHE INTERNAL "Python3 sitelib")
          set(Python3_SITEARCH "${_py_sitearch}")
          set(Python3_SOABI "${_py_soabi}")
          set(Python3_EXTENSION_SUFFIX "${_py_ext}")
          if(_py_soabi)
            set(PYTHON_SOABI "${_py_soabi}" CACHE INTERNAL "Python SOABI")
          endif()

          if(NOT TARGET Python3::Interpreter)
            add_executable(Python3::Interpreter IMPORTED)
            set_target_properties(Python3::Interpreter PROPERTIES IMPORTED_LOCATION "${_py_cand}")
          endif()
          if(NOT TARGET Python3::Python)
            add_library(Python3::Python SHARED IMPORTED)
            set_target_properties(Python3::Python PROPERTIES
              IMPORTED_LOCATION "${_py_lib}"
              INTERFACE_INCLUDE_DIRECTORIES "${_py_inc}"
            )
          endif()
          if(NOT TARGET Python3::Module)
            add_library(Python3::Module INTERFACE IMPORTED)
            set_target_properties(Python3::Module PROPERTIES
              INTERFACE_INCLUDE_DIRECTORIES "${_py_inc}"
            )
          endif()
          if(NOT TARGET Python3::NumPy)
            add_library(Python3::NumPy INTERFACE IMPORTED)
            set_target_properties(Python3::NumPy PROPERTIES
              INTERFACE_INCLUDE_DIRECTORIES "${_py_np_inc}"
              INTERFACE_LINK_LIBRARIES "Python3::Module"
            )
          endif()
          if(NOT COMMAND Python3_add_library)
            function(Python3_add_library _name)
              cmake_parse_arguments(_PAL "STATIC;SHARED;MODULE;WITH_SOABI" "USE_SABI" "" ${ARGN})
              set(_type MODULE)
              if(_PAL_STATIC)
                set(_type STATIC)
              elseif(_PAL_SHARED)
                set(_type SHARED)
              endif()
              add_library(${_name} ${_type} ${_PAL_UNPARSED_ARGUMENTS})
              if(_type STREQUAL "MODULE")
                target_link_libraries(${_name} PRIVATE Python3::Module)
                set_property(TARGET ${_name} PROPERTY PREFIX "")
                if(_PAL_WITH_SOABI AND Python3_SOABI)
                  set_property(TARGET ${_name} PROPERTY SUFFIX ".${Python3_SOABI}${CMAKE_SHARED_MODULE_SUFFIX}")
                endif()
              else()
                target_link_libraries(${_name} PRIVATE Python3::Python)
              endif()
            endfunction()
          endif()

          set(_drdds_py3_fast_ok TRUE)
          break()
        endif()
      endif()
    endif()
  endforeach()
endif()

if(NOT _drdds_py3_fast_ok)
  if(NOT DEFINED Python3_EXECUTABLE AND DEFINED PYTHON_EXECUTABLE AND EXISTS "${PYTHON_EXECUTABLE}")
    set(Python3_EXECUTABLE "${PYTHON_EXECUTABLE}")
  endif()
  set(Python3_FIND_UNVERSIONED_NAMES FIRST)
  find_package(Python3 3.8 QUIET COMPONENTS Interpreter Development NumPy)
  if(NOT Python3_FOUND)
    unset(Python3_EXECUTABLE CACHE)
    set(Python3_FIND_STRATEGY VERSION)
    find_package(Python3 3.8 REQUIRED COMPONENTS Interpreter Development NumPy)
  endif()
  if(Python3_FOUND)
    set(Python3_VERSION "${Python3_VERSION}" CACHE INTERNAL "Python3 version")
    set(Python3_VERSION_MAJOR "${Python3_VERSION_MAJOR}" CACHE INTERNAL "Python3 major version")
    set(Python3_VERSION_MINOR "${Python3_VERSION_MINOR}" CACHE INTERNAL "Python3 minor version")
    set(Python3_VERSION_PATCH "${Python3_VERSION_PATCH}" CACHE INTERNAL "Python3 patch version")
    set(Python3_SITELIB "${Python3_SITELIB}" CACHE INTERNAL "Python3 sitelib")
  endif()
endif()

if(Python3_FOUND AND TARGET Python3::Interpreter AND TARGET Python3::Python AND TARGET Python3::NumPy)
  set(PYTHON_EXECUTABLE "${Python3_EXECUTABLE}" CACHE FILEPATH "Python executable" FORCE)
  set(_drdds_cmake_cache_dir "${CMAKE_CURRENT_BINARY_DIR}/_drdds_cmake_modules")
  file(MAKE_DIRECTORY "${_drdds_cmake_cache_dir}")
  file(WRITE "${_drdds_cmake_cache_dir}/FindPython3.cmake" [=[
set(_drdds_py3_supported TRUE)
if(Python3_FIND_VERSION AND Python3_VERSION VERSION_LESS Python3_FIND_VERSION)
  set(_drdds_py3_supported FALSE)
endif()
foreach(_comp IN LISTS Python3_FIND_COMPONENTS)
  if(NOT _comp MATCHES "^(Interpreter|Development|Development\\.Module|Development\\.Embed|NumPy)$")
    set(_drdds_py3_supported FALSE)
  endif()
endforeach()
if(_drdds_py3_supported AND Python3_FOUND AND TARGET Python3::Interpreter AND TARGET Python3::Python AND TARGET Python3::NumPy)
  set(Python3_Interpreter_FOUND TRUE)
  set(Python3_Development_FOUND TRUE)
  set(Python3_Development.Module_FOUND TRUE)
  set(Python3_Development.Embed_FOUND TRUE)
  set(Python3_NumPy_FOUND TRUE)
  return()
endif()
include("${CMAKE_ROOT}/Modules/FindPython3.cmake")
]=])
  list(PREPEND CMAKE_MODULE_PATH "${_drdds_cmake_cache_dir}")
endif()

find_package(ament_cmake REQUIRED)

find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# Dynamically discover all .msg/.srv files in deterministic alphabetical order
# matching baseline order (CONFIGURE_DEPENDS detects newly added/removed files
# automatically on incremental builds too)
if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.12")
  file(GLOB_RECURSE MSG_FILES CONFIGURE_DEPENDS RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} "msg/*.msg")
  file(GLOB_RECURSE SRV_FILES CONFIGURE_DEPENDS RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} "srv/*.srv")
else()
  file(GLOB_RECURSE MSG_FILES RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} "msg/*.msg")
  file(GLOB_RECURSE SRV_FILES RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} "srv/*.srv")
endif()
list(SORT MSG_FILES)
list(SORT SRV_FILES)

# Pre-declare the single pre-warmed upstream ROSIDL batch codegen target so all
# intercepted add_custom_command() rules (including drdds__py and drdds__rs
# subdirectories) can depend on it directly.
add_custom_target(${PROJECT_NAME}__rosidl_batch_codegen)
set_property(GLOBAL PROPERTY DRDDS_BATCH_JOBS_JSON "")
set_property(GLOBAL PROPERTY DRDDS_BATCH_INPUT_DEPS "")
set_property(GLOBAL PROPERTY DRDDS_BATCH_OUTPUTS "")

function(_drdds_json_escape out_var in_str)
  string(REPLACE "\\" "\\\\" _s "${in_str}")
  string(REPLACE "\"" "\\\"" _s "${_s}")
  set(${out_var} "${_s}" PARENT_SCOPE)
endfunction()

function(add_custom_command)
  set(_is_rosidl_gen FALSE)
  if(_DRDDS_CAPTURE_ROSIDL)
    foreach(_a IN LISTS ARGN)
      if("${_a}" STREQUAL "--generator-arguments-file")
        set(_is_rosidl_gen TRUE)
        break()
      endif()
    endforeach()
  endif()

  if(NOT _is_rosidl_gen)
    _add_custom_command(${ARGN})
    return()
  endif()

  cmake_parse_arguments(PARSE_ARGV 0 _CC "VERBATIM;APPEND" "WORKING_DIRECTORY;COMMENT;MAIN_DEPENDENCY;DEPFILE" "OUTPUT;COMMAND;ARGS;DEPENDS")

  set(_cmd_tokens ${_CC_COMMAND} ${_CC_ARGS})
  list(LENGTH _cmd_tokens _tok_len)
  if(_tok_len LESS 2)
    _add_custom_command(${ARGN})
    return()
  endif()

  # Strip leading Python interpreter token (Python3::Interpreter / ${PYTHON_EXECUTABLE} / python3)
  list(GET _cmd_tokens 0 _first_tok)
  if(_first_tok MATCHES "(Python3::Interpreter|python3|python)$" OR "${_first_tok}" STREQUAL "${Python3_EXECUTABLE}" OR "${_first_tok}" STREQUAL "${PYTHON_EXECUTABLE}")
    list(REMOVE_AT _cmd_tokens 0)
  endif()

  list(GET _cmd_tokens 0 _script_path)
  list(REMOVE_AT _cmd_tokens 0)

  # Resolve WORKING_DIRECTORY (default to current binary dir for subdirs like drdds__py / drdds__rs)
  set(_cwd "${_CC_WORKING_DIRECTORY}")
  if(NOT _cwd)
    set(_cwd "${CMAKE_CURRENT_BINARY_DIR}")
  endif()

  # Vectorized JSON serialization (avoids 545+ per-file CMake function calls)
  string(REPLACE "\\" "\\\\" _esc_script "${_script_path}")
  string(REPLACE "\"" "\\\"" _esc_script "${_esc_script}")
  string(REPLACE "\\" "\\\\" _esc_cwd "${_cwd}")
  string(REPLACE "\"" "\\\"" _esc_cwd "${_esc_cwd}")

  set(_args_json "")
  if(_cmd_tokens)
    string(JOIN "||DRDDS_SEP||" _args_raw ${_cmd_tokens})
    string(REPLACE "\\" "\\\\" _args_raw "${_args_raw}")
    string(REPLACE "\"" "\\\"" _args_raw "${_args_raw}")
    string(REPLACE "||DRDDS_SEP||" "\", \"" _args_raw "${_args_raw}")
    set(_args_json "\"${_args_raw}\"")
  endif()

  set(_outs_json "")
  if(_CC_OUTPUT)
    string(JOIN "||DRDDS_SEP||" _outs_raw ${_CC_OUTPUT})
    string(REPLACE "\\" "\\\\" _outs_raw "${_outs_raw}")
    string(REPLACE "\"" "\\\"" _outs_raw "${_outs_raw}")
    string(REPLACE "||DRDDS_SEP||" "\", \"" _outs_raw "${_outs_raw}")
    set(_outs_json "\"${_outs_raw}\"")
    set_property(GLOBAL APPEND PROPERTY DRDDS_BATCH_OUTPUTS ${_CC_OUTPUT})
  endif()

  set(_job_json "{\"script\": \"${_esc_script}\", \"cwd\": \"${_esc_cwd}\", \"args\": [${_args_json}], \"outputs\": [${_outs_json}]}")
  set_property(GLOBAL APPEND PROPERTY DRDDS_BATCH_JOBS_JSON "${_job_json}")

  # Collect real file dependencies (excluding CMake target names and generated outputs)
  set(_file_deps "")
  foreach(_d IN LISTS _CC_DEPENDS)
    if(NOT TARGET "${_d}")
      list(APPEND _file_deps "${_d}")
    endif()
  endforeach()
  if(_file_deps)
    set_property(GLOBAL APPEND PROPERTY DRDDS_BATCH_INPUT_DEPS ${_file_deps})
  endif()

  # Register generated OUTPUT files in the current directory with a lightweight
  # rule depending on the single pre-warmed batch codegen target.
  _add_custom_command(
    OUTPUT ${_CC_OUTPUT}
    COMMAND true
    DEPENDS ${PROJECT_NAME}__rosidl_batch_codegen
    VERBATIM
  )
endfunction()

# Decouple redundant compile-time add_dependencies barriers between ROSIDL
# library targets whose headers are already produced together by
# drdds__rosidl_batch_codegen and whose link order is strictly enforced by
# target_link_libraries() (with CMAKE_OPTIMIZE_DEPENDENCIES ON).
function(add_dependencies _ad_tgt)
  if(NOT _DRDDS_CAPTURE_ROSIDL)
    _add_dependencies("${_ad_tgt}" ${ARGN})
    return()
  endif()

  if(_ad_tgt MATCHES "^${PROJECT_NAME}(__rosidl_typesupport_|__rosidl_generator_py$|_s__rosidl_typesupport_)")
    set(_kept_deps "")
    foreach(_d IN LISTS ARGN)
      if(_d MATCHES "^${PROJECT_NAME}(__rosidl_generator_c$|__cpp$|__rosidl_generator_type_description$|__rosidl_generator_py$|__rosidl_typesupport_)")
        list(APPEND _kept_deps "${PROJECT_NAME}__rosidl_batch_codegen")
      else()
        list(APPEND _kept_deps "${_d}")
      endif()
    endforeach()
    list(REMOVE_DUPLICATES _kept_deps)
    if(_kept_deps)
      _add_dependencies("${_ad_tgt}" ${_kept_deps})
    endif()
    return()
  endif()

  _add_dependencies("${_ad_tgt}" ${ARGN})
endfunction()

# Decouple the unnecessary Make DAG barrier in rosidl_generator_py's
# custom_command.cmake so drdds__py does not depend on the aggregate drdds target.
set(_drdds_orig_py_dir "")
if(DEFINED rosidl_generator_py_DIR AND EXISTS "${rosidl_generator_py_DIR}/custom_command.cmake")
  set(_drdds_orig_py_dir "${rosidl_generator_py_DIR}")
  file(READ "${rosidl_generator_py_DIR}/custom_command.cmake" _drdds_py_cmd)
  string(REPLACE
    "DEPENDS \${target_dependencies} \${rosidl_generate_interfaces_TARGET}"
    "DEPENDS \${target_dependencies}"
    _drdds_py_cmd
    "${_drdds_py_cmd}"
  )
  set(_drdds_py_dag_dir "${CMAKE_CURRENT_BINARY_DIR}/_drdds_py_dag")
  file(MAKE_DIRECTORY "${_drdds_py_dag_dir}")
  file(WRITE "${_drdds_py_dag_dir}/custom_command.cmake" "${_drdds_py_cmd}")
  file(WRITE "${_drdds_py_dag_dir}/rosidl_generator_py_generate_interfaces.cmake"
    "include(\"${_drdds_orig_py_dir}/rosidl_generator_py_generate_interfaces.cmake\")\n"
  )
  set(rosidl_generator_py_DIR "${_drdds_py_dag_dir}")
endif()

set(_DRDDS_CAPTURE_ROSIDL TRUE)
rosidl_generate_interfaces(${PROJECT_NAME}
  ${MSG_FILES}
  ${SRV_FILES}
  DEPENDENCIES geometry_msgs std_msgs sensor_msgs
)
set(_DRDDS_CAPTURE_ROSIDL FALSE)

if(_drdds_orig_py_dir)
  set(rosidl_generator_py_DIR "${_drdds_orig_py_dir}")
endif()

# Emit the batch manifest JSON and wire the single pre-warmed os.fork() driver
get_property(_drdds_jobs GLOBAL PROPERTY DRDDS_BATCH_JOBS_JSON)
get_property(_drdds_raw_deps GLOBAL PROPERTY DRDDS_BATCH_INPUT_DEPS)
get_property(_drdds_all_outs GLOBAL PROPERTY DRDDS_BATCH_OUTPUTS)

# Exclude any generated output files from the batch input dependency list
set(_drdds_batch_input_deps "")
if(_drdds_raw_deps)
  list(REMOVE_DUPLICATES _drdds_raw_deps)
  if(_drdds_all_outs)
    list(REMOVE_ITEM _drdds_raw_deps ${_drdds_all_outs})
  endif()
  foreach(_dep IN LISTS _drdds_raw_deps)
    if(EXISTS "${_dep}")
      list(APPEND _drdds_batch_input_deps "${_dep}")
    endif()
  endforeach()
endif()

string(JOIN ",\n    " _drdds_jobs_joined ${_drdds_jobs})
set(_drdds_batch_manifest "${CMAKE_CURRENT_BINARY_DIR}/_drdds_rosidl_batch_manifest.json")
set(_drdds_batch_stamp "${CMAKE_CURRENT_BINARY_DIR}/_drdds_rosidl_batch.stamp")
set(_drdds_batch_driver "${CMAKE_CURRENT_SOURCE_DIR}/cmake/rosidl_batch_driver.py")

set(_drdds_manifest_content "{\n  \"jobs\": [\n    ${_drdds_jobs_joined}\n  ]\n}\n")
set(_drdds_manifest_write TRUE)
if(EXISTS "${_drdds_batch_manifest}")
  file(READ "${_drdds_batch_manifest}" _drdds_old_manifest)
  if("${_drdds_old_manifest}" STREQUAL "${_drdds_manifest_content}")
    set(_drdds_manifest_write FALSE)
  endif()
endif()
if(_drdds_manifest_write)
  file(WRITE "${_drdds_batch_manifest}" "${_drdds_manifest_content}")
endif()

_add_custom_command(
  OUTPUT "${_drdds_batch_stamp}"
  COMMAND ${CMAKE_COMMAND} -E env PYTHONHASHSEED=0 $<TARGET_FILE:Python3::Interpreter> "${_drdds_batch_driver}"
          --manifest "${_drdds_batch_manifest}"
          --stamp "${_drdds_batch_stamp}"
  DEPENDS ${_drdds_batch_input_deps} "${_drdds_batch_manifest}" "${_drdds_batch_driver}"
  COMMENT "Batch generating ROS interfaces via pre-warmed upstream rosidl generators"
  VERBATIM
)
add_custom_target(${PROJECT_NAME}__rosidl_batch_codegen_run DEPENDS "${_drdds_batch_stamp}")
_add_dependencies(${PROJECT_NAME}__rosidl_batch_codegen ${PROJECT_NAME}__rosidl_batch_codegen_run)

# Ensure every generated library/interface target waits only for the batch codegen
foreach(_gen_tgt IN ITEMS
  ${PROJECT_NAME}__rosidl_generator_type_description
  ${PROJECT_NAME}__rosidl_generator_c
  ${PROJECT_NAME}__cpp
  ${PROJECT_NAME}__py
  ${PROJECT_NAME}__rs
  ${PROJECT_NAME}__rosidl_typesupport_c
  ${PROJECT_NAME}__rosidl_typesupport_cpp
  ${PROJECT_NAME}__rosidl_typesupport_introspection_c
  ${PROJECT_NAME}__rosidl_typesupport_introspection_cpp
  ${PROJECT_NAME}__rosidl_typesupport_fastrtps_c
  ${PROJECT_NAME}__rosidl_typesupport_fastrtps_cpp
  ${PROJECT_NAME}__rosidl_generator_py
  ${PROJECT_NAME}_s__rosidl_typesupport_c
  ${PROJECT_NAME}_s__rosidl_typesupport_introspection_c
  ${PROJECT_NAME}_s__rosidl_typesupport_fastrtps_c
  ${PROJECT_NAME}__rosidl_typesupport_c__pyext
  ${PROJECT_NAME}__rosidl_typesupport_introspection_c__pyext
  ${PROJECT_NAME}__rosidl_typesupport_fastrtps_c__pyext
)
  if(TARGET ${_gen_tgt})
    _add_dependencies(${_gen_tgt} ${PROJECT_NAME}__rosidl_batch_codegen)
  endif()
endforeach()

# Enable CMake built-in UNITY_BUILD across generated ROSIDL library targets and
# decouple compile objects of all dependent .so targets into OBJECT libraries
# depending only on drdds__rosidl_batch_codegen so all 11 .so libraries compile
# in parallel immediately after codegen while preserving 100% of link order,
# target exports, install rules, and dynamic symbols.
if(TARGET ${PROJECT_NAME}__rosidl_generator_c)
  get_target_property(_gen_c_sources ${PROJECT_NAME}__rosidl_generator_c SOURCES)
  if(_gen_c_sources)
    foreach(_src IN LISTS _gen_c_sources)
      if(_src MATCHES "__description\\.c$")
        set_source_files_properties("${_src}" PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON)
      endif()
    endforeach()
  endif()
  set_target_properties(${PROJECT_NAME}__rosidl_generator_c PROPERTIES
    UNITY_BUILD ON
    UNITY_BUILD_BATCH_SIZE 11
  )
endif()

if(TARGET ${PROJECT_NAME}__rosidl_typesupport_fastrtps_cpp AND (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang"))
  target_compile_options(${PROJECT_NAME}__rosidl_typesupport_fastrtps_cpp PRIVATE -Wno-redundant-decls)
endif()

function(_drdds_decouple_to_object _tgt _unity_batch)
  if(NOT TARGET "${_tgt}")
    return()
  endif()
  get_target_property(_srcs "${_tgt}" SOURCES)
  if(NOT _srcs)
    return()
  endif()

  # For Unity compilation of introspection_cpp, ensure leaf message types are
  # included before composite messages so template specializations precede use,
  # while keeping MSG_FILES in baseline alphabetical order for 100% byte-for-byte
  # generated source identity. Any newly added unrecognized .msg/.srv source is
  # excluded from Unity batching (SKIP_UNITY_BUILD_INCLUSION ON) so future
  # composite messages always compile safely.
  if(_tgt STREQUAL "${PROJECT_NAME}__rosidl_typesupport_introspection_cpp")
    set(_leaf_srcs "")
    set(_mid_srcs "")
    set(_top_srcs "")
    set(_unknown_srcs "")
    foreach(_s IN LISTS _srcs)
      if(_s MATCHES "/(meta_type|battery_data_value|imu_data_value|joint_cmd_value|joint_data|joint_data_cmd|joint_value|robot_status|std_msg_float32|std_msg_int32|std_status|steer_value)__")
        list(APPEND _leaf_srcs "${_s}")
      elseif(_s MATCHES "/(joints_data_value|joints_data_cmd_value)__")
        list(APPEND _mid_srcs "${_s}")
      elseif(_s MATCHES "/(battery_data|gamepad_data|imu_data|joints_data|joints_data_cmd|steer|std_srv_int32)__")
        list(APPEND _top_srcs "${_s}")
      else()
        set_source_files_properties("${_s}" PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON)
        list(APPEND _unknown_srcs "${_s}")
      endif()
    endforeach()
    set(_srcs ${_leaf_srcs} ${_mid_srcs} ${_top_srcs} ${_unknown_srcs})
  endif()

  set(_obj "${_tgt}__obj")
  add_library("${_obj}" OBJECT ${_srcs})
  set_target_properties("${_obj}" PROPERTIES POSITION_INDEPENDENT_CODE ON)

  foreach(_prop IN ITEMS C_STANDARD CXX_STANDARD INCLUDE_DIRECTORIES COMPILE_DEFINITIONS COMPILE_OPTIONS)
    get_target_property(_val "${_tgt}" ${_prop})
    if(_val)
      set_target_properties("${_obj}" PROPERTIES ${_prop} "${_val}")
    endif()
  endforeach()

  # Inherit external (installed) dependency usage requirements without adding
  # a build-order barrier on sibling drdds .so link targets.
  get_target_property(_links "${_tgt}" LINK_LIBRARIES)
  if(_links)
    set(_ext_links "")
    set(_queue "${_links}")
    set(_visited "")
    while(_queue)
      list(POP_FRONT _queue _lnk)
      if(_lnk IN_LIST _visited)
        continue()
      endif()
      list(APPEND _visited "${_lnk}")
      if(_lnk MATCHES "^(\\$<LINK_ONLY:)?${PROJECT_NAME}(__|::|_s__)")
        string(REGEX REPLACE "^\\$<LINK_ONLY:([^>]+)>$" "\\1" _sib "${_lnk}")
        if(TARGET "${_sib}")
          get_target_property(_sib_inc "${_sib}" INTERFACE_INCLUDE_DIRECTORIES)
          if(_sib_inc)
            target_include_directories("${_obj}" PRIVATE ${_sib_inc})
          endif()
          get_target_property(_sib_ilinks "${_sib}" INTERFACE_LINK_LIBRARIES)
          if(_sib_ilinks)
            list(APPEND _queue ${_sib_ilinks})
          endif()
          get_target_property(_sib_links "${_sib}" LINK_LIBRARIES)
          if(_sib_links)
            list(APPEND _queue ${_sib_links})
          endif()
        endif()
      else()
        list(APPEND _ext_links "${_lnk}")
      endif()
    endwhile()
    if(_ext_links)
      list(REMOVE_DUPLICATES _ext_links)
      target_link_libraries("${_obj}" PRIVATE ${_ext_links})
    endif()
  endif()

  target_include_directories("${_obj}" PRIVATE
    "${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_c"
    "${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp"
    "${CMAKE_CURRENT_BINARY_DIR}/rosidl_typesupport_fastrtps_c"
    "${CMAKE_CURRENT_BINARY_DIR}/rosidl_typesupport_fastrtps_cpp"
    "${CMAKE_CURRENT_BINARY_DIR}/rosidl_typesupport_introspection_c"
    "${CMAKE_CURRENT_BINARY_DIR}/rosidl_typesupport_introspection_cpp"
    "${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_py"
  )

  if(_unity_batch GREATER 0)
    set_target_properties("${_obj}" PROPERTIES
      UNITY_BUILD ON
      UNITY_BUILD_BATCH_SIZE ${_unity_batch}
    )
  endif()

  _add_dependencies("${_obj}" ${PROJECT_NAME}__rosidl_batch_codegen)
  set_target_properties("${_tgt}" PROPERTIES SOURCES "$<TARGET_OBJECTS:${_obj}>")
endfunction()

# LPT order (heaviest compile targets first)
_drdds_decouple_to_object(${PROJECT_NAME}__rosidl_typesupport_fastrtps_cpp 24)
_drdds_decouple_to_object(${PROJECT_NAME}__rosidl_typesupport_fastrtps_c 24)
_drdds_decouple_to_object(${PROJECT_NAME}__rosidl_typesupport_introspection_cpp 24)
_drdds_decouple_to_object(${PROJECT_NAME}__rosidl_generator_py 24)
_drdds_decouple_to_object(${PROJECT_NAME}__rosidl_typesupport_cpp 24)
_drdds_decouple_to_object(${PROJECT_NAME}__rosidl_typesupport_introspection_c 24)
_drdds_decouple_to_object(${PROJECT_NAME}__rosidl_typesupport_c 24)
_drdds_decouple_to_object(${PROJECT_NAME}_s__rosidl_typesupport_fastrtps_c 0)
_drdds_decouple_to_object(${PROJECT_NAME}_s__rosidl_typesupport_introspection_c 0)
_drdds_decouple_to_object(${PROJECT_NAME}_s__rosidl_typesupport_c 0)
_drdds_decouple_to_object(${PROJECT_NAME}__rosidl_typesupport_fastrtps_c__pyext 0)
_drdds_decouple_to_object(${PROJECT_NAME}__rosidl_typesupport_introspection_c__pyext 0)
_drdds_decouple_to_object(${PROJECT_NAME}__rosidl_typesupport_c__pyext 0)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
