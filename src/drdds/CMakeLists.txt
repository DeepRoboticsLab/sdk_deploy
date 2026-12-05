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
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(POLICY CMP0148)
  cmake_policy(SET CMP0148 OLD)
endif()

# Discover the complete Python toolchain once. Later ROSIDL requests for a
# subset can then reuse CMake's validated results within this configuration.
if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.18")
  find_package(Python3 REQUIRED COMPONENTS Interpreter Development NumPy)
  set(_drdds_python_executable "${Python3_EXECUTABLE}")
  set(_drdds_python_include_dirs "${Python3_INCLUDE_DIRS}")
  set(_drdds_numpy_include_dirs "${Python3_NumPy_INCLUDE_DIRS}")
endif()

find_package(ament_cmake REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/FastNormalize.cmake" OPTIONAL)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# rosidl generators list their IDL/template inputs explicitly. With Ninja this
# prevents unrelated library dependencies from serializing code generation.
if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.27")
  set(CMAKE_ADD_CUSTOM_COMMAND_DEPENDS_EXPLICIT_ONLY ON)
endif()

set(_drdds_glob_options)
if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.12")
  list(APPEND _drdds_glob_options CONFIGURE_DEPENDS)
endif()
file(GLOB_RECURSE MSG_FILES ${_drdds_glob_options} RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/msg" "msg/*.msg")
list(TRANSFORM MSG_FILES PREPEND "msg/")

file(GLOB_RECURSE SRV_FILES ${_drdds_glob_options} RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/srv" "srv/*.srv")
list(TRANSFORM SRV_FILES PREPEND "srv/")

# Batch generated translation units to avoid repeatedly parsing the same headers.
# Unity builds require CMake 3.16; older toolchains retain the original layout.
option(DRDDS_UNITY_BUILD "Batch generated message sources" ON)
if(DRDDS_UNITY_BUILD AND CMAKE_VERSION VERSION_GREATER_EQUAL "3.16")
  set(CMAKE_UNITY_BUILD ON)
  set(CMAKE_UNITY_BUILD_BATCH_SIZE 64)
endif()

# Bound concurrent Python generators so independent long C++ compilations can
# begin immediately. Patch build-local CMake wrappers, retaining every original
# command, output and dependency. No ROS installation files are modified.
set(_drdds_pool_packages)
if(CMAKE_GENERATOR MATCHES "Ninja" AND CMAKE_VERSION VERSION_GREATER_EQUAL "3.15"
    AND NOT CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set_property(GLOBAL APPEND PROPERTY JOB_POOLS s10_codegen=3)
  foreach(_package rosidl_generator_c rosidl_generator_cpp rosidl_generator_py
      rosidl_typesupport_c rosidl_typesupport_cpp rosidl_typesupport_fastrtps_c
      rosidl_typesupport_fastrtps_cpp rosidl_typesupport_introspection_c
      rosidl_typesupport_introspection_cpp)
    if(DEFINED ${_package}_DIR)
      set(_drdds_saved_${_package}_dir "${${_package}_DIR}")
      set(_local_dir "${CMAKE_CURRENT_BINARY_DIR}/generator_cmake/${_package}")
      file(COPY "${${_package}_DIR}/" DESTINATION "${_local_dir}")
      file(GLOB _wrappers "${_local_dir}/*.cmake")
      foreach(_wrapper IN LISTS _wrappers)
        file(READ "${_wrapper}" _text)
        string(REPLACE "add_custom_command(\n  OUTPUT"
          "add_custom_command(\n  JOB_POOL s10_codegen\n  OUTPUT" _text "${_text}")
        file(WRITE "${_wrapper}" "${_text}")
      endforeach()
      set(${_package}_DIR "${_local_dir}")
      list(APPEND _drdds_pool_packages ${_package})
    endif()
  endforeach()
endif()

# Older rosidl_generator_py waits for the entire interface target because of
# cross-directory generated .action files. This package contains only .msg/.srv
# files: rosidl_adapter has produced its IDL during configuration, so explicit
# file dependencies suffice. Patch a build-local copy, never the ROS install.
set(_drdds_original_py_dir "${rosidl_generator_py_DIR}")
if(EXISTS "${rosidl_generator_py_DIR}/custom_command.cmake")
  file(READ "${rosidl_generator_py_DIR}/custom_command.cmake" _drdds_py_command)
  string(FIND "${_drdds_py_command}"
    "DEPENDS \${target_dependencies} \${rosidl_generate_interfaces_TARGET}" _drdds_legacy_py)
  if(NOT _drdds_legacy_py EQUAL -1)
    set(_drdds_py_dir "${CMAKE_CURRENT_BINARY_DIR}/rosidl_py_cmake")
    file(COPY "${rosidl_generator_py_DIR}/" DESTINATION "${_drdds_py_dir}")
    string(REPLACE "DEPENDS \${target_dependencies} \${rosidl_generate_interfaces_TARGET}"
      "DEPENDS \${target_dependencies}" _drdds_py_command "${_drdds_py_command}")
    file(WRITE "${_drdds_py_dir}/custom_command.cmake" "${_drdds_py_command}")
    set(rosidl_generator_py_DIR "${_drdds_py_dir}")
  endif()
endif()

# Some ROS distributions ask FindPython and FindPython3 for the same complete
# toolchain. Reuse the latter's public targets in a build-local generator
# wrapper. Respect distinct interpreters and custom FindPython modules.
set(_drdds_share_python TRUE)
foreach(_module_dir IN LISTS CMAKE_MODULE_PATH)
  if(EXISTS "${_module_dir}/FindPython.cmake")
    set(_drdds_share_python FALSE)
  endif()
endforeach()
if(Python3_FOUND AND NOT CMAKE_CROSSCOMPILING AND _drdds_share_python
    AND (NOT DEFINED Python_EXECUTABLE OR Python_EXECUTABLE STREQUAL Python3_EXECUTABLE)
    AND EXISTS "${rosidl_generator_py_DIR}/rosidl_generator_py_generate_interfaces.cmake")
  file(READ "${rosidl_generator_py_DIR}/rosidl_generator_py_generate_interfaces.cmake" _drdds_py_text)
  string(REPLACE "find_package(Python REQUIRED COMPONENTS Interpreter Development NumPy)"
    "find_package(Python3 REQUIRED COMPONENTS Interpreter Development NumPy)" _drdds_py_shared "${_drdds_py_text}")
  if(NOT _drdds_py_shared STREQUAL _drdds_py_text)
    string(REPLACE "Python::" "Python3::" _drdds_py_shared "${_drdds_py_shared}")
    string(REPLACE "\${Python_" "\${Python3_" _drdds_py_shared "${_drdds_py_shared}")
    # Intermediate Interpreter-only lookups can reset FindPython's component
    # variables even though its validated development targets remain available.
    # Restore the two generator inputs instead of importing NumPy again.
    string(REPLACE "find_package(Python3 REQUIRED COMPONENTS Interpreter Development NumPy)"
      "if(TARGET Python3::NumPy AND TARGET Python3::Python AND TARGET Python3::Module AND Python3_EXECUTABLE STREQUAL _drdds_python_executable)\n  set(Python3_INCLUDE_DIRS \"\${_drdds_python_include_dirs}\")\n  set(Python3_NumPy_INCLUDE_DIRS \"\${_drdds_numpy_include_dirs}\")\nelse()\n  find_package(Python3 REQUIRED COMPONENTS Interpreter Development NumPy)\nendif()"
      _drdds_py_shared "${_drdds_py_shared}")
    set(_drdds_shared_py_dir "${CMAKE_CURRENT_BINARY_DIR}/rosidl_py_shared_cmake")
    file(COPY "${rosidl_generator_py_DIR}/" DESTINATION "${_drdds_shared_py_dir}")
    file(WRITE "${_drdds_shared_py_dir}/rosidl_generator_py_generate_interfaces.cmake" "${_drdds_py_shared}")
    set(rosidl_generator_py_DIR "${_drdds_shared_py_dir}")
  endif()
endif()


rosidl_generate_interfaces(${PROJECT_NAME}
  ${MSG_FILES}
  ${SRV_FILES}
  DEPENDENCIES geometry_msgs std_msgs sensor_msgs
)
set(rosidl_generator_py_DIR "${_drdds_original_py_dir}")
foreach(_package IN LISTS _drdds_pool_packages)
  set(${_package}_DIR "${_drdds_saved_${_package}_dir}")
endforeach()

# Declare explicit specializations before any unity source can instantiate a
# nested message. This keeps all introspection metadata, including services.
if(DRDDS_UNITY_BUILD AND CMAKE_VERSION VERSION_GREATER_EQUAL "3.16")
  set(_drdds_forward "#pragma once\n#include <rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp>\n")
  set(_drdds_declarations "namespace rosidl_typesupport_introspection_cpp {\n")
  foreach(_interface IN LISTS MSG_FILES SRV_FILES)
    get_filename_component(_name "${_interface}" NAME_WE)
    get_filename_component(_kind "${_interface}" DIRECTORY)
    string(REGEX REPLACE "([A-Z]+)([A-Z][a-z])" "\\1_\\2" _snake "${_name}")
    string(REGEX REPLACE "([a-z0-9])([A-Z])" "\\1_\\2" _snake "${_snake}")
    string(TOLOWER "${_snake}" _snake)
    string(APPEND _drdds_forward "#include <drdds/${_kind}/detail/${_snake}__struct.hpp>\n")
    if(_kind STREQUAL "srv")
      set(_types "${_name}_Request" "${_name}_Response")
    else()
      set(_types "${_name}")
    endif()
    foreach(_type IN LISTS _types)
      string(APPEND _drdds_declarations
        "template<> ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC const rosidl_message_type_support_t * get_message_type_support_handle<drdds::${_kind}::${_type}>();\n")
    endforeach()
  endforeach()
  string(APPEND _drdds_forward "${_drdds_declarations}}\n")
  file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/introspection_forward.hpp" "${_drdds_forward}")
  set_target_properties(${PROJECT_NAME}__rosidl_typesupport_introspection_cpp
    PROPERTIES UNITY_BUILD_CODE_BEFORE_INCLUDE
    "#include \"${CMAKE_CURRENT_BINARY_DIR}/introspection_forward.hpp\"")
endif()

include(cmake/ParallelMakeObjects.cmake)
drdds_parallel_make_objects()

ament_export_dependencies(rosidl_default_runtime)
ament_package()

