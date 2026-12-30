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

include(cmake/interpreter.cmake)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

file(GLOB_RECURSE MSG_FILES RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/msg" "msg/*.msg")
list(TRANSFORM MSG_FILES PREPEND "msg/")

file(GLOB_RECURSE SRV_FILES RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/srv" "srv/*.srv")
list(TRANSFORM SRV_FILES PREPEND "srv/")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${MSG_FILES} ${SRV_FILES})

# Each generator still runs its ROS-supplied program and templates. Within
# this build, share the syntax tree of identical adapted IDL via plain JSON.
if("$ENV{ROS_DISTRO}" STREQUAL "humble" AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
  foreach(_backend generator_c generator_cpp generator_py generator_rs
      typesupport_c typesupport_cpp typesupport_introspection_c
      typesupport_introspection_cpp typesupport_fastrtps_c typesupport_fastrtps_cpp)
    set(_tool "rosidl_${_backend}")
    if(EXISTS "${${_tool}_BIN}")
      set(_entry "${${_tool}_BIN}")
      set(_drdds_entry_${_tool} "${_entry}")
      list(APPEND ${_tool}_GENERATOR_FILES "${_entry}")
      set(${_tool}_BIN "${CMAKE_CURRENT_BINARY_DIR}/idl_syntax/${_tool}")
      configure_file(cmake/shared_idl.py.in "${${_tool}_BIN}" @ONLY)
    endif()
  endforeach()
endif()

# All drdds inputs are msg/srv converted at configure time. Humble makes
# the Python generator wait for every C/C++ library (needed for actions).
# Depend on the actual adapter files, templates and tools instead. Use a
# private copy of this one CMake rule, never edit the ROS installation.
if("$ENV{ROS_DISTRO}" STREQUAL "humble" AND
   EXISTS "${rosidl_generator_py_DIR}/custom_command.cmake" AND
   EXISTS "${rosidl_generator_py_DIR}/rosidl_generator_py_generate_interfaces.cmake")
  set(_py_dir "${rosidl_generator_py_DIR}")
  set(_local "${CMAKE_CURRENT_BINARY_DIR}/drdds_python_rule")
  file(READ "${_py_dir}/custom_command.cmake" _rule)
  set(_deps [=[DEPENDS ${target_dependencies} ${rosidl_generate_interfaces_TARGET}]=])
  string(FIND "${_rule}" "${_deps}" _match)
  if(_match GREATER_EQUAL 0)
    file(MAKE_DIRECTORY "${_local}")
    configure_file("${_py_dir}/rosidl_generator_py_generate_interfaces.cmake"
      "${_local}/rosidl_generator_py_generate_interfaces.cmake" COPYONLY)
    string(REPLACE "${_deps}" [=[DEPENDS ${target_dependencies}]=] _rule "${_rule}")
    file(WRITE "${_local}/custom_command.cmake" "${_rule}")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_py_dir}/custom_command.cmake")
    set(rosidl_generator_py_DIR "${_local}")
  endif()
endif()

if("$ENV{ROS_DISTRO}" STREQUAL "humble" AND Python3_Interpreter_FOUND AND TARGET Python3::Interpreter)
  set(_drdds_python "${Python3_EXECUTABLE}")
  list(PREPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake/reuse")
endif()
# With Make, start the C dispatch/Python chain before short leaf targets.
# The same generated targets are built once and keep their dependencies.
if("$ENV{ROS_DISTRO}" STREQUAL "humble" AND CMAKE_GENERATOR STREQUAL "Unix Makefiles"
    AND CMAKE_VERSION VERSION_GREATER_EQUAL "3.18")
  include(cmake/batch_outputs.cmake)
endif()
add_custom_target(drdds_cpp_headers ALL)
add_custom_target(drdds_binding_path ALL)
rosidl_generate_interfaces(${PROJECT_NAME}
  ${MSG_FILES}
  ${SRV_FILES}
  DEPENDENCIES geometry_msgs std_msgs sensor_msgs
)
if(COMMAND drdds_finish_batch)
  drdds_finish_batch()
endif()
if(TARGET drdds__cpp)
  add_dependencies(drdds_cpp_headers drdds__cpp)
endif()
if(TARGET ament_cmake_python_copy_drdds AND TARGET drdds__py)
  add_dependencies(ament_cmake_python_copy_drdds drdds__py)
endif()
if(TARGET drdds__rosidl_generator_py)
  add_dependencies(drdds_binding_path drdds__rosidl_generator_py)
endif()
if(DEFINED _drdds_python)
  list(REMOVE_ITEM CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake/reuse")
  unset(_drdds_python)
endif()
if(DEFINED _py_dir)
  set(rosidl_generator_py_DIR "${_py_dir}")
endif()

# Keep original ROSIDL targets, their exports, compile flags and generator
# edges. Each backend shares its headers across the 21 IDLs.
if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.16")
  foreach(_part generator_c generator_py typesupport_c typesupport_cpp
      typesupport_introspection_c typesupport_introspection_cpp
      typesupport_fastrtps_c typesupport_fastrtps_cpp)
    set(_lib "${PROJECT_NAME}__rosidl_${_part}")
    if(TARGET ${_lib})
      set_target_properties(${_lib} PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 0)
    endif()
  endforeach()
  # A type's introspection specialization must be visible before its use
  # by a containing message. Sort generated C++ by the local message graph,
  # keeping the input IDL order of all other generators unchanged.
  set(_intro "${PROJECT_NAME}__rosidl_typesupport_introspection_cpp")
  if(TARGET ${_intro})
    get_target_property(_sources ${_intro} SOURCES)
    set(_dependencies "")
    foreach(_msg IN LISTS MSG_FILES)
      get_filename_component(_type "${_msg}" NAME_WE)
      string_camel_case_to_lower_case_underscore("${_type}" _key)
      list(APPEND _dependencies "${_key}")
      file(STRINGS "${_msg}" _fields REGEX "^[ \t]*([A-Z]|drdds/)")
      set(_needs_${_key} "")
      foreach(_field IN LISTS _fields)
        if(_field MATCHES "^[ \t]*(drdds/)?([A-Z][a-zA-Z0-9_]*)")
          string_camel_case_to_lower_case_underscore("${CMAKE_MATCH_2}" _dep)
          list(APPEND _needs_${_key} "${_dep}")
        endif()
      endforeach()
    endforeach()
    set(_sorted "")
    while(_dependencies)
      set(_progress FALSE)
      foreach(_key IN LISTS _dependencies)
        set(_pending FALSE)
        foreach(_dep IN LISTS _needs_${_key})
          if(_dep IN_LIST _dependencies)
            set(_pending TRUE)
          endif()
        endforeach()
        if(NOT _pending)
          foreach(_file IN LISTS _sources)
            if(_file MATCHES "/${_key}__type_support[.]cpp$")
              list(APPEND _sorted "${_file}")
              list(REMOVE_ITEM _sources "${_file}")
            endif()
          endforeach()
          list(REMOVE_ITEM _dependencies "${_key}")
          set(_progress TRUE)
        endif()
      endforeach()
      if(NOT _progress)
        set_property(TARGET ${_intro} PROPERTY UNITY_BUILD OFF)
        break()
      endif()
    endwhile()
    set_property(TARGET ${_intro} PROPERTY SOURCES ${_sorted} ${_sources})
  endif()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()

