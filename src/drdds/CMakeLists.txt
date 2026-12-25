cmake_minimum_required(VERSION 3.16)
project(drdds)

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

set(CMAKE_OPTIMIZE_DEPENDENCIES ON)
set(CMAKE_INSTALL_MESSAGE LAZY)
set(CMAKE_UNITY_BUILD ON)
set(CMAKE_UNITY_BUILD_BATCH_SIZE 21)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-pipe -w)
endif()

find_program(DRDDS_FAST_LINKER NAMES ld.lld lld ld.gold)
if(DRDDS_FAST_LINKER)
  if(DRDDS_FAST_LINKER MATCHES "lld")
    add_link_options(-fuse-ld=lld)
  elseif(DRDDS_FAST_LINKER MATCHES "gold")
    add_link_options(-fuse-ld=gold)
  endif()
endif()

if(POLICY CMP0148)
  cmake_policy(SET CMP0148 OLD)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

file(GLOB_RECURSE MSG_FILES RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/msg" "msg/*.msg")
list(TRANSFORM MSG_FILES PREPEND "msg/")

file(GLOB_RECURSE SRV_FILES RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/srv" "srv/*.srv")
list(TRANSFORM SRV_FILES PREPEND "srv/")

rosidl_generate_interfaces(${PROJECT_NAME}
  ${MSG_FILES}
  ${SRV_FILES}
  DEPENDENCIES geometry_msgs std_msgs sensor_msgs
)

# Pre-forked parallel in-process ROSIDL Python codegen (runs once per interface change,
# populates exact official outputs before target builds so serial Python waves become instant no-ops)
set(_drdds_idl_inputs)
foreach(_f IN LISTS MSG_FILES SRV_FILES)
  list(APPEND _drdds_idl_inputs "${CMAKE_CURRENT_SOURCE_DIR}/${_f}")
endforeach()
set(_drdds_codegen_stamp "${CMAKE_CURRENT_BINARY_DIR}/drdds_batch_codegen.stamp")
set(_drdds_py_ts "c")
foreach(_ts IN LISTS rosidl_typesupport_c_TYPESUPPORT_IMPLS)
  string(REPLACE "rosidl_typesupport_" "" _short_ts "${_ts}")
  list(APPEND _drdds_py_ts "${_short_ts}")
endforeach()
list(REMOVE_DUPLICATES _drdds_py_ts)

add_custom_command(
  OUTPUT "${_drdds_codegen_stamp}"
  COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/scripts/batch_rosidl_codegen.py"
    "${CMAKE_CURRENT_BINARY_DIR}"
    "${_drdds_codegen_stamp}"
    "${rosidl_typesupport_c_TYPESUPPORT_IMPLS}"
    "${rosidl_typesupport_cpp_TYPESUPPORT_IMPLS}"
    "${_drdds_py_ts}"
  DEPENDS ${_drdds_idl_inputs} "${CMAKE_CURRENT_SOURCE_DIR}/scripts/batch_rosidl_codegen.py"
  COMMENT "Running parallel pre-forked ROSIDL codegen for drdds"
  VERBATIM
)
add_custom_target(${PROJECT_NAME}_batch_codegen DEPENDS "${_drdds_codegen_stamp}")

foreach(_dep_tgt
  ${PROJECT_NAME}__rosidl_generator_type_description
  ${PROJECT_NAME}__rosidl_generator_c
  ${PROJECT_NAME}__cpp
  ${PROJECT_NAME}__rosidl_typesupport_fastrtps_c
  ${PROJECT_NAME}__rosidl_typesupport_fastrtps_cpp
  ${PROJECT_NAME}__rosidl_typesupport_introspection_c
  ${PROJECT_NAME}__rosidl_typesupport_introspection_cpp
  ${PROJECT_NAME}__rosidl_typesupport_c
  ${PROJECT_NAME}__rosidl_typesupport_cpp
  ${PROJECT_NAME}__py
)
  if(TARGET ${_dep_tgt})
    add_dependencies(${_dep_tgt} ${PROJECT_NAME}_batch_codegen)
  endif()
endforeach()

# Guard against unprefixed static symbols in Jazzy *__description.c files under unity build
if(TARGET ${PROJECT_NAME}__rosidl_generator_c)
  get_target_property(_gen_c_srcs ${PROJECT_NAME}__rosidl_generator_c SOURCES)
  foreach(_f IN LISTS _gen_c_srcs)
    if(_f MATCHES "__description\\.c$")
      set_source_files_properties("${_f}" PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON)
    endif()
  endforeach()
  set_target_properties(${PROJECT_NAME}__rosidl_generator_c PROPERTIES UNITY_BUILD_BATCH_SIZE 25)
endif()

# Separate nested leaf messages from parent messages in introspection_cpp
if(TARGET ${PROJECT_NAME}__rosidl_typesupport_introspection_cpp)
  set_target_properties(${PROJECT_NAME}__rosidl_typesupport_introspection_cpp PROPERTIES
    UNITY_BUILD ON
    UNITY_BUILD_MODE GROUP
  )
  get_target_property(_icpp_srcs ${PROJECT_NAME}__rosidl_typesupport_introspection_cpp SOURCES)
  foreach(_f IN LISTS _icpp_srcs)
    if(_f MATCHES "(value|meta_type)__type_support\\.cpp$")
      set_source_files_properties("${_f}" PROPERTIES UNITY_GROUP "leaf_msgs")
    else()
      set_source_files_properties("${_f}" PROPERTIES UNITY_GROUP "parent_msgs")
    endif()
  endforeach()
endif()

foreach(_tgt
  ${PROJECT_NAME}__rosidl_typesupport_fastrtps_c
  ${PROJECT_NAME}__rosidl_typesupport_fastrtps_cpp
  ${PROJECT_NAME}__rosidl_typesupport_introspection_c
  ${PROJECT_NAME}__rosidl_typesupport_c
  ${PROJECT_NAME}__rosidl_typesupport_cpp
)
  if(TARGET ${_tgt})
    set_target_properties(${_tgt} PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 25)
  endif()
endforeach()

if(TARGET ${PROJECT_NAME}__rosidl_generator_py)
  set_target_properties(${PROJECT_NAME}__rosidl_generator_py PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 25)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
