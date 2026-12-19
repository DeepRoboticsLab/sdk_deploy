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

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

if(S10_PIPELINE)
  # Recheck file lists when rebuilding the configured workspace.
  set(s10_watch_inputs CONFIGURE_DEPENDS)
endif()
file(GLOB_RECURSE MSG_FILES RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/msg" ${s10_watch_inputs} "msg/*.msg")
list(TRANSFORM MSG_FILES PREPEND "msg/")

file(GLOB_RECURSE SRV_FILES RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/srv" ${s10_watch_inputs} "srv/*.srv")
list(TRANSFORM SRV_FILES PREPEND "srv/")

if(S10_PIPELINE)
  if(NOT "$ENV{ROS_DISTRO}" STREQUAL "humble" OR NOT DEFINED ENV{S10_RUN_DIR})
    message(FATAL_ERROR "Use build-s10.sh in a separate Humble workspace for S10_PIPELINE.")
  endif()
  set(S10_COMPILE_WITH_MESSAGES ON)
  add_subdirectory(../S10_sdk_deploy s10)
  unset(S10_COMPILE_WITH_MESSAGES)
  # Give Make a path to the controller before it queues all the type support
  # libraries. Only drdds__cpp needs to finish before transport can compile.
  add_custom_target(s10_controller_objects ALL)
  add_dependencies(s10_controller_objects transport)
  configure_file(cpp_launch.py.in cpp_launch.py @ONLY)
  # The launcher imports the cache helper and still executes the stock tool.
  # Keep both inputs in rosidl's generation rule when replacing its entry point.
  list(APPEND rosidl_generator_cpp_GENERATOR_FILES
    "${rosidl_generator_cpp_BIN}" "${CMAKE_CURRENT_SOURCE_DIR}/template_cache.py")
  set(rosidl_generator_cpp_BIN "${CMAKE_CURRENT_BINARY_DIR}/cpp_launch.py")
  # Humble's individual generators each request the interpreter ament found.
  # Respect existing find modules and limit reuse to this generation step.
  set(_s10_lookup "${CMAKE_CURRENT_SOURCE_DIR}/cmake/rosidl")
  if(NOT _s10_lookup IN_LIST CMAKE_MODULE_PATH)
    list(APPEND CMAKE_MODULE_PATH "${_s10_lookup}")
    set(_s10_added_lookup TRUE)
  endif()
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  ${MSG_FILES}
  ${SRV_FILES}
  DEPENDENCIES geometry_msgs std_msgs sensor_msgs
)
if(S10_PIPELINE AND _s10_added_lookup)
  list(REMOVE_ITEM CMAKE_MODULE_PATH "${_s10_lookup}")
  unset(_s10_added_lookup)
endif()
unset(_s10_lookup)

# Batch only generated objects. Keep rosidl's interface order, install rules,
# Python extension modules and the shared-library boundaries intact.
option(DRDDS_BATCH_GENERATED "Batch Humble's generated type support" "${S10_PIPELINE}")
if(DRDDS_BATCH_GENERATED AND CMAKE_VERSION VERSION_GREATER_EQUAL "3.16"
    AND "$ENV{ROS_DISTRO}" STREQUAL "humble" AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
  foreach(kind IN ITEMS generator_c generator_py typesupport_c typesupport_cpp
      typesupport_fastrtps_c typesupport_fastrtps_cpp
      typesupport_introspection_c typesupport_introspection_cpp)
    set(lib "${PROJECT_NAME}__rosidl_${kind}")
    if(NOT TARGET ${lib})
      continue()
    endif()
    if(kind STREQUAL "typesupport_introspection_cpp")
      # A container message calls get_message_type_support_handle<T>() for
      # its fields. Define the field specializations before their first use.
      get_target_property(sources ${lib} SOURCES)
      set(envelopes ${sources})
      set(pattern "/(battery_data|gamepad_data|imu_data|joints_data|joints_data_cmd|steer)__type_support[.]cpp$")
      list(FILTER sources EXCLUDE REGEX "${pattern}")
      list(FILTER envelopes INCLUDE REGEX "${pattern}")
      set_property(TARGET ${lib} PROPERTY SOURCES "${sources};${envelopes}")
    elseif(kind STREQUAL "typesupport_fastrtps_cpp" AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
      # Each generated source redeclares serializers for its nested types.
      target_compile_options(${lib} PRIVATE -Wno-redundant-decls)
    endif()
    set_target_properties(${lib} PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 0)
  endforeach()
endif()

if(S10_PIPELINE)
  include(batch.cmake)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()

