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

file(GLOB_RECURSE MSG_FILES RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/msg" "msg/*.msg")
list(TRANSFORM MSG_FILES PREPEND "msg/")

file(GLOB_RECURSE SRV_FILES RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/srv" "srv/*.srv")
list(TRANSFORM SRV_FILES PREPEND "srv/")

# Scope the acceleration to each build-tree generator process. Keep the
# installed generator itself as an explicit dependency.
option(DRDDS_FAST_IDL "Reuse Humble EmPy templates within each generator" ON)
if(DRDDS_FAST_IDL AND "$ENV{ROS_DISTRO}" STREQUAL "humble")
  foreach(backend IN ITEMS generator_c generator_cpp generator_py
      typesupport_c typesupport_cpp typesupport_introspection_c
      typesupport_introspection_cpp typesupport_fastrtps_c typesupport_fastrtps_cpp)
    set(prefix "rosidl_${backend}")
    set(installed_generator "${${prefix}_BIN}")
    if(EXISTS "${installed_generator}")
      list(APPEND ${prefix}_GENERATOR_FILES "${installed_generator}")
      set(${prefix}_BIN "${CMAKE_CURRENT_BINARY_DIR}/${prefix}_fast.py")
      configure_file(generator.py.in "${${prefix}_BIN}" @ONLY)
    endif()
  endforeach()
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  ${MSG_FILES}
  ${SRV_FILES}
  DEPENDENCIES geometry_msgs std_msgs sensor_msgs
)

# Group the generated per-message type support sources. Retain every
# generator, message, service, install rule and middleware implementation.
if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.16" AND "$ENV{ROS_DISTRO}" STREQUAL "humble")
  # C++ introspection defines explicit template specializations. In a
  # combined TU put nested types first, without changing IDL input order.
  set(introspection "${PROJECT_NAME}__rosidl_typesupport_introspection_cpp")
  if(TARGET "${introspection}")
    get_target_property(rest "${introspection}" SOURCES)
    set(nested)
    foreach(msg IN ITEMS meta_type joint_data joint_data_cmd joints_data_value
        joints_data_cmd_value steer_value imu_data_value battery_data_value)
      foreach(source IN LISTS rest)
        if(source MATCHES "/${msg}__type_support[.]cpp$")
          list(APPEND nested "${source}")
        endif()
      endforeach()
    endforeach()
    if(nested)
      list(REMOVE_ITEM rest ${nested})
      set_property(TARGET "${introspection}" PROPERTY SOURCES ${nested} ${rest})
    endif()
  endif()
  foreach(backend IN ITEMS typesupport_cpp typesupport_fastrtps_cpp
      typesupport_c typesupport_fastrtps_c
      typesupport_introspection_c generator_c typesupport_introspection_cpp generator_py)
    set(target_name "${PROJECT_NAME}__rosidl_${backend}")
    if(TARGET "${target_name}")
      set_target_properties("${target_name}" PROPERTIES
        UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 0)
    endif()
  endforeach()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()

