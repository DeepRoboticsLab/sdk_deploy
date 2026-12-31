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

# C++ introspection specializes a template for each message. In a unity
# build each specialization must precede its first use in a parent message.
# GLOB already orders JointData and JointDataCmd before JointsData*Value.
if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.16 AND "$ENV{ROS_DISTRO}" MATCHES "^(foxy|humble)$"
    AND (NOT DEFINED CMAKE_UNITY_BUILD OR CMAKE_UNITY_BUILD))
  set(_drdds_unity ON)
  set(_nested_msgs ${MSG_FILES})
  list(FILTER _nested_msgs INCLUDE REGEX "/(MetaType|JointData|JointDataCmd|.*Value)[.]msg$")
  list(REMOVE_ITEM MSG_FILES ${_nested_msgs})
  list(PREPEND MSG_FILES ${_nested_msgs})
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  ${MSG_FILES}
  ${SRV_FILES}
  DEPENDENCIES geometry_msgs std_msgs sensor_msgs
)

# Amortize the ROS headers within each generated library. Keep the original
# targets and exports, and let other ROS generator versions use their defaults.
if(_drdds_unity)
  foreach(_suffix IN ITEMS generator_c generator_py typesupport_c typesupport_cpp
      typesupport_fastrtps_c typesupport_fastrtps_cpp
      typesupport_introspection_c typesupport_introspection_cpp)
    set(_target "${PROJECT_NAME}__rosidl_${_suffix}")
    if(TARGET ${_target})
      set_target_properties(${_target} PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 0)
    endif()
  endforeach()
  # Fast DDS emits the same forward declaration for each use of a nested type.
  if(TARGET ${PROJECT_NAME}__rosidl_typesupport_fastrtps_cpp AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(${PROJECT_NAME}__rosidl_typesupport_fastrtps_cpp PRIVATE -Wno-redundant-decls)
  endif()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()

