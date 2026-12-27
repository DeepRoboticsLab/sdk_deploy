cmake_minimum_required(VERSION 3.5)
if(S10_PIPELINE AND NOT S10_CORE_DIR AND CMAKE_GENERATOR STREQUAL "Unix Makefiles"
    AND (NOT DEFINED DRDDS_BATCH_GENERATORS OR DRDDS_BATCH_GENERATORS)
    AND "$ENV{ROS_DISTRO}" MATCHES "^(humble|jazzy)$"
    AND CMAKE_VERSION VERSION_GREATER_EQUAL 3.18
    AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../S10_sdk_deploy/cmake/Core.cmake")
  project(drdds LANGUAGES NONE)
  include(cmake/ParallelConfigure.cmake)
  return()
endif()
project(drdds)
set(BUILD_PLATFORM "${BUILD_PLATFORM}" CACHE STRING "Target selected by the parent workspace")


# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

get_property(_inherited_options DIRECTORY PROPERTY COMPILE_OPTIONS)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(POLICY CMP0148)
  cmake_policy(SET CMP0148 OLD)
endif()

if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.18 AND "$ENV{ROS_DISTRO}" MATCHES "^(humble|jazzy)$")
  list(INSERT CMAKE_MODULE_PATH 0 "${CMAKE_CURRENT_SOURCE_DIR}/cmake/modules")
endif()
include(cmake/WorkspacePython.cmake)
find_package(ament_cmake REQUIRED)
if(S10_WIRE_DIR)
  include(cmake/WorkspacePaths.cmake)
endif()
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

file(GLOB_RECURSE MSG_FILES RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/msg" "msg/*.msg")
list(TRANSFORM MSG_FILES PREPEND "msg/")

file(GLOB_RECURSE SRV_FILES RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/srv" "srv/*.srv")
list(TRANSFORM SRV_FILES PREPEND "srv/")

include(cmake/DrddsBatch.cmake)
rosidl_generate_interfaces(${PROJECT_NAME}
  ${MSG_FILES}
  ${SRV_FILES}
  DEPENDENCIES geometry_msgs std_msgs sensor_msgs
)

if(DRDDS_COLLECTING)
  set(DRDDS_COLLECTING FALSE)
  drdds_batch_commands()
endif()

include(cmake/DrddsUnity.cmake)
drdds_group_sources()

# Optional workspace-only consumer. Ordinary standalone drdds does not
# depend on the SDK and still builds/installs every original interface.
option(S10_PIPELINE "Compile S10 while generating drdds in this workspace" OFF)
if(S10_PIPELINE AND TARGET drdds__rosidl_generator_cpp AND
   EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../S10_sdk_deploy/cmake/Controller.cmake"
   AND NOT CMAKE_CONFIGURATION_TYPES)
  get_property(_drdds_options DIRECTORY PROPERTY COMPILE_OPTIONS)
  set_property(DIRECTORY PROPERTY COMPILE_OPTIONS "${_inherited_options}")
  set(_s10_in_tree TRUE)
  add_subdirectory(../S10_sdk_deploy s10)
  unset(_s10_in_tree)
  set_property(DIRECTORY PROPERTY COMPILE_OPTIONS "${_drdds_options}")
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()

