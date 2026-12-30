cmake_minimum_required(VERSION 3.5)
# An explicit ARM build in the SDK workspace can overlap ROSIDL and
# the controller. A stand-alone interface package has no SDK dependency.
set(_s10_workspace OFF)
set(_s10_source "${CMAKE_CURRENT_SOURCE_DIR}/../S10_sdk_deploy")
# A cached ON/OFF default becomes stale if the sibling is moved or ignored.
# Ask Make to reconfigure when its availability changes, even without -D flags.
if(NOT S10_CORE_DIR AND CMAKE_VERSION VERSION_GREATER_EQUAL 3.20
    AND CMAKE_GENERATOR STREQUAL "Unix Makefiles")
  file(GLOB _s10_layout CONFIGURE_DEPENDS
    "${_s10_source}/CMakeLists.txt" "${_s10_source}/package.xml"
    "${_s10_source}/cmake/Unified.cmake" "${_s10_source}/third_party/eigen/Eigen/Core"
    "${_s10_source}/third_party/gamepad/src"
    "${_s10_source}/third_party/onnxruntime/arm/lib/libonnxruntime.so"
    "${_s10_source}/COLCON_IGNORE" "${_s10_source}/AMENT_IGNORE" "${_s10_source}/CATKIN_IGNORE")
endif()
if(BUILD_PLATFORM STREQUAL "arm" AND CMAKE_GENERATOR STREQUAL "Unix Makefiles"
    AND "$ENV{ROS_DISTRO}" MATCHES "^(humble|jazzy)$" AND CMAKE_VERSION VERSION_GREATER_EQUAL 3.20
    AND NOT CMAKE_TOOLCHAIN_FILE AND NOT S10_CORE_DIR
    AND (NOT DEFINED DRDDS_BATCH_GENERATORS OR DRDDS_BATCH_GENERATORS)
    AND CMAKE_CURRENT_BINARY_DIR MATCHES "/drdds$"
    AND EXISTS "${CMAKE_CURRENT_BINARY_DIR}/colcon_command_prefix_build.sh"
    AND EXISTS "${_s10_source}/CMakeLists.txt"
    AND EXISTS "${_s10_source}/package.xml"
    AND EXISTS "${_s10_source}/cmake/Unified.cmake"
    AND EXISTS "${_s10_source}/third_party/eigen/Eigen/Core"
    AND EXISTS "${_s10_source}/third_party/gamepad/src"
    AND EXISTS "${_s10_source}/third_party/onnxruntime/arm/lib/libonnxruntime.so"
    AND NOT EXISTS "${_s10_source}/COLCON_IGNORE"
    AND NOT EXISTS "${_s10_source}/AMENT_IGNORE"
    AND NOT EXISTS "${_s10_source}/CATKIN_IGNORE")
  set(_s10_workspace ON)
endif()
set(S10_PIPELINE "AUTO" CACHE STRING "Compile S10 while generating drdds (AUTO, ON, OFF)")
set_property(CACHE S10_PIPELINE PROPERTY STRINGS AUTO ON OFF)
if(S10_PIPELINE STREQUAL "AUTO")
  set(S10_PIPELINE "${_s10_workspace}")
endif()
if(NOT S10_CORE_DIR AND (NOT EXISTS "${_s10_source}/CMakeLists.txt"
    OR EXISTS "${_s10_source}/COLCON_IGNORE" OR EXISTS "${_s10_source}/AMENT_IGNORE"
    OR EXISTS "${_s10_source}/CATKIN_IGNORE"))
  set(S10_PIPELINE OFF)
endif()
if(NOT S10_CORE_DIR)
  file(GENERATE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/pipeline.mode" CONTENT "${S10_PIPELINE}")
endif()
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

set(_drdds_glob)
if(S10_EARLY_HEADERS)
  set(_drdds_glob CONFIGURE_DEPENDS)
endif()
file(GLOB_RECURSE MSG_FILES ${_drdds_glob} RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/msg" "msg/*.msg")
list(TRANSFORM MSG_FILES PREPEND "msg/")

file(GLOB_RECURSE SRV_FILES ${_drdds_glob} RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/srv" "srv/*.srv")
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
  if("$ENV{ROS_DISTRO}" STREQUAL "jazzy" AND NOT AMENT_CMAKE_SYMLINK_INSTALL
      AND TARGET drdds__rosidl_generator_c AND TARGET drdds__rosidl_typesupport_introspection_c)
    include(cmake/InstallTypeSupport.cmake)
  endif()
endif()

include(cmake/DrddsUnity.cmake)
drdds_group_sources()

# Optional workspace-only consumer. Ordinary standalone drdds does not
# depend on the SDK and still builds/installs every original interface.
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

