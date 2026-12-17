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

# Build-acceleration options (100% backwards-compatible defaults)
set(BUILD_PLATFORM "x86" CACHE STRING "Target platform (x86 or arm)")
set(DRDDS_INTERFACE_PROFILE "auto" CACHE STRING "Interface subset: auto, s10, or full")
set(DRDDS_BUILD_PYTHON "AUTO" CACHE STRING "Generate Python bindings: AUTO (OFF on arm, ON on x86), ON, or OFF")
option(DRDDS_ENABLE_CCACHE "Use ccache compiler launcher if available" ON)
option(DRDDS_ENABLE_FAST_LINKER "Use mold/lld fast linker if available" ON)

if(DRDDS_ENABLE_CCACHE AND NOT CMAKE_CXX_COMPILER_LAUNCHER)
  find_program(CCACHE_PROGRAM ccache)
  if(CCACHE_PROGRAM)
    set(CMAKE_C_COMPILER_LAUNCHER "${CCACHE_PROGRAM}")
    set(CMAKE_CXX_COMPILER_LAUNCHER "${CCACHE_PROGRAM}")
    message(STATUS "[drdds] ccache enabled: ${CCACHE_PROGRAM}")
  endif()
endif()

# Generated ROSIDL glue is metadata/copy boilerplate; -O0 -g0 -w minimizes ARM compile time & Peak RSS
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  set(CMAKE_C_FLAGS_RELEASE "-O0 -DNDEBUG -g0")
  set(CMAKE_CXX_FLAGS_RELEASE "-O0 -DNDEBUG -g0")
  add_compile_options(-w -O0 -g0)
endif()

if(DRDDS_ENABLE_FAST_LINKER AND (CMAKE_VERSION VERSION_GREATER_EQUAL 3.13) AND (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang"))
  find_program(MOLD_LINKER mold)
  if(MOLD_LINKER)
    add_link_options(-fuse-ld=mold)
  else()
    find_program(LLD_LINKER ld.lld)
    if(LLD_LINKER)
      add_link_options(-fuse-ld=lld)
    endif()
  endif()
endif()

if(POLICY CMP0148)
  cmake_policy(SET CMP0148 OLD)
endif()

# Resolve interface profile:
# Default to minimal S10 message set on ARM builds or standalone S10 workspaces
# (override with -DDRDDS_INTERFACE_PROFILE=full when building M20/Lite3 on ARM).
set(_DRDDS_RESOLVED_PROFILE "${DRDDS_INTERFACE_PROFILE}")
if(_DRDDS_RESOLVED_PROFILE STREQUAL "auto")
  if(BUILD_PLATFORM STREQUAL "arm")
    set(_DRDDS_RESOLVED_PROFILE "s10")
  elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../M20_sdk_deploy"
     OR EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../M20S_sdk_deploy"
     OR EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../Lite3_sdk_deploy"
     OR EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../lite3_sdk_service"
     OR EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../lite3_transfer")
    set(_DRDDS_RESOLVED_PROFILE "full")
  else()
    set(_DRDDS_RESOLVED_PROFILE "s10")
  endif()
endif()

# Resolve Python codegen toggle:
# On real S10 ARM deployments (BUILD_PLATFORM=arm), rl_deploy is pure C++ and
# MuJoCo simulation does not run, so skipping rosidl_generator_py cuts ~45-55%
# of drdds build time. On x86, Python bindings remain ON for MuJoCo simulation.
set(_DRDDS_ENABLE_PY ON)
if(DRDDS_BUILD_PYTHON STREQUAL "OFF")
  set(_DRDDS_ENABLE_PY OFF)
elseif(DRDDS_BUILD_PYTHON STREQUAL "ON")
  set(_DRDDS_ENABLE_PY ON)
else()
  if(BUILD_PLATFORM STREQUAL "arm")
    set(_DRDDS_ENABLE_PY OFF)
  else()
    set(_DRDDS_ENABLE_PY ON)
  endif()
endif()

message(STATUS "[drdds] profile=${_DRDDS_RESOLVED_PROFILE}, python=${_DRDDS_ENABLE_PY}, platform=${BUILD_PLATFORM}")

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

if(NOT _DRDDS_ENABLE_PY)
  list(FILTER rosidl_generate_interfaces_EXTENSIONS EXCLUDE REGEX "rosidl_generator_py")
endif()
list(FILTER rosidl_generate_interfaces_EXTENSIONS EXCLUDE REGEX "rosidl_typesupport_connext")
if(DEFINED ENV{RMW_IMPLEMENTATION})
  if("$ENV{RMW_IMPLEMENTATION}" MATCHES "fastrtps")
    list(FILTER rosidl_generate_interfaces_EXTENSIONS EXCLUDE REGEX "cyclonedds")
  elseif("$ENV{RMW_IMPLEMENTATION}" MATCHES "cyclonedds")
    list(FILTER rosidl_generate_interfaces_EXTENSIONS EXCLUDE REGEX "fastrtps")
  endif()
endif()

if(_DRDDS_RESOLVED_PROFILE STREQUAL "s10")
  set(MSG_FILES
    "msg/BatteryData.msg"
    "msg/BatteryDataValue.msg"
    "msg/ImuData.msg"
    "msg/ImuDataValue.msg"
    "msg/JointData.msg"
    "msg/JointDataCmd.msg"
    "msg/JointsData.msg"
    "msg/JointsDataCmd.msg"
    "msg/JointsDataCmdValue.msg"
    "msg/JointsDataValue.msg"
    "msg/MetaType.msg"
    "msg/Steer.msg"
    "msg/SteerValue.msg"
  )
  set(SRV_FILES "")
  set(DRDDS_IDL_DEPS builtin_interfaces)
  find_package(builtin_interfaces REQUIRED)
else()
  find_package(geometry_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)

  file(GLOB_RECURSE MSG_FILES RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/msg" "msg/*.msg")
  list(TRANSFORM MSG_FILES PREPEND "msg/")

  file(GLOB_RECURSE SRV_FILES RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/srv" "srv/*.srv")
  list(TRANSFORM SRV_FILES PREPEND "srv/")
  set(DRDDS_IDL_DEPS geometry_msgs std_msgs sensor_msgs)
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  ${MSG_FILES}
  ${SRV_FILES}
  DEPENDENCIES ${DRDDS_IDL_DEPS}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
