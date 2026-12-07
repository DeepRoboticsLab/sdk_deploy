cmake_minimum_required(VERSION 3.5)
project(drdds)

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(POLICY CMP0148)
  cmake_policy(SET CMP0148 OLD)
endif()

# Enable CMake unity builds to amortize rosidl/FastCDR header parsing overhead.
set(CMAKE_UNITY_BUILD ON)
set(CMAKE_UNITY_BUILD_BATCH_SIZE 0)

# Auto-detect S10-only workspace (e.g. README real-robot scp of src/drdds + src/S10_sdk_deploy).
# Full monorepo builds containing Lite3/M20/M20S keep all 21 interfaces and C++ typesupports intact.
# Can be overridden explicitly via -DDRDDS_S10_MINIMAL=ON|OFF.
if(NOT DEFINED DRDDS_S10_MINIMAL)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../S10_sdk_deploy"
     AND NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../Lite3_sdk_deploy"
     AND NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../M20_sdk_deploy"
     AND NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../M20S_sdk_deploy"
     AND NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../lite3_transfer"
     AND NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../lite3_sdk_service")
    set(DRDDS_S10_MINIMAL ON CACHE BOOL "Build minimal pure-C drdds interface subset for S10")
  else()
    set(DRDDS_S10_MINIMAL OFF CACHE BOOL "Build minimal pure-C drdds interface subset for S10")
  endif()
endif()

set(BUILD_PLATFORM "x86" CACHE STRING "Target platform (x86 or arm)")

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

if(DRDDS_S10_MINIMAL)
  find_package(builtin_interfaces REQUIRED)

  set(DRDDS_INTERFACES
    "msg/MetaType.msg"
    "msg/JointData.msg"
    "msg/JointDataCmd.msg"
    "msg/JointsDataValue.msg"
    "msg/JointsDataCmdValue.msg"
    "msg/JointsData.msg"
    "msg/JointsDataCmd.msg"
    "msg/ImuDataValue.msg"
    "msg/ImuData.msg"
    "msg/BatteryDataValue.msg"
    "msg/BatteryData.msg"
    "msg/SteerValue.msg"
    "msg/Steer.msg"
  )

  # Python bindings are needed for x86 MuJoCo simulation, optional on arm real robot (README §4).
  if(NOT DEFINED DRDDS_ENABLE_PYTHON)
    if(BUILD_PLATFORM STREQUAL "arm")
      set(DRDDS_ENABLE_PYTHON OFF CACHE BOOL "Generate Python bindings for drdds")
    else()
      set(DRDDS_ENABLE_PYTHON ON CACHE BOOL "Generate Python bindings for drdds")
    endif()
  endif()

  set(_drdds_exts "rosidl_generator_type_description|rosidl_generator_c|rosidl_typesupport_c|rosidl_typesupport_fastrtps_c|rosidl_typesupport_introspection_c")
  # On ROS 2 Foxy, rosidl_typesupport_fastrtps_c depends on drdds__cpp and drdds__rosidl_typesupport_fastrtps_cpp.
  if("$ENV{ROS_DISTRO}" STREQUAL "foxy")
    set(_drdds_exts "${_drdds_exts}|rosidl_generator_cpp|rosidl_typesupport_fastrtps_cpp")
  endif()
  if(DRDDS_ENABLE_PYTHON)
    set(_drdds_exts "${_drdds_exts}|rosidl_generator_py")
  endif()
  list(FILTER AMENT_EXTENSIONS_rosidl_generate_idl_interfaces INCLUDE REGEX "^(${_drdds_exts}):")

  rosidl_generate_interfaces(${PROJECT_NAME}
    ${DRDDS_INTERFACES}
    DEPENDENCIES builtin_interfaces
  )
else()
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
endif()

# Exclude ROS 2 Jazzy+ per-message *__description.c files from unity batching (duplicate file-scope statics).
if(TARGET ${PROJECT_NAME}__rosidl_generator_c)
  get_target_property(_gc_srcs ${PROJECT_NAME}__rosidl_generator_c SOURCES)
  foreach(_s IN LISTS _gc_srcs)
    if(_s MATCHES "__description")
      set_source_files_properties("${_s}" PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON)
    endif()
  endforeach()
endif()

# Exclude C++ typesupport targets that share file-scope helper names on Jazzy+.
if(NOT "$ENV{ROS_DISTRO}" STREQUAL "foxy")
  foreach(_t ${PROJECT_NAME}__rosidl_typesupport_fastrtps_cpp ${PROJECT_NAME}__rosidl_typesupport_introspection_cpp)
    if(TARGET ${_t})
      set_target_properties(${_t} PROPERTIES UNITY_BUILD OFF)
    endif()
  endforeach()
endif()

if(DRDDS_S10_MINIMAL)
  ament_export_dependencies(rosidl_runtime_c)
else()
  ament_export_dependencies(rosidl_default_runtime)
endif()

ament_package()
