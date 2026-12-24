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

# Explicit interface list (replaces file(GLOB_RECURSE)): GLOB-based interface
# generation regenerates every message whenever any single one changes, which
# destroys incremental builds. Explicit lists rebuild only what changed.
set(MSG_FILES
  msg/BatteryData.msg
  msg/BatteryDataValue.msg
  msg/GamepadData.msg
  msg/ImuData.msg
  msg/ImuDataValue.msg
  msg/JointCmdValue.msg
  msg/JointData.msg
  msg/JointDataCmd.msg
  msg/JointValue.msg
  msg/JointsData.msg
  msg/JointsDataCmd.msg
  msg/JointsDataCmdValue.msg
  msg/JointsDataValue.msg
  msg/MetaType.msg
  msg/RobotStatus.msg
  msg/StdMsgFloat32.msg
  msg/StdMsgInt32.msg
  msg/StdStatus.msg
  msg/Steer.msg
  msg/SteerValue.msg
)

set(SRV_FILES
  srv/StdSrvInt32.srv
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${MSG_FILES}
  ${SRV_FILES}
  DEPENDENCIES geometry_msgs std_msgs sensor_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

include(${CMAKE_CURRENT_LIST_DIR}/unity_patch.cmake)

include(${CMAKE_CURRENT_LIST_DIR}/gen_opt_patch.cmake)
