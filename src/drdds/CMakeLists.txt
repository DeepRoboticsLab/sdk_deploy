cmake_minimum_required(VERSION 3.16)
project(drdds)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

# Preserve exact upstream drdds build type (no forced Release override, zero -O downgrade)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-pipe -w)
endif()

if(POLICY CMP0148)
  cmake_policy(SET CMP0148 OLD)
endif()

# Compile generated ROSIDL translation units via CMake Unity Build to avoid
# redundant parsing of ROS 2 / FastCDR / Python headers across all 21 interfaces
# while preserving every C, C++, Python, FastRTPS, and introspection target.
set(CMAKE_UNITY_BUILD ON)
set(CMAKE_UNITY_BUILD_BATCH_SIZE 0)

set(BUILD_TESTING OFF)
set(AMENT_CMAKE_UNINSTALL_TARGET OFF)
find_package(ament_cmake REQUIRED)

# On CMake >= 3.20, replace ament_cmake_core's pure-script normalize_path()
# (1000+ calls / 67k+ script ops during rosidl_generate_interfaces) with native C++ cmake_path.
if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.20")
  macro(normalize_path var path)
    set(_drdds_np_in "${path}")
    cmake_path(NORMAL_PATH _drdds_np_in OUTPUT_VARIABLE ${var})
    if(NOT "${${var}}" STREQUAL "/")
      string(REGEX REPLACE "/+$" "" ${var} "${${var}}")
    endif()
  endmacro()
endif()

find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# Parallelize upstream ROSIDL Python codegen across available CPU cores via
# CMake's built-in RULE_LAUNCH_CUSTOM property (single-pass IDL parsing +
# copy-on-write os.fork() template expansion; preserves 100% of targets/outputs).
if(UNIX AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/cmake/parallel_rosidl.py")
  if(Python3_EXECUTABLE)
    set(_drdds_python "${Python3_EXECUTABLE}")
  elseif(PYTHON_EXECUTABLE)
    set(_drdds_python "${PYTHON_EXECUTABLE}")
  else()
    find_program(_drdds_python python3)
  endif()
  ament_index_get_resources(_drdds_ts_c "rosidl_typesupport_c")
  ament_index_get_resources(_drdds_ts_cpp "rosidl_typesupport_cpp")
  string(REPLACE ";" "," _drdds_ts_c_csv "${_drdds_ts_c}")
  string(REPLACE ";" "," _drdds_ts_cpp_csv "${_drdds_ts_cpp}")
  file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/.drdds_ts_impls.txt"
    "c=${_drdds_ts_c_csv}\ncpp=${_drdds_ts_cpp_csv}\n")
  if(_drdds_python)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/cmake/fast_rosidl_launch.sh")
      set_property(GLOBAL PROPERTY RULE_LAUNCH_CUSTOM
        "/bin/sh ${CMAKE_CURRENT_SOURCE_DIR}/cmake/fast_rosidl_launch.sh ${_drdds_python}")
    else()
      set_property(GLOBAL PROPERTY RULE_LAUNCH_CUSTOM
        "${_drdds_python} -O ${CMAKE_CURRENT_SOURCE_DIR}/cmake/parallel_rosidl.py")
    endif()
  endif()
endif()

# Topologically ordered interfaces (leaf types before composite messages)
# so template specializations precede instantiations in Unity Build units.
set(MSG_FILES
  msg/MetaType.msg
  msg/BatteryDataValue.msg
  msg/ImuDataValue.msg
  msg/JointCmdValue.msg
  msg/JointData.msg
  msg/JointDataCmd.msg
  msg/JointValue.msg
  msg/SteerValue.msg
  msg/StdMsgFloat32.msg
  msg/StdMsgInt32.msg
  msg/StdStatus.msg
  msg/RobotStatus.msg
  msg/JointsDataValue.msg
  msg/JointsDataCmdValue.msg
  msg/BatteryData.msg
  msg/GamepadData.msg
  msg/ImuData.msg
  msg/Steer.msg
  msg/JointsData.msg
  msg/JointsDataCmd.msg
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
