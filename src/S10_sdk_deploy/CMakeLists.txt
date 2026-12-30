cmake_minimum_required(VERSION 3.10)

set(_s10_workspace OFF)
if(BUILD_PLATFORM STREQUAL "arm" AND CMAKE_GENERATOR STREQUAL "Unix Makefiles"
    AND "$ENV{ROS_DISTRO}" MATCHES "^(humble|jazzy)$" AND CMAKE_VERSION VERSION_GREATER_EQUAL 3.20
    AND NOT CMAKE_TOOLCHAIN_FILE AND NOT S10_BUILD_TRANSPORT AND NOT _s10_in_tree
    AND (NOT DEFINED DRDDS_BATCH_GENERATORS OR DRDDS_BATCH_GENERATORS)
    AND EXISTS "${CMAKE_CURRENT_BINARY_DIR}/../drdds/s10/controller.id")
  set(_s10_workspace ON)
endif()
set(S10_PIPELINE "AUTO" CACHE STRING "Overlap S10 compilation and ROSIDL (AUTO, ON, OFF)")
set_property(CACHE S10_PIPELINE PROPERTY STRINGS AUTO ON OFF)
if(S10_PIPELINE STREQUAL "AUTO")
  set(S10_PIPELINE "${_s10_workspace}")
endif()
set(BUILD_PLATFORM "x86" CACHE STRING "Target platform (x86 or arm)")
if(S10_PIPELINE AND NOT _s10_in_tree AND NOT S10_BUILD_CORE AND NOT S10_BUILD_TRANSPORT AND NOT S10_BUILD_GAMEPAD)
  include(cmake/Overlap.cmake)
  if(_s10_ready)
    return()
  endif()
endif()

project(s10_sdk_deploy LANGUAGES CXX)

if(_s10_in_tree)
  # ament_cmake_ros may define the parent package name at directory scope.
  remove_definitions(-DROS_PACKAGE_NAME=\"drdds\")
endif()

# 设置C++标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 默认构建类型
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
# 警告忽略和编译选项
add_definitions(-w)
add_compile_options(-fPIC)


if(BUILD_PLATFORM STREQUAL "arm")
  set(CMAKE_C_COMPILER "aarch64-linux-gnu-gcc")
  set(CMAKE_CXX_COMPILER "aarch64-linux-gnu-g++") 
endif()

set(THIRD_PARTY ${CMAKE_CURRENT_SOURCE_DIR}/third_party)

include_directories(
  include/types
  include/utils
  interface/robot
  interface/user_command
  interface/network
  interface/ros
  state_machine
  run_policy
  ${THIRD_PARTY}/eigen/
  ${THIRD_PARTY}/gamepad/include
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/include
)

if(S10_BUILD_GAMEPAD)
  # No ROSIDL files are needed for the vendor gamepad sources.
  add_subdirectory(interface)
  set_target_properties(interface PROPERTIES ARCHIVE_OUTPUT_DIRECTORY "${S10_BUILD_GAMEPAD}/interface")
  return()
endif()

if(S10_BUILD_CORE)
  include(cmake/Core.cmake)
  set_target_properties(s10_control PROPERTIES OUTPUT_NAME s10_archive)
  return()
endif()

# The private transport archive needs only the same interpreter used by
# the workspace for early headers. Let ament resolve any explicit override.
if(S10_BUILD_TRANSPORT AND S10_ROS_PYTHON AND EXISTS "${S10_ROS_PYTHON}"
    AND NOT TARGET Python3::Interpreter
    AND (NOT Python3_EXECUTABLE OR Python3_EXECUTABLE STREQUAL S10_ROS_PYTHON))
  set(Python3_EXECUTABLE "${S10_ROS_PYTHON}")
  add_executable(Python3::Interpreter IMPORTED)
  set_property(TARGET Python3::Interpreter PROPERTY IMPORTED_LOCATION "${S10_ROS_PYTHON}")
endif()
# 查找依赖包
if(S10_BUILD_TRANSPORT)
  # This private archive doesn't install or export an ament package.
  find_package(ament_cmake_core REQUIRED)
  include("${CMAKE_CURRENT_SOURCE_DIR}/../drdds/cmake/WorkspacePaths.cmake")
else()
  find_package(ament_cmake REQUIRED)
endif()
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
if(S10_BUILD_TRANSPORT)
  include(cmake/Transport.cmake)
  target_include_directories(s10_transport PRIVATE "${S10_BUILD_TRANSPORT}/include")
  set_target_properties(s10_transport PROPERTIES OUTPUT_NAME s10_wire)
  return()
endif()
if(NOT _s10_in_tree)
  find_package(drdds REQUIRED)
endif()

include(cmake/Controller.cmake)

# 运行时路径设置
set(CMAKE_EXE_LINKER_FLAGS "-Wl,--disable-new-dtags")
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)


set(CMAKE_INSTALL_RPATH 
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/
  ../lib/onnxruntime/
)

if(_s10_in_tree)
  list(APPEND CMAKE_INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/lib")
endif()
if(S10_CORE_DIR)
  if(S10_CORE_DIR STREQUAL S10_WIRE_DIR)
    # Keep the just-edited gains independent of both the controller archive
    # and the complete ROSIDL tree. Make checks them in the SDK build.
    add_library(policy_defaults STATIC IMPORTED)
    set_target_properties(policy_defaults PROPERTIES IMPORTED_LOCATION "${S10_WIRE_DIR}/libs10_gains.a")
    add_executable(rl_deploy EXCLUDE_FROM_ALL run_policy/gains.hpp)
    target_link_libraries(rl_deploy s10_wire policy_defaults)
  else()
    add_library(s10_gains OBJECT run_policy/gains.cpp)
    add_executable(rl_deploy EXCLUDE_FROM_ALL $<TARGET_OBJECTS:s10_gains> ${controller_units})
    target_link_libraries(rl_deploy s10_archive s10_wire)
  endif()
  set_target_properties(rl_deploy PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${S10_CORE_DIR}"
    LINKER_LANGUAGE CXX)
else()
  add_executable(rl_deploy run_policy/gains.cpp ${controller_units})
endif()
set_source_files_properties(run_policy/gains.cpp PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON)
add_library(onnxruntime SHARED IMPORTED)
set_target_properties(onnxruntime PROPERTIES IMPORTED_LOCATION
  "${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/libonnxruntime.so")

if(_s10_in_tree)
  ament_target_dependencies(rl_deploy rclcpp std_msgs)
  foreach(lib IN ITEMS generator_c typesupport_fastrtps_c typesupport_introspection_c
      typesupport_fastrtps_cpp typesupport_introspection_cpp typesupport_cpp
      generator_py typesupport_c)
    if(TARGET drdds__rosidl_${lib})
      target_link_libraries(rl_deploy drdds__rosidl_${lib})
    endif()
  endforeach()
else()
  ament_target_dependencies(rl_deploy rclcpp std_msgs drdds)
endif()
target_link_libraries(rl_deploy interface onnxruntime -lpthread -lm -lrt -ldl -lstdc++)

if(_s10_in_tree)
  get_filename_component(_source "${CMAKE_CURRENT_SOURCE_DIR}" REALPATH)
  if(NOT S10_CORE_DIR)
    set(S10_CORE_DIR "${CMAKE_CURRENT_BINARY_DIR}")
  endif()
  if(S10_WIRE_DIR)
    # Keep SDK package parsing independent of message generation. Use
    # the installed ament parser, interpreter, and original input files.
    set(parser "${ament_cmake_core_DIR}/core/package_xml_2_cmake.py")
    set(xml "${CMAKE_CURRENT_SOURCE_DIR}/package.xml")
    set(parsed "${CMAKE_CURRENT_BINARY_DIR}/ament_cmake_core/package.cmake")
    set(id "${S10_CORE_DIR}/manifest.id")
    set(probe "${CMAKE_CURRENT_SOURCE_DIR}/cmake/Manifest.cmake")
    add_custom_command(OUTPUT "${parsed}" "${id}"
      COMMAND "${CMAKE_COMMAND}" -E make_directory "${CMAKE_CURRENT_BINARY_DIR}/ament_cmake_core"
      COMMAND Python3::Interpreter "${parser}" "${xml}" "${parsed}"
      COMMAND "${CMAKE_COMMAND}" "-Dparser=${parser}" "-Dxml=${xml}"
        "-Dparsed=${parsed}" "-Did=${id}" -P "${probe}"
      DEPENDS "${parser}" "${xml}" "${probe}"
      VERBATIM)
    add_custom_target(s10_package ALL DEPENDS "${parsed}" "${id}")
  endif()
  get_target_property(_interpreter Python3::Interpreter IMPORTED_LOCATION)
  file(GENERATE OUTPUT "${S10_CORE_DIR}/python.path" CONTENT "${_interpreter}")
  file(GENERATE OUTPUT "${S10_CORE_DIR}/controller.id"
    CONTENT "${_source}|${BUILD_PLATFORM}|${CMAKE_GENERATOR}|${CMAKE_BUILD_TYPE}")
  return()
endif()

include(cmake/InstallController.cmake)

ament_package()
