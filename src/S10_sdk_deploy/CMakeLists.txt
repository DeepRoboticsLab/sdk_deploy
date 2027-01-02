cmake_minimum_required(VERSION 3.10)
project(s10_sdk_deploy LANGUAGES NONE)

option(S10_OVERLAP "Schedule bundled SDK objects with ROSIDL" ON)
set(s10_root "${CMAKE_CURRENT_SOURCE_DIR}")
get_filename_component(stage "${CMAKE_BINARY_DIR}/../drdds" ABSOLUTE)
if(S10_OVERLAP AND EXISTS "${stage}/s10-objects.cmake" AND
   CMAKE_GENERATOR STREQUAL "Unix Makefiles" AND
   (NOT CMAKE_BUILD_TYPE OR CMAKE_BUILD_TYPE STREQUAL "Release"))
  include("${stage}/s10-objects.cmake")
endif()

if(s10_stage_source STREQUAL s10_root AND s10_stage_dir STREQUAL stage AND
   s10_stage_platform STREQUAL BUILD_PLATFORM AND
   (NOT DEFINED CMAKE_CXX_FLAGS OR CMAKE_CXX_FLAGS STREQUAL s10_stage_flags) AND
   (NOT DEFINED CMAKE_CXX_FLAGS_RELEASE OR CMAKE_CXX_FLAGS_RELEASE STREQUAL s10_stage_release) AND
   (NOT DEFINED S10_COMPACT_ROS OR S10_COMPACT_ROS STREQUAL s10_stage_compact) AND
   EXISTS "${s10_stage_prefix}/share/drdds/cmake/drddsConfig.cmake")
  # Reuse the actual configured targets in the sibling build tree. Recheck
  # all dependencies, including on --packages-select s10_sdk_deploy.
  # Reuse the interpreter resolved by the bundled ROS build unless this
  # package has an explicit override. A standalone build uses normal discovery.
  if(EXISTS "${s10_stage_python}" AND NOT TARGET Python3::Interpreter AND
     (NOT DEFINED Python3_EXECUTABLE OR Python3_EXECUTABLE STREQUAL s10_stage_python))
    add_executable(Python3::Interpreter IMPORTED)
    set_property(TARGET Python3::Interpreter PROPERTY IMPORTED_LOCATION "${s10_stage_python}")
    set(Python3_EXECUTABLE "${s10_stage_python}")
  endif()
  find_package(ament_cmake REQUIRED)
  if(EXISTS "${s10_stage_manifest}" AND
     "${ament_cmake_core_DIR}/core/package_xml_2_cmake.py" STREQUAL s10_stage_xml_script AND
     NOT "${s10_root}/package.xml" IS_NEWER_THAN "${s10_stage_manifest}" AND
     NOT "${s10_stage_xml_script}" IS_NEWER_THAN "${s10_stage_manifest}")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
      "${s10_root}/package.xml" "${s10_stage_xml_script}")
    include("${s10_stage_manifest}")
    if(NOT _AMENT_PACKAGE_NAME STREQUAL PROJECT_NAME)
      message(FATAL_ERROR "SDK project name differs from its package.xml")
    endif()
  endif()
  if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.28)
    set(jobserver JOB_SERVER_AWARE TRUE)
  endif()
  add_custom_target(rl_deploy ALL
    COMMAND "${CMAKE_MAKE_PROGRAM}" -C "${stage}" rl_deploy
    ${jobserver} VERBATIM)
else()
  enable_language(CXX)
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(drdds REQUIRED)
  include(cmake/Settings.cmake)
  include(cmake/Components.cmake)
  include(cmake/Executable.cmake)
  unset(s10_stage_exe)
endif()

# An edit and relink can finish within the timestamp resolution of CMake's
# installer. Always refresh this one executable, including its install RPATH.
install(CODE [[
  set(s10_previous_install_always "$ENV{CMAKE_INSTALL_ALWAYS}")
  set(ENV{CMAKE_INSTALL_ALWAYS} 1)
]])
if(s10_stage_exe)
  install(PROGRAMS "${s10_stage_exe}" DESTINATION lib/${PROJECT_NAME})
else()
  install(TARGETS rl_deploy DESTINATION lib/${PROJECT_NAME})
endif()

install(CODE [[
  set(ENV{CMAKE_INSTALL_ALWAYS} "${s10_previous_install_always}")
]])

ament_package()
