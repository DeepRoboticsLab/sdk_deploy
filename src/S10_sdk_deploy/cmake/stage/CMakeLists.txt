# Compile into the current clean build tree. Do not export or install these
# intermediate files with the drdds package.
find_package(rclcpp QUIET)
if(NOT rclcpp_FOUND)
  return()
endif()
set_property(DIRECTORY PROPERTY COMPILE_OPTIONS "")
get_filename_component(s10_root "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
include(../Settings.cmake)
include(../Components.cmake)
target_include_directories(s10_channels SYSTEM PRIVATE "${CMAKE_BINARY_DIR}/rosidl_generator_cpp")
if(NOT DEFINED S10_OUTER_DIR)
  add_dependencies(s10_channels drdds__cpp)
endif()
include(../Executable.cmake)

# The SDK package manifest is independent of any ROSIDL output. Prepare it
# using the same ament script and interpreter in this build's Make job pool.
set(s10_manifest_script "${ament_cmake_core_DIR}/core/package_xml_2_cmake.py")
if(s10_early_manifest)
  set(manifest "${s10_early_manifest}")
elseif(TARGET Python3::Interpreter AND EXISTS "${s10_manifest_script}")
  set(manifest "${CMAKE_CURRENT_BINARY_DIR}/sdk-package.cmake")
  add_custom_command(OUTPUT "${manifest}"
    COMMAND Python3::Interpreter "${s10_manifest_script}" "${s10_root}/package.xml" "${manifest}"
    DEPENDS "${s10_manifest_script}" "${s10_root}/package.xml" VERBATIM)
  add_custom_target(s10_manifest ALL DEPENDS "${manifest}")
endif()
# A build-tree-only handoff. The SDK package drives the final target and
# installs it. The normal target graph still handles source/header changes.
file(GENERATE OUTPUT "${s10_stage_build}/s10-objects.cmake" CONTENT
"set(s10_stage_source [[${s10_root}]])
set(s10_stage_python [[${Python3_EXECUTABLE}]])
set(s10_stage_xml_script [[${s10_manifest_script}]])
set(s10_stage_manifest [[${manifest}]])
set(s10_stage_dir [[${s10_stage_build}]])
set(s10_stage_prefix [[${CMAKE_INSTALL_PREFIX}]])
set(s10_stage_platform [[${BUILD_PLATFORM}]])
set(s10_stage_compact [[${S10_COMPACT_ROS}]])
set(s10_stage_flags [[${CMAKE_CXX_FLAGS}]])
set(s10_stage_release [[${CMAKE_CXX_FLAGS_RELEASE}]])
set(s10_stage_exe [[$<TARGET_FILE:rl_deploy>]])
")
