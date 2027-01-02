# For the bundled native ARM build, overlap the independent C++ objects
# with ROS configuration. Both Make invocations share the outer jobserver.
# Keep custom toolchains, package settings and other layouts on the normal
# single-project path. The nested project configures ROS exactly once.
option(S10_PIPELINE "Configure ROS concurrently with the native SDK objects" ON)
if(s10_custom_config OR NOT S10_PIPELINE OR DEFINED S10_OUTER_DIR OR NOT S10_OVERLAP OR NOT DRDDS_FAST_BUILD
   OR CMAKE_VERSION VERSION_LESS 3.28 OR NOT CMAKE_GENERATOR STREQUAL "Unix Makefiles"
   OR NOT BUILD_PLATFORM STREQUAL "arm" OR NOT CMAKE_SYSTEM_PROCESSOR STREQUAL "aarch64"
   OR CMAKE_BUILD_TYPE OR CMAKE_CROSSCOMPILING OR CMAKE_TOOLCHAIN_FILE OR NOT "$ENV{ROS_DISTRO}" STREQUAL "jazzy"
   OR NOT EXISTS "${CMAKE_BINARY_DIR}/colcon_command_prefix_build.sh")
  return()
endif()
get_filename_component(s10_root "${CMAKE_CURRENT_SOURCE_DIR}/../S10_sdk_deploy" ABSOLUTE)
if(NOT EXISTS "${s10_root}/cmake/early/CMakeLists.txt" OR
   NOT EXISTS "${s10_root}/third_party/onnxruntime/arm/lib/libonnxruntime.so")
  return()
endif()
set(s10_pipeline_active TRUE)
set(ros_build_dir "${CMAKE_BINARY_DIR}/ros")
set_property(DIRECTORY APPEND PROPERTY ADDITIONAL_CLEAN_FILES "${ros_build_dir}")
add_subdirectory("${s10_root}/cmake/early" s10_stage)
include("${CMAKE_CURRENT_LIST_DIR}/Manifests.cmake")
add_custom_command(OUTPUT "${ros_build_dir}/Makefile"
  COMMAND "${CMAKE_COMMAND}" -S "${CMAKE_CURRENT_SOURCE_DIR}" -B "${ros_build_dir}" -G "${CMAKE_GENERATOR}"
    "-DCMAKE_INSTALL_PREFIX=${CMAKE_INSTALL_PREFIX}" "-DBUILD_PLATFORM=${BUILD_PLATFORM}"
    "-DS10_OUTER_DIR=${CMAKE_BINARY_DIR}"
  DEPENDS "${CMAKE_CURRENT_LIST_FILE}" "${CMAKE_BINARY_DIR}/s10-native.cmake"
  VERBATIM)
add_custom_target(ros_build ALL
  COMMAND "${CMAKE_MAKE_PROGRAM}" -C "${ros_build_dir}"
  DEPENDS "${ros_build_dir}/Makefile" JOB_SERVER_AWARE TRUE VERBATIM)
# An SDK-only rebuild also needs to recheck the independent objects.
add_custom_target(rl_deploy
  COMMAND "${CMAKE_MAKE_PROGRAM}" -C "${ros_build_dir}" rl_deploy
  DEPENDS "${ros_build_dir}/Makefile" s10_controller s10_gamepad interface
  JOB_SERVER_AWARE TRUE VERBATIM)
install(SCRIPT "${ros_build_dir}/cmake_install.cmake")
