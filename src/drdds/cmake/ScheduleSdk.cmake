set(s10_stage_build "${CMAKE_BINARY_DIR}")
if(DEFINED S10_OUTER_DIR)
  set(s10_stage_build "${S10_OUTER_DIR}")
endif()
set(s10_source "${CMAKE_CURRENT_SOURCE_DIR}/../S10_sdk_deploy")
if(S10_OVERLAP AND DEFINED BUILD_PLATFORM AND
   CMAKE_VERSION VERSION_GREATER_EQUAL 3.18 AND CMAKE_GENERATOR STREQUAL "Unix Makefiles" AND
   NOT CMAKE_CROSSCOMPILING AND (NOT CMAKE_BUILD_TYPE OR CMAKE_BUILD_TYPE STREQUAL "Release") AND
   EXISTS "${s10_source}/cmake/stage/CMakeLists.txt" AND
   EXISTS "${s10_source}/third_party/onnxruntime/${BUILD_PLATFORM}/lib/libonnxruntime.so" AND
   EXISTS "${s10_stage_build}/colcon_command_prefix_build.sh" AND "$ENV{ROS_DISTRO}" STREQUAL "jazzy")
  add_subdirectory("${s10_source}/cmake/stage" s10_stage)
  if(TARGET s10_channels AND DEFINED S10_OUTER_DIR)
    add_custom_target(s10_stage ALL DEPENDS s10_transport s10_channels)
  elseif(TARGET s10_controller)
    add_custom_target(s10_stage ALL DEPENDS s10_controller s10_gamepad s10_transport s10_channels interface)
  endif()
endif()
if(NOT TARGET s10_channels)
  file(REMOVE "${s10_stage_build}/s10-objects.cmake")
endif()
