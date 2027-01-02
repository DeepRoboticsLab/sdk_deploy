file(GLOB_RECURSE state_sources "${s10_root}/state_machine/*.c*")
add_library(s10_controller OBJECT "${s10_root}/main.cpp" ${state_sources})
add_library(s10_gamepad OBJECT "${s10_root}/components/gamepad.cpp")
# The gamepad parser only accepts memory buffers. Avoid instantiating
# unused stream and filesystem adapters in this translation unit.
target_compile_definitions(s10_gamepad PRIVATE JSON_NO_IO JSON_HAS_FILESYSTEM=0 JSON_HAS_EXPERIMENTAL_FILESYSTEM=0)
if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.18 AND (S10_COMPACT_ROS OR s10_pipeline_active))
  set_target_properties(s10_controller PROPERTIES UNITY_BUILD ON UNITY_BUILD_MODE GROUP)
  set_source_files_properties("${s10_root}/main.cpp" ${state_sources} PROPERTIES UNITY_GROUP controller)
endif()
add_subdirectory("${s10_root}/interface" interface)
if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.18)
  set_target_properties(interface PROPERTIES UNITY_BUILD ON)
endif()
