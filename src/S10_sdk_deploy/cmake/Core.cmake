# Divide the controller at the first real dependency on generated interfaces.
# The policy, state machine, gamepad and JSON can compile during ROSIDL.
add_subdirectory(interface)

set(qw state_machine/quadruped_wheel)
set(_s10_group_type OBJECT)
if(S10_BUILD_CORE)
  # This build owns the archive. In standalone mode the parent links
  # the objects directly into rl_deploy instead.
  set(_s10_group_type STATIC)
endif()
add_library(s10_control ${_s10_group_type}
  main.cpp
  ${qw}/run.cpp
  state_machine/parameters/s10_control_parameters.cpp
  ${qw}/policy.cpp
  run_policy/model_setup.cpp
  ${qw}/gamepad.cpp
  ${qw}/keyboard.cpp
  interface/network/gamepad_decode.cpp)

target_compile_definitions(s10_control PRIVATE S10_SEPARATE_ROS)
# Older CMake Makefile scanners follow even inactive preprocessor branches.
# Give the SDK a separate declaration-only include and leave the public
# header-only path free to include the editable values.
target_include_directories(s10_control BEFORE PRIVATE "${CMAKE_CURRENT_LIST_DIR}/controller")

if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.18 AND
   (NOT DEFINED CMAKE_UNITY_BUILD OR CMAKE_UNITY_BUILD))
  set_target_properties(s10_control PROPERTIES UNITY_BUILD ON UNITY_BUILD_MODE GROUP)

  set_source_files_properties(${qw}/gamepad.cpp ${qw}/keyboard.cpp interface/network/gamepad_decode.cpp
    PROPERTIES UNITY_GROUP input)
  set_source_files_properties(main.cpp ${qw}/run.cpp ${qw}/policy.cpp
    state_machine/parameters/s10_control_parameters.cpp run_policy/model_setup.cpp
    PROPERTIES UNITY_GROUP state_machine)
endif()
