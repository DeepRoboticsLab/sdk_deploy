# Divide the controller at the first real dependency on generated interfaces.
# The policy, state machine, gamepad and JSON can compile during ROSIDL.
add_subdirectory(interface)

set(qw state_machine/quadruped_wheel)
add_library(s10_control OBJECT
  main.cpp
  ${qw}/run.cpp
  state_machine/parameters/s10_control_parameters.cpp
  ${qw}/policy.cpp
  run_policy/model_setup.cpp
  ${qw}/gamepad.cpp
  ${qw}/keyboard.cpp
  interface/network/gamepad_decode.cpp
  interface/network/gamepad_reply.cpp)

target_compile_definitions(s10_control PRIVATE S10_SEPARATE_ROS)

if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.18 AND
   (NOT DEFINED CMAKE_UNITY_BUILD OR CMAKE_UNITY_BUILD))
  set_target_properties(s10_control PROPERTIES UNITY_BUILD ON UNITY_BUILD_MODE GROUP)

  set_source_files_properties(interface/network/gamepad_decode.cpp interface/network/gamepad_reply.cpp
    PROPERTIES UNITY_GROUP json)
  set_source_files_properties(${qw}/gamepad.cpp ${qw}/keyboard.cpp run_policy/model_setup.cpp
    PROPERTIES UNITY_GROUP input)
  set_source_files_properties(main.cpp ${qw}/run.cpp state_machine/parameters/s10_control_parameters.cpp
    PROPERTIES UNITY_GROUP state_machine)
endif()
