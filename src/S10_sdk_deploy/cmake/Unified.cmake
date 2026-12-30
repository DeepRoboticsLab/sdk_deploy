# The program, input handlers and ROS transport compile in parallel.
# Keep the gamepad library and the editable policy gains in their own targets.
set(_controller
  main.cpp
  ${qw}/run.cpp
  state_machine/parameters/s10_control_parameters.cpp
  ${qw}/policy.cpp
  ${qw}/hardware.cpp)
set(_controls
  ${qw}/gamepad.cpp
  ${qw}/keyboard.cpp
  interface/network/gamepad_decode.cpp
  interface/ros/bindings.cpp
  ${qw}/dds_input.cpp
  run_policy/model_setup.cpp)
set(_transport
  interface/ros/joints_data.cpp
  interface/ros/imu_data.cpp
  interface/ros/battery_data.cpp
  interface/ros/command.cpp
  interface/ros/transport.cpp
  interface/ros/subscription_registration.cpp)
add_library(s10_transport STATIC ${_controller} ${_controls} ${_transport})
if((rclcpp_VERSION VERSION_GREATER_EQUAL 28 AND rclcpp_VERSION VERSION_LESS 29) OR
   (rclcpp_VERSION VERSION_GREATER_EQUAL 16 AND rclcpp_VERSION VERSION_LESS 17))
  target_compile_definitions(s10_transport PRIVATE S10_CONTROLLER_INPUTS)
endif()
if(NOT DEFINED CMAKE_UNITY_BUILD OR CMAKE_UNITY_BUILD)
  set_target_properties(s10_transport PROPERTIES UNITY_BUILD ON UNITY_BUILD_MODE GROUP)
  set_source_files_properties(${_controller} PROPERTIES UNITY_GROUP controller)
  set_source_files_properties(${_controls} PROPERTIES UNITY_GROUP controls)
  set_source_files_properties(${_transport} PROPERTIES UNITY_GROUP transport)
endif()

set_source_files_properties(run_policy/gains.cpp PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON)
add_library(s10_gains STATIC run_policy/gains.cpp)
