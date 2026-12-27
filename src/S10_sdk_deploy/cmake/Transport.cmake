set(qw state_machine/quadruped_wheel)
add_library(s10_transport OBJECT
  interface/ros/joints_data.cpp
  interface/ros/imu_data.cpp
  interface/ros/battery_data.cpp
  ${qw}/hardware.cpp
  interface/ros/command.cpp
  interface/ros/transport.cpp
  interface/ros/bindings.cpp
  ${qw}/dds_input.cpp)
target_compile_definitions(s10_transport PRIVATE S10_SEPARATE_ROS)
if(rclcpp_VERSION VERSION_GREATER_EQUAL 28)
  target_compile_definitions(s10_transport PRIVATE S10_JAZZY)
endif()
ament_target_dependencies(s10_transport rclcpp std_msgs)
