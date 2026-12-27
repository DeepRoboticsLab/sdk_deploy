set(qw state_machine/quadruped_wheel)
add_library(s10_transport OBJECT
  interface/ros/joints_data.cpp
  interface/ros/imu_data.cpp
  interface/ros/battery_data.cpp
  interface/ros/command.cpp
  interface/ros/transport.cpp
  ${qw}/hardware.cpp
  interface/ros/bindings.cpp
  ${qw}/dds_input.cpp)
target_compile_definitions(s10_transport PRIVATE S10_SEPARATE_ROS)
if(rclcpp_VERSION VERSION_GREATER_EQUAL 28)
  target_compile_definitions(s10_transport PRIVATE S10_JAZZY)
endif()
ament_target_dependencies(s10_transport rclcpp std_msgs)

if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.18 AND
   (NOT DEFINED CMAKE_UNITY_BUILD OR CMAKE_UNITY_BUILD))
  set_target_properties(s10_transport PROPERTIES UNITY_BUILD ON UNITY_BUILD_MODE GROUP)
  set_source_files_properties(interface/ros/command.cpp interface/ros/transport.cpp
    PROPERTIES UNITY_GROUP publisher)
  set_source_files_properties(interface/ros/bindings.cpp ${qw}/dds_input.cpp ${qw}/hardware.cpp
    PROPERTIES UNITY_GROUP user_input)
  foreach(topic IN ITEMS joints_data imu_data battery_data)
    set_source_files_properties("interface/ros/${topic}.cpp" PROPERTIES UNITY_GROUP "sensor_${topic}")
  endforeach()
endif()
