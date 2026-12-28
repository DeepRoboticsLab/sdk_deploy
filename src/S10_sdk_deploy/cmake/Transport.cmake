set(qw state_machine/quadruped_wheel)
if(S10_BUILD_TRANSPORT AND S10_WORKSPACE_ARCHIVE)
  add_subdirectory(interface)
  include("${CMAKE_CURRENT_LIST_DIR}/Unified.cmake")
else()
  set(_s10_wire_type OBJECT)
  if(S10_BUILD_TRANSPORT)
    set(_s10_wire_type STATIC)
  endif()
  add_library(s10_transport ${_s10_wire_type}
    interface/ros/joints_data.cpp
    interface/ros/imu_data.cpp
    interface/ros/battery_data.cpp
    interface/ros/command.cpp
    interface/ros/transport.cpp
    interface/ros/subscription_registration.cpp
    ${qw}/hardware.cpp
    interface/ros/bindings.cpp
    ${qw}/dds_input.cpp)
endif()
target_compile_definitions(s10_transport PRIVATE S10_SEPARATE_ROS)
if(rclcpp_VERSION VERSION_GREATER_EQUAL 28)
  target_compile_definitions(s10_transport PRIVATE S10_JAZZY)
endif()
if(S10_BUILD_TRANSPORT AND TARGET rclcpp::rclcpp AND std_msgs_TARGETS)
  target_link_libraries(s10_transport PRIVATE rclcpp::rclcpp ${std_msgs_TARGETS})
else()
  if(NOT COMMAND ament_target_dependencies)
    find_package(ament_cmake_target_dependencies REQUIRED)
  endif()
  ament_target_dependencies(s10_transport rclcpp std_msgs)
endif()

if(NOT S10_WORKSPACE_ARCHIVE AND CMAKE_VERSION VERSION_GREATER_EQUAL 3.18 AND
   (NOT DEFINED CMAKE_UNITY_BUILD OR CMAKE_UNITY_BUILD))
  set_target_properties(s10_transport PROPERTIES UNITY_BUILD ON UNITY_BUILD_MODE GROUP)
  set_source_files_properties(interface/ros/command.cpp interface/ros/transport.cpp
    interface/ros/subscription_registration.cpp
    PROPERTIES UNITY_GROUP publisher)
  set_source_files_properties(interface/ros/bindings.cpp ${qw}/dds_input.cpp ${qw}/hardware.cpp
    PROPERTIES UNITY_GROUP user_input)
  foreach(topic IN ITEMS joints_data imu_data battery_data)
    set_source_files_properties("interface/ros/${topic}.cpp" PROPERTIES UNITY_GROUP "sensor_${topic}")
  endforeach()
endif()
