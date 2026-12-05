cmake_minimum_required(VERSION 3.10)

# project(interface)

set(CMAKE_BUILD_TYPE Release)
add_definitions(-w) # warning ignore
add_compile_options(-fPIC)
set(CMAKE_CXX_STANDARD 17)

include_directories(
    ./robot
    ./user_command
)
# file(GLOB_RECURSE SIMULATOIN_SRC "robot/simulation/*.hpp")
file(GLOB_RECURSE USER_COMMAND_SRC "user_command/*.cpp")

set(GAMEPAD_SDK_PATH "${THIRD_PARTY}/gamepad")
include_directories(${GAMEPAD_SDK_PATH}/include)
file(GLOB_RECURSE GAMEPAD_SDK_SRC "${GAMEPAD_SDK_PATH}/src/*.cpp")

add_library(interface_ros OBJECT
  implementations/robot_factory.cpp
  implementations/robot_topics.cpp
  implementations/dds_factory.cpp)
ament_target_dependencies(interface_ros PUBLIC rclcpp std_msgs ${S10_DRDDS_DEPENDENCY})
if(S10_DRDDS_IN_TREE)
  target_link_libraries(interface_ros PUBLIC drdds__rosidl_generator_cpp)
endif()

add_library(interface_core OBJECT ${USER_COMMAND_SRC}
  implementations/keyboard_factory.cpp
  implementations/gamepad_factory.cpp
  implementations/motion_state_access.cpp
  implementations/ros_transport.cpp
)
ament_target_dependencies(interface_core PUBLIC rclcpp std_msgs)
if(S10_UNITY_BUILD AND CMAKE_VERSION VERSION_GREATER_EQUAL "3.16")
  set_target_properties(interface_core PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 64)
  set_source_files_properties(user_command/gamepad_json_parse.cpp implementations/ros_transport.cpp
    PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON)
endif()

# Only the robot and DDS command adapters consume generated message headers.
# JSON, UDP, keyboard and the type-erased ROS transport can compile immediately.
# Keep both object groups as peers. Make otherwise waits for all core objects
# before compiling the sources owned by the archive target (Ninja is weaker).
# Preserve the legacy hand-controller library as a separate object group. Its
# unused explicit template instances need not share the live UDP adapter unit.
add_library(interface_gamepad OBJECT ${GAMEPAD_SDK_SRC})
if(S10_UNITY_BUILD AND CMAKE_VERSION VERSION_GREATER_EQUAL "3.16")
  set_target_properties(interface_gamepad PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 64)
endif()
add_library(interface STATIC $<TARGET_OBJECTS:interface_core> $<TARGET_OBJECTS:interface_ros>
  $<TARGET_OBJECTS:interface_gamepad>)
ament_target_dependencies(interface PUBLIC rclcpp std_msgs ${S10_DRDDS_DEPENDENCY})
if(S10_DRDDS_IN_TREE)
  target_link_libraries(interface PUBLIC drdds__rosidl_typesupport_cpp)
endif()
target_link_libraries(interface PUBLIC -lpthread -lm -lrt -ldl -lstdc++)
