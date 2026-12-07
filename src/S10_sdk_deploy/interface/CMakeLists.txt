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
  implementations/dds_factory.cpp
  user_command/gamepad_json_parse.cpp)
target_link_libraries(interface_ros PUBLIC s10_robot_usage)

list(REMOVE_ITEM USER_COMMAND_SRC "${CMAKE_CURRENT_SOURCE_DIR}/user_command/gamepad_json_parse.cpp")
add_library(interface_core OBJECT implementations/ros_transport.cpp
  implementations/gamepad_factory.cpp)
add_library(interface_short OBJECT ${USER_COMMAND_SRC}
  implementations/keyboard_factory.cpp implementations/motion_state_access.cpp)
target_link_libraries(interface_short PUBLIC s10_ros_usage)
target_link_libraries(interface_core PUBLIC s10_ros_usage)
if(S10_UNITY_BUILD AND CMAKE_VERSION VERSION_GREATER_EQUAL "3.16")
  # Share standard-library headers between the small ROS adapters and JSON
  # reader. Keep the Eigen-heavy robot adapter independent.
  set_target_properties(interface_ros PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 64)
  set_source_files_properties(implementations/robot_factory.cpp PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON)
  set_target_properties(interface_core interface_short PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 64)
  set_source_files_properties(implementations/ros_transport.cpp
    PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON)
endif()

# Only the robot and DDS command adapters consume generated message headers.
# UDP, keyboard and the type-erased ROS transport can compile independently.
# Keep both object groups as peers. Make otherwise waits for all core objects
# before compiling the sources owned by the archive target (Ninja is weaker).
# Preserve the legacy hand-controller library as a separate object group. Its
# unused explicit template instances need not share the live UDP adapter unit.
add_library(interface_gamepad OBJECT ${GAMEPAD_SDK_SRC})
if(S10_UNITY_BUILD AND CMAKE_VERSION VERSION_GREATER_EQUAL "3.16")
  set_target_properties(interface_gamepad PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 64)
endif()
add_dependencies(interface_short interface_gamepad)
add_library(interface STATIC $<TARGET_OBJECTS:interface_core> $<TARGET_OBJECTS:interface_short> $<TARGET_OBJECTS:interface_ros>
  $<TARGET_OBJECTS:interface_gamepad>)
target_link_libraries(interface PUBLIC s10_robot_usage)
target_link_libraries(interface PUBLIC -lpthread -lm -lrt -ldl -lstdc++)
