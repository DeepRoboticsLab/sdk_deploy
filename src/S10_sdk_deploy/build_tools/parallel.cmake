# The entry point budgets jobs across two independent build directories.
# Only the second group needs generated drdds headers.
set(CMAKE_BUILD_TYPE Release)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-w -fPIC)
add_compile_definitions(S10_HUMBLE_TRANSPORT)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
set(THIRD_PARTY ${CMAKE_CURRENT_SOURCE_DIR}/third_party)
set(ort "${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}")
include_directories(include/types include/utils interface/robot interface/user_command
  interface/network state_machine run_policy ${THIRD_PARTY}/eigen
  ${THIRD_PARTY}/gamepad/include ${ort}/include)
set(qw state_machine/quadruped_wheel)
if(S10_FRONT)
  add_library(front OBJECT ${qw}/s10_gamepad.cpp main.cpp interface/robot/s10_transport.cpp
    interface/network/s10_json.cpp run_policy/s10_gains.cpp)
  ament_target_dependencies(front rclcpp std_msgs)
  file(GENERATE OUTPUT "${CMAKE_BINARY_DIR}/objects.cmake"
    CONTENT "set(objects \"$<TARGET_OBJECTS:front>\")\n")
  return()
endif()

set(front_dir "${CMAKE_BINARY_DIR}/../front")
execute_process(COMMAND bash "${CMAKE_CURRENT_SOURCE_DIR}/build_tools/wait-front.sh" configured
  RESULT_VARIABLE front_status)
if(NOT front_status EQUAL 0)
  message(FATAL_ERROR "Front-end configuration failed")
endif()
include("${front_dir}/objects.cmake")
set_source_files_properties(${objects} PROPERTIES GENERATED TRUE EXTERNAL_OBJECT TRUE)
add_library(transport OBJECT ${qw}/s10_robot.cpp ${qw}/s10_command.cpp
  state_machine/parameters/s10_control_parameters.cpp)
target_include_directories(transport SYSTEM PRIVATE ${CMAKE_BINARY_DIR}/rosidl_generator_cpp)
ament_target_dependencies(transport rclcpp std_msgs sensor_msgs geometry_msgs)
add_dependencies(transport drdds__cpp)
add_subdirectory(interface)
set_target_properties(transport interface PROPERTIES UNITY_BUILD ON)

# Wait before Make decides whether to link, including on incremental builds.
add_custom_target(wait_objects
  COMMAND bash "${CMAKE_CURRENT_SOURCE_DIR}/build_tools/wait-front.sh" VERBATIM)
add_dependencies(wait_objects transport)
add_executable(rl_deploy ${objects} $<TARGET_OBJECTS:transport>)
add_dependencies(rl_deploy wait_objects)
set_target_properties(rl_deploy PROPERTIES LINKER_LANGUAGE CXX
  BUILD_WITH_INSTALL_RPATH ON LINK_FLAGS "-Wl,--disable-new-dtags"
  INSTALL_RPATH "${ort}/lib/;../lib/onnxruntime/;/opt/ros/humble/lib;${CMAKE_INSTALL_PREFIX}/lib")
ament_target_dependencies(rl_deploy rclcpp std_msgs)
target_link_libraries(rl_deploy drdds__rosidl_typesupport_cpp interface
  "${ort}/lib/libonnxruntime.so" -lpthread -lm -lrt -ldl -lstdc++)
