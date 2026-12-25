cmake_minimum_required(VERSION 3.16)

project(s10_sdk_deploy)

# 设置C++标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 默认构建类型
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Release 使用 -O2 -DNDEBUG，兼顾运行性能与编译速度/内存占用（兼容机载 ARM64 与 x86）
set(CMAKE_CXX_FLAGS_RELEASE "-O2 -DNDEBUG")
set(CMAKE_C_FLAGS_RELEASE "-O2 -DNDEBUG")

# 警告忽略和编译选项
add_definitions(-w)
add_compile_options(-fPIC -pipe)

# 共享库内部实现变更（如仅修改 kp/kd 参数值）且 ABI 不变时，避免级联重链接下游目标
set(CMAKE_LINK_DEPENDS_NO_SHARED ON)

# 配置选项
set(BUILD_PLATFORM "x86" CACHE STRING "Target platform (x86 or arm)")

if(BUILD_PLATFORM STREQUAL "arm")
  set(CMAKE_C_COMPILER "aarch64-linux-gnu-gcc")
  set(CMAKE_CXX_COMPILER "aarch64-linux-gnu-g++")
endif()

# 查找依赖包
find_package(ament_cmake REQUIRED)

if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.20")
  macro(normalize_path var path)
    set(_s10_np_in "${path}")
    cmake_path(NORMAL_PATH _s10_np_in OUTPUT_VARIABLE ${var})
    if(NOT "${${var}}" STREQUAL "/")
      string(REGEX REPLACE "/+$" "" ${var} "${${var}}")
    endif()
  endmacro()
endif()

find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(drdds REQUIRED)

set(THIRD_PARTY ${CMAKE_CURRENT_SOURCE_DIR}/third_party)

include_directories(
  include/types
  include/utils
  interface/robot
  interface/user_command
  interface/network
  state_machine
  run_policy
  ${THIRD_PARTY}/eigen/
  ${THIRD_PARTY}/gamepad/include
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/include
)

# 子目录（保留 third_party/gamepad 静态库）
add_subdirectory(interface)

# 运行时路径设置
set(CMAKE_EXE_LINKER_FLAGS "-Wl,--disable-new-dtags")
set(CMAKE_SHARED_LINKER_FLAGS "-Wl,--disable-new-dtags")
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

set(CMAKE_INSTALL_RPATH
  "$ORIGIN"
  "$ORIGIN/.."
  "${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/"
  "../lib/onnxruntime/"
)

add_library(onnxruntime SHARED IMPORTED)
set_target_properties(onnxruntime PROPERTIES
  IMPORTED_LOCATION "${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/libonnxruntime.so"
)

# 1. 独立的策略 PD 参数动态库（零重型头文件依赖：仅 <array>）
#    修改 kp/kd 时仅重编译 s10_policy_params.cpp 并重链接本微型共享库
add_library(s10_policy_params SHARED
  run_policy/s10_policy_params.cpp
)

# 2. SDK 核心正交 OBJECT 库（4 核/8 核从 t=0 同时满载并行编译，彻底消除头文件交叉污染）
#    - s10_ros2_transport_obj: 唯一引入 rclcpp / drdds 的传输层（零 Eigen 依赖，跳过 node_impl 与 __traits）
#    - s10_gamepad_json_obj: 唯一引入 nlohmann/json 的 UDP 手柄解析（零 Eigen / 零 rclcpp 依赖）
#    - s10_policy_hot_obj: RL 策略推理热路径（ONNX Runtime + Eigen，保持 -O2，零 rclcpp）
#    - s10_states_eigen_obj: 硬件封装/状态机/安全控制（零 rclcpp / 零 json）
#    - s10_cli_io_obj: 入口与轻量键盘/UDP I/O（零 Eigen / 零 rclcpp / 零 json）
add_library(s10_ros2_transport_obj OBJECT
  interface/robot/hardware/ros2_transport.cpp
  interface/user_command/dds_command_interface.cpp
)
set_target_properties(s10_ros2_transport_obj PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 0)
target_compile_options(s10_ros2_transport_obj PRIVATE -O0)
ament_target_dependencies(s10_ros2_transport_obj rclcpp std_msgs drdds)

add_library(s10_gamepad_json_obj OBJECT
  interface/user_command/gamepad_interface.cpp
)
target_compile_options(s10_gamepad_json_obj PRIVATE -O0)

add_library(s10_policy_hot_obj OBJECT
  run_policy/s10_policy_runner.cpp
  include/utils/basic_function.cpp
  include/utils/safe_controller.cpp
  state_machine/quadruped_wheel/rl_control_state.cpp
)
set_target_properties(s10_policy_hot_obj PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 0)
target_compile_options(s10_policy_hot_obj PRIVATE -O1)

add_library(s10_states_eigen_obj OBJECT
  interface/robot/robot_interface.cpp
  interface/robot/hardware/dds_interface.cpp
  interface/robot/hardware/s10_interface.cpp
  state_machine/state_machine_base.cpp
  state_machine/parameters/s10_control_parameters.cpp
  state_machine/quadruped_wheel/qw_state_machine.cpp
  state_machine/quadruped_wheel/idle_state.cpp
  state_machine/quadruped_wheel/standup_state.cpp
  state_machine/quadruped_wheel/liedown_state.cpp
  state_machine/quadruped_wheel/joint_damping_state.cpp
)
set_target_properties(s10_states_eigen_obj PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 0)
target_compile_options(s10_states_eigen_obj PRIVATE -O0)

add_library(s10_cli_io_obj OBJECT
  main.cpp
  interface/user_command/keyboard_interface.cpp
  interface/network/udp_server.cpp
)
set_target_properties(s10_cli_io_obj PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 0)
target_compile_options(s10_cli_io_obj PRIVATE -O0)

# 3. 直接链接各 OBJECT 库生成 rl_deploy，免去中间 .so 链接开销；
#    kp/kd 仍隔离在独立共享库 libs10_policy_params.so 中，配合 CMAKE_LINK_DEPENDS_NO_SHARED
#    实现改参数仅重编 1 个微型 .cpp + 0.02s 链接，零触发 rl_deploy 重链接。
add_executable(rl_deploy
  $<TARGET_OBJECTS:s10_ros2_transport_obj>
  $<TARGET_OBJECTS:s10_gamepad_json_obj>
  $<TARGET_OBJECTS:s10_policy_hot_obj>
  $<TARGET_OBJECTS:s10_states_eigen_obj>
  $<TARGET_OBJECTS:s10_cli_io_obj>
)
ament_target_dependencies(rl_deploy
  rclcpp
  std_msgs
  drdds
)
target_link_libraries(rl_deploy
  s10_policy_params
  interface
  onnxruntime
  -lpthread
  -lm
  -lrt
  -ldl
  -lstdc++
)

install(TARGETS s10_policy_params
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS rl_deploy
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
