cmake_minimum_required(VERSION 3.16)
project(s10_sdk_workspace LANGUAGES C CXX)

# Discover the complete Python toolchain once. Older CMake FindPython3 can
# repeatedly discard Interpreter-only metadata when Development is found later.
find_package(Python3 REQUIRED COMPONENTS Interpreter Development NumPy)

# A single Make/Ninja graph permits independent SDK sources to compile while drdds
# generates interfaces. Both ROS packages still install their complete outputs.
set_property(GLOBAL PROPERTY JOB_POOLS s10_background=6)
set(CMAKE_JOB_POOL_COMPILE s10_background)
set(S10_DRDDS_IN_TREE TRUE)
add_subdirectory(src/S10_sdk_deploy s10_sdk_deploy)
add_subdirectory(src/drdds drdds)
