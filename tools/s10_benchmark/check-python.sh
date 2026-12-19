#!/bin/bash
# Configure a throwaway CMake project with the same interpreter as ament.
set -eo pipefail
module=$(realpath src/drdds/cmake/rosidl)
work=$(mktemp -d)
cat > "$work/CMakeLists.txt" <<'CMAKE'
cmake_minimum_required(VERSION 3.22)
project(s10_find_python NONE)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(expected "${Python3_EXECUTABLE}")
list(APPEND CMAKE_MODULE_PATH "${MODULE_DIR}")
find_package(Python3 REQUIRED COMPONENTS Interpreter)
if(NOT Python3_EXECUTABLE STREQUAL expected)
  message(FATAL_ERROR "Interpreter changed on repeated lookup")
endif()
find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)
if(NOT TARGET Python3::Module)
  message(FATAL_ERROR "Development request did not use the built-in finder")
endif()
find_package(Python3 3.99 EXACT QUIET COMPONENTS Interpreter)
if(Python3_FOUND)
  message(FATAL_ERROR "Impossible version incorrectly satisfied")
endif()
CMAKE
cmake -S "$work" -B "$work/build" --log-level=DEBUG -DMODULE_DIR="$module" > "$work/configure.log"
test "$(grep -c 'Reusing the ROS Python interpreter' "$work/configure.log")" = 1
echo "PASS one interpreter reuse, development target discovered, incompatible version rejected"
