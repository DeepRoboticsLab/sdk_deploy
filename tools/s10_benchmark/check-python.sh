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
# None of these calls should add to the reuse count. Keep each set of
# search hints local so a failed search cannot mask the next case.
function(check_hint key value)
  set(${key} "${value}")
  find_package(Python3 QUIET COMPONENTS Interpreter)
endfunction()
check_hint(Python3_FIND_ABI "OFF;ANY;ANY")
check_hint(Python3_FIND_IMPLEMENTATIONS CPython)
check_hint(Python3_ROOT_DIR /usr)
check_hint(Python3_FIND_VIRTUALENV STANDARD)
set_property(TARGET Python3::Interpreter PROPERTY IMPORTED_LOCATION "${expected}.missing")
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set_property(TARGET Python3::Interpreter PROPERTY IMPORTED_LOCATION "${expected}")
set(override "${CMAKE_BINARY_DIR}/override")
file(MAKE_DIRECTORY "${override}")
file(WRITE "${override}/FindPython3.cmake" "set(override_called TRUE)\n")
list(PREPEND CMAKE_MODULE_PATH "${override}")
find_package(Python3 REQUIRED COMPONENTS Interpreter)
if(NOT override_called)
  message(FATAL_ERROR "An earlier find module was ignored")
endif()
list(REMOVE_ITEM CMAKE_MODULE_PATH "${override}")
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
echo "PASS one interpreter reuse, search hints and path mismatch bypassed reuse, prior module honored, development target discovered, incompatible version rejected"
