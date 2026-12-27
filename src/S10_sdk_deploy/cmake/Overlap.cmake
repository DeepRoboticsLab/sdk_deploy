# In workspace mode the executable has already been built as an ordinary
# consumer of drdds' generated headers and type-support libraries. The S10
# package owns installation and the ament index, including ros2 run.
get_filename_component(_provider "${CMAKE_BINARY_DIR}/../drdds" ABSOLUTE)
set(_controller "${_provider}/s10/rl_deploy")
if(NOT EXISTS "${_controller}" OR NOT EXISTS "${_provider}/s10/controller.id")
  return()
endif()
get_filename_component(_source "${CMAKE_CURRENT_SOURCE_DIR}" REALPATH)
file(READ "${_provider}/s10/controller.id" _built)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(NOT _built STREQUAL "${_source}|${BUILD_PLATFORM}|${CMAKE_GENERATOR}|${CMAKE_BUILD_TYPE}")
  return()
endif()

project(s10_sdk_deploy LANGUAGES NONE)
# Reuse the interpreter selected by ament in the producer. This small
# install project needs the same Python target and no development headers.
if(EXISTS "${_provider}/s10/python.path" AND NOT TARGET Python3::Interpreter)
  file(READ "${_provider}/s10/python.path" _python)
  if(EXISTS "${_python}" AND (NOT Python3_EXECUTABLE OR Python3_EXECUTABLE STREQUAL _python))
    set(Python3_EXECUTABLE "${_python}")
    add_executable(Python3::Interpreter IMPORTED)
    set_property(TARGET Python3::Interpreter PROPERTY IMPORTED_LOCATION "${_python}")
  endif()
endif()
find_package(ament_cmake REQUIRED)
add_custom_target(rl_deploy ALL
  COMMAND "${CMAKE_COMMAND}" "-Dprovider=${_provider}" "-Dplatform=${BUILD_PLATFORM}" "-Dsdk=${_source}"
    "-Ddestination=${CMAKE_CURRENT_BINARY_DIR}/rl_deploy"
    -P "${CMAKE_CURRENT_LIST_DIR}/Sync.cmake"
  VERBATIM)
include("${CMAKE_CURRENT_LIST_DIR}/InstallController.cmake")
ament_package()
set(_s10_ready TRUE)
