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
# Install-only project. Keep ament packaging and its test targets.
find_package(ament_cmake_core REQUIRED)
find_package(ament_cmake_test REQUIRED)
add_custom_target(rl_deploy ALL
  COMMAND "${CMAKE_COMMAND}" "-Dprovider=${_provider}" "-Dplatform=${BUILD_PLATFORM}" "-Dsdk=${_source}"
    "-Ddestination=${CMAKE_CURRENT_BINARY_DIR}/rl_deploy"
    -P "${CMAKE_CURRENT_LIST_DIR}/Sync.cmake"
  VERBATIM)
include("${CMAKE_CURRENT_LIST_DIR}/InstallController.cmake")
# When drdds just built the controller, its SDK subdirectory has also
# run ament_package_xml. Always fall back to ament for conditional XML.
set(_sdk_config "${_provider}/ros/s10")
set(_manifest "${_provider}/s10/manifest.id")
if(EXISTS "${_manifest}")
  include("${CMAKE_CURRENT_LIST_DIR}/Manifest.cmake")
  s10_manifest_id("${_sdk_config}" _current)
  file(READ "${_manifest}" _recorded)
  file(READ "${_source}/package.xml" _xml)
  if(_current AND _current STREQUAL _recorded AND NOT _xml MATCHES "condition")
    stamp("${_source}/package.xml")
    stamp("${ament_cmake_core_DIR}/core/package_xml_2_cmake.py")
    configure_file("${_sdk_config}/ament_cmake_core/package.cmake"
      "${CMAKE_CURRENT_BINARY_DIR}/ament_cmake_core/package.cmake" COPYONLY)
    include("${CMAKE_CURRENT_BINARY_DIR}/ament_cmake_core/package.cmake")
    if(NOT _AMENT_PACKAGE_NAME STREQUAL PROJECT_NAME)
      message(FATAL_ERROR "The parsed S10 package name differs from the CMake project")
    endif()
  endif()
endif()
ament_package()
set(_s10_ready TRUE)
