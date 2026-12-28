# In workspace mode the executable has already been built as an ordinary
# consumer of drdds' generated headers and type-support libraries. The S10
# package owns installation and the ament index, including ros2 run.
get_filename_component(_provider "${CMAKE_BINARY_DIR}/../drdds" ABSOLUTE)
set(_controller "${_provider}/s10/rl_deploy")
if(EXISTS "${_provider}/pipeline.mode")
  # A package-only rebuild may still have artifacts from a prior workspace.
  configure_file("${_provider}/pipeline.mode" "${CMAKE_CURRENT_BINARY_DIR}/pipeline.mode" COPYONLY)
  file(READ "${_provider}/pipeline.mode" _enabled)
  if(NOT _enabled)
    return()
  endif()
endif()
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
# The workspace parses the SDK with ament's package_xml_2_cmake.py.
# Always let ament re-evaluate conditional XML at installation.
set(_sdk_xml "${_source}/package.xml")
set(_sdk_parser "${ament_cmake_core_DIR}/core/package_xml_2_cmake.py")
set(_sdk_parsed "${_provider}/ros/s10/ament_cmake_core/package.cmake")
set(_manifest "${_provider}/s10/manifest.id")
if(EXISTS "${_manifest}")
  include("${CMAKE_CURRENT_LIST_DIR}/Manifest.cmake")
  s10_manifest_id("${_sdk_xml}" "${_sdk_parser}" "${_sdk_parsed}" _current)
  file(READ "${_manifest}" _recorded)
  file(READ "${_sdk_xml}" _xml)
  if(_current AND _current STREQUAL _recorded AND NOT _xml MATCHES "condition")
    stamp("${_sdk_xml}")
    stamp("${_sdk_parser}")
    configure_file("${_sdk_parsed}"
      "${CMAKE_CURRENT_BINARY_DIR}/ament_cmake_core/package.cmake" COPYONLY)
    include("${CMAKE_CURRENT_BINARY_DIR}/ament_cmake_core/package.cmake")
    if(NOT _AMENT_PACKAGE_NAME STREQUAL PROJECT_NAME)
      message(FATAL_ERROR "The parsed S10 package name differs from the CMake project")
    endif()
  endif()
endif()
ament_package()
set(_s10_ready TRUE)
