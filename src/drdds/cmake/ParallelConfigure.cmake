# Share the parent GNU Make jobserver across all branches. The transport
# can compile as soon as the C++ message headers are available.
set(core "${CMAKE_CURRENT_BINARY_DIR}/s10")
set(ros "${CMAKE_CURRENT_BINARY_DIR}/ros")
set(seed "${CMAKE_CURRENT_BINARY_DIR}/workspace-options.cmake")
set(settings "")
get_cmake_property(options CACHE_VARIABLES)
foreach(key IN LISTS options)
  get_property(kind CACHE "${key}" PROPERTY TYPE)
  get_property(help CACHE "${key}" PROPERTY HELPSTRING)
  if(kind STREQUAL "UNINITIALIZED" OR help STREQUAL "No help, variable specified on the command line."
      OR key MATCHES "^(CMAKE_(INSTALL_PREFIX|BUILD_TYPE|EXPORT_COMPILE_COMMANDS|UNITY_BUILD|PREFIX_PATH|TOOLCHAIN_FILE|SYSROOT)|BUILD_PLATFORM|S10_.*|DRDDS_.*)$")
    string(APPEND settings "set(${key} [==[${${key}}]==] CACHE STRING [==[Workspace option]==] FORCE)\n")
  endif()
endforeach()
file(GENERATE OUTPUT "${seed}" CONTENT "${settings}")

set(sdk "${CMAKE_CURRENT_SOURCE_DIR}/../S10_sdk_deploy")

function(drdds_configure source build)
  set(prepare)
  if("${build}" STREQUAL "${ros}")
    # Use the current jobserver slot while the SDK compiles. The normal
    # generation target still checks dependencies and validates every
    # early header before the executable can link.
    set(prepare COMMAND "${CMAKE_COMMAND}" "-Dros=${ros}" "-Dcore=${core}"
      -P "${CMAKE_CURRENT_LIST_DIR}/PrepareBindings.cmake")
  endif()
  add_custom_command(OUTPUT "${build}/Makefile"
    COMMAND "${CMAKE_COMMAND}" -S "${source}" -B "${build}" -G "${CMAKE_GENERATOR}"
      -C "${seed}" ${ARGN}
    ${prepare}
    DEPENDS "${seed}" "${source}/CMakeLists.txt" "${CMAKE_CURRENT_LIST_FILE}"
    VERBATIM)
endfunction()

set(early "${CMAKE_CURRENT_BINARY_DIR}/headers")
set(generator "${CMAKE_CURRENT_LIST_DIR}/sensor_headers.py")
if(NOT Python3_EXECUTABLE)
  find_program(Python3_EXECUTABLE python3 REQUIRED)
endif()
# Native Humble and Jazzy builds share a configuration for the controller and transport.
if(_s10_workspace)
  set(wire "${core}")
  set(config_dir "${CMAKE_CURRENT_LIST_DIR}")
  configure_file("${config_dir}/Workspace.mk.in" "${CMAKE_CURRENT_BINARY_DIR}/Workspace.mk" @ONLY)
  add_custom_target(rl_deploy ALL
    COMMAND $(MAKE) -f Workspace.mk
    VERBATIM)
  foreach(action IN ITEMS sensor_headers drdds_config transport_config drdds s10_transport)
    add_custom_target(${action}
      COMMAND $(MAKE) -f Workspace.mk ${action}
      VERBATIM)
  endforeach()
  set_property(DIRECTORY APPEND PROPERTY ADDITIONAL_CLEAN_FILES "${ros};${core};${early};${CMAKE_CURRENT_BINARY_DIR}/gamepad;${CMAKE_CURRENT_BINARY_DIR}/ros.dependencies;${CMAKE_CURRENT_BINARY_DIR}/ros.dependencies.tmp;${CMAKE_CURRENT_BINARY_DIR}/check-start")
  install(SCRIPT "${ros}/cmake_install.cmake")
  return()
endif()

set(wire "${CMAKE_CURRENT_BINARY_DIR}/transport")
file(GLOB_RECURSE sensor_messages CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/msg/*.msg")
add_custom_target(sensor_headers
  COMMAND "${Python3_EXECUTABLE}" -B "${generator}" generate "${CMAKE_CURRENT_SOURCE_DIR}" "${early}"
  DEPENDS ${sensor_messages} "${generator}"
  VERBATIM)

drdds_configure("${sdk}" "${core}" -DS10_BUILD_CORE=ON -DS10_BUILD_TRANSPORT=OFF)
drdds_configure("${sdk}" "${wire}" "-DS10_BUILD_TRANSPORT=${early}"
  "-DS10_ROS_PYTHON=${Python3_EXECUTABLE}" "-DS10_BUILD_CORE=OFF"
  "-DS10_WORKSPACE_ARCHIVE=OFF")
drdds_configure("${CMAKE_CURRENT_SOURCE_DIR}" "${ros}"
  "-DS10_CORE_DIR=${core}" "-DS10_WIRE_DIR=${wire}" "-DS10_EARLY_HEADERS=${early}")

# The ROS and controller configurations can still start independently.
add_custom_target(drdds_config DEPENDS "${ros}/Makefile")
add_custom_target(drdds ALL
  COMMAND $(MAKE) -C "${ros}"
  DEPENDS sensor_headers
  VERBATIM)
add_dependencies(drdds drdds_config)
add_custom_target(s10_transport ALL
  COMMAND $(MAKE) -C "${wire}"
  DEPENDS sensor_headers
  VERBATIM)
add_custom_target(s10_control ALL
  COMMAND $(MAKE) -C "${core}"
  DEPENDS "${core}/Makefile"
  VERBATIM)
# Make configuration independent of early message generation.
add_custom_target(transport_config DEPENDS "${wire}/Makefile")
add_dependencies(s10_transport transport_config)
add_custom_target(rl_deploy ALL
  COMMAND $(MAKE) -C "${ros}" rl_deploy/fast
  DEPENDS drdds s10_transport s10_control
  VERBATIM)
set_property(DIRECTORY APPEND PROPERTY ADDITIONAL_CLEAN_FILES "${ros};${core};${wire};${early}")
install(SCRIPT "${ros}/cmake_install.cmake")
