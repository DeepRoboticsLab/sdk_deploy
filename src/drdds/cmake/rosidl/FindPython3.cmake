# Reuse only an already resolved, unversioned interpreter in this configure.
# Leave version checks and requests for development files to CMake.
if(TARGET Python3::Interpreter AND Python3_FOUND AND Python3_Interpreter_FOUND
    AND NOT DEFINED Python3_FIND_VERSION
    AND NOT DEFINED Python3_FIND_ABI
    AND NOT DEFINED Python3_FIND_IMPLEMENTATIONS
    AND NOT DEFINED Python3_ROOT_DIR
    AND NOT DEFINED Python3_FIND_VIRTUALENV
    AND Python3_FIND_COMPONENTS STREQUAL "Interpreter")
  get_target_property(_s10_interpreter Python3::Interpreter IMPORTED_LOCATION)
  if(_s10_interpreter STREQUAL Python3_EXECUTABLE AND EXISTS "${_s10_interpreter}")
    unset(_s10_interpreter)
    message(DEBUG "Reusing the ROS Python interpreter")
    return()
  endif()
  unset(_s10_interpreter)
endif()
include("${CMAKE_ROOT}/Modules/FindPython3.cmake")
