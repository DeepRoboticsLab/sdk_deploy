# The ROS extensions all request the very same interpreter in this configure.
# Defer other components, versions and cross-interpreter requests to CMake.
if(TARGET Python3::Interpreter AND Python3_Interpreter_FOUND
   AND Python3_FIND_COMPONENTS STREQUAL "Interpreter" AND NOT Python3_FIND_VERSION)
  get_target_property(_drdds_python Python3::Interpreter IMPORTED_LOCATION)
  if(Python3_EXECUTABLE STREQUAL _drdds_python)
    set(Python3_FOUND TRUE)
    return()
  endif()
endif()
include("${CMAKE_ROOT}/Modules/FindPython3.cmake")
