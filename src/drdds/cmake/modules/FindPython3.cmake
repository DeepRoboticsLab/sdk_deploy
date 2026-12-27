# Reuse matching targets only within the current configuration.
# Delegate version requests and different interpreters to FindPython3.
if(TARGET Python3::Interpreter AND Python3_Interpreter_FOUND
   AND Python3_FIND_COMPONENTS STREQUAL "Interpreter" AND NOT Python3_FIND_VERSION)
  get_target_property(_drdds_python Python3::Interpreter IMPORTED_LOCATION)
  if(Python3_EXECUTABLE STREQUAL _drdds_python)
    set(Python3_FOUND TRUE)
    return()
  endif()
endif()
if(S10_WIRE_DIR AND "$ENV{ROS_DISTRO}" STREQUAL "jazzy" AND NOT Python3_FIND_VERSION
    AND Python3_FIND_COMPONENTS STREQUAL "Interpreter;Development;NumPy"
    AND Python3_Interpreter_FOUND AND Python3_Development_FOUND AND Python3_NumPy_FOUND
    AND TARGET Python3::Interpreter AND TARGET Python3::Module
    AND TARGET Python3::Python AND TARGET Python3::NumPy)
  get_target_property(_drdds_python Python3::Interpreter IMPORTED_LOCATION)
  if(Python3_EXECUTABLE STREQUAL _drdds_python)
    set(Python3_FOUND TRUE)
    return()
  endif()
endif()
include("${CMAKE_ROOT}/Modules/FindPython3.cmake")
