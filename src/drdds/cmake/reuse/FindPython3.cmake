# Humble calls the same interpreter-only search in each IDL extension.
# Reuse the result already found by ament_cmake in *this* configure step.
if(Python3_Interpreter_FOUND AND Python3_EXECUTABLE STREQUAL _drdds_python
   AND TARGET Python3::Interpreter AND NOT Python3_FIND_VERSION
   AND Python3_FIND_COMPONENTS STREQUAL "Interpreter" AND EXISTS "${Python3_EXECUTABLE}")
  set(Python3_FOUND TRUE)
else()
  include("${CMAKE_ROOT}/Modules/FindPython3.cmake")
endif()
