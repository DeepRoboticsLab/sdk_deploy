# The native Jazzy generator needs both the interpreter and extension
# module headers. Resolve them together and query NumPy in this exact
# interpreter. Humble keeps its original PythonInterp / PythonExtra path.
if(S10_WIRE_DIR AND "$ENV{ROS_DISTRO}" STREQUAL "jazzy"
   AND NOT CMAKE_CROSSCOMPILING AND CMAKE_VERSION VERSION_LESS 4
   AND NOT Python3_ARTIFACTS_INTERACTIVE AND NOT DEFINED Python3_NumPy_INCLUDE_DIR)
  find_package(Python3 QUIET COMPONENTS Interpreter Development)
  if(Python3_FOUND AND TARGET Python3::Interpreter AND TARGET Python3::Module
     AND Python3_Development.Module_FOUND AND NOT TARGET Python3::NumPy)
    # Fetch both properties at once. Fall back to the installed CMake
    # module for custom layouts, missing headers or unexpected output.
    execute_process(COMMAND "${Python3_EXECUTABLE}" -c
      "import numpy; print(numpy.get_include()); print(numpy.__version__)"
      OUTPUT_VARIABLE _drdds_numpy RESULT_VARIABLE _drdds_rc
      OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    if(_drdds_rc STREQUAL "0" AND _drdds_numpy MATCHES "^([^;\n]+)\n([^;\n]+)$")
      set(_drdds_np "${CMAKE_MATCH_1}")
      set(_drdds_version "${CMAKE_MATCH_2}")
      if(IS_ABSOLUTE "${_drdds_np}" AND EXISTS "${_drdds_np}/numpy/arrayobject.h"
         AND EXISTS "${_drdds_np}/numpy/numpyconfig.h")
        set(Python3_NumPy_INCLUDE_DIRS "${_drdds_np}")
        set(Python3_NumPy_VERSION "${_drdds_version}")
        set(Python3_NumPy_FOUND TRUE)
        # Match the NumPy target provided by CMake 3.x.
        add_library(Python3::NumPy INTERFACE IMPORTED)
        target_include_directories(Python3::NumPy INTERFACE "${_drdds_np}")
        target_link_libraries(Python3::NumPy INTERFACE Python3::Module)
      endif()
    endif()
  endif()
endif()
