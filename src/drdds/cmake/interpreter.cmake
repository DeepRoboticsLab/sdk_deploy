# Humble's ament_cmake needs only the native interpreter. Query the selected
# program once. Fall back to standard discovery for user-supplied interpreters,
# cross builds or other Python implementations. Python development libraries
# and the extension ABI still come from the ROS-supplied PythonExtra checks.
if("$ENV{ROS_DISTRO}" STREQUAL "humble" AND CMAKE_SYSTEM_NAME STREQUAL "Linux"
   AND NOT CMAKE_CROSSCOMPILING AND NOT TARGET Python3::Interpreter
   AND NOT DEFINED Python3_EXECUTABLE AND NOT DEFINED Python3_ROOT_DIR
   AND NOT DEFINED ENV{VIRTUAL_ENV} AND NOT DEFINED ENV{CONDA_PREFIX})
  find_program(_system_py python3)
  if(_system_py STREQUAL "/usr/bin/python3")
    execute_process(COMMAND "${_system_py}" -c
      "import sys; print(sys.implementation.name, *sys.version_info[:3])"
      OUTPUT_VARIABLE _version RESULT_VARIABLE _status OUTPUT_STRIP_TRAILING_WHITESPACE)
    if(_status EQUAL 0 AND _version MATCHES "^cpython 3 ([0-9]+) ([0-9]+)$")
      set(Python3_VERSION_MAJOR 3)
      set(Python3_VERSION_MINOR "${CMAKE_MATCH_1}")
      set(Python3_VERSION_PATCH "${CMAKE_MATCH_2}")
      set(Python3_VERSION "3.${Python3_VERSION_MINOR}.${Python3_VERSION_PATCH}")
      set(Python3_EXECUTABLE "${_system_py}")
      set(Python3_INTERPRETER_ID Python)
      add_executable(Python3::Interpreter IMPORTED)
      set_property(TARGET Python3::Interpreter PROPERTY IMPORTED_LOCATION "${Python3_EXECUTABLE}")
      set(Python3_FOUND TRUE)
      set(Python3_Interpreter_FOUND TRUE)
      message(STATUS "Humble interpreter: ${Python3_EXECUTABLE} (${Python3_VERSION})")
    endif()
  endif()
  unset(_system_py CACHE)
endif()
