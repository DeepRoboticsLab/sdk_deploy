# Ament needs an interpreter and rosidl_generator_py needs that same Python's
# headers and library. Discover all three together using native CPython hints.
# Preserve toolchain, virtual environment and explicit Python selections.
if(NOT CMAKE_CROSSCOMPILING AND CMAKE_VERSION VERSION_GREATER_EQUAL 3.21
    AND "$ENV{ROS_DISTRO}" STREQUAL "jazzy" AND NOT TARGET Python3::Interpreter
    AND NOT DEFINED Python3_EXECUTABLE AND NOT DEFINED Python3_LIBRARY
    AND NOT DEFINED Python3_INCLUDE_DIR AND NOT DEFINED Python3_ROOT_DIR
    AND NOT DEFINED ENV{VIRTUAL_ENV} AND NOT DEFINED ENV{CONDA_PREFIX})
  find_program(drdds_python NAMES python3 NO_CACHE)
  if(drdds_python STREQUAL "/usr/bin/python3")
    execute_process(COMMAND "${drdds_python}" -c
      "from sysconfig import get_config_var as c
print(c('INCLUDEPY') + ';' + c('LIBDIR') + '/' + c('LDLIBRARY'))"
      OUTPUT_VARIABLE hints OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    list(LENGTH hints hint_count)
    if(hint_count EQUAL 2)
      list(GET hints 0 drdds_include)
      list(GET hints 1 drdds_library)
      if(EXISTS "${drdds_include}/Python.h" AND EXISTS "${drdds_library}")
        set(Python3_EXECUTABLE "${drdds_python}")
        set(Python3_INCLUDE_DIR "${drdds_include}")
        set(Python3_LIBRARY "${drdds_library}")
        find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
      endif()
    endif()
  endif()
endif()
