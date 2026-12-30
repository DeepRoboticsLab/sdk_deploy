# The installed generators repeatedly normalize absolute IDL paths.
# Use CMake's lexical operation for simple POSIX file names in these
# private builds. Leave all other cases to the original ament function.
if(NOT UNIX OR NOT COMMAND normalize_path OR COMMAND _normalize_path OR
   CMAKE_VERSION VERSION_LESS 3.20)
  return()
endif()

function(normalize_path out input)
  if(input MATCHES "^/[a-zA-Z0-9_/+.-]*[a-zA-Z0-9_+-]$")
    cmake_path(NORMAL_PATH input OUTPUT_VARIABLE result)
  else()
    _normalize_path(result "${input}")
  endif()
  set(${out} "${result}" PARENT_SCOPE)
endfunction()
