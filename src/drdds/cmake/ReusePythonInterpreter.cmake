# Reuse an interpreter validated by this package's complete FindPython3 call.
# Generator wrappers repeatedly request only Interpreter; CMake otherwise starts
# the same executable once per lookup just to read its version again.
set(_drdds_reuse_interpreter TRUE)
foreach(_module_dir IN LISTS CMAKE_MODULE_PATH)
  if(EXISTS "${_module_dir}/FindPython3.cmake")
    set(_drdds_reuse_interpreter FALSE)
  endif()
endforeach()
if(Python3_FOUND AND TARGET Python3::Interpreter AND _drdds_reuse_interpreter
    AND NOT CMAKE_CROSSCOMPILING AND NOT CMAKE_FIND_PACKAGE_PREFER_CONFIG
    AND NOT Python3_DIR AND CMAKE_VERSION VERSION_GREATER_EQUAL "3.18")
  set(_drdds_python_probe_dir "${CMAKE_CURRENT_BINARY_DIR}/validated_python_cmake")
  file(MAKE_DIRECTORY "${_drdds_python_probe_dir}")
  # Preserve caller constraints. Requests for another version, root, ABI, or
  # development component use the unmodified installed FindPython3 module.
  set(_drdds_saved_python_root "${Python3_ROOT_DIR}")
  set(_drdds_saved_python_abi "${Python3_FIND_ABI}")
  set(_drdds_saved_python_strategy "${Python3_FIND_STRATEGY}")
  file(WRITE "${_drdds_python_probe_dir}/FindPython3.cmake" [=[
if(TARGET Python3::Interpreter
    AND Python3_FIND_COMPONENTS STREQUAL "Interpreter"
    AND NOT Python3_FIND_VERSION AND NOT Python3_FIND_VERSION_RANGE
    AND Python3_EXECUTABLE STREQUAL _drdds_python_executable
    AND "${Python3_ROOT_DIR}" STREQUAL "${_drdds_saved_python_root}"
    AND "${Python3_FIND_ABI}" STREQUAL "${_drdds_saved_python_abi}"
    AND "${Python3_FIND_STRATEGY}" STREQUAL "${_drdds_saved_python_strategy}")
  set(Python3_Interpreter_FOUND TRUE)
  set(Python3_FOUND TRUE)
  return()
endif()
include("${CMAKE_ROOT}/Modules/FindPython3.cmake")
]=])
  list(PREPEND CMAKE_MODULE_PATH "${_drdds_python_probe_dir}")
endif()
