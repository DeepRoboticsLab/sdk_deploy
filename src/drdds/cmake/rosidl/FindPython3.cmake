# Reuse an already resolved, unversioned interpreter. Share the native
# development targets when the matching NumPy headers can be verified.
if(NOT Python3_FIND_COMPONENTS STREQUAL "Interpreter" OR Python3_FIND_VERSION
   OR NOT TARGET Python3::Interpreter OR NOT Python3_Interpreter_FOUND)
  # CMake imports NumPy twice on initial discovery. Give it a verified
  # location hint. Read a plain release version directly only if this CMake
  # has already imported all other requested targets. Fall back to the
  # built-in module for nonstandard layouts, custom paths or version checks.
  if("NumPy" IN_LIST Python3_FIND_COMPONENTS AND NOT DEFINED Python3_NumPy_INCLUDE_DIR
      AND NOT CMAKE_CROSSCOMPILING AND Python3_Interpreter_FOUND AND NOT Python3_FIND_VERSION)
    execute_process(COMMAND "${Python3_EXECUTABLE}" -c
      "import importlib.util as u, os; print(os.path.dirname(u.find_spec('numpy').origin))"
      OUTPUT_VARIABLE numpy_root OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    foreach(core IN ITEMS _core core)
      set(hint "${numpy_root}/${core}/include")
      if(EXISTS "${hint}/numpy/arrayobject.h" AND EXISTS "${hint}/numpy/numpyconfig.h")
        set(Python3_NumPy_INCLUDE_DIR "${hint}")
        if(TARGET Python3::Module AND TARGET Python3::Python AND Python3_Development_FOUND
            AND drdds_python STREQUAL "/usr/bin/python3" AND CMAKE_VERSION VERSION_LESS 4.2
            AND Python3_FIND_COMPONENTS STREQUAL "Interpreter;Development;NumPy"
            AND EXISTS "${numpy_root}/version.py" AND NOT TARGET Python3::NumPy)
          file(STRINGS "${numpy_root}/version.py" version_line REGEX "^version = \"[0-9.]+\"$")
          if(version_line MATCHES "^version = \"([0-9.]+)\"$")
            set(Python3_NumPy_VERSION "${CMAKE_MATCH_1}")
            set(Python3_NumPy_INCLUDE_DIRS "${hint}")
            set(Python3_NumPy_FOUND TRUE)
            add_library(Python3::NumPy INTERFACE IMPORTED)
            set_property(TARGET Python3::NumPy PROPERTY INTERFACE_INCLUDE_DIRECTORIES "${hint}")
            target_link_libraries(Python3::NumPy INTERFACE Python3::Module)
            return()
          endif()
        endif()
        break()
      endif()
    endforeach()
  endif()
  include("${CMAKE_ROOT}/Modules/FindPython3.cmake")
endif()
