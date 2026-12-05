# Retain ament's exact implementation for unusual paths. The common absolute,
# already-normalized POSIX path needs no repeated CMake list surgery.
if(UNIX AND COMMAND normalize_path AND NOT COMMAND s10_original_normalize_path)
  set(_normalizer "${ament_cmake_core_DIR}/core/normalize_path.cmake")
  if(EXISTS "${_normalizer}")
    file(READ "${_normalizer}" _original)
    string(REPLACE "function(normalize_path " "function(s10_original_normalize_path "
      _renamed "${_original}")
    if(NOT _original STREQUAL _renamed)
      file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/ament_normalize_original.cmake" "${_renamed}")
      include("${CMAKE_CURRENT_BINARY_DIR}/ament_normalize_original.cmake")
      function(normalize_path var path)
        if(path MATCHES "^/[^;:\\\\]*$")
          # ABSOLUTE performs lexical normalization in CMake's native code;
          # unlike REALPATH it does not resolve symlinks. ament represents a
          # completely collapsed path as '.', including the POSIX root.
          string(REGEX REPLACE "/+" "/" _normalized "${path}")
          get_filename_component(_normalized "${_normalized}" ABSOLUTE)
          string(REGEX REPLACE "/+$" "" _normalized "${_normalized}")
          if(_normalized STREQUAL "")
            set(_normalized ".")
          endif()
          set(${var} "${_normalized}" PARENT_SCOPE)
        else()
          s10_original_normalize_path(_normalized "${path}")
          set(${var} "${_normalized}" PARENT_SCOPE)
        endif()
      endfunction()
    endif()
  endif()
endif()
