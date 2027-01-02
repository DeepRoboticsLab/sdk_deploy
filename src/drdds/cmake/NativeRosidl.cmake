# Jazzy 4.6.11 expands the same external IDL paths in each of the generator
# extensions. Restrict these local fast paths to the inspected modules and to
# the native sub-build. Keep the real input checks and JSON escaping.
if(NOT DEFINED S10_OUTER_DIR OR CMAKE_VERSION VERSION_LESS 3.28)
  return()
endif()

set(path_rule "${ament_cmake_core_DIR}/core/normalize_path.cmake")
set(json_rule "${rosidl_cmake_DIR}/rosidl_write_generator_arguments.cmake")
if(EXISTS "${path_rule}")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${path_rule}")
  file(SHA256 "${path_rule}" fingerprint)
  if(fingerprint STREQUAL "78fd33eccaad9dcbbbfed84c585b7dcba40cb6ccefd1cd82c20361cb83730a75")
    # Use the native lexical normalizer only for absolute Unix IDL paths.
    # Other inputs still use ament's validation and platform handling.
    file(READ "${path_rule}" body)
    string(REPLACE "function(normalize_path var path)" [=[
function(normalize_path var path)
  if(IS_ABSOLUTE "${path}" AND NOT "${path}" MATCHES "[:;]" AND "${path}" MATCHES "[.]idl$")
    cmake_path(NORMAL_PATH path)
    set(${var} "${path}" PARENT_SCOPE)
    return()
  endif()]=] body "${body}")
    cmake_language(EVAL CODE "${body}")
    list(APPEND drdds_restore_rules "${path_rule}")
  endif()
endif()
if(EXISTS "${json_rule}")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${json_rule}")
  file(SHA256 "${json_rule}" fingerprint)
  if(fingerprint STREQUAL "b676c041b9acf18087b153ce2325cd02a8cb4be3d5fb23cadbaada9311d748cf")
    # Buffer each argument document in memory. Preserve the time of an
    # unchanged file when a package version edit retriggers configuration.
    file(READ "${json_rule}" body)
    string(REPLACE [[file(WRITE "${output_file}"]] "set(_drdds_json" body "${body}")
    string(REPLACE [[file(APPEND "${output_file}"]] "string(APPEND _drdds_json" body "${body}")
    string(REPLACE "endfunction()" [=[
  file(CONFIGURE OUTPUT "${output_file}" CONTENT "@_drdds_json@" @ONLY)
endfunction()]=] body "${body}")
    cmake_language(EVAL CODE "${body}")
    list(APPEND drdds_restore_rules "${json_rule}")
  endif()
endif()
unset(body)
