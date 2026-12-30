# One command per backend already produces a full set of files. CMake's
# Unix Makefiles otherwise start cmake -E touch_nocreate once per secondary
# output. Keep the real files as BYPRODUCTS and one explicit completion stamp.
set(_batch_dir "${CMAKE_CURRENT_BINARY_DIR}/drdds_batch")
file(MAKE_DIRECTORY "${_batch_dir}")
file(WRITE "${_batch_dir}/check.cmake" [=[
function(check stamp)
  if(EXISTS "${stamp}")
    foreach(path IN LISTS ARGN)
      if(NOT EXISTS "${path}")
        file(REMOVE "${stamp}")
        return()
      endif()
    endforeach()
  endif()
endfunction()
]=])
add_custom_target(drdds_check_outputs
  COMMAND "${CMAKE_COMMAND}" -P "${_batch_dir}/check.cmake" VERBATIM)

function(drdds_emit tool)
  cmake_parse_arguments(PARSE_ARGV 1 rule "VERBATIM" "COMMENT" "OUTPUT;COMMAND;DEPENDS")
  if(rule_UNPARSED_ARGUMENTS OR NOT rule_OUTPUT OR NOT rule_COMMAND OR NOT rule_DEPENDS)
    message(FATAL_ERROR "Unexpected generator signature for ${tool}")
  endif()
  # C and C++ backends in the package directory can share an interpreter
  # with the corresponding language generator. Preserve each original argv.
  if(tool MATCHES "_(c|cpp)$" AND DEFINED _drdds_entry_${tool})
    set(lang "${CMAKE_MATCH_1}")
    get_property(primary DIRECTORY PROPERTY "drdds_command_${lang}")
    list(FIND rule_COMMAND "--generator-arguments-file" pos)
    if(tool STREQUAL "rosidl_generator_${lang}" OR (primary AND pos GREATER 0))
      if(primary)
        list(SUBLIST rule_COMMAND ${pos} -1 args)
        set_property(DIRECTORY APPEND PROPERTY "drdds_command_${lang}"
          --drdds-next "${_drdds_entry_${tool}}" ${args})
      else()
        set_property(DIRECTORY PROPERTY "drdds_command_${lang}" ${rule_COMMAND})
      endif()
      set_source_files_properties(${rule_OUTPUT} PROPERTIES GENERATED TRUE)
      set_property(DIRECTORY APPEND PROPERTY "drdds_output_${lang}" ${rule_OUTPUT})
      set_property(DIRECTORY APPEND PROPERTY "drdds_depends_${lang}" ${rule_DEPENDS} "${generator_arguments_file}")
      set_property(DIRECTORY PROPERTY "drdds_group_${tool}" "rosidl_generator_${lang}")
      return()
    endif()
  endif()
  list(APPEND rule_DEPENDS "${generator_arguments_file}")
  drdds_job("${tool}")
endfunction()

function(drdds_job tool)
  set(stamp "${_batch_dir}/${tool}.stamp")
  file(APPEND "${_batch_dir}/check.cmake" "check([==[${stamp}]==]")
  foreach(item IN LISTS rule_OUTPUT)
    file(APPEND "${_batch_dir}/check.cmake" " [==[${item}]==]")
  endforeach()
  file(APPEND "${_batch_dir}/check.cmake" ")\n")
  add_custom_command(OUTPUT "${stamp}" BYPRODUCTS ${rule_OUTPUT}
    COMMAND ${rule_COMMAND}
    COMMAND "${CMAKE_COMMAND}" -E touch "${stamp}"
    DEPENDS ${rule_DEPENDS}
    COMMENT "${rule_COMMENT}" VERBATIM)
  add_custom_target(drdds_emit_${tool} DEPENDS "${stamp}")
  add_dependencies(drdds_emit_${tool} drdds_check_outputs)
endfunction()

# Redirect only matching Humble extension rules to build-local copies.
# Package configuration, generator binaries, templates and argv stay intact.
set(_before_batch "${AMENT_EXTENSIONS_rosidl_generate_idl_interfaces}")
foreach(_tool IN ITEMS rosidl_generator_c rosidl_generator_cpp
    rosidl_typesupport_c rosidl_typesupport_cpp
    rosidl_typesupport_fastrtps_c rosidl_typesupport_fastrtps_cpp
    rosidl_typesupport_introspection_c rosidl_typesupport_introspection_cpp)
  set(_file "${_tool}_generate_interfaces.cmake")
  set(_path "${${_tool}_DIR}/${_file}")
  if(EXISTS "${_path}")
    file(READ "${_path}" _body)
    string(REPLACE "\nadd_custom_command(\n  OUTPUT " "\ndrdds_emit(${_tool}\n  OUTPUT " _copy "${_body}")
    if(NOT _copy STREQUAL _body)
      set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_path}")
      file(WRITE "${_batch_dir}/${_file}" "${_copy}")
      set(_local_${_tool}_DIR "${_batch_dir}")
      string(REPLACE "${_tool}:${_file}" "_local_${_tool}:${_file}"
        AMENT_EXTENSIONS_rosidl_generate_idl_interfaces "${AMENT_EXTENSIONS_rosidl_generate_idl_interfaces}")
    endif()
  endif()
endforeach()
if(DEFINED _py_dir AND EXISTS "${_local}/custom_command.cmake")
  file(READ "${_local}/custom_command.cmake" _body)
  string(REPLACE "\nadd_custom_command(\n  OUTPUT " "\ndrdds_emit(rosidl_generator_py\n  OUTPUT " _copy "${_body}")
  file(WRITE "${_local}/custom_command.cmake" "${_copy}")
endif()

macro(drdds_finish_batch)
  set(AMENT_EXTENSIONS_rosidl_generate_idl_interfaces "${_before_batch}")
  foreach(lang IN ITEMS c cpp)
    get_property(rule_COMMAND DIRECTORY PROPERTY "drdds_command_${lang}")
    if(rule_COMMAND)
      get_property(rule_OUTPUT DIRECTORY PROPERTY "drdds_output_${lang}")
      get_property(rule_DEPENDS DIRECTORY PROPERTY "drdds_depends_${lang}")
      list(REMOVE_DUPLICATES rule_DEPENDS)
      set(rule_COMMENT "Generating ${lang} interfaces and registered type support")
      drdds_job("rosidl_generator_${lang}")
    endif()
  endforeach()
  foreach(_tool IN ITEMS rosidl_generator_c rosidl_generator_cpp rosidl_generator_py
      rosidl_typesupport_c rosidl_typesupport_cpp rosidl_typesupport_fastrtps_c
      rosidl_typesupport_fastrtps_cpp rosidl_typesupport_introspection_c
      rosidl_typesupport_introspection_cpp)
    get_property(_group DIRECTORY PROPERTY "drdds_group_${_tool}")
    if(NOT _group)
      set(_group "${_tool}")
    endif()
    if(TARGET drdds_emit_${_group})
      set(_lib "${PROJECT_NAME}__${_tool}")
      if(_tool STREQUAL "rosidl_generator_cpp")
        set(_lib "${PROJECT_NAME}__cpp")
      elseif(_tool STREQUAL "rosidl_generator_py")
        set(_lib "${PROJECT_NAME}__py")
      endif()
      add_dependencies(${_lib} drdds_emit_${_group})
    endif()
  endforeach()
endmacro()
