# ROSIDL asks for the same Python interpreter once per generator.
list(PREPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake/rosidl")

# Jazzy waits for every native library before generating Python to accommodate
# build-time action IDLs. This package has only .msg and .srv inputs. Their
# IDLs are written by rosidl_adapter at configure time and are already included
# in target_dependencies. Allow the Python generator to run alongside C/C++.
# Use a build-local copy of the 0.22 rule and leave ROS itself untouched.
if(rosidl_generator_py_VERSION VERSION_GREATER_EQUAL 0.22 AND
   rosidl_generator_py_VERSION VERSION_LESS 0.23)
  set(drdds_python_dir "${rosidl_generator_py_DIR}")
  set(rule "${drdds_python_dir}/custom_command.cmake")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${rule}")
  file(READ "${rule}" command)
  string(REPLACE
    "DEPENDS \${target_dependencies} \${rosidl_generate_interfaces_TARGET}"
    "DEPENDS \${target_dependencies}" command "${command}")
  set(rosidl_generator_py_DIR "${CMAKE_CURRENT_BINARY_DIR}/drdds_python")
  set(extension rosidl_generator_py_generate_interfaces.cmake)
  configure_file("${drdds_python_dir}/${extension}" "${rosidl_generator_py_DIR}/${extension}" COPYONLY)
  if("$ENV{ROS_DISTRO}" STREQUAL "jazzy" AND CMAKE_GENERATOR STREQUAL "Unix Makefiles"
      AND CMAKE_VERSION VERSION_GREATER_EQUAL 3.20)
    string(REPLACE "add_custom_command(" "drdds_python_command(" command "${command}")
    string(APPEND command "\nif(TARGET drdds_make_py)\n  add_dependencies(drdds__py drdds_make_py)\nendif()\n")
  endif()
  file(WRITE "${rosidl_generator_py_DIR}/custom_command.cmake" "${command}")
endif()

# Keep the ROSIDL extensions in charge of the inputs, outputs and install
# rules. Group only the known Jazzy Python type support commands, once per
# language. Unknown command signatures retain their original rule.
function(drdds_collect lang)
  cmake_parse_arguments(gen "VERBATIM" "COMMENT;COMMAND" "OUTPUT;ARGS;DEPENDS" ${ARGN})
  if(gen_UNPARSED_ARGUMENTS OR NOT gen_COMMAND STREQUAL "Python3::Interpreter"
      OR NOT "--generator-arguments-file" IN_LIST gen_ARGS)
    add_custom_command(${ARGN})
    return()
  endif()
  set(batch_${lang}_outputs ${batch_${lang}_outputs} ${gen_OUTPUT} PARENT_SCOPE)
  set(batch_${lang}_args ${batch_${lang}_args} --next ${gen_ARGS} PARENT_SCOPE)
  set(batch_${lang}_deps ${batch_${lang}_deps} ${gen_DEPENDS} PARENT_SCOPE)
endfunction()

if("$ENV{ROS_DISTRO}" STREQUAL "jazzy" AND CMAKE_VERSION VERSION_GREATER_EQUAL 3.20)
  # C, C++ and Python each need their own command because they depend on
  # different targets. Keep the original script among the dependencies.
  set(drdds_batch_DIR "${CMAKE_CURRENT_BINARY_DIR}/drdds_batch")
  foreach(gen IN ITEMS rosidl_generator_type_description rosidl_generator_c rosidl_generator_cpp rosidl_generator_py rosidl_generator_rs)
    if(EXISTS "${${gen}_BIN}")
      set(original "${${gen}_BIN}")
      set(drdds_script_${gen} "${original}")
      list(APPEND ${gen}_GENERATOR_FILES "${original}")
      set(${gen}_BIN "${drdds_batch_DIR}/run_${gen}.py")
      configure_file(cmake/generate.py.in "${${gen}_BIN}" @ONLY)
    endif()
  endforeach()
  set(original "")
  configure_file(cmake/generate.py.in "${drdds_batch_DIR}/typesupport.py" @ONLY)

  # Register build-local copies only for this rosidl_generate_interfaces call.
  set(drdds_extensions "${AMENT_EXTENSIONS_rosidl_generate_idl_interfaces}")
  if(CMAKE_GENERATOR STREQUAL "Unix Makefiles")
    foreach(gen IN ITEMS rosidl_generator_c rosidl_generator_cpp rosidl_generator_type_description)
      set(extension ${gen}_generate_interfaces.cmake)
      set(rule "${${gen}_DIR}/${extension}")
      if(EXISTS "${rule}" AND "${gen}:${extension}" IN_LIST drdds_extensions)
        set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${rule}")
        file(READ "${rule}" command)
        string(REPLACE "add_custom_command(" "drdds_generate(${gen} " command "${command}")
        file(WRITE "${drdds_batch_DIR}/${extension}" "${command}")
        list(TRANSFORM AMENT_EXTENSIONS_rosidl_generate_idl_interfaces
          REPLACE "^${gen}:${extension}$" "drdds_batch:${extension}")
      endif()
    endforeach()
  endif()
  foreach(lang IN ITEMS c cpp)
    foreach(gen IN ITEMS rosidl_typesupport_${lang} rosidl_typesupport_fastrtps_${lang}
        rosidl_typesupport_introspection_${lang})
      set(extension ${gen}_generate_interfaces.cmake)
      set(rule "${${gen}_DIR}/${extension}")
      if(EXISTS "${rule}" AND "${gen}:${extension}" IN_LIST drdds_extensions)
        set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${rule}")
        file(READ "${rule}" command)
        string(REPLACE "add_custom_command(" "drdds_collect(${lang} " command "${command}")
        file(WRITE "${drdds_batch_DIR}/${extension}" "${command}")
        list(TRANSFORM AMENT_EXTENSIONS_rosidl_generate_idl_interfaces
          REPLACE "^${gen}:${extension}$" "drdds_batch:${extension}")
      endif()
    endforeach()
  endforeach()
endif()

function(drdds_add_batch lang)
  set(driver "${drdds_batch_DIR}/typesupport.py")
  list(REMOVE_DUPLICATES batch_${lang}_deps)
  if(CMAKE_GENERATOR STREQUAL "Unix Makefiles")
    drdds_group(drdds_batch_${lang} "${batch_${lang}_outputs}"
      "${driver};${batch_${lang}_args}" "${driver};${batch_${lang}_deps}" "Generating ROSIDL type support (${lang})")
  else()
    add_custom_command(OUTPUT ${batch_${lang}_outputs}
      COMMAND Python3::Interpreter "${driver}" ${batch_${lang}_args}
      DEPENDS "${driver}" ${batch_${lang}_deps}
      COMMENT "Generating ROSIDL type support (${lang})" VERBATIM)
    add_custom_target(drdds_batch_${lang} DEPENDS ${batch_${lang}_outputs})
  endif()
endfunction()

# Make's multi-output rule otherwise spawns cmake -E touch_nocreate once
# per file, including for headers that the generator has just written.
function(drdds_group name outputs args deps comment)
  set(stamp "${drdds_batch_DIR}/${name}.stamp")
  set(check "${drdds_batch_DIR}/${name}-check.cmake")
  configure_file("${CMAKE_CURRENT_FUNCTION_LIST_DIR}/EnsureGenerated.cmake.in" "${check}" @ONLY)
  add_custom_command(OUTPUT "${stamp}" BYPRODUCTS ${outputs}
    COMMAND Python3::Interpreter ${args}
    COMMAND "${CMAKE_COMMAND}" -E touch "${stamp}"
    DEPENDS ${deps} "${check}" COMMENT "${comment}" VERBATIM)
  add_custom_target(${name} DEPENDS "${stamp}"
    COMMAND "${CMAKE_COMMAND}" -P "${check}" VERBATIM)
endfunction()

function(drdds_generate gen)
  cmake_parse_arguments(rule "VERBATIM" "COMMENT;COMMAND" "OUTPUT;ARGS;DEPENDS" ${ARGN})
  if(rule_UNPARSED_ARGUMENTS OR NOT rule_COMMAND STREQUAL "Python3::Interpreter"
      OR NOT "--generator-arguments-file" IN_LIST rule_ARGS)
    add_custom_command(${ARGN})
    return()
  endif()
  foreach(field IN ITEMS OUTPUT ARGS DEPENDS COMMENT)
    set_property(DIRECTORY PROPERTY "drdds_${gen}_${field}" "${rule_${field}}")
  endforeach()
endfunction()

# The native build runs hashes, C++ headers and C interfaces serially.
# Keep ROSIDL's own arguments and outputs, but import Python modules only
# once. With unknown commands or a different graph, keep separate rules.
function(drdds_interface_rules)
  set(generators rosidl_generator_type_description rosidl_generator_cpp rosidl_generator_c)
  set(combine "${S10_OUTER_DIR}")
  set(inputs "")
  set(outputs "")
  foreach(gen IN LISTS generators)
    foreach(field IN ITEMS OUTPUT ARGS DEPENDS COMMENT)
      get_property(${gen}_${field} DIRECTORY PROPERTY "drdds_${gen}_${field}")
    endforeach()
    if(NOT ${gen}_OUTPUT OR NOT drdds_script_${gen} OR
       NOT "${${gen}_ARGS}" MATCHES "^([^;]+);--generator-arguments-file;([^;]+)$")
      set(combine OFF)
    elseif(NOT CMAKE_MATCH_1 STREQUAL "${drdds_batch_DIR}/run_${gen}.py")
      set(combine OFF)
    else()
      list(APPEND inputs "${CMAKE_MATCH_2}")
    endif()
  endforeach()
  if(combine)
    set(driver "${drdds_batch_DIR}/typesupport.py")
    set(args "${driver}" --interfaces)
    set(deps "${driver}" ${inputs})
    foreach(gen IN LISTS generators)
      list(APPEND outputs ${${gen}_OUTPUT})
      list(APPEND deps ${${gen}_DEPENDS})
      list(REMOVE_AT ${gen}_ARGS 0)
      list(APPEND args --next "${drdds_script_${gen}}" ${${gen}_ARGS})
    endforeach()
    # The C and C++ type support backends also read these same IDLs.
    # Queue them after the descriptions so they can reuse the syntax trees.
    foreach(lang IN ITEMS c cpp)
      list(APPEND args ${batch_${lang}_args})
      list(APPEND deps ${batch_${lang}_deps})
      list(APPEND outputs ${batch_${lang}_outputs})
    endforeach()
    list(REMOVE_DUPLICATES deps)
    list(REMOVE_ITEM deps ${outputs})
    drdds_group(drdds_make_interfaces "${outputs}" "${args}" "${deps}" "Generating ROSIDL descriptions, C/C++ and type support")
    add_dependencies(drdds__rosidl_generator_type_description drdds_make_interfaces)
  else()
    foreach(gen IN LISTS generators)
      if(${gen}_OUTPUT)
        drdds_group(drdds_make_${gen} "${${gen}_OUTPUT}" "${${gen}_ARGS}"
          "${${gen}_DEPENDS}" "${${gen}_COMMENT}")
      endif()
    endforeach()
  endif()
endfunction()

# Preserve the semicolon-delimited typesupport list as one Python argument.
function(drdds_python_command)
  cmake_parse_arguments(PARSE_ARGV 0 rule "VERBATIM" "COMMENT" "COMMAND;OUTPUT;DEPENDS")
  list(GET rule_COMMAND 0 program)
  if(rule_UNPARSED_ARGUMENTS OR NOT program STREQUAL "Python3::Interpreter"
     OR NOT "--typesupport-impls" IN_LIST rule_COMMAND)
    add_custom_command(${ARGN})
    return()
  endif()
  string(REGEX REPLACE "^Python3::Interpreter;" "" rule_COMMAND "${rule_COMMAND}")
  drdds_group(drdds_make_py "${rule_OUTPUT}" "${rule_COMMAND}" "${rule_DEPENDS}" "${rule_COMMENT}")
endfunction()
