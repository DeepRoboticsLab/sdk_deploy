# Aggregate the standard Python invocations emitted by the installed rosidl
# extensions. The original extensions still create the exact same libraries,
# exports, and install rules. No generated source lives in the checkout.
option(DRDDS_BATCH_GENERATORS "Share the Python interpreter between ROSIDL generators" ON)
if(NOT DRDDS_BATCH_GENERATORS OR CMAKE_VERSION VERSION_LESS 3.18 OR
   NOT "$ENV{ROS_DISTRO}" MATCHES "^(humble|jazzy)$")
  return()
endif()

# Preserve argument boundaries (notably --typesupport-impls "a;b;c").
function(add_custom_command)
  if(DRDDS_COLLECTING AND (ARGV0 STREQUAL "OUTPUT" OR ARGV0 STREQUAL "COMMAND") AND
     "${ARGV}" MATCHES "--generator-arguments-file")
    cmake_parse_arguments(PARSE_ARGV 0 rule "VERBATIM" "COMMENT" "OUTPUT;COMMAND;ARGS;DEPENDS")
    list(GET rule_COMMAND 0 executable)
    if(rule_ARGS)
      list(GET rule_ARGS 0 script)
    else()
      list(GET rule_COMMAND 1 script)
    endif()
    if(script MATCHES "/rosidl_[a-z_]+$" AND
       (executable STREQUAL "Python3::Interpreter" OR executable STREQUAL Python3_EXECUTABLE)
       AND NOT rule_UNPARSED_ARGUMENTS)
      set_source_files_properties(${rule_OUTPUT} PROPERTIES GENERATED TRUE)
      set(batch commands)
      # The parallel workspace builds its early headers in a separate
      # branch. Only the conventional in-tree pipeline can use an early
      # rosidl_generator_cpp target. Otherwise one worker can also reuse
      # the type graph between the C++ and the remaining generators.
      if(S10_PIPELINE AND NOT S10_WIRE_DIR AND
          script MATCHES "/rosidl_generator_(cpp|type_description)$")
        set(batch headers)
      endif()
      set_property(GLOBAL APPEND PROPERTY drdds_${batch}_files ${rule_OUTPUT})
      # There are no actions: every IDL file already exists after configuration.
      list(REMOVE_ITEM rule_DEPENDS "${PROJECT_NAME}")
      set_property(GLOBAL APPEND PROPERTY drdds_${batch}_inputs ${rule_DEPENDS})
      set(command "")
      set(record FALSE)
      foreach(i RANGE 0 ${ARGC})
        if(ARGV${i} STREQUAL script)
          set(record TRUE)
        endif()
        if(record AND ARGV${i} MATCHES "^(OUTPUT|DEPENDS|COMMENT|VERBATIM)$")
          break()
        endif()
        if(record AND ARGV${i} MATCHES "[.]json$")
          set_property(GLOBAL APPEND PROPERTY drdds_${batch}_inputs "${ARGV${i}}")
        endif()
        if(record)
          string(APPEND command "${ARGV${i}}\n")
        endif()
      endforeach()
      if(script MATCHES "/rosidl_generator_type_description$")
        set_property(GLOBAL PROPERTY drdds_description "${command}\n")
      else()
        set_property(GLOBAL APPEND_STRING PROPERTY drdds_${batch} "${command}\n")
      endif()
      return()
    endif()
  endif()
  # Forward unrelated commands unchanged, including empty and list arguments.
  set(call "_add_custom_command(")
  math(EXPR last "${ARGC}-1")
  foreach(i RANGE 0 ${last})
    string(APPEND call " [==[${ARGV${i}}]==]")
  endforeach()
  cmake_language(EVAL CODE "${call})")
endfunction()

# ament's Python egg metadata depends on the Python package and setup files,
# not on every consumer of this package. Retain the original command and target.
function(add_custom_target name)
  if(DRDDS_COLLECTING AND name STREQUAL "ament_cmake_python_build_drdds_egg"
     AND "${ARGV}" MATCHES ";setup.py;egg_info;WORKING_DIRECTORY;")
    cmake_parse_arguments(PARSE_ARGV 1 egg "ALL" "WORKING_DIRECTORY" "COMMAND;DEPENDS")
    if(egg_ALL AND egg_WORKING_DIRECTORY AND NOT egg_UNPARSED_ARGUMENTS)
      set(dir "${egg_WORKING_DIRECTORY}")
      set(outputs PKG-INFO SOURCES.txt top_level.txt dependency_links.txt)
      list(TRANSFORM outputs PREPEND "${dir}/drdds.egg-info/")
      set(inputs "${dir}/setup.py" "${CMAKE_CURRENT_BINARY_DIR}/rosidl-commands.txt.stamp")
      if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/setup.cfg")
        list(APPEND inputs "${CMAKE_CURRENT_SOURCE_DIR}/setup.cfg")
      endif()
      add_custom_command(OUTPUT ${outputs}
        COMMAND ${egg_COMMAND}
        WORKING_DIRECTORY "${dir}"
        DEPENDS ${inputs} ${egg_DEPENDS}
        COMMENT "Generating Python package metadata for drdds"
        VERBATIM)
      _add_custom_target("${name}" ALL DEPENDS ${outputs})
      return()
    endif()
  endif()
  set(call "_add_custom_target(")
  math(EXPR last "${ARGC}-1")
  foreach(i RANGE 0 ${last})
    string(APPEND call " [==[${ARGV${i}}]==]")
  endforeach()
  cmake_language(EVAL CODE "${call})")
endfunction()

# Make the C++ headers available before the other generators finish.
# Both jobs consume slots of the same Make / Ninja job server.
function(drdds_emit_batch batch target)
  get_property(outputs GLOBAL PROPERTY drdds_${batch}_files)
  if(NOT outputs)
    return()
  endif()
  get_property(inputs GLOBAL PROPERTY drdds_${batch}_inputs)
  get_property(commands GLOBAL PROPERTY drdds_${batch})
  get_property(description GLOBAL PROPERTY drdds_description)
  if(batch STREQUAL "headers" OR NOT S10_PIPELINE OR S10_WIRE_DIR)
    string(PREPEND commands "${description}")
  elseif(description)
    list(APPEND inputs "${CMAKE_CURRENT_BINARY_DIR}/rosidl-headers.txt.stamp")
  endif()
  list(REMOVE_DUPLICATES inputs)
  list(REMOVE_DUPLICATES outputs)
  list(REMOVE_ITEM inputs ${outputs})
  set(manifest "${CMAKE_CURRENT_BINARY_DIR}/rosidl-${batch}.txt")
  string(JOIN "\n" deps ${inputs})
  string(JOIN "\n" files ${outputs})
  file(GENERATE OUTPUT "${manifest}" CONTENT "${deps}\n\n${files}\n\n${commands}")
  set(worker "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/expand.py")
  if(CMAKE_GENERATOR MATCHES "^Ninja")
    # Ninja tracks every byproduct, including a single missing header.
    add_custom_command(OUTPUT "${manifest}.stamp"
      COMMAND Python3::Interpreter "${worker}" "${manifest}"
      BYPRODUCTS ${outputs}
      DEPENDS ${inputs} "${worker}" "${manifest}"
      VERBATIM)
    add_custom_target(${target} DEPENDS "${manifest}.stamp")
  else()
    # Make always runs the worker, even on a no-op build. Compare the
    # early transport headers to the official ones on every such invocation.
    set(check_headers)
    if(S10_EARLY_HEADERS AND batch STREQUAL "commands")
      set(check_headers "${S10_EARLY_HEADERS}")
    endif()
    # Imported header checks live in the source tree. Keep that tree read-only.
    add_custom_target(${target}
      COMMAND Python3::Interpreter -B "${worker}" "${manifest}" ${check_headers}
      BYPRODUCTS ${outputs} "${manifest}.stamp"
      DEPENDS ${inputs} "${worker}" "${manifest}"
      VERBATIM)
  endif()
endfunction()

function(drdds_batch_commands)
  drdds_emit_batch(headers drdds_generate_headers)
  drdds_emit_batch(commands drdds_generate_sources)
  if(NOT TARGET drdds_generate_sources)
    if(S10_EARLY_HEADERS)
      message(FATAL_ERROR "Cannot compare the early S10 headers with the ROSIDL outputs")
    endif()
    return()
  endif()
  if(TARGET drdds__rosidl_generator_type_description AND TARGET drdds_generate_headers)
    add_dependencies(drdds_generate_sources drdds_generate_headers)
  endif()
  get_property(targets DIRECTORY PROPERTY BUILDSYSTEM_TARGETS)
  list(APPEND targets ${PROJECT_NAME}__rs ${PROJECT_NAME}__py)
  foreach(t IN LISTS targets)
    if(TARGET "${t}" AND (t MATCHES "^${PROJECT_NAME}__" OR t MATCHES "^ament_cmake_python_copy_"))
      if(t MATCHES "^drdds__(cpp|rosidl_generator_cpp|rosidl_generator_type_description)$"
         AND TARGET drdds_generate_headers)
        add_dependencies("${t}" drdds_generate_headers)
      else()
        add_dependencies("${t}" drdds_generate_sources)
      endif()
    endif()
  endforeach()
endfunction()

find_package(Python3 COMPONENTS Interpreter REQUIRED)
set(DRDDS_COLLECTING TRUE)
