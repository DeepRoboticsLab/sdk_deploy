# Compile the generated sources in groups per ROSIDL library. Keep the ROS
# generators, their input dependencies and all install targets unchanged.
# Jazzy emits a private source string, type names and expected hashes
# in each C description. Give only those file-local names a private suffix
# in the unity file. Never rewrite a generated file or a public symbol.
function(drdds_private_descriptions target)
  set(names toplevel_type_raw_source msg_encoding srv_encoding)
  set(types builtin_interfaces__msg__Time service_msgs__msg__ServiceEventInfo)
  foreach(schema IN LISTS MSG_FILES)
    get_filename_component(name "${schema}" NAME_WE)
    list(APPEND types "drdds__msg__${name}")
  endforeach()
  foreach(name IN LISTS types)
    list(APPEND names "${name}__TYPE_NAME" "${name}__EXPECTED_HASH")
  endforeach()
  set(before "#define DRDDS_CAT_IMPL(a, b) a ## _ ## b\n#define DRDDS_CAT(a, b) DRDDS_CAT_IMPL(a, b)\n")
  set(after "#undef DRDDS_CAT_IMPL\n#undef DRDDS_CAT\n")
  foreach(name IN LISTS names)
    string(APPEND before "#define ${name} DRDDS_CAT(${name}, DRDDS_SOURCE_ID)\n")
    string(APPEND after "#undef ${name}\n")
  endforeach()
  set_target_properties("${target}" PROPERTIES UNITY_BUILD_UNIQUE_ID DRDDS_SOURCE_ID
    UNITY_BUILD_CODE_BEFORE_INCLUDE "${before}" UNITY_BUILD_CODE_AFTER_INCLUDE "${after}")
endfunction()

function(drdds_group_sources)
  if(CMAKE_VERSION VERSION_LESS 3.18 OR
     (DEFINED CMAKE_UNITY_BUILD AND NOT CMAKE_UNITY_BUILD))
    return()
  endif()
  foreach(backend IN ITEMS generator_c generator_py typesupport_c typesupport_cpp
      typesupport_fastrtps_c typesupport_fastrtps_cpp
      typesupport_introspection_c typesupport_introspection_cpp)
    set(lib "${PROJECT_NAME}__rosidl_${backend}")
    if(NOT TARGET "${lib}")
      continue()
    endif()
    set_target_properties("${lib}" PROPERTIES UNITY_BUILD ON UNITY_BUILD_MODE GROUP)
    # Fast DDS emits repeated forward declarations in adjacent generated files.
    if(backend STREQUAL "typesupport_fastrtps_cpp" AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
      set_target_properties("${lib}" PROPERTIES
        UNITY_BUILD_CODE_BEFORE_INCLUDE "#pragma GCC diagnostic push\n#pragma GCC diagnostic ignored \"-Wredundant-decls\""
        UNITY_BUILD_CODE_AFTER_INCLUDE "#pragma GCC diagnostic pop")
    endif()
    set(group_descriptions FALSE)
    if(backend STREQUAL "generator_c" AND CMAKE_VERSION VERSION_GREATER_EQUAL 3.20
       AND "$ENV{ROS_DISTRO}" STREQUAL "jazzy")
      drdds_private_descriptions("${lib}")
      set(group_descriptions TRUE)
    endif()
    get_target_property(sources "${lib}" SOURCES)
    if(backend STREQUAL "typesupport_introspection_cpp")
      # rosidl emits explicit specializations for nested messages. For the
      # drdds schema, put leaf types before values, then their containers.
      set(leaf)
      set(value)
      set(container)
      foreach(src IN LISTS sources)
        if(src MATCHES "/(meta_type|joint_data|joint_data_cmd)__")
          list(APPEND leaf "${src}")
        elseif(src MATCHES "_value__")
          list(APPEND value "${src}")
        else()
          list(APPEND container "${src}")
        endif()
      endforeach()
      set_property(TARGET "${lib}" PROPERTY SOURCES ${leaf} ${value} ${container})
    endif()
    foreach(src IN LISTS sources)
      if(src MATCHES "__description[.]c$")
        if(group_descriptions)
          set_source_files_properties("${src}" PROPERTIES UNITY_GROUP descriptions)
        endif()
      elseif(src MATCHES "[.](c|cpp)$")
        set_source_files_properties("${src}" PROPERTIES UNITY_GROUP bindings)
      endif()
    endforeach()
  endforeach()
endfunction()
