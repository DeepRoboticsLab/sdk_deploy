# --- Low-optimization compile of generated sources ---
# rosidl-generated serialization glue is machine-written and not hot code;
# compiling it at -O0 removes most of its build cost without changing any
# behaviour (same symbols, same libraries). Applied to every generated
# target of this package after rosidl_generate_interfaces().
set(_drdds_gen_targets
  ${PROJECT_NAME}__rosidl_generator_type_description
  ${PROJECT_NAME}__rosidl_generator_c
  ${PROJECT_NAME}__rosidl_generator_cpp
  ${PROJECT_NAME}__rosidl_typesupport_fastrtps_c
  ${PROJECT_NAME}__rosidl_typesupport_introspection_c
  ${PROJECT_NAME}__rosidl_typesupport_c
  ${PROJECT_NAME}__rosidl_typesupport_fastrtps_cpp
  ${PROJECT_NAME}__rosidl_typesupport_introspection_cpp
  ${PROJECT_NAME}__rosidl_typesupport_cpp
  ${PROJECT_NAME}__rosidl_generator_py
)
foreach(_t ${_drdds_gen_targets})
  if(TARGET ${_t})
    get_target_property(_t_type ${_t} TYPE)
    if(_t_type MATCHES "STATIC_LIBRARY|SHARED_LIBRARY")
      target_compile_options(${_t} PRIVATE -O0)
    endif()
  endif()
endforeach()
