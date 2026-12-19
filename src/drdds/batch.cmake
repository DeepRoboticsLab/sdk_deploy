# Keep upstream generation rules for incremental invalidation and missing files.
# Generate each language's initial outputs with the installed tools in a single
# Python process. C++ headers run independently for the S10 adapter.
file(GLOB inputs "${CMAKE_BINARY_DIR}/rosidl_*__arguments.json"
  "${CMAKE_BINARY_DIR}/rosidl_adapter/drdds/*/*.idl")
add_custom_command(OUTPUT batch.stamp
  COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/generate_batch.py"
  COMMAND ${CMAKE_COMMAND} -E touch batch.stamp
  DEPENDS ${inputs} generate_batch.py template_cache.py VERBATIM)
add_custom_target(drdds_batch DEPENDS batch.stamp)
foreach(target drdds__rosidl_generator_c drdds__rs drdds__py
    drdds__rosidl_typesupport_introspection_cpp drdds__rosidl_typesupport_fastrtps_cpp
    drdds__rosidl_typesupport_cpp)
  if(TARGET ${target})
    add_dependencies(${target} drdds_batch)
  endif()
endforeach()
