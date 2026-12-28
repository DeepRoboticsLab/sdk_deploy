# Jazzy installs two distinct __type_support.c files under the same
# include path. The introspection source is installed last, but CMake may
# skip that copy if both were generated in the same second. Preserve the
# final rule's contents without changing the caller's installation policy.
install(CODE [=[
  set(_introspection "${CMAKE_CURRENT_LIST_DIR}/rosidl_typesupport_introspection_c/drdds")
  set(_generator "${CMAKE_CURRENT_LIST_DIR}/rosidl_generator_c/drdds")
  set(_includedir "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/include/drdds/drdds")
  file(GLOB _sources RELATIVE "${_introspection}"
    "${_introspection}/msg/detail/*__type_support.c"
    "${_introspection}/srv/detail/*__type_support.c")
  foreach(_file IN LISTS _sources)
    set(_output "${_includedir}/${_file}")
    if(EXISTS "${_generator}/${_file}" AND EXISTS "${_output}" AND NOT IS_SYMLINK "${_output}")
      configure_file("${_introspection}/${_file}" "${_output}" COPYONLY)
    endif()
  endforeach()
]=])
