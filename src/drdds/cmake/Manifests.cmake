# The native SDK and drdds have ordinary package.xml files. Run ament's
# parser while CMake discovers ROS. Use the same jobserver as compilation.
# Each file is published atomically. A slower producer, a different interpreter,
# or an updated input can always fall back to the normal ament code.
if(s10_pipeline_active)
  find_program(xml_python NAMES python3 NO_CACHE)
  find_file(xml_parser NAMES package_xml_2_cmake.py PATHS ENV AMENT_PREFIX_PATH
    PATH_SUFFIXES share/ament_cmake_core/cmake/core NO_DEFAULT_PATH NO_CACHE)
  if(NOT xml_parser OR NOT xml_python STREQUAL "/usr/bin/python3")
    return()
  endif()
  set(xml_inputs "${PROJECT_SOURCE_DIR}/package.xml" "${s10_root}/package.xml")
  set(outputs "${CMAKE_BINARY_DIR}/drdds-package.cmake" "${CMAKE_BINARY_DIR}/S10_sdk_deploy-package.cmake")
  set(batch "${CMAKE_CURRENT_LIST_DIR}/parse_manifests.py")
  add_custom_command(OUTPUT ${outputs}
    COMMAND "${xml_python}" "${batch}" "${xml_parser}" ${xml_inputs} ${outputs}
    DEPENDS ${xml_inputs} "${batch}" "${xml_parser}" "${xml_python}" VERBATIM)
  add_custom_target(s10_manifests ALL DEPENDS ${outputs})
  add_dependencies(interface s10_manifests)
  file(GENERATE OUTPUT "${CMAKE_BINARY_DIR}/s10-parser.cmake" CONTENT
"set(s10_xml_script [[${xml_parser}]])
set(s10_xml_interpreter [[${xml_python}]])
")
elseif(DEFINED S10_OUTER_DIR AND EXISTS "${S10_OUTER_DIR}/s10-parser.cmake")
  include("${S10_OUTER_DIR}/s10-parser.cmake")
  if(NOT Python3_EXECUTABLE STREQUAL s10_xml_interpreter OR
     NOT "${ament_cmake_core_DIR}/core/package_xml_2_cmake.py" STREQUAL s10_xml_script)
    return()
  endif()
  set(s10_early_manifest "${S10_OUTER_DIR}/S10_sdk_deploy-package.cmake")
  set(pkg_manifest "${S10_OUTER_DIR}/drdds-package.cmake")
  if(EXISTS "${pkg_manifest}" AND NOT DEFINED _AMENT_PACKAGE_NAME AND
     NOT "${PROJECT_SOURCE_DIR}/package.xml" IS_NEWER_THAN "${pkg_manifest}" AND
     NOT "${s10_xml_script}" IS_NEWER_THAN "${pkg_manifest}")
    # A change to the SDK manifest reruns the outer conversion for both
    # packages. Track the drdds inputs here, not that shared command's mtime.
    # Include a private snapshot so an SDK-only version edit cannot invalidate
    # the entire set of ROSIDL rules.
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
      "${PROJECT_SOURCE_DIR}/package.xml" "${s10_xml_script}" "${s10_xml_interpreter}"
      "${CMAKE_CURRENT_LIST_DIR}/parse_manifests.py")
    set(local_manifest "${CMAKE_CURRENT_BINARY_DIR}/drdds-package.cmake")
    file(COPY_FILE "${pkg_manifest}" "${local_manifest}" ONLY_IF_DIFFERENT)
    include("${local_manifest}")
    if(NOT _AMENT_PACKAGE_NAME STREQUAL PROJECT_NAME)
      message(FATAL_ERROR "drdds project name differs from its package.xml")
    endif()
  endif()
endif()
