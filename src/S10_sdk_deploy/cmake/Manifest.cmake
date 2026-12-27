# This includes both the XML and ament's result so that missing, edited
# or incompatible producer files always select the ordinary parser.
function(s10_manifest_id dir result)
  set(key "")
  foreach(input IN ITEMS "${CMAKE_CURRENT_SOURCE_DIR}/package.xml"
      "${ament_cmake_core_DIR}/core/package_xml_2_cmake.py"
      "${dir}/ament_cmake_core/package.cmake")
    if(NOT EXISTS "${input}")
      set(${result} "" PARENT_SCOPE)
      return()
    endif()
    file(SHA256 "${input}" digest)
    string(APPEND key "${digest}")
  endforeach()
  set(${result} "${key}" PARENT_SCOPE)
endfunction()
