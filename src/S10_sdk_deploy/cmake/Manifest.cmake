# This includes both the XML and ament's result so that missing, edited
# or incompatible producer files always select the ordinary parser.
function(s10_manifest_id xml parser parsed result)
  set(key "")
  foreach(input IN ITEMS "${xml}" "${parser}" "${parsed}")
    if(NOT EXISTS "${input}")
      set(${result} "" PARENT_SCOPE)
      return()
    endif()
    file(SHA256 "${input}" digest)
    string(APPEND key "${digest}")
  endforeach()
  set(${result} "${key}" PARENT_SCOPE)
endfunction()

# The producer invokes this file as a script after running ament's parser.
# The install project includes it to check exactly the same three inputs.
if(CMAKE_SCRIPT_MODE_FILE STREQUAL CMAKE_CURRENT_LIST_FILE)
  s10_manifest_id("${xml}" "${parser}" "${parsed}" key)
  if(NOT key)
    message(FATAL_ERROR "Incomplete S10 package metadata")
  endif()
  file(WRITE "${id}" "${key}")
endif()
