cmake_minimum_required(VERSION 3.10)
# Direct rebuilds of just the S10 package also have to pick up an edit.
set(controller "${provider}/s10/rl_deploy")
# A metadata-only edit can update the package without relinking the
# executable. Only a successful producer build publishes its start time.
set(checked "${controller}")
if(EXISTS "${controller}" AND EXISTS "${provider}/s10/checked")
  set(checked "${provider}/s10/checked")
endif()
file(GLOB_RECURSE inputs FOLLOW_SYMLINKS LIST_DIRECTORIES FALSE
  "${sdk}/include/*" "${sdk}/interface/*" "${sdk}/state_machine/*"
  "${sdk}/run_policy/*" "${sdk}/cmake/*" "${sdk}/third_party/gamepad/*"
  "${sdk}/third_party/eigen/Eigen/*" "${sdk}/third_party/onnxruntime/${platform}/include/*")
list(APPEND inputs "${sdk}/main.cpp" "${sdk}/CMakeLists.txt"
  "${sdk}/third_party/onnxruntime/${platform}/lib/libonnxruntime.so")
foreach(src IN LISTS inputs)
  # IS_NEWER_THAN is also true if the controller is missing.
  if("${src}" IS_NEWER_THAN "${checked}")
    execute_process(
      COMMAND "${CMAKE_COMMAND}" --build "${provider}" --target rl_deploy
      RESULT_VARIABLE rc)
    if(NOT rc EQUAL 0)
      message(FATAL_ERROR "The S10 controller could not be updated")
    endif()
    break()
  endif()
endforeach()
configure_file("${controller}" "${destination}" COPYONLY)
