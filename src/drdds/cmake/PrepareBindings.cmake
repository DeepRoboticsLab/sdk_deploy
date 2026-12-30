# Called once after configuring the ROS branch. Use the same interpreter
# and working directory as its normal drdds_generate_sources target.
cmake_minimum_required(VERSION 3.18)
set(plan "${ros}/rosidl-commands.txt")
if(EXISTS "${plan}" AND EXISTS "${core}/python.path")
  file(READ "${core}/python.path" python)
  execute_process(
    COMMAND "${python}" -B "${CMAKE_CURRENT_LIST_DIR}/expand.py" "${plan}"
    WORKING_DIRECTORY "${ros}"
    RESULT_VARIABLE rc)
  if(NOT rc STREQUAL "0")
    message(FATAL_ERROR "ROSIDL generation failed (${rc})")
  endif()
endif()
