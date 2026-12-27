# CMake compares installation timestamps at second granularity. A full
# build and a relink after a gains edit can finish within the same second.
# Refresh only this program. Do not change the caller's install policy.
install(CODE [=[
  set(_s10_install_mode "$ENV{CMAKE_INSTALL_ALWAYS}")
  set(ENV{CMAKE_INSTALL_ALWAYS} 1)
]=])
get_target_property(_s10_target_type rl_deploy TYPE)
if(_s10_target_type STREQUAL "EXECUTABLE")
  install(TARGETS rl_deploy DESTINATION lib/${PROJECT_NAME})
else()
  install(PROGRAMS "${CMAKE_CURRENT_BINARY_DIR}/rl_deploy" DESTINATION lib/${PROJECT_NAME})
endif()
install(CODE [=[
  set(ENV{CMAKE_INSTALL_ALWAYS} "${_s10_install_mode}")
]=])
