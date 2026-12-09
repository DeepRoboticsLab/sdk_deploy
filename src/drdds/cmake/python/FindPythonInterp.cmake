set(PYTHON_VERSION_STRING "${_drdds_python_version}")
string(REPLACE "." ";" _drdds_version "${PYTHON_VERSION_STRING}")
list(GET _drdds_version 0 PYTHON_VERSION_MAJOR)
list(GET _drdds_version 1 PYTHON_VERSION_MINOR)
list(GET _drdds_version 2 PYTHON_VERSION_PATCH)
include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(PythonInterp REQUIRED_VARS PYTHON_EXECUTABLE
  VERSION_VAR PYTHON_VERSION_STRING)
