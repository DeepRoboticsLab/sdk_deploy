set(_drdds_python_extra_ready FALSE)
if(CMAKE_CROSSCOMPILING OR NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
  return()
endif()

if(Python3_EXECUTABLE)
  set(_drdds_python "${Python3_EXECUTABLE}")
elseif(PYTHON_EXECUTABLE)
  set(_drdds_python "${PYTHON_EXECUTABLE}")
else()
  set(_drdds_python python3)
endif()

execute_process(COMMAND "${_drdds_python}" -c [=[
import os
import sys
import sysconfig as cfg
import importlib.util
v = cfg.get_config_var
includes = list(dict.fromkeys(cfg.get_path(k) for k in ('include', 'platinclude')))
library_names = ('libpython{}.so'.format(v('VERSION')), v('LDLIBRARY'), v('INSTSONAME'))
library_paths = (os.path.join(d, name) for name in library_names
                 for d in (v('LIBDIR'), v('LIBPL')) if name and d)
library = next((path for path in library_paths if os.path.isfile(path)), '')
ext_suffix = v('EXT_SUFFIX') or '.so'

def numpy_headers():
    try:
        spec = importlib.util.find_spec('numpy')
        if spec is None:
            return ''
        for pkg_dir in spec.submodule_search_locations or ():
            for sub in ('_core/include', 'core/include'):
                cand = os.path.join(pkg_dir, sub)
                if os.path.isfile(os.path.join(cand, 'numpy', 'numpyconfig.h')):
                    return cand
        import numpy
        cand = numpy.get_include()
        if os.path.isfile(os.path.join(cand, 'numpy', 'numpyconfig.h')):
            return cand
    except Exception:
        pass  # An unusable optional NumPy must not disable Python discovery.
    return ''

assert sys.version_info >= (3, 5) and sys.version_info[0] == 3
assert includes and all(os.path.isdir(d) for d in includes)
assert os.path.isfile(os.path.join(includes[0], 'Python.h'))
assert library and ext_suffix.endswith('.so')
print('\n'.join(('.'.join(map(str, sys.version_info[:3])), sys.executable,
                 ';'.join(includes), library, numpy_headers(), v('SOABI') or '', ext_suffix)))
]=] RESULT_VARIABLE _drdds_probe_status OUTPUT_VARIABLE _drdds_probe
  OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
if(NOT _drdds_probe_status STREQUAL "0")
  return()
endif()
string(REPLACE ";" "\\;" _drdds_probe "${_drdds_probe}")
string(REPLACE "\n" ";" _drdds_probe "${_drdds_probe}")
list(LENGTH _drdds_probe _drdds_probe_size)
if(NOT _drdds_probe_size EQUAL 7)
  return()
endif()
list(GET _drdds_probe 0 _drdds_python_version)
list(GET _drdds_probe 1 _drdds_python_executable)
list(GET _drdds_probe 2 _drdds_python_includes)
list(GET _drdds_probe 3 _drdds_python_library)
list(GET _drdds_probe 4 _drdds_python_numpy_include)
list(GET _drdds_probe 5 _drdds_python_soabi)
list(GET _drdds_probe 6 _drdds_python_ext_suffix)
list(GET _drdds_python_includes 0 _drdds_python_include)
if(NOT _drdds_python_version OR NOT _drdds_python_executable OR NOT _drdds_python_ext_suffix OR
    NOT _drdds_python_include OR NOT _drdds_python_library)
  return()
endif()
if((Python_EXECUTABLE AND NOT Python_EXECUTABLE STREQUAL _drdds_python_executable) OR
    (Python3_LIBRARY AND NOT Python3_LIBRARY STREQUAL _drdds_python_library) OR
    (Python_LIBRARY AND NOT Python_LIBRARY STREQUAL _drdds_python_library) OR
    (PYTHON_LIBRARY AND NOT PYTHON_LIBRARY STREQUAL _drdds_python_library) OR
    (Python3_INCLUDE_DIR AND NOT Python3_INCLUDE_DIR STREQUAL _drdds_python_include) OR
    (Python_INCLUDE_DIR AND NOT Python_INCLUDE_DIR STREQUAL _drdds_python_include) OR
    (PYTHON_INCLUDE_DIR AND NOT PYTHON_INCLUDE_DIR STREQUAL _drdds_python_include) OR
    (_drdds_python_numpy_include AND (
      (Python3_NumPy_INCLUDE_DIR AND NOT Python3_NumPy_INCLUDE_DIR STREQUAL _drdds_python_numpy_include) OR
      (Python_NumPy_INCLUDE_DIR AND NOT Python_NumPy_INCLUDE_DIR STREQUAL _drdds_python_numpy_include))) OR
    (DEFINED PYTHON_SOABI AND NOT PYTHON_SOABI STREQUAL _drdds_python_soabi))
  return()
endif()

set(Python3_EXECUTABLE "${_drdds_python_executable}")
set(Python3_INCLUDE_DIR "${_drdds_python_include}")
set(Python3_LIBRARY "${_drdds_python_library}")
set(Python_EXECUTABLE "${_drdds_python_executable}")
set(Python_INCLUDE_DIR "${_drdds_python_include}")
set(Python_LIBRARY "${_drdds_python_library}")
if(_drdds_python_numpy_include)
  set(Python3_NumPy_INCLUDE_DIR "${_drdds_python_numpy_include}")
  set(Python_NumPy_INCLUDE_DIR "${_drdds_python_numpy_include}")
endif()
set(PYTHON_EXECUTABLE "${_drdds_python_executable}")
set(PYTHON_SOABI "${_drdds_python_soabi}")

set(Python3_FIND_STRATEGY LOCATION)
set(Python_FIND_STRATEGY LOCATION)
set(Python3_FIND_REGISTRY NEVER)
set(Python_FIND_REGISTRY NEVER)
set(_drdds_python_extra_ready TRUE)
set(PYTHONINTERP_FOUND TRUE)
set(PythonExtra_LIBRARIES "${_drdds_python_library}")
set(PythonExtra_INCLUDE_DIRS "${_drdds_python_includes}")
if(_drdds_python_numpy_include AND EXISTS "${_drdds_python_numpy_include}/numpy/numpyconfig.h")
  list(APPEND PythonExtra_INCLUDE_DIRS "${_drdds_python_numpy_include}")
  set(_numpy_h "${_drdds_python_numpy_include}/numpy/numpyconfig.h" CACHE FILEPATH "Path to numpyconfig.h" FORCE)
else()
  unset(_numpy_h CACHE)
endif()
set(PythonExtra_EXTENSION_EXTENSION ".so")
string(REGEX REPLACE "[.]so$" "" PythonExtra_EXTENSION_SUFFIX "${_drdds_python_ext_suffix}")
find_package(python_cmake_module QUIET)
list(INSERT CMAKE_MODULE_PATH 0 "${CMAKE_CURRENT_LIST_DIR}/python")
if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.18 AND _drdds_python_extra_ready)
  find_package(Python3 QUIET COMPONENTS Interpreter Development OPTIONAL_COMPONENTS NumPy)
endif()
