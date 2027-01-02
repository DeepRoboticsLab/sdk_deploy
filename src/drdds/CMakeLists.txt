cmake_minimum_required(VERSION 3.5)
# Detect explicit -D overrides before project() changes their cache help.
# Keep a custom build tree on the direct path on later reconfigurations.
get_cmake_property(inputs CACHE_VARIABLES)
foreach(key IN LISTS inputs)
  get_property(help CACHE "${key}" PROPERTY HELPSTRING)
  if(help MATCHES "specified on the command line" AND
      NOT key MATCHES "^(BUILD_PLATFORM|CMAKE_INSTALL_PREFIX|S10_PIPELINE|S10_OVERLAP|DRDDS_FAST_BUILD)$")
    set(s10_custom_config TRUE CACHE INTERNAL "Configure ROS in the main project")
    break()
  endif()
endforeach()

# The outer native Make project has just probed this compiler. Import its
# actual result only in the private ROS sub-build of the same CMake run.
if(DEFINED S10_OUTER_DIR AND CMAKE_BINARY_DIR STREQUAL "${S10_OUTER_DIR}/ros"
    AND NOT CMAKE_TOOLCHAIN_FILE AND NOT DEFINED ENV{CXX}
    AND NOT DEFINED CMAKE_CXX_COMPILER AND NOT CMAKE_CROSSCOMPILING)
  include("${S10_OUTER_DIR}/CMakeFiles/${CMAKE_VERSION}/CMakeCXXCompiler.cmake" OPTIONAL)
endif()
project(drdds LANGUAGES CXX)

option(DRDDS_FAST_BUILD "Batch ROSIDL compilation and schedule independent generators" ON)
option(S10_OVERLAP "Schedule bundled SDK objects with ROSIDL" ON)
include(cmake/Pipeline.cmake)
if(s10_pipeline_active)
  return()
endif()
enable_language(C)

if(DEFINED S10_OUTER_DIR AND NOT DEFINED CMAKE_INSTALL_MESSAGE)
  # A full install emits hundreds of per-header progress lines through
  # colcon. Preserve the install manifest, diagnostics and all outputs.
  set(CMAKE_INSTALL_MESSAGE NEVER)
endif()

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(POLICY CMP0148)
  cmake_policy(SET CMP0148 OLD)
endif()

if(DRDDS_FAST_BUILD)
  include(cmake/PythonHints.cmake)
endif()
find_package(ament_cmake REQUIRED)
if(DEFINED S10_OUTER_DIR)
  include(cmake/Manifests.cmake)
endif()
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

file(GLOB_RECURSE MSG_FILES RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/msg" "msg/*.msg")
list(TRANSFORM MSG_FILES PREPEND "msg/")

file(GLOB_RECURSE SRV_FILES RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/srv" "srv/*.srv")
list(TRANSFORM SRV_FILES PREPEND "srv/")

if(DRDDS_FAST_BUILD AND CMAKE_VERSION VERSION_GREATER_EQUAL 3.16)
  include(cmake/PrepareRosidl.cmake)
endif()

# A bundled SDK can use otherwise idle slots in this same Make jobserver.
include(cmake/ScheduleSdk.cmake)
# The three Python extension modules wait for the same generated C library.
# Put its dependency chain in the Make queue before the typesupport backends.
if(DEFINED S10_OUTER_DIR AND TARGET s10_channels)
  add_custom_target(s10_bindings ALL)
endif()

if(DRDDS_FAST_BUILD AND DEFINED S10_OUTER_DIR)
  include(cmake/NativeRosidl.cmake)
endif()
rosidl_generate_interfaces(${PROJECT_NAME}
  ${MSG_FILES}
  ${SRV_FILES}
  DEPENDENCIES geometry_msgs std_msgs sensor_msgs
)
foreach(rule IN LISTS drdds_restore_rules)
  include("${rule}")
endforeach()

if(DRDDS_FAST_BUILD AND CMAKE_VERSION VERSION_GREATER_EQUAL 3.16)
  list(REMOVE_ITEM CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake/rosidl")
  if(DEFINED drdds_extensions)
    set(AMENT_EXTENSIONS_rosidl_generate_idl_interfaces "${drdds_extensions}")
    drdds_interface_rules()
    foreach(gen IN ITEMS rosidl_generator_type_description rosidl_generator_c rosidl_generator_cpp)
      if(TARGET drdds_make_${gen})
        if(gen STREQUAL "rosidl_generator_cpp")
          add_dependencies(drdds__cpp drdds_make_${gen})
        else()
          add_dependencies(drdds__${gen} drdds_make_${gen})
        endif()
        if(NOT gen STREQUAL "rosidl_generator_type_description")
          add_dependencies(drdds_make_${gen} drdds__rosidl_generator_type_description)
        endif()
      endif()
    endforeach()
    foreach(lang IN ITEMS c cpp)
      if(batch_${lang}_outputs AND NOT TARGET drdds_make_interfaces)
        drdds_add_batch(${lang})
      endif()
    endforeach()
  endif()
  if(TARGET s10_bindings AND TARGET drdds_make_py AND TARGET drdds__rosidl_generator_py)
    add_dependencies(s10_bindings drdds__rosidl_generator_py)
    # Leave the egg metadata for the spare slot alongside the three
    # extension modules instead of delaying their shared prerequisite.
    if(TARGET ament_cmake_python_build_drdds_egg)
      add_dependencies(ament_cmake_python_build_drdds_egg drdds__rosidl_generator_py)
    endif()
  endif()
  if(DEFINED drdds_python_dir)
    set(rosidl_generator_py_DIR "${drdds_python_dir}")
  endif()

  # Jazzy defines the same static names in different descriptions. Suffix
  # them with CMake's per-source unity ID. Time is referenced by multiple
  # messages and services. No exported symbols are changed.
  if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.20 AND "$ENV{ROS_DISTRO}" STREQUAL "jazzy")
    set(private_names msg_encoding srv_encoding toplevel_type_raw_source
      builtin_interfaces__msg__Time__TYPE_NAME builtin_interfaces__msg__Time__EXPECTED_HASH)
    foreach(file IN LISTS MSG_FILES)
      get_filename_component(name "${file}" NAME_WE)
      list(APPEND private_names "${PROJECT_NAME}__msg__${name}__TYPE_NAME" "${PROJECT_NAME}__msg__${name}__EXPECTED_HASH")
    endforeach()
    set(before "#define DRDDS_SUFFIX(name,id) name##id\n#define DRDDS_LOCAL(name,id) DRDDS_SUFFIX(name,id)\n")
    set(after "#undef DRDDS_LOCAL\n#undef DRDDS_SUFFIX\n")
    foreach(name IN LISTS private_names)
      string(APPEND before "#define ${name} DRDDS_LOCAL(${name},DRDDS_UNIT)\n")
      string(APPEND after "#undef ${name}\n")
    endforeach()
    set_target_properties(${PROJECT_NAME}__rosidl_generator_c PROPERTIES
      UNITY_BUILD_UNIQUE_ID DRDDS_UNIT
      UNITY_BUILD_CODE_BEFORE_INCLUDE "${before}"
      UNITY_BUILD_CODE_AFTER_INCLUDE "${after}")
  else()
    get_target_property(c_sources ${PROJECT_NAME}__rosidl_generator_c SOURCES)
    list(FILTER c_sources INCLUDE REGEX "__description[.]c$")
    if(c_sources)
      set_source_files_properties(${c_sources} PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON)
    endif()
  endif()

  # C++ introspection specializes a template for each message. Compile the
  # nested types before messages that instantiate those specializations.
  set(introspection ${PROJECT_NAME}__rosidl_typesupport_introspection_cpp)
  if(TARGET ${introspection})
    get_target_property(sources ${introspection} SOURCES)
    set(nested ${sources})
    list(FILTER nested INCLUDE REGEX "/(meta_type|joint_data(_cmd)?|[a-z_]+_value)__type_support[.]cpp$")
    if(nested)
      list(REMOVE_ITEM sources ${nested})
      set_property(TARGET ${introspection} PROPERTY SOURCES ${nested} ${sources})
    endif()
  endif()

  # Fast DDS repeats forward declarations for shared message fields. Limit
  # this diagnostic adjustment to the generated C++ unity includes.
  set(fastrtps ${PROJECT_NAME}__rosidl_typesupport_fastrtps_cpp)
  if(TARGET ${fastrtps} AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    set_target_properties(${fastrtps} PROPERTIES
      UNITY_BUILD_CODE_BEFORE_INCLUDE "#pragma GCC diagnostic push\n#pragma GCC diagnostic ignored \"-Wredundant-decls\""
      UNITY_BUILD_CODE_AFTER_INCLUDE "#pragma GCC diagnostic pop")
  endif()

  # Group only the generated libraries. Keep the Python extension modules,
  # shared libraries, ROSIDL install rules and exported targets independent.
  foreach(generator IN ITEMS
      rosidl_generator_c
      rosidl_generator_py
      rosidl_typesupport_c
      rosidl_typesupport_cpp
      rosidl_typesupport_fastrtps_c
      rosidl_typesupport_fastrtps_cpp
      rosidl_typesupport_introspection_c
      rosidl_typesupport_introspection_cpp)
    set(lib ${PROJECT_NAME}__${generator})
    if(TARGET ${lib})
      set_target_properties(${lib} PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 0)
      if(DEFINED S10_OUTER_DIR AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_C_COMPILER_ID STREQUAL "GNU")
        target_compile_options(${lib} PRIVATE -pipe)
      endif()
      # Type support is generated directly from IDL. Give Make a separate
      # prerequisite so it can schedule these commands during C compilation.
      # Leave the JSON -> C/C++ generator dependency chain untouched.
      string(REGEX MATCH "[^_]+$" lang "${generator}")
      if(generator MATCHES "^rosidl_typesupport_" AND TARGET drdds_make_interfaces AND batch_${lang}_outputs)
        add_dependencies(${lib} drdds_make_interfaces)
      elseif(generator MATCHES "^rosidl_typesupport_" AND TARGET drdds_batch_${lang})
        add_dependencies(${lib} drdds_batch_${lang})
      elseif(generator MATCHES "^rosidl_typesupport_" AND CMAKE_GENERATOR STREQUAL "Unix Makefiles")
        get_target_property(outputs ${lib} SOURCES)
        add_custom_target(${lib}_codegen DEPENDS ${outputs})
        add_dependencies(${lib} ${lib}_codegen)
      endif()
    endif()
  endforeach()
endif()

# Start SDK channel compilation as soon as the first generated headers
# are available. Let C interfaces run alongside C++ on the other workers.
if(TARGET s10_channels)
  set(header_target drdds__cpp)
  if(DEFINED S10_OUTER_DIR)
    # The combined generator checks every C++ header before completing.
    # Depend directly on it so channel compilation need not queue behind
    # unrelated C targets. Other generation paths still use the ROSIDL target.
    if(TARGET drdds_make_interfaces)
      add_dependencies(s10_channels drdds_make_interfaces)
    else()
      add_dependencies(s10_channels drdds__cpp)
    endif()
    # The outer build already has two busy workers. Let the C interface
    # library finish before queueing up the remaining type-support jobs.
    set(header_target drdds__rosidl_generator_c)
  endif()
  foreach(t IN ITEMS drdds_batch_c drdds_batch_cpp drdds__rs drdds__py drdds_make_py ament_cmake_python_build_drdds_egg)
    if(TARGET ${t})
      # The Python generator consumes the IDLs/headers, not the linked C
      # library. Keep link prerequisites on the compiled module itself.
      if(DEFINED S10_OUTER_DIR AND TARGET drdds_make_interfaces AND
          (t STREQUAL "drdds__py" OR t STREQUAL "drdds_make_py"))
        add_dependencies(${t} drdds_make_interfaces)
      else()
        add_dependencies(${t} ${header_target})
      endif()
    endif()
  endforeach()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()

