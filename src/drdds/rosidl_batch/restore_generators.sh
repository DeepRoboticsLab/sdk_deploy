#!/bin/bash
# Restore the original upstream rosidl generator binaries.
for g in rosidl_generator_type_description rosidl_generator_c rosidl_generator_cpp rosidl_generator_py rosidl_typesupport_c rosidl_typesupport_cpp rosidl_typesupport_fastrtps_c rosidl_typesupport_fastrtps_cpp rosidl_typesupport_introspection_c rosidl_typesupport_introspection_cpp; do
  f=/opt/ros/jazzy/lib/$g/$g
  if [ -f "$f.orig" ]; then mv "$f.orig" "$f"; echo "restored $g"; fi
done
