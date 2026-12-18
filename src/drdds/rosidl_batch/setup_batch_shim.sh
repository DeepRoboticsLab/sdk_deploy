#!/bin/bash
# Install the batch-generation wrapper over the rosidl generator entry points.
# Idempotent: original binaries are saved once as <gen>.orig and never overwritten.
# Restore anytime with: bash restore_generators.sh
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
mkdir -p /tmp/batch_shim
for g in rosidl_generator_type_description rosidl_generator_c rosidl_generator_cpp rosidl_generator_py rosidl_typesupport_c rosidl_typesupport_cpp rosidl_typesupport_fastrtps_c rosidl_typesupport_fastrtps_cpp rosidl_typesupport_introspection_c rosidl_typesupport_introspection_cpp; do
  f=/opt/ros/jazzy/lib/$g/$g
  if [ -f "$f" ] && [ ! -f "$f.orig" ]; then cp "$f" "$f.orig"; fi
  if [ -f "$f.orig" ]; then cp "$SCRIPT_DIR/gen_wrapper.py" "$f"; cp "$SCRIPT_DIR/batch_codegen.py" "$(dirname "$f")/"; chmod +x "$f"; echo "wrapped $g"; fi
done
