#!/usr/bin/env bash
# Shared shader-list derivation for the packaging scripts.
#
# The single source of truth for the shader set is the YOUSPLASH_SHADERS table
# in CMakeLists.txt (one "name;stage;source" entry per shader). Packaging must
# never copy that list: derive it from the table so the native, Windows and
# AppImage builds always ship exactly the same SPV set. Source this file and
# call yousplash_shader_files.

# Print the shader source filenames (one per line, e.g. "splat.vert") listed
# in the YOUSPLASH_SHADERS table of <root>/CMakeLists.txt.
yousplash_shader_files() { # <root>
  sed -n '/set(YOUSPLASH_SHADERS/,/^)/p' "$1/CMakeLists.txt" |
    sed -n 's|.*"[^";]*;[^";]*;.*/\([^"]*\)".*|\1|p'
}
