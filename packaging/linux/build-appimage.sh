#!/usr/bin/env bash
# Build the Linux AppImage for YouSplash (x86_64), mirroring cross/build.sh.
#
# Pipeline:
#   0. Clean only this script's own outputs: build-linux/, AppDir/ and the
#      versioned AppImage under dist/ (a Windows zip in dist/ must survive).
#   1. Compile the GLSL shaders to SPIR-V on the host into
#      build-linux/shaders/*.spv (portable mode skips the CMake custom
#      command, so these must exist before configure -- same as cross step 1).
#   2. Configure + build the `yousplash` target in portable mode (shaders
#      resolved relative to the executable, no Vulkan validation layer).
#   3. Stage an AppDir with linuxdeploy (+ Qt plugin).
#   4. Copy the pre-built shaders next to the binary in the AppDir
#      (AppDir/usr/bin/shaders/ -- the portable shader lookup is relative to
#      the executable, so this path is load-bearing) and the licence texts
#      into AppDir/usr/share/doc/yousplash/ (Qt LGPL redistribution duties,
#      same as cross/build.sh step 5). The Vulkan loader must not be bundled
#      (system-provided, same policy as vulkan-1.dll on Windows).
#   5. Pack the AppImage with linuxdeploy -o appimage and rename it to the
#      deterministic dist/yousplash-<version>-linux-x86_64.AppImage.
#
# Requirements: cmake, ninja, glslangValidator, Qt 6 dev files (incl.
#   qmake6/qmake on PATH for the linuxdeploy Qt plugin). linuxdeploy and its
#   Qt plugin are downloaded (pinned releases; the two repos tag
#   independently, hence two version variables) into
#   $LINUXDEPLOY_DIR (default .cache/linuxdeploy/) and run with
# --appimage-extract-and-run so no FUSE is needed. Override the downloads
# with $LINUXDEPLOY_APPIMAGE / $LINUXDEPLOY_PLUGIN_QT_APPIMAGE.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
SRC="$ROOT"
BUILD="$ROOT/build-linux"
APPDIR="$ROOT/AppDir"
DIST="$ROOT/dist"

# Tool version pins: packaging/versions.env is the source of truth (explicit
# environment variables still win, e.g. from CI).
_preset_linuxdeploy="${LINUXDEPLOY_VERSION:-}"
_preset_linuxdeploy_plugin_qt="${LINUXDEPLOY_PLUGIN_QT_VERSION:-}"
# shellcheck disable=SC1091
source "$ROOT/packaging/versions.env"
LINUXDEPLOY_VERSION="${_preset_linuxdeploy:-$LINUXDEPLOY_VERSION}"
LINUXDEPLOY_PLUGIN_QT_VERSION="${_preset_linuxdeploy_plugin_qt:-$LINUXDEPLOY_PLUGIN_QT_VERSION}"
unset _preset_linuxdeploy _preset_linuxdeploy_plugin_qt
TOOLS="${LINUXDEPLOY_DIR:-$ROOT/.cache/linuxdeploy}"
LINUXDEPLOY="$TOOLS/linuxdeploy-x86_64.AppImage"
LINUXDEPLOY_QT="$TOOLS/linuxdeploy-plugin-qt-x86_64.AppImage"

# App version: single source of truth is project(... VERSION ...) in CMakeLists.txt.
VERSION="$(sed -n 's/.*project(yousplash VERSION \([0-9][0-9.]*\).*/\1/p' "$ROOT/CMakeLists.txt" | head -n 1)"
if [ -z "$VERSION" ]; then
  echo "error: could not derive version from $ROOT/CMakeLists.txt" >&2
  exit 1
fi
APPIMAGE_NAME="yousplash-$VERSION-linux-x86_64.AppImage"
APPIMAGE="$DIST/$APPIMAGE_NAME"

for tool in cmake ninja glslangValidator; do
  if ! command -v "$tool" >/dev/null 2>&1; then
    echo "error: '$tool' not found on PATH. Install build tools, e.g.:" >&2
    echo "  sudo apt install cmake ninja-build glslang-tools qt6-base-dev libqt6svg6-dev qttools6-dev-tools libvulkan-dev" >&2
    exit 1
  fi
done

# The linuxdeploy Qt plugin needs qmake: put its directory on PATH and pin
# $QMAKE explicitly (apt ships qmake6, install-qt-action ships qmake).
QMAKE_BIN="$(command -v qmake6 || command -v qmake || true)"
export QMAKE="${QMAKE:-$QMAKE_BIN}"
if [ -n "$QMAKE_BIN" ]; then
  export PATH="$(dirname "$QMAKE_BIN"):$PATH"
fi

echo "==> [0/5] Cleaning previous outputs (build-linux/, AppDir/, $APPIMAGE_NAME)"
rm -rf "$BUILD" "$APPDIR"
mkdir -p "$DIST"
rm -f "$APPIMAGE"

echo "==> [1/5] Compiling shaders to SPIR-V (host) -> $BUILD/shaders"
mkdir -p "$BUILD/shaders"
# Shader set derived from the YOUSPLASH_SHADERS table in CMakeLists.txt (the
# single source of truth) -- never glob shaders/, which would ship orphans.
# shellcheck disable=SC1091
source "$ROOT/packaging/shader-list.sh"
mapfile -t shader_files < <(yousplash_shader_files "$ROOT")
if [ "${#shader_files[@]}" -eq 0 ]; then
  echo "error: no shaders derived from YOUSPLASH_SHADERS in $ROOT/CMakeLists.txt" >&2
  exit 1
fi
for s in "${shader_files[@]}"; do
  glslangValidator -V "$SRC/shaders/$s" -o "$BUILD/shaders/$s.spv"
done

echo "==> [2/5] Configuring + building yousplash (portable, Release)"
cmake -S "$SRC" -B "$BUILD" -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DYOUSPLASH_PORTABLE=ON \
  -DYOUSPLASH_SHADER_DIR_OVERRIDE=shaders \
  -DCMAKE_INSTALL_RPATH='$ORIGIN/lib'
cmake --build "$BUILD" --target yousplash

# --- linuxdeploy tooling (pinned downloads, cached under $TOOLS) ----------
mkdir -p "$TOOLS"
download() { # download <url> <dest>
  if [ ! -x "$2" ]; then
    echo "==> Fetching $1"
    if command -v curl >/dev/null 2>&1; then
      curl -fL --retry 3 -o "$2" "$1"
    else
      wget -O "$2" "$1"
    fi
    chmod +x "$2"
  fi
}
if [ -n "${LINUXDEPLOY_APPIMAGE:-}" ]; then
  LINUXDEPLOY="$LINUXDEPLOY_APPIMAGE"
else
  download "https://github.com/linuxdeploy/linuxdeploy/releases/download/$LINUXDEPLOY_VERSION/linuxdeploy-x86_64.AppImage" "$LINUXDEPLOY"
fi
if [ -n "${LINUXDEPLOY_PLUGIN_QT_APPIMAGE:-}" ]; then
  LINUXDEPLOY_QT="$LINUXDEPLOY_PLUGIN_QT_APPIMAGE"
else
  download "https://github.com/linuxdeploy/linuxdeploy-plugin-qt/releases/download/$LINUXDEPLOY_PLUGIN_QT_VERSION/linuxdeploy-plugin-qt-x86_64.AppImage" "$LINUXDEPLOY_QT"
fi

# linuxdeploy looks for the Qt plugin next to itself and on $PATH. Provide
# both: keep the plugin AppImage beside linuxdeploy, and a PATH shim named
# linuxdeploy-plugin-qt that runs it with --appimage-extract-and-run (no
# FUSE required, e.g. in containers/CI).
PLUGIN_BIN="$TOOLS/plugin-bin"
mkdir -p "$PLUGIN_BIN"
if [ "$LINUXDEPLOY_QT" != "$TOOLS/linuxdeploy-plugin-qt-x86_64.AppImage" ]; then
  ln -sf "$LINUXDEPLOY_QT" "$TOOLS/linuxdeploy-plugin-qt-x86_64.AppImage"
fi
cat > "$PLUGIN_BIN/linuxdeploy-plugin-qt" <<EOF
#!/bin/sh
exec "$LINUXDEPLOY_QT" --appimage-extract-and-run "\$@"
EOF
chmod +x "$PLUGIN_BIN/linuxdeploy-plugin-qt"
export PATH="$PLUGIN_BIN:$PATH"

run_linuxdeploy() { # extra args after --
  "$LINUXDEPLOY" --appimage-extract-and-run \
    --appdir "$APPDIR" \
    -e "$BUILD/yousplash" \
    -d "$ROOT/packaging/yousplash.desktop" \
    -i "$ROOT/packaging/icons/yousplash.png" \
    -p qt "$@"
}

echo "==> [3/5] Staging AppDir with linuxdeploy (Qt plugin)"
(cd "$ROOT" && run_linuxdeploy)

echo "==> [4/5] Bundling shaders + licence texts into AppDir"
mkdir -p "$APPDIR/usr/bin/shaders"
cp "$BUILD"/shaders/*.spv "$APPDIR/usr/bin/shaders/"
# shellcheck disable=SC1091
source "$ROOT/packaging/bundle-licenses.sh"
bundle_licenses "$ROOT" "$APPDIR/usr/share/doc/yousplash/licenses" \
  "$APPDIR/usr/share/doc/yousplash/NOTICE"

# The Vulkan loader is system-provided (see above): drop any copy linuxdeploy
# collected, then fail loudly if anything Vulkan-shaped is still bundled.
if find "$APPDIR" -iname 'libvulkan*' -print -quit | grep -q .; then
  echo "==> Removing bundled Vulkan loader from AppDir (system-provided at runtime):"
  find "$APPDIR" -iname 'libvulkan*' -print -delete
fi
if [ -n "$(find "$APPDIR" -iname '*vulkan*' -print -quit)" ]; then
  echo "error: Vulkan artefacts would be bundled in the AppImage:" >&2
  find "$APPDIR" -iname '*vulkan*' >&2
  exit 1
fi

echo "==> [5/5] Packing $APPIMAGE_NAME"
before_list="$(mktemp)"
find "$ROOT" -maxdepth 1 -name '*.AppImage' -print | sort > "$before_list"
(cd "$ROOT" && run_linuxdeploy -o appimage)
emitted="$(find "$ROOT" -maxdepth 1 -name '*.AppImage' -print | sort | grep -vxFf "$before_list" | head -n 1 || true)"
rm -f "$before_list"
if [ -z "$emitted" ] || [ ! -f "$emitted" ]; then
  echo "error: linuxdeploy did not emit an AppImage in $ROOT" >&2
  exit 1
fi
mv "$emitted" "$APPIMAGE"
chmod +x "$APPIMAGE"

echo
echo "Done. AppImage: $APPIMAGE"
ls -lh "$APPIMAGE"
