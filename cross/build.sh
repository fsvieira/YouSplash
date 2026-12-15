#!/usr/bin/env bash
# Cross-compile YouSplash for Windows (x86_64) from Linux, producing a portable
# folder (no installer) under dist/yousplash-win64 and its release zip
# dist/yousplash-<version>-windows-x64.zip (version from CMakeLists.txt).
#
# Container engine: $ENGINE (default: podman if present, else docker).
#   ENGINE=docker ./cross/build.sh
#
# Pipeline:
#   0. Wipe previous outputs (inside the container, as root, so root-owned
#      leftovers from earlier runs cannot block the host user). Only this
#      script's own outputs are removed: build-win/, dist/yousplash-win64/
#      and dist/yousplash-*-windows-x64.zip -- a Linux AppImage in dist/
#      built earlier must survive a Windows run.
#   1. Compile the GLSL shaders to SPIR-V on the host (portable .spv).
#   2. Configure + build the .exe inside the cross container (MinGW + Wine).
#   3. Run windeployqt to collect the Qt runtime into dist/.
#   4. Drop the shaders next to the .exe.
#   5. Copy the licence texts (LGPLv3/GPLv3 for Qt, NOTICE) into dist/ so
#      every rebuilt zip stays LGPL-compliant without manual steps.
#   6. Zip the folder as dist/yousplash-<version>-windows-x64.zip.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
BUILD="$ROOT/build-win"
DIST="$ROOT/dist/yousplash-win64"
HOST_UID="$(id -u)"
HOST_GID="$(id -g)"

# Container engine: explicit $ENGINE, else podman, else docker.
ENGINE="${ENGINE:-}"
if [ -z "$ENGINE" ]; then
  if command -v podman >/dev/null 2>&1; then
    ENGINE=podman
  elif command -v docker >/dev/null 2>&1; then
    ENGINE=docker
  else
    echo "error: no container engine found; install podman or docker, or set ENGINE=docker|podman" >&2
    exit 1
  fi
fi
case "$ENGINE" in
  podman|docker) ;;
  *) echo "error: unsupported ENGINE='$ENGINE' (expected podman or docker)" >&2; exit 1 ;;
esac

if [ "$ENGINE" = "podman" ]; then
  IMAGE="localhost/yousplash-win-cross:latest"
else
  IMAGE="yousplash-win-cross:latest"
fi

# App version: single source of truth is project(... VERSION ...) in CMakeLists.txt.
VERSION="$(sed -n 's/.*project(yousplash VERSION \([0-9][0-9.]*\).*/\1/p' "$ROOT/CMakeLists.txt" | head -n 1)"
if [ -z "$VERSION" ]; then
  echo "error: could not derive version from $ROOT/CMakeLists.txt" >&2
  exit 1
fi
ZIP="$ROOT/dist/yousplash-$VERSION-windows-x64.zip"

# Under rootless podman the container's root maps to the host user, so chowning
# to uid/gid 0 inside the container yields host-owned files. Under a rootful
# engine (docker/sudo) we must chown to the real host uid/gid instead.
CHOWN_SPEC="$HOST_UID:$HOST_GID"
if [ "$ENGINE" = "podman" ] && [ "$($ENGINE info --format '{{.Host.Security.Rootless}}' 2>/dev/null)" = "true" ]; then
  CHOWN_SPEC="0:0"
fi

# Shader set derived from the YOUSPLASH_SHADERS table in CMakeLists.txt (the
# single source of truth) -- never copy the list here.
# shellcheck disable=SC1091
source "$ROOT/packaging/shader-list.sh"
mapfile -t SHADERS < <(yousplash_shader_files "$ROOT")
if [ "${#SHADERS[@]}" -eq 0 ]; then
  echo "error: no shaders derived from YOUSPLASH_SHADERS in $ROOT/CMakeLists.txt" >&2
  exit 1
fi

# The container runs as root and writes root-owned files on the bind mount.
# Restore host ownership even on failure so the next run can clean up.
fix_owner() {
  "$ENGINE" run --rm -v "$ROOT:/src:rw" "$IMAGE" \
    chown -R "$CHOWN_SPEC" /src/dist/yousplash-win64 /src/build-win 2>/dev/null || true
}
trap fix_owner EXIT

if ! "$ENGINE" image inspect "$IMAGE" >/dev/null 2>&1; then
  echo "==> Building cross image $IMAGE (first run, ~2 GB)"
  "$ENGINE" build -t "$IMAGE" -f "$HERE/Dockerfile" "$HERE"
fi

echo "==> [0/6] Cleaning previous outputs (container root)"
"$ENGINE" run --rm -v "$ROOT:/src:rw" "$IMAGE" bash -lc \
  'rm -rf /src/build-win /src/dist/yousplash-win64; rm -f /src/dist/yousplash-*-windows-x64.zip'

echo "==> [1/6] Compiling shaders to SPIR-V (host)"
mkdir -p "$BUILD/shaders"
for s in "${SHADERS[@]}"; do
  glslangValidator -V "$ROOT/shaders/$s" -o "$BUILD/shaders/$s.spv"
done

echo "==> [2/6] Building yousplash.exe (container: MinGW + Wine)"
"$ENGINE" run --rm \
  -v "$ROOT:/src:rw" \
  -e WINEPREFIX=/tmp/wine-build \
  "$IMAGE" bash -lc '
    set -e
    cd /src
    qt-cmake -S . -B build-win -G Ninja \
      -DCMAKE_BUILD_TYPE=Release \
      -DYOUSPLASH_PORTABLE=ON \
      -DYOUSPLASH_SHADER_DIR_OVERRIDE="shaders" \
      -DVulkan_INCLUDE_DIR=/opt/vulkan/include \
      -DVulkan_LIBRARY=/opt/vulkan/lib/libvulkan.a
    cmake --build build-win --target yousplash
  '

echo "==> [3/6] windeployqt -> $DIST"
mkdir -p "$DIST"
cp "$BUILD/yousplash.exe" "$DIST/yousplash.exe"
"$ENGINE" run --rm \
  -v "$ROOT:/src:rw" \
  -e WINEPREFIX=/tmp/wine-deploy \
  "$IMAGE" bash -lc '
    set -e
    cd /src
    windeployqt --release --no-translations \
      --dir dist/yousplash-win64 \
      build-win/yousplash.exe
  '

echo "==> [4/6] Bundling shaders"
mkdir -p "$DIST/shaders"
cp "$BUILD/shaders/"*.spv "$DIST/shaders/"

echo "==> [5/6] Bundling licence texts (Qt LGPLv3) + fixing ownership"
# The Windows folder redistributes Qt DLLs (LGPLv3) next to the .exe, so the
# release must carry the GPL/LGPL texts and a prominent NOTICE. cp fails the
# build (set -e) if any of these vendored files goes missing.
# shellcheck disable=SC1091
source "$ROOT/packaging/bundle-licenses.sh"
bundle_licenses "$ROOT" "$DIST/licenses" "$DIST/NOTICE"
fix_owner

echo "==> [6/6] Zipping $ZIP"
rm -f "$ZIP"
if command -v zip >/dev/null 2>&1; then
  (cd "$ROOT/dist" && zip -r -q "$(basename "$ZIP")" yousplash-win64)
else
  python3 - "$ROOT/dist" "$ZIP" <<'PYEOF'
import os, sys, zipfile
dist, target = sys.argv[1], sys.argv[2]
with zipfile.ZipFile(target, "w", zipfile.ZIP_DEFLATED) as zf:
    for dirpath, _dirs, files in os.walk(os.path.join(dist, "yousplash-win64")):
        for name in files:
            full = os.path.join(dirpath, name)
            zf.write(full, os.path.relpath(full, dist))
PYEOF
fi

echo
echo "Done. Portable app: $DIST"
echo "Release zip: $ZIP"
ls -lh "$ZIP"
ls -1 "$DIST" | head -40