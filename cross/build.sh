#!/usr/bin/env bash
# Cross-compile YouSplash for Windows (x86_64) from Linux, producing a portable
# folder (no installer) under dist/yousplash-win64.
#
# Pipeline:
#   0. Wipe previous outputs (inside the container, as root, so root-owned
#      leftovers from earlier runs cannot block the host user).
#   1. Compile the GLSL shaders to SPIR-V on the host (portable .spv).
#   2. Configure + build the .exe inside the cross container (MinGW + Wine).
#   3. Run windeployqt to collect the Qt runtime into dist/.
#   4. Drop the shaders next to the .exe.
#   5. Copy the licence texts (LGPLv3/GPLv3 for Qt, NOTICE) into dist/ so
#      every rebuilt zip stays LGPL-compliant without manual steps.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
IMAGE="localhost/yousplash-win-cross:latest"
BUILD="$ROOT/build-win"
DIST="$ROOT/dist/yousplash-win64"
HOST_UID="$(id -u)"
HOST_GID="$(id -g)"

# Under rootless podman the container's root maps to the host user, so chowning
# to uid/gid 0 inside the container yields host-owned files. Under a rootful
# engine (docker/sudo) we must chown to the real host uid/gid instead.
if [ "$(podman info --format '{{.Host.Security.Rootless}}' 2>/dev/null)" = "true" ]; then
  CHOWN_SPEC="0:0"
else
  CHOWN_SPEC="$HOST_UID:$HOST_GID"
fi

SHADERS=(
  tex.vert tex.frag overlay.vert overlay.frag
  marker.vert marker.frag gizmo.vert gizmo.frag
  line.vert line.frag sphere.vert sphere.frag
  splat.vert splat.frag splat_init.comp splat_sort.comp
)

# The container runs as root and writes root-owned files on the bind mount.
# Restore host ownership even on failure so the next run can clean up.
fix_owner() {
  podman run --rm -v "$ROOT:/src:rw" "$IMAGE" \
    chown -R "$CHOWN_SPEC" /src/dist /src/build-win 2>/dev/null || true
}
trap fix_owner EXIT

if ! podman image exists "$IMAGE"; then
  echo "==> Building cross image $IMAGE (first run, ~2 GB)"
  podman build -t yousplash-win-cross -f "$HERE/Dockerfile" "$HERE"
fi

echo "==> [0/5] Cleaning previous outputs (container root)"
podman run --rm -v "$ROOT:/src:rw" "$IMAGE" bash -lc \
  'rm -rf /src/build-win /src/dist'

echo "==> [1/5] Compiling shaders to SPIR-V (host)"
mkdir -p "$BUILD/shaders"
for s in "${SHADERS[@]}"; do
  glslangValidator -V "$ROOT/shaders/$s" -o "$BUILD/shaders/$s.spv"
done

echo "==> [2/5] Building yousplash.exe (container: MinGW + Wine)"
podman run --rm \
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

echo "==> [3/5] windeployqt -> $DIST"
mkdir -p "$DIST"
cp "$BUILD/yousplash.exe" "$DIST/yousplash.exe"
podman run --rm \
  -v "$ROOT:/src:rw" \
  -e WINEPREFIX=/tmp/wine-deploy \
  "$IMAGE" bash -lc '
    set -e
    cd /src
    windeployqt --release --no-translations \
      --dir dist/yousplash-win64 \
      build-win/yousplash.exe
  '

echo "==> [4/5] Bundling shaders"
mkdir -p "$DIST/shaders"
cp "$BUILD/shaders/"*.spv "$DIST/shaders/"

echo "==> [5/5] Bundling licence texts (Qt LGPLv3) + fixing ownership"
# The Windows folder redistributes Qt DLLs (LGPLv3) next to the .exe, so the
# release must carry the GPL/LGPL texts and a prominent NOTICE. cp fails the
# build (set -e) if any of these vendored files goes missing.
mkdir -p "$DIST/licenses"
cp "$ROOT/LICENSE" "$DIST/licenses/LICENSE"
cp "$ROOT/NOTICE" "$DIST/NOTICE"
cp "$ROOT/THIRD-PARTY.md" "$DIST/licenses/THIRD-PARTY.md"
cp "$ROOT/licenses/GPL-3.0.txt" "$ROOT/licenses/LGPL-3.0.txt" "$DIST/licenses/"
fix_owner

echo
echo "Done. Portable app: $DIST"
ls -1 "$DIST" | head -40