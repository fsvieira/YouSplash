# Linux AppImage packaging

The Linux release artefact is a single AppImage,
`yousplash-<version>-linux-x86_64.AppImage` (version from `CMakeLists.txt`),
built by `packaging/linux/build-appimage.sh`. In CI (`.github/workflows/release.yml`,
`ubuntu-22.04`) it is published in the same GitHub Release as the Windows zip.

## Inputs

- `packaging/icons/yousplash.png` — 512×512 application icon (the committed
  master; there is no SVG source). Also embedded in the app via
  `src/ui/icons.qrc` for the window icon.
- `packaging/yousplash.desktop` — desktop entry (`Icon=yousplash`, matching
  the `yousplash` executable basename).
- Host tools: CMake, Ninja, `glslangValidator`, Qt 6 dev files with
  `qmake6`/`qmake` on `PATH`. `linuxdeploy` and its Qt plugin are downloaded
  at a pinned version into `.cache/linuxdeploy/` (override with
  `LINUXDEPLOY_APPIMAGE` / `LINUXDEPLOY_PLUGIN_QT_APPIMAGE`).

## Build

```bash
sudo apt install cmake ninja-build glslang-tools qt6-base-dev libqt6svg6-dev qttools6-dev-tools libvulkan-dev desktop-file-utils
./packaging/linux/build-appimage.sh
```

Output: `dist/yousplash-<version>-linux-x86_64.AppImage` (the staged
`AppDir/` and `build-linux/` trees are left in place for inspection and are
git-ignored). The script cleans only its own outputs, so a Windows zip
already in `dist/` survives a Linux build, and vice versa.

## AppDir layout highlights

- `usr/bin/yousplash` plus the bundled Qt runtime.
- `usr/bin/shaders/*.spv` — pre-compiled SPIR-V, resolved relative to the
  executable (portable build mode); this path is load-bearing.
- `usr/share/doc/yousplash/` — `LICENSE`, `NOTICE`, `THIRD-PARTY.md` and the
  GPL/LGPL texts (Qt LGPL redistribution duties).
- No Vulkan loader is bundled: `libvulkan` (loader + ICD, e.g. Mesa) is
  provided by the target system, same policy as `vulkan-1.dll` on Windows.

## Running without FUSE

In containers or on systems without FUSE/`libfuse2`:

```bash
./yousplash-<version>-linux-x86_64.AppImage --appimage-extract-and-run
```

Requires an X11/Wayland session and a Vulkan ICD (`libvulkan1` plus a driver
such as Mesa lavapipe or a hardware driver).
