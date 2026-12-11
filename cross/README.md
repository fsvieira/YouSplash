# Cross-compile YouSplash for Windows from Linux (portable folder)

Produces `dist/yousplash-win64/` — a self-contained, no-install folder with
`yousplash.exe`, the Qt6 runtime, the `platforms/qwindows.dll` plugin, the
pre-compiled SPIR-V shaders in `shaders/`, and the licence texts in
`licenses/` plus a `NOTICE` at the folder root (required because the Qt
DLLs are redistributed under LGPLv3 — see `../THIRD-PARTY.md`; Qt is packed
dynamically as separate DLLs, never static-linked).

## Requirements (host)

- `podman` (default, rootless is fine) or `docker` — select with
  `ENGINE=docker ./cross/build.sh` (auto-detected otherwise)
- `glslangValidator` on the host (`sudo apt install glslang-tools`) — used to
  pre-compile the shaders to portable SPIR-V
- ~2 GB disk for the container image (stored under the container graph root)

The first run builds the cross image `yousplash-win-cross` from `Dockerfile`
(Ubuntu + MinGW 13.1 + Qt 6.12 official + Wine + Vulkan headers + glslang).

## Build

```bash
./cross/build.sh
```

Then ship the folder:

```
dist/yousplash-win64/
  yousplash.exe
  Qt6*.dll, libgcc_s_seh-1.dll, libstdc++-6.dll, libwinpthread-1.dll, ...
  platforms/qwindows.dll, imageformats/, iconengines/, styles/, tls/, ...
  shaders/*.spv
  NOTICE
  licenses/GPL-3.0.txt, licenses/LGPL-3.0.txt, licenses/LICENSE,
  licenses/THIRD-PARTY.md
```

## Runtime requirement on the target PC

`vulkan-1.dll` is **not** bundled (it is not redistributable here). It is
installed by the GPU driver on any Vulkan-capable Windows machine (NVIDIA /
AMD / Intel all ship it into `System32`). If the target somehow lacks it, the
app exits with `Failed to create Vulkan instance`.

## How it works / gotchas

- The app talks to Vulkan only through `QVulkanFunctions` (no direct linkage),
  so the cross build links an **empty** `libvulkan.a` — only the Vulkan
  **headers** are needed at compile time.
- `YOUSPLASH_PORTABLE` (CMake option, set by the script) makes the build:
  - skip the `glslangValidator` custom command (shaders are pre-built on the
    host, because a Linux glslang cannot run under the Wine-based ninja), and
  - resolve the shader dir relative to the executable
    (`QDir::setCurrent(applicationDirPath())`), and
  - drop the `VK_LAYER_KHRONOS_validation` layer so the target does not need
    the validation layer installed.
- `windeployqt` collects the Qt DLLs/plugins; it does **not** copy the exe, so
  the script copies `yousplash.exe` into the dist first.

## Rebuild cleanly

`./cross/build.sh` wipes `build-win/`, `dist/yousplash-win64/` and
`dist/yousplash-*-windows-x64.zip` at the start (only its own outputs — a
Linux AppImage in `dist/` is left alone) and restores host ownership at the
end (via a trap, so it also runs if a build step fails), so repeated runs need
no manual cleanup. It finishes by zipping the folder as
`dist/yousplash-<version>-windows-x64.zip` (version from `CMakeLists.txt`),
the asset published in the GitHub Release alongside the Linux AppImage.

If an interrupted run ever leaves files you cannot delete, wipe them through the
container:

```bash
podman run --rm -v "$PWD:/src:rw" yousplash-win-cross bash -lc 'rm -rf /src/build-win /src/dist/yousplash-win64'
```