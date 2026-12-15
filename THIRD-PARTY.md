# Third-party components

YouSplash's own code is MIT-licensed (see `LICENSE`). This file lists the
third-party components it uses or redistributes, and how each is licensed.

| Component | License | How it is used / redistributed |
|---|---|---|
| [Qt 6](https://doc.qt.io/qt-6/lgpl.html) — modules `Gui`, `Widgets`, `Svg` | LGPL-3.0-only (also available under GPLv3 / commercial) | Dynamically linked. On Linux it comes from the system. The Windows build ships the Qt DLLs (`Qt6*.dll`) as separate files via `windeployqt` — see the source offer below. |
| Vulkan loader / headers | Vulkan SDK license (not bundled) | Compile-time headers only; at runtime the system loader/ICD is used via `QVulkanFunctions`. `vulkan-1.dll` is **not** redistributed — it is provided by the GPU driver on Windows. |
| `glslangValidator` (glslang-tools) | Build tool (not bundled) | Used only at build time to compile the GLSL shaders to SPIR-V. No glslang code ships in any binary. |
| MinGW-w64 runtime (`libgcc_s_seh-1.dll`, `libstdc++-6.dll`, `libwinpthread-1.dll`) | GPLv3 with the GCC Runtime Library Exception (system libraries) | Collected into the Windows folder by `windeployqt`; replaceable DLLs like Qt. |
| Icons in `assets/icons/` | [CC0-1.0](assets/icons/LICENSE) (public-domain dedication by the author — the most permissive Creative Commons licence; no attribution required) | All 10 SVGs are embedded via `src/ui/icons.qrc`. See the audit note below. |

## Qt LGPLv3 notice and source offer

This program uses the Qt 6 library under the GNU Lesser General Public
License, version 3. The full license texts are vendored in
[`licenses/LGPL-3.0.txt`](licenses/LGPL-3.0.txt) and
[`licenses/GPL-3.0.txt`](licenses/GPL-3.0.txt), and are copied into every
release artefact by the shared packaging step
(`packaging/bundle-licenses.sh`, used by `cross/build.sh` for Windows and
`packaging/linux/build-appimage.sh` for the AppImage), together with
`NOTICE` and `LICENSE`.

- **Exact version shipped (Windows):** Qt **6.12.0**, as pinned by the
  `docker.io/dalogik/qt-docker:qt6.12.0-win64-mingw` base image in
  `cross/Dockerfile`. (Linux builds use the system Qt 6 packages.)
- **No modifications:** the shipped Qt binaries are unmodified upstream
  Qt 6.12.0 builds; YouSplash applies no patches to Qt.
- **Corresponding source offer:** the complete corresponding source of the
  Qt 6.12.0 libraries shipped in a release is the unmodified Qt 6.12.0
  source published by the Qt Project in its official archive for version
  6.12.0 (`https://download.qt.io/archive/qt/6.12/6.12.0/`, see also
  <https://www.qt.io/download-open-source>). In addition, the YouSplash
  maintainer will provide a copy of that exact Qt source on request
  (open an issue on the repository, stating the YouSplash release version);
  this offer is valid for at least three years after the corresponding
  release. Because Qt is linked dynamically and shipped as separate DLLs,
  you may replace the bundled Qt DLLs with a modified build and relink
  YouSplash against it; no part of this package restricts that right, and you
  may reverse-engineer YouSplash as needed to debug the replacement
  (LGPLv3 §4). Relinking against a modified Qt requires the Qt headers
  and import libraries from the offer above, used with YouSplash's own
  source (MIT) under `cross/build.sh` / `CMakeLists.txt`.

## Icons audit

`assets/icons/*.svg` (10 files, all embedded in the app) were audited for
provenance before publication: none contains author/creator metadata, XML
comments, embedded `id`s from an editor, or licence/attribution text, and
the files share a consistent hand-drawn style (same palette and stroke
widths across all files, e.g. `brush.svg`, `eraser.svg`, `flatten.svg`,
`smooth.svg`). No third-party icon set (Lucide, Feather, …) could be
identified in them, so the author dedicated all of them to the public
domain under **CC0-1.0** (see [`assets/icons/LICENSE`](assets/icons/LICENSE)):
use, copy, modify and redistribute — including commercially — with no
attribution required. If any icon is later found to be third-party, its
licence must be recorded here and in `NOTICE`.
