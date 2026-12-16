# YouSplash

Project site: https://fsvieira.github.io/YouSplash/

YouSplash is an experimental 3D art playground focused on the hands-on
experience of creating. Paint, sculpt and shape freely, get as messy as
you want, and enjoy a familiar, tactile creative process inspired by
traditional painting and sculpting.

There is no mesh to model, no scene to assemble, and no right way to
begin: just a brush, a space to work in, and material that responds as
you lay it down. Build up colour stroke by stroke, layer paint over
paint, push it down, smooth it out, scrape some away and start again.
Move around your work as it grows, see it take shape from every angle,
and let happy accidents and mistakes steer the piece somewhere new.

It is made for sketching ideas in volume, playing with colour and
texture, and rediscovering the pleasure of making something directly
with your hand — immediate, imperfect and alive.

## Highlights

- **Brush with optional glue mode** — paint freely onto the camera plane,
  or switch on glue so a stroke snaps onto the surface you already painted
  instead of floating in front of it.
- **Four tools** — Brush, Flatten, Smooth and Eraser for shaping existing
  paint without adding or removing splats unintentionally.
- **Layers** — keep independent paint layers (add, hide, reorder, rename);
  only the active layer receives new strokes.
- **`.yousplash` projects** — save and reopen everything: layers, splats,
  camera, and tool settings (**Ctrl+O / Ctrl+S / Ctrl+Shift+S**).
- **PLY export** — export the visible layers as a standard binary 3DGS PLY
  for external Gaussian-splat viewers.
- **Portable builds** — a self-contained Windows folder/zip (`yousplash.exe`,
  the Qt runtime, pre-compiled shaders) and a Linux AppImage, published
  together in each GitHub Release (see below).

## Build & run

### Requirements

| Requirement | Notes |
|---|---|
| CMake ≥ 3.24, Ninja, a C++20 compiler | |
| Qt 6 development files | Modules `Gui`, `Widgets` **and** `Svg`, plus `lrelease` (Qt6 LinguistTools) — CMake fails without it |
| Vulkan development files + loader/ICD | e.g. Mesa `lvp`/lavapipe or a hardware driver |
| `glslangValidator` | `glslang-tools`, compiles the GLSL shaders to SPIR-V |

On Debian/Ubuntu:

```bash
sudo apt install qt6-base-dev qt6-svg-dev qttools6-dev-tools libvulkan-dev glslang-tools
```

(On Debian the Svg dev package is named `libqt6svg6-dev` instead.)

### Linux (native)

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build
./build/yousplash
```

Requires a running X11/Wayland session and a Vulkan ICD.

### Linux (AppImage)

Release builds ship `yousplash-<version>-linux-x86_64.AppImage` in the GitHub
Release. It bundles the Qt runtime and the pre-compiled shaders, but not the
Vulkan loader/ICD — the target system must provide `libvulkan1` and a Vulkan
driver (e.g. Mesa, including the lavapipe software driver), plus an
X11/Wayland session.

```bash
chmod +x yousplash-<version>-linux-x86_64.AppImage
./yousplash-<version>-linux-x86_64.AppImage
```

Where FUSE/`libfuse2` is unavailable (common in containers), run it with
`--appimage-extract-and-run` instead. To build the AppImage locally, see
[`packaging/README.md`](packaging/README.md).

### Windows (portable, cross-compiled from Linux)

Produces `dist/yousplash-win64/` with `yousplash.exe`, the Qt6 runtime, the
pre-compiled shaders, and the licence texts (`licenses/`, `NOTICE`), plus
`dist/yousplash-<version>-windows-x64.zip` for releases. Needs `podman`
(default) or `docker` (`ENGINE=docker`) and `glslangValidator` on the host:

```bash
sudo apt install glslang-tools
./cross/build.sh
```

Ship the whole `dist/yousplash-win64/` folder (or the zip) to Windows and run
`yousplash.exe`. `vulkan-1.dll` is not bundled — it comes with the GPU driver
on any Vulkan-capable machine. See `cross/README.md` for details.

Each GitHub Release carries both artefacts —
`yousplash-<version>-windows-x64.zip` and
`yousplash-<version>-linux-x86_64.AppImage` — plus a `SHA256SUMS` file,
built by `.github/workflows/release.yml` on a `vX.Y.Z` tag push (a manual
`workflow_dispatch` run only uploads the artefacts, without publishing).

## Controls

English by default; switch to Portuguese via **Ficheiro → Translations →
Português** (labels below are the Portuguese ones).

- **Left mouse button** — use the active tool on the **active layer**.
  With the **Brush** (**Pincel**), paint splats: in **Modo cola → Com cola**
  (default) the stroke is committed on release and glued to the existing
  surface; in **Sem cola** paint is emitted live during the drag. **Flatten**
  (**Aplanar**) moves existing splats toward a local plane, **Smooth**
  (**Suavizar**) pulls them toward their neighbours' plane (**Preenchimento**
  > 0 also adds splats in sparse areas), and **Eraser** (**Borracha**) fades
  splats out (they are removed on release). Each tool page has **Tamanho**
  (brush size) plus its own Strength/Depth sliders.
- **Layers** (**Camadas**) — the right-column panel lists the layers: check
  the eye to show/hide, press **⌖** to toggle whether the layer is a glue hit
  surface (on by default), click a row to make it active, double-click the
  name to rename, and use **+ / − / ▲ / ▼** to add, remove, move up/down.
  Painting a hidden layer auto-shows it. **Ficheiro → Novo projecto**
  (**Ctrl+N**) resets to a single layer.
- **Ficheiro → Abrir… / Guardar / Guardar como…** — open, save, and save-as a
  `.yousplash` project with all layers, splats, camera/cursor, and
  tool/brush/render settings. The window title shows `*` while there are
  unsaved changes; opening another project, starting a new one, or closing
  the window with unsaved changes prompts to save first (a failed load
  leaves the current project untouched).
- **Ficheiro → Exportar PLY…** — export the visible layers' splats as a
  binary 3DGS PLY for external viewers; hidden layers are excluded and the
  project file is untouched. By default the colour is exported raw (pure
  colour + normals, for engines that apply their own lighting); an options
  dialog can bake neutral shading/AO into the colour for unlit viewers and
  compensate the splat alpha profile (on by default); the SuperSplat PLY
  orientation (−Y up) is applied automatically.
- **Right mouse button** — orbit the view (yaw/pitch) **around the global 3D
  cursor**. **Shift + right-drag** pans the view. There is no free-fly / FPS
  camera mode. Dragging the orientation gizmo (top-right corner) also orbits.
- **Mouse wheel** — dolly-zoom in/out (ignored mid-gesture, while painting or
  orbiting).
- **Q** — toggle the navigation sphere.
- **3D cursor** — the global cursor (disk) is the camera's orbit center; drag
  it to choose the point the view rotates around.
- **Palette** (**Cor**) — pick the splat color.
- **Tamanho** — brush size. **Dureza** — edge softness. **Alfa** — opacity.
- **Profundidade** — cloud depth: absolute half-thickness in brush-size units
  (0..100), independent of Tamanho.
- **Preenchimento** — splat radius = fill × tamanho (low = points, high = full
  stroke). **Densidade** — spray spacing / fuse. **Fluxo** — per-dab opacity.
- **Relevo** — per-dab surface-normal dome baked into each splat (0 = flat disk
  shading the mass face, >0 = rounded paint dab). Applies to new dabs only:
  moving it afterwards does not re-shade existing paint.
- **Modo cola** — **Sem cola** (live) / **Com cola** (classic glue, default).
  In glue mode the stroke depth field relaxes smoothly in empty space to
  the plane fitted through the existing contacts (or to the camera plane
  when there are no contacts) and glues to the existing surface near
  contacts, never behind the front mass. **Cola em profundidade** sets the glue reach
  (1.0 = neutral: higher keeps the volume near the surface longer) and
  **Diluição** controls how much new paint sinks into existing mass instead
  of growing the silhouette. Glue snaps to every visible layer with **⌖** on
  (hit surface) while still painting only on the active layer — e.g. turn
  **⌖** off on the active layer to glue onto another layer's surface.
- **Style presets** (**Pontos / Névoa / Aguarela / Sólido**) — apply a
  combination of the sliders above.
- **Renderização + Overlay** — render modes **Luz neutra / MatCap cor /
  MatCap sem cor / Sem luz** (icon buttons, default MatCap cor): Luz neutra
  is a fixed mid/solar reference for validating the final colour, the
  MatCaps validate structure/depth (with/without colour), and Sem luz
  always shows the true colour. There is no Light slider — every mode uses
  fixed shading constants; **Overlay ligado** with color and alpha;
  **Fundo** — **Preto / Branco** (white makes the splat translucency visible).

## Tests (gates)

The standalone CPU checks (no Qt, no Vulkan; each exits 0 on pass) are built
with the app. Run them all with:

```bash
cmake --build build
for g in build/*_gate; do "$g" || echo "FAILED: $g"; done
```

There are 19 gates (`project_gate`, `ply_export_gate`, the `splat_*_gate`
family covering the splat store, emission, glue, eraser, flatten, smooth,
layers, normals, shading (`splat_shading_gate`) and projection, plus
`tool_intent_gate` and `brush_executor_gate` for the intent/executor layer
and `trackball_gate` for the navigation sphere).
See `ARCH.md` §9 for what each one validates.

## Documentation

- [`ARCH.md`](ARCH.md) — technical details: rendering pipeline, data model,
  `.yousplash` file format, and PLY export.
- [`cross/README.md`](cross/README.md) — the Windows portable build.
- [`packaging/README.md`](packaging/README.md) — the Linux AppImage build.

## Known limits

Prototype limits, in short: no undo/redo, no selection/transform over splats,
a single global splat cap shared by all layers, and a dormant hover marker.
See `ARCH.md` §10 for the full list.

## License

MIT — see [`LICENSE`](LICENSE); the icons in `assets/icons/` are **CC0-1.0**
(public domain, see [`assets/icons/LICENSE`](assets/icons/LICENSE)). YouSplash
uses **Qt 6 under the LGPLv3**
(dynamically linked; on Windows the Qt DLLs ship as separate files so they
can be replaced/relinked). See [`THIRD-PARTY.md`](THIRD-PARTY.md) for the
exact Qt version shipped, the corresponding-source offer, and the full
licence texts in `licenses/`.
