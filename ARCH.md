# ARCH — Technical Documentation (YouSplash-3)

> 3D painting by **persistent splats** (3DGS — Gaussian Splatting) emitted in **screen space** (2D, always under the cursor). The render is a **tile-based** rasterizer (EWA → 2D, global back-to-front sort, alpha-blend, no depth buffer). No mesh, no rendered SDF, no ray-marching.
>
> **Hidden SDF oracle.** Splats get normals/AO from splat of a `SdfVolume` **dedicated and never rendered** (`m_splatSdf` + `splatoracle::sample`): each emitter stamps the footprint (1:1, extruded ±`halfThick`) **before** the per-splat cycle, and the normal/AO become the SDF gradient where there is mass nearby. So a solid cube shows distinct faces, without a raymarched surface appearing.

---

## 1. Overview

The painting brush is **Splat** (`Tool::Splat`) with a toggleable glue mode:

- **Glue mode (default: classic)** — the stroke is rasterized into a 2D mask during the drag; on release the entire region becomes **one** cloud of splats whose depth follows a field built from **pre-stroke** contacts under the brush (camera plane as prior). Two algorithms share the contacts/sampling/placement: **classic** (variational `DepthField`) and **film** (`TapeField` geodesic propagation over the mask from dense seed zones, §5.2). Where there is no contact, the field stays on the camera plane.
- **No-glue mode** — **live 3D emission** during the drag (press + each move), no 2D canvas and no commit on release. Each stamp builds a synthetic footprint (disk) and calls `emitSplatCloud`.

Color lives per splat (not per voxel) and survives orbit (model space).

The modifier tools — **Flatten** (`Tool::Flatten`), **Smooth** (`Tool::Smooth`) and **Eraser** (`Tool::Erase`) — share the Glue two-phase shape: during the drag they only paint a translucent-blue region on the Canvas (with a solid dark-blue outline, see §5.4); on release the effect is applied **once** to the whole region, selected by screen projection + distance behind the visible front. No undo/redo and no exact occlusion (no depth buffer) — like the remaining tools.

All tools speak a Qt-free **intent layer** (`src/tool_intent.hpp`): at press, the window freezes a `PaintIntent`/`ModifierIntent` (logical Size, absolute Depth, color, hardness, Density/Fill/Flow/Relief, glue choice — no world units), and the executor (`PlaneRenderer`) translates it at commit — splat scale, count, half-thickness, footprint erosion — ignoring its live settings members for the rest of the stroke, so mid-drag slider changes apply from the next stroke. Translations can change later without touching tools/UI.

---

## 2. Stack and dependencies

| Layer      | Technology                                                        |
|------------|-------------------------------------------------------------------|
| Language   | C++20 (no extensions)                                             |
| Build      | CMake ≥ 3.24 + Ninja                                              |
| UI         | Qt6 (`Gui`, `Widgets`, `Svg`)                                     |
| GPU        | Vulkan (loader + ICD; `QVulkanWindow`/`QVulkanWindowRenderer`)    |
| Shaders    | GLSL 450 → SPIR-V via `glslangValidator`                          |

**Build:**

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build
```

**Execution:** `./build/yousplash` (requires X11/Wayland session + Vulkan ICD, e.g. Mesa `lvp`/lavapipe).

---

## 3. File structure

```text
CMakeLists.txt                 build + validation gates
shaders/                       GLSL 450
  splat.vert/.frag             3DGS: EWA projection, 2D gaussian, alpha (instanced)
  splat_init.comp              view-space depth + per-splat index
  splat_sort.comp              global bitonic sort back-to-front
  tex.vert/.frag               textured quad of active stroke (Glue 2D preview)
  overlay.vert/.frag           fullscreen contrast overlay
  marker.vert/.frag            2D cursor disk (hover, dormant)
  gizmo.vert/.frag             orientation gizmo (3 axes + center)
  line.vert/.frag              2D lines in device px (brush preview + guide)
  sphere.vert/.frag            translucent navigation sphere
src/
  main.cpp                     QApplication + UI assembly (ToolStrip|view|Panel)
  main_window.hpp/.cpp         Vulkan window + renderer + input (app core)
  splat.hpp                    struct Splat + covariance(quat,scale) + combineSplats
  splat_config.hpp             splat constants (cell, cap, tile, flat, defaults)
  splat_volume.hpp/.cpp        SplatVolume: spatial buckets, emitSeeds, dirty, bounds, removeCulled
  tool_intent.hpp              Qt-free press-frozen tool intent (PaintIntent/ModifierIntent, no world units)
  splat_modifier.hpp           Qt-free two-phase modifier core (EDT weight, front raster, behind-front bands)
  splat_smooth.hpp             Qt-free Smooth core (neighbour grid + densify)
  splat_glue.hpp               Qt-free Glue core (projection, sampling, DepthField + TapeField film)
  splat_oracle.hpp             per-splat oracle (normal/AO from hidden SDF)
  sdf.hpp/.cpp                 SDF math (capsule, gradient) — oracle core
  sdf_config.hpp               shared SDF constants (voxel, halo, kEmpty)
  sdf_volume.hpp/.cpp          SdfVolume: bricks, stampRegion, sampleDist/Grad (oracle)
  mask.hpp                     raster→contour + signed EDT (used by Glue)
  canvas.hpp/.cpp              active stroke 2D raster (RGBA8, premultiplied)
  spray.hpp                    Qt-free spray generator (emitter footprints)
  projection.hpp               projection/unprojection helpers
  orientation_gizmo.hpp/.cpp   translucent Qt gizmo in corner
  ui/                          ToolStrip, ContextPanel, SliderRow (label+slider+numeric spinbox), PaletteWidget, CollapsibleSection
tests/
  splat_volume_gate.cpp        splat store (cap, buckets/dirty, AABB, determinism)
  splat_covariance_gate.cpp    covariance Σ(quat,scale) + combineSplats
  splat_spray_gate.cpp         spray reused (anti-blob, 1:1 radius, emission)
  splat_project_gate.cpp       EWA projection (CPU ref.) center+covariance → screen
  splat_frame_gate.cpp         splatLocalFrame + gatherInRadius
  splat_glue_gate.cpp          Glue: projection round-trip + Sheet + DepthField + TapeField film/bridge
  splat_seed_gate.cpp          advancing seed (determinism)
  splat_cover_gate.cpp         Fill+Flow+Density → coverage
  splat_normal_gate.cpp        normals + relief cap per dab
  splat_sdf_oracle_gate.cpp    hidden SDF oracle (normals/AO + cube regression)
  tool_intent_gate.cpp         Intent helpers: Depth independence/migration, visual factor, footprint compensation
  splat_modifier_gate.cpp      Modifier core: EDT weight, front raster at a step, carve scenario
  splat_erase_gate.cpp         Eraser: behind-front band + one-shot cut + removeCulled (AABB)
  sdf_region_gate.cpp          stampRegion (oracle core) extrude 1:1
```

---

## 4. Data model — splats

### 4.1 The splat (`src/splat.hpp`)

Anisotropic + diffuse RGB + **surface normal** + **baked AO** + **baked relief**, no SH: `pos(3) + scale(3) + quat(4) + rgb(3) + opacity(1) + falloff(1) + normal(3) + ao(1) + relief(1)` = 20 floats. The covariance `Σ = R·diag(scale²)·Rᵀ` is derived from the quat; `combineSplats` re-packs the combined covariance (parallel axis theorem) via a symmetric 3×3 Jacobi solver, the combined normal (opacity/volume-weighted average, re-normalized) and the AO and relief (weighted averages).

### 4.2 Source of truth (`src/splat_volume.hpp/.cpp`, Qt-free)

`SplatVolume` with spatial buckets by hash (`packCellKey`, 21 bits/axis), `emitSeeds`, `dirtyCells`, dynamic AABB, `clear`, `gatherInRadius`, `captureBaseSizes`. `splat_config.hpp` centralizes the constants (cell, cap, tile, max splats/tile, flat, slider defaults).

**Layers (`src/splat_layers.hpp/.cpp`, Qt-free).** `SplatLayers` holds an ordered list of `SplatLayer` — each with its own `SplatVolume` (layer source of truth) and its own `SdfVolume` (hidden per-layer oracle, see 4.4) — plus a single **composite mirror** that the device buffer loads. `composite()` is the concatenation of splats from **visible** layers, in storage order, with the **active layer forced to the end**; order does not affect render (the global sort reorders by depth each frame), the invariant exists only so emissions (always on active) are a *tail append* of the composite (reuses the tail path of `uploadSplatDirty`, without inserting in the middle). `localIndex` maps the emit cell key to the **absolute** indices in the composite (for the dirty mapping); `relayout()` rebuilds composite + `localIndex` + `base` of visible and forces `compositeUploaded = 0` (full re-upload). The cap `kMaxSplats` is **global** (sum of all layers, visible or not), because the device buffer is unique: `emitSeedsActive` limits to `remainingCapacity()`. `sceneRadiusVisible()` is the union of AABBs of visible layers. Each layer also carries a persisted glue **hit flag** (`SplatLayer::hit`, default ON; switching the active layer never changes it) that only affects glue placement (§5.2): the **effective-hit** set is `hit && visible` (`hitEffective`/`hitLayerIndices`), and `gatherHitInRadius` gathers the union over that set with optional per-layer pre-stroke bases. `setHit` deliberately does **not** `relayout()` (hit does not affect compositing/rendering, so no dirty set is cleared and no full re-upload is forced).

### 4.3 Forward lighting (per splat, at draw time)

`splat.vert` projects the EWA quad (stride 20) and passes to the fragment the surface normal, a deterministic tangent basis `(T,B)`, the baked AO and the baked relief; `splat.frag` does **per-pixel** shading in a single attachment (`defaultRenderPass`), no G-buffer nor light pass. The per-pixel normal is the splat normal **perturbed by a radial cap** in the tangent plane (`Np = normalize(N + (T·qx + B·qy)·relief)`), where relief is the **per-splat baked** value captured from the **Relief** slider at emission (0 = smooth disk; >0 = rounded dab) — moving the slider afterwards only affects new dabs. Shading is in **model space** (`params.xyz = L_model`, pre-transformed by `mat3(modelInv)` in `drawSplats`); `params.w` carries the **render mode** (0 diffuse, 1 colored matcap, 2 matcap no color, 3 no light).

The normal is **consistent** to reveal form: **free spray** → view normal at emission instant; **glue / add-mass** → normal **real by PCA** of local cloud mean plane (`splatLocalFrame`), in model space and orbit-invariant, with smooth fallback. Orientation (`quat = quatFromZTo(normal)`) aligns local +Z to final normal.

### 4.4 Hidden SDF oracle (per splat, at emission)

Where there is **mass** near the point (`sampleDist < kEmpty − kSdfGradEps·voxelSize`), the normal and AO are **replaced** by the **SDF gradient** (outward unit normal, 6 taps) and by **SDF taps along the normal** (`src/splat_oracle.hpp`, Qt-free, deterministic); since the gradient points to the nearest surface even **inside** the solid, a full cube shows distinct faces. The three emitters (`emitSplatCloud`, `emitAddMassCloud`, `commitSplatGlueStroke`) call the oracle per splat. Since the brush **does not** write to the rendered volume (there isn't one), the oracle reads the **active layer's `SdfVolume`** (`src/splat_layers.hpp`); each layer has its oracle, so no normal leak between layers (bricks are only allocated where painted). `clearAll` resets the single layer and clears its oracle.

### 4.5 AO (offset 18)

Cheap occlusion (local density per stamp, or SDF oracle near surface) baked into `[kAoMin,1]` and multiplied in `splat.frag` (`lit·ao`) — that's what makes relief read without depth buffer nor shadow map.

---

## 5. Emission

### 5.1 Splats (live emission per stamp)

Each stamp builds a synthetic footprint — square raster `(2r+1)²` (device px, `r = m_brushRadius·dpr·(cursorDepth/camDist)`) with a filled disk (`edt = dist − r`, `<=0` inside) — and calls `PlaneRenderer::emitSplatCloud`. The move **interpolates** between last stamp and cursor (step ≈ `max(1, r·0.25)`).

`emitSplatCloud(edt, rw, rh, centerDepth, sz, camDist, centerPx, intent, seed)` — executes the press-frozen `PaintIntent` (color/alpha from `intent.rgba`, Density/Fill/Flow/Hardness/Relief from the intent fields; live members are never read mid-stroke):
- `refHalfWidth = 0.5·(rw−1)·worldPerPx(centerDepth,H)` comes from **Size**.
- **Depth** (0..100, half-thickness in Size units, **Size-independent**) resolves through one helper at all three emitters: `halfThick = halfThicknessWorld(depthPx, worldPerLogicalPx, 2·kVoxelSize)` (`worldPerLogicalPx = wpp·dpr·(centerDepth/camDist)` here, since the footprint radius already carries `dpr·(centerDepth/camDist)`; the glue commit divides its `refHalfWidth` by the logical Size instead — same value, no double-counting). Fresh default 8 preserves the old look; legacy `thickness` files migrate losslessly (§11).
- **N points in random positions** on the disk (uniform by area: `rr = sampleRadPx·sqrt(u)`, `th = 2π·v`), `N` from **Density** as area fraction (`clamp(round(dens·kSplatsPerArea·π·refHalfWidth²), 4, 400)`) — unchanged by compensation below.
- **WYSIWYG footprint** (`compensateFootprint`, Qt-free in `splat_config.hpp`): the rendered disk is `visualRadiusFactor(falloff) = 3·(1−edgeBand/2)` (≈2.86 Solid, 2.67 Points) times the splat scale (3σ quad in `splat.vert`, half-max contour vs the `mix(0.05,0.90,…)` band in `splat.frag` — shader constants, *not* `kEdgeSoftMin/Max`). Centres sample within `radPx − visualRadius`; when the visual disk exceeds the stamp radius the scale shrinks proportionally, so one click is one intent-sized disk and drags paint intent-width strokes. `N` and the oracle footprint keep the original disk (half-max contour is the criterion; a faint halo remains, as in the PLY compensation of §12).
- `sprayHash01` with **click nonce** (from `centerPx`) and **advancing seed** (`m_splatSeed += kSeedStep`): repeated passes reshuffle and fill.
- Plane = **camera plane through mouse** (`centerDepth = max(0.05, cursorDepth())`).
- `seed_world = P0 + right·(px·wpp) + up·(−py·wpp) + (0,0,1)·wz` (`wz` random in ±`halfThick`); `pos = modelInv·seed_world`.
- `radius = fill·refHalfWidth` (**Fill** 0.05..0.70, decoupled from Depth/Hardness); `scale = (r, r, r·flat)`, `flat = kFlat`.
- `opacity = alfa·flow` (**Flow** per dab), `falloff = 1−Hardness` (edge `smoothstep` in `splat.frag`).
- `SplatVolume::emitSeeds` marks dirty cells; emission goes through `SplatLayers::emitSeedsActive`, which writes into the **active layer** volume (limited by global cap) and, if active is visible, does `push_back` at **end of composite** (mirror grows 1:1 in emission order). Only the active layer receives strokes; hiding/painting on a hidden layer does *auto-show* before 1st stamp (`ensureActiveVisible`, on press).

**Presets** (top of Splats page): **Points** (default), **Mist**, **Watercolor**, **Solid** — apply slider combinations with `setValue()`; touching a slider afterwards clears selection ("Custom" state, saved by `m_applyingPreset`).

### 5.2 Glue Splats (2D region → one cloud, on release)

`commitSplatGlueStroke` (`main_window.cpp`, dispatch in `startNextFrame` when `m_pendingSplatGlue`): the stroke 2D mask (EDT `<= 0`) defines region and bbox.
- **Contacts** — **pre-stroke** splats projected onto region, plus ray *front* (`sphereTraceModel`, now splats only). Both contact sources are now the **union over the effective-hit layers** (`hit && visible`, bases frozen at press in `m_glueHitBase`; the trace keeps the global minimum `t`, projected contacts need no ordering — frontmost wins in the field): hit layers decide **placement only** (trace front, projected contacts, depth field, hover plane, per-sample front and the never-behind/dilution sink clamp). The PCA surface normal, the neighbour AO count, the hidden-SDF oracle stamp/sample and emission stay **active-only** (`m_glueBase` gather; fallback to view normal / active oracle as before). An empty effective-hit set is a normal state: the field relaxes to the camera plane and the hover plane stays invalid.
- **Classic field (`DepthField`, default)** — variational `D(x,y)` over the full bbox (Gauss–Seidel + Huber IRLS + unilateral `D >= F`): glues locally to contacts, relaxes to the camera plane in the void, never behind *front*. **Cola em profundidade** scales `1/mu` (reach). This path is unchanged by the film addition.
- **Film field (`TapeField`, opt-in "With glue (film)")** — commit-time film over the completed 2D stroke mask only (no stroke order is captured; input stays the raster), in three stages. **Planar patches:** contact∩mask cells are region-grown into plane patches in deterministic support-density order (densest seed first, raster tie-break, no RNG): a local-window plane fit seeds the growth, 4-connected contacts with residual `|F − plane| ≤ touchTol` join through the mask with refits as they agree (a step edge stops growth, so surfaces split at edges; the commit folds a contact-noise floor into `touchTol` — `kTapeContactNoiseFrac · halfThick` — since `F` holds existing splat *centres* with ±halfThick thickness jitter, not surface points). A patch is accepted only with footprint-scale support (area ≥ `kTapePatchMinAreaFrac` brush footprints, positive covariance extent); degenerate supports are regularised by covariance eigenvalues (the gradient along a poorly supported axis shrinks toward 0 — a point-like support collapses to a flat plane with a tiny reach-bounded domain, a line-like support keeps its along-line slope and drops the across-line gradient). Patches whose planes coincide within tolerance over the union of their supports (gradient closeness included) merge and refit — one patch may then own several support clusters; distinct intersecting planes never merge and stay facets of one film. All other contacts (sparse points included) stay **unassigned/shadowed**: no patch, no constraint; the per-sample front clamp below still guarantees never-behind for them. **Eligibility:** per support-cluster geodesic distances through the mask (4-neighbour Dijkstra, outside-mask cells impassable, so disjoint stroke parts never leak through bbox background); a patch is eligible at a cell within its reach or on a geodesic **span** between two supports — different patches, or distinct clusters of one merged patch (`dA + dB ≤ dist(A,B)`, evaluated on hole-filled support entities with a pitch-scaled tolerance, without which spans vanish on anisotropic app grids and mid-gap cells fall to the cursor-plane tail pull). Eligibility only gates the camera-plane tail pull and the cell classification — no plane is ever extrapolated into the field (patch planes survive solely as the merge test above). **Elastic mesh:** a slope-limited harmonic membrane over mask cells only, initialised at `Dcam` and relaxed by alternating-direction Gauss–Seidel sweeps (`kTapeRelaxIters`, sized so ~50-cell gaps converge to the straight ramp), solved in inverse axial depth `W = 1/(camD − D)` (`camD` = the camera centre's `D` along the view normal, passed by the commit) so connections stretched between contact zones are straight segments in 3D under perspective — a screen-linear-`D` ramp bows slack off segment A–B viewed from any other angle: patch-support cells attract the membrane to their own contact depth `F` (`kTapePinWeight`, plus a `D >= F` clamp), so the mesh descends to a surface behind the cursor plane, never falls behind a support, and behind supports keep their depth even under a nearer patch; a pull to `Dcam` applies only in non-eligible tails, ramping in beyond `reachPx` from the nearest support and never on spans, so gaps cannot dip; non-support candidates are slope-limited against their neighbours (`kTapeElasticStepMul · touchTol`) while supports are exempt, so real steps stay sharp — the surface between two contact zones is the straight ruled surface joining them (no front-plane plateau, no cliff). No patches → `Dcam` everywhere. In film mode `Dcam` is the **camera plane through the cursor** (frozen at press) and decides only where the film lands nowhere (unclaimed cells/tails); the hover plane never substitutes for it in film, and no midpoint contact is injected. The **Cola em profundidade slider scales the reach distance** `reachPx = strength · kTapeReachNeutralRadii · brushTolPx` here instead of `1/mu` (now driving eligibility and the tail-pull ramp). Orientation/normals/AO still come from the SDF oracle as before.
- **Sampling** — base area sampling (caps unchanged: `kSplatsPerArea`, footprint-density cap, `kMaxSplatsPerStroke`) plus, **film only**, bridge-fill samples restricted to bridge-classified cells (contact-free span cells ∩ mask; budget ≈ bridge area at one-splat-radius spacing, bounded by the remaining per-stroke cap; global cap still enforced by `emitSeedsActive`), appended to the same point list before placement. **WYSIWYG compensation is execution-only**: contacts, field, bbox, area, `N` and the oracle `stampRegion` keep the ORIGINAL mask EDT; only centre placement samples a shifted EDT (`edt + rVisPx`, centres ≥1 visual radius inside the mask), including bridge fill — with the thin-stroke fallback (shift capped at the region inradius, splat scale shrunk by `inradius/rVis`, centres on a medial **ribbon** at depth ≥ `kMedialBandFrac·inradius` with the scale shrunk by the same fraction — visual radius stays == shift, so no overshoot; the exact medial line alone is sparse in a raster EDT and left intermittent gaps in Solid strokes) so thin Solid strokes stay intent-width. The attempt budget scales by original/eroded area so `N` is preserved. **Depth** resolves via the same `halfThicknessWorld` helper as §5.1 (logical Size from the frozen intent). The whole commit executes the press-frozen `PaintIntent` (`s.paint`): color/hardness/fill/density/flow/relief/dilution/glue-reach/algorithm come from the intent, never from live members at release. Each pixel takes `sh = max(D(x,y), dFront_i)` (its own ray *front*), with thickness jitter along ray, limited so a stuck splat never sinks behind *front*; in film mode the jitter over eligible film cells is capped to half a splat radius in both directions so the sheet stays continuous (unclaimed void cells keep the full thickness jitter). Debug: `glue/tape` log (patches/shadowed/span cells/bridge cells/fill/reach) mirrors `glue/field`; `glue/dump` CSV reads the film field through the shared `at()`/`cellDepth()` API. In classic mode the frozen hover plane still sets `priorD` and the midpoint contact is injected; in film mode `Dcam` is the cursor camera plane with no midpoint injection.
- `SplatVolume::emitSeeds` + per-splat oracle, as in 5.1.

### 5.3 Frame (`startNextFrame`)

`uploadSplatDirty` (new tail only → staging ring → persistent buffer) → `splat_init.comp` (depth + index) → `splat_sort.comp` (**global bitonic** back-to-front, multi-dispatch, no per-tile cap) → render pass { `drawSplats` (alpha-blend, depth off), sphere, marker, overlay, cursor guide, brush preview, glue guide }. Global sort eliminates per-tile cap and non-deterministic order; re-orders each frame (O(N log²N)).

### 5.4 Modifier tools (two-phase stroke: paint region, apply once on release)

Flatten/Smooth/Erase follow the Glue shape (`src/splat_modifier.hpp`, Qt-free; `PlaneRenderer::commitModifierStroke` in `main_window.cpp`, dispatched from `startNextFrame` via `PendingKind::Modifier`):

- **Drag** — press freezes tool kind, `strength`, `eraseDepth`, `smoothFill` and the screen-constant brush radius (`brushRadius·dpr`); the drag only paints hard translucent-blue disks on the Canvas in flat/max compositing (`Canvas::stamp(..., maxComposite=true)`: alpha = max(dst, stamp), so overlap never saturates), outlined in solid dark blue from the Canvas contour (`mask::alphaBounds`/`extractContours` with `alphaMin=0`, CPU line pipeline). **Nothing changes until release.**
- **Commit (once, deferred)** — `edt = mask::signedDistanceField(raster, 0)`; per-pixel weight `w` from the inside distance (`u = clamp(−edt/featherPx)`, smoothstep; feather = frozen brush radius). Candidates = active-layer splats whose centre projects inside the region (`edt ≤ 0`, not behind the camera), enumerated over all buckets in sorted-key order. The **front raster** is built per pixel over the stroke bbox from the pre-stroke candidates (depth = `dot(pos, nView)`, larger = closer; coverage tol = max(projected radius, 4px)), so every candidate is its own front witness and surface steps stay sharp. `behind = frontDepth(px) − dot(pos, nView)` decides the band; the SDF oracle is never consulted (it is stale after any modifier move/carve).
- **Erase** — affected iff `−frontTol ≤ behind ≤ eraseDepth · R_splat` (`R_splat = brushRadiusPx · worldPerPx(camDepth)`, `frontTol = kEraseFrontTolScale·kCellSize`): `opacity = max(0, opacity − strength·w)` once, then `eraseFinish` compaction (below). One stroke never deepens its own band; re-stroking re-captures the new front and carves deeper.
- **Flatten** — moves only the **front layer** (`behind ≤ frontTol + maxScale`); the plane is a single PCA plane per stroke from the affected front splats (fallback: camera-facing plane through their centroid); `pos −= n·(signedDist · strength · w)` once (strength ≤ 1 never overshoots).
- **Smooth** — front layer only, one snapshot (Jacobi) step: local mean-plane projection + tangential relax (`kSmoothTangential`), scaled by `strength·w`, step clamped to `kSmoothStepMaxScale · R_splat`; `Rn` is one value from the affected set's median camera depth. Fill candidates are computed from the pre-move snapshot (sources = affected front splats), emitted after the move pass bounded by `kSmoothMaxFillPerStroke` and `remainingCapacity()`, copying source appearance. Deeper splats count as 3D neighbourhood context but never move.
- Mutations go through `SplatVolume::modifyAll` (iterate-and-mutate-all; the **original emission bucket key** is marked dirty, preserving the `bucket[i] ↔ localIndex[key][i]` composite pairing) and `syncMirrorDirtyCells()` (Erase syncs first, then compacts; the compaction `relayout()` supersedes the sync when splats were culled).
- **Intent contract (known leak, deferred)** — `ModifierIntent` means "affect the **visible** paint in the region, front-relative", but the executor above selects **active-layer splats whose centre** projects inside the region: visible disks centred outside the region, and visible paint on other layers, are missed (Flatten/Smooth likewise ignore other-layer paint in front). A future executor (disk∩region candidate selection + visible-layer front, behind the same intent — no tool/UI change) fixes this; see §10. Note the Eraser **Depth** slider is a different intent (carve band = depth × splat radius) from brush Depth (§5.1) and is unchanged.

On commit, `PlaneRenderer::eraseFinish` calls `SplatLayers::removeCulledActive(kEraseCullEps)`: the **active layer** `SplatVolume` compacts (deletes splats with `opacity ≤ eps`, removes empty buckets, updates `m_count` and **recalculates AABB**) and `relayout()` **rebuilds** composite from surviving buckets, indexed by **emit bucket key** (not `pos`) to preserve `bucket[i] ↔ localIndex[key][i]` pairing. `compositeUploaded = 0` forces full re-upload next frame (tail path of `uploadSplatDirty`). Other layers untouched. If active becomes empty, its AABB invalid and its contribution to `sceneRadiusVisible()` disappears.

---

## 6. Render pipeline (Vulkan)

`PlaneRenderer` manages Vulkan resources; `TriangleWindow` manages input and camera.

### 6.1 Resources (`initResources`)

- **Splats** (`initSplatResources`): persistent SSBO buffer + sort scratch (index/depth) + compute pipelines (init+sort) and graphics + descriptor set.
- **Active stroke quad** (`tex`): sampled 2D image + LINEAR sampler + alpha-blended, depth off pipeline (Glue 2D preview).
- **Contrast overlay** (`overlay`), **marker** (`marker`), **orientation gizmo** (`gizmo`), **screen lines** (`line`), **sphere** (`sphere`) — push constants.

### 6.2 Frame cycle

See §5.3. Camera/orbit is same `modelMatrix` (orbit around 3D cursor); framebuffer Y-down (QVulkanWindow clip-correction); near/far derive from camera distance and scene radius (`sceneRadius` = union of AABBs of **visible** layers, via `SplatLayers::sceneRadiusVisible()`).

**Zoom (dolly).** Mouse wheel moves camera +Z (`m_camDist`, multiplicative ~1.1×/notch, with scene-relative clamp: `min = R·1.1 + 0.2`, `max = R·8 + 2`). Splats have **fixed world size** (`fill·refHalfWidth`), so zooming makes them project **larger** by perspective without changing world. Brush keeps **constant screen size** (guides in px) while its **real size (world) scales at 1/zoom** (emission uses `cursorDepth`). Zoom ignored during active gesture (paint, trackball, pan, drag cursor). The navigation-sphere/trackball radius is a **constant reference radius** (0.5 at `kRefCamDist = 3`, scaled by `camDist`, safety-clamped to 0.8× the camera-to-pivot distance — `trackballRadiusWorld` in `src/projection.hpp`), **independent of `sceneRadius()`**, so right-drag rotation speed (deg/px) is the same at any scene size and zoom; `sceneRadius()` still drives the projection near/far planes and the zoom clamp above.

---

## 7. UI

- **LayersPanel** (`src/ui/layers_panel.hpp/.cpp`) — at top of right column (above `ContextPanel`): layer list whose rows are per-row widgets with an **eye toggle** (show/hide), a **hit toggle** (⌖, tooltip "Glue hit surface", tinted when on) and an **editable name** (double-click); selecting a row (any click inside it) makes it **active**; **+ / − / ▲ / ▼** buttons (add, remove, move up, move down). Panel only emits signals (`addRequested`, `removeRequested`, `visibilityChanged`, `hitChanged`, `activeChanged`, `renameChanged`, `moveRequested`); `main.cpp` wires them to `TriangleWindow` and re-emits `layersChanged` → `LayersPanel::refresh(names, visible, hit, active)` (source of truth is renderer). Active layer highlighted; never layerless (≥ 1).
- **ToolStrip** — tool buttons: **Brush** (`Tool::Splat`), **Flatten** (`Tool::Flatten`), **Smooth** (`Tool::Smooth`) and **Eraser** (`Tool::Erase`, icon `:/icons/eraser.svg`).
- **ContextPanel** — one page per tool (`QStackedWidget`, index = enum order: `Splat`/`Flatten`/`Smooth`/`Erase`). Every slider is a **`SliderRow`** (`src/ui/slider_row.hpp/.cpp`: label + expanding slider + editable fixed-width spinbox; spinbox→slider sync is one-way behind a single `valueChanged`, so preset `setValue` and signal-blocked load-apply behave as with bare sliders, and `retranslateUi` relabels rows). The Splats **Depth** slider is absolute (0..100 half-thickness in Size units, §5.1; presets depth 8/6/2/5 at reference Size 8). **Eraser** page has **Size** (`brushSizeChanged`), **Force** (`eraseStrengthChanged`, 0..100 → 0..1, default 100) and **Depth** (`eraseDepthChanged`, 0..100 → 0..1, default 100). **Splats** page additionally has **Glue mode** dropdown ("No glue"/"With glue"/"With glue (film)", default classic "With glue") at top; sliders **Glue in depth** and **Dilution** inside collapsible **Glue** section, visible with either glue kind (expanded by default). The Glue-in-depth slider means `1/mu` reach in classic mode and film reach distance in film mode (tooltip covers both); followed by remaining splat controls (presets, Size/Color/Hardness/Alpha/Depth/Fill/Density/Flow/Relief) and **Render + Overlay** section (render modes, overlay, Black/White background).
- **main.cpp** — wires panel signals to window, including `glueModeChanged(GlueKind)` → `setGlueKind`, `splatGlueChanged` → `setSplatGlueStrength`, and `eraseStrengthChanged`/`eraseDepthChanged` → `setEraseStrength`/`setEraseDepth`; shortcut **Q** (sphere). Project settings persist the kind as int `glueKind` (0..2, validated on load); legacy bool `glueMode` migrates (`true` → Classic, `false` → NoGlue, missing → Classic).

---

## 8. Constants

Splat constants live in `src/splat_config.hpp` (spatial cell, cap `kMaxSplats`, tile, `kFlat`, slider defaults, `kSeedStep`; Eraser: `kEraseStrengthDefault`, `kEraseDepthDefault`, `kEraseCullEps`, `kEraseFrontTolScale`; Smooth fill: `kSmoothMaxFillPerStroke`). Hidden SDF oracle constants live in `src/sdf_config.hpp` (`kVoxelSize`, `kHalo`, `kEmpty`, `kBrick`, `kEps`, `kSurfBand`). Shader receives sizes at runtime via UBO.

---

## 9. Gates

Qt-free gates (no Qt, no Vulkan), each exits 0 on success: `splat_volume_gate`, `splat_covariance_gate`, `splat_spray_gate`, `splat_project_gate`, `splat_frame_gate`, `splat_glue_gate` (validates the classic DepthField plus the TapeField film: no supported patch (sparse contacts shadowed), single-patch plane reproduction + reach tail decay, parallel-lines merged patch with span connection (no mid-gap dip, tails decay), different-depth linear-ramp and intersecting-plane edge connections, cube-edge valley, pinned overlap supports, transversal band between two different-depth strips (straight centreline ramp + 3D segment straightness under perspective), degenerate point/line supports, sparse shadowed vs inlier contacts, U-mask geodesic/no-leak, contact-free span bridge-fill sampler, noisy disk-mosaic contacts (jittered splat centres through the real rasterizer), bit-identical determinism), `splat_seed_gate`, `splat_cover_gate`, `splat_normal_gate`, `splat_sdf_oracle_gate`, `splat_modifier_gate` (validates the two-phase modifier core: EDT weight, front raster at a depth step, carve scenario, front-layer exclusion, determinism), `splat_erase_gate` (validates the behind-front erase band + one-shot cut + `removeCulled`), `splat_layers_gate` (validates layer model: single-layer regression, tail append, active-at-end, visibility/rebase, dirty mapping, compaction, global cap, determinism, hit-surface flag/effective set/no-relayout and the union gather with per-layer bases), `project_gate` (validates the `.yousplash` codec: layer/splat/oracle/hit round-trip, byte-identical re-serialization, transactional CRC/version/length rejection incl. hit byte > 1 and version 2, restore), `sdf_region_gate` (validates `stampRegion`, oracle core), `tool_intent_gate` (validates the §5.1/5.2 executor helpers: Depth Size-independence + proportionality + floor, lossless legacy migration values, visual factor vs the shader band, disk/thin footprint compensation + deterministic medial-band sampling).

---

## 10. Assumed limits / follow-ups

- Splat size fixed in world (`fill·refHalfWidth`) and `N` per area — number of points scales with zoom, but splat zoom-independent in world; on zoom in (wheel) splats grow by perspective and brush keeps constant screen size (world ∝ 1/zoom).
- No eviction (fixed cap `kMaxSplats`; live emission + repeated passes exhaust it, with silent drop).
- IOT not exact (no depth-write; correct via global sort by depth).
- Hover marker (`updateHover`) traces splats but stays **dormant** (not shown) until hover is wired to splats — out of scope.
- Dead functions in `sdf_volume.cpp` remain as oracle core (trimming is optional follow-up).
- Selection/transformation over splats not reimplemented (select-transform SDF was removed with SDF render path).
- Modifier tools: **incremental/delta compaction** (today only on commit, with full mirror re-upload when splats are culled) and **undo/redo** remain as follow-ups; candidate enumeration is O(active layer) per commit (bucket-AABB prune only if measured); the SDF oracle is not rebuilt on modifier commits (pre-existing stale-oracle behaviour). Erase carves a bounded band behind the visible front, so repeated strokes carve deeper layer by layer.
- Modifier **visible-paint selection** (deferred behind the intent contract, §5.4): candidates are active-layer splats whose *centre* projects inside the region, so visible disks centred outside the region and other-layer paint in front are missed. Fix later behind the same `ModifierIntent`: disk∩region candidate selection (projected `radiusPx` is already computed per candidate) + visible-layer front — no tool/UI change.
- **Ellipsoid splats at submit** (evaluated, deferred): `Splat` already supports anisotropic `scale[3]`+`quat`, but spheres (`kFlat = 1.0`) avoid thin-quad orbit flicker and erosion+shrink (§5.1/5.2) already achieves intent width; elongated splats along the stroke tangent would only cut splat count on long straight Solid strokes, at joint/cap cost. The frozen intent (mask + settings) carries everything a future executor needs to derive tangents at submit (EDT gradient / drag velocity), so no interface change is required later.
- Layers: only **flat** layers (no groups/folders); no layer opacity/blend nor duplication. Cap `kMaxSplats` is **global**, so one layer can exhaust others' budget (prototype limitation, consistent with current cap). A visibility/active/reorder change forces a **full composite re-upload** (rare, acceptable in on-demand render). Each layer has its **SDF oracle** (`SdfVolume`): bricks only allocated where painted, but for many heavy layers memory can grow — mitigation is moving to a **shared** oracle that follows active (follow-up). Painting on hidden layer does *auto-show* (documented policy; alternative "block" may be revisited).

---

## 11. Project files (`.yousplash`)

**File → Open… / Save / Save As…** (Ctrl+O / Ctrl+S / Ctrl+Shift+S) round-trips the full editable project: all layers (names, order, visibility, glue-hit flags, active layer, hidden layers included), every splat, each layer's hidden SDF oracle (`dist`/`color` bricks + merge radius), the advancing splat seed, and all camera/cursor/tool/brush/render/display settings. Window title shows the file name plus `*` when dirty (`TriangleWindow::projectStateChanged`); Open/New/close prompt Save/Discard/Cancel when dirty.

**Format v3** (`src/project_io.hpp/.cpp`, Qt-free, uncompressed): fixed header (magic `YOUPROJ\0`, `formatVersion`, `flags`, `headerSize`, `sectionCount`, `headerCrc32`), then CRC32-protected sections — `1` metadata (layerCount/active/nextLayerId/splatSeed prefix + opaque JSON settings owned by the app layer in `main.cpp`), `2` layer (repeated: UTF-8 name, visibility byte, glue-hit byte (validated ≤ 1), 20-float LE splats in `Splat` field order, merge radius, sorted oracle bricks as key + `dist[512]` + `color[512]`), `3` end terminator. Only version 3 is accepted; v2 (and v1) files are rejected as unsupported (no migration). Files written before the rename are rejected (`BadMagic`) with no migration. All integers/floats are explicit little-endian (never struct dumps); writing is deterministic (splats bucket-by-bucket with cell keys sorted in the app snapshot, bricks sorted by key in the codec), so re-serializing loaded data is byte-identical.

**Brush Depth key**: settings JSON writes `brush.depth` (int 0..100, §5.1). Load accepts it directly; legacy files with `brush.thickness` (0..1 fraction of Size) migrate losslessly at parse time (`depth = clamp(round(2·thickness·radius), 0, 100)`, radius already validated ≤ 50 — e.g. Size 50 × thickness 1.0 migrates exactly to 100); neither key defaults to 8. Codec/format version untouched (metadata JSON key migration only).

**Load is strict and transactional**: the whole file is validated into temporaries (magic/header CRC, version, section lengths + CRCs, layer/active ranges, global splat cap, duplicate brick keys, finiteness of every float, settings ranges/grid constants) and only swapped in on full success — any error leaves the current project untouched. Restore uses raw APIs, never `SplatSeed` emission (which cannot represent anisotropic scales): `SplatVolume::restoreFromSplats` re-buckets by current position and recomputes the AABB, `SdfVolume::restoreBrick` inserts without dirty-marking and grows bounds from brick coordinates, and `SplatLayers::replaceAll` ends in `relayout()` (composite + `localIndex` rebuild, full GPU re-upload). The app cancels transient stroke/glue state before the swap, applies settings through the existing setters plus signal-blocked `ContextPanel::applySettings`, and refreshes panels via `layersChanged`. Saves are atomic: write/flush a `<target>.tmp` in the target directory, then rename over the destination.

---

## 12. PLY export (3DGS)

**File → Export PLY…** writes the currently visible splats as a single merged standard 3DGS PLY (`point_cloud.ply` convention, `binary_little_endian`, no faces, no `f_rest_*` — the internal model is SH degree 0 only), for external Gaussian-splat viewers. It is not a project save: the project path, dirty state and title are untouched, and the write is atomic (temp file + rename, same as §11 saves). The codec is Qt-free (`src/ply_export.hpp/.cpp`, mirroring `project_io`): explicit little-endian `float32` writes, never struct dumps. Before the file dialog, an options dialog (`src/main.cpp`, session-only — never persisted in the project or `ProjectSettings`, both boxes pre-checked on every open) offers **Bake shading/AO into colour** and **Compensate splat alpha profile**; cancelling either dialog creates no file, and the empty-visible warning still comes first.

**Visible-only semantics**: layers with `visible == true` only, in list order (deliberately not `SplatLayers::composite()`, whose active-last invariant would make the output order depend on the active layer), buckets by sorted cell key within a layer. Splats with `opacity <= splatcfg::kEraseCullEps` (1/255) are dropped — eraser residue not yet compacted is invisible on screen. An empty visible set is refused in the app (warning, no file created); the codec itself emits a valid `element vertex 0` header.

**Field mapping** (internal `Splat` → PLY, all `float`):

Per-splat order inside `serializePly` (on a copy; input untouched): (a) bake colour from the original splat if enabled, (b) profile scale factor if enabled, (c) Rz(180°) always, (d) the writers below (including their clamps/renormalisation).

| PLY property | Source | Transform |
|---|---|---|
| `x y z` | `pos[3]` | Rz(180°)·pos = `(−x, −y, z)` |
| `nx ny nz` | `normal[3]` | Rz(180°)·normal, renormalized; zero vector stays zero |
| `f_dc_0..2` | `rgb[3]` (or baked `rgb'`) | `(clamp(rgb',0,1) − 0.5) / C0`, `C0 = 0.28209479177387814` (inverse: `rgb = 0.5 + C0·f_dc`; no sRGB conversion) |
| `opacity` | `opacity` | logit `ln(o/(1−o))`, `o` clamped to `[1e-6, 1−1e-6]` (unchanged by profile compensation) |
| `scale_0..2` | `scale[3]` | `ln(max(scale_i · factor, 1e-12))`; `factor = 1` when profile compensation is off |
| `rot_0..3` | `quat[4]` (xyzw) | `quat' = qz180 ⊗ quat`, `qz180(xyzw) = (0,0,1,0)` (i.e. `(−quat.y, quat.x, quat.w, −quat.z)`), reordered to wxyz, renormalized; degenerate → rotated identity `qz180` |

**Orientation — Rz(180°) always (no checkbox)**: SuperSplat expects the standard 3DGS PLY convention (−Y up) and compensates on load with a 180° rotation about Z (`diag(−1,−1,1)`) to match PlayCanvas's +Y-up convention. Exporting YouSplash's +Y-up model space verbatim therefore made SuperSplat rotate the scene 180° in-plane (upside down and left–right flipped); flipping only Y would have left X mirrored. The pre-rotation is a proper rotation (det +1) and exactly cancels SuperSplat's load rotation. Accepted trade-off: literal Y-up viewers without the 3DGS convention see the scene rotated 180° in-plane.

**Baked shading (optional, default on)**: YouSplash has no shadow map or shadow toggle — its apparent shadows are per-pixel diffuse + baked AO + relief dome + fresnel (`shaders/splat.frag`), and external splat editors render Gaussians unlit, so the shading is baked into colour: `rgb' = rgb · diff · ao` with `diff = kAmbient + (1−kAmbient)·max(dot(N, Lc), 0)` (`splatcfg::kAmbient = 0.35`), `ao = mix(1, clamp(ao_splat,0,1), splatcfg::kAoStrength)`, `N = normalize(normal)` (degenerate → `(0,0,1)`), and `Lc = normalize(0.4, 0.5, 0.8)` — the canonical model-space light (identity-orbit reading of the shader light in `src/main_window.cpp`), deliberately independent of the current orbit, so exported shading may differ slightly from the on-screen shading at export time. Computed **before** Rz(180°) so the colour is rotation-invariant. The relief dome and fresnel are dropped (centre-normal approximation; not representable per-splat) and the current render mode is ignored (always the diffuse formula). With the option off, `rgb' = rgb`.

**Alpha-profile compensation (optional, default on)**: the internal alpha is a plateau+smoothstep over a 3σ quad (`shaders/splat.vert:95`, `shaders/splat.frag:40–42`), not the external Gaussian `exp(−d²/2σ'²)`, so small crisp Points splats read weak/sparse as raw Gaussians (large Mist/Watercolor washes approximate naturally). Matching half-maximum radii gives the uniform per-axis factor `factor(falloff) = 3·(1−e/2) / √(2·ln2)` with `e = mix(0.05, 0.90, clamp(falloff,0,1))` — the shader band, not the `splatcfg::kEdgeSoft*` emission range (≈ 2.43 Solid, 2.27 Points, 1.73 Mist, 1.62 Watercolor) — applied before the `1e-12` log guard. Opacity is unchanged (centre alpha already matches; the wider rim fills the holes). With the option off, scales are verbatim.

**Accepted losses / notes**: relief dome, fresnel, and cast shadows (never existed in YouSplash — no shadow data to export) are not representable in standard PLY; `falloff` is still not written as a property (nor are `ao`/`relief`; with the bake on, `ao` is encoded in `f_dc` instead). Worst-case file size at the `2<<20` splat cap is unchanged (~136 MB binary; the profile factor changes scale values, not the vertex count).
