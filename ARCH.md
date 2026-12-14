# ARCH — Technical Documentation (YouSplash-3)

> 3D painting by **persistent splats** (3DGS — Gaussian Splatting) emitted in **screen space** (2D, always under the cursor). The render is a **tile-based** rasterizer (EWA → 2D, global back-to-front sort, alpha-blend, no depth buffer). No mesh, no rendered SDF, no ray-marching.
>
> **Hidden SDF oracle.** Splats get normals/AO from splat of a `SdfVolume` **dedicated and never rendered** (`m_splatSdf` + `splatoracle::sample`): each emitter stamps the footprint (1:1, extruded ±`halfThick`) **before** the per-splat cycle, and the normal/AO become the SDF gradient where there is mass nearby. So a solid cube shows distinct faces, without a raymarched surface appearing.

---

## 1. Overview

The painting brush is **Splat** (`Tool::Splat`) with a toggleable glue mode:

- **Glue mode (default: classic)** — the stroke is rasterized into a 2D mask during the drag; on release the entire region becomes **one** cloud of splats whose depth follows a field built from **pre-stroke** contacts under the brush (camera plane as prior). It is built by the variational `DepthField` (§5.2). Where there is no contact, the field stays on the camera plane.
- **No-glue mode** — **live 3D emission** during the drag (press + each move), no 2D canvas and no commit on release. Each stamp builds a synthetic footprint (disk) and calls `emitSplatCloud`.

Color lives per splat (not per voxel) and survives orbit (model space).

The modifier tools — **Flatten** (`Tool::Flatten`), **Smooth** (`Tool::Smooth`) and **Eraser** (`Tool::Erase`) — share the Glue two-phase shape: during the drag they only paint a translucent-blue region on the Canvas (with a solid dark-blue outline, see §5.4); on release the effect is applied **once** to the whole region, selected by screen projection + distance behind the visible front. No undo/redo and no exact occlusion (no depth buffer) — like the remaining tools.

All tools speak a Qt-free **intent layer** (`src/tool_intent.hpp`): at press, the window freezes a `PaintIntent`/`ModifierIntent` (logical Size, absolute Depth, color, hardness, Density/Fill/Flow/Relief, glue choice — no world units), and **one execution core** (`src/brush_executor.hpp`, `brushexec::resolve`) translates it — dab scale[3]/quat, count, Depth-budget split, footprint erosion, stamp spacing — for BOTH brush placement strategies (live stamps and the deferred glue commit share dab resolution; only centre placement differs). `PlaneRenderer` keeps placement/oracle/orbit plumbing and ignores its live settings members for the rest of the stroke, so mid-drag slider changes apply from the next stroke. Translations can change later without touching tools/UI.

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
  splat_config.hpp             splat constants (cell, cap, tile, defaults, executor tunables)
  splat_volume.hpp/.cpp        SplatVolume: spatial buckets, emitSeeds, dirty, bounds, removeCulled
  tool_intent.hpp              Qt-free press-frozen tool intent (PaintIntent/ModifierIntent, no world units)
  brush_executor.hpp           Qt-free execution core: intent -> DabPlan (anisotropic scale[3]+quat, N, Depth split, spacing, EDT tangents)
  splat_modifier.hpp           Qt-free two-phase modifier core (EDT weight, front raster, behind-front bands)
  splat_smooth.hpp             Qt-free Smooth core (neighbour grid + densify)
  splat_glue.hpp               Qt-free Glue core (projection, sampling, DepthField)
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
  splat_glue_gate.cpp          Glue: projection round-trip + Sheet + DepthField
  splat_seed_gate.cpp          advancing seed (determinism)
  splat_cover_gate.cpp         Executor-driven coverage: Solid thin/long/curved in both sampling paths, Points sparse
  splat_normal_gate.cpp        normals + relief cap per dab
  splat_sdf_oracle_gate.cpp    hidden SDF oracle (normals/AO + cube regression)
  tool_intent_gate.cpp         Intent helpers: Depth independence/migration, visual factor, footprint compensation, executor total-budget/normalization/count invariants
  brush_executor_gate.cpp      Executor core: Depth split, frame/quat orthonormality, elongation policy, cap compensation, spacing, EDT tangents
  splat_modifier_gate.cpp      Modifier core: EDT weight, front raster at a step, carve scenario
  splat_erase_gate.cpp         Eraser: behind-front band + one-shot cut + removeCulled (AABB)
  sdf_region_gate.cpp          stampRegion (oracle core) extrude 1:1
```

---

## 4. Data model — splats

### 4.1 The splat (`src/splat.hpp`)

Anisotropic + diffuse RGB + **surface normal** + **baked AO** + **baked relief**, no SH: `pos(3) + scale(3) + quat(4) + rgb(3) + opacity(1) + falloff(1) + normal(3) + ao(1) + relief(1)` = 20 floats. The covariance `Σ = R·diag(scale²)·Rᵀ` is derived from the quat; `combineSplats` re-packs the combined covariance (parallel axis theorem) via a symmetric 3×3 Jacobi solver, the combined normal (opacity/volume-weighted average, re-normalized) and the AO and relief (weighted averages).

### 4.2 Source of truth (`src/splat_volume.hpp/.cpp`, Qt-free)

`SplatVolume` with spatial buckets by hash (`packCellKey`, 21 bits/axis), `emitSeeds`, `dirtyCells`, dynamic AABB, `clear`, `gatherInRadius`, `captureBaseSizes`. `splat_config.hpp` centralizes the constants (cell, cap, tile, max splats/tile, slider defaults, executor tunables). `SplatSeed` is anisotropic (`scale[3]` along the quat axes, floored at 1e-6 on emit; the old `radius+flat` spherical forcing is gone).

**Layers (`src/splat_layers.hpp/.cpp`, Qt-free).** `SplatLayers` holds an ordered list of `SplatLayer` — each with its own `SplatVolume` (layer source of truth) and its own `SdfVolume` (hidden per-layer oracle, see 4.4) — plus a single **composite mirror** that the device buffer loads. `composite()` is the concatenation of splats from **visible** layers, in storage order, with the **active layer forced to the end**; order does not affect render (the global sort reorders by depth each frame), the invariant exists only so emissions (always on active) are a *tail append* of the composite (reuses the tail path of `uploadSplatDirty`, without inserting in the middle). `localIndex` maps the emit cell key to the **absolute** indices in the composite (for the dirty mapping); `relayout()` rebuilds composite + `localIndex` + `base` of visible and forces `compositeUploaded = 0` (full re-upload). The cap `kMaxSplats` is **global** (sum of all layers, visible or not), because the device buffer is unique: `emitSeedsActive` limits to `remainingCapacity()`. `sceneRadiusVisible()` is the union of AABBs of visible layers. Each layer also carries a persisted glue **hit flag** (`SplatLayer::hit`, default ON; switching the active layer never changes it) that only affects glue placement (§5.2): the **effective-hit** set is `hit && visible` (`hitEffective`/`hitLayerIndices`), and `gatherHitInRadius` gathers the union over that set with optional per-layer pre-stroke bases. `setHit` deliberately does **not** `relayout()` (hit does not affect compositing/rendering, so no dirty set is cleared and no full re-upload is forced).

### 4.3 Forward lighting (per splat, at draw time)

`splat.vert` projects the EWA quad (stride 20) and passes to the fragment the surface normal, a deterministic tangent basis `(T,B)`, the baked AO and the baked relief; `splat.frag` does **per-pixel** shading in a single attachment (`defaultRenderPass`), no G-buffer nor light pass. The per-pixel normal is the splat normal **perturbed by a radial cap** in the tangent plane (`Np = normalize(N + (T·qx + B·qy)·relief)`), where relief is the **per-splat baked** value captured from the **Relief** slider at emission (0 = smooth disk; >0 = rounded dab) — moving the slider afterwards only affects new dabs. Shading is in **model space** (`params.xyz = L_model`, pre-transformed by `mat3(modelInv)` in `drawSplats`); `params.w` carries the **render mode** (0 diffuse, 1 colored matcap, 2 matcap no color, 3 no light).

The normal is **consistent** to reveal form: **free spray** → view normal at emission instant; **glue** → normal **real by PCA** of local cloud mean plane (`splatLocalFrame`), in model space and orbit-invariant, with smooth fallback. Orientation aligns local +Z to the final normal (live: `quatFromZTo` shortest arc; executor dabs: the full frame basis X=tangent, Y=transverse, Z=normal from `brushexec::quatFromBasis`).

### 4.4 Hidden SDF oracle (per splat, at emission)

Where there is **mass** near the point (`sampleDist < kEmpty − kSdfGradEps·voxelSize`), the normal and AO are **replaced** by the **SDF gradient** (outward unit normal, 6 taps) and by **SDF taps along the normal** (`src/splat_oracle.hpp`, Qt-free, deterministic); since the gradient points to the nearest surface even **inside** the solid, a full cube shows distinct faces. The two brush emitters (`emitSplatCloud` live, `commitSplatGlueStroke` deferred — the former live-glue `emitAddMassCloud` was unreachable, since `splatStamp` is only called from the no-glue branches, and was deleted) call the oracle per splat. Since the brush **does not** write to the rendered volume (there isn't one), the oracle reads the **active layer's `SdfVolume`** (`src/splat_layers.hpp`); each layer has its oracle, so no normal leak between layers (bricks are only allocated where painted). `clearAll` resets the single layer and clears its oracle.

### 4.5 AO (offset 18)

Cheap occlusion (local density per stamp, or SDF oracle near surface) baked into `[kAoMin,1]` and multiplied in `splat.frag` (`lit·ao`) — that's what makes relief read without depth buffer nor shadow map.

---

## 5. Emission

### 5.1 Splats (live emission per stamp)

Each stamp builds a synthetic footprint — square raster `(2r+1)²` (device px, `r = m_brushRadius·dpr·(cursorDepth/camDist)`) with a filled disk (`edt = dist − r`, `<=0` inside) — and calls `PlaneRenderer::emitSplatCloud`. The move **interpolates** between last stamp and cursor with the **executor spacing** (`stampSpacingLogicalPx`: `2·visualTransverse` clamped to `[0.25, 0.75]·brushRadius`, at least 1 logical px — dab-derived, so per-pass build-up does not vary with Fill/Size alone; the old fixed `max(1, r·0.25)` step ignored dab size).

`emitSplatCloud(edt, rw, rh, centerDepth, sz, camDist, centerPx, intent, seed, screenTangent, tangentStrength)` — executes the press-frozen `PaintIntent` through the shared executor (`brushexec::resolve`, `src/brush_executor.hpp`; live members are never read mid-stroke). `screenTangent`/strength carry the smoothed stamp-to-stamp direction from `TriangleWindow::splatStamp` (EMA direction + step-length confidence; a click is isotropic):
- `refHalfWidth = 0.5·(rw−1)·worldPerPx(centerDepth,H)` comes from **Size**; `worldPerLogicalPx = wpp·dpr·(centerDepth/camDist)` (the footprint radius already carries `dpr·(centerDepth/camDist)`; the glue commit divides its `refHalfWidth` by the logical Size instead — same value, no double-counting).
- **Depth = TOTAL cloud half-thickness** (0..100 logical px, **Size/preset/mode-independent**): one budget `halfThicknessWorld(depthPx, worldPerLogicalPx, 2·kVoxelSize)` split by the executor into centre jitter (`kDepthJitterFrac` = 0.5 share) and ellipsoid `sigma_z`, with `jitter + visualRadiusFactor·sigma_z == total` **exactly at every Fill/Size** — the split is computed from the budget alone (absolute visual `sigma_z` floor `kMinSigmaZVisualLogicalPx`, soft-capped by the total; the old relative floor `0.20·sigma_tangent` let Fill/Size override the budget, e.g. Solid Size 50 rendering 15px thick at Depth 13). `sigma_z` also caps at `2·sigma_transverse` (split-only needle guard; jitter absorbs the remainder). The hidden-oracle slab (`stampRegion`) is stamped with this TOTAL, covering jitter + z-extent in lockstep. Legacy `thickness` files migrate losslessly (§11); fresh default 8.
- **N** for the stamp from the one executor formula (shared with glue): `max(areaTerm, coverageFloor)` clamped to `[4, 400]` — area term `density·kSplatsPerLogicalArea·regionAreaLogical` (logical-px calibration of the old world-area term) and an opacity-aware coverage floor (`coverageLambda`: density-implied accumulated-alpha target solved for the Poisson overlap mean), so shrinkage of the normalized dab requests more dabs instead of holes. A binding cap **compensates dab area** (tangent elongation scaled by solidness×tangent-strength, then in-plane growth bounded by `0.75·brushRadius` transverse, solidness-scaled aspect ceiling, and a hard semi-major bound of `1.5·brushRadius`) and flags `degraded` when compensation cannot preserve area — never a silent hole and never a streak (unbounded tangent growth here produced 225px semi-major ellipses at Size 50 — 4.5 brush radii — spiking out of the stroke at every direction change; the footprint bound + solidness gating are the regression fix). Diagnostics: opt-in `live/stamp` log (requested/uncapped/emitted/dropped-by-cap/compensated/degraded/spacing).
- **Hardness normalization (always)**: `sigma_transverse = fill·brushRadiusWorld / visualRadiusFactor(falloff)` where `visualRadiusFactor = 3·(1−edgeBand/2)` (≈2.86 Solid … 1.65 soft; 3σ quad in `splat.vert`, half-max contour vs the `mix(0.05,0.90,…)` band in `splat.frag` — shader constants, *not* `kEdgeSoftMin/Max`). The VISUAL radius is therefore `fill·brushRadius` at every Hardness — Hardness is edge falloff only. (The legacy overshoot-only `compensateFootprint` shrink is retained for the ribbon-recipe gate; the executor normalizes before fitting, so Solid's old `2.86·0.60 = 1.72` brush-radii visual overshoot — the root cause of its thin-stroke shrink/ribbon gaps — no longer occurs.)
- **WYSIWYG centre sampling**: centres sample within `radPx − visualTransverseDevicePx`; a stamp smaller than the visual disk shrinks only the transverse sigma (`fitTransverseToFootprint`), so one click is one intent-sized disk. `N` and the oracle footprint keep the original disk.
- `sprayHash01` with **click nonce** (from `centerPx`) and **advancing seed** (`m_splatSeed += kSeedStep`): repeated passes reshuffle and fill. Deterministic (hash-only, no RNG).
- Plane = **camera plane through mouse** (`centerDepth = max(0.05, cursorDepth())`); centres jitter along the **view normal** by `±jitterHalf` (screen position fixed).
- **Ellipsoid dab**: `scale = (sigma_tangent, sigma_transverse, sigma_z)` in the frame (X = stamp tangent orthonormalized to the final normal, Y = transverse, Z = final normal); `sigma_tangent = elongation·sigma_transverse` with elongation capped at `kMaxTangentialAspect` (2.5), gated by solidness (large Fill AND high Density) × tangent strength, and hard-bounded so the semi-major visual radius never exceeds `kMaxTangentVisualFootprintFrac·brushRadius` (1.5×) — Points/Mist/clicks stay isotropic at every Size (the former arbitrary-axis tangent growth under cap compensation at Size 50 was the visible stray-splat bug). **Fill** 0.05..0.70 is now the visual fraction above; **Relief** remains shading-only.
- `opacity = alfa·flow` (**Flow** per dab), `falloff = 1−Hardness` (edge `smoothstep` in `splat.frag`).
- `SplatVolume::emitSeeds` marks dirty cells; emission goes through `SplatLayers::emitSeedsActive`, which writes into the **active layer** volume (limited by global cap) and, if active is visible, does `push_back` at **end of composite** (mirror grows 1:1 in emission order). Only the active layer receives strokes; hiding/painting on a hidden layer does *auto-show* before 1st stamp (`ensureActiveVisible`, on press).

**Presets** (top of Splats page): **Points** (default), **Mist**, **Watercolor**, **Solid** — apply slider combinations with `setValue()`; touching a slider afterwards clears selection ("Custom" state, saved by `m_applyingPreset`). Tuples recalibrated for the executor semantics (Fill = visual radius fraction preserving the old rendered grain `fill·visualRadiusFactor` at reference Size 8, clamped to 70; Depth = old perceived total at Size 8): Points depth 10/fill 21, Mist 10/51, Watercolor 7/67, Solid 13/70 (hardness/alpha/density/flow unchanged).

### 5.2 Glue Splats (2D region → one cloud, on release)

`commitSplatGlueStroke` (`main_window.cpp`, dispatch in `startNextFrame` via `PendingKind::Glue`): the stroke 2D mask (EDT `<= 0`) defines region and bbox.
- **Contacts** — **pre-stroke** splats projected onto region, plus ray *front* (`sphereTraceModel`, now splats only). Both contact sources are now the **union over the effective-hit layers** (`hit && visible`, bases frozen at press in `m_glueHitBase`; the trace keeps the global minimum `t`, projected contacts need no ordering — frontmost wins in the field): hit layers decide **placement only** (trace front, projected contacts, depth field, hover plane, per-sample front and the never-behind/dilution sink clamp). The PCA surface normal, the neighbour AO count, the hidden-SDF oracle stamp/sample and emission stay **active-only** (`m_glueBase` gather; fallback to view normal / active oracle as before). An empty effective-hit set is a normal state: the field relaxes to the camera plane and the hover plane stays invalid.
- **Classic field (`DepthField`, default)** — variational `D(x,y)` over the full bbox (Gauss–Seidel + Huber IRLS + unilateral `D >= F`): glues locally to contacts, never behind *front*. The void relaxes to a robust plane fitted over the rasterised contact cells (`fitContactPlane`: Huber-IRLS least squares plus a frontal P90-residual offset, clamped per cell to the contact depth range) when contacts exist, so a wide gap between contacts bridges at contact depth/slope instead of sagging to the press-point plane; with no contacts it relaxes to the camera plane exactly as before. Fallback order for the prior: fitted contact plane → frozen hover plane → camera plane. **Cola em profundidade** scales `1/mu` (reach).
- **Sampling (executor-shaped)** — the base plan comes from the same `brushexec::resolve` as live stamps: N = `max(areaTerm, coverageFloor)` over the ORIGINAL mask area (logical px² via the canvas device-per-logical scale), capped by the footprint-scaled stamp cap (`400·regionArea/footprintArea`, clamped to `[4, kMaxSplatsPerStroke]`) with **area-preserving cap compensation / degraded flag** (§5.1); global cap enforced by `emitSeedsActive`. **Centre erosion is execution-only**: contacts, field, bbox, area, N and the oracle `stampRegion` keep the ORIGINAL mask EDT; only centre placement samples a shifted EDT (`edt + shiftPx`, shift = transverse visual radius in device px via `fitTransverseToInradius` — under normalization the visual transverse radius (`fill·brushRadius <= 0.70·brush`) fits the inradius outright, so the medial-**ribbon** shrink (`shift = kMedialBandFrac·inradius`, scale shrunk by the same fraction, visual == shift) is now only a guard for tiny brushes/cap compensation instead of Solid's everyday path). **Attempt budget** derives from the actual acceptance probability (`erodedArea/bboxArea`, 20x safety, `brushexec::samplingAttempts`) — the old ratio-capped budget could starve the count. **Plan-driven widening**: ANY shortfall (`sampled < N`, where the old retry fired only below `N/2` and silently emitted 50–100% partial strokes) halves shift + in-plane dab size together (visual stays == shift) and resamples (3 retries); a remaining shortfall is `degraded` in the log, never silent. Counters (opt-in `glue/commit` + `glue/emit`): requested (capped N), uncapped, sampled, emitted, dropped-by-cap, cap-compensated/degraded. **Depth** is the executor TOTAL budget (§5.1): jitter along the sample ray is `±jitterHalf`, the oracle slab is stamped with the total, and the over-front **sink/forward caps are Depth-budget fractions** (`brushexec::glueSinkWorld`: `0.10→1.00 × total` with Diluição; forward allowance `jitter·(1−dilution)`) — Fill no longer truncates the Depth budget over mass the way the old `sinkFrac·rEff` cap did. Per sample, the stroke **tangent** comes from the EDT structure tensor (`brushexec::edtScreenTangent`, coherence-gated; works on the medial axis where the raw EDT gradient vanishes) mapped screen→model; Solid-like intents elongate along it (`applyTangentialElongation` is shrink-capable: low coherence at joints/caps/blobs collapses the dab back toward isotropic and the semi-major is footprint-bounded, so no long axis survives where the tangent estimate is meaningless). The whole commit executes the press-frozen `PaintIntent` (`s.paint`): color/hardness/fill/density/flow/relief/dilution/glue-reach come from the intent, never from live members at release. Each pixel takes `sh = max(D(x,y), dFront_i)` (its own ray *front*), with thickness jitter along ray, limited so a stuck splat never sinks behind *front*. Debug: `glue/field` log (now including the fitted plane coefficients and contact-cell count); `glue/dump` CSV reads the field through the shared `at()`/`cellDepth()` API. The scalar `priorD` kept for the oracle slab is the fitted plane's value at the bbox midpoint when a plane was fitted, otherwise the frozen hover plane / camera plane; the hover midpoint contact is injected before rasterisation, so it participates in the fit like any other contact (a lone injected contact degenerates to the constant hover-depth prior).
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
- **ContextPanel** — one page per tool (`QStackedWidget`, index = enum order: `Splat`/`Flatten`/`Smooth`/`Erase`). Every slider is a **`SliderRow`** (`src/ui/slider_row.hpp/.cpp`: label + expanding slider + editable fixed-width spinbox; spinbox→slider sync is one-way behind a single `valueChanged`, so preset `setValue` and signal-blocked load-apply behave as with bare sliders, and `retranslateUi` relabels rows). The Splats **Depth** slider is absolute (0..100 TOTAL half-thickness in Size units, §5.1; recalibrated presets depth 10/10/7/13 and Fill 21/51/67/70 for Points/Mist/Watercolor/Solid). **Eraser** page has **Size** (`brushSizeChanged`), **Force** (`eraseStrengthChanged`, 0..100 → 0..1, default 100) and **Depth** (`eraseDepthChanged`, 0..100 → 0..1, default 100). **Splats** page additionally has **Glue mode** dropdown ("No glue"/"With glue", default classic "With glue") at top; sliders **Glue in depth** and **Dilution** inside collapsible **Glue** section, visible in glue mode (expanded by default). The Glue-in-depth slider means `1/mu` reach; followed by remaining splat controls (presets, Size/Color/Hardness/Alpha/Depth/Fill/Density/Flow/Relief) and **Render + Overlay** section (render modes, overlay, Black/White background).
- **main.cpp** — wires panel signals to window, including `glueModeChanged(GlueKind)` → `setGlueKind`, `splatGlueChanged` → `setSplatGlueStrength`, and `eraseStrengthChanged`/`eraseDepthChanged` → `setEraseStrength`/`setEraseDepth`; shortcut **Q** (sphere). Project settings persist the kind as int `glueKind` (0..2, validated on load; the removed film value 2 loads as Classic); legacy bool `glueMode` migrates (`true` → Classic, `false` → NoGlue, missing → Classic).

---

## 8. Constants

Splat constants live in `src/splat_config.hpp` (spatial cell, cap `kMaxSplats`, tile, slider defaults, `kSeedStep`, executor tunables — Depth split `kDepthJitterFrac`, sigma_z floors/caps, tangential/cap aspects, logical density, spacing bounds, dilution budget fractions; Eraser: `kEraseStrengthDefault`, `kEraseDepthDefault`, `kEraseCullEps`, `kEraseFrontTolScale`; Smooth fill: `kSmoothMaxFillPerStroke`). Hidden SDF oracle constants live in `src/sdf_config.hpp` (`kVoxelSize`, `kHalo`, `kEmpty`, `kBrick`, `kEps`, `kSurfBand`). Shader receives sizes at runtime via UBO.

---

## 9. Gates

Qt-free gates (no Qt, no Vulkan), each exits 0 on success: `splat_volume_gate` (incl. anisotropic `scale[3]` seed passthrough), `splat_covariance_gate`, `splat_spray_gate`, `splat_project_gate`, `splat_frame_gate`, `splat_glue_gate` (validates projection round-trip, rejection sampling, determinism, the Shepard sheet, keepFrontmost, the front clamp and the classic DepthField), `splat_seed_gate`, `splat_cover_gate` (executor-driven coverage: Solid thin/long/curved/size-50 in the glue sampling path and thin/long/curved in the live stamp path, Points/low intents sparse, sampled == requested, determinism), `splat_normal_gate`, `splat_sdf_oracle_gate`, `splat_modifier_gate` (validates the two-phase modifier core: EDT weight, front raster at a depth step, carve scenario, front-layer exclusion, determinism), `splat_erase_gate` (validates the behind-front erase band + one-shot cut + `removeCulled`), `splat_layers_gate` (validates layer model: single-layer regression, tail append, active-at-end, visibility/rebase, dirty mapping, compaction, global cap, determinism, hit-surface flag/effective set/no-relayout and the union gather with per-layer bases), `project_gate` (validates the `.yousplash` codec: layer/splat/oracle/hit round-trip, byte-identical re-serialization, transactional CRC/version/length rejection incl. hit byte > 1 and version 2, restore), `sdf_region_gate` (validates `stampRegion`, oracle core), `tool_intent_gate` (validates the §5.1/5.2 helpers: Depth Size-independence + proportionality + floor, lossless legacy migration values, visual factor vs the shader band, disk/thin footprint compensation + deterministic medial-band sampling, and the executor total-budget/visual-normalization/count invariants), `brush_executor_gate` (validates the executor core: Depth budget split + sigma_z floor/cap, hardness-normalized visual radius, orthonormal frame + quat, click-isotropic fallback, elongation policy, Density formula + cap compensation/degraded flag, dab-derived spacing, EDT structure-tensor tangents, thin-fit ribbon recipe, glue sink/forward budget fractions, determinism).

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
- **Ellipsoid dabs (resolved)**: brush dabs are now anisotropic ellipsoids from the executor (§5.1/5.2) — `sigma_z` from the Depth budget with an absolute visual anti-flicker floor (1.5 logical px, soft-capped by the total so the Depth invariant is exact) and a split-only relative cap (`2·sigma_transverse`), tangential elongation capped at 2.5× (6× only under cap compensation, scaled by solidness×tangent) and coherence-gated at joints. The gates assert the exact total, floor and aspects; a manual orbit pass at the thinnest allowed `sigma_z` / max aspect remains the final flicker check.
- **Solid-stroke completeness (fixed)**: root causes were the spherical visual overshoot (`2.86·fill` forcing shrink + medial-ribbon sampling on every thin Solid stroke), silent partial strokes (rejection sampling returning 50–100% of N with the retry gated at `< N/2`), safety caps with no compensation, and the dab-blind live spacing. The executor's hardness normalization + area-preserving cap compensation + acceptance-based attempt budget + any-shortfall widening + dab-derived spacing address all four; `glue/commit`/`live/stamp` logs now carry requested/uncapped/sampled/emitted/dropped-by-cap/degraded counters, and `splat_cover_gate` measures Solid coverage in both sampling paths. Follow-up regression (Size 50): cap compensation had grown the tangent axis to a 225px semi-major (aspect ceiling only), and the glue path's grow-only elongation kept that axis even at low-coherence samples — splats sticking out of the middle of the line. Fixed by the 1.5×brush-radius semi-major bound, solidness×strength-gated compensation, and shrink-capable per-sample elongation (`brush_executor_gate` Size-50 regression section; coverage at Size 50 stays ≥0.98 in both paths, now honestly flagged `degraded` where the legacy uncapped area demand cannot fit the bounds).
- Layers: only **flat** layers (no groups/folders); no layer opacity/blend nor duplication. Cap `kMaxSplats` is **global**, so one layer can exhaust others' budget (prototype limitation, consistent with current cap). A visibility/active/reorder change forces a **full composite re-upload** (rare, acceptable in on-demand render). Each layer has its **SDF oracle** (`SdfVolume`): bricks only allocated where painted, but for many heavy layers memory can grow — mitigation is moving to a **shared** oracle that follows active (follow-up). Painting on hidden layer does *auto-show* (documented policy; alternative "block" may be revisited).

---

## 11. Project files (`.yousplash`)

**File → Open… / Save / Save As…** (Ctrl+O / Ctrl+S / Ctrl+Shift+S) round-trips the full editable project: all layers (names, order, visibility, glue-hit flags, active layer, hidden layers included), every splat, each layer's hidden SDF oracle (`dist`/`color` bricks + merge radius), the advancing splat seed, and all camera/cursor/tool/brush/render/display settings. Window title shows the file name plus `*` when dirty (`TriangleWindow::projectStateChanged`); Open/New/close prompt Save/Discard/Cancel when dirty.

**Format v3** (`src/project_io.hpp/.cpp`, Qt-free, uncompressed): fixed header (magic `YOUPROJ\0`, `formatVersion`, `flags`, `headerSize`, `sectionCount`, `headerCrc32`), then CRC32-protected sections — `1` metadata (layerCount/active/nextLayerId/splatSeed prefix + opaque JSON settings owned by the app layer in `main.cpp`), `2` layer (repeated: UTF-8 name, visibility byte, glue-hit byte (validated ≤ 1), 20-float LE splats in `Splat` field order, merge radius, sorted oracle bricks as key + `dist[512]` + `color[512]`), `3` end terminator. Only version 3 is accepted; v2 (and v1) files are rejected as unsupported (no migration). Files written before the rename are rejected (`BadMagic`) with no migration. All integers/floats are explicit little-endian (never struct dumps); writing is deterministic (splats bucket-by-bucket with cell keys sorted in the app snapshot, bricks sorted by key in the codec), so re-serializing loaded data is byte-identical.

**Brush Depth key**: settings JSON writes `brush.depth` (int 0..100, §5.1). Load accepts it directly; legacy files with `brush.thickness` (0..1 fraction of Size) migrate losslessly at parse time (`depth = clamp(round(2·thickness·radius), 0, 100)`, radius already validated ≤ 50 — e.g. Size 50 × thickness 1.0 migrates exactly to 100); neither key defaults to 8. Codec/format version untouched (metadata JSON key migration only).

**Load is strict and transactional**: the whole file is validated into temporaries (magic/header CRC, version, section lengths + CRCs, layer/active ranges, global splat cap, duplicate brick keys, finiteness of every float, settings ranges/grid constants) and only swapped in on full success — any error leaves the current project untouched. Restore uses raw APIs, never `SplatSeed` emission (stored scales/bucketing must survive verbatim, not be re-derived from seeds): `SplatVolume::restoreFromSplats` re-buckets by current position and recomputes the AABB, `SdfVolume::restoreBrick` inserts without dirty-marking and grows bounds from brick coordinates, and `SplatLayers::replaceAll` ends in `relayout()` (composite + `localIndex` rebuild, full GPU re-upload). The app cancels transient stroke/glue state before the swap, applies settings through the existing setters plus signal-blocked `ContextPanel::applySettings`, and refreshes panels via `layersChanged`. Saves are atomic: write/flush a `<target>.tmp` in the target directory, then rename over the destination.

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
