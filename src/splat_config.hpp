#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

// Single source of truth for the persistent-splat (3D Gaussian Splatting)
// constants shared between C++ and GLSL. The GLSL side receives the runtime
// values (tile size, max splats, etc.) via a push-constant / UBO; the fixed
// sizes below are compiled into C++ only, so the two sides cannot desync on
// them (the shader derives everything it needs from the push constants).
//
// This mirrors the style of src/sdf_config.hpp: one place to tune the prototype,
// Qt-free so the gates can include it without Qt or Vulkan.
namespace splatcfg {

// --- Spatial buckets (CPU storage) ------------------------------------------
// The CPU source of truth is a hash map from a spatial cell to the splats whose
// center falls in it. The cell size is deliberately a few splat radii across so
// a stroke touches a bounded number of cells and the dirty set stays local.
inline constexpr float kCellSize = 0.02f;   // world units per bucket cell edge

// --- GPU persistent buffer --------------------------------------------------
// Fixed device-local capacity (a free-list reuses slots, like the atlas). The
// count grows until this cap; further splats are dropped (prototype limitation,
// documented in ARCH.md). 1 MiB of 15-float splats ~= 75k splats; 1<<20 is the
// hard ceiling the free-list is sized to.
inline constexpr int   kMaxSplats = 2 << 20; // hard cap on resident splats

// --- Area-based random emission (SplatPaint) --------------------------------
// The cloud is N points placed uniformly at random (by area) inside the brush
// disk; N is driven by Densidade (density) as a fraction of the disk area, so
// the look is zoom-consistent. The executor (src/brush_executor.hpp) turns the
// Preenchimento slider (0.05..0.70) into a hardness-normalized dab sigma (its
// VISUAL radius is `fill * brushRadius`, independent of Hardness); Profundidade
// is the TOTAL cloud half-thickness budget (centre jitter + z-extent, see the
// executor); Fluxo -> per-dab opacity; Dureza -> edge softness only.
inline constexpr float kFillMin     = 0.05f; // Preenchimento slider range (min)
inline constexpr float kFillMax     = 0.70f; // Preenchimento slider range (max)
inline constexpr float kFillDefault = 0.10f; // Preenchimento default (visual radius = fill*brushRadius)
inline constexpr float kFlowDefault = 1.0f;  // Fluxo default (per-dab opacity)
inline constexpr int   kMinSplatsPerStamp = 4;      // density -> N clamp (min)
inline constexpr int   kMaxSplatsPerStamp = 400;    // density -> N clamp (max)
// Legacy world-space density (N per world unit^2 at dens=1). Kept only as the
// calibration reference for kSplatsPerLogicalArea below (the value the old
// world formula produced per logical px^2 at the reference stroke depth:
// 25000 * (2*3*tan(22.5deg)/800)^2 ~= 0.24); emitters no longer use it.
inline constexpr float kSplatsPerArea     = 25000.0f; // N per world unit^2 at dens=1 (legacy)
// Executor density calibration: the area-derived layer count is
// lambda_area = Density * kSplatsPerLogicalArea * dabAreaPx2 (bounded by
// kMaxLambda below — the per-area term no longer emits an unbounded count).
inline constexpr float kSplatsPerLogicalArea = 0.24f; // N per logical px^2 at dens=1 (executor)

// SplatGlue defers the whole stroke to one commit on mouse-up, so a long drag
// covers a large area and N (area-driven) can blow up. This is the per-stroke
// cap: the effective density saturates once N hits it (the look stays a cloud,
// just bounded). Separate from kMaxSplatsPerStamp (the per-stamp live cap).
inline constexpr int   kMaxSplatsPerStroke = 8192;  // hard cap on splats per stroke

// --- Edge softness (Dureza) -------------------------------------------------
// `Splat::falloff` (offset 14) carries the per-splat edge softness s in [0,1]:
// 0 = a wide, very soft edge, 1 = a crisp edge. The fragment shader maps s to a
// smoothstep band (kEdgeSoftMin..kEdgeSoftMax). Dureza drives it: soft = 1 - hardness.
inline constexpr float kEdgeSoftMin = 0.0f; // softness at Dureza = 1 (crisp)
inline constexpr float kEdgeSoftMax = 1.0f; // softness at Dureza = 0 (very soft)

// --- Brush Depth (Profundidade, TOTAL splat cloud half-thickness) -----------
// Independent of Size: Depth is the TOTAL cloud half-thickness at the stroke
// plane — centre jitter PLUS the ellipsoid z-extent (visualRadiusFactor *
// sigma_z) — in the same logical (dpr=1) pixel units as the Size slider, so
// its range 0..100 spans twice the Size max (50) for every brush. The executor
// (src/brush_executor.hpp) splits this one budget between jitter and sigma_z
// (kDepthJitterFrac below; the split may depend on Fill, the total never
// does), so the same depthPx means the same total thickness in every
// preset/mode/Size — unlike the old spherical model, where the sphere
// extent (fill-dependent) added on top of the jitter. The conversion helper (halfThicknessWorld) is shared by
// both placement strategies; each site derives "world per logical px" from
// its own existing refHalfWidth scaling (glue: dpr and centerDepth/camDist
// factors; live: footprint radius already carries them), so the factors stay
// exactly as before and the value must NOT be multiplied by Size again.
// Legacy files carry a 0..1 thickness fraction of Size; the migration
// (main.cpp, radius already parsed) is lossless: radius <= 50 and
// thickness <= 1 always land in 0..100.
inline constexpr int kDepthMin     = 0;
inline constexpr int kDepthMax     = 100;
inline constexpr int kDepthDefault = 8; // preserves the old default look (radius 8 x thickness 0.5)

// Migrate a legacy 0..1 thickness fraction to the absolute depth value at the
// given (already validated) brush radius: depth = clamp(round(2*t*radius)).
inline int legacyThicknessToDepth(float thickness, int radiusPx) {
    const float t = std::max(0.0f, std::min(1.0f, thickness));
    const int r = std::max(0, radiusPx);
    const int d = int(std::lround(2.0f * t * float(r)));
    return std::max(kDepthMin, std::min(kDepthMax, d));
}

// TOTAL world half-thickness for an absolute depth value, floored at
// `voxelFloor` (2*kVoxelSize at every emission site, as before).
// `worldPerLogicalPx` is the world size of ONE logical (dpr=1) pixel at the
// stroke depth — size-free. This is the whole Depth budget: the executor
// guarantees jitterHalf + visualRadiusFactor*sigma_z == this value exactly
// (the anti-flicker sigma_z floor is absolute and soft-capped by the budget).
inline float halfThicknessWorld(int depthPx, float worldPerLogicalPx, float voxelFloor) {
    const int d = std::max(kDepthMin, std::min(kDepthMax, depthPx));
    return std::max(voxelFloor, float(d) * std::max(0.0f, worldPerLogicalPx));
}

// --- Brush executor (src/brush_executor.hpp) --------------------------------
// Depth split: this fraction of the total budget goes to centre jitter; the
// rest buys the ellipsoid z-extent (sigma_z = rest/visualRadiusFactor). The
// split is then clamped only by the absolute visual floor and the relative
// cap below, and jitter always absorbs the remainder — so
// jitter + visualRadiusFactor*sigma_z == total holds EXACTLY, at every
// Fill/Size: Fill (and Size/elongation entering through the in-plane sigmas)
// can no longer change the perceived thickness, only the split.
inline constexpr float kDepthJitterFrac = 0.50f; // jitter share of the Depth budget
// Absolute anti-flicker floor for sigma_z, in VISUAL (rendered) logical px:
// the z-extent of a dab never collapses below this (soft-capped by the total
// budget itself, so the invariant above is never violated — at tiny depths
// the floor simply takes the whole budget and jitter goes to 0). Deliberately
// NOT relative to sigma_xy: the old relative floor (0.20*sigma_tangent) let
// Fill/Size/elongation override the Depth budget (e.g. Solid Size 50 rendered
// 15px thick at Depth 13).
inline constexpr float kMinSigmaZVisualLogicalPx = 1.5f; // V*sigma_z >= x logical px (soft-capped by total)
// Split-only cap (orbit safety, ARCH §10): sigma_z must not become a long
// prolate spike along the normal for tiny dabs in a deep budget. This only
// shifts budget from sigma_z to jitter — the total is unaffected.
inline constexpr float kMaxSigmaZFactor = 2.0f;  // sigma_z <= x * sigma_transverse
inline constexpr float kMaxTangentialAspect = 2.5f; // sigma_tangent / sigma_transverse cap
inline constexpr float kMaxCapAspect = 6.0f;        // cap-compensation aspect ceiling (solidness-scaled)
// Hard footprint bound on the tangential VISUAL radius: a dab's semi-major
// axis never exceeds this multiple of the brush radius. Without it, cap
// compensation at Size 50 grows the tangent to ~225 logical px (4.5 brush
// radii) — ellipses that spike out of the stroke at every direction wobble,
// joint and stroke end ("splats coming out of the line").
inline constexpr float kMaxTangentVisualFootprintFrac = 1.5f; // visualTangent <= x * brushRadius
// Absolute shape bounds (brush-quality plan): shape precision is budgeted in
// ABSOLUTE logical px, not only as fractions of Size. Below the knee the
// transverse visual radius is exactly fill*Size (byte-identical small-Size
// behaviour); above it a soft (exponential) knee bends the radius toward the
// asymptote, so the Fill slider keeps a small effect at large Sizes instead
// of going dead against a hard clamp. The tangential semi-major is bounded
// by min(kMaxTangentVisualFootprintFrac*Size, kMaxTangentVisualLogicalPx).
inline constexpr float kVisualTransverseKneeLogicalPx = 12.0f; // identity below this visual radius
inline constexpr float kMaxVisualTransverseLogicalPx  = 18.0f; // soft-knee asymptote (never reached)
inline constexpr float kMaxTangentVisualLogicalPx     = 24.0f; // absolute semi-major ceiling
// Bounded layer count: the area-derived mean layer count lambda_area
// (= Density*kSplatsPerLogicalArea*dabArea, historically unbounded so it
// grew with Size^2 and made cap compensation the normal path at large
// Sizes) is capped here; the opacity-aware coverage floor (coverageLambda)
// can still ask for more. See brush_executor.hpp resolve().
inline constexpr float kMaxLambda = 16.0f; // cap on the area-derived layer count
// Cap compensation never grows the transverse visual radius past this
// fraction of the brush radius (the centre band stays at least the medial
// ribbon width); extra area goes into tangential elongation instead.
inline constexpr float kCapCompMaxTransverseFrac = 0.75f;
// Smallest rendered dab (visual radius, logical px): tiny brushes keep a
// visible dot instead of collapsing to sub-pixel points.
inline constexpr float kMinVisualRadiusLogicalPx = 1.5f;
// Tangential elongation ("solidness") ramps: elongation only pays where the
// dabs are large AND dense (Solid-like intents); Points/Mist stay isotropic.
inline constexpr float kElongGrainLo = 0.25f, kElongGrainHi = 0.60f;     // Fill ramp
inline constexpr float kElongDensityLo = 0.55f, kElongDensityHi = 0.90f; // Density ramp
// Live stamp spacing (logical px) is clamped between these fractions of the
// brush radius and driven by the transverse visual radius in between, so
// per-pass build-up does not vary with Fill/Size alone.
inline constexpr float kSpacingMinFootprintFrac = 0.25f;
inline constexpr float kSpacingMaxFootprintFrac = 0.75f;

// --- Rendered (visual) splat radius vs scale --------------------------------
// The vertex shader draws a quad of half-extent 3*sqrt(eigenvalue)
// (splat.vert) and the fragment keeps alpha ~1 until r ~= 1 - edge/2 of that
// quad (splat.frag: `edge = mix(0.05, 0.90, falloff)`, cov = 1 - smoothstep(
// 1-edge, 1, r)). The half-max contour therefore sits at
// 3*(1 - edgeBand/2) * scale. NOTE: the shader band constants (0.05/0.90) are
// hardcoded in GLSL and are NOT splatcfg::kEdgeSoftMin/Max above (0/1, a
// different meaning: the baked per-splat falloff range). This CPU mirror is
// only for footprint compensation; the shaders are not edited.
inline float edgeBand(float falloff) {
    const float f = std::max(0.0f, std::min(1.0f, falloff));
    return 0.05f + (0.90f - 0.05f) * f;
}
inline float visualRadiusFactor(float falloff) {
    return 3.0f * (1.0f - edgeBand(falloff) * 0.5f);
}

// Footprint compensation for one disk/stroke of footprint radius `radiusPx`
// painted with splats of scale `splatRadiusPx` (same px units): where may
// centres go, and how big may the splats be, so the RENDERED disks reconstruct
// the footprint instead of overshooting it? LEGACY helper (kept for the
// ribbon-recipe gate assertions): the executor now hardness-normalizes the
// dab sigma BEFORE fitting (brush_executor.hpp), so the overshoot branch
// here is only reached for tiny brushes / cap compensation, not for Solid.
//   * visual <= radius: centres sample within `sampleRadiusPx` (= radius -
//     visual, i.e. at least one visual radius inside the footprint edge) and
//     the splat scale is unchanged.
//   * visual >  radius (thin footprint): centres go to the centre only
//     (sampleRadiusPx = 0) and the scale shrinks by radius/visual so the
//     visual disk exactly fits the footprint.
struct FootprintComp {
    float sampleRadiusPx = 0.0f;         // max centre offset from footprint centre
    float effectiveSplatRadiusPx = 0.0f; // splat scale to emit (after shrink)
    float visualRadiusPx = 0.0f;         // rendered radius of the emitted splat
};
inline FootprintComp compensateFootprint(float radiusPx, float splatRadiusPx, float falloff) {
    FootprintComp c;
    if (!(radiusPx > 0.0f) || !(splatRadiusPx > 0.0f))
        return c;
    const float visual = visualRadiusFactor(falloff) * splatRadiusPx;
    if (visual <= radiusPx) {
        c.sampleRadiusPx = radiusPx - visual;
        c.effectiveSplatRadiusPx = splatRadiusPx;
        c.visualRadiusPx = visual;
    } else {
        c.sampleRadiusPx = 0.0f;
        c.effectiveSplatRadiusPx = splatRadiusPx * radiusPx / visual;
        c.visualRadiusPx = radiusPx;
    }
    return c;
}

// Medial-ribbon fraction for the thin-stroke fallback (glue commit): when the
// visual disk exceeds the region inradius, centres sample on a ribbon at
// depth >= kMedialBandFrac*inradius instead of the exact medial line
// (shift == inradius accepts only pixels attaining the raster EDT maximum —
// sparse clusters that leave intermittent gaps). The splat scale shrinks by
// the same fraction, so the emitted visual radius equals the shift and the
// footprint still fits: ribbon half-width (1-frac)*R + visual frac*R = R
// covers the full stroke width with zero overshoot.
inline constexpr float kMedialBandFrac = 0.75f;

// --- Ambient occlusion (baked per stamp from local density) -----------------
// `Splat::ao` (offset 18) is a cheap per-stamp occlusion in [kAoMin,1] derived
// from the number of neighbours within kAoRadiusScale * brushRadius: a dense
// neighbourhood (crevice / thick mass) darkens, an open one stays bright. It is
// what makes relief read without a depth buffer or shadow map. Deterministic.
inline constexpr float kAoRefCount    = 48.0f; // neighbours that give ~half AO
inline constexpr float kAoMin         = 0.40f; // darkest AO (dense crevice)
inline constexpr float kAoStrength    = 1.0f;  // 0 = off, 1 = full (density AO)
inline constexpr float kAoRadiusScale = 2.0f;  // AO query radius = scale * brush radius

// --- Normal estimation (neighbor PCA at emission) ---------------------------
// New splats get their normal from a Gaussian-weighted PCA of neighboring
// splat positions (existing active-layer splats plus this stroke/stamp's own
// placed positions), blended continuously with a coherent fallback (glue:
// per-stroke PCA/view normal; live: view normal). Rn is derived per site as
// max(kNormalNeighborScale * visualTransverseWorld, kNormalNeighborFloor).
inline constexpr float kNormalNeighborScale = 2.0f; // Rn = scale * visual transverse radius
inline constexpr float kNormalNeighborFloor = 4.0f * kCellSize; // mirrors the Smooth Rn floor
inline constexpr int   kNormalFullNeighborCount = 8; // neighbors for full confidence

// --- Forward shading (splat.vert/.frag) -------------------------------------
// Each splat carries a model-space surface normal + a baked AO + a baked
// relief (offset 19). The fragment shader perturbs the normal per pixel with
// a subtle radial "dome" in the splat's tangent plane: 0 = flat disk (shades
// as the mass surface), >0 = a rounded dab. Relief is captured from the
// Relevo slider at emission time (per splat, like falloff/AO), so moving the
// slider never re-shades already-painted splats. `kAoStrength` (in params2.y)
// scales the AO application, so a strength of 0 ignores the baked AO entirely.
//
// Preview shading is hue-preserving: every coloured mode is `albedo * shade`
// with a single scalar shade clamped to [0,1] (see src/splat_shading.hpp;
// GLSL mirror in shaders/splat.frag -- keep in sync). The Light slider
// (params2.x, 0..1) drives only the diffuse floor and the MatCap-color
// contrast; it does not affect Unlit, MatCap-no-color or Neutral (fixed
// mid/solar reference shade, shared with the optional PLY bake for unlit
// viewers; see kNeutral* below).
inline constexpr float kReliefDefault = 0.25f; // Relevo default (dab dome); also the SplatSeed default
inline constexpr float kReliefMax     = 1.0f;  // Relevo slider upper bound

// Neutral (final-colour) reference shade, shared by the Neutral preview mode
// and the optional PLY bake (src/ply_export.cpp). NOT modelling contrast:
// a wrap diffuse with a high ambient floor and heavily attenuated AO, so
// albedo reads close to how an external engine with lighting would show it.
// Calibration (AO = 1): aligned -> 1.00, frontal identity-orbit ndl ~= 0.78
// -> ~= 0.91, perpendicular -> ~= 0.59, opposed -> kNeutralAmbient (0.45).
inline constexpr float kNeutralAmbient   = 0.45f; // shade floor (ndl = -1)
inline constexpr float kNeutralWrap      = 0.35f; // wrap softening of dot(N,L)
inline constexpr float kNeutralAoStrength = 0.30f; // AO attenuation inside neutralShade

// Preview-only tunables (GLSL mirror in shaders/splat.frag -- keep in sync;
// CPU mirror + gate in src/splat_shading.hpp / tests/splat_shading_gate.cpp).
inline constexpr float kLightStrengthDefault = 0.70f; // Light slider default (70%)
inline constexpr float kDiffuseFloorSoft     = 0.55f; // diffuse floor at Light = 0
inline constexpr float kDiffuseFloorHard     = 0.08f; // diffuse floor at Light = 1
inline constexpr float kDiffusePow           = 1.30f; // contrast curve on max(dot(N,L),0)
inline constexpr float kAoPreviewPow         = 1.25f; // exponent on already strength-mixed AO (preview)
inline constexpr float kDiffuseRim           = 0.10f; // fresnel raises the scalar shade (not additive white)
inline constexpr float kMatcapFloorSoft      = 0.45f; // MatCap-color base floor at Light = 0
inline constexpr float kMatcapFloorHard      = 0.22f; // MatCap-color base floor at Light = 1
inline constexpr float kSheenMin             = 0.02f; // tinted sheen amplitude at Light = 0
inline constexpr float kSheenMax             = 0.15f; // tinted sheen amplitude at Light = 1

// Glue contact tolerance (device px): a sample/contact at screen distance
// <= brushTolPx from a projected splat counts as covering it (the front
// query and the DepthField contact raster). The tolerance bridges the gaps
// between splat disks, which are a few px — it does NOT need to scale with
// the brush forever: uncapped (0.5*width), Size 50 at dpr 2 tolerated 100
// device px, letting contacts pin the field/front from a full brush width
// away. Capped in absolute device px; Size <= ~16 at dpr 2 is unchanged.
inline constexpr float kBrushTolMaxPx = 32.0f; // device px ceiling for brushTolPx()
inline float brushTolPx(float widthPxDev) {
    return std::min(kBrushTolMaxPx, std::max(4.0f, 0.5f * widthPxDev));
}
// EDT structure-tensor tangent window ceiling (device px, brush_executor::
// edtScreenTangent): the window scales with stroke width up to this bound.
// Widening it to 40px was evaluated under the brush-quality plan and
// REJECTED on gate evidence: at window 40 the Size-25 glue overshoot rose
// 3.2->4.2px and the Size-50 glue undershoot 6.4->7.8px (the wider tensor
// window reaches stroke ends/bends and misreads the tangent there), while
// curved-stroke metrics were unchanged — so the historical 20px ceiling
// stays. Cost is per-commit, not per-move, either way.
inline constexpr int kEdtTangentWindowMaxPx = 20;

// --- SplatGlue dilution -----------------------------------------------------
// Diluição (slider 0..1): how far a splat centre may sink behind the front
// (clamp on the thickness jitter), expressed as a FRACTION OF THE DEPTH
// BUDGET (total half-thickness), not of the dab radius — Fill must not
// truncate the Depth budget over existing mass. 0 = shallow sink (splats
// pile up on top); 1 = deep sink (centre may sit a full budget behind the
// front) so the splats settle inside the existing mass and only densify it
// instead of growing the silhouette. In between interpolates.
inline constexpr float kDilutionDefault      = 0.0f; // 0 = current (stack on top)
inline constexpr float kDilutionMax          = 1.0f; // slider 0..100 -> 0..1
inline constexpr float kDilutionSinkMinFrac  = 0.10f; // sink at dilution 0 (x total half-thickness)
inline constexpr float kDilutionSinkMaxFrac  = 1.0f;  // sink at dilution 1 (x total half-thickness)

// --- Smooth brush (Suavizar) ------------------------------------------------
// The Smooth brush rebuilds a single surface without removing or merging splats:
// each splat is pulled onto the local mean plane of its neighbours (position PCA)
// and relaxed tangentially within that plane, optionally densifying sparse regions
// ("Preencher"). Qt-free so src/splat_smooth.hpp and the gate share the tunables.
inline constexpr float kSmoothTangential     = 0.35f; // in-plane relax factor (kT)
inline constexpr float kSmoothStepMaxScale   = 0.5f;  // clamp |step| <= scale * R
inline constexpr float kSmoothNeighborScale  = 0.5f;  // Rn = max(scale * R, 4*kCellSize)
inline constexpr int   kSmoothTargetNeighborsMax = 8; // neighbours target at fill = 1
inline constexpr int   kSmoothEmitPerSplat    = 2;    // new splats per sparse source
inline constexpr float kSmoothEmitRadiusScale = 0.6f; // emit offset <= scale * Rn
// Per-stroke fill cap for the two-phase Smooth commit (one-shot on release):
// sized near kMaxSplatsPerStroke, replacing the old per-stamp budget now
// that a whole drag becomes a single snapshot step.
inline constexpr int   kSmoothMaxFillPerStroke = 8192;

// --- Eraser (Eraser) ------------------------------------------------------
// Two-phase modifier commit (src/splat_modifier.hpp): the eraser carves
// `depth = Profundidade * R_splat` behind the visible front captured from
// the pre-stroke splats, lowering opacity by strength * w once per stroke.
// On commit the splats at/below kEraseCullEps are physically removed
// (compaction) and the GPU mirror is rebuilt. Qt-free tunables shared with
// the modifier core and the gates (kEraseFrontTolScale).
inline constexpr float kEraseStrengthDefault = 1.0f;          // Força default (opacity cut per stroke)
inline constexpr float kEraseDepthDefault    = 1.0f;          // Profundidade default (depth = x*R_splat)
inline constexpr float kEraseCullEps         = 1.0f / 255.0f; // opacity <= this is compacted away
inline constexpr float kEraseFrontTolScale   = 0.5f;          // front tolerance = x * kCellSize

// --- Advancing seed ---------------------------------------------------------
// Each stamp/stroke advances this by kSeedStep so repeated passes over the same
// pixels reshuffle (fill in) instead of coinciding. Gates pass a fixed seed.
inline constexpr uint32_t kSeedStep = 0x9E3779B9u;

} // namespace splatcfg