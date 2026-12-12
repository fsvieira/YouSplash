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

// --- Splat model ------------------------------------------------------------
// Through-thickness flatness: scale.z = scale.xy * kFlat. Currently 1.0 so the
// splats are spherical (a sphere projects to a rotation-invariant circle, which
// avoids the thin-quad rasterisation flicker that a flattened disc shows while
// orbiting). The in-plane size is a fixed fraction of the emission cell; flat is
// fixed for the prototype (manual multi-resolution is a deliberate limitation).
inline constexpr float kFlat = 1.0f;

// --- Area-based random emission (SplatPaint) --------------------------------
// The cloud is N points placed uniformly at random (by area) inside the brush
// disk; N is driven by Densidade (density) as a fraction of the disk area, so
// the look is zoom-consistent. The splat radius is `fill * refHalfWidth` where
// `fill` is the Preenchimento slider (0.05..0.70); Profundidade -> random depth
// spread; Fluxo -> per-dab opacity; Dureza -> edge softness.
inline constexpr float kFillMin     = 0.05f; // Preenchimento slider range (min)
inline constexpr float kFillMax     = 0.70f; // Preenchimento slider range (max)
inline constexpr float kFillDefault = 0.10f; // Preenchimento default (r = fill*refHalfWidth)
inline constexpr float kFlowDefault = 1.0f;  // Fluxo default (per-dab opacity)
inline constexpr int   kMinSplatsPerStamp = 4;      // density -> N clamp (min)
inline constexpr int   kMaxSplatsPerStamp = 400;    // density -> N clamp (max)
inline constexpr float kSplatsPerArea     = 25000.0f; // N per world unit^2 at dens=1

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

// --- Brush Depth (Profundidade, splat cloud half-thickness) -----------------
// Independent of Size: Depth is the cloud HALF-thickness in the same logical
// (dpr=1) pixel units as the Size slider, so its range 0..100 spans twice the
// Size max (50) for every brush. The executor converts it with ONE helper
// (halfThicknessWorld) at all three emission sites; each site derives "world
// per logical px" from its own existing refHalfWidth scaling (glue: dpr and
// centerDepth/camDist factors; live: footprint radius already carries them),
// so the factors stay exactly as before and the value must NOT be multiplied
// by Size again. Legacy files carry a 0..1 thickness fraction of Size; the
// migration (main.cpp, radius already parsed) is lossless: radius <= 50 and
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

// World half-thickness for an absolute depth value, floored at `voxelFloor`
// (2*kVoxelSize at every emission site, as before). `worldPerLogicalPx` is the
// world size of ONE logical (dpr=1) pixel at the stroke depth — size-free.
inline float halfThicknessWorld(int depthPx, float worldPerLogicalPx, float voxelFloor) {
    const int d = std::max(kDepthMin, std::min(kDepthMax, depthPx));
    return std::max(voxelFloor, float(d) * std::max(0.0f, worldPerLogicalPx));
}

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
// the footprint instead of overshooting it?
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

// --- Forward shading (splat.vert/.frag) -------------------------------------
// Each splat carries a model-space surface normal + a baked AO + a baked
// relief (offset 19). The fragment shader perturbs the normal per pixel with
// a subtle radial "dome" in the splat's tangent plane: 0 = flat disk (shades
// as the mass surface), >0 = a rounded dab. Relief is captured from the
// Relevo slider at emission time (per splat, like falloff/AO), so moving the
// slider never re-shades already-painted splats. `kAmbient` is the constant
// term of the diffuse mode; `kAoStrength` (below, in params2.y) scales the AO
// application, so a strength of 0 ignores the baked AO entirely.
inline constexpr float kReliefDefault = 0.25f; // Relevo default (dab dome); also the SplatSeed default
inline constexpr float kReliefMax     = 1.0f;  // Relevo slider upper bound
inline constexpr float kAmbient       = 0.35f; // diffuse ambient term (shader mirror)

// --- SDF oracle (normals/AO from the SDF gradient, per splat) ---------------
// The oracle (src/splat_oracle.hpp) overrides a splat's normal/AO with the real
// SDF surface wherever there is MASS near the point (d < kEmpty - gradEps), with
// NO band cutoff, so deep-interior splats also adopt the nearest face normal
// (the gradient points to the nearest surface even inside the solid). Off the
// mass (spray in air) the caller keeps its view/PCA fallback. The normal is the
// normalized SDF gradient (outward, 6 taps); AO is N taps sampled along that
// normal (crevice -> occ -> darker). All in world units via
// SdfVolume::voxelSize(). Deterministic, Qt-free, reused by the gates.
inline constexpr float kSdfGradEps     = 1.0f;  // gradient epsilon = eps*voxelSize
inline constexpr int   kSdfAoSteps     = 4;     // AO taps along the normal
inline constexpr float kSdfAoStepScale = 2.0f;  // h_i = scale*i*voxelSize (world)
inline constexpr float kSdfAoStrength  = 6.0f;  // ao = 1 - strength*occ
inline constexpr float kSdfAoMin       = 0.35f; // darkest AO (deep crevice)

// --- SplatGlue dilution -----------------------------------------------------
// Diluição (slider 0..1): how far a splat centre may sink behind the front
// (clamp on the symmetric thickness jitter). 0 = current behaviour (shallow
// clamp kGlueSinkRadiusFrac, splats pile up on top); 1 = deep sink
// (kDilutionSinkMax radii) so the splats settle inside the existing mass and
// only densify it instead of growing the silhouette. In between interpolates.
inline constexpr float kDilutionDefault  = 0.0f; // 0 = current (stack on top)
inline constexpr float kDilutionMax      = 1.0f; // slider 0..100 -> 0..1
inline constexpr float kDilutionSinkMax  = 3.0f; // sink depth (radius units) at dilution 1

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