#pragma once

#include "splat_layers.hpp"

#include <cstdint>
#include <span>
#include <vector>

// PLY export codec for visible splats (standard 3DGS `point_cloud.ply`
// convention). Qt-free and Vulkan-free so tests/ply_export_gate.cpp can
// validate the transform and encoding without the app. All floats in the
// binary body are written little-endian field by field (never struct dumps)
// for Linux/Windows portability, mirroring src/project_io.cpp.
//
// Header (plain ASCII, `\n` line endings):
//   ply
//   format binary_little_endian 1.0
//   element vertex N
//   property float x
//   property float y
//   property float z
//   property float nx
//   property float ny
//   property float nz
//   property float f_dc_0
//   property float f_dc_1
//   property float f_dc_2
//   property float opacity
//   property float scale_0
//   property float scale_1
//   property float scale_2
//   property float rot_0
//   property float rot_1
//   property float rot_2
//   property float rot_3
//   end_header
// Body: 17 little-endian float32 per vertex, no faces, no f_rest_* (the
// internal model has no SH beyond degree 0). `falloff`, `ao` and `relief`
// have no standard 3DGS property and are not written (SuperSplat would
// preserve custom properties but not use them to reproduce the internal
// shader profile). Order per splat inside serializePly (input untouched,
// per-splat copy): (a) bake colour from the original splat if enabled,
// (b) apply the alpha-profile scale factor if enabled, (c) always apply
// Rz(180 deg), (d) run the existing writers (incl. their clamps).
//
// Orientation — Rz(180 deg), always applied (no option): SuperSplat
// expects the standard 3DGS PLY convention (-Y up) and compensates on load
// with a 180 deg rotation about Z (diag(-1,-1,1)) to match PlayCanvas's
// +Y-up convention. YouSplash model space is +Y up, so exporting verbatim
// made SuperSplat rotate the scene 180 deg in-plane (upside down and
// left-right flipped). Pre-rotating by Rz(180 deg) exactly cancels that
// load rotation; it is a proper rotation (det +1), unlike flipping only
// Y which would mirror X in SuperSplat. Accepted trade-off: literal
// Y-up viewers without the 3DGS convention see the scene rotated
// 180 deg in-plane.
//
// Field mapping (internal Splat -> PLY, after the per-splat steps above):
//   x,y,z      <- Rz180 . pos = (-pos.x, -pos.y, pos.z)
//   nx,ny,nz   <- Rz180 . normal = (-nx, -ny, nz), renormalized
//                 (zero vector stays zero)
//   f_dc_i     <- (clamp(rgb'_i, 0, 1) - 0.5) / kPlyShC0, where rgb' is the
//                 optionally baked colour (see bakedRgb below)
//   opacity    <- logit ln(o / (1 - o)), o clamped to [kPlyOpacityEps, 1 - kPlyOpacityEps]
//                 (unchanged by the profile compensation)
//   scale_i    <- ln(max(scale_i * factor, kPlyMinScale)), factor = 1 when
//                 profile compensation is off, else profileScaleFactor(falloff)
//   rot_0..3   <- quat' = qz180 (x) quat reordered xyzw -> wxyz, renormalized
//                 qz180(xyzw) = (0,0,1,0); quat'(xyzw) = (-quat.y, quat.x,
//                 quat.w, -quat.z), i.e. R' = diag(-1,-1,1) . R. A degenerate
//                 near-zero quat becomes the rotated identity (still qz180),
//                 not the unrotated identity.
//
// Official export is RAW by default (bakeShading = false): pure colour +
// normals, so an external engine/viewer with lighting applies its light
// exactly once. Baked shading is an extra for unlit 3DGS viewers (which
// render Gaussians without lighting), only if bakeShading is enabled:
//   Lc   = normalize(kCanonicalLight)   // YouSplash MODEL space, canonical
//                                       // (identity-orbit) light; deliberately
//                                       // independent of the current orbit
//   N    = normalize(normal)            // degenerate -> (0,0,1), mirroring
//                                       // the fallback in splat.vert:116-118
//   ao   = mix(1, clamp(ao_splat,0,1), splatcfg::kAoStrength)
//                                       // already strength-mixed AO input
//   rgb' = rgb * neutralShade(dot(N, Lc), ao)
//                                       // shared Neutral formula (see
//                                       // splat_shading.hpp / splatcfg::kNeutral*):
//                                       // wrap diffuse + ambient, attenuated AO,
//                                       // no fresnel/pow modelling curve; then
//                                       // putShDc clamps to [0,1]
// The relief dome and the fresnel term are dropped (not representable
// per-splat; centre-normal approximation); the current render mode is
// ignored (always the neutral formula). Colour is computed BEFORE
// Rz(180 deg) with the model-space light, so it is rotation-invariant;
// never bake the pre-rotation normal against the unrotated light after
// step (c). Cast (object-to-object) shadows cannot be produced from
// existing data and are out of scope.
//
// Alpha-profile compensation (only if PlyExportOptions::compensateProfile):
// the internal alpha is a plateau + smoothstep over a 3-sigma quad
// (shaders/splat.vert:95-96, shaders/splat.frag:40-42), not the external
// Gaussian exp(-d^2/(2 sigma'^2)). Matching half-maximum radii: internal
// a(d) = o * (1 - smoothstep(1-e, 1, d/(3 sigma))) has half-max at
// d = 3 sigma (1 - e/2) with e = mix(kEdgeBandMin, kEdgeBandMax,
// clamp(falloff,0,1)); the Gaussian has half-max at d = sigma' *
// sqrt(2 ln 2). Hence factor(falloff) = 3 * (1 - e/2) / sqrt(2 ln 2),
// applied uniformly to all 3 axes, before the kMinScale log guard.
// Opacity is unchanged (centre alpha already matches). Note
// kEdgeBandMin/Max below are the SHADER band (splat.frag:40), not
// splatcfg::kEdgeSoftMin/Max (the emission-time falloff range).
//
// Accepted losses: relief dome, fresnel, cast shadows (never existed in
// YouSplash), and `falloff`/`ao`/`relief` as PLY properties (not written).

namespace plyexport {

// Spherical-harmonics DC constant (viewers recover rgb = 0.5 + C0 * f_dc).
inline constexpr double kShC0 = 0.28209479177387814;
// Opacity clamp for the logit: sigmoid round-trips o=1 to 1 - 1e-6.
inline constexpr double kOpacityEps = 1e-6;
// Minimum scale before the log (guards 0/negative scales from restored data).
inline constexpr double kMinScale = 1e-12;
// Length below which a quat/normal is treated as degenerate.
inline constexpr double kVectorEps = 1e-12;
// Number of float32 properties per vertex.
inline constexpr size_t kVertexFloats = 17;

// Canonical light direction in YouSplash MODEL space (unnormalized), mirroring
// the world light (0.4, 0.5, 0.8) in src/main_window.cpp:1243 read at the
// identity orbit. Deliberately independent of the current orbit so an
// export is deterministic; bakedRgb() normalizes it.
inline constexpr double kCanonicalLight[3] = { 0.4, 0.5, 0.8 };
// Quad extent in sigmas, mirroring shaders/splat.vert:95 (3.0 * sqrt(lambda)).
inline constexpr double kQuadSigmaRadius = 3.0;
// Smoothstep band of the internal alpha profile, mirroring
// shaders/splat.frag:40: edge = mix(0.05, 0.90, clamp(falloff, 0, 1)).
// (splatcfg::kEdgeSoftMin/Max instead bound the emission-time falloff.)
inline constexpr double kEdgeBandMin = 0.05;
inline constexpr double kEdgeBandMax = 0.90;
// sqrt(2 * ln 2): Gaussian half-maximum radius in sigmas.
inline constexpr double kGaussianHalfMaxSigma = 1.1774100225154747;

// Export-session options (bake defaults off = raw colour for engines with
// lighting; profile compensation defaults on; never persisted in the
// project or in ProjectSettings). Rz(180 deg) is always applied regardless.
struct PlyExportOptions {
    bool bakeShading = false;
    bool compensateProfile = true;
};

// Pure helper: alpha-profile scale factor for a splat `falloff`
// (see the file-header formula). factor(0.05) ~= 2.43 (Solid),
// factor(0.2) ~= 2.27 (Points), factor(0.7) ~= 1.73 (Mist),
// factor(0.8) ~= 1.62 (Watercolor), factor(1) ~= 1.40.
double profileScaleFactor(float falloff);

// Pure helper: baked-shading RGB for a splat (see the file-header formula),
// computed from the pre-rotation splat. The existing SH-DC writer clamps
// the result to [0,1] on write.
void bakedRgb(const Splat &sp, float outRgb[3]);

} // namespace plyexport

// Convenience alias matching the unqualified name used in the plan/API.
using PlyExportOptions = plyexport::PlyExportOptions;

// Collect the splats to export: layers in list order, visible only (deliberately
// not SplatLayers::composite(), which forces the active layer last and would
// make the output order depend on the active layer). Per layer, buckets are
// visited by sorted cell key ascending with within-bucket order preserved —
// the same deterministic snapshot pattern as collectProjectData
// (src/project_io.cpp). Splats with opacity <= splatcfg::kEraseCullEps are
// dropped (eraser residue not yet compacted is invisible on screen). Read-only
// w.r.t. `layers` (never mutates visibility/active/dirty state).
std::vector<Splat> collectVisibleSplatsForPly(const SplatLayers &layers);

// Serialize visible splats as a binary 3DGS PLY (ASCII header + little-endian
// body). Empty input yields a valid header with `element vertex 0` and no body.
std::vector<uint8_t> serializePly(std::span<const Splat> visible,
                                  plyexport::PlyExportOptions options = {});
