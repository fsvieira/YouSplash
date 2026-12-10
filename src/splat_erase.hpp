#pragma once

// Qt-free helpers for the Eraser (Eraser) brush. The eraser has no depth
// buffer, so it defines the erased region as a SHELL along the view axis
// (model space): a lateral disk of radius `radius` centered on `center`,
// extruded from a small tolerance in front of the surface (`frontTol`) to
// `depth` INTO the scene along `axis` (the frozen camera-facing direction).
//
//   * inShell()        -> true when a splat center lies inside the shell
//                         (lateral disk AND depth band).
//   * lateralFalloff() -> cubic radial profile (1 - t)^2 (1 + 2t),
//                         t = min(1, lateral / radius): 1 at the brush center,
//                         0 at the lateral edge. Uses the LATERAL distance only
//                         (not the 3D distance), so the strength does not fade
//                         at the shell depth boundary.
//
// The same splat_config.hpp tunable (kEraseFrontTolScale) is shared with
// PlaneRenderer::eraseStamp so the runtime and the gate cannot drift.
//
// No Qt, no Vulkan: include-only, so tests/splat_erase_gate.cpp links against
// nothing but the header plus SplatVolume (matching src/splat_smooth.hpp).

#include <cmath>

namespace splaterase {

// One eraser stamp geometry, all in MODEL space. `axis` is unit and points INTO
// the scene (the model-space view direction; positive `along` is behind the
// front surface).
struct Brush {
    float center[3] = { 0.0f, 0.0f, 0.0f };
    float axis[3] = { 0.0f, 0.0f, 1.0f };
    float radius = 0.0f;   // lateral radius R (world)
    float depth = 0.0f;    // depth band along axis (world), = Profundidade * R
    float frontTol = 0.0f; // tolerance in FRONT of the surface (world)
};

// Signed distance along the axis from the center to `p` (positive = into the
// scene) and the perpendicular (lateral) distance. Deterministic.
inline void shellSplit(const Brush &b, const float p[3], float &along, float &lateral) {
    const float dx = p[0] - b.center[0];
    const float dy = p[1] - b.center[1];
    const float dz = p[2] - b.center[2];
    along = dx * b.axis[0] + dy * b.axis[1] + dz * b.axis[2];
    const float px = dx - along * b.axis[0];
    const float py = dy - along * b.axis[1];
    const float pz = dz - along * b.axis[2];
    lateral = std::sqrt(px * px + py * py + pz * pz);
}

// True when `p` lies inside the erase shell: within the lateral disk of radius
// `radius` AND within the depth band [-frontTol, depth] along `axis`.
inline bool inShell(const Brush &b, const float p[3]) {
    float along, lateral;
    shellSplit(b, p, along, lateral);
    if (along < -b.frontTol || along > b.depth)
        return false;
    return lateral <= b.radius;
}

// Cubic radial falloff on the LATERAL distance: 1 at the center, 0 at the edge
// (1 - t)^2 (1 + 2t) with t = min(1, lateral / radius). Matches the Flatten /
// Smooth profile shape, but keyed to the lateral distance only.
inline float lateralFalloff(const Brush &b, const float p[3]) {
    float along, lateral;
    shellSplit(b, p, along, lateral);
    const float r = b.radius > 1e-6f ? b.radius : 1e-6f;
    float t = lateral / r;
    if (t > 1.0f)
        t = 1.0f;
    const float u = 1.0f - t;
    return u * u * (1.0f + 2.0f * t);
}

} // namespace splaterase
