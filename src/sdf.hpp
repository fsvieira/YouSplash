#pragma once

// Dependency-free signed-distance-field math for the stroke "plank" (flattened
// capsule). No Qt, no Vulkan: this is shared by the engine and the standalone
// validation harness (tests/sdf_validate.cpp).
//
// Shape model (see plan §0): a stroke is a chain of segments. Each segment is a
// 2D capsule (round in the stroke plane, radius = halfWidth). Consecutive
// segments of the SAME stroke are joined with polynomial smin (no gradient
// bumps at the joints). The whole ribbon is flattened along the plane normal to
// a half-thickness (intersection with a slab). Union between DISTINCT solids is
// plain min and is done by the caller (SdfVolume), never here.

#include <cmath>

namespace sdf {

struct Vec {
    float x = 0.0f, y = 0.0f, z = 0.0f;
};

// In-plane profile of a stroke segment (the cross-section extruded along the
// plane normal). Circle = round disk (current behaviour), Cube = square bar
// (side = the stroke diameter), Sphere = flattened ellipsoid whose in-plane
// radius is halfWidth and whose depth radius is halfThick.
enum class BrushTip { Circle, Cube, Sphere };

inline Vec operator+(const Vec &a, const Vec &b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec operator-(const Vec &a, const Vec &b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec operator*(const Vec &a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline float dot(const Vec &a, const Vec &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec cross(const Vec &a, const Vec &b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float length(const Vec &a) { return std::sqrt(dot(a, a)); }
inline Vec normalize(const Vec &a) {
    const float l = length(a);
    return l > 1e-12f ? a * (1.0f / l) : Vec{0.0f, 0.0f, 0.0f};
}
inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Polynomial smooth minimum (quadratic). k > 0 controls the blend radius.
inline float smin(float a, float b, float k) {
    if (k <= 0.0f)
        return a < b ? a : b;
    const float h = clampf(0.5f + 0.5f * (b - a) / k, 0.0f, 1.0f);
    return b * (1.0f - h) + a * h - k * h * (1.0f - h);
}

// Signed distance to a flattened-capsule stroke, evaluated at point p.
//   p           : query point in model space.
//   pts[0..n-1] : stroke polyline in model space (points lie on the plane).
//   n           : unit plane normal (model space).
//   planeD      : plane offset, dot(p, n) == planeD on the plane.
//   halfWidth   : in-plane radius (half the stroke width, world units).
//   halfThick   : half the extrusion thickness along n (may exceed halfWidth).
//   tip         : in-plane profile (Circle/Cube/Sphere). Default Circle keeps the
//                 historical round-ribbon result bit-for-bit.
//   halfWidthPerPoint : optional per-point in-plane radius (same length as pts).
//                 Each segment uses the average of its two endpoint radii; null
//                 keeps the constant `halfWidth` (bit-for-bit historical path).
// Returns negative inside, positive outside.
float sdStroke(const Vec &p, const Vec *pts, int n, const Vec &nrm, float planeD, float halfWidth,
               float halfThick, BrushTip tip = BrushTip::Circle,
               const float *halfWidthPerPoint = nullptr);

// Same flattened-capsule stroke, but evaluated over a SUBSET of its segments:
// `seg[0..nseg-1]` lists segment start indices in ASCENDING order (segment j is
// [pts[seg[j]], pts[seg[j]+1]]). The smin chain is composed in the listed order
// and the slab flattening matches sdStroke, so whenever every omitted segment is
// farther than the joint smin blend radius (k = halfWidth/2) from the query
// point the result is bit-for-bit identical to the full-chain sdStroke. The
// per-brick attribution margin in SdfVolume guarantees that at every written
// voxel, which is what makes the per-brick segment slices exact.
float sdStrokeSegments(const Vec &p, const Vec *pts, const int *seg, int nseg, const Vec &nrm,
                       float planeD, float halfWidth, float halfThick,
                       BrushTip tip = BrushTip::Circle,
                       const float *halfWidthPerPoint = nullptr);

// 3D round tube (capsule chain) with a per-point radius. No plane/normal/slab:
// each segment is a 3D capsule of radius 0.5*(r_i + r_{i+1}); consecutive
// segments are joined with polynomial smin (k = 0.5*maxR). This is the "glue"
// v2 cross-section: it follows the relief in 3D and fuses by plain min (done by
// the caller). Negative inside, positive outside.
float sdStrokeTube(const Vec &p, const Vec *pts, int n, const float *radii);

// Same 3D tube over a SUBSET of its segments (ascending start indices in `seg`,
// segment j = [pts[seg[j]], pts[seg[j]+1]]). The smin chain is composed in the
// listed order, so whenever every omitted segment is farther than the joint
// blend radius (k = 0.5*maxR) from the query point the result is bit-for-bit
// identical to the full-chain sdStrokeTube. The per-brick attribution margin in
// SdfVolume guarantees that at every written voxel.
float sdStrokeTubeSegments(const Vec &p, const Vec *pts, const int *seg, int nseg, const float *radii);

// Flattened 3D tube: same capsule chain, but each segment's cross-section is an
// ELLIPSE flattened along `nrm` (the view normal): in-plane radius = radiiWide[i],
// normal (height) radius = radiiWide[i]*flat. `flat` = 1 is the round tube
// (bit-for-bit identical to sdStrokeTube); flat < 1 is squashed (a flat oval that
// "flattens"), flat > 1 is a tall oval. Uses iq's ellipsoid approximation so the
// field stays ~1-Lipschitz near the surface for moderate flatness. `nrm` need not
// be unit (normalized internally). Negative inside, positive outside.
float sdStrokeTubeFlat(const Vec &p, const Vec *pts, int n, const Vec &nrm, const float *radiiWide,
                       float flat);

// Same flattened tube over a SUBSET of its segments (ascending start indices in
// `seg`). Bit-for-bit identical to the full chain when every omitted segment is
// farther than the joint blend radius from the query point.
float sdStrokeTubeFlatSegments(const Vec &p, const Vec *pts, const int *seg, int nseg, const Vec &nrm,
                               const float *radiiWide, float flat);

// In-plane (2D) distance from point p to the stroke polyline, ignoring any
// deviation along the plane normal. Reuses capsule2D and the same joint smin
// chain (k = halfWidth/2) as sdStrokeSegments, but returns the in-plane part
// WITHOUT the slab `max(d2, |dz| - halfThick)`. This is the screen-space paint
// coverage field: any surface under the brush is reachable regardless of depth,
// so paint is not limited to the silhouette ring where the surface crosses the
// stroke plane. Negative inside, positive outside.
float sdStrokeInPlane(const Vec &p, const Vec *pts, const int *seg, int nseg, const Vec &nrm,
                      float halfWidth);

// Central-difference gradient (for normals and validation metrics).
Vec gradStroke(const Vec *pts, int n, const Vec &nrm, float planeD, float halfWidth, float halfThick,
               const Vec &p, float h, BrushTip tip = BrushTip::Circle);

} // namespace sdf