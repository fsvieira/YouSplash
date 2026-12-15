#pragma once

// Qt-free screen<->model projection shared by the splat "cola" (glue)
// commit/hover
// (src/main_window.cpp) and the standalone gates. The camera sits on +Z at
// `camDist` and the model matrix is column-major (matching
// QMatrix4x4::constData()). The projection matches the app's
// screenToWorld/worldToScreen: depth = camDist - world.z,
// halfH = depth*tanHalfFov, halfW = halfH*aspect,
// px = ((x/halfW+1)*0.5*fbW, (1-y/halfH)*0.5*fbH). Keeping one definition here
// means the commit, the hover guide and the gate all project identically.
//
// No Qt, no Vulkan: header-only, so the gates can include it directly.

// Minimal 3D vector used by the projection helpers below (relocated here from
// the removed SDF math; only the operations the live code actually uses).
struct Vec {
    float x = 0.0f, y = 0.0f, z = 0.0f;
};

inline Vec operator+(const Vec &a, const Vec &b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec operator-(const Vec &a, const Vec &b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec operator*(const Vec &a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline float dot(const Vec &a, const Vec &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

#include <algorithm>
#include <cmath>

// Default / reference camera distance (zoom = 1.0). The wheel dollies camDist
// around this value; painting sizes the brush from the actual cursor depth, so
// the brush's world size scales as 1/zoom while its screen size stays constant.
// Also the fallback paint depth when no stroke plane is armed.
inline constexpr float kRefCamDist = 3.0f;

// Trackball (navigation sphere) reference radius at kRefCamDist: today's
// empty-scene minimum, kept as the single tuning knob for rotation feel.
inline constexpr float kTrackballRefRadius = 0.5f;

// Canonical trackball radius in world units: a constant reference radius scaled
// by camDist (so the ball's angular size, and thus degrees-per-pixel of a
// right-drag, is zoom-invariant), independent of the scene size by construction
// (no scene input). Safety-clamped to 0.8 * camToPivotDist so the camera stays
// strictly outside the sphere (a larger ball would engulf the camera and
// spherePick would grab the far shell, inverting the world); floored at 1e-3
// so a degenerate pivot-on-camera distance never yields a zero/NaN radius.
inline float trackballRadiusWorld(float camDist, float camToPivotDist) {
    float r = kTrackballRefRadius * camDist / kRefCamDist;
    r = std::min(r, 0.8f * camToPivotDist);
    if (!(r >= 1e-3f))
        r = 1e-3f;
    return r;
}

// Camera/model frame for the 2D<->3D projection. `model` is the column-major 4x4
// model matrix (rotation + translation, no scale).
struct ViewFrame {
    float model[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}; // column-major
    float camDist    = 3.0f;
    float tanHalfFov = 0.41421356f; // tan(45deg/2)
    float aspect     = 1.0f;
    int   fbW        = 0;
    int   fbH        = 0;
};

// world = model * point (column-major, affine).
inline Vec xformPoint(const float *m, const Vec &p) {
    return Vec{m[0] * p.x + m[4] * p.y + m[8] * p.z + m[12],
                    m[1] * p.x + m[5] * p.y + m[9] * p.z + m[13],
                    m[2] * p.x + m[6] * p.y + m[10] * p.z + m[14]};
}

// direction = linear(model) * dir (column-major, translation ignored).
inline Vec xformDir(const float *m, const Vec &d) {
    return Vec{m[0] * d.x + m[4] * d.y + m[8] * d.z,
                    m[1] * d.x + m[5] * d.y + m[9] * d.z,
                    m[2] * d.x + m[6] * d.y + m[10] * d.z};
}

// Project a world-space point to mask pixels (Y-down). False when the point is
// at/behind the camera (depth <= 0) or the frustum is degenerate. Matches the
// app's worldToScreen.
inline bool projectToMask(const ViewFrame &xf, const Vec &world, float &sx, float &sy) {
    const float depth = xf.camDist - world.z;
    if (depth <= 1e-4f)
        return false;
    const float halfH = depth * xf.tanHalfFov;
    const float halfW = halfH * xf.aspect;
    if (halfW <= 1e-6f || halfH <= 1e-6f)
        return false;
    sx = (world.x / halfW + 1.0f) * 0.5f * float(xf.fbW);
    sy = (1.0f - world.y / halfH) * 0.5f * float(xf.fbH);
    return true;
}

// Camera ray (world) through a mask pixel, then transformed to model space and
// intersected with the plane (nrm, planeD). Returns false on a grazing ray.
inline bool maskPointOnPlane(const ViewFrame &xf, const float *modelInv, const Vec &nrm,
                             float planeD, float sx, float sy, Vec &out) {
    const float ndcX = 2.0f * sx / float(xf.fbW) - 1.0f;
    const float ndcYgl = 1.0f - 2.0f * sy / float(xf.fbH);
    const Vec dirWorld{ndcX * xf.tanHalfFov * xf.aspect, ndcYgl * xf.tanHalfFov, -1.0f};
    const Vec ro = xformPoint(modelInv, Vec{0.0f, 0.0f, xf.camDist});
    const Vec rd = xformDir(modelInv, dirWorld);
    const float denom = dot(rd, nrm);
    if (std::fabs(denom) < 1e-6f)
        return false;
    const float t = (planeD - dot(ro, nrm)) / denom;
    out = ro + rd * t;
    return true;
}