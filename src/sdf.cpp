#include "sdf.hpp"

#include <algorithm>

namespace sdf {

// In-plane distance from point p to segment [a,b] (both in the plane), with the
// result minus halfWidth. The plane normal component is removed so the capsule
// is round in-plane only; flattening along the normal is applied by the caller.
static float capsule2D(const Vec &p, const Vec &a, const Vec &b, const Vec &nrm, float halfWidth) {
    const Vec ab = b - a;
    const float len2 = dot(ab, ab);
    float t = 0.0f;
    if (len2 > 1e-12f)
        t = clampf(dot(p - a, ab) / len2, 0.0f, 1.0f);
    const Vec closest = a + ab * t;
    const Vec w = p - closest;
    const float dn = dot(w, nrm);     // component along the plane normal
    const Vec wIn = w - nrm * dn;     // in-plane component
    return std::sqrt(dot(wIn, wIn)) - halfWidth;
}

// In-plane radial distance from p to segment [a,b] (no halfWidth subtracted).
static float segRadial2D(const Vec &p, const Vec &a, const Vec &b, const Vec &nrm) {
    const Vec ab = b - a;
    const float len2 = dot(ab, ab);
    float t = 0.0f;
    if (len2 > 1e-12f)
        t = clampf(dot(p - a, ab) / len2, 0.0f, 1.0f);
    const Vec w = p - (a + ab * t);
    const Vec wIn = w - nrm * dot(w, nrm);
    return std::sqrt(dot(wIn, wIn));
}

// In-plane 2D signed distance to the box swept by segment [a,b] (Minkowski
// segment x square): a sharp rectangle of half-extent (len/2 along the segment
// tangent, halfWidth across). This is the Cube tip's per-segment metric.
static float cubeSeg2D(const Vec &p, const Vec &a, const Vec &b, const Vec &nrm, float halfWidth) {
    const Vec ab = b - a;
    const float len2 = dot(ab, ab);
    const float len = std::sqrt(len2);
    const Vec tHat = len > 1e-12f ? ab * (1.0f / len) : Vec{1.0f, 0.0f, 0.0f};
    Vec bHat = normalize(cross(nrm, tHat));
    if (dot(bHat, bHat) < 1e-12f)
        bHat = normalize(cross(nrm, Vec{0.0f, 1.0f, 0.0f})); // degenerate: n parallel to seg
    const Vec w = p - (a + b) * 0.5f;
    const Vec wIn = w - nrm * dot(w, nrm);
    const float qx = std::fabs(dot(wIn, tHat)) - len * 0.5f;
    const float qy = std::fabs(dot(wIn, bHat)) - halfWidth;
    const float mx = qx > 0.0f ? qx : 0.0f;
    const float my = qy > 0.0f ? qy : 0.0f;
    return std::sqrt(mx * mx + my * my) + std::min(qx > qy ? qx : qy, 0.0f);
}

// Per-segment scalar of the selected tip profile. `dz` is the signed distance to
// the stroke plane. Circle/Cube return the in-plane metric only (the slab is
// applied once after the smin chain); Sphere returns the fused ellipsoid metric.
// `segHalfWidth` is the (possibly per-point averaged) in-plane radius.
static float segMetric(BrushTip tip, const Vec &p, const Vec &a, const Vec &b, const Vec &nrm,
                       float segHalfWidth, float halfThick, float dz) {
    switch (tip) {
    case BrushTip::Cube:
        return cubeSeg2D(p, a, b, nrm, segHalfWidth);
    case BrushTip::Sphere: {
        // Flattened ellipsoid swept along the segment: semi-axes (halfWidth
        // in-plane, halfThick along the normal). iq's ellipsoid approximation is
        // used instead of a conservative (length(q)-1)*min(axes) scaling because it
        // stays ~1-Lipschitz near the surface (the sphere-trace step stays valid):
        //   k0 = |p/axes|, k1 = |p/axes^2|, d = k0*(k0-1)/k1.
        const float r = segRadial2D(p, a, b, nrm);
        const float hw = segHalfWidth > 1e-6f ? segHalfWidth : 1e-6f;
        const float ht = halfThick > 1e-6f ? halfThick : 1e-6f;
        const float qr = r / hw, qz = dz / ht;
        const float k0 = std::sqrt(qr * qr + qz * qz);
        const float cr = r / (hw * hw), cz = dz / (ht * ht);
        const float k1 = std::sqrt(cr * cr + cz * cz);
        if (k1 < 1e-9f)
            return -(hw < ht ? hw : ht);
        return k0 * (k0 - 1.0f) / k1;
    }
    case BrushTip::Circle:
    default:
        return capsule2D(p, a, b, nrm, segHalfWidth);
    }
}

float sdStroke(const Vec &p, const Vec *pts, int n, const Vec &nrm, float planeD, float halfWidth,
               float halfThick, BrushTip tip, const float *halfWidthPerPoint) {
    if (n < 2)
        return 1e30f;

    const float dz = dot(p, nrm) - planeD; // signed distance to the plane
    float maxW = halfWidth;
    if (halfWidthPerPoint) {
        for (int i = 0; i < n; ++i)
            maxW = maxW < halfWidthPerPoint[i] ? halfWidthPerPoint[i] : maxW;
    }
    const float k = maxW * 0.5f; // smin blend radius at the joints
    auto wAt = [&](int i) { return halfWidthPerPoint ? halfWidthPerPoint[i] : halfWidth; };

    float d2 = segMetric(tip, p, pts[0], pts[1], nrm, 0.5f * (wAt(0) + wAt(1)), halfThick, dz);
    for (int i = 1; i + 1 < n; ++i)
        d2 = smin(d2, segMetric(tip, p, pts[i], pts[i + 1], nrm, 0.5f * (wAt(i) + wAt(i + 1)),
                                halfThick, dz),
                  k);

    if (tip == BrushTip::Sphere)
        return d2; // the ellipsoid metric already folds in the normal extent

    // Flatten along the normal: intersect the round/square ribbon with a slab.
    const float dzAbs = std::fabs(dz) - halfThick;
    return d2 > dzAbs ? d2 : dzAbs;
}

float sdStrokeSegments(const Vec &p, const Vec *pts, const int *seg, int nseg, const Vec &nrm,
                       float planeD, float halfWidth, float halfThick, BrushTip tip,
                       const float *halfWidthPerPoint) {
    if (nseg <= 0)
        return 1e30f;

    const float dz = dot(p, nrm) - planeD; // signed distance to the plane
    float maxW = halfWidth;
    if (halfWidthPerPoint) {
        for (int i = 0; i < nseg; ++i) {
            const int s = seg[i];
            maxW = maxW < halfWidthPerPoint[s] ? halfWidthPerPoint[s] : maxW;
            maxW = maxW < halfWidthPerPoint[s + 1] ? halfWidthPerPoint[s + 1] : maxW;
        }
    }
    const float k = maxW * 0.5f; // smin blend radius at the joints
    auto wAt = [&](int i) { return halfWidthPerPoint ? halfWidthPerPoint[i] : halfWidth; };

    int s = seg[0];
    float d2 = segMetric(tip, p, pts[s], pts[s + 1], nrm, 0.5f * (wAt(s) + wAt(s + 1)), halfThick, dz);
    for (int i = 1; i < nseg; ++i) {
        s = seg[i];
        d2 = smin(d2, segMetric(tip, p, pts[s], pts[s + 1], nrm, 0.5f * (wAt(s) + wAt(s + 1)),
                                halfThick, dz),
                  k);
    }

    if (tip == BrushTip::Sphere)
        return d2;

    const float dzAbs = std::fabs(dz) - halfThick;
    return d2 > dzAbs ? d2 : dzAbs;
}

// 3D distance from point p to segment [a,b] minus radius r (a 3D capsule).
static float capsule3D(const Vec &p, const Vec &a, const Vec &b, float r) {
    const Vec ab = b - a;
    const float len2 = dot(ab, ab);
    float t = 0.0f;
    if (len2 > 1e-12f)
        t = clampf(dot(p - a, ab) / len2, 0.0f, 1.0f);
    const Vec w = p - (a + ab * t);
    return std::sqrt(dot(w, w)) - r;
}

float sdStrokeTube(const Vec &p, const Vec *pts, int n, const float *radii) {
    if (n < 2 || !radii)
        return 1e30f;

    float maxR = radii[0];
    for (int i = 1; i < n; ++i)
        maxR = maxR < radii[i] ? radii[i] : maxR;
    const float k = maxR * 0.5f; // smin blend radius at the joints

    float d = capsule3D(p, pts[0], pts[1], 0.5f * (radii[0] + radii[1]));
    for (int i = 1; i + 1 < n; ++i)
        d = smin(d, capsule3D(p, pts[i], pts[i + 1], 0.5f * (radii[i] + radii[i + 1])), k);
    return d;
}

float sdStrokeTubeSegments(const Vec &p, const Vec *pts, const int *seg, int nseg,
                           const float *radii) {
    if (nseg <= 0 || !radii)
        return 1e30f;

    float maxR = radii[seg[0]];
    for (int i = 0; i < nseg; ++i) {
        const int s = seg[i];
        maxR = maxR < radii[s] ? radii[s] : maxR;
        maxR = maxR < radii[s + 1] ? radii[s + 1] : maxR;
    }
    const float k = maxR * 0.5f;

    int s = seg[0];
    float d = capsule3D(p, pts[s], pts[s + 1], 0.5f * (radii[s] + radii[s + 1]));
    for (int i = 1; i < nseg; ++i) {
        s = seg[i];
        d = smin(d, capsule3D(p, pts[s], pts[s + 1], 0.5f * (radii[s] + radii[s + 1])), k);
    }
    return d;
}

// Elliptical capsule: cross-section semi-axes (rWide in-plane, rFlat along nrm).
// Closest point on [a,b] (clamped), radial w decomposed into the normal component
// and the in-plane remainder; iq's ellipsoid approximation gives a ~1-Lipschitz
// field. flat == 1 reduces exactly to the round capsule (|w| - r).
static float capsuleFlat3D(const Vec &p, const Vec &a, const Vec &b, const Vec &nrm, float rWide,
                           float rFlat) {
    const Vec ab = b - a;
    const float len2 = dot(ab, ab);
    float t = 0.0f;
    if (len2 > 1e-12f)
        t = clampf(dot(p - a, ab) / len2, 0.0f, 1.0f);
    const Vec w = p - (a + ab * t);
    const float wn = dot(w, nrm);
    const Vec wp = w - nrm * wn;
    const float r = std::sqrt(dot(wp, wp));
    const float hw = rWide > 1e-6f ? rWide : 1e-6f;
    const float ht = rFlat > 1e-6f ? rFlat : 1e-6f;
    const float qr = r / hw, qz = wn / ht;
    const float k0 = std::sqrt(qr * qr + qz * qz);
    const float cr = r / (hw * hw), cz = wn / (ht * ht);
    const float k1 = std::sqrt(cr * cr + cz * cz);
    if (k1 < 1e-9f)
        return -(hw < ht ? hw : ht);
    return k0 * (k0 - 1.0f) / k1;
}

float sdStrokeTubeFlat(const Vec &p, const Vec *pts, int n, const Vec &nrm, const float *radiiWide,
                       float flat) {
    if (n < 2 || !radiiWide)
        return 1e30f;
    const Vec nn = normalize(nrm);
    float maxR = radiiWide[0];
    for (int i = 1; i < n; ++i)
        maxR = maxR < radiiWide[i] ? radiiWide[i] : maxR;
    maxR *= flat > 1.0f ? flat : 1.0f; // cover the tallest semi-axis
    const float k = maxR * 0.5f;

    float d = capsuleFlat3D(p, pts[0], pts[1], nn, 0.5f * (radiiWide[0] + radiiWide[1]),
                            0.5f * (radiiWide[0] + radiiWide[1]) * flat);
    for (int i = 1; i + 1 < n; ++i) {
        const float rw = 0.5f * (radiiWide[i] + radiiWide[i + 1]);
        d = smin(d, capsuleFlat3D(p, pts[i], pts[i + 1], nn, rw, rw * flat), k);
    }
    return d;
}

float sdStrokeTubeFlatSegments(const Vec &p, const Vec *pts, const int *seg, int nseg, const Vec &nrm,
                               const float *radiiWide, float flat) {
    if (nseg <= 0 || !radiiWide)
        return 1e30f;
    const Vec nn = normalize(nrm);
    float maxR = radiiWide[seg[0]];
    for (int i = 0; i < nseg; ++i) {
        const int s = seg[i];
        maxR = maxR < radiiWide[s] ? radiiWide[s] : maxR;
        maxR = maxR < radiiWide[s + 1] ? radiiWide[s + 1] : maxR;
    }
    maxR *= flat > 1.0f ? flat : 1.0f;
    const float k = maxR * 0.5f;

    int s = seg[0];
    float rw = 0.5f * (radiiWide[s] + radiiWide[s + 1]);
    float d = capsuleFlat3D(p, pts[s], pts[s + 1], nn, rw, rw * flat);
    for (int i = 1; i < nseg; ++i) {
        s = seg[i];
        rw = 0.5f * (radiiWide[s] + radiiWide[s + 1]);
        d = smin(d, capsuleFlat3D(p, pts[s], pts[s + 1], nn, rw, rw * flat), k);
    }
    return d;
}

float sdStrokeInPlane(const Vec &p, const Vec *pts, const int *seg, int nseg, const Vec &nrm,
                      float halfWidth) {
    if (nseg <= 0)
        return 1e30f;

    const float k = halfWidth * 0.5f; // smin blend radius at the joints

    int s = seg[0];
    float d2 = capsule2D(p, pts[s], pts[s + 1], nrm, halfWidth);
    for (int i = 1; i < nseg; ++i) {
        s = seg[i];
        d2 = smin(d2, capsule2D(p, pts[s], pts[s + 1], nrm, halfWidth), k);
    }

    return d2;
}

Vec gradStroke(const Vec *pts, int n, const Vec &nrm, float planeD, float halfWidth, float halfThick,
               const Vec &p, float h, BrushTip tip) {
    auto at = [&](const Vec &q) { return sdStroke(q, pts, n, nrm, planeD, halfWidth, halfThick, tip); };
    const float xp = at(p + Vec{h, 0.0f, 0.0f});
    const float xm = at(p - Vec{h, 0.0f, 0.0f});
    const float yp = at(p + Vec{0.0f, h, 0.0f});
    const float ym = at(p - Vec{0.0f, h, 0.0f});
    const float zp = at(p + Vec{0.0f, 0.0f, h});
    const float zm = at(p - Vec{0.0f, 0.0f, h});
    const float inv = 1.0f / (2.0f * h);
    return Vec{(xp - xm) * inv, (yp - ym) * inv, (zp - zm) * inv};
}

} // namespace sdf