#pragma once

// Qt-free core for the two-phase modifier tools (Erase / Flatten / Smooth).
// During the drag the stroke is only painted on the 2D Canvas (blue fill);
// on release PlaneRenderer::commitModifierStroke applies the effect ONCE to
// the whole painted screen region. Selection is therefore screen-region
// projection + a front-relative depth band, never a 3D ball/shell around a
// marching stamp centre:
//
//   * weightFromEdt()/weightAt() — per-pixel weight from the signed distance
//     field of the painted region (0 at the boundary, 1 at >= featherPx
//     inside). Path-independent: drag speed and stamp overlap do not matter.
//   * FrontRaster — per-pixel front depth over the stroke bbox, built from
//     the projected PRE-STROKE candidate splats (depth = dot(pos, nView),
//     larger = closer, the Glue convention). Every candidate covers its own
//     pixel (coverage tol = max(projectedRadiusPx, 4px)), so a candidate's
//     front query never fails and no SDF fallback is needed.
//   * inEraseBand()/inFrontLayer() — the behind-front band tests:
//     behind = frontDepth(px) - dot(pos, nView) (>= ~0 inside the scene).
//     Erase carves `[-frontTol, eraseDepth * R_splat]` behind the front;
//     Flatten/Smooth move only the front layer (`behind <= frontTol +
//     maxScale`). The SDF oracle is deliberately NOT an authority here (it
//     is stale after any modifier move/carve).
//
// No Qt, no Vulkan: only the EDT array and projected splats are passed in,
// so tests/splat_modifier_gate.cpp and tests/splat_erase_gate.cpp validate
// this core without the app.

#include "splat.hpp"
#include "splat_config.hpp"
#include "splat_glue.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace splatmodifier {

// Front tolerance in world units (shared with the old eraser shell): a splat
// may sit this far IN FRONT of the front surface and still count as front.
inline float frontTolWorld() { return splatcfg::kEraseFrontTolScale * splatcfg::kCellSize; }

// Largest of a splat's three scale axes (world extent), the per-splat
// tolerance Flatten/Smooth add to the front band.
inline float maxScaleOf(const float scale[3]) {
    return std::max(scale[0], std::max(scale[1], scale[2]));
}

// Smoothstep weight from a signed EDT value (negative inside the region):
// u = clamp(-edt / featherPx, 0, 1), w = u*u*(3-2u). So w = 0 at the
// boundary (edt = 0) and outside, and w = 1 at >= featherPx inside. A
// non-positive feather degenerates to a hard inside test (w = 1 strictly
// inside, 0 on/outside the boundary).
inline float weightFromEdt(float edtValue, float featherPx) {
    if (!(featherPx > 1e-6f))
        return edtValue < 0.0f ? 1.0f : 0.0f;
    const float u = std::max(0.0f, std::min(1.0f, -edtValue / featherPx));
    return u * u * (3.0f - 2.0f * u);
}

// Weight at a projected splat pixel (sx, sy in device px, Y-down) from a
// full-frame EDT array. The nearest pixel is sampled; out-of-frame pixels
// weigh 0.
inline float weightAt(const float *edt, int w, int h, float sx, float sy, float featherPx) {
    if (!edt || w <= 0 || h <= 0)
        return 0.0f;
    const int ix = int(std::lround(sx));
    const int iy = int(std::lround(sy));
    if (ix < 0 || ix >= w || iy < 0 || iy >= h)
        return 0.0f;
    return weightFromEdt(edt[size_t(iy) * size_t(w) + size_t(ix)], featherPx);
}

// Erase band: a splat is carved when its distance behind the front at its
// pixel is within [-frontTol, maxBehind], where maxBehind =
// eraseDepth * R_splat (see eraseMaxBehind). The front tolerance absorbs
// splats that sit marginally in front of the front surface (their disk
// overlaps the pixel from just behind the surface).
inline bool inEraseBand(float behind, float frontTol, float maxBehind) {
    return behind >= -frontTol && behind <= maxBehind;
}

// Front-layer band for Flatten/Smooth: the splat moves when it lies within
// frontTol + extraTol behind the front, where extraTol is the splat's own
// largest scale axis. Deeper splats are untouched (they still count as 3D
// neighbourhood context for Smooth).
inline bool inFrontLayer(float behind, float frontTol, float extraTol) {
    return behind <= frontTol + extraTol;
}

// Erase carving depth behind the front for one splat:
// eraseDepth * R_splat, R_splat = brushRadiusPx * worldPerPx(depth).
inline float eraseMaxBehind(float eraseDepth, float brushRadiusPx, float worldPerPxAtDepth) {
    return eraseDepth * brushRadiusPx * worldPerPxAtDepth;
}

// Per-pixel front depth over the stroke bbox. Built by stamping each
// projected candidate's coverage disk (tol = max(radiusPx, minTolPx),
// minTolPx = 4px by default) and keeping the FRONT-most (max) depth per
// pixel, so a surface step inside the stroke keeps a sharp front on both
// sides. Cost is one disk stamp per candidate, clipped to the bbox; the
// typical projected radius is a few px, so this stays proportional to the
// painted area. Deterministic: stamps only ever raise a pixel to a larger
// depth, so the result is independent of candidate order.
class FrontRaster {
public:
    void build(const std::vector<splatglue::ProjSplat> &proj, const splatglue::BBox &bb,
               float minTolPx = 4.0f) {
        m_bb = bb;
        m_w = bb.width();
        m_h = bb.height();
        m_depth.assign(m_w > 0 && m_h > 0 ? size_t(m_w) * size_t(m_h) : 0, 0.0f);
        m_has.assign(m_depth.size(), 0);
        if (m_w <= 0 || m_h <= 0)
            return;
        const float tolFloor = std::max(0.0f, minTolPx);
        for (const splatglue::ProjSplat &p : proj) {
            const float tol = std::max(p.radiusPx, tolFloor);
            const int x0 = std::max(bb.x0, int(std::floor(p.x - tol)));
            const int x1 = std::min(bb.x1, int(std::ceil(p.x + tol)));
            const int y0 = std::max(bb.y0, int(std::floor(p.y - tol)));
            const int y1 = std::min(bb.y1, int(std::ceil(p.y + tol)));
            const float tol2 = tol * tol;
            for (int y = y0; y <= y1; ++y) {
                const float dy = float(y) - p.y;
                const size_t row = size_t(y - bb.y0) * size_t(m_w);
                for (int x = x0; x <= x1; ++x) {
                    const float dx = float(x) - p.x;
                    if (dx * dx + dy * dy > tol2)
                        continue;
                    const size_t idx = row + size_t(x - bb.x0);
                    if (!m_has[idx] || p.depth > m_depth[idx]) {
                        m_depth[idx] = p.depth;
                        m_has[idx] = 1;
                    }
                }
            }
        }
    }

    bool empty() const { return m_w <= 0 || m_h <= 0; }
    int width() const { return m_w; }
    int height() const { return m_h; }
    const splatglue::BBox &bbox() const { return m_bb; }

    // Front depth at a projected pixel (nearest pixel, clamped to the bbox).
    // Returns false (leaving out untouched) when no candidate covers the
    // pixel. A candidate always covers its own pixel (its tol is floored by
    // minTolPx and the rounded centre is within ~0.71px of it), so queries
    // for candidates never fail in practice.
    bool query(float sx, float sy, float &out) const {
        if (empty())
            return false;
        int ix = int(std::lround(sx)) - m_bb.x0;
        int iy = int(std::lround(sy)) - m_bb.y0;
        ix = std::max(0, std::min(m_w - 1, ix));
        iy = std::max(0, std::min(m_h - 1, iy));
        const size_t idx = size_t(iy) * size_t(m_w) + size_t(ix);
        if (!m_has[idx])
            return false;
        out = m_depth[idx];
        return true;
    }

    // Distance behind the front at (sx, sy) for a splat whose own view depth
    // is `depthDot` (= dot(pos, nView), larger = closer). >= ~0 for splats
    // inside the scene; negative only within the front tolerance.
    bool behind(float sx, float sy, float depthDot, float &behindOut) const {
        float front = 0.0f;
        if (!query(sx, sy, front))
            return false;
        behindOut = front - depthDot;
        return true;
    }

private:
    splatglue::BBox m_bb{};
    int m_w = 0;
    int m_h = 0;
    std::vector<float> m_depth;
    std::vector<char> m_has;
};

} // namespace splatmodifier
