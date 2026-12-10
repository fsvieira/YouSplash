#pragma once

// Qt/Vulkan-free raster-to-contour conversion for the Draw stroke. The active
// stroke lives as an RGBA8 raster (the Canvas); on commit the 2D->3D consumers
// need a center-line, which is the OUTER CONTOUR of the painted mask. This
// header turns a raw RGBA buffer into one or more simplified 2D polylines
// (device pixels, Y-down), so a stroke that is painted 100 times over the same
// line collapses to a single contour (the raster already dedups).
//
// Pipeline (all on `const uint8_t* rgba`, tightly packed RGBA8, w*h*4 bytes):
//   1. Threshold  — binary mask `alpha > alphaMin` (127 by default).
//   2. Components — 8-connected labeling (a foreground neighbour is always in
//      the same component, so the outer ring of one blob never leaks into another).
//   3. Contour    — Moore-neighbor boundary tracing (outer ring) per component.
//   4. Simplify   — Douglas-Peucker (tolerance ~1 px) -> polyline(s).
//
// Kept header-only and dependency-free so tests/mask_contour_gate.cpp can
// validate it without Qt or Vulkan.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace mask {

// 2D point in device pixels (Y-down), matching the Canvas / framebuffer.
struct Pt2 {
    float x = 0.0f;
    float y = 0.0f;
};

namespace detail {

// 8-neighbourhood in clockwise order (y-down): N, NE, E, SE, S, SW, W, NW.
static const int kDx[8] = {0, 1, 1, 1, 0, -1, -1, -1};
static const int kDy[8] = {-1, -1, 0, 1, 1, 1, 0, -1};

// Squared distance from point p to segment (a,b).
inline float segDist2(Pt2 p, Pt2 a, Pt2 b) {
    const float dx = b.x - a.x;
    const float dy = b.y - a.y;
    const float len2 = dx * dx + dy * dy;
    if (len2 <= 1e-12f) {
        const float ex = p.x - a.x;
        const float ey = p.y - a.y;
        return ex * ex + ey * ey;
    }
    float t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2;
    t = std::max(0.0f, std::min(1.0f, t));
    const float qx = a.x + t * dx;
    const float qy = a.y + t * dy;
    const float ex = p.x - qx;
    const float ey = p.y - qy;
    return ex * ex + ey * ey;
}

// Recursive Douglas-Peucker: mark `keep[i]` for the points that survive.
inline void dpRec(const std::vector<Pt2> &pts, int first, int last, float tol2,
                  std::vector<char> &keep) {
    if (last <= first + 1)
        return;
    float maxd2 = -1.0f;
    int idx = -1;
    for (int i = first + 1; i < last; ++i) {
        const float d2 = segDist2(pts[i], pts[first], pts[last]);
        if (d2 > maxd2) {
            maxd2 = d2;
            idx = i;
        }
    }
    if (maxd2 > tol2 && idx >= 0) {
        keep[idx] = 1;
        dpRec(pts, first, idx, tol2, keep);
        dpRec(pts, idx, last, tol2, keep);
    }
}

// Simplify an open polyline with Douglas-Peucker (tolerance in pixels).
inline std::vector<Pt2> douglasPeucker(const std::vector<Pt2> &pts, float tol) {
    if (pts.size() < 3)
        return pts;
    std::vector<char> keep(pts.size(), 0);
    keep.front() = 1;
    keep.back() = 1;
    dpRec(pts, 0, int(pts.size()) - 1, tol * tol, keep);
    std::vector<Pt2> out;
    out.reserve(pts.size());
    for (size_t i = 0; i < pts.size(); ++i)
        if (keep[i])
            out.push_back(pts[i]);
    return out;
}

// 1D squared Euclidean distance transform (Felzenszwalb–Huttenlocher): given a
// per-sample cost `f`, out[q] = min_p (f[p] + (q-p)^2). O(n) via the lower
// envelope of parabolas. `f` is typically 0 on seed samples and a large sentinel
// elsewhere, so `out` is the squared distance to the nearest seed.
inline void edt1d(const float *f, int n, float *out) {
    if (n <= 0)
        return;
    std::vector<int>   v((size_t(n)));
    std::vector<float> z((size_t(n) + 1));
    int   k = 0;
    v[0] = 0;
    z[0] = -1e30f;
    z[1] = 1e30f;
    for (int q = 1; q < n; ++q) {
        float s = ((f[q] + float(q) * q) - (f[v[k]] + float(v[k]) * v[k])) /
                  (2.0f * q - 2.0f * v[k]);
        while (s <= z[k]) {
            --k;
            s = ((f[q] + float(q) * q) - (f[v[k]] + float(v[k]) * v[k])) /
                (2.0f * q - 2.0f * v[k]);
        }
        ++k;
        v[k] = q;
        z[k] = s;
        z[k + 1] = 1e30f;
    }
    k = 0;
    for (int q = 0; q < n; ++q) {
        while (z[k + 1] < float(q))
            ++k;
        const float d = float(q) - float(v[k]);
        out[q] = d * d + f[v[k]];
    }
}

// 2D squared Euclidean distance transform: separable (columns then rows).
inline void edt2d(const float *f, int w, int h, float *out) {
    if (w <= 0 || h <= 0)
        return;
    std::vector<float> tmp(size_t(w) * size_t(h));
    std::vector<float> col((size_t(h))), colOut((size_t(h)));
    for (int x = 0; x < w; ++x) {
        for (int y = 0; y < h; ++y)
            col[size_t(y)] = f[size_t(y) * size_t(w) + size_t(x)];
        edt1d(col.data(), h, colOut.data());
        for (int y = 0; y < h; ++y)
            tmp[size_t(y) * size_t(w) + size_t(x)] = colOut[size_t(y)];
    }
    std::vector<float> row((size_t(w))), rowOut((size_t(w)));
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x)
            row[size_t(x)] = tmp[size_t(y) * size_t(w) + size_t(x)];
        edt1d(row.data(), w, rowOut.data());
        for (int x = 0; x < w; ++x)
            out[size_t(y) * size_t(w) + size_t(x)] = rowOut[size_t(x)];
    }
}

} // namespace detail

// Extract the outer-ring contour(s) of an RGBA8 raster. Returns one simplified
// polyline per 8-connected foreground component (empty when there is no
// content). The polylines are NOT closed (the last point is adjacent to the
// first); callers that need a closed loop can append `front()`.
inline std::vector<std::vector<Pt2>> extractContours(const uint8_t *rgba, int w, int h,
                                                     int alphaMin = 127) {
    std::vector<std::vector<Pt2>> result;
    if (!rgba || w <= 0 || h <= 0)
        return result;

    const int n = w * h;
    std::vector<uint8_t> fg(size_t(n), 0);
    for (int i = 0; i < n; ++i)
        fg[size_t(i)] = (rgba[size_t(i) * 4 + 3] > alphaMin) ? 1 : 0;

    // 8-connected component labeling; remember the first (raster-order) pixel of
    // each component as the Moore-tracing start.
    std::vector<int> label(size_t(n), 0);
    std::vector<int> startOf; // 1-based component id -> start pixel index
    startOf.push_back(-1);
    std::vector<int> stack;
    int comp = 0;
    for (int i = 0; i < n; ++i) {
        if (!fg[size_t(i)] || label[size_t(i)] != 0)
            continue;
        ++comp;
        label[size_t(i)] = comp;
        startOf.push_back(i);
        stack.push_back(i);
        while (!stack.empty()) {
            const int p = stack.back();
            stack.pop_back();
            const int px = p % w;
            const int py = p / w;
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    if (dx == 0 && dy == 0)
                        continue;
                    const int nx = px + dx;
                    const int ny = py + dy;
                    if (nx < 0 || nx >= w || ny < 0 || ny >= h)
                        continue;
                    const int q = ny * w + nx;
                    if (fg[size_t(q)] && label[size_t(q)] == 0) {
                        label[size_t(q)] = comp;
                        stack.push_back(q);
                    }
                }
            }
        }
    }

    // Moore-neighbor boundary tracing per component (outer ring).
    const int maxIter = 4 * n + 16; // hard guard against a degenerate loop
    for (int cid = 1; cid <= comp; ++cid) {
        const int s = startOf[size_t(cid)];
        if (s < 0)
            continue;
        const int sx = s % w;
        const int sy = s / w;

        int cx = sx;
        int cy = sy;
        int bx = sx - 1; // initial backtrack: the west (already-scanned) neighbour
        int by = sy;

        std::vector<Pt2> contour;
        contour.push_back(Pt2{float(sx), float(sy)});

        int iter = 0;
        do {
            // Direction index from (cx,cy) to the backtrack (bx,by).
            int bdir = 0;
            for (int d = 0; d < 8; ++d) {
                if (cx + detail::kDx[d] == bx && cy + detail::kDy[d] == by) {
                    bdir = d;
                    break;
                }
            }
            // First foreground neighbour clockwise after the backtrack.
            int ndir = -1;
            for (int k = 1; k <= 8; ++k) {
                const int d = (bdir + k) % 8;
                const int nx = cx + detail::kDx[d];
                const int ny = cy + detail::kDy[d];
                if (nx < 0 || nx >= w || ny < 0 || ny >= h)
                    continue;
                if (fg[size_t(ny * w + nx)]) {
                    ndir = d;
                    break;
                }
            }
            if (ndir < 0)
                break; // isolated pixel -> no boundary

            // New backtrack = the cell examined just before the chosen neighbour.
            const int pbdir = (ndir + 7) % 8;
            const int nbx = cx + detail::kDx[pbdir];
            const int nby = cy + detail::kDy[pbdir];
            const int ncx = cx + detail::kDx[ndir];
            const int ncy = cy + detail::kDy[ndir];

            bx = nbx;
            by = nby;
            cx = ncx;
            cy = ncy;
            ++iter;

            // Jacob's stopping criterion: back at the start with the same entry.
            if (cx == sx && cy == sy && bx == sx - 1 && by == sy)
                break;
            // Also stop on any return to the start (guards pinched shapes).
            if (cx == sx && cy == sy)
                break;

            contour.push_back(Pt2{float(cx), float(cy)});
        } while (iter < maxIter);

        std::vector<Pt2> simplified = detail::douglasPeucker(contour, 1.0f);
        if (simplified.size() >= 2)
            result.push_back(simplified);
    }

    return result;
}

// Tight bounding box (inclusive) of the foreground mask (`alpha > alphaMin`,
// 127 by default), in device pixels. Returns false when there is no foreground
// (x0..y1 untouched).
inline bool alphaBounds(const uint8_t *rgba, int w, int h, int &x0, int &y0, int &x1, int &y1,
                        int alphaMin = 127) {
    x0 = w;
    y0 = h;
    x1 = -1;
    y1 = -1;
    if (!rgba || w <= 0 || h <= 0)
        return false;
    for (int y = 0; y < h; ++y) {
        const uint8_t *row = rgba + size_t(y) * size_t(w) * 4;
        for (int x = 0; x < w; ++x) {
            if (row[size_t(x) * 4 + 3] > alphaMin) {
                if (x < x0) x0 = x;
                if (x > x1) x1 = x;
                if (y < y0) y0 = y;
                if (y > y1) y1 = y;
            }
        }
    }
    return x1 >= x0 && y1 >= y0;
}

// Exact signed Euclidean distance field of the foreground mask (`alpha > alphaMin`),
// in PIXELS (device px, Y-down). Negative inside the region, positive outside,
// ~0 on the boundary. Two separable Felzenszwalb–Huttenlocher EDTs (squared):
// one seeded on the foreground gives the outside distance, one seeded on the
// background gives the inside distance; the sign is taken from the threshold.
// `alphaMin` defaults to 127 (the coverage convention). The SplatPaint path passes
// 0 so the footprint is the painted COVERAGE, independent of the brush opacity
// (the opacity is applied per splat, not baked into the mask).
inline std::vector<float> signedDistanceField(const uint8_t *rgba, int w, int h,
                                              int alphaMin = 127) {
    std::vector<float> out;
    if (!rgba || w <= 0 || h <= 0)
        return out;
    const size_t n = size_t(w) * size_t(h);
    std::vector<uint8_t> fg(n, 0);
    for (size_t i = 0; i < n; ++i)
        fg[i] = rgba[i * 4 + 3] > alphaMin ? 1 : 0;

    // dOut: squared distance to the nearest FOREGROUND pixel (valid outside).
    std::vector<float> f(n), dOut(n, 0.0f);
    for (size_t i = 0; i < n; ++i)
        f[i] = fg[i] ? 0.0f : 1e12f;
    detail::edt2d(f.data(), w, h, dOut.data());

    // dIn: squared distance to the nearest BACKGROUND pixel (valid inside).
    std::vector<float> dIn(n, 0.0f);
    for (size_t i = 0; i < n; ++i)
        f[i] = fg[i] ? 1e12f : 0.0f;
    detail::edt2d(f.data(), w, h, dIn.data());

    out.resize(n);
    for (size_t i = 0; i < n; ++i)
        out[i] = fg[i] ? -std::sqrt(dIn[i]) : std::sqrt(dOut[i]);
    return out;
}

// One 2D metaball seed: device-pixel center + local radius in pixels (the
// half-thickness of the drawn region at that point, from the EDT).
struct Seed2D {
    float x = 0.0f;
    float y = 0.0f;
    float r = 0.0f;
};

// Place seeds on the medial axis of the drawn region (`edt <= 0`): a coarse grid
// of candidates inside the region, sorted by local thickness (deepest first) and
// greedily accepted with a minimum center spacing (non-max suppression). The union
// of the disks reconstructs the 2D region, so the metaball footprint follows the
// drawing. Deterministic (stable sort + raster-order tie-break) and capped at
// `maxSeeds`; `spacingPx` is the minimum center-to-center distance in pixels.
inline std::vector<Seed2D> regionSeeds(const float *edt, int w, int h, float spacingPx,
                                       int maxSeeds) {
    std::vector<Seed2D> out;
    if (!edt || w <= 0 || h <= 0 || maxSeeds <= 0)
        return out;
    spacingPx = std::max(2.0f, spacingPx);

    int rx0 = w, ry0 = h, rx1 = -1, ry1 = -1;
    for (int y = 0; y < h; ++y) {
        const float *row = edt + size_t(y) * size_t(w);
        for (int x = 0; x < w; ++x) {
            if (row[x] <= 0.0f) {
                if (x < rx0) rx0 = x;
                if (x > rx1) rx1 = x;
                if (y < ry0) ry0 = y;
                if (y > ry1) ry1 = y;
            }
        }
    }
    if (rx1 < rx0 || ry1 < ry0)
        return out;

    struct Cand { float x, y, r; };
    std::vector<Cand> cand;
    const int step = std::max(2, int(std::lround(spacingPx)));
    for (int y = ry0; y <= ry1; y += step) {
        for (int x = rx0; x <= rx1; x += step) {
            const float d = edt[size_t(y) * size_t(w) + size_t(x)];
            if (d < 0.0f)
                cand.push_back(Cand{float(x), float(y), -d});
        }
    }
    // Deepest first; ties by y then x (stable -> deterministic).
    std::stable_sort(cand.begin(), cand.end(), [](const Cand &a, const Cand &b) {
        if (a.r != b.r) return a.r > b.r;
        if (a.y != b.y) return a.y < b.y;
        return a.x < b.x;
    });

    // Greedy non-max suppression via a coarse spatial hash (cell = spacing).
    const float inv = 1.0f / spacingPx;
    const float sp2 = spacingPx * spacingPx;
    auto cellKey = [](int cx, int cy) {
        return (int64_t(uint32_t(cx)) << 32) | uint64_t(uint32_t(cy));
    };
    std::unordered_map<int64_t, std::vector<Seed2D>> grid;
    for (const Cand &c : cand) {
        if (int(out.size()) >= maxSeeds)
            break;
        const int cx = int(std::floor(c.x * inv));
        const int cy = int(std::floor(c.y * inv));
        bool ok = true;
        for (int dy = -1; dy <= 1 && ok; ++dy) {
            for (int dx = -1; dx <= 1 && ok; ++dx) {
                auto it = grid.find(cellKey(cx + dx, cy + dy));
                if (it == grid.end()) continue;
                for (const Seed2D &s : it->second) {
                    const float ddx = s.x - c.x, ddy = s.y - c.y;
                    if (ddx * ddx + ddy * ddy < sp2) { ok = false; break; }
                }
            }
        }
        if (!ok)
            continue;
        Seed2D s{c.x, c.y, std::max(1.0f, c.r)};
        out.push_back(s);
        grid[cellKey(cx, cy)].push_back(s);
    }
    return out;
}

} // namespace mask