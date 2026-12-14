#pragma once

// Qt-free helpers for the Smooth brush: a local uniform grid over an IMMUTABLE
// snapshot of splat positions, used to (1) estimate the local mean plane of a
// splat's neighbourhood (position PCA) and (2) generate deterministic fill
// candidates where the local density is below a target. The snapshot is taken
// once per stroke (PlaneRenderer::commitModifierStroke), so nothing here feeds
// back into the same pass; repeated strokes evolve the cloud, a single stroke
// never does. Only `pos` is queried; nothing is mutated.
//
//   * NeighborGrid::plane()      -> unweighted centroid + smallest-eigenvalue
//                                   normal (the mean-plane normal) of the points
//                                   within Rn, including self.
//   * NeighborGrid::planeConf()  -> Gaussian-weighted smallest-eigenvalue
//                                   normal + continuous confidence, for the
//                                   neighbor-PCA normal estimation at emission
//                                   (plane() semantics/gate unchanged).
//   * NeighborGrid::countWithin()-> how many snapshot points lie within Rn.
//   * densify()                  -> deterministic tangential candidates in the
//                                   local plane of each source below the target.
//
// The same splat_config.hpp tunables are shared with the Smooth commit
// (kSmoothTangential, kSmoothTargetNeighborsMax, kSmoothEmitPerSplat,
// kSmoothEmitRadiusScale) so the runtime and the gate cannot drift.
//
// No Qt, no Vulkan: include-only, so tests/splat_smooth_gate.cpp links against
// nothing but headers (matching src/splat_glue.hpp / src/splat.hpp helpers).

#include "splat.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace splatsmooth {

// Local uniform grid (cell edge = Rn) built from `n` positions `pos[3*i..]`.
// A query gathers the 27 cells around the query point, keeping only the points
// within Rn (compact support). Deterministic: the cell lookup order is a fixed
// triple loop and each bucket keeps insertion order.
struct NeighborGrid {
    // Build the grid over `n` packed positions. `rn` is the neighbourhood radius
    // (must be > 0; a non-positive value is clamped to a tiny epsilon).
    void build(const float *pos, int n, float rn) {
        m_rn = rn > 0.0f ? rn : 1e-6f;
        m_pos.clear();
        m_cells.clear();
        if (!pos || n <= 0)
            return;
        m_pos.assign(pos, pos + 3 * size_t(n));
        // Origin = per-axis min so local cell indices stay small and non-negative
        // (avoids world-coordinate overflow in the packed key).
        m_origin[0] = m_origin[1] = m_origin[2] = m_pos[0];
        for (size_t i = 1; i < size_t(n); ++i) {
            for (int k = 0; k < 3; ++k)
                m_origin[k] = std::min(m_origin[k], m_pos[3 * i + size_t(k)]);
        }
        const float inv = 1.0f / m_rn;
        for (int i = 0; i < n; ++i) {
            const int cx = cellIndex(m_pos[3 * i + 0], 0, inv);
            const int cy = cellIndex(m_pos[3 * i + 1], 1, inv);
            const int cz = cellIndex(m_pos[3 * i + 2], 2, inv);
            m_cells[packKey(cx, cy, cz)].push_back(i);
        }
    }

    // The neighbourhood radius the grid was built with (cell edge).
    float rn() const { return m_rn; }

    // Kernel-weighted average of the snapshot positions within Rn of `p`
    // (including `p`'s own sample when present). Writes the result into `out`.
    // Returns false when no weight was accumulated (empty grid), leaving `out = p`.
    // Kept for the gate/legacy comparison; the Smooth move now uses plane()`s
    // mean plane instead.
    bool average(const float p[3], float out[3]) const {
        out[0] = p[0];
        out[1] = p[1];
        out[2] = p[2];
        if (m_pos.empty())
            return false;
        const float inv = 1.0f / m_rn;
        const float rn2 = m_rn * m_rn;
        const int cx = cellIndex(p[0], 0, inv);
        const int cy = cellIndex(p[1], 1, inv);
        const int cz = cellIndex(p[2], 2, inv);
        float sumW = 0.0f;
        float sx = 0.0f, sy = 0.0f, sz = 0.0f;
        for (int dz = -1; dz <= 1; ++dz) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    auto it = m_cells.find(packKey(cx + dx, cy + dy, cz + dz));
                    if (it == m_cells.end())
                        continue;
                    for (int i : it->second) {
                        const float qx = m_pos[3 * size_t(i) + 0];
                        const float qy = m_pos[3 * size_t(i) + 1];
                        const float qz = m_pos[3 * size_t(i) + 2];
                        const float ex = qx - p[0];
                        const float ey = qy - p[1];
                        const float ez = qz - p[2];
                        const float d2 = ex * ex + ey * ey + ez * ez;
                        if (d2 > rn2)
                            continue;
                        const float t = 1.0f - std::sqrt(d2) * inv; // 1 at d=0, 0 at d=Rn
                        const float w = t * t;
                        sumW += w;
                        sx += w * qx;
                        sy += w * qy;
                        sz += w * qz;
                    }
                }
            }
        }
        if (sumW <= 1e-20f)
            return false;
        const float invW = 1.0f / sumW;
        out[0] = sx * invW;
        out[1] = sy * invW;
        out[2] = sz * invW;
        return true;
    }

    // Number of snapshot points within Rn of `p` (includes `p`'s own sample when
    // present). Deterministic; used by densify() to find sparse sources.
    int countWithin(const float p[3]) const {
        if (m_pos.empty())
            return 0;
        const float inv = 1.0f / m_rn;
        const float rn2 = m_rn * m_rn;
        const int cx = cellIndex(p[0], 0, inv);
        const int cy = cellIndex(p[1], 1, inv);
        const int cz = cellIndex(p[2], 2, inv);
        int count = 0;
        for (int dz = -1; dz <= 1; ++dz) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    auto it = m_cells.find(packKey(cx + dx, cy + dy, cz + dz));
                    if (it == m_cells.end())
                        continue;
                    for (int i : it->second) {
                        const float ex = m_pos[3 * size_t(i) + 0] - p[0];
                        const float ey = m_pos[3 * size_t(i) + 1] - p[1];
                        const float ez = m_pos[3 * size_t(i) + 2] - p[2];
                        if (ex * ex + ey * ey + ez * ez <= rn2)
                            ++count;
                    }
                }
            }
        }
        return count;
    }

    // Local mean plane of the snapshot points within Rn of `p`: `centroid` is the
    // unweighted neighbour mean (written whenever at least one neighbour exists,
    // including `p` itself) and `normal` the smallest-eigenvalue direction of the
    // position covariance (the plane normal, unit). `nn` receives the neighbour
    // count. Returns false when nn < 3 or the cloud is too isotropic for a stable
    // thin axis; the caller then falls back to the splat's own normal (the sign is
    // irrelevant because the normal-projection is sign-invariant).
    bool plane(const float p[3], float centroid[3], float normal[3], int &nn) const {
        centroid[0] = p[0];
        centroid[1] = p[1];
        centroid[2] = p[2];
        normal[0] = 0.0f;
        normal[1] = 0.0f;
        normal[2] = 1.0f;
        nn = 0;
        if (m_pos.empty())
            return false;
        const float inv = 1.0f / m_rn;
        const float rn2 = m_rn * m_rn;
        const int cx = cellIndex(p[0], 0, inv);
        const int cy = cellIndex(p[1], 1, inv);
        const int cz = cellIndex(p[2], 2, inv);

        std::vector<int> nbr;
        double sum[3] = { 0.0, 0.0, 0.0 };
        for (int dz = -1; dz <= 1; ++dz) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    auto it = m_cells.find(packKey(cx + dx, cy + dy, cz + dz));
                    if (it == m_cells.end())
                        continue;
                    for (int i : it->second) {
                        const float qx = m_pos[3 * size_t(i) + 0];
                        const float qy = m_pos[3 * size_t(i) + 1];
                        const float qz = m_pos[3 * size_t(i) + 2];
                        const float ex = qx - p[0];
                        const float ey = qy - p[1];
                        const float ez = qz - p[2];
                        if (ex * ex + ey * ey + ez * ez > rn2)
                            continue;
                        nbr.push_back(i);
                        sum[0] += qx;
                        sum[1] += qy;
                        sum[2] += qz;
                    }
                }
            }
        }
        nn = int(nbr.size());
        if (nn <= 0)
            return false;
        const double invN = 1.0 / double(nn);
        const double m[3] = { sum[0] * invN, sum[1] * invN, sum[2] * invN };
        centroid[0] = float(m[0]);
        centroid[1] = float(m[1]);
        centroid[2] = float(m[2]);
        if (nn < 3)
            return false; // not enough points to define a plane
        // Unweighted position covariance (positions-only grid: no opacity/volume).
        double cov[9] = { 0, 0, 0, 0, 0, 0, 0, 0, 0 };
        for (int i : nbr) {
            const double ex = double(m_pos[3 * size_t(i) + 0]) - m[0];
            const double ey = double(m_pos[3 * size_t(i) + 1]) - m[1];
            const double ez = double(m_pos[3 * size_t(i) + 2]) - m[2];
            cov[0] += ex * ex; cov[1] += ex * ey; cov[2] += ex * ez;
            cov[3] += ex * ey; cov[4] += ey * ey; cov[5] += ey * ez;
            cov[6] += ex * ez; cov[7] += ey * ez; cov[8] += ez * ez;
        }
        float covf[9];
        for (int i = 0; i < 9; ++i)
            covf[i] = float(cov[i] * invN);
        float eval[3], evec[9];
        splatEigenSym3(covf, eval, evec); // eigenvalues ascending; col 0 = smallest
        // Require a clear thin axis (a mean plane exists); an isotropic cloud has
        // no defined normal and would only flatten a blob.
        if (!(eval[2] > 1e-12f) || !(eval[0] < 0.25f * eval[2]))
            return false;
        float nrm[3] = { evec[0], evec[3], evec[6] };
        const float l = std::sqrt(nrm[0] * nrm[0] + nrm[1] * nrm[1] + nrm[2] * nrm[2]);
        if (l < 1e-12f)
            return false;
        normal[0] = nrm[0] / l;
        normal[1] = nrm[1] / l;
        normal[2] = nrm[2] / l;
        return true;
    }

    // Weighted local plane for normal estimation at emission: Gaussian kernel
    // w = (1 - d/Rn)^2 (same as average()) over the snapshot points within Rn
    // of `p` (including `p` itself when present). `normalOut` is the
    // smallest-eigenvalue direction of the weighted position covariance (unit,
    // sign unresolved by design -- the caller orients it toward its fallback).
    // `confOut` in [0,1] mirrors the glue anisotropy blend, scaled by neighbor
    // count: confAniso = clamp((0.5*e2 - e0) / (0.5*e2), 0, 1) (0 when e2 is
    // degenerate), conf = confAniso * clamp(nn / kNormalFullNeighborCount, 0, 1).
    // Returns false when nn < 3 (confOut = 0); `nnOut` always receives the
    // neighbor count. Unlike plane(), there is NO hard thin-axis gate: a
    // near-isotropic cloud returns true with conf ~ 0 so the caller blends
    // fully to its fallback instead of flipping discontinuously. Deterministic.
    bool planeConf(const float p[3], float normalOut[3], float &confOut, int &nnOut) const {
        normalOut[0] = 0.0f;
        normalOut[1] = 0.0f;
        normalOut[2] = 1.0f;
        confOut = 0.0f;
        nnOut = 0;
        if (m_pos.empty())
            return false;
        const float inv = 1.0f / m_rn;
        const float rn2 = m_rn * m_rn;
        const int cx = cellIndex(p[0], 0, inv);
        const int cy = cellIndex(p[1], 1, inv);
        const int cz = cellIndex(p[2], 2, inv);

        std::vector<int> nbr;
        std::vector<double> wts;
        double sumW = 0.0;
        double sum[3] = { 0.0, 0.0, 0.0 };
        for (int dz = -1; dz <= 1; ++dz) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    auto it = m_cells.find(packKey(cx + dx, cy + dy, cz + dz));
                    if (it == m_cells.end())
                        continue;
                    for (int i : it->second) {
                        const float qx = m_pos[3 * size_t(i) + 0];
                        const float qy = m_pos[3 * size_t(i) + 1];
                        const float qz = m_pos[3 * size_t(i) + 2];
                        const float ex = qx - p[0];
                        const float ey = qy - p[1];
                        const float ez = qz - p[2];
                        const float d2 = ex * ex + ey * ey + ez * ez;
                        if (d2 > rn2)
                            continue;
                        const float t = 1.0f - std::sqrt(d2) * inv; // 1 at d=0, 0 at d=Rn
                        const double w = double(t * t);
                        nbr.push_back(i);
                        wts.push_back(w);
                        sumW += w;
                        sum[0] += w * qx;
                        sum[1] += w * qy;
                        sum[2] += w * qz;
                    }
                }
            }
        }
        nnOut = int(nbr.size());
        if (nnOut < 3 || !(sumW > 0.0))
            return false;
        const double invW = 1.0 / sumW;
        const double m[3] = { sum[0] * invW, sum[1] * invW, sum[2] * invW };
        // Weighted position covariance about the weighted centroid.
        double cov[9] = { 0, 0, 0, 0, 0, 0, 0, 0, 0 };
        for (size_t k = 0; k < nbr.size(); ++k) {
            const int i = nbr[k];
            const double w = wts[k];
            const double ex = double(m_pos[3 * size_t(i) + 0]) - m[0];
            const double ey = double(m_pos[3 * size_t(i) + 1]) - m[1];
            const double ez = double(m_pos[3 * size_t(i) + 2]) - m[2];
            cov[0] += w * ex * ex; cov[1] += w * ex * ey; cov[2] += w * ex * ez;
            cov[3] += w * ex * ey; cov[4] += w * ey * ey; cov[5] += w * ey * ez;
            cov[6] += w * ex * ez; cov[7] += w * ey * ez; cov[8] += w * ez * ez;
        }
        float covf[9];
        for (int i = 0; i < 9; ++i)
            covf[i] = float(cov[i] * invW);
        float eval[3], evec[9];
        splatEigenSym3(covf, eval, evec); // eigenvalues ascending; col 0 = smallest
        float nrm[3] = { evec[0], evec[3], evec[6] };
        const float l = std::sqrt(nrm[0] * nrm[0] + nrm[1] * nrm[1] + nrm[2] * nrm[2]);
        if (!(l > 1e-12f) || !std::isfinite(l))
            return false;
        normalOut[0] = nrm[0] / l;
        normalOut[1] = nrm[1] / l;
        normalOut[2] = nrm[2] / l;
        float confAniso = 0.0f;
        if (eval[2] > 1e-12f)
            confAniso = std::max(0.0f, std::min(1.0f, (0.5f * eval[2] - eval[0]) / (0.5f * eval[2])));
        const float confCount = std::max(
            0.0f, std::min(1.0f, float(nnOut) / float(splatcfg::kNormalFullNeighborCount)));
        confOut = confAniso * confCount;
        return true;
    }

private:
    int cellIndex(float v, int axis, float inv) const {
        return int(std::floor((v - m_origin[axis]) * inv));
    }

    // 21 signed bits per axis (two's complement packing), matching the store's
    // addressing style; local cell indices are small so there is no overflow.
    static int64_t packKey(int cx, int cy, int cz) {
        const int64_t mask = (int64_t(1) << 21) - 1;
        const int64_t ux = int64_t(cx) & mask;
        const int64_t uy = int64_t(cy) & mask;
        const int64_t uz = int64_t(cz) & mask;
        return (ux << 42) | (uy << 21) | uz;
    }

    float m_rn = 1.0f;
    float m_origin[3] = { 0.0f, 0.0f, 0.0f };
    std::vector<float> m_pos;                        // packed xyz of the snapshot
    std::unordered_map<int64_t, std::vector<int>> m_cells;
};

// A fill candidate: a new splat position on the local plane of the source splat
// `src` (index into the snapshot array), within kSmoothEmitRadiusScale * Rn of
// that source's neighbourhood centroid. The caller copies `src`'s appearance.
struct Candidate {
    float pos[3];
    int src;
};

// Deterministic 32-bit hash -> [0,1). A fixed avalanche over (seed, source index,
// emit index, which) so densify() is reproducible and independent of the order in
// which callers build the snapshot (apart from the snapshot order itself).
inline float hash01(uint32_t seed, uint32_t i, uint32_t k, uint32_t which) {
    uint32_t h = seed ^ (i * 0x9E3779B9u);
    h ^= h >> 16;
    h *= 0x85EBCA6Bu;
    h ^= k * 0xC2B2AE35u;
    h ^= h >> 13;
    h *= 0x27D4EB2Fu;
    h ^= which * 0x165667B1u;
    h ^= h >> 16;
    return float(h) * (1.0f / 4294967296.0f);
}

// For every source position (packed `pos`, `n` triplets) whose local neighbour
// count is below `targetCount`, append up to `emitPerSplat` deterministic
// candidates on that source's local mean plane, at a radius in [0, emitRadiusScale
// * Rn], using a tangential direction from the stamp `seed`. `grid` must be built
// over the same `pos` (immutable snapshot). Sources with no definable plane are
// skipped. Deterministic: identical inputs -> identical `out`.
inline void densify(const float *pos, int n, const NeighborGrid &grid, int targetCount,
                    int emitPerSplat, float emitRadiusScale, uint32_t seed,
                    std::vector<Candidate> &out) {
    out.clear();
    if (!pos || n <= 0 || targetCount <= 0 || emitPerSplat <= 0)
        return;
    const float rn = grid.rn();
    const float twoPi = 6.28318530717958647692f;
    for (int i = 0; i < n; ++i) {
        const float *pi = &pos[3 * size_t(i)];
        const int nn = grid.countWithin(pi);
        if (nn >= targetCount)
            continue;
        float c[3], nrm[3];
        int pnn = 0;
        if (!grid.plane(pi, c, nrm, pnn))
            continue; // no local surface: cannot place fill coherently
        float t[3], b[3];
        splatTangentBasis(nrm, t, b);
        const int need = std::min(targetCount - nn, emitPerSplat);
        for (int k = 0; k < need; ++k) {
            const float h1 = hash01(seed, uint32_t(i), uint32_t(k), 0u);
            const float h2 = hash01(seed, uint32_t(i), uint32_t(k), 1u);
            const float ang = twoPi * h1;
            const float r = emitRadiusScale * rn * h2;
            const float ca = std::cos(ang), sa = std::sin(ang);
            Candidate cand;
            cand.pos[0] = c[0] + (t[0] * ca + b[0] * sa) * r;
            cand.pos[1] = c[1] + (t[1] * ca + b[1] * sa) * r;
            cand.pos[2] = c[2] + (t[2] * ca + b[2] * sa) * r;
            cand.src = i;
            out.push_back(cand);
        }
    }
}

} // namespace splatsmooth
