// Smooth gate (plan "Smooth v2: unify surface"). Standalone: no Qt, no
// Vulkan. Validates the Qt-free helpers in src/splat_smooth.hpp used by the
// two-phase Smooth commit (PlaneRenderer::commitModifierStroke) on the
// immutable per-stroke snapshot (one Jacobi step per stroke now):
//   * a single move pass (local mean-plane projection + tangential relax) unifies
//     a two-layer noisy sheet into one surface WITHOUT collapsing the centroid or
//     the lateral extent (no more "pill" / edge shrink), and never changes count;
//   * an isolated point does not move (centroid == self => step == 0);
//   * points beyond Rn do not contribute to a query;
//   * the move pass is bit-deterministic;
//   * densify(): a dense cluster yields no candidates, a sparse one yields some,
//     candidates stay on the local plane within kSmoothEmitRadiusScale * Rn, and
//     the result is bit-deterministic.
//
// Pass criteria (exit 0).

#include "splat_smooth.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

static int g_fail = 0;
#define CHECK(cond, msg)                                                                           \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            std::printf("FAIL: %s\n", msg);                                                        \
            ++g_fail;                                                                              \
        }                                                                                          \
    } while (0)

// One move pass over all packed positions, mirroring the Smooth commit's
// move pass (whole cloud in range: strength = falloff = 1, no step clamp):
//   (c, n, nn) = grid.plane(pos);   d = c - pos;
//   move = n*dot(d,n) + (d - n*dot(d,n))*kT;   out = pos + move.
// Deterministic (fixed grid build + lookup order).
static void movePass(const std::vector<float> &pos, float rn, float kT,
                     std::vector<float> &out) {
    const int n = int(pos.size() / 3);
    splatsmooth::NeighborGrid grid;
    grid.build(pos.data(), n, rn);
    out = pos;
    for (int i = 0; i < n; ++i) {
        float c[3], nrm[3];
        int nn = 0;
        if (!grid.plane(&pos[3 * size_t(i)], c, nrm, nn))
            continue; // fallback normal: centroid == self for nn < 3 => no move
        const float d0 = c[0] - pos[3 * size_t(i) + 0];
        const float d1 = c[1] - pos[3 * size_t(i) + 1];
        const float d2 = c[2] - pos[3 * size_t(i) + 2];
        const float dn = d0 * nrm[0] + d1 * nrm[1] + d2 * nrm[2];
        float m[3] = { nrm[0] * dn + (d0 - nrm[0] * dn) * kT,
                       nrm[1] * dn + (d1 - nrm[1] * dn) * kT,
                       nrm[2] * dn + (d2 - nrm[2] * dn) * kT };
        out[3 * size_t(i) + 0] += m[0];
        out[3 * size_t(i) + 1] += m[1];
        out[3 * size_t(i) + 2] += m[2];
    }
}

static float varianceZ(const std::vector<float> &pos) {
    double mean = 0.0;
    const int n = int(pos.size() / 3);
    for (int i = 0; i < n; ++i)
        mean += pos[3 * size_t(i) + 2];
    mean /= n;
    double var = 0.0;
    for (int i = 0; i < n; ++i) {
        const double d = pos[3 * size_t(i) + 2] - mean;
        var += d * d;
    }
    return float(var / n);
}

// (mean_x, mean_y, mean_z, extent_x, extent_y) of a packed position cloud.
static void stats(const std::vector<float> &pos, float mean[3], float ext[2]) {
    const int n = int(pos.size() / 3);
    double s[3] = { 0, 0, 0 };
    float lo[2] = { 1e30f, 1e30f }, hi[2] = { -1e30f, -1e30f };
    for (int i = 0; i < n; ++i) {
        for (int k = 0; k < 3; ++k)
            s[k] += pos[3 * size_t(i) + k];
        for (int k = 0; k < 2; ++k) {
            lo[k] = std::min(lo[k], pos[3 * size_t(i) + k]);
            hi[k] = std::max(hi[k], pos[3 * size_t(i) + k]);
        }
    }
    for (int k = 0; k < 3; ++k)
        mean[k] = float(s[k] / n);
    ext[0] = hi[0] - lo[0];
    ext[1] = hi[1] - lo[1];
}

int main() {
    const float kT = splatcfg::kSmoothTangential; // shared tunable (0.35)

    // --- (a) Unify without shrinking ------------------------------------------
    std::printf("--- move pass: two-layer sheet unifies without collapse ---\n");
    {
        std::vector<float> pos;
        for (int j = 0; j < 5; ++j) {
            for (int i = 0; i < 5; ++i) {
                pos.push_back(float(i));
                pos.push_back(float(j));
                // Two layers z in {0, 0.1} + a deterministic jitter.
                const float layer = ((i + j) % 2 == 0) ? 0.0f : 0.1f;
                const float jitter = 0.01f * float((i * 7 + j * 3) % 5 - 2);
                pos.push_back(layer + jitter);
            }
        }
        float m0[3], e0[2];
        stats(pos, m0, e0);
        const float var0 = varianceZ(pos);

        std::vector<float> out;
        movePass(pos, 1.5f, kT, out);
        float m1[3], e1[2];
        stats(out, m1, e1);
        const float var1 = varianceZ(out);

        CHECK(out.size() == pos.size(), "unify: move pass does not change the count");
        CHECK(var0 > 1e-4f, "unify: initial z variance is non-trivial");
        CHECK(var1 < 0.5f * var0, "unify: z variance is strongly reduced (layers collapse)");
        // Centroid preserved (no lateral drift, no z sink). A tiny residual
        // (< 1e-3 on a cloud spanning 4 world units) comes from the local
        // neighbourhood asymmetries, not from a systematic contraction.
        CHECK(std::fabs(m1[0] - m0[0]) < 1e-3f, "unify: x centroid preserved");
        CHECK(std::fabs(m1[1] - m0[1]) < 1e-3f, "unify: y centroid preserved");
        CHECK(std::fabs(m1[2] - m0[2]) < 1e-3f, "unify: z centroid preserved");
        // Lateral extent preserved (no edge shrink / pill).
        CHECK(e1[0] > 0.8f * e0[0], "unify: x extent not collapsed");
        CHECK(e1[1] > 0.8f * e0[1], "unify: y extent not collapsed");
    }

    // --- (b) An isolated point does not move ----------------------------------
    std::printf("--- isolated point: centroid == self => no move ---\n");
    {
        const std::vector<float> pos{ 5.0f, 0.0f, 0.0f };
        std::vector<float> out;
        movePass(pos, 1.0f, kT, out);
        CHECK(out == pos, "isolated: point is unchanged (no drift)");
    }

    // --- (c) Points beyond Rn do not contribute --------------------------------
    std::printf("--- out-of-radius point: no contribution ---\n");
    {
        const std::vector<float> pos{ 0.0f, 0.0f, 0.0f, 10.0f, 0.0f, 0.0f };
        splatsmooth::NeighborGrid grid;
        grid.build(pos.data(), 2, 1.0f); // Rn = 1 < separation 10
        CHECK(grid.countWithin(&pos[0]) == 1, "out-of-radius: near point sees only itself");
        CHECK(grid.countWithin(&pos[3]) == 1, "out-of-radius: far point sees only itself");
        float c[3], nrm[3];
        int nn = 0;
        const bool ok = grid.plane(&pos[0], c, nrm, nn);
        CHECK(!ok && nn == 1, "out-of-radius: no plane from a single point");
        CHECK(c[0] == 0.0f && c[1] == 0.0f && c[2] == 0.0f,
              "out-of-radius: centroid is the point itself");
        std::vector<float> out;
        movePass(pos, 1.0f, kT, out);
        CHECK(out == pos, "out-of-radius: both points stay put");
    }

    // --- (d) Determinism: identical input -> identical bits --------------------
    std::printf("--- determinism ---\n");
    {
        std::vector<float> pos;
        for (int i = 0; i < 12; ++i) {
            pos.push_back(float(i) * 0.5f);
            pos.push_back((i % 3 == 0) ? 0.05f : -0.02f);
            pos.push_back(0.0f);
        }
        std::vector<float> a, b;
        movePass(pos, 0.6f, kT, a);
        movePass(pos, 0.6f, kT, b);
        CHECK(a == b, "determinism: two move passes are bit-identical");
    }

    // --- (e) densify(): dense -> none, sparse -> some, on-plane, deterministic --
    std::printf("--- densify ---\n");
    {
        const int target = 8;
        const int perSplat = 2;
        const float scale = splatcfg::kSmoothEmitRadiusScale;
        const float rn = 2.0f;
        const uint32_t seed = 0x1234567u;

        // Dense: 9 points in a tight cluster, all within Rn of each other.
        {
            std::vector<float> pos;
            for (int i = 0; i < 9; ++i) {
                pos.push_back(0.1f * float(i % 3));
                pos.push_back(0.1f * float(i / 3));
                pos.push_back(0.0f);
            }
            splatsmooth::NeighborGrid grid;
            grid.build(pos.data(), int(pos.size() / 3), rn);
            std::vector<splatsmooth::Candidate> cands;
            splatsmooth::densify(pos.data(), int(pos.size() / 3), grid, target, perSplat, scale,
                                 seed, cands);
            CHECK(grid.countWithin(&pos[0]) >= target, "densify: cluster is indeed dense");
            CHECK(cands.empty(), "densify: a dense region yields no candidates");
        }

        // Sparse: a source at the centroid of three neighbours (so the source is
        // also the local centroid), all within Rn; each sees < target neighbours.
        {
            std::vector<float> pos{
                0.0f, 0.0f, 0.0f,          // source 0 (== centroid of the set)
                1.0f, 0.0f, 0.0f,
                -0.5f, 0.8660254f, 0.0f,
                -0.5f, -0.8660254f, 0.0f,
            };
            const int n = int(pos.size() / 3);
            splatsmooth::NeighborGrid grid;
            grid.build(pos.data(), n, rn);
            std::vector<splatsmooth::Candidate> cands;
            splatsmooth::densify(pos.data(), n, grid, target, perSplat, scale, seed, cands);
            CHECK(!cands.empty(), "densify: a sparse region yields candidates");

            bool anyFromSource0 = false;
            for (const splatsmooth::Candidate &cd : cands) {
                CHECK(cd.src >= 0 && cd.src < n, "densify: src index is in range");
                // Recompute the source's local plane and verify the candidate is on
                // it, within kSmoothEmitRadiusScale * Rn of its centroid.
                float c[3], nrm[3];
                int nn = 0;
                const bool ok = grid.plane(&pos[3 * size_t(cd.src)], c, nrm, nn);
                CHECK(ok, "densify: source has a definable local plane");
                const float ex = cd.pos[0] - c[0];
                const float ey = cd.pos[1] - c[1];
                const float ez = cd.pos[2] - c[2];
                const float ndist = ex * nrm[0] + ey * nrm[1] + ez * nrm[2];
                CHECK(std::fabs(ndist) < 1e-4f, "densify: candidate lies on the local plane");
                const float rad = std::sqrt(ex * ex + ey * ey + ez * ez);
                CHECK(rad <= scale * rn + 1e-4f,
                      "densify: candidate within kSmoothEmitRadiusScale * Rn");
                if (cd.src == 0)
                    anyFromSource0 = true;
            }
            CHECK(anyFromSource0, "densify: source 0 (== centroid) produces candidates");
            // Determinism: a second run is bit-identical.
            std::vector<splatsmooth::Candidate> again;
            splatsmooth::densify(pos.data(), n, grid, target, perSplat, scale, seed, again);
            bool same = again.size() == cands.size();
            for (size_t i = 0; same && i < cands.size(); ++i) {
                same = again[i].src == cands[i].src && again[i].pos[0] == cands[i].pos[0] &&
                       again[i].pos[1] == cands[i].pos[1] && again[i].pos[2] == cands[i].pos[2];
            }
            CHECK(same, "densify: two runs are bit-identical");
        }

        // Off (fill <= 0 -> target <= 0) disables the pass.
        {
            std::vector<float> pos{ 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f };
            splatsmooth::NeighborGrid grid;
            grid.build(pos.data(), 3, rn);
            std::vector<splatsmooth::Candidate> cands;
            splatsmooth::densify(pos.data(), 3, grid, 0, perSplat, scale, seed, cands);
            CHECK(cands.empty(), "densify: target 0 (fill off) yields no candidates");
        }
    }

    if (g_fail == 0) {
        std::printf("splat_smooth_gate: PASS\n");
        return 0;
    }
    std::printf("splat_smooth_gate: %d FAILURE(S)\n", g_fail);
    return 1;
}
