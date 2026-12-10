// Splat coverage gate (plan "splat_cover_gate"). Standalone: no Qt, no Vulkan.
// Validates the new splat sizing model (Preenchimento/Fluxo/Densidade) by
// rasterising the emitted cloud and measuring opacity-weighted coverage:
//   * high Fill + Flow + Density -> coverage approaches 1 (a solid stroke);
//   * low  Fill + Flow + Density -> sparse coverage (a point cloud).
// The sizing mirrors the emission sites: r = fill * refHalfWidth (with a ~1.5px
// floor), N = density * kMaxSplatsPerStamp (clamped), opacity = flow.
//
// Pass criteria (exit 0).

#include "mask.hpp"
#include "splat_config.hpp"
#include "splat_glue.hpp"

#include <algorithm>
#include <cmath>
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

static std::vector<uint8_t> makeDiskRaster(int w, int h, float cx, float cy, float r) {
    std::vector<uint8_t> rgba(size_t(w) * size_t(h) * 4, 0);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            const float dx = float(x) - cx, dy = float(y) - cy;
            if (dx * dx + dy * dy <= r * r) {
                const size_t i = (size_t(y) * size_t(w) + size_t(x)) * 4;
                rgba[i + 0] = rgba[i + 1] = rgba[i + 2] = 255;
                rgba[i + 3] = 255;
            }
        }
    return rgba;
}

// Rasterise the cloud and return the fraction of region pixels whose accumulated
// source-over opacity exceeds 0.5.
static float coverage(const float *edt, int w, int h, const splatglue::BBox &bb,
                      float fill, float flow, float density, uint32_t seed) {
    const float radPx = 0.5f * float(std::min(bb.width(), bb.height()));
    const float rPx = std::max(1.5f, fill * radPx);
    int N = int(std::lround(density * float(splatcfg::kMaxSplatsPerStamp)));
    N = std::max(splatcfg::kMinSplatsPerStamp,
                 std::min(splatcfg::kMaxSplatsPerStamp, N));
    const float opacity = std::max(0.0f, std::min(1.0f, flow));

    std::vector<splatglue::Pt2> pts;
    const int nonce = int(float(bb.x0) * 73.0f) * 131 + int(float(bb.y0) * 19.0f) * 17 + 7;
    splatglue::sampleRegion(edt, w, h, bb, N, nonce, std::max(1000, 50 * N), pts, seed);
    if (pts.empty())
        return 0.0f;

    // Accumulate source-over opacity per pixel (A = 1 - Π(1 - opacity)).
    std::vector<float> acc(size_t(w) * size_t(h), 0.0f);
    const int rxi = int(std::ceil(rPx));
    const float r2 = rPx * rPx;
    for (const splatglue::Pt2 &p : pts) {
        const int cx = int(p.x), cy = int(p.y);
        for (int dy = -rxi; dy <= rxi; ++dy) {
            const int y = cy + dy;
            if (y < 0 || y >= h)
                continue;
            for (int dx = -rxi; dx <= rxi; ++dx) {
                const int x = cx + dx;
                if (x < 0 || x >= w)
                    continue;
                if (float(dx * dx + dy * dy) > r2)
                    continue;
                float &a = acc[size_t(y) * size_t(w) + size_t(x)];
                a = 1.0f - (1.0f - a) * (1.0f - opacity);
            }
        }
    }

    int region = 0, covered = 0;
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            const size_t idx = size_t(y) * size_t(w) + size_t(x);
            if (edt[idx] <= 0.0f) {
                ++region;
                if (acc[idx] > 0.5f)
                    ++covered;
            }
        }
    return region > 0 ? float(covered) / float(region) : 0.0f;
}

int main() {
    const int w = 96, h = 96;
    const float cx = 48.0f, cy = 48.0f, R = 40.0f;
    const std::vector<uint8_t> rgba = makeDiskRaster(w, h, cx, cy, R);
    const std::vector<float> edt = mask::signedDistanceField(rgba.data(), w, h, 0);
    CHECK(!edt.empty(), "cover: edt computed");
    splatglue::BBox bb;
    const bool hasRegion = splatglue::regionBBox(edt.data(), w, h, bb);
    CHECK(hasRegion, "cover: region bbox found");

    const uint32_t seed = 0x1234567u;

    std::printf("--- high Fill+Flow+Density -> coverage ~ 1 ---\n");
    const float hi = coverage(edt.data(), w, h, bb, 0.60f, 1.0f, 0.90f, seed);
    std::printf("    high coverage = %.3f\n", hi);
    CHECK(hi > 0.90f, "cover: high params -> near-solid coverage");

    std::printf("--- low Fill+Flow+Density -> sparse ---\n");
    const float lo = coverage(edt.data(), w, h, bb, 0.08f, 0.30f, 0.15f, seed);
    std::printf("    low coverage = %.3f\n", lo);
    CHECK(lo < 0.50f, "cover: low params -> sparse coverage");
    CHECK(hi > lo, "cover: high coverage exceeds low coverage");

    std::printf(g_fail ? "splat_cover_gate: FAILED\n" : "splat_cover_gate: OK\n");
    return g_fail ? 1 : 0;
}