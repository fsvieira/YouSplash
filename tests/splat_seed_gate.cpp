// Splat seed gate (plan "splat_seed_gate"). Standalone: no Qt, no Vulkan.
// Validates the advancing emission seed threaded through the Qt-free rejection
// sampler (splatglue::sampleRegion):
//   * same region + same seed  -> identical sample set (bit-reproducible);
//   * same region + diff seed  -> different sample set (repeated passes reshuffle
//     and fill in instead of coinciding).
//
// Pass criteria (exit 0).

#include "mask.hpp"
#include "splat_glue.hpp"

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

static bool sameSet(const std::vector<splatglue::Pt2> &a, const std::vector<splatglue::Pt2> &b) {
    if (a.size() != b.size())
        return false;
    for (size_t i = 0; i < a.size(); ++i)
        if (a[i].x != b[i].x || a[i].y != b[i].y)
            return false;
    return true;
}

int main() {
    const int w = 64, h = 64;
    const std::vector<uint8_t> rgba = makeDiskRaster(w, h, 32.0f, 32.0f, 20.0f);
    const std::vector<float> edt = mask::signedDistanceField(rgba.data(), w, h, 0);
    CHECK(!edt.empty(), "seed: edt computed");
    splatglue::BBox bb;
    const bool hasRegion = splatglue::regionBBox(edt.data(), w, h, bb);
    CHECK(hasRegion, "seed: region bbox found");

    const int N = 256;
    const int nonce = 12345; // fixed position hash (same position)
    const int maxAttempts = 100000;

    // --- 1. Same seed -> identical set ------------------------------------
    std::printf("--- same seed -> identical samples ---\n");
    {
        std::vector<splatglue::Pt2> a, b;
        splatglue::sampleRegion(edt.data(), w, h, bb, N, nonce, maxAttempts, a, 0x1234567u);
        splatglue::sampleRegion(edt.data(), w, h, bb, N, nonce, maxAttempts, b, 0x1234567u);
        CHECK(sameSet(a, b), "seed: same seed -> identical set");
    }

    // --- 2. Different seed -> different set -------------------------------
    std::printf("--- different seed -> different samples ---\n");
    {
        std::vector<splatglue::Pt2> a, b;
        splatglue::sampleRegion(edt.data(), w, h, bb, N, nonce, maxAttempts, a, 0x1234567u);
        splatglue::sampleRegion(edt.data(), w, h, bb, N, nonce, maxAttempts, b, 0x89ABCDEu);
        CHECK(!sameSet(a, b), "seed: different seed -> different set");
    }

    // --- 3. Advancing seed (kSeedStep) reshuffles -------------------------
    std::printf("--- advancing seed reshuffles ---\n");
    {
        std::vector<splatglue::Pt2> a, b;
        const uint32_t s0 = 0x9E3779B9u;
        const uint32_t s1 = s0 + 0x9E3779B9u; // one kSeedStep later
        splatglue::sampleRegion(edt.data(), w, h, bb, N, nonce, maxAttempts, a, s0);
        splatglue::sampleRegion(edt.data(), w, h, bb, N, nonce, maxAttempts, b, s1);
        CHECK(!sameSet(a, b), "seed: advancing seed -> different set");
    }

    std::printf(g_fail ? "splat_seed_gate: FAILED\n" : "splat_seed_gate: OK\n");
    return g_fail ? 1 : 0;
}