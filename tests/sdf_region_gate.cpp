// Region-extrude 1:1 gate (plan "1:1 Conversion of the stroke: region surface +
// extrude"). Standalone: no Qt, no Vulkan. Validates SdfVolume::stampRegion:
//   a synthetic full-square mask region -> a solid slab whose footprint equals
//   the drawn region (NO halfWidth inflation), empty beyond the halo, thickness
//   = 2*halfThick, an internal hole stays empty, the field is ~1-Lipschitz with
//   an exact-empty far halo, a thin line becomes a thin wall, two blobs are both
//   filled, and the result is deterministic.
//
// The projection mirrors the app (camera on +Z at camDist, identity model): a
// mask pixel (sx,sy) at the paint depth maps to world (x,y,0) with
//   halfH = depth*tanHalfFov, halfW = halfH*aspect, x = (2sx/fbW-1)*halfW,
//   y = (1-2sy/fbH)*halfH.
//
// Pass criteria (exit 0).

#include "mask.hpp"
#include "sdf_volume.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

using sdf::Vec;

static int g_fail = 0;

#define CHECK(cond, msg)                                                                           \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            std::printf("FAIL: %s\n", msg);                                                        \
            ++g_fail;                                                                              \
        }                                                                                          \
    } while (0)

static constexpr float kV     = sdfcfg::kVoxelSize;
static constexpr float kEmpty = sdfcfg::kEmpty;

// Fixed camera-facing setup: identity model, plane z=0 (planeD=0).
static constexpr float kCamDist   = 3.0f;
static constexpr float kPaintDepth = 3.0f;
static constexpr float kTanHalf   = 0.41421356f; // tan(45deg/2)
static constexpr int   kFb        = 200;

static RegionXform makeXform() {
    RegionXform xf; // identity model (default)
    xf.camDist = kCamDist;
    xf.tanHalfFov = kTanHalf;
    xf.aspect = 1.0f;
    xf.fbW = kFb;
    xf.fbH = kFb;
    return xf;
}

// World position of a mask pixel at the paint depth (plane z=0).
static Vec worldFromPx(float sx, float sy) {
    const float halfH = kPaintDepth * kTanHalf;
    const float halfW = halfH; // aspect 1
    const float ndcX = 2.0f * sx / float(kFb) - 1.0f;
    const float ndcYgl = 1.0f - 2.0f * sy / float(kFb);
    return Vec{ndcX * halfW, ndcYgl * halfH, kCamDist - kPaintDepth};
}

// World size of one mask pixel at the paint depth.
static float worldPerPx() { return 2.0f * kPaintDepth * kTanHalf / float(kFb); }

static std::vector<uint8_t> makeBuf() { return std::vector<uint8_t>(size_t(kFb) * kFb * 4, 0); }

static void setPx(std::vector<uint8_t> &b, int x, int y) {
    const size_t o = (size_t(y) * kFb + x) * 4;
    b[o + 0] = 255;
    b[o + 1] = 255;
    b[o + 2] = 255;
    b[o + 3] = 255;
}

static void fillRect(std::vector<uint8_t> &b, int x0, int y0, int x1, int y1) {
    for (int y = y0; y <= y1; ++y)
        for (int x = x0; x <= x1; ++x)
            setPx(b, x, y);
}

static SdfVolume stamp(const std::vector<uint8_t> &buf, float halfThick) {
    SdfVolume vol;
    const std::vector<float> edt = mask::signedDistanceField(buf.data(), kFb, kFb);
    vol.stampRegion(edt.data(), kFb, kFb, makeXform(), Vec{0.0f, 0.0f, 1.0f}, 0.0f, halfThick,
                    0xFF0000FFu, 1.0f);
    return vol;
}

static void testFilledSquare() {
    std::printf("--- filled square (1:1 slab) ---\n");
    std::vector<uint8_t> b = makeBuf();
    fillRect(b, 70, 70, 130, 130); // 60px square, center px (100,100) -> world (0,0)
    const float halfThick = 0.005f;
    SdfVolume vol = stamp(b, halfThick);

    // Solid inside the drawn footprint (center and an interior point).
    CHECK(vol.sampleDist(Vec{0.0f, 0.0f, 0.0f}) < 0.0f, "square: center is solid");
    CHECK(vol.sampleDist(Vec{0.2f, 0.2f, 0.0f}) < 0.0f, "square: interior is solid");
    // 1:1 footprint: just inside the edge solid, just outside empty (no inflation).
    const float edge = 30.0f * worldPerPx(); // world half-extent of the square
    CHECK(vol.sampleDist(Vec{edge - 3.0f * kV, 0.0f, 0.0f}) < 0.0f, "square: just inside edge solid");
    CHECK(vol.sampleDist(Vec{edge + 6.0f * kV, 0.0f, 0.0f}) > 0.0f, "square: just outside edge empty");
    // Empty far outside (beyond halo) reads kEmpty.
    CHECK(std::fabs(vol.sampleDist(Vec{0.6f, 0.0f, 0.0f}) - kEmpty) < 1e-6f, "square: far outside = kEmpty");
    // Thickness = 2*halfThick (symmetric slab): solid within, empty beyond.
    CHECK(vol.sampleDist(Vec{0.0f, 0.0f, halfThick - kV}) < 0.0f, "square: solid within halfThick");
    CHECK(vol.sampleDist(Vec{0.0f, 0.0f, halfThick + kV}) > 0.0f, "square: empty beyond halfThick");
    // Halo: just outside the edge the distance is positive and below kEmpty.
    const float haloD = vol.sampleDist(Vec{edge + 2.0f * kV, 0.0f, 0.0f});
    CHECK(haloD > 0.0f && haloD < kEmpty, "square: halo distance in (0,kEmpty)");
    // ~1-Lipschitz across the edge.
    float maxJump = 0.0f;
    for (int i = 0; i < 40; ++i) {
        const float x = edge - 5.0f * kV + float(i) * kV;
        const float d0 = vol.sampleDist(Vec{x, 0.0f, 0.0f});
        const float d1 = vol.sampleDist(Vec{x + kV, 0.0f, 0.0f});
        maxJump = std::max(maxJump, std::fabs(d1 - d0));
    }
    CHECK(maxJump < 2.0f * kV, "square: field ~1-Lipschitz");

    // Determinism.
    SdfVolume vol2 = stamp(b, halfThick);
    bool same = vol.bricks().size() == vol2.bricks().size();
    for (const auto &kv : vol.bricks()) {
        const auto &o = vol2.bricks().at(kv.first);
        for (int i = 0; i < sdfcfg::kBrick * sdfcfg::kBrick * sdfcfg::kBrick; ++i)
            if (kv.second.dist[i] != o.dist[i] || kv.second.color[i] != o.color[i]) { same = false; break; }
        if (!same) break;
    }
    CHECK(same, "square: deterministic");
}

static void testHole() {
    std::printf("--- internal hole stays empty ---\n");
    std::vector<uint8_t> b = makeBuf();
    fillRect(b, 70, 70, 130, 130); // outer square
    // Punch a hole: clear the inner region (background) by not painting it.
    // Rebuild as a border: fill outer, then zero the inner pixels.
    for (int y = 90; y <= 110; ++y)
        for (int x = 90; x <= 110; ++x) {
            const size_t o = (size_t(y) * kFb + x) * 4;
            b[o + 0] = b[o + 1] = b[o + 2] = b[o + 3] = 0;
        }
    SdfVolume vol = stamp(b, 0.005f);
    // Center (world 0,0) is inside the hole -> empty.
    CHECK(vol.sampleDist(Vec{0.0f, 0.0f, 0.0f}) > 0.0f, "hole: center is empty");
    // A point in the border (world x ~ 0.3, between inner 0.124 and outer 0.373) is solid.
    CHECK(vol.sampleDist(Vec{0.3f, 0.0f, 0.0f}) < 0.0f, "hole: border is solid");
}

static void testThinLine() {
    std::printf("--- thin line -> thin wall ---\n");
    std::vector<uint8_t> b = makeBuf();
    fillRect(b, 70, 98, 130, 102); // 4px tall bar
    SdfVolume vol = stamp(b, 0.005f);
    CHECK(vol.sampleDist(Vec{0.0f, 0.0f, 0.0f}) < 0.0f, "line: center solid");
    const float halfW = 2.0f * worldPerPx(); // world half-height of the 4px bar
    CHECK(vol.sampleDist(Vec{0.0f, halfW - kV, 0.0f}) < 0.0f, "line: within the wall solid");
    CHECK(vol.sampleDist(Vec{0.0f, halfW + 6.0f * kV, 0.0f}) > 0.0f, "line: outside the wall empty");
}

static void testTwoBlobs() {
    std::printf("--- two blobs both filled ---\n");
    std::vector<uint8_t> b = makeBuf();
    fillRect(b, 40, 80, 80, 120);   // blob A (center px 60,100)
    fillRect(b, 120, 80, 160, 120); // blob B (center px 140,100)
    SdfVolume vol = stamp(b, 0.005f);
    const Vec cA = worldFromPx(60.0f, 100.0f);
    const Vec cB = worldFromPx(140.0f, 100.0f);
    CHECK(vol.sampleDist(cA) < 0.0f, "two blobs: A solid");
    CHECK(vol.sampleDist(cB) < 0.0f, "two blobs: B solid");
    // The gap between them (px 100, world 0) is empty.
    CHECK(vol.sampleDist(Vec{0.0f, 0.0f, 0.0f}) > 0.0f, "two blobs: gap empty");
}

int main() {
    testFilledSquare();
    testHole();
    testThinLine();
    testTwoBlobs();

    if (g_fail == 0) {
        std::printf("sdf_region_gate: PASS\n");
        return 0;
    }
    std::printf("sdf_region_gate: %d FAILURE(S)\n", g_fail);
    return 1;
}