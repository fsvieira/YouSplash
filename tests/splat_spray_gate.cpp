// Splat spray gate (plan "shaders + spray"). Standalone: no Qt, no Vulkan.
// Validates that the spray generator (src/spray.hpp) still honours its anti-blob
// bounds when reused for splat emission, that the radius is encoded 1:1 in world
// units, that generation is deterministic, and that the emitted seeds land in the
// persistent store (src/splat_volume) with the expected count and bounds.
//
// Pass criteria (exit 0).

#include "mask.hpp"
#include "splat_volume.hpp"
#include "spray.hpp"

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

static constexpr float kCamDist    = 3.0f;
static constexpr float kPaintDepth = 3.0f;
static constexpr float kTanHalf    = 0.41421356f;
static constexpr int   kFb         = 200;
static constexpr float kWpp        = 2.0f * kPaintDepth * kTanHalf / float(kFb);

static std::vector<uint8_t> makeBuf() { return std::vector<uint8_t>(size_t(kFb) * kFb * 4, 0); }
static void fillRect(std::vector<uint8_t> &b, int x0, int y0, int x1, int y1) {
    for (int y = y0; y <= y1; ++y)
        for (int x = x0; x <= x1; ++x) {
            const size_t o = (size_t(y) * kFb + x) * 4;
            b[o + 0] = b[o + 1] = b[o + 2] = b[o + 3] = 255;
        }
}
static std::vector<float> bandEdt() {
    std::vector<uint8_t> b = makeBuf();
    fillRect(b, 95, 95, 105, 105);
    return mask::signedDistanceField(b.data(), kFb, kFb);
}
static SprayParams makeParams(float refHalfWidth, float halfThick, float thickness,
                              float density) {
    SprayParams p;
    p.worldPerPx = kWpp;
    p.refHalfWidth = refHalfWidth;
    p.halfThick = halfThick;
    p.thickness = thickness;
    p.density = density;
    return p;
}

static void testBounds() {
    std::printf("--- generation: r / spacing / layers within anti-blob bounds ---\n");
    const std::vector<float> edt = bandEdt();
    const float rMin = 2.0f * sdfcfg::kVoxelSize;
    for (const float density : {0.0f, 0.5f, 1.0f}) {
        const SprayResult r = sprayGenerate(edt.data(), kFb, kFb, makeParams(0.03f, 0.01f, 0.5f, density));
        CHECK(!r.seeds.empty(), "gen: seeds produced");
        const float rMax = std::max(rMin, std::min(0.5f * 0.03f, spraycfg::kRadiusCap));
        CHECK(r.rWorld >= rMin - 1e-6f && r.rWorld <= rMax + 1e-6f, "gen: rWorld in [rMin,rMax]");
        CHECK(r.spacingWorld >= spraycfg::kSpacingMin * r.rWorld - 1e-6f, "gen: spacing >= kSpacingMin*r");
        CHECK(r.spacingWorld <= spraycfg::kSpacingMax * r.rWorld + 1e-6f, "gen: spacing <= kSpacingMax*r");
        CHECK(r.layers >= 1 && r.layers <= spraycfg::kMaxLayers, "gen: layers in [1,kMaxLayers]");
        CHECK(r.seeds.size() <= spraycfg::kMaxSeeds, "gen: count <= kMaxSeeds");
        bool rOk = true;
        for (const auto &s : r.seeds)
            if (std::fabs(s.rPx * kWpp - r.rWorld) > 1e-5f) rOk = false;
        CHECK(rOk, "gen: rPx encodes rWorld 1:1 (radiusScale=1)");
    }
}

static void testOverflowGrowsSpacing() {
    std::printf("--- overflow grows spacing, never radius ---\n");
    std::vector<uint8_t> b = makeBuf();
    fillRect(b, 0, 0, kFb - 1, kFb - 1);
    const std::vector<float> edt = mask::signedDistanceField(b.data(), kFb, kFb);
    const SprayResult r = sprayGenerate(edt.data(), kFb, kFb, makeParams(0.01f, 0.001f, 0.5f, 1.0f));
    CHECK(!r.seeds.empty(), "cap: seeds produced");
    CHECK(r.seeds.size() <= spraycfg::kMaxSeeds, "cap: count <= kMaxSeeds after overflow");
    const float rMax = std::max(2.0f * sdfcfg::kVoxelSize, std::min(0.5f * 0.01f, spraycfg::kRadiusCap));
    CHECK(r.rWorld <= rMax + 1e-6f, "cap: radius never grown to fit the budget");
}

static void testDeterminism() {
    std::printf("--- determinism: two calls identical ---\n");
    const std::vector<float> edt = bandEdt();
    const SprayResult a = sprayGenerate(edt.data(), kFb, kFb, makeParams(0.03f, 0.01f, 0.6f, 0.8f));
    const SprayResult b = sprayGenerate(edt.data(), kFb, kFb, makeParams(0.03f, 0.01f, 0.6f, 0.8f));
    CHECK(a.seeds.size() == b.seeds.size(), "det: same count");
    bool same = true;
    for (size_t i = 0; i < a.seeds.size() && same; ++i) {
        if (a.seeds[i].sx != b.seeds[i].sx || a.seeds[i].sy != b.seeds[i].sy ||
            a.seeds[i].rPx != b.seeds[i].rPx || a.seeds[i].along != b.seeds[i].along)
            same = false;
    }
    CHECK(same, "det: identical seeds");
}

static void testEmission() {
    std::printf("--- emission into the persistent store ---\n");
    const std::vector<float> edt = bandEdt();
    const SprayResult cloud = sprayGenerate(edt.data(), kFb, kFb, makeParams(0.03f, 0.01f, 0.6f, 0.8f));
    CHECK(!cloud.seeds.empty(), "emit: cloud non-empty");

    // Unproject each seed to the z=0 plane (identity model) and emit.
    std::vector<SplatSeed> seeds;
    seeds.reserve(cloud.seeds.size());
    const float halfW = kPaintDepth * kTanHalf;
    for (const auto &ms : cloud.seeds) {
        const float x = (2.0f * ms.sx / float(kFb) - 1.0f) * halfW;
        const float y = (1.0f - 2.0f * ms.sy / float(kFb)) * halfW;
        SplatSeed sd;
        sd.pos[0] = x; sd.pos[1] = y; sd.pos[2] = ms.along; // along the +Z normal
        sd.radius = cloud.rWorld;
        sd.quat[0] = sd.quat[1] = sd.quat[2] = 0.0f; sd.quat[3] = 1.0f;
        sd.rgb[0] = 0.0f; sd.rgb[1] = 1.0f; sd.rgb[2] = 0.0f;
        sd.opacity = 1.0f;
        sd.flat = splatcfg::kFlat;
        seeds.push_back(sd);
    }
    SplatVolume vol;
    const int n = vol.emitSeeds(seeds.data(), int(seeds.size()));
    CHECK(n == int(seeds.size()), "emit: all seeds stored");
    CHECK(vol.totalSplats() == seeds.size(), "emit: total matches");
    CHECK(vol.boundsValid(), "emit: bounds valid");
    // The footprint is 1:1 with the drawn band -> the AABB is near the plane.
    CHECK(vol.boundsMax()[2] < 0.05f, "emit: through-thickness extent is bounded");
}

static void testRadiusScalesWithBrush() {
    std::printf("--- radius grows monotonically with brush size (small brush -> smaller splat) ---\n");
    const std::vector<float> edt = bandEdt();
    // Below the radius cap and above rMin, rWorld tracks refHalfWidth linearly.
    const float sizes[] = {0.012f, 0.020f, 0.028f};
    float prev = 0.0f;
    for (const float rhw : sizes) {
        const SprayResult r = sprayGenerate(edt.data(), kFb, kFb, makeParams(rhw, 0.005f, 0.5f, 0.8f));
        CHECK(!r.seeds.empty(), "radius: seeds produced");
        CHECK(r.rWorld > prev, "radius: rWorld increases with refHalfWidth");
        prev = r.rWorld;
    }
}

int main() {
    testBounds();
    testOverflowGrowsSpacing();
    testDeterminism();
    testEmission();
    testRadiusScalesWithBrush();

    if (g_fail == 0) {
        std::printf("splat_spray_gate: PASS\n");
        return 0;
    }
    std::printf("splat_spray_gate: %d FAILURE(S)\n", g_fail);
    return 1;
}