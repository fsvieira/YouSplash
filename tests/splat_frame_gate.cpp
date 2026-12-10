// Splat frame gate (plan "Splats glue — 1st brush"). Standalone: no Qt, no Vulkan.
// Validates the Qt-free helpers added for the splat "cola" (add-mass) brush:
//   - splatLocalFrame: centroid + mean-plane normal (smallest-eigenvalue direction)
//     + per-axis std devs of a planar cloud; the normal is oriented toward the
//     fallback (deterministic sign);
//   - splatLocalFrame: too-few / isotropic clouds are invalid and use the fallback;
//   - splatLocalFrame is deterministic;
//   - SplatVolume::gatherInRadius returns exactly the splats within the radius.
//
// Pass criteria (exit 0).

#include "splat.hpp"
#include "splat_volume.hpp"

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

static Splat mk(float px, float py, float pz, float sc, float op) {
    Splat s{};
    s.pos[0] = px; s.pos[1] = py; s.pos[2] = pz;
    s.scale[0] = sc; s.scale[1] = sc; s.scale[2] = sc;
    s.quat[0] = 0.0f; s.quat[1] = 0.0f; s.quat[2] = 0.0f; s.quat[3] = 1.0f;
    s.rgb[0] = s.rgb[1] = s.rgb[2] = 1.0f;
    s.opacity = op;
    s.falloff = splatcfg::kEdgeSoftMin;
    return s;
}

static SplatSeed mkSeed(float x, float y, float z, float r) {
    SplatSeed s;
    s.pos[0] = x; s.pos[1] = y; s.pos[2] = z;
    s.radius = r;
    s.quat[0] = s.quat[1] = s.quat[2] = 0.0f; s.quat[3] = 1.0f;
    s.rgb[0] = s.rgb[1] = s.rgb[2] = 1.0f;
    s.opacity = 1.0f;
    s.flat = splatcfg::kFlat;
    return s;
}

static void testPlanarFrame() {
    std::printf("--- planar cloud: centroid + normal + std devs ---\n");
    // 3x3 grid in the z=0 plane, spacing 0.05, thin splats (scale 0.01).
    std::vector<Splat> s;
    for (int j = -1; j <= 1; ++j)
        for (int i = -1; i <= 1; ++i)
            s.push_back(mk(0.05f * i, 0.05f * j, 0.0f, 0.01f, 1.0f));
    const float fb[3] = { 0.0f, 0.0f, 1.0f };
    const SplatFrame f = splatLocalFrame(s.data(), int(s.size()), fb);
    CHECK(f.count == 9, "frame: count");
    CHECK(f.valid, "frame: planar cloud is valid");
    CHECK(std::fabs(f.center[0]) < 1e-5f && std::fabs(f.center[1]) < 1e-5f,
          "frame: centroid at the grid center");
    // Normal is the thin axis (z), oriented toward the fallback +z.
    CHECK(std::fabs(f.normal[0]) < 1e-4f && std::fabs(f.normal[1]) < 1e-4f &&
              f.normal[2] > 0.999f,
          "frame: normal is +z (mean plane)");
    // The two in-plane std devs are ~the grid spread; the thin one is ~splat scale.
    CHECK(f.scale[0] < 0.5f * f.scale[2], "frame: thin axis << spread axis");
    CHECK(f.radius > 0.04f, "frame: radius covers the in-plane spread");
}

static void testNormalSignFollowsFallback() {
    std::printf("--- normal sign follows the fallback ---\n");
    std::vector<Splat> s;
    for (int j = -1; j <= 1; ++j)
        for (int i = -1; i <= 1; ++i)
            s.push_back(mk(0.05f * i, 0.05f * j, 0.0f, 0.01f, 1.0f));
    const float fbDown[3] = { 0.0f, 0.0f, -1.0f };
    const SplatFrame f = splatLocalFrame(s.data(), int(s.size()), fbDown);
    CHECK(f.valid && f.normal[2] < -0.999f, "frame: normal oriented toward -z fallback");
}

static void testDegenerateFallback() {
    std::printf("--- too few / isotropic clouds fall back ---\n");
    const float fb[3] = { 0.0f, 0.0f, 1.0f };
    Splat two[2] = { mk(0.0f, 0.0f, 0.0f, 0.01f, 1.0f), mk(0.05f, 0.0f, 0.0f, 0.01f, 1.0f) };
    SplatFrame f2 = splatLocalFrame(two, 2, fb);
    CHECK(!f2.valid, "frame: 2 splats -> invalid");
    CHECK(f2.normal[2] > 0.999f, "frame: 2 splats -> fallback normal");

    // Isotropic: +/-a on each axis -> covariance ~equal in all axes -> no thin axis.
    std::vector<Splat> iso;
    const float a = 0.05f;
    iso.push_back(mk(a, 0, 0, 0.01f, 1)); iso.push_back(mk(-a, 0, 0, 0.01f, 1));
    iso.push_back(mk(0, a, 0, 0.01f, 1)); iso.push_back(mk(0, -a, 0, 0.01f, 1));
    iso.push_back(mk(0, 0, a, 0.01f, 1)); iso.push_back(mk(0, 0, -a, 0.01f, 1));
    SplatFrame fi = splatLocalFrame(iso.data(), int(iso.size()), fb);
    CHECK(!fi.valid, "frame: isotropic cloud -> invalid (no mean plane)");
    CHECK(fi.normal[2] > 0.999f, "frame: isotropic -> fallback normal");

    SplatFrame fe = splatLocalFrame(nullptr, 0, fb);
    CHECK(!fe.valid && fe.count == 0, "frame: empty -> invalid");
}

static void testDeterminism() {
    std::printf("--- splatLocalFrame is deterministic ---\n");
    std::vector<Splat> s;
    for (int j = -1; j <= 1; ++j)
        for (int i = -1; i <= 1; ++i)
            s.push_back(mk(0.05f * i, 0.05f * j, 0.0f, 0.01f, 1.0f));
    const float fb[3] = { 0.0f, 0.0f, 1.0f };
    const SplatFrame a = splatLocalFrame(s.data(), int(s.size()), fb);
    const SplatFrame b = splatLocalFrame(s.data(), int(s.size()), fb);
    CHECK(a.center[0] == b.center[0] && a.normal[0] == b.normal[0] && a.scale[2] == b.scale[2],
          "frame: deterministic");
}

static void testGatherInRadius() {
    std::printf("--- gatherInRadius: within / outside ---\n");
    SplatVolume vol;
    SplatSeed in[3] = {
        mkSeed(0.0f, 0.0f, 0.0f, 0.01f),
        mkSeed(0.01f, 0.0f, 0.0f, 0.01f),
        mkSeed(0.0f, 0.01f, 0.0f, 0.01f),
    };
    SplatSeed out = mkSeed(0.5f, 0.5f, 0.5f, 0.01f);
    CHECK(vol.emitSeeds(in, 3) == 3, "gather: emitted 3 inside");
    CHECK(vol.emitOne(out) == 1, "gather: emitted 1 outside");

    const float p[3] = { 0.0f, 0.0f, 0.0f };
    std::vector<Splat> got = vol.gatherInRadius(p, 0.05f);
    CHECK(got.size() == 3, "gather: finds exactly the 3 splats within R");
    std::vector<Splat> none = vol.gatherInRadius(p, 1e-4f);
    CHECK(none.size() == 1, "gather: tiny R finds only the center splat");
}

static void testPreStrokeFilter() {
    std::printf("--- gatherInRadius(base): only pre-stroke splats ---\n");
    SplatVolume vol;
    // Pre-stroke: 2 splats near the origin.
    SplatSeed pre[2] = { mkSeed(0.0f, 0.0f, 0.0f, 0.01f), mkSeed(0.01f, 0.0f, 0.0f, 0.01f) };
    CHECK(vol.emitSeeds(pre, 2) == 2, "filter: emitted 2 pre-stroke");
    const std::unordered_map<int64_t, size_t> base = vol.captureBaseSizes();

    // During the stroke: 3 more splats in the same region (must be ignored).
    SplatSeed post[3] = {
        mkSeed(0.0f, 0.01f, 0.0f, 0.01f),
        mkSeed(0.02f, 0.0f, 0.0f, 0.01f),
        mkSeed(0.0f, 0.0f, 0.01f, 0.01f),
    };
    CHECK(vol.emitSeeds(post, 3) == 3, "filter: emitted 3 during stroke");

    const float p[3] = { 0.0f, 0.0f, 0.0f };
    std::vector<Splat> all = vol.gatherInRadius(p, 0.05f);
    CHECK(all.size() == 5, "filter: unfiltered gather sees all 5");
    std::vector<Splat> preOnly = vol.gatherInRadius(p, 0.05f, base);
    CHECK(preOnly.size() == 2, "filter: base gather sees only the 2 pre-stroke");
}

int main() {
    testPlanarFrame();
    testNormalSignFollowsFallback();
    testDegenerateFallback();
    testDeterminism();
    testGatherInRadius();
    testPreStrokeFilter();

    if (g_fail == 0) {
        std::printf("splat_frame_gate: PASS\n");
        return 0;
    }
    std::printf("splat_frame_gate: %d FAILURE(S)\n", g_fail);
    return 1;
}