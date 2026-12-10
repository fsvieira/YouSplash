// Flatten gate (plan "Flatten brush"). Standalone: no Qt, no Vulkan. Validates
// SplatVolume::modifyInRadius: splats within the radius move toward the target
// plane, splats outside the radius are untouched, and touched cells are marked
// dirty. Deterministic.
//
// Pass criteria (exit 0).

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

static SplatSeed mk(float x, float y, float z, float r) {
    SplatSeed s;
    s.pos[0] = x; s.pos[1] = y; s.pos[2] = z;
    s.radius = r;
    s.quat[0] = 0.0f; s.quat[1] = 0.0f; s.quat[2] = 0.0f; s.quat[3] = 1.0f;
    s.rgb[0] = 1.0f; s.rgb[1] = 1.0f; s.rgb[2] = 1.0f;
    s.opacity = 1.0f;
    s.flat = splatcfg::kFlat;
    return s;
}

int main() {
    // Plane z = 0, normal +Z, D = 0. Splats sit at +/-0.10 on both sides.
    std::printf("--- modifyInRadius: move toward plane z=0 ---\n");
    SplatVolume vol;
    std::vector<SplatSeed> seeds{
        mk(-0.06f, 0.0f, 0.10f, 0.005f),  // inside radius, above plane
        mk(0.06f, 0.0f, -0.10f, 0.005f),  // inside radius, below plane
        mk(0.50f, 0.0f, 0.10f, 0.005f),   // outside radius
    };
    const int n = vol.emitSeeds(seeds.data(), int(seeds.size()));
    CHECK(n == 3, "emit: 3 emitted");
    CHECK(vol.totalSplats() == 3, "emit: total == 3");

    float center[3] = { 0.0f, 0.0f, 0.0f };
    const float R = 0.20f;
    vol.modifyInRadius(center, R, [](Splat &sp) -> bool {
        const float d = sp.pos[2]; // signed distance to plane z=0 (normal +Z)
        sp.pos[2] -= d * 0.5f;     // move halfway to the plane
        return true;
    });

    // Buckets + mirror: read back the stored splats.
    const auto &buckets = vol.buckets();
    int insideMoved = 0;
    int outsideUnchanged = 0;
    for (const auto &kv : buckets) {
        for (const Splat &sp : kv.second) {
            const float dx = sp.pos[0];
            const float dy = sp.pos[1];
            const float dist = std::sqrt(dx * dx + dy * dy);
            if (dist <= R) {
                // Inside radius: should have moved halfway to z=0.
                const float expected = sp.pos[2]; // after move: d*0.5
                // The mutate halved |z|: original +/-0.10 -> +/-0.05.
                CHECK(std::fabs(std::fabs(sp.pos[2]) - 0.05f) < 1e-5f,
                      "modify: inside splat moved halfway to plane");
                ++insideMoved;
            } else {
                // Outside radius: unchanged.
                CHECK(std::fabs(std::fabs(sp.pos[2]) - 0.10f) < 1e-5f,
                      "modify: outside splat untouched");
                ++outsideUnchanged;
            }
        }
    }
    CHECK(insideMoved == 2, "modify: 2 inside splats moved");
    CHECK(outsideUnchanged == 1, "modify: 1 outside splat untouched");

    // Dirty cells must be non-empty (the inside cells were touched).
    CHECK(!vol.dirtyCells().empty(), "modify: dirty cells marked");
    vol.clearDirty();
    CHECK(vol.dirtyCells().empty(), "modify: clearDirty empties dirty set");

    if (g_fail == 0) {
        std::printf("splat_flatten_gate: PASS\n");
        return 0;
    }
    std::printf("splat_flatten_gate: %d FAILURE(S)\n", g_fail);
    return 1;
}
