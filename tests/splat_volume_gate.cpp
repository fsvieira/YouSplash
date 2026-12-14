// Splat-volume gate (plan "Volume"). Standalone: no Qt, no Vulkan. Validates the
// persistent-splat store (src/splat_volume.hpp/.cpp):
//   - emission is capped (count <= kMaxSplats, per-seed radius bounded);
//   - spatial bucketing + dirty tracking are correct (touched cells reported,
//     clearDirty empties them);
//   - the dynamic AABB grows to bound every emitted splat;
//   - cell-key packing round-trips for negative coords;
//   - emission is deterministic (same seeds -> same count/bounds/buckets).
//
// Pass criteria (exit 0).

#include "splat_volume.hpp"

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

static SplatSeed mk(float x, float y, float z, float r, float op) {
    SplatSeed s;
    s.pos[0] = x; s.pos[1] = y; s.pos[2] = z;
    s.scale[0] = s.scale[1] = s.scale[2] = r;
    s.quat[0] = 0.0f; s.quat[1] = 0.0f; s.quat[2] = 0.0f; s.quat[3] = 1.0f;
    s.rgb[0] = 1.0f; s.rgb[1] = 0.0f; s.rgb[2] = 0.0f;
    s.opacity = op;
    s.relief = 0.57f; // distinctive non-zero: seed->splat passthrough must preserve it
    return s;
}

static void testEmitBucketsDirty() {
    std::printf("--- emit: count / buckets / dirty ---\n");
    SplatVolume vol;
    std::vector<SplatSeed> seeds{
        mk(0.0f, 0.0f, 0.0f, 0.01f, 1.0f),
        mk(0.005f, 0.0f, 0.0f, 0.01f, 1.0f),   // same cell (cell = 0.02)
        mk(0.5f, 0.5f, 0.5f, 0.01f, 0.5f),     // far cell
    };
    const int n = vol.emitSeeds(seeds.data(), int(seeds.size()));
    CHECK(n == 3, "emit: 3 emitted");
    CHECK(vol.totalSplats() == 3, "emit: total == 3");
    CHECK(vol.dirtyCells().size() == 2, "emit: 2 dirty cells (two near, one far)");
    // Bucket sizes: the near cell holds 2, the far cell 1.
    int nearCount = 0, farCount = 0;
    for (const auto &kv : vol.buckets()) {
        if (kv.second.size() == 2) nearCount += int(kv.second.size());
        if (kv.second.size() == 1) farCount += int(kv.second.size());
    }
    CHECK(nearCount == 2, "emit: near cell has 2 splats");
    CHECK(farCount == 1, "emit: far cell has 1 splat");
    // Relief passthrough: every stored splat carries its seed's baked relief.
    bool reliefOk = true;
    for (const auto &kv : vol.buckets())
        for (const Splat &sp : kv.second)
            reliefOk = reliefOk && sp.relief == 0.57f;
    CHECK(reliefOk, "emit: seed relief baked verbatim into stored splats");
    vol.clearDirty();
    CHECK(vol.dirtyCells().empty(), "emit: clearDirty empties the dirty set");
}

static void testBoundsGrow() {
    std::printf("--- bounds grow to bound every splat ---\n");
    SplatVolume vol;
    CHECK(!vol.boundsValid(), "bounds: invalid when empty");
    std::vector<SplatSeed> seeds{ mk(-0.1f, -0.2f, -0.3f, 0.01f, 1.0f),
                                  mk(0.4f, 0.5f, 0.6f, 0.02f, 1.0f) };
    vol.emitSeeds(seeds.data(), int(seeds.size()));
    CHECK(vol.boundsValid(), "bounds: valid after emit");
    const float *lo = vol.boundsMin();
    const float *hi = vol.boundsMax();
    // The AABB must contain each center (with its extent).
    for (const SplatSeed &s : seeds) {
        const float ext = std::max(s.scale[0], std::max(s.scale[1], s.scale[2]));
        for (int k = 0; k < 3; ++k) {
            CHECK(lo[k] <= s.pos[k] - ext + 1e-5f, "bounds: min <= center-extent");
            CHECK(hi[k] >= s.pos[k] + ext - 1e-5f, "bounds: max >= center+extent");
        }
    }
}

static void testCap() {
    std::printf("--- cap: count never exceeds kMaxSplats ---\n");
    SplatVolume vol;
    const int over = splatcfg::kMaxSplats + 16;
    std::vector<SplatSeed> seeds;
    seeds.reserve(size_t(over));
    for (int i = 0; i < over; ++i)
        seeds.push_back(mk(float(i) * 0.001f, 0.0f, 0.0f, 0.005f, 1.0f));
    const int n = vol.emitSeeds(seeds.data(), over);
    CHECK(n == splatcfg::kMaxSplats, "cap: emitted == kMaxSplats");
    CHECK(vol.totalSplats() == size_t(splatcfg::kMaxSplats), "cap: total == kMaxSplats");
}

static void testDeterminism() {
    std::printf("--- determinism: same seeds -> same result ---\n");
    std::vector<SplatSeed> seeds;
    for (int i = 0; i < 200; ++i)
        seeds.push_back(mk(float(i % 20) * 0.01f, float(i / 20) * 0.01f, 0.0f, 0.01f, 0.7f));
    SplatVolume a, b;
    a.emitSeeds(seeds.data(), int(seeds.size()));
    b.emitSeeds(seeds.data(), int(seeds.size()));
    CHECK(a.totalSplats() == b.totalSplats(), "det: same count");
    CHECK(a.buckets().size() == b.buckets().size(), "det: same bucket count");
    for (int k = 0; k < 3; ++k) {
        CHECK(a.boundsMin()[k] == b.boundsMin()[k], "det: same bounds min");
        CHECK(a.boundsMax()[k] == b.boundsMax()[k], "det: same bounds max");
    }
}

static void testModifyAll() {
    std::printf("--- modifyAll: iterate-and-mutate-all (original-bucket dirty) ---\n");
    SplatVolume vol;
    // Cell = 0.02: splat 0 lives in cell x=0, splat 1 starts in cell x=0 too
    // (0.005) but is MOVED across the boundary into cell x=1's territory;
    // splat 2 is far away and untouched.
    std::vector<SplatSeed> seeds{
        mk(0.0f, 0.0f, 0.0f, 0.01f, 1.0f),
        mk(0.005f, 0.0f, 0.0f, 0.01f, 1.0f),
        mk(0.5f, 0.5f, 0.5f, 0.01f, 1.0f),
    };
    CHECK(vol.emitSeeds(seeds.data(), int(seeds.size())) == 3, "modifyAll: 3 emitted");
    vol.clearDirty();

    const int64_t homeKey = SplatVolume::packCellKey(0, 0, 0);
    const int changed = vol.modifyAll([&](int64_t key, size_t index, Splat &sp) -> bool {
        // The key/index handed to the mutation must address this very splat.
        if (key == homeKey && sp.pos[0] < 0.01f) {
            if (index == 0) {
                sp.opacity = 0.25f; // in-place change, no move
            } else {
                sp.pos[0] = 0.05f; // move across a cell boundary
            }
            return true;
        }
        return false;
    });
    CHECK(changed == 2, "modifyAll: exactly the 2 selected splats changed");
    CHECK(vol.dirtyCells().count(homeKey) == 1,
          "modifyAll: ORIGINAL emission bucket marked dirty");
    CHECK(vol.dirtyCells().size() == 1,
          "modifyAll: no dirty key recomputed from the moved position");
    // Bucket pairing preserved: the moved splat stays in its emission bucket
    // (count and order unchanged), only its fields changed.
    const auto bit = vol.buckets().find(homeKey);
    CHECK(bit != vol.buckets().end() && bit->second.size() == 2,
          "modifyAll: moved splat stays in its emission bucket");
    CHECK(bit != vol.buckets().end() && std::fabs(bit->second[1].pos[0] - 0.05f) < 1e-6f,
          "modifyAll: moved splat lands at its new position in the old bucket");
    CHECK(bit != vol.buckets().end() && std::fabs(bit->second[0].opacity - 0.25f) < 1e-6f,
          "modifyAll: unmoved splat mutated in place");
    CHECK(vol.totalSplats() == 3, "modifyAll: count unchanged");

    // A mutation that changes nothing flags nothing.
    vol.clearDirty();
    const int none = vol.modifyAll([](int64_t, size_t, Splat &) -> bool { return false; });
    CHECK(none == 0 && vol.dirtyCells().empty(),
          "modifyAll: no-change pass returns 0 and marks nothing dirty");
}

static void testAnisotropicSeed() {
    std::printf("--- anisotropic seed: scale[3] passes through verbatim ---\n");
    SplatVolume vol;
    SplatSeed sd = mk(0.3f, 0.3f, 0.3f, 0.01f, 1.0f);
    sd.scale[0] = 0.01f; sd.scale[1] = 0.04f; sd.scale[2] = 0.002f; // elongated ellipsoid
    CHECK(vol.emitOne(sd) == 1, "aniso: emitted");
    bool found = false;
    for (const auto &kv : vol.buckets())
        for (const Splat &sp : kv.second)
            if (sp.pos[0] == 0.3f) {
                found = true;
                CHECK(sp.scale[0] == 0.01f && sp.scale[1] == 0.04f && sp.scale[2] == 0.002f,
                      "aniso: distinct per-axis scales preserved (no spherical forcing)");
            }
    CHECK(found, "aniso: splat stored");
    // AABB extent uses the largest axis (0.04 here).
    CHECK(vol.boundsValid() && vol.boundsMax()[0] >= 0.3f + 0.04f - 1e-6f &&
              vol.boundsMin()[1] <= 0.3f - 0.04f + 1e-6f,
          "aniso: AABB grows by max(scale[0..2])");
    // Sub-floor axes clamp to 1e-6, never zero/negative.
    SplatSeed tiny = mk(0.0f, 0.0f, 0.0f, 0.0f, 1.0f);
    tiny.scale[0] = tiny.scale[1] = tiny.scale[2] = 0.0f;
    SplatVolume vol2;
    vol2.emitOne(tiny);
    for (const auto &kv : vol2.buckets())
        for (const Splat &sp : kv.second)
            CHECK(sp.scale[0] >= 1e-6f && sp.scale[1] >= 1e-6f && sp.scale[2] >= 1e-6f,
                  "aniso: zero scales floored at 1e-6");
}

static void testPackRoundtrip() {
    std::printf("--- cell-key packing round-trips (incl. negatives) ---\n");
    const int coords[][3] = { {0, 0, 0}, {1, -1, 5}, {-100, 200, -300}, {12345, -6789, 4242} };
    for (const auto &c : coords) {
        const int64_t k = SplatVolume::packCellKey(c[0], c[1], c[2]);
        int x, y, z;
        SplatVolume::unpackCellKey(k, x, y, z);
        CHECK(x == c[0] && y == c[1] && z == c[2], "pack: roundtrip");
    }
}

int main() {
    testEmitBucketsDirty();
    testBoundsGrow();
    testCap();
    testDeterminism();
    testModifyAll();
    testAnisotropicSeed();
    testPackRoundtrip();

    if (g_fail == 0) {
        std::printf("splat_volume_gate: PASS\n");
        return 0;
    }
    std::printf("splat_volume_gate: %d FAILURE(S)\n", g_fail);
    return 1;
}