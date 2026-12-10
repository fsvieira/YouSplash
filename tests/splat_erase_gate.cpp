// Eraser gate (plan "Eraser Tool"). Standalone: no Qt, no Vulkan.
// Validates the Qt-free eraser core:
//   * src/splat_erase.hpp  — inShell (lateral disk + depth band + front
//     tolerance) and lateralFalloff (cubic profile on the LATERAL distance);
//   * SplatVolume::removeCulled — compaction keeps only the survivors, updates
//     the count and RECOMPUTES the AABB (invalid when everything is removed);
//   * the erase mutation applied through SplatVolume::modifyInRadius lowers the
//     opacity of exactly the selected splats;
//   * determinism (identical inputs -> identical outputs).
//
// Pass criteria (exit 0).

#include "splat_erase.hpp"
#include "splat_volume.hpp"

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

static SplatSeed mk(float x, float y, float z, float r, float op) {
    SplatSeed s;
    s.pos[0] = x; s.pos[1] = y; s.pos[2] = z;
    s.radius = r;
    s.quat[0] = 0.0f; s.quat[1] = 0.0f; s.quat[2] = 0.0f; s.quat[3] = 1.0f;
    s.rgb[0] = 1.0f; s.rgb[1] = 1.0f; s.rgb[2] = 1.0f;
    s.opacity = op;
    s.flat = splatcfg::kFlat;
    return s;
}

// Collect every resident splat, sorted, so two stores can be compared exactly
// regardless of bucket iteration order.
struct Rec { float x, y, z, op; };
static std::vector<Rec> survivors(const SplatVolume &vol) {
    std::vector<Rec> out;
    for (const auto &kv : vol.buckets())
        for (const Splat &sp : kv.second)
            out.push_back({sp.pos[0], sp.pos[1], sp.pos[2], sp.opacity});
    std::sort(out.begin(), out.end(), [](const Rec &a, const Rec &b) {
        if (a.x != b.x) return a.x < b.x;
        if (a.y != b.y) return a.y < b.y;
        if (a.z != b.z) return a.z < b.z;
        return a.op < b.op;
    });
    return out;
}

static Splat findAt(const SplatVolume &vol, float x, float y, float z) {
    for (const auto &kv : vol.buckets())
        for (const Splat &sp : kv.second)
            if (std::fabs(sp.pos[0] - x) < 1e-6f && std::fabs(sp.pos[1] - y) < 1e-6f &&
                std::fabs(sp.pos[2] - z) < 1e-6f)
                return sp;
    return Splat{};
}

// One erase mutation over the whole store (Rbound covers every test splat),
// mirroring PlaneRenderer::eraseStamp: front-of-camera filter is skipped here
// (the store holds model space only), inShell + falloff gate the opacity cut.
static int eraseOnce(SplatVolume &vol, const splaterase::Brush &b, float Rbound, float strength) {
    int accepted = 0;
    vol.modifyInRadius(b.center, Rbound, [&](Splat &sp) -> bool {
        if (accepted >= splatcfg::kEraseMaxPerStamp)
            return false;
        if (!splaterase::inShell(b, sp.pos))
            return false;
        const float falloff = splaterase::lateralFalloff(b, sp.pos);
        if (falloff <= 0.0f)
            return false;
        const float op = std::max(0.0f, sp.opacity - strength * falloff);
        if (op == sp.opacity)
            return false;
        sp.opacity = op;
        ++accepted;
        return true;
    });
    return accepted;
}

int main() {
    // --- (a) inShell: lateral disk + depth band + front tolerance --------------
    std::printf("--- inShell ---\n");
    splaterase::Brush b;
    b.center[0] = 0.0f; b.center[1] = 0.0f; b.center[2] = 0.0f;
    b.axis[0] = 0.0f; b.axis[1] = 0.0f; b.axis[2] = 1.0f;
    b.radius = 0.2f; b.depth = 0.3f; b.frontTol = 0.05f;
    {
        const float in1[3] = { 0.0f, 0.0f, 0.1f };
        const float in2[3] = { 0.19f, 0.0f, 0.1f };
        const float in3[3] = { 0.0f, 0.0f, -0.04f };
        const float edge[3] = { 0.2f, 0.0f, 0.1f };
        const float outLat[3] = { 0.21f, 0.0f, 0.1f };
        const float outDeep[3] = { 0.0f, 0.0f, 0.31f };
        const float outFront[3] = { 0.0f, 0.0f, -0.1f };
        CHECK(splaterase::inShell(b, in1), "inShell: center of the disk is inside");
        CHECK(splaterase::inShell(b, in2), "inShell: within the lateral radius is inside");
        CHECK(splaterase::inShell(b, in3), "inShell: within the front tolerance is inside");
        CHECK(splaterase::inShell(b, edge), "inShell: the lateral edge (== R) is inside");
        CHECK(!splaterase::inShell(b, outLat), "inShell: beyond the lateral radius is out");
        CHECK(!splaterase::inShell(b, outDeep), "inShell: deeper than depth is out");
        CHECK(!splaterase::inShell(b, outFront), "inShell: in front beyond frontTol is out");
    }

    // --- (b) lateralFalloff: 1 at the center, 0 at the edge --------------------
    std::printf("--- lateralFalloff ---\n");
    {
        const float ctr[3] = { 0.0f, 0.0f, 0.1f };
        const float mid[3] = { 0.1f, 0.0f, 0.1f }; // t = 0.5
        const float edge[3] = { 0.2f, 0.0f, 0.1f };
        CHECK(std::fabs(splaterase::lateralFalloff(b, ctr) - 1.0f) < 1e-5f,
              "falloff: 1 at the brush center");
        CHECK(std::fabs(splaterase::lateralFalloff(b, mid) - 0.5f) < 1e-5f,
              "falloff: 0.5 at half the radius");
        CHECK(std::fabs(splaterase::lateralFalloff(b, edge) - 0.0f) < 1e-5f,
              "falloff: 0 at the lateral edge");
        // The profile keys on the LATERAL distance only: same lateral, different
        // depth -> same value (does not fade at the depth boundary).
        const float deep[3] = { 0.1f, 0.0f, 0.25f };
        CHECK(std::fabs(splaterase::lateralFalloff(b, mid) - splaterase::lateralFalloff(b, deep)) <
                  1e-6f,
              "falloff: depth-independent (lateral distance only)");
    }

    // --- (c) modifyInRadius: only the selected splats lose opacity --------------
    std::printf("--- erase pass: opacity of selected only ---\n");
    {
        SplatVolume vol;
        std::vector<SplatSeed> seeds{
            mk(0.0f, 0.0f, 0.1f, 0.005f, 1.0f),   // inside, falloff 1
            mk(0.1f, 0.0f, 0.1f, 0.005f, 1.0f),   // inside, falloff 0.5
            mk(0.21f, 0.0f, 0.1f, 0.005f, 1.0f),  // out: beyond lateral radius
            mk(0.0f, 0.0f, 0.4f, 0.005f, 1.0f),   // out: deeper than depth
            mk(0.0f, 0.0f, -0.1f, 0.005f, 1.0f),  // out: in front beyond frontTol
        };
        CHECK(vol.emitSeeds(seeds.data(), int(seeds.size())) == 5, "erase: 5 emitted");

        const float strength = 0.5f;
        const int n = eraseOnce(vol, b, 1.0f, strength);
        CHECK(n == 2, "erase: only the 2 selected splats were mutated");

        CHECK(std::fabs(findAt(vol, 0.0f, 0.0f, 0.1f).opacity - (1.0f - strength)) < 1e-5f,
              "erase: center splat opacity = 1 - strength");
        CHECK(std::fabs(findAt(vol, 0.1f, 0.0f, 0.1f).opacity - (1.0f - strength * 0.5f)) < 1e-5f,
              "erase: half-radius splat opacity = 1 - strength*0.5");
        CHECK(std::fabs(findAt(vol, 0.21f, 0.0f, 0.1f).opacity - 1.0f) < 1e-5f,
              "erase: out-of-lateral splat untouched");
        CHECK(std::fabs(findAt(vol, 0.0f, 0.0f, 0.4f).opacity - 1.0f) < 1e-5f,
              "erase: too-deep splat untouched");
        CHECK(std::fabs(findAt(vol, 0.0f, 0.0f, -0.1f).opacity - 1.0f) < 1e-5f,
              "erase: front-out splat untouched");
        CHECK(!vol.dirtyCells().empty(), "erase: touched cells marked dirty");
    }

    // --- (c2) the per-stamp ceiling stops mutating past the cap -----------------
    std::printf("--- per-stamp cap ---\n");
    {
        SplatVolume vol;
        std::vector<SplatSeed> seeds;
        for (int i = 0; i < 8; ++i)
            seeds.push_back(mk(0.0f, 0.0f, 0.1f, 0.005f, 1.0f));
        vol.emitSeeds(seeds.data(), int(seeds.size()));
        int accepted = 0;
        vol.modifyInRadius(b.center, 1.0f, [&](Splat &sp) -> bool {
            if (accepted >= 3) // simulate kEraseMaxPerStamp = 3
                return false;
            if (!splaterase::inShell(b, sp.pos))
                return false;
            sp.opacity = 0.0f;
            ++accepted;
            return true;
        });
        CHECK(accepted == 3, "cap: exactly the ceiling was mutated");
        int zeroCount = 0, oneCount = 0;
        for (const auto &kv : vol.buckets())
            for (const Splat &sp : kv.second)
                (sp.opacity == 0.0f ? zeroCount : oneCount) += 1;
        CHECK(zeroCount == 3, "cap: 3 splats mutated");
        CHECK(oneCount == 5, "cap: the rest were dropped silently");
    }

    // --- (d) removeCulled: removes only the culled, updates count and AABB ------
    std::printf("--- removeCulled ---\n");
    {
        SplatVolume vol;
        std::vector<SplatSeed> seeds{
            mk(0.0f, 0.0f, 0.0f, 0.01f, 1.0f),          // kept
            mk(0.1f, 0.0f, 0.0f, 0.01f, 0.5f),          // kept
            mk(5.0f, 0.0f, 0.0f, 0.01f, 0.0f),          // culled
            mk(0.0f, 0.0f, 0.0f, 0.01f, 1.0f / 255.0f), // culled (== eps)
        };
        CHECK(vol.emitSeeds(seeds.data(), int(seeds.size())) == 4, "removeCulled: 4 emitted");
        CHECK(vol.boundsMax()[0] > 4.0f, "removeCulled: AABB reaches the far splat before cull");

        const int removed = vol.removeCulled(splatcfg::kEraseCullEps);
        CHECK(removed == 2, "removeCulled: only the 2 culled splats were removed");
        CHECK(vol.totalSplats() == 2, "removeCulled: total count updated");
        CHECK(vol.boundsValid(), "removeCulled: bounds still valid");
        CHECK(vol.boundsMax()[0] < 0.2f, "removeCulled: AABB shrinks to the survivors");
        CHECK(vol.boundsMin()[0] >= -0.1f, "removeCulled: AABB min recomputed");

        // Removing everything invalidates the bounds (empty-scene path).
        CHECK(vol.removeCulled(1.0f) == 2, "removeCulled: culls the rest");
        CHECK(vol.totalSplats() == 0, "removeCulled: empty store");
        CHECK(!vol.boundsValid(), "removeCulled: empty store => invalid bounds");
    }

    // --- (e) determinism: identical inputs -> identical survivors ---------------
    std::printf("--- determinism ---\n");
    {
        auto build = []() {
            SplatVolume v;
            std::vector<SplatSeed> s{
                mk(0.0f, 0.0f, 0.1f, 0.005f, 1.0f),
                mk(0.05f, 0.0f, 0.15f, 0.005f, 1.0f),
                mk(0.1f, 0.0f, 0.2f, 0.005f, 1.0f),
                mk(0.3f, 0.0f, 0.1f, 0.005f, 1.0f),
                mk(0.0f, 0.0f, 0.5f, 0.005f, 1.0f),
            };
            v.emitSeeds(s.data(), int(s.size()));
            return v;
        };
        SplatVolume a = build();
        SplatVolume bcopy = build();
        eraseOnce(a, b, 1.0f, 1.0f); // strength 1: everything selected hits ~0
        eraseOnce(bcopy, b, 1.0f, 1.0f);
        const int ra = a.removeCulled(splatcfg::kEraseCullEps);
        const int rb = bcopy.removeCulled(splatcfg::kEraseCullEps);
        CHECK(ra == rb, "determinism: same removed count");
        const std::vector<Rec> sa = survivors(a);
        const std::vector<Rec> sb = survivors(bcopy);
        bool same = sa.size() == sb.size();
        for (size_t i = 0; same && i < sa.size(); ++i)
            same = sa[i].x == sb[i].x && sa[i].y == sb[i].y && sa[i].z == sb[i].z &&
                   sa[i].op == sb[i].op;
        CHECK(same, "determinism: identical survivor sets");
    }

    if (g_fail == 0) {
        std::printf("splat_erase_gate: PASS\n");
        return 0;
    }
    std::printf("splat_erase_gate: %d FAILURE(S)\n", g_fail);
    return 1;
}
