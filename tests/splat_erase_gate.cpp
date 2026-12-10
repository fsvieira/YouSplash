// Eraser gate (plan "Modifier tools: two-phase stroke"). Standalone: no Qt,
// no Vulkan. Validates the two-phase eraser core (src/splat_modifier.hpp)
// plus the store compaction it drives:
//   * inEraseBand selects by distance behind the per-pixel front (front
//     layer in, deeper/back-face out, front tolerance honoured);
//   * the one-shot erase mutation (opacity -= strength * w, applied through
//     SplatVolume::modifyAll) cuts exactly the in-band splats' opacity once;
//   * SplatVolume::removeCulled compacts only the culled splats, updates the
//     count and RECOMPUTES the AABB (invalid when everything is removed);
//   * determinism (identical inputs -> identical outputs).
//
// Pass criteria (exit 0).

#include "splat_modifier.hpp"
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

// One projected view of a test splat: pixel + view depth (dot(pos, nView)
// with nView = +Z here, so depth == pos.z for the store splats below) +
// its painted-region weight.
struct View {
    float x, y, z;      // store position (model space)
    float sx, sy;       // projected pixel
    float w;            // EDT weight at the pixel (0 at the boundary)
};

// One-shot erase over the whole store, mirroring the two-phase commit:
// candidates are the splats projecting inside the region (their View entry
// exists); the front raster is built from ALL candidates (pre-stroke), and
// a splat loses `strength * w` opacity iff its behind-front distance is in
// the erase band. Applied through modifyAll (original bucket keys dirty).
static int eraseOnce(SplatVolume &vol, const std::vector<View> &views, float maxBehind,
                     float strength) {
    std::vector<splatglue::ProjSplat> proj;
    for (const View &v : views)
        proj.push_back(splatglue::ProjSplat{v.sx, v.sy, v.z, 1.0f});
    splatmodifier::FrontRaster front;
    front.build(proj, splatglue::BBox{0, 0, 127, 127}, 4.0f);
    const float frontTol = splatmodifier::frontTolWorld();

    auto viewOf = [&](const Splat &sp) -> const View * {
        for (const View &v : views) {
            if (std::fabs(sp.pos[0] - v.x) < 1e-6f && std::fabs(sp.pos[1] - v.y) < 1e-6f &&
                std::fabs(sp.pos[2] - v.z) < 1e-6f)
                return &v;
        }
        return nullptr;
    };

    return vol.modifyAll([&](int64_t, size_t, Splat &sp) -> bool {
        const View *v = viewOf(sp);
        if (!v || v->w <= 0.0f)
            return false;
        float behind = 0.0f;
        if (!front.behind(v->sx, v->sy, v->z, behind))
            return false;
        if (!splatmodifier::inEraseBand(behind, frontTol, maxBehind))
            return false;
        const float op = std::max(0.0f, sp.opacity - strength * v->w);
        if (op == sp.opacity)
            return false;
        sp.opacity = op;
        return true;
    });
}

int main() {
    // --- (a) inEraseBand: behind-front band + front tolerance ------------------
    std::printf("--- inEraseBand ---\n");
    {
        const float frontTol = splatmodifier::frontTolWorld();
        const float maxBehind = 0.3f;
        CHECK(splatmodifier::inEraseBand(0.0f, frontTol, maxBehind), "band: front inside");
        CHECK(splatmodifier::inEraseBand(0.1f, frontTol, maxBehind),
              "band: just behind the front inside");
        CHECK(splatmodifier::inEraseBand(maxBehind, frontTol, maxBehind),
              "band: maxBehind edge inside");
        CHECK(!splatmodifier::inEraseBand(maxBehind + 0.01f, frontTol, maxBehind),
              "band: deeper than maxBehind outside");
        CHECK(splatmodifier::inEraseBand(-frontTol, frontTol, maxBehind),
              "band: -frontTol edge inside");
        CHECK(!splatmodifier::inEraseBand(-frontTol - 0.01f, frontTol, maxBehind),
              "band: in front beyond frontTol outside");
    }

    // --- (b) one-shot erase: only the in-band splats lose opacity --------------
    std::printf("--- erase pass: opacity of in-band only ---\n");
    {
        // View depths (nView = +Z): front stack at pixel (10,10):
        //   A z=10.0 (front), B z=9.8 (behind 0.2, in band), C z=0.0 (back
        //   face, same pixel, far behind: out). D is at pixel (100,100) with
        //   weight 0 (outside the painted region): untouched.
        SplatVolume vol;
        std::vector<SplatSeed> seeds{
            mk(0.0f, 0.0f, 10.0f, 0.005f, 1.0f),   // A front
            mk(0.1f, 0.0f, 9.8f, 0.005f, 1.0f),    // B inner layer
            mk(0.2f, 0.0f, 0.0f, 0.005f, 1.0f),    // C back face
            mk(0.3f, 0.0f, 10.0f, 0.005f, 1.0f),   // D outside region (w=0)
        };
        CHECK(vol.emitSeeds(seeds.data(), int(seeds.size())) == 4, "erase: 4 emitted");
        vol.clearDirty();

        const std::vector<View> views{
            {0.0f, 0.0f, 10.0f, 10.0f, 10.0f, 1.0f},   // A: w=1
            {0.1f, 0.0f, 9.8f, 10.0f, 10.0f, 0.5f},    // B: w=0.5 (feather)
            {0.2f, 0.0f, 0.0f, 10.0f, 10.0f, 1.0f},    // C: w=1 but deep behind
            {0.3f, 0.0f, 10.0f, 100.0f, 100.0f, 0.0f}, // D: outside region
        };
        const float strength = 0.5f;
        const int n = eraseOnce(vol, views, /*maxBehind=*/0.3f, strength);
        CHECK(n == 2, "erase: only the 2 in-band splats were mutated");

        CHECK(std::fabs(findAt(vol, 0.0f, 0.0f, 10.0f).opacity - (1.0f - strength)) < 1e-5f,
              "erase: front splat opacity = 1 - strength * w");
        CHECK(std::fabs(findAt(vol, 0.1f, 0.0f, 9.8f).opacity - (1.0f - strength * 0.5f)) < 1e-5f,
              "erase: feather-weight splat opacity = 1 - strength * 0.5");
        CHECK(std::fabs(findAt(vol, 0.2f, 0.0f, 0.0f).opacity - 1.0f) < 1e-5f,
              "erase: back-face splat untouched (behind >> band)");
        CHECK(std::fabs(findAt(vol, 0.3f, 0.0f, 10.0f).opacity - 1.0f) < 1e-5f,
              "erase: out-of-region splat untouched (w = 0)");
        CHECK(!vol.dirtyCells().empty(), "erase: touched cells marked dirty");
    }

    // --- (c) removeCulled: removes only the culled, updates count and AABB ------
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

    // --- (d) determinism: identical inputs -> identical survivors ---------------
    std::printf("--- determinism ---\n");
    {
        auto build = []() {
            SplatVolume v;
            std::vector<SplatSeed> s{
                mk(0.0f, 0.0f, 10.0f, 0.005f, 1.0f),
                mk(0.05f, 0.0f, 9.9f, 0.005f, 1.0f),
                mk(0.1f, 0.0f, 9.0f, 0.005f, 1.0f),
                mk(0.3f, 0.0f, 10.0f, 0.005f, 1.0f),
                mk(0.0f, 0.0f, 0.0f, 0.005f, 1.0f),
            };
            v.emitSeeds(s.data(), int(s.size()));
            return v;
        };
        const std::vector<View> views{
            {0.0f, 0.0f, 10.0f, 10.0f, 10.0f, 1.0f},
            {0.05f, 0.0f, 9.9f, 11.0f, 10.0f, 1.0f},
            {0.1f, 0.0f, 9.0f, 12.0f, 10.0f, 1.0f},
            {0.3f, 0.0f, 10.0f, 100.0f, 100.0f, 0.0f},
            {0.0f, 0.0f, 0.0f, 10.0f, 10.0f, 1.0f},
        };
        SplatVolume a = build();
        SplatVolume b = build();
        eraseOnce(a, views, /*maxBehind=*/0.3f, 1.0f);
        eraseOnce(b, views, /*maxBehind=*/0.3f, 1.0f);
        const int ra = a.removeCulled(splatcfg::kEraseCullEps);
        const int rb = b.removeCulled(splatcfg::kEraseCullEps);
        CHECK(ra == rb, "determinism: same removed count");
        const std::vector<Rec> sa = survivors(a);
        const std::vector<Rec> sb = survivors(b);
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
