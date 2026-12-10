// SplatLayers gate (plan "Splat layers"). Standalone: no Qt, no Vulkan.
// Validates the Qt-free layer model (src/splat_layers.hpp/.cpp):
//   * a single default layer reproduces the old composite exactly (regression);
//   * emissions append to the composite TAIL;
//   * the active layer is forced to the end of the composite (active-last);
//   * hiding a layer drops its splats and re-bases the others;
//   * dirty cells map to the correct composite indices (active segment only);
//   * erase compaction rebuilds the composite;
//   * the global cap arithmetic is consistent across layers;
//   * determinism (identical op sequence -> identical composite).
//
// Pass criteria (exit 0).

#include "splat_layers.hpp"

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
    s.rgb[0] = 1.0f; s.rgb[1] = 0.5f; s.rgb[2] = 0.25f;
    s.opacity = op;
    s.flat = splatcfg::kFlat;
    s.relief = 0.61f; // distinctive non-zero: seed->splat passthrough must preserve it
    return s;
}

static bool sameSplat(const Splat &a, const Splat &b) {
    for (int k = 0; k < 3; ++k) {
        if (a.pos[k] != b.pos[k] || a.scale[k] != b.scale[k] || a.rgb[k] != b.rgb[k] ||
            a.normal[k] != b.normal[k])
            return false;
    }
    for (int k = 0; k < 4; ++k)
        if (a.quat[k] != b.quat[k])
            return false;
    return a.opacity == b.opacity && a.falloff == b.falloff && a.ao == b.ao && a.relief == b.relief;
}

// Flatten a volume's buckets into a vector (same order relayout uses).
static std::vector<Splat> flatten(const SplatVolume &v) {
    std::vector<Splat> out;
    for (const auto &kv : v.buckets())
        for (const Splat &sp : kv.second)
            out.push_back(sp);
    return out;
}

// Order-independent multiset comparison (emission order groups by seed, while a
// relayout groups by hash bucket; the GPU re-sorts every frame, so only the
// multiset is semantically meaningful).
static std::vector<Splat> sortedCopy(std::vector<Splat> v) {
    std::sort(v.begin(), v.end(), [](const Splat &a, const Splat &b) {
        if (a.pos[0] != b.pos[0]) return a.pos[0] < b.pos[0];
        if (a.pos[1] != b.pos[1]) return a.pos[1] < b.pos[1];
        if (a.pos[2] != b.pos[2]) return a.pos[2] < b.pos[2];
        return a.opacity < b.opacity;
    });
    return v;
}

static bool multisetEqual(std::vector<Splat> a, std::vector<Splat> b) {
    if (a.size() != b.size())
        return false;
    a = sortedCopy(std::move(a));
    b = sortedCopy(std::move(b));
    for (size_t i = 0; i < a.size(); ++i)
        if (!sameSplat(a[i], b[i]))
            return false;
    return true;
}

int main() {
    // --- (a) single default layer == raw volume (regression) -------------------
    std::printf("--- single-layer regression ---\n");
    {
        SplatLayers layers;
        CHECK(layers.count() == 1, "default: exactly one layer");
        CHECK(layers.activeIndex() == 0, "default: layer 0 is active");
        CHECK(layers.layer(0).visible, "default: layer is visible");
        CHECK(layers.layer(0).hit, "default: hit defaults ON");
        CHECK(layers.hitEffective(0), "default: hit effective (hit && visible)");
        CHECK(layers.hitLayerIndices() == std::vector<size_t>{0}, "default: hit indices {0}");

        std::vector<SplatSeed> seeds{
            mk(0.0f, 0.0f, 0.0f, 0.01f, 1.0f),
            mk(0.05f, 0.0f, 0.0f, 0.01f, 0.8f),
            mk(0.0f, 0.05f, 0.0f, 0.01f, 0.6f),
            mk(0.05f, 0.05f, 0.05f, 0.01f, 0.4f),
        };
        const int emitted = layers.emitSeedsActive(seeds.data(), int(seeds.size()));
        CHECK(emitted == 4, "single: all 4 seeds emitted");

        const std::vector<Splat> expect = flatten(layers.layer(0).volume);
        const std::vector<Splat> comp(layers.composite().begin(), layers.composite().end());
        CHECK(comp.size() == expect.size(), "single: composite size == volume count");
        CHECK(multisetEqual(comp, expect),
              "single: composite == volume (old mirror) as a multiset");
        CHECK(layers.compositeUploaded() == 0, "single: emission leaves uploaded=0 (tail)");
    }

    // --- (b) active-last invariant + tail append -------------------------------
    std::printf("--- active-last + tail append ---\n");
    {
        SplatLayers layers;
        layers.addLayer(); // layers [0,1], active = 1
        CHECK(layers.count() == 2, "add: two layers");
        CHECK(layers.activeIndex() == 1, "add: new layer is active");

        std::vector<SplatSeed> a{ mk(0.00f, 0.0f, 0.0f, 0.01f, 1.0f),
                                  mk(0.03f, 0.0f, 0.0f, 0.01f, 1.0f),
                                  mk(0.06f, 0.0f, 0.0f, 0.01f, 1.0f) };
        CHECK(layers.emitSeedsActive(a.data(), int(a.size())) == 3, "layer1: 3 emitted");
        CHECK(layers.setActive(0), "setActive(0) changed");
        std::vector<SplatSeed> b{ mk(0.0f, 0.10f, 0.0f, 0.01f, 1.0f),
                                  mk(0.0f, 0.13f, 0.0f, 0.01f, 1.0f) };
        CHECK(layers.emitSeedsActive(b.data(), int(b.size())) == 2, "layer0: 2 emitted");

        // Active = 0 -> composite = layer1 (3) then layer0 (2).
        CHECK(layers.layer(1).base == 0, "base: layer1 at 0");
        CHECK(layers.layer(0).base == 3, "base: active layer0 at 3 (active last)");
        const std::vector<Splat> &comp = layers.composite();
        CHECK(comp.size() == 5, "composite: 5 splats");

        // Tail append: a new emission on the active goes to the END.
        SplatSeed extra = mk(0.0f, 0.16f, 0.0f, 0.01f, 1.0f);
        CHECK(layers.emitSeedsActive(&extra, 1) == 1, "append: 1 emitted");
        CHECK(layers.composite().size() == 6, "append: composite grew");
        CHECK(layers.composite().back().pos[1] == 0.16f, "append: new splat at the tail");
        CHECK(layers.layer(0).base == 3, "append: active base unchanged");
        // The active segment is the tail of the composite (active-last invariant).
        const std::vector<Splat> expectActive = flatten(layers.layer(0).volume);
        const std::vector<Splat> tail(layers.composite().begin() + 3, layers.composite().end());
        CHECK(multisetEqual(tail, expectActive), "append: active segment == composite tail");
        const std::vector<Splat> head(layers.composite().begin(), layers.composite().begin() + 3);
        CHECK(multisetEqual(head, flatten(layers.layer(1).volume)), "append: head == layer1");
    }

    // --- (c) hide/show re-bases and rebuilds the composite ---------------------
    std::printf("--- visibility ---\n");
    {
        SplatLayers layers;
        layers.addLayer();
        std::vector<SplatSeed> a{ mk(0.0f, 0.0f, 0.0f, 0.01f, 1.0f),
                                  mk(0.03f, 0.0f, 0.0f, 0.01f, 1.0f),
                                  mk(0.06f, 0.0f, 0.0f, 0.01f, 1.0f) };
        layers.emitSeedsActive(a.data(), int(a.size())); // layer1
        layers.setActive(0);
        std::vector<SplatSeed> b{ mk(0.0f, 0.10f, 0.0f, 0.01f, 1.0f),
                                  mk(0.0f, 0.13f, 0.0f, 0.01f, 1.0f) };
        layers.emitSeedsActive(b.data(), int(b.size())); // layer0
        CHECK(layers.composite().size() == 5, "visibility: 5 visible before hide");

        CHECK(layers.setVisible(1, false), "visibility: hide layer1");
        CHECK(layers.visibleSplats() == 2, "visibility: only layer0 visible");
        CHECK(layers.layer(0).base == 0, "visibility: layer0 re-based to 0");
        CHECK(layers.layer(1).base == 0, "visibility: hidden layer base=0");
        const std::vector<Splat> only0 = flatten(layers.layer(0).volume);
        bool only0ok = layers.composite().size() == only0.size();
        for (size_t i = 0; only0ok && i < only0.size(); ++i)
            only0ok = sameSplat(layers.composite()[i], only0[i]);
        CHECK(only0ok, "visibility: composite == layer0 only");

        CHECK(layers.setVisible(1, true), "visibility: show layer1");
        CHECK(layers.visibleSplats() == 5, "visibility: 5 visible again");
        CHECK(layers.layer(1).base == 0, "visibility: layer1 back at 0");
        CHECK(layers.layer(0).base == 3, "visibility: active layer0 back at 3");
        CHECK(layers.compositeUploaded() == 0, "visibility: relayout forces full re-upload");
    }

    // --- (d) dirty mapping hits the active segment only ------------------------
    std::printf("--- dirty mapping ---\n");
    {
        SplatLayers layers;
        layers.addLayer();
        std::vector<SplatSeed> a{ mk(0.0f, 0.0f, 0.0f, 0.01f, 1.0f),
                                  mk(0.03f, 0.0f, 0.0f, 0.01f, 1.0f) };
        layers.emitSeedsActive(a.data(), int(a.size())); // layer1 (will be index 0..1)
        layers.setActive(0);
        std::vector<SplatSeed> b{ mk(0.0f, 0.10f, 0.0f, 0.01f, 1.0f),
                                  mk(0.0f, 0.13f, 0.0f, 0.01f, 1.0f) };
        layers.emitSeedsActive(b.data(), int(b.size())); // layer0 (index 2..3)

        const float center[3] = { 0.0f, 0.10f, 0.0f };
        layers.modifyActiveInRadius(center, 0.05f, [](Splat &sp) -> bool {
            sp.pos[1] += 0.01f; // only the splat near the center is inside R
            return true;
        });
        layers.syncActiveDirtyToComposite();
        CHECK(!layers.compositeDirty().empty(), "dirty: some composite indices flagged");
        bool inActiveSegment = true;
        for (size_t idx : layers.compositeDirty())
            inActiveSegment = inActiveSegment && idx >= layers.layer(0).base;
        CHECK(inActiveSegment, "dirty: every flagged index is in the active segment");
        // The moved splat is at composite index 2 (layer0 base), pos.y == 0.11.
        CHECK(std::fabs(layers.composite()[2].pos[1] - 0.11f) < 1e-6f,
              "dirty: composite position updated");
        // The non-active layer splats are untouched.
        CHECK(layers.composite()[0].pos[1] == 0.0f && layers.composite()[1].pos[1] == 0.0f,
              "dirty: non-active layer untouched");
        // Sync cleared the active dirty set.
        CHECK(layers.activeVolume().dirtyCells().empty(), "dirty: active dirty cleared");
    }

    // --- (e) erase compaction rebuilds the composite ---------------------------
    std::printf("--- erase compaction ---\n");
    {
        SplatLayers layers;
        layers.addLayer();
        std::vector<SplatSeed> a{ mk(0.0f, 0.0f, 0.0f, 0.01f, 1.0f),
                                  mk(0.03f, 0.0f, 0.0f, 0.01f, 1.0f) };
        layers.emitSeedsActive(a.data(), int(a.size())); // layer1
        layers.setActive(0);
        std::vector<SplatSeed> b{ mk(0.0f, 0.10f, 0.0f, 0.01f, 1.0f),
                                  mk(0.0f, 0.13f, 0.0f, 0.01f, 1.0f),
                                  mk(0.0f, 0.16f, 0.0f, 0.01f, 1.0f) };
        layers.emitSeedsActive(b.data(), int(b.size())); // layer0
        CHECK(layers.composite().size() == 5, "erase: 5 visible before cull");

        // Cull the first active splat (opacity -> 0).
        const float center[3] = { 0.0f, 0.10f, 0.0f };
        layers.modifyActiveInRadius(center, 0.001f, [](Splat &sp) -> bool {
            sp.opacity = 0.0f;
            return true;
        });
        const int removed = layers.removeCulledActive(splatcfg::kEraseCullEps);
        CHECK(removed == 1, "erase: exactly one culled");
        CHECK(layers.composite().size() == 4, "erase: composite rebuilt (4)");
        CHECK(layers.layer(0).volume.totalSplats() == 2, "erase: active volume compacted");
        const std::vector<Splat> expectActive = flatten(layers.layer(0).volume);
        bool rebuilt = true;
        for (size_t i = 0; i < expectActive.size(); ++i)
            rebuilt = rebuilt && sameSplat(layers.composite()[2 + i], expectActive[i]);
        CHECK(rebuilt, "erase: active segment rebuilt from the survivors");
        CHECK(layers.compositeUploaded() == 0, "erase: forces full re-upload");
    }

    // --- (f) global cap arithmetic --------------------------------------------
    std::printf("--- global cap ---\n");
    {
        SplatLayers layers;
        layers.addLayer();
        std::vector<SplatSeed> a{ mk(0.0f, 0.0f, 0.0f, 0.01f, 1.0f),
                                  mk(0.03f, 0.0f, 0.0f, 0.01f, 1.0f) };
        layers.emitSeedsActive(a.data(), int(a.size()));
        layers.setActive(0);
        std::vector<SplatSeed> b{ mk(0.0f, 0.10f, 0.0f, 0.01f, 1.0f) };
        layers.emitSeedsActive(b.data(), int(b.size()));
        CHECK(layers.residentSplats() == 3, "cap: resident sums across layers");
        CHECK(layers.remainingCapacity() == size_t(splatcfg::kMaxSplats) - 3,
              "cap: remaining = cap - resident (global)");
        CHECK(layers.visibleSplats() <= layers.residentSplats(),
              "cap: visible <= resident <= cap");
        CHECK(layers.remainingCapacity() == size_t(splatcfg::kMaxSplats) - layers.residentSplats(),
              "cap: arithmetic consistent");
    }

    // --- (g) layer removal keeps >= 1 and picks a neighbour --------------------
    std::printf("--- removal ---\n");
    {
        SplatLayers layers;
        CHECK(!layers.removeLayer(0), "remove: refuses to drop the last layer");
        CHECK(layers.count() == 1, "remove: still one layer");
        layers.addLayer();
        layers.addLayer(); // 3 layers, active 2
        CHECK(layers.removeLayer(2), "remove: active removed");
        CHECK(layers.count() == 2, "remove: two layers left");
        CHECK(layers.activeIndex() == 1, "remove: active picks the neighbour");
        CHECK(layers.renameLayer(0, "Base"), "rename: changed");
        CHECK(layers.layer(0).name == "Base", "rename: new name stored");
    }

    // --- (h) sceneRadiusVisible = union AABB of visible layers -----------------
    std::printf("--- scene radius ---\n");
    {
        SplatLayers layers;
        layers.addLayer();
        SplatSeed s1 = mk(0.0f, 0.0f, 0.0f, 0.01f, 1.0f);
        layers.emitSeedsActive(&s1, 1);
        layers.setActive(0);
        SplatSeed s2 = mk(0.2f, 0.0f, 0.0f, 0.01f, 1.0f);
        layers.emitSeedsActive(&s2, 1);
        const float rBoth = layers.sceneRadiusVisible();
        CHECK(rBoth > 0.0f, "radius: positive with visible splats");
        layers.setVisible(1, false); // hide the far layer
        const float rOne = layers.sceneRadiusVisible();
        CHECK(rOne > 0.0f && rOne < rBoth, "radius: shrinks when the far layer is hidden");
    }

    // --- (i) determinism: identical ops -> identical composite -----------------
    std::printf("--- determinism ---\n");
    {
        auto build = []() {
            SplatLayers layers;
            layers.addLayer();
            std::vector<SplatSeed> a{ mk(0.0f, 0.0f, 0.0f, 0.01f, 1.0f),
                                      mk(0.04f, 0.0f, 0.0f, 0.01f, 0.9f),
                                      mk(0.0f, 0.04f, 0.0f, 0.01f, 0.7f) };
            layers.emitSeedsActive(a.data(), int(a.size()));
            layers.setActive(0);
            std::vector<SplatSeed> b{ mk(0.0f, 0.10f, 0.0f, 0.01f, 1.0f),
                                      mk(0.0f, 0.14f, 0.0f, 0.01f, 0.5f) };
            layers.emitSeedsActive(b.data(), int(b.size()));
            layers.setVisible(1, false);
            layers.setVisible(1, true);
            layers.setHit(1, false);
            layers.setHit(1, true);
            layers.setActive(1);
            layers.setActive(0);
            return layers;
        };
        SplatLayers x = build();
        SplatLayers y = build();
        const std::vector<Splat> &cx = x.composite();
        const std::vector<Splat> &cy = y.composite();
        bool same = cx.size() == cy.size();
        for (size_t i = 0; same && i < cx.size(); ++i)
            same = sameSplat(cx[i], cy[i]);
        CHECK(same, "determinism: identical composites");
        CHECK(x.activeIndex() == y.activeIndex(), "determinism: identical active index");
        CHECK(x.count() == y.count(), "determinism: identical layer count");
    }

    // --- (j) resetToSingleLayer ------------------------------------------------
    std::printf("--- reset ---\n");
    {
        SplatLayers layers;
        layers.addLayer();
        layers.addLayer();
        SplatSeed s = mk(0.0f, 0.0f, 0.0f, 0.01f, 1.0f);
        layers.emitSeedsActive(&s, 1);
        layers.resetToSingleLayer();
        CHECK(layers.count() == 1, "reset: one layer");
        CHECK(layers.activeIndex() == 0, "reset: active 0");
        CHECK(layers.residentSplats() == 0, "reset: empty");
        CHECK(layers.composite().empty(), "reset: empty composite");
        CHECK(layers.layer(0).hit && layers.hitEffective(0), "reset: hit defaults ON again");
    }

    // --- (k) glue hit surface flag --------------------------------------------
    std::printf("--- hit surface ---\n");
    {
        SplatLayers layers;
        layers.addLayer(); // 2 layers, active 1
        CHECK(layers.layer(1).hit, "hit: addLayer defaults hit ON");
        CHECK(!layers.setHit(1, true), "hit: unchanged setHit returns false");
        CHECK(!layers.setHit(99, false), "hit: out-of-range setHit returns false");
        CHECK(!layers.hitEffective(99), "hit: out-of-range hitEffective is false");

        // setHit must not relayout: composite + uploaded watermark untouched.
        layers.setActive(0);
        std::vector<SplatSeed> s{ mk(0.0f, 0.0f, 0.0f, 0.01f, 1.0f) };
        layers.emitSeedsActive(s.data(), int(s.size()));
        layers.markCompositeUploaded();
        const std::vector<Splat> compBefore = layers.composite();
        const size_t uploadedBefore = layers.compositeUploaded();
        CHECK(layers.setHit(0, false), "hit: changed setHit returns true");
        CHECK(!layers.layer(0).hit, "hit: flag stored");
        CHECK(layers.composite().size() == compBefore.size() &&
                  sameSplat(layers.composite()[0], compBefore[0]),
              "hit: composite untouched by setHit (no relayout)");
        CHECK(layers.compositeUploaded() == uploadedBefore,
              "hit: compositeUploaded untouched by setHit");

        // Effective = flag && visible; switching active never changes flags.
        CHECK(!layers.hitEffective(0), "hit: OFF layer not effective while visible");
        CHECK(layers.hitEffective(1), "hit: ON visible layer effective");
        layers.setActive(1);
        layers.setActive(0);
        CHECK(!layers.layer(0).hit, "hit: OFF sticks across active switches");
        layers.addLayer(); // third layer, active 2, hit ON
        layers.setVisible(2, false);
        CHECK(layers.layer(2).hit && !layers.hitEffective(2),
              "hit: hidden ON layer keeps flag but is not effective");
        CHECK(layers.hitLayerIndices() == std::vector<size_t>{1},
              "hit: indices respect flag AND visibility");
        layers.setVisible(2, true);
        CHECK(layers.hitLayerIndices() == (std::vector<size_t>{1, 2}),
              "hit: re-shown layer resumes in hit indices");

        // Flags travel with their layers through move / remove.
        // Layers now: [0]=OFF, [1]=ON, [2]=ON(hidden flag test below).
        layers.setHit(1, false); // [OFF, OFF, ON]
        CHECK(layers.moveLayer(2, 0), "hit: move layer2 to front");
        CHECK(layers.layer(0).hit && !layers.layer(1).hit && !layers.layer(2).hit,
              "hit: flags follow layers on move");
        CHECK(layers.removeLayer(0), "hit: remove front layer");
        CHECK(!layers.layer(0).hit && !layers.layer(1).hit,
              "hit: flags follow layers on remove");
    }

    // --- (l) gatherHitInRadius union + per-layer base filtering ----------------
    std::printf("--- gatherHitInRadius ---\n");
    {
        SplatLayers layers;
        layers.addLayer(); // [0,1], active 1
        // Layer 1 pre-stroke splat, then capture its base.
        std::vector<SplatSeed> s1{ mk(0.01f, 0.0f, 0.0f, 0.01f, 1.0f) };
        layers.emitSeedsActive(s1.data(), int(s1.size()));
        auto base1 = layers.layer(1).volume.captureBaseSizes();
        // Layer 0 pre-stroke splat, then capture its base.
        layers.setActive(0);
        std::vector<SplatSeed> s0{ mk(0.0f, 0.0f, 0.0f, 0.01f, 1.0f) };
        layers.emitSeedsActive(s0.data(), int(s0.size()));
        auto base0 = layers.layer(0).volume.captureBaseSizes();
        // Post-capture extras (same bucket as layer0's pre splat for one of them).
        std::vector<SplatSeed> extra0{ mk(0.005f, 0.0f, 0.0f, 0.01f, 1.0f),
                                       mk(-0.01f, 0.0f, 0.0f, 0.01f, 1.0f) };
        layers.emitSeedsActive(extra0.data(), int(extra0.size()));
        layers.setActive(1);
        std::vector<SplatSeed> extra1{ mk(0.02f, 0.0f, 0.0f, 0.01f, 1.0f) };
        layers.emitSeedsActive(extra1.data(), int(extra1.size()));

        const float center[3] = {0.0f, 0.0f, 0.0f};
        const std::unordered_map<size_t, std::unordered_map<int64_t, size_t>> noBases;
        const auto all = layers.gatherHitInRadius(center, 0.05f, noBases);
        CHECK(all.size() == 5, "gatherHit: unfiltered union over both hit layers");

        std::unordered_map<size_t, std::unordered_map<int64_t, size_t>> bases;
        bases.emplace(0, base0);
        bases.emplace(1, base1);
        const auto filtered = layers.gatherHitInRadius(center, 0.05f, bases);
        CHECK(filtered.size() == 2, "gatherHit: per-layer bases keep only pre-stroke splats");
        bool hasPre0 = false, hasPre1 = false;
        for (const Splat &sp : filtered) {
            hasPre0 = hasPre0 || sp.pos[0] == 0.0f;
            hasPre1 = hasPre1 || sp.pos[0] == 0.01f;
        }
        CHECK(hasPre0 && hasPre1, "gatherHit: pre-stroke splats from BOTH layers present");

        // A layer missing from `bases` is gathered unfiltered.
        std::unordered_map<size_t, std::unordered_map<int64_t, size_t>> only0;
        only0.emplace(0, base0);
        CHECK(layers.gatherHitInRadius(center, 0.05f, only0).size() == 3,
              "gatherHit: layer absent from bases is unfiltered");

        layers.setHit(1, false);
        CHECK(layers.gatherHitInRadius(center, 0.05f, bases).size() == 1,
              "gatherHit: hit-OFF layer excluded (flag)");
        layers.setHit(1, true);
        layers.setVisible(1, false);
        CHECK(layers.gatherHitInRadius(center, 0.05f, bases).size() == 1,
              "gatherHit: hidden layer excluded (visibility)");
    }

    if (g_fail == 0) {
        std::printf("splat_layers_gate: PASS\n");
        return 0;
    }
    std::printf("splat_layers_gate: %d FAILURE(S)\n", g_fail);
    return 1;
}
