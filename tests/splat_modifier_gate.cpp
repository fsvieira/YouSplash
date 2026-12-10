// Modifier gate (plan "Modifier tools: two-phase stroke"). Standalone: no
// Qt, no Vulkan. Validates the Qt-free two-phase modifier core
// (src/splat_modifier.hpp):
//   * weightFromEdt/weightAt: 0 at the boundary/outside, 1 at >= featherPx
//     inside, smoothstep in between;
//   * FrontRaster at a depth step: the per-pixel front is correct on both
//     sides of the step (larger depth = closer, Glue convention), and a
//     behind splat sharing a front splat's pixel measures behind > 0;
//   * carve scenario: with the front captured from the pre-stroke splats,
//     front-face splats within the erase band are affected while deeper /
//     back-face splats are not, and re-capturing the front after the first
//     carve lets a second stroke reach the next layer;
//   * front-layer exclusion for Flatten/Smooth (behind <= frontTol +
//     maxScale): a front splat counts, a deep one does not;
//   * determinism (identical inputs -> identical front/weights).
//
// Pass criteria (exit 0).

#include "splat_modifier.hpp"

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

static bool approx(float a, float b, float eps = 1e-5f) { return std::fabs(a - b) < eps; }

static splatglue::ProjSplat proj(float x, float y, float depth, float r) {
    return splatglue::ProjSplat{x, y, depth, r};
}

int main() {
    // --- (a) weight from EDT ---------------------------------------------------
    std::printf("--- weight ---\n");
    {
        const float feather = 8.0f;
        CHECK(approx(splatmodifier::weightFromEdt(0.0f, feather), 0.0f),
              "weight: 0 at the boundary (edt = 0)");
        CHECK(approx(splatmodifier::weightFromEdt(2.0f, feather), 0.0f),
              "weight: 0 outside (edt > 0)");
        CHECK(approx(splatmodifier::weightFromEdt(-feather, feather), 1.0f),
              "weight: 1 at featherPx inside");
        CHECK(approx(splatmodifier::weightFromEdt(-4.0f * feather, feather), 1.0f),
              "weight: 1 deep inside");
        CHECK(approx(splatmodifier::weightFromEdt(-0.5f * feather, feather), 0.5f),
              "weight: smoothstep 0.5 at half feather");
        // Monotonic non-decreasing as edt decreases.
        float prev = -1.0f;
        bool mono = true;
        for (float e = 4.0f; e >= -16.0f; e -= 1.0f) {
            const float w = splatmodifier::weightFromEdt(e, feather);
            mono = mono && (w + 1e-6f >= prev);
            prev = w;
        }
        CHECK(mono, "weight: monotone from outside to inside");

        // weightAt: nearest pixel, bounds, and the full-frame array.
        const int w = 16, h = 16;
        std::vector<float> edt(size_t(w) * size_t(h), 4.0f); // outside everywhere
        for (int y = 4; y < 12; ++y)
            for (int x = 4; x < 12; ++x)
                edt[size_t(y) * size_t(w) + size_t(x)] = -8.0f; // deep inside the block
        CHECK(approx(splatmodifier::weightAt(edt.data(), w, h, 8.0f, 8.0f, feather), 1.0f),
              "weightAt: 1 deep inside the block");
        CHECK(approx(splatmodifier::weightAt(edt.data(), w, h, 1.0f, 1.0f, feather), 0.0f),
              "weightAt: 0 outside the block");
        CHECK(approx(splatmodifier::weightAt(edt.data(), w, h, -5.0f, 8.0f, feather), 0.0f),
              "weightAt: 0 out of frame");
        CHECK(approx(splatmodifier::weightAt(nullptr, w, h, 8.0f, 8.0f, feather), 0.0f),
              "weightAt: 0 for a null EDT");
    }

    // --- (b) front at a depth step ---------------------------------------------
    std::printf("--- front raster: depth step ---\n");
    {
        // Left block near (depth 10), right block far (depth 0). Pixels are
        // far apart relative to the 4px coverage floor, so each side must
        // keep its own front.
        splatglue::BBox bb{0, 0, 63, 15};
        std::vector<splatglue::ProjSplat> p;
        p.push_back(proj(10.0f, 8.0f, 10.0f, 1.0f)); // near side
        p.push_back(proj(11.0f, 8.0f, 9.9f, 1.0f));  // near side, slightly behind
        p.push_back(proj(50.0f, 8.0f, 0.0f, 1.0f));  // far side
        p.push_back(proj(11.0f, 8.0f, -5.0f, 1.0f)); // back face under the near block
        splatmodifier::FrontRaster front;
        front.build(p, bb, 4.0f);

        float f = 0.0f;
        CHECK(front.query(10.0f, 8.0f, f) && approx(f, 10.0f),
              "front: near side keeps its own front depth");
        CHECK(front.query(50.0f, 8.0f, f) && approx(f, 0.0f),
              "front: far side keeps its own front depth (step preserved)");
        float behind = 0.0f;
        CHECK(front.behind(10.0f, 8.0f, 10.0f, behind) && approx(behind, 0.0f),
              "behind: the front splat itself is at behind = 0");
        CHECK(front.behind(11.0f, 8.0f, 9.9f, behind) && approx(behind, 0.1f, 1e-4f),
              "behind: a near-side layer behind the front measures behind > 0");
        CHECK(front.behind(11.0f, 8.0f, -5.0f, behind) && behind > 10.0f,
              "behind: the back face under the near block is far behind");
        CHECK(front.behind(50.0f, 8.0f, 0.0f, behind) && approx(behind, 0.0f),
              "behind: the far side's own front is at behind = 0");

        // Coverage floor: a splat with a tiny projected radius still covers
        // its own pixel (tol floored at 4px), offset by up to ~2px.
        splatmodifier::FrontRaster tiny;
        tiny.build({proj(20.0f, 20.0f, 3.0f, 0.1f)}, splatglue::BBox{0, 0, 40, 40}, 4.0f);
        CHECK(tiny.query(20.0f, 20.0f, f) && approx(f, 3.0f),
              "front: tiny splat covers its own pixel (4px floor)");
        CHECK(tiny.query(22.0f, 20.0f, f) && approx(f, 3.0f),
              "front: coverage disk extends to the floor radius");
        CHECK(!tiny.query(39.0f, 39.0f, f), "front: uncovered pixel reports no front");
    }

    // --- (c) band tests ---------------------------------------------------------
    std::printf("--- bands ---\n");
    {
        const float frontTol = splatmodifier::frontTolWorld();
        CHECK(approx(frontTol, splatcfg::kEraseFrontTolScale * splatcfg::kCellSize),
              "frontTol: kEraseFrontTolScale * kCellSize");
        CHECK(splatmodifier::inEraseBand(0.0f, frontTol, 1.0f), "erase band: front inside");
        CHECK(splatmodifier::inEraseBand(-frontTol, frontTol, 1.0f),
              "erase band: -frontTol edge inside");
        CHECK(!splatmodifier::inEraseBand(-frontTol - 1e-4f, frontTol, 1.0f),
              "erase band: beyond -frontTol outside");
        CHECK(splatmodifier::inEraseBand(1.0f, frontTol, 1.0f),
              "erase band: maxBehind edge inside");
        CHECK(!splatmodifier::inEraseBand(1.0f + 1e-4f, frontTol, 1.0f),
              "erase band: deeper than maxBehind outside");

        CHECK(splatmodifier::inFrontLayer(0.0f, frontTol, 0.03f), "front layer: front inside");
        CHECK(splatmodifier::inFrontLayer(frontTol + 0.03f, frontTol, 0.03f),
              "front layer: frontTol + maxScale edge inside");
        CHECK(!splatmodifier::inFrontLayer(frontTol + 0.03f + 1e-4f, frontTol, 0.03f),
              "front layer: deeper than frontTol + maxScale outside");

        CHECK(approx(splatmodifier::eraseMaxBehind(0.5f, 20.0f, 0.01f), 0.1f),
              "eraseMaxBehind: depth * brushRadiusPx * worldPerPx");
        const float scales[3] = {0.01f, 0.05f, 0.02f};
        CHECK(approx(splatmodifier::maxScaleOf(scales), 0.05f),
              "maxScaleOf: largest scale axis");
    }

    // --- (d) carve scenario (cube-like stack) -----------------------------------
    std::printf("--- carve scenario ---\n");
    {
        // One pixel column through a cube stack, view depths (larger = front):
        //   A front face   depth 10.0
        //   B front inner  depth  9.8
        //   C mid body     depth  9.0
        //   D back face    depth  0.0
        // All project to pixel (10, 10). eraseDepth * R = 0.5 carves
        // behind ∈ [-frontTol, 0.5]: A and B go, C and D survive. After the
        // first carve the front is re-captured from the survivors (C), so a
        // second identical stroke carves C — one stroke never deepens its
        // own band, but repeated strokes do.
        const float frontTol = splatmodifier::frontTolWorld();
        const float maxBehind = 0.5f;
        splatglue::BBox bb{0, 0, 20, 20};
        auto bandOf = [&](float depthDot, const splatmodifier::FrontRaster &fr) {
            float behind = 0.0f;
            return fr.behind(10.0f, 10.0f, depthDot, behind) &&
                   splatmodifier::inEraseBand(behind, frontTol, maxBehind);
        };
        splatmodifier::FrontRaster fr1;
        fr1.build({proj(10, 10, 10.0f, 1), proj(10, 10, 9.8f, 1), proj(10, 10, 9.0f, 1),
                   proj(10, 10, 0.0f, 1)},
                  bb, 4.0f);
        CHECK(bandOf(10.0f, fr1), "carve: front face in band");
        CHECK(bandOf(9.8f, fr1), "carve: inner layer in band (behind 0.2 <= 0.5)");
        CHECK(!bandOf(9.0f, fr1), "carve: mid body out of band (behind 1.0 > 0.5)");
        CHECK(!bandOf(0.0f, fr1), "carve: back face out of band");

        // Second stroke: front re-captured from the survivors {9.0, 0.0}.
        splatmodifier::FrontRaster fr2;
        fr2.build({proj(10, 10, 9.0f, 1), proj(10, 10, 0.0f, 1)}, bb, 4.0f);
        CHECK(bandOf(9.0f, fr2), "carve 2: new front (9.0) now in band");
        CHECK(!bandOf(0.0f, fr2), "carve 2: back face still out of band");

        // Flatten/Smooth front-layer exclusion on the same stack:
        // behind <= frontTol + maxScale (maxScale = 0.05 here).
        float behind = 0.0f;
        const float maxScale = 0.05f;
        CHECK(fr1.behind(10.0f, 10.0f, 10.0f, behind) &&
                  splatmodifier::inFrontLayer(behind, frontTol, maxScale),
              "front layer: front splat moves");
        CHECK(fr1.behind(10.0f, 10.0f, 9.8f, behind) &&
                  !splatmodifier::inFrontLayer(behind, frontTol, maxScale),
              "front layer: splat 0.2 behind is excluded");
        CHECK(fr1.behind(10.0f, 10.0f, 9.0f, behind) &&
                  !splatmodifier::inFrontLayer(behind, frontTol, maxScale),
              "front layer: mid body excluded");
    }

    // --- (e) determinism ---------------------------------------------------------
    std::printf("--- determinism ---\n");
    {
        splatglue::BBox bb{0, 0, 63, 15};
        std::vector<splatglue::ProjSplat> p;
        for (int i = 0; i < 40; ++i)
            p.push_back(proj(float(4 + (i * 7) % 56), float(2 + (i * 3) % 12),
                             float((i * 13) % 17) - 4.0f, 2.0f));
        splatmodifier::FrontRaster a, b;
        a.build(p, bb, 4.0f);
        b.build(p, bb, 4.0f);
        bool same = true;
        for (int y = 0; y < 16 && same; ++y) {
            for (int x = 0; x < 64 && same; ++x) {
                float fa = 0.0f, fb = 0.0f;
                const bool ha = a.query(float(x), float(y), fa);
                const bool hb = b.query(float(x), float(y), fb);
                same = (ha == hb) && (!ha || fa == fb);
            }
        }
        CHECK(same, "determinism: identical builds give identical front rasters");
        // Order independence: a shuffled input stamps the same maxima.
        std::vector<splatglue::ProjSplat> shuffled = p;
        std::reverse(shuffled.begin(), shuffled.end());
        splatmodifier::FrontRaster c;
        c.build(shuffled, bb, 4.0f);
        same = true;
        for (int y = 0; y < 16 && same; ++y) {
            for (int x = 0; x < 64 && same; ++x) {
                float fa = 0.0f, fc = 0.0f;
                const bool ha = a.query(float(x), float(y), fa);
                const bool hc = c.query(float(x), float(y), fc);
                same = (ha == hc) && (!ha || fa == fc);
            }
        }
        CHECK(same, "determinism: front raster is candidate-order independent");
    }

    if (g_fail == 0) {
        std::printf("splat_modifier_gate: PASS\n");
        return 0;
    }
    std::printf("splat_modifier_gate: %d FAILURE(S)\n", g_fail);
    return 1;
}
