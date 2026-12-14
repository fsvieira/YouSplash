// Tool-intent gate (plan "brush-intent-depth-wysiwyg"). Standalone: no Qt,
// no Vulkan. Validates the Qt-free executor helpers behind the intent layer:
//   * Depth -> world half-thickness is Size-independent (same depthPx at
//     Size 8 and Size 50 gives the same world half-thickness from BOTH the
//     glue and the live derivation of "world per logical px") and proportional
//     to depthPx, floored at 2*kVoxelSize;
//   * legacy thickness migration is lossless (8x0.5 -> 8, 50x1.0 -> 100);
//   * the visual-radius factor mirrors the shader formula (splat.frag edge
//     band + splat.vert 3-sigma quad): Solid ~2.86, Points ~2.67;
//   * footprint compensation: disk centres stay within the eroded radius,
//     a thin disk shrinks the splat scale so the visual disk fits, and
//     sampling a thin stroke on the eroded (shifted) EDT is non-empty,
//     in-region and deterministic.
//
// Pass criteria (exit 0).

#include "brush_executor.hpp"
#include "mask.hpp"
#include "splat_config.hpp"
#include "splat_glue.hpp"
#include "tool_intent.hpp"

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

static bool near(float a, float b, float eps) { return std::fabs(a - b) <= eps; }

int main() {
    const float kVox = 0.01f;          // stand-in voxel size for the floor checks
    const float wppDev = 0.002f;       // world per DEVICE px at the stroke depth
    const float dpr = 2.0f, ratio = 1.5f; // devicePixelRatio, centerDepth/camDist

    // --- Depth independence: derive "world per logical px" the way each path
    // does today and confirm the same depthPx gives the same half-thickness
    // at Size 8 and Size 50 (no double-counted dpr/ratio, no Size factor).
    for (int sizePx : {8, 50}) {
        // Glue path: refHalfWidth = 0.5*widthPx*ratio*wppDev with
        // widthPx = 2*sizePx*dpr (device px) -> logical = refHalfWidth/sizePx.
        const float glueRef = 0.5f * (2.0f * float(sizePx) * dpr) * ratio * wppDev;
        // Live path: footprint radius already carries dpr*ratio, and
        // refHalfWidth = 0.5*(rw-1)*wppDev = sizePx*dpr*ratio*wppDev.
        const float liveRef = float(sizePx) * dpr * ratio * wppDev;
        const float glueLogical = glueRef / float(sizePx);
        const float liveLogical = liveRef / float(sizePx);
        CHECK(near(glueLogical, liveLogical, 1e-7f), "depth: glue/live world-per-logical-px agree");
        const float ht = splatcfg::halfThicknessWorld(8, glueLogical, 2.0f * kVox);
        CHECK(near(ht, 8.0f * dpr * ratio * wppDev, 1e-7f), "depth: half-thickness is size-independent");
    }
    // Proportionality (above the floor) and the voxel floor.
    const float lpp = 0.01f;
    CHECK(near(splatcfg::halfThicknessWorld(16, lpp, 0.0f),
               2.0f * splatcfg::halfThicknessWorld(8, lpp, 0.0f), 1e-7f),
          "depth: half-thickness proportional to depthPx");
    CHECK(near(splatcfg::halfThicknessWorld(1, lpp, 2.0f * kVox), 2.0f * kVox, 1e-7f),
          "depth: floored at 2*kVoxelSize");
    CHECK(near(splatcfg::halfThicknessWorld(-5, lpp, 0.0f), 0.0f, 1e-7f), "depth: clamped >= 0");
    CHECK(near(splatcfg::halfThicknessWorld(500, lpp, 0.0f), 100.0f * lpp, 1e-7f),
          "depth: clamped <= 100");

    // --- Legacy migration (lossless: radius <= 50, thickness <= 1).
    CHECK(splatcfg::legacyThicknessToDepth(0.5f, 8) == 8, "migrate: 8 x 0.5 -> 8");
    CHECK(splatcfg::legacyThicknessToDepth(1.0f, 50) == 100, "migrate: 50 x 1.0 -> 100");
    CHECK(splatcfg::legacyThicknessToDepth(0.0f, 50) == 0, "migrate: thickness 0 -> 0");
    CHECK(splatcfg::legacyThicknessToDepth(0.35f, 8) == 6, "migrate: Mist preset 0.35 at r8 -> 6");
    CHECK(splatcfg::legacyThicknessToDepth(0.15f, 8) == 2, "migrate: Watercolor preset 0.15 at r8 -> 2");
    CHECK(splatcfg::legacyThicknessToDepth(0.30f, 8) == 5, "migrate: Solid preset 0.30 at r8 -> 5");
    CHECK(splatcfg::legacyThicknessToDepth(1.5f, 50) == 100, "migrate: clamped to 100");
    CHECK(splatcfg::legacyThicknessToDepth(-0.5f, 8) == 0, "migrate: clamped to 0");

    // --- Visual radius factor vs the shader formula.
    // Solid preset: hardness 95 -> falloff 0.05 -> edge 0.0925 -> 3*(1-edge/2).
    CHECK(near(splatcfg::visualRadiusFactor(0.05f), 2.86125f, 1e-4f), "visual: Solid factor ~2.86");
    // Points preset: hardness 80 -> falloff 0.20 -> edge 0.22 -> factor 2.67.
    CHECK(near(splatcfg::visualRadiusFactor(0.20f), 2.67f, 1e-4f), "visual: Points factor ~2.67");
    CHECK(near(splatcfg::visualRadiusFactor(0.0f), 2.925f, 1e-4f), "visual: falloff 0 -> 2.925");
    CHECK(near(splatcfg::visualRadiusFactor(1.0f), 1.65f, 1e-4f), "visual: falloff 1 -> 1.65");
    CHECK(near(splatcfg::edgeBand(0.05f), 0.0925f, 1e-5f), "visual: edge band mirrors splat.frag");

    // --- Footprint compensation: roomy disk keeps the scale, centres erode.
    {
        const auto c = splatcfg::compensateFootprint(50.0f, 10.0f, 0.05f); // visual 28.6 < 50
        CHECK(near(c.visualRadiusPx, 28.6125f, 1e-3f), "comp: disk visual radius");
        CHECK(near(c.sampleRadiusPx, 50.0f - 28.6125f, 1e-3f), "comp: disk centres eroded by visual radius");
        CHECK(near(c.effectiveSplatRadiusPx, 10.0f, 1e-6f), "comp: disk scale unchanged");
    }
    // --- Footprint compensation: overshooting scale shrinks to fit.
    {
        const auto c = splatcfg::compensateFootprint(50.0f, 30.0f, 0.05f); // visual 85.8 > 50
        CHECK(near(c.sampleRadiusPx, 0.0f, 1e-6f), "comp: thin disk centres at the middle");
        CHECK(near(c.visualRadiusPx, 50.0f, 1e-3f), "comp: shrunk visual fits the footprint");
        CHECK(near(c.effectiveSplatRadiusPx, 30.0f * 50.0f / (2.86125f * 30.0f), 1e-3f),
              "comp: thin disk scale shrunk by radius/visual");
    }
    // Degenerate inputs stay zeroed (no NaN, no negative radii).
    {
        const auto c = splatcfg::compensateFootprint(0.0f, 10.0f, 0.5f);
        CHECK(c.sampleRadiusPx == 0.0f && c.effectiveSplatRadiusPx == 0.0f, "comp: zero radius");
        const auto d = splatcfg::compensateFootprint(10.0f, 0.0f, 0.5f);
        CHECK(d.sampleRadiusPx == 0.0f && d.effectiveSplatRadiusPx == 0.0f, "comp: zero splat radius");
    }

    // --- Thin-stroke sampling on the shifted EDT (glue path mechanics):
    // a straight stroke 8px tall has inradius 4; with a Solid splat the
    // compensation shrinks the scale and centres land on the medial band.
    {
        const int W = 64, H = 24;
        std::vector<uint8_t> rgba(size_t(W) * size_t(H) * 4, 0);
        for (int y = 8; y < 16; ++y)
            for (int x = 4; x < 60; ++x) {
                const size_t i = (size_t(y) * size_t(W) + size_t(x)) * 4;
                rgba[i + 3] = 255;
            }
        const std::vector<float> edt = mask::signedDistanceField(rgba.data(), W, H, 0);
        float inradius = 0.0f;
        for (float v : edt)
            if (v <= 0.0f)
                inradius = std::max(inradius, -v);
        CHECK(inradius > 0.0f, "thin: inradius positive");
        const float splatRpx = 6.0f; // Solid-ish: visual ~17px >> inradius
        const auto comp = splatcfg::compensateFootprint(inradius, splatRpx, 0.05f);
        CHECK(comp.sampleRadiusPx == 0.0f, "thin: scale shrinks (no room to erode)");
        CHECK(comp.effectiveSplatRadiusPx < splatRpx, "thin: effective scale smaller");
        const float shift = inradius - comp.sampleRadiusPx; // medial band
        std::vector<float> shifted(edt.size());
        for (size_t i = 0; i < edt.size(); ++i)
            shifted[i] = edt[i] + shift;
        splatglue::BBox bb;
        CHECK(splatglue::regionBBox(edt.data(), W, H, bb), "thin: bbox");
        std::vector<splatglue::Pt2> pts, pts2;
        splatglue::sampleRegion(shifted.data(), W, H, bb, 40, 7, 50 * 40, pts, 123);
        splatglue::sampleRegion(shifted.data(), W, H, bb, 40, 7, 50 * 40, pts2, 123);
        CHECK(!pts.empty(), "thin: medial-band sampling non-empty");
        CHECK(pts.size() == pts2.size(), "thin: deterministic count");
        bool same = pts.size() == pts2.size();
        for (size_t i = 0; same && i < pts.size(); ++i)
            same = pts[i].x == pts2[i].x && pts[i].y == pts2[i].y;
        CHECK(same, "thin: deterministic points");
        bool inside = true;
        for (const auto &p : pts) {
            const float v = edt[size_t(int(p.y)) * size_t(W) + size_t(int(p.x))];
            if (v > -shift + 1e-4f)
                inside = false;
        }
        CHECK(inside, "thin: centres on/inside the medial band");

        // Executor ribbon recipe (the intermittent-Solid-gaps fix): sample at
        // depth >= kMedialBandFrac*inradius with the scale shrunk by the same
        // fraction. The ribbon must FULLY sample (the exact medial line is
        // sparse in a raster EDT), stay inside the ribbon, and keep
        // visual radius == shift (zero overshoot, full-width coverage:
        // (1-frac)*R + frac*R == R).
        const float bandShift = inradius * splatcfg::kMedialBandFrac;
        const float ribbonEffPx = comp.effectiveSplatRadiusPx * splatcfg::kMedialBandFrac;
        CHECK(near(splatcfg::visualRadiusFactor(0.05f) * ribbonEffPx, bandShift, 1e-3f),
              "ribbon: visual radius == shift (no overshoot)");
        std::vector<float> ribbon(edt.size());
        int ribbonPx = 0, areaPxT = 0;
        for (size_t i = 0; i < edt.size(); ++i) {
            ribbon[i] = edt[i] + bandShift;
            if (edt[i] <= 0.0f)
                ++areaPxT;
            if (ribbon[i] <= 0.0f)
                ++ribbonPx;
        }
        CHECK(ribbonPx > 0 && ribbonPx < areaPxT, "ribbon: proper subset of the region");
        const float ratioT =
            ribbonPx > 0 ? std::max(1.0f, std::min(50.0f, float(areaPxT) / float(ribbonPx))) : 50.0f;
        std::vector<splatglue::Pt2> rpts;
        splatglue::sampleRegion(ribbon.data(), W, H, bb, 40, 7,
                                std::max(1000, int(std::lround(50.0f * 40.0f * ratioT))), rpts, 123);
        CHECK(int(rpts.size()) == 40, "ribbon: sampling fills N (no starved band)");
        bool inRibbon = true;
        for (const auto &p : rpts) {
            const float v = edt[size_t(int(p.y)) * size_t(W) + size_t(int(p.x))];
            if (v > -bandShift + 1e-4f)
                inRibbon = false;
        }
        CHECK(inRibbon, "ribbon: centres inside the ribbon");
    }

    // --- Executor invariants over the intent (brush_executor.hpp) ----------
    // Total-thickness invariant: the same depthPx gives the same TOTAL budget
    // (jitter + V*sigma_z) at every Size/Fill/preset — the old spherical model
    // added the fill-dependent sphere extent on top. Hardness-normalized
    // visual radius: visualTransverse == Fill*Size at every Hardness.
    // Density: one count formula; a binding cap compensates dab area and is
    // flagged, never a silent hole. (Detailed frame/elongation/EDT-tangent
    // assertions live in brush_executor_gate.)
    {
        const float wppL = 0.005f, voxelFloor = 0.01f;
        struct Preset { float hardness; int depth; float cov; float grain; float flow; };
        const Preset presets[] = {
            { 0.80f, 10, 0.50f, 0.21f, 0.50f }, // Points (recalibrated tuples)
            { 0.30f, 10, 0.35f, 0.51f, 0.35f }, // Mist
            { 0.20f, 7,  0.60f, 0.67f, 0.25f }, // Watercolor
            { 0.95f, 13, 0.90f, 0.70f, 1.00f }, // Solid
        };
        for (const Preset &pr : presets) {
            const float totalWant = splatcfg::halfThicknessWorld(pr.depth, wppL, voxelFloor);
            for (int sizePx : { 1, 8, 25, 50 }) {
                toolintent::PaintIntent in;
                in.sizePx = sizePx;
                in.depthPx = pr.depth;
                in.rgba = toolintent::packRGBA(255, 0, 0, 255);
                in.hardness = pr.hardness;
                in.coverage = pr.cov;
                in.grain = pr.grain;
                in.dabOpacity = pr.flow;
                const float area = brushexec::kPi * float(sizePx) * float(sizePx);
                const auto plan = brushexec::resolve(in, wppL, float(sizePx), area, 400,
                                                     voxelFloor, brushexec::Frame{});
                CHECK(near(plan.totalHalfWorld, totalWant, 1e-7f),
                      "exec: total half-thickness Size/Fill/preset invariant");
                const float recon =
                    plan.jitterHalfWorld + plan.visualRadiusFactor * plan.sigmaNormalWorld;
                const float floorZ = splatcfg::kMinSigmaZFactor * plan.sigmaTangentWorld;
                CHECK(recon <= totalWant + 1e-6f ||
                          near(plan.sigmaNormalWorld, floorZ, 1e-9f),
                      "exec: budget split exact unless the sigma_z floor binds");
                CHECK(recon >= totalWant - 1e-6f ||
                          plan.jitterHalfWorld == 0.0f,
                      "exec: jitter fills the remainder of the budget");
            }
        }
        // Hardness-normalized visual radius across the full Hardness range.
        float visualRef = -1.0f;
        for (float hardness : { 0.0f, 0.5f, 1.0f }) {
            toolintent::PaintIntent in;
            in.sizePx = 20;
            in.depthPx = 8;
            in.hardness = hardness;
            in.coverage = 0.5f;
            in.grain = 0.30f;
            in.dabOpacity = 1.0f;
            const auto plan = brushexec::resolve(in, wppL, 20.0f, brushexec::kPi * 400.0f, 400,
                                                 voxelFloor, brushexec::Frame{});
            CHECK(near(plan.visualTransverseLogicalPx, 6.0f, 1e-4f),
                  "exec: visual radius == Fill*Size regardless of Hardness");
            if (visualRef < 0.0f)
                visualRef = plan.visualTransverseLogicalPx;
            CHECK(plan.visualTransverseLogicalPx == visualRef,
                  "exec: visual radius identical at every Hardness");
        }
        // Density count + cap compensation (moderate cap preserves dab area;
        // grain 0.35 fixture completes inside the tangent footprint bound).
        {
            toolintent::PaintIntent in;
            in.sizePx = 20;
            in.depthPx = 13;
            in.hardness = 0.95f;
            in.coverage = 0.90f;
            in.grain = 0.35f;
            in.dabOpacity = 1.0f;
            brushexec::Frame fr;
            fr.tangent[0] = 1.0f;
            fr.hasTangent = true;
            const float area = brushexec::kPi * 400.0f;
            const auto uncapped = brushexec::resolve(in, wppL, 20.0f, area, 0, voxelFloor, fr);
            const auto capped = brushexec::resolve(in, wppL, 20.0f, area, 170, voxelFloor, fr);
            CHECK(capped.splats == 170 && capped.capCompensated && !capped.degraded,
                  "exec: binding cap compensates without degradation");
            const double areaU = double(uncapped.visualTransverseLogicalPx) *
                                 double(uncapped.visualTangentLogicalPx) *
                                 double(uncapped.splatsUncapped);
            const double areaC = double(capped.visualTransverseLogicalPx) *
                                 double(capped.visualTangentLogicalPx) * double(capped.splats);
            CHECK(areaC >= 0.95 * areaU, "exec: cap compensation preserves coverage area");
            const auto extreme = brushexec::resolve(in, wppL, 50.0f, brushexec::kPi * 2500.0f, 10,
                                                    voxelFloor, brushexec::Frame{});
            // (sizePx in the intent is 20 here; footprint 50 drives the count)
            CHECK(extreme.splats == 10 && extreme.degraded,
                  "exec: extreme cap reports degradation instead of silent holes");
        }
    }

    // --- Intent defaults carry the new depth semantics.
    {
        const toolintent::PaintIntent p;
        CHECK(p.sizePx == 8 && p.depthPx == splatcfg::kDepthDefault, "intent: paint defaults");
        CHECK(toolintent::packRGBA(255, 0, 0, 255) == 0xFFFF0000u, "intent: rgba packing");
        const toolintent::ModifierIntent m;
        CHECK(m.kind == toolintent::Kind::Paint && m.sizePx == 8, "intent: modifier defaults");
    }

    if (g_fail == 0)
        std::printf("tool_intent_gate: PASS\n");
    return g_fail ? 1 : 0;
}
