// Brush executor gate. Standalone: no Qt, no Vulkan. Validates the Qt-free
// execution core (src/brush_executor.hpp) behind both placement strategies:
//   * Depth TOTAL budget invariant: jitter + V*sigma_z == total half-thickness
//     EXACTLY across Size x Fill x preset tuples (absolute visual sigma_z
//     floor soft-capped by the total; relative cap is split-only);
//   * hardness normalization: visual transverse radius == Fill*Size for every
//     Hardness (sigma differs by 1/visualRadiusFactor);
//   * orthonormal dab frame + quat, click-isotropic fallback, tangent
//     Gram-Schmidt, tangential elongation only for Solid-like intents with a
//     confident tangent;
//   * Density count formula (area term + opacity coverage floor), cap
//     compensation preserving dab area, degraded flag at the aspect ceiling;
//   * dab-derived stamp spacing bounds; EDT structure-tensor tangents
//     (straight/curved/blob); thin-fit ribbon recipe; glue sink/forward as
//     Depth-budget fractions; determinism.
//
// Pass criteria (exit 0).

#include "brush_executor.hpp"
#include "mask.hpp"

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
static float dot3(const float a[3], const float b[3]) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
static float len3(const float a[3]) { return std::sqrt(dot3(a, a)); }

static toolintent::PaintIntent mkIntent(int sizePx, int depthPx, float hardness, float coverage,
                                        float grain, float dabOpacity) {
    toolintent::PaintIntent in;
    in.sizePx = sizePx;
    in.depthPx = depthPx;
    in.rgba = toolintent::packRGBA(255, 0, 0, 255);
    in.hardness = hardness;
    in.coverage = coverage;
    in.grain = grain;
    in.dabOpacity = dabOpacity;
    in.relief = 0.25f;
    return in;
}

static brushexec::Frame frameZ() { return brushexec::Frame{}; }
static brushexec::Frame frameTangent(float strength) {
    brushexec::Frame f;
    f.normal[0] = 0.0f; f.normal[1] = 0.0f; f.normal[2] = 1.0f;
    f.tangent[0] = 1.0f; f.tangent[1] = 0.0f; f.tangent[2] = 0.0f;
    f.hasTangent = true;
    f.tangentStrength = strength;
    return f;
}

static void testDepthInvariant() {
    std::printf("--- depth: total budget invariant across Size x Fill x presets ---\n");
    const float wppL = 0.005f;
    const float voxelFloor = 0.01f;
    // Recalibrated preset tuples (mirror of src/ui/context_panel.cpp):
    // hardness, depth, coverage, grain, dabOpacity.
    struct Preset { float hardness; int depth; float cov; float grain; float flow; };
    const Preset presets[] = {
        { 0.80f, 10, 0.50f, 0.21f, 0.50f }, // Points
        { 0.30f, 10, 0.35f, 0.51f, 0.35f }, // Mist
        { 0.20f, 7,  0.60f, 0.67f, 0.25f }, // Watercolor
        { 0.95f, 13, 0.90f, 0.70f, 1.00f }, // Solid
    };
    for (const Preset &pr : presets) {
        const float totalWant = splatcfg::halfThicknessWorld(pr.depth, wppL, voxelFloor);
        float totalRef = -1.0f;
        for (int sizePx : { 1, 8, 25, 50 }) {
            for (float grain : { pr.grain, 0.08f, 0.35f, 0.70f }) {
                const auto in = mkIntent(sizePx, pr.depth, pr.hardness, pr.cov, grain, pr.flow);
                const float area = brushexec::kPi * float(sizePx) * float(sizePx);
                const auto plan = brushexec::resolve(in, wppL, float(sizePx), area, 400,
                                                     voxelFloor, frameZ());
                CHECK(near(plan.totalHalfWorld, totalWant, 1e-7f),
                      "depth: total == halfThicknessWorld(depth) for every Size/Fill");
                if (totalRef < 0.0f)
                    totalRef = plan.totalHalfWorld;
                CHECK(plan.totalHalfWorld == totalRef,
                      "depth: total identical across Size and Fill");
                const float recon =
                    plan.jitterHalfWorld + plan.visualRadiusFactor * plan.sigmaNormalWorld;
                // Exact at every Fill/Size (incl. Solid Size 50, where the old
                // relative floor inflated the total to 15px at Depth 13).
                CHECK(near(recon, totalWant, 1e-6f),
                      "depth: jitter + V*sigma_z == total budget (Fill-independent)");
                const float totalLogical = totalWant / wppL;
                const float absFloorVisual =
                    std::min(splatcfg::kMinSigmaZVisualLogicalPx, totalLogical) * wppL;
                CHECK(plan.visualRadiusFactor * plan.sigmaNormalWorld >= absFloorVisual - 1e-9f,
                      "depth: absolute visual sigma_z floor holds (soft-capped by total)");
                CHECK(plan.sigmaNormalWorld <=
                          splatcfg::kMaxSigmaZFactor * plan.sigmaTransverseWorld + 1e-9f,
                      "depth: sigma_z aspect cap");
                CHECK(plan.scale[2] == plan.sigmaNormalWorld, "depth: scale[2] is sigma_z");
            }
        }
    }
    // Floor case: depth 0 (voxel-floored total = 2 logical px here) with
    // large dabs — the absolute visual floor (1.5px) takes most of the tiny
    // budget, jitter takes the rest, and the total is STILL exact (the old
    // relative floor made the total depend on Fill here).
    {
        const auto in = mkIntent(8, 0, 0.95f, 0.9f, 0.70f, 1.0f);
        const auto plan = brushexec::resolve(in, wppL, 8.0f, brushexec::kPi * 64.0f, 400,
                                             voxelFloor, frameZ());
        CHECK(plan.jitterHalfWorld >= 0.0f, "depth: jitter never negative at depth 0");
        CHECK(near(plan.visualRadiusFactor * plan.sigmaNormalWorld,
                   splatcfg::kMinSigmaZVisualLogicalPx * wppL, 1e-9f),
              "depth: absolute visual floor holds at depth 0");
        CHECK(near(plan.jitterHalfWorld + plan.visualRadiusFactor * plan.sigmaNormalWorld,
                   plan.totalHalfWorld, 1e-9f),
              "depth: total exact at depth 0");
    }
    // Fill-independence spot check at the old breaking point: Solid Size 50
    // at Depth 13 must render exactly 13 logical px of total half-thickness
    // at every Fill (previously 15px at Fill 0.70 via the relative floor).
    {
        float totalRef = -1.0f;
        for (float grain : { 0.05f, 0.21f, 0.51f, 0.70f }) {
            const auto in = mkIntent(50, 13, 0.95f, 0.90f, grain, 1.0f);
            const auto plan = brushexec::resolve(in, wppL, 50.0f, brushexec::kPi * 2500.0f, 400,
                                                 voxelFloor, frameTangent(1.0f));
            const float recon =
                plan.jitterHalfWorld + plan.visualRadiusFactor * plan.sigmaNormalWorld;
            CHECK(near(recon, 13.0f * wppL, 1e-9f),
                  "depth: Size-50 total == Depth at every Fill");
            if (totalRef < 0.0f)
                totalRef = recon;
            CHECK(recon == totalRef, "depth: Size-50 total identical across Fill");
        }
    }
    // Cap case: tiny dab in a deep budget — sigma_z caps at 2*sigma_transverse
    // and jitter absorbs the rest (total still exact).
    {
        const auto in = mkIntent(8, 100, 0.7f, 0.5f, 0.05f, 1.0f);
        const auto plan = brushexec::resolve(in, wppL, 8.0f, brushexec::kPi * 64.0f, 400,
                                             voxelFloor, frameZ());
        CHECK(near(plan.sigmaNormalWorld, splatcfg::kMaxSigmaZFactor * plan.sigmaTransverseWorld,
                   1e-9f),
              "depth: sigma_z capped for tiny dabs");
        CHECK(near(plan.jitterHalfWorld + plan.visualRadiusFactor * plan.sigmaNormalWorld,
                   plan.totalHalfWorld, 1e-6f),
              "depth: total exact under the sigma_z cap");
    }
}

static void testHardnessNormalization() {
    std::printf("--- hardness: visual radius fixed for given Fill x Size ---\n");
    const float wppL = 0.005f;
    float visualRef = -1.0f;
    for (float hardness : { 0.0f, 0.25f, 0.5f, 0.75f, 1.0f }) {
        const auto in = mkIntent(24, 8, hardness, 0.5f, 0.30f, 1.0f);
        const auto plan = brushexec::resolve(in, wppL, 24.0f, brushexec::kPi * 24.0f * 24.0f, 400,
                                             0.01f, frameZ());
        CHECK(near(plan.visualTransverseLogicalPx, 0.30f * 24.0f, 1e-4f),
              "hardness: visual transverse == Fill*Size");
        if (visualRef < 0.0f)
            visualRef = plan.visualTransverseLogicalPx;
        CHECK(plan.visualTransverseLogicalPx == visualRef,
              "hardness: visual radius identical at every Hardness");
        CHECK(near(plan.sigmaTransverseWorld * plan.visualRadiusFactor,
                   plan.visualTransverseLogicalPx * wppL, 1e-9f),
              "hardness: sigma * visualFactor == visual radius (world)");
        CHECK(near(plan.falloff, 1.0f - hardness, 1e-6f), "hardness: falloff = 1-hardness");
    }
    // Opacity/relief pass through unchanged (Alpha x Flow; Relief shading only).
    {
        auto in = mkIntent(8, 8, 0.7f, 0.5f, 0.2f, 0.5f);
        in.rgba = toolintent::packRGBA(255, 0, 0, 128);
        in.relief = 0.77f;
        const auto a = brushexec::resolve(in, 0.005f, 8.0f, 200.0f, 400, 0.01f, frameZ());
        CHECK(near(a.opacity, (128.0f / 255.0f) * 0.5f, 1e-6f), "opacity: alpha*flow");
        CHECK(near(a.relief, 0.77f, 1e-6f), "relief: baked verbatim, no geometry coupling");
        in.relief = 0.0f;
        const auto b = brushexec::resolve(in, 0.005f, 8.0f, 200.0f, 400, 0.01f, frameZ());
        CHECK(b.scale[0] == a.scale[0] && b.scale[1] == a.scale[1] && b.scale[2] == a.scale[2] &&
                  b.splats == a.splats,
              "relief: scale/count identical at relief 0 vs 0.77");
    }
}

static void testFrameAndElongation() {
    std::printf("--- frame: orthonormal basis, quat, click fallback, elongation policy ---\n");
    const float wppL = 0.005f;
    auto checkOrtho = [](const brushexec::DabPlan &plan, const char *msg) {
        CHECK(near(len3(plan.tangentAxis), 1.0f, 1e-5f), msg);
        CHECK(near(len3(plan.transverseAxis), 1.0f, 1e-5f), msg);
        CHECK(near(len3(plan.normalAxis), 1.0f, 1e-5f), msg);
        CHECK(std::fabs(dot3(plan.tangentAxis, plan.transverseAxis)) < 1e-5f, msg);
        CHECK(std::fabs(dot3(plan.tangentAxis, plan.normalAxis)) < 1e-5f, msg);
        CHECK(std::fabs(dot3(plan.transverseAxis, plan.normalAxis)) < 1e-5f, msg);
        // quat must rotate local axes onto the basis columns.
        float R[9];
        splatQuatToMat3(plan.quat, R);
        const float colX[3] = { R[0], R[3], R[6] };
        const float colY[3] = { R[1], R[4], R[7] };
        const float colZ[3] = { R[2], R[5], R[8] };
        CHECK(near(colX[0], plan.tangentAxis[0], 1e-5f) && near(colX[1], plan.tangentAxis[1], 1e-5f) &&
                  near(colX[2], plan.tangentAxis[2], 1e-5f),
              "frame: quat column X == tangent axis");
        CHECK(near(colY[0], plan.transverseAxis[0], 1e-5f) &&
                  near(colY[1], plan.transverseAxis[1], 1e-5f) &&
                  near(colY[2], plan.transverseAxis[2], 1e-5f),
              "frame: quat column Y == transverse axis");
        CHECK(near(colZ[0], plan.normalAxis[0], 1e-5f) && near(colZ[1], plan.normalAxis[1], 1e-5f) &&
                  near(colZ[2], plan.normalAxis[2], 1e-5f),
              "frame: quat column Z == normal axis");
    };

    const auto solid = mkIntent(8, 13, 0.95f, 0.90f, 0.70f, 1.0f);
    const float area8 = brushexec::kPi * 64.0f;
    // Click (no tangent): isotropic in-plane, deterministic fallback basis.
    {
        const auto plan = brushexec::resolve(solid, wppL, 8.0f, area8, 400, 0.01f, frameZ());
        CHECK(!plan.tangentUsed, "frame: click does not use a tangent");
        CHECK(near(plan.sigmaTangentWorld, plan.sigmaTransverseWorld, 1e-12f),
              "frame: click dab is in-plane isotropic");
        CHECK(near(plan.elongation, 1.0f, 1e-6f), "frame: click elongation == 1");
        checkOrtho(plan, "frame: click basis orthonormal");
    }
    // Solid + confident tangent: elongation at the aspect cap, additionally
    // hard-bounded so the semi-major NEVER exceeds 1.5 brush radii (at
    // Size 8: transverse visual 5.6px, bound 12px -> elongation 12/5.6).
    {
        const auto plan = brushexec::resolve(solid, wppL, 8.0f, area8, 400, 0.01f, frameTangent(1.0f));
        CHECK(plan.tangentUsed, "frame: solid drag uses the tangent");
        CHECK(near(plan.visualTangentLogicalPx,
                   splatcfg::kMaxTangentVisualFootprintFrac * 8.0f, 1e-4f),
              "frame: solid tangent visual hits the footprint bound");
        CHECK(near(plan.elongation, 12.0f / 5.6f, 1e-4f),
              "frame: solid elongation at the footprint bound (below the aspect cap)");
        CHECK(plan.elongation <= splatcfg::kMaxTangentialAspect + 1e-6f,
              "frame: elongation never exceeds the aspect cap");
        CHECK(near(plan.sigmaTangentWorld, plan.elongation * plan.sigmaTransverseWorld, 1e-7f),
              "frame: sigma_tangent == elongation * sigma_transverse");
        CHECK(near(plan.tangentAxis[0], 1.0f, 1e-6f) && near(plan.transverseAxis[1], 1.0f, 1e-6f),
              "frame: tangent/transverse axes follow the frame");
        checkOrtho(plan, "frame: elongated basis orthonormal");
    }
    // Half-strength tangent: half the elongation ramp.
    {
        const auto plan = brushexec::resolve(solid, wppL, 8.0f, area8, 400, 0.01f, frameTangent(0.5f));
        CHECK(near(plan.elongation, 1.0f + 0.5f * (splatcfg::kMaxTangentialAspect - 1.0f), 1e-6f),
              "frame: elongation scales with tangent strength");
    }
    // Points/Mist stay isotropic even with a confident tangent.
    for (const auto &in : { mkIntent(8, 10, 0.80f, 0.50f, 0.21f, 0.50f),
                            mkIntent(8, 10, 0.30f, 0.35f, 0.51f, 0.35f) }) {
        const auto plan = brushexec::resolve(in, wppL, 8.0f, area8, 400, 0.01f, frameTangent(1.0f));
        CHECK(near(plan.elongation, 1.0f, 1e-6f), "frame: Points/Mist stay isotropic");
    }
    // Non-perpendicular tangent is orthonormalized; parallel tangent falls back.
    {
        brushexec::Frame f;
        f.normal[2] = 1.0f;
        f.tangent[0] = 1.0f; f.tangent[2] = 1.0f;
        f.hasTangent = true;
        const auto plan = brushexec::resolve(solid, wppL, 8.0f, area8, 400, 0.01f, f);
        CHECK(plan.tangentUsed && near(plan.tangentAxis[0], 1.0f, 1e-6f) &&
                  near(plan.tangentAxis[2], 0.0f, 1e-6f),
              "frame: slanted tangent orthonormalized against the normal");
        f.tangent[0] = 0.0f; // tangent == normal
        const auto plan2 = brushexec::resolve(solid, wppL, 8.0f, area8, 400, 0.01f, f);
        CHECK(!plan2.tangentUsed, "frame: tangent parallel to normal falls back to isotropic");
        checkOrtho(plan2, "frame: fallback basis orthonormal");
    }
    // Arbitrary normal: normalAxis follows the (normalized) input normal.
    {
        brushexec::Frame f;
        const float inv = 1.0f / std::sqrt(14.0f);
        f.normal[0] = inv; f.normal[1] = 2.0f * inv; f.normal[2] = 3.0f * inv;
        const auto plan = brushexec::resolve(solid, wppL, 8.0f, area8, 400, 0.01f, f);
        CHECK(near(dot3(plan.normalAxis, f.normal), 1.0f, 1e-6f),
              "frame: normalAxis == input normal");
        checkOrtho(plan, "frame: arbitrary-normal basis orthonormal");
    }
}

static void testCountAndCapCompensation() {
    std::printf("--- count: density formula, cap compensation, degraded flag ---\n");
    const float wppL = 0.005f;
    // Monotonic in Density (same everything else).
    {
        int prev = -1;
        for (float cov : { 0.1f, 0.35f, 0.5f, 0.9f, 1.0f }) {
            const auto in = mkIntent(8, 10, 0.8f, cov, 0.21f, 0.5f);
            const auto plan = brushexec::resolve(in, wppL, 8.0f, brushexec::kPi * 64.0f, 0, 0.01f,
                                                 frameZ());
            CHECK(plan.splats > prev, "count: splats increase with Density");
            CHECK(plan.splats >= splatcfg::kMinSplatsPerStamp, "count: minimum splat floor");
            prev = plan.splats;
        }
    }
    // Cap compensation preserves dab AREA (coverage) when the cap binds.
    // Fixture grain 0.35 (not 0.70): compensation completes via bounded
    // tangential growth alone, inside every shape bound.
    {
        const auto in = mkIntent(20, 13, 0.95f, 0.90f, 0.35f, 1.0f);
        const float area = brushexec::kPi * 20.0f * 20.0f;
        const auto uncapped = brushexec::resolve(in, wppL, 20.0f, area, 0, 0.01f, frameTangent(1.0f));
        CHECK(uncapped.splatsUncapped > 170, "count: fixture uncapped count exceeds the test cap");
        const auto capped = brushexec::resolve(in, wppL, 20.0f, area, 170, 0.01f, frameTangent(1.0f));
        CHECK(capped.splats == 170, "count: capped plan emits exactly the cap");
        CHECK(capped.capCompensated, "count: cap compensation flagged");
        CHECK(!capped.degraded, "count: moderate cap binds without degradation");
        const double areaU = double(uncapped.visualTransverseLogicalPx) *
                             double(uncapped.visualTangentLogicalPx) * double(uncapped.splatsUncapped);
        const double areaC = double(capped.visualTransverseLogicalPx) *
                             double(capped.visualTangentLogicalPx) * double(capped.splats);
        CHECK(areaC >= 0.95 * areaU, "count: cap compensation preserves total dab area");
        CHECK(capped.visualTransverseLogicalPx <=
                  splatcfg::kCapCompMaxTransverseFrac * 20.0f + 1e-4f,
              "count: compensated transverse visual stays inside the brush");
    }
    // Extreme cap: compensation hits the aspect ceiling -> degraded, still capped.
    {
        const auto in = mkIntent(50, 13, 0.95f, 0.90f, 0.70f, 1.0f);
        const float area = brushexec::kPi * 50.0f * 50.0f;
        const auto capped = brushexec::resolve(in, wppL, 50.0f, area, 10, 0.01f, frameZ());
        CHECK(capped.splats == 10 && capped.capCompensated && capped.degraded,
              "count: extreme cap is flagged degraded (never silently holes)");
        CHECK(capped.elongation <= splatcfg::kMaxCapAspect + 1e-6f,
              "count: compensated aspect stays under the ceiling");
    }
    // Determinism.
    {
        const auto in = mkIntent(25, 9, 0.4f, 0.6f, 0.45f, 0.8f);
        const auto a = brushexec::resolve(in, wppL, 25.0f, 5000.0f, 400, 0.01f, frameTangent(0.7f));
        const auto b = brushexec::resolve(in, wppL, 25.0f, 5000.0f, 400, 0.01f, frameTangent(0.7f));
        CHECK(a.splats == b.splats && a.scale[0] == b.scale[0] && a.scale[1] == b.scale[1] &&
                  a.scale[2] == b.scale[2] && a.quat[0] == b.quat[0] && a.quat[3] == b.quat[3],
              "count: resolve is deterministic");
    }
}

// Regression: Solid at Size 50 used to emit 225px semi-major ellipses
// (cap compensation pushed the tangent axis to the 6x aspect ceiling with
// no footprint bound, and the glue path's grow-only elongation kept that
// axis even where the tangent estimate was meaningless) — splats spiking
// out of the middle of the line. The semi-major is now hard-bounded to
// 1.5 brush radii, cap-comp tangent growth requires solidness x tangent,
// and per-sample elongation shrinks back to isotropic at low coherence.
static void testTangentBoundSize50() {
    std::printf("--- regression: Size-50 Solid tangent bound (no stray splats) ---\n");
    const float wppL = 0.005f;
    const float area50 = brushexec::kPi * 50.0f * 50.0f;
    const float bound = splatcfg::kMaxTangentVisualFootprintFrac * 50.0f; // 75 logical px
    const auto solid = mkIntent(50, 13, 0.95f, 0.90f, 0.70f, 1.0f);

    // Drag stamp (tangent present, cap 400 binds): semi-major <= bound.
    {
        const auto plan = brushexec::resolve(solid, wppL, 50.0f, area50, 400, 0.01f, frameTangent(1.0f));
        CHECK(plan.visualTangentLogicalPx <= bound + 1e-4f,
              "bound: Size-50 drag stamp semi-major within 1.5 brush radii");
        CHECK(plan.visualTangentLogicalPx <= 2.0f * 50.0f,
              "bound: semi-major no longer exceeds the brush diameter");
        CHECK(plan.splats == 400 && plan.capCompensated,
              "bound: stamp cap still binds (count unchanged)");
    }
    // Click stamp (no tangent): compensation cannot grow an arbitrary-axis
    // streak — the dab stays isotropic and reports degradation instead.
    {
        const auto plan = brushexec::resolve(solid, wppL, 50.0f, area50, 400, 0.01f, frameZ());
        CHECK(near(plan.visualTangentLogicalPx, plan.visualTransverseLogicalPx, 1e-6f),
              "bound: click dab isotropic under cap compensation");
        CHECK(near(plan.elongation, 1.0f, 1e-6f), "bound: click elongation == 1");
        CHECK(plan.splats == 400 && plan.degraded,
              "bound: click cap shortfall flagged degraded, not streaked");
    }
    // Points drag at Size 50: solidness 0 -> no tangent growth under caps.
    {
        const auto points = mkIntent(50, 10, 0.80f, 0.50f, 0.21f, 0.50f);
        const auto plan = brushexec::resolve(points, wppL, 50.0f, area50, 400, 0.01f, frameTangent(1.0f));
        CHECK(near(plan.visualTangentLogicalPx, plan.visualTransverseLogicalPx, 1e-6f),
              "bound: Points dabs stay round under cap compensation");
    }
    // Per-sample elongation is shrink-capable: no/low-confidence tangent
    // collapses a long axis back to isotropic (glue joints/caps/blobs).
    {
        auto dab = brushexec::resolve(solid, wppL, 50.0f, area50, 400, 0.01f, frameTangent(1.0f));
        CHECK(dab.visualTangentLogicalPx > dab.visualTransverseLogicalPx,
              "bound: fixture dab is elongated before shrink");
        brushexec::applyTangentialElongation(dab, false, 0.0f);
        CHECK(near(dab.visualTangentLogicalPx, dab.visualTransverseLogicalPx, 1e-6f),
              "bound: no tangent -> isotropic (stray axis removed)");
        brushexec::applyTangentialElongation(dab, true, 1.0f);
        CHECK(dab.visualTangentLogicalPx <= bound + 1e-4f &&
                  dab.visualTangentLogicalPx > dab.visualTransverseLogicalPx,
              "bound: confident tangent re-elongates within the bound");
        brushexec::applyTangentialElongation(dab, true, 0.0f);
        CHECK(near(dab.visualTangentLogicalPx, dab.visualTransverseLogicalPx, 1e-6f),
              "bound: zero coherence -> isotropic");
    }
    // Glue-shaped base plan (no tangent frame, long-stroke cap): the base
    // dab itself carries no arbitrary-axis streak; elongation arrives only
    // per-sample, bounded.
    {
        const auto base = brushexec::resolve(solid, wppL, 50.0f, 37854.0f, 1928, 0.01f, frameZ());
        CHECK(near(base.visualTangentLogicalPx, base.visualTransverseLogicalPx, 1e-6f),
              "bound: glue base plan has no arbitrary-axis tangent");
        auto dab = base;
        brushexec::applyTangentialElongation(dab, true, 1.0f);
        CHECK(dab.visualTangentLogicalPx <= bound + 1e-4f,
              "bound: glue per-sample elongation within the footprint bound");
    }
}

static void testSpacing() {
    std::printf("--- spacing: dab-derived, footprint-bounded ---\n");
    const float wppL = 0.005f;
    auto spacingFor = [&](int sizePx, float grain) {
        const auto in = mkIntent(sizePx, 8, 0.8f, 0.5f, grain, 1.0f);
        const float area = brushexec::kPi * float(sizePx) * float(sizePx);
        return brushexec::resolve(in, wppL, float(sizePx), area, 400, 0.01f, frameZ())
            .stampSpacingLogicalPx;
    };
    CHECK(near(spacingFor(8, 0.21f), 2.0f * 0.21f * 8.0f, 1e-4f),
          "spacing: 2*visualTransverse inside the footprint bounds");
    CHECK(spacingFor(8, 0.10f) < spacingFor(8, 0.30f) && spacingFor(8, 0.30f) < spacingFor(8, 0.60f),
          "spacing: increases with dab size at fixed brush");
    CHECK(near(spacingFor(8, 0.70f), splatcfg::kSpacingMaxFootprintFrac * 8.0f, 1e-4f),
          "spacing: clamped at the footprint maximum");
    CHECK(near(spacingFor(50, 0.70f), splatcfg::kSpacingMaxFootprintFrac * 50.0f, 1e-4f),
          "spacing: large-brush clamp scales with Size");
    CHECK(spacingFor(1, 0.70f) >= 1.0f, "spacing: at least 1 logical px");
}

static std::vector<float> edtOfRaster(const std::vector<uint8_t> &rgba, int w, int h) {
    return mask::signedDistanceField(rgba.data(), w, h, 0);
}

static void testEdtTangent() {
    std::printf("--- edt tangent: structure tensor on straight/diagonal/blob rasters ---\n");
    // Horizontal stroke: 8px tall band.
    {
        const int W = 64, H = 24;
        std::vector<uint8_t> rgba(size_t(W) * size_t(H) * 4, 0);
        for (int y = 8; y < 16; ++y)
            for (int x = 4; x < 60; ++x)
                rgba[(size_t(y) * size_t(W) + size_t(x)) * 4 + 3] = 255;
        const auto edt = edtOfRaster(rgba, W, H);
        float tang[2] = { 0, 0 }, str = 0;
        CHECK(brushexec::edtScreenTangent(edt.data(), W, H, 32, 12, 12, tang, str),
              "edt: horizontal stroke tangent found on the medial axis");
        CHECK(std::fabs(tang[0]) > 0.9f, "edt: horizontal stroke tangent is horizontal");
        CHECK(str > 0.5f, "edt: straight stroke coherence is high");
        CHECK(brushexec::edtScreenTangent(edt.data(), W, H, 10, 9, 12, tang, str) &&
                  std::fabs(tang[0]) > 0.9f,
              "edt: horizontal tangent also near the flank");
    }
    // Vertical stroke.
    {
        const int W = 24, H = 64;
        std::vector<uint8_t> rgba(size_t(W) * size_t(H) * 4, 0);
        for (int y = 4; y < 60; ++y)
            for (int x = 8; x < 16; ++x)
                rgba[(size_t(y) * size_t(W) + size_t(x)) * 4 + 3] = 255;
        const auto edt = edtOfRaster(rgba, W, H);
        float tang[2] = { 0, 0 }, str = 0;
        CHECK(brushexec::edtScreenTangent(edt.data(), W, H, 12, 32, 12, tang, str) &&
                  std::fabs(tang[1]) > 0.9f,
              "edt: vertical stroke tangent is vertical");
    }
    // Diagonal stroke (thick line y=x band).
    {
        const int W = 64, H = 64;
        std::vector<uint8_t> rgba(size_t(W) * size_t(H) * 4, 0);
        for (int y = 0; y < H; ++y)
            for (int x = 0; x < W; ++x)
                if (std::fabs(float(x - y)) <= 4 && x > 6 && x < 58)
                    rgba[(size_t(y) * size_t(W) + size_t(x)) * 4 + 3] = 255;
        const auto edt = edtOfRaster(rgba, W, H);
        float tang[2] = { 0, 0 }, str = 0;
        bool ok = brushexec::edtScreenTangent(edt.data(), W, H, 32, 32, 12, tang, str);
        CHECK(ok, "edt: diagonal stroke tangent found");
        CHECK(std::fabs(tang[0]) > 0.6f && std::fabs(tang[1]) > 0.6f &&
                  tang[0] * tang[1] > 0.0f,
              "edt: diagonal tangent follows the diagonal");
    }
    // Disk centre: isotropic tensor -> no confident tangent.
    {
        const int W = 64, H = 64;
        std::vector<uint8_t> rgba(size_t(W) * size_t(H) * 4, 0);
        for (int y = 0; y < H; ++y)
            for (int x = 0; x < W; ++x) {
                const float dx = float(x - 32), dy = float(y - 32);
                if (dx * dx + dy * dy <= 28.0f * 28.0f)
                    rgba[(size_t(y) * size_t(W) + size_t(x)) * 4 + 3] = 255;
            }
        const auto edt = edtOfRaster(rgba, W, H);
        float tang[2] = { 0, 0 }, str = 0;
        const bool ok = brushexec::edtScreenTangent(edt.data(), W, H, 32, 32, 12, tang, str);
        CHECK(!ok || str < 0.3f, "edt: disk centre has no confident tangent");
    }
}

static void testThinFitAndSink() {
    std::printf("--- thin fit + glue sink budget fractions ---\n");
    const float wppL = 0.005f;
    // Visual exceeds inradius: shrink to the medial ribbon (visual == shift).
    {
        const auto in = mkIntent(50, 13, 0.95f, 0.90f, 0.70f, 1.0f);
        auto plan = brushexec::resolve(in, wppL, 50.0f, brushexec::kPi * 2500.0f, 0, 0.01f, frameZ());
        const float sigmaZ0 = plan.sigmaNormalWorld, jitter0 = plan.jitterHalfWorld;
        const float visual0 = plan.visualTransverseLogicalPx;
        CHECK(visual0 > 10.0f, "fit: fixture visual exceeds the test inradius");
        const float shift = brushexec::fitTransverseToInradius(plan, 10.0f);
        CHECK(near(shift, 10.0f * splatcfg::kMedialBandFrac, 1e-5f), "fit: ribbon shift");
        CHECK(near(plan.visualTransverseLogicalPx, shift, 1e-5f), "fit: visual == shift (no overshoot)");
        CHECK(near(plan.sigmaNormalWorld, sigmaZ0, 1e-12f) && near(plan.jitterHalfWorld, jitter0, 1e-12f),
              "fit: Depth budget untouched by the thin fit");
    }
    // Visual fits: shift == visual, scales unchanged.
    {
        const auto in = mkIntent(8, 10, 0.8f, 0.5f, 0.21f, 0.5f);
        auto plan = brushexec::resolve(in, wppL, 8.0f, brushexec::kPi * 64.0f, 400, 0.01f, frameZ());
        const float s1 = plan.sigmaTransverseWorld;
        const float shift = brushexec::fitTransverseToInradius(plan, 8.0f);
        CHECK(near(shift, plan.visualTransverseLogicalPx, 1e-6f) &&
                  near(plan.sigmaTransverseWorld, s1, 1e-12f),
              "fit: fitting plan passes through unchanged");
    }
    // Sink/forward are Depth-budget fractions, dilution-clamped.
    CHECK(near(brushexec::glueSinkWorld(0.0f, 2.0f), 0.10f * 2.0f, 1e-6f), "sink: dilution 0");
    CHECK(near(brushexec::glueSinkWorld(1.0f, 2.0f), 2.0f, 1e-6f), "sink: dilution 1 == full budget");
    CHECK(near(brushexec::glueSinkWorld(0.5f, 2.0f), 0.55f * 2.0f, 1e-6f), "sink: dilution 0.5");
    CHECK(near(brushexec::glueSinkWorld(-1.0f, 2.0f), 0.10f * 2.0f, 1e-6f), "sink: clamped low");
    CHECK(near(brushexec::glueSinkWorld(2.0f, 2.0f), 2.0f, 1e-6f), "sink: clamped high");
    CHECK(near(brushexec::glueForwardWorld(0.0f, 3.0f), 3.0f, 1e-6f), "forward: dilution 0 full");
    CHECK(near(brushexec::glueForwardWorld(1.0f, 3.0f), 0.0f, 1e-6f), "forward: dilution 1 zero");
    CHECK(near(brushexec::glueForwardWorld(0.5f, 3.0f), 1.5f, 1e-6f), "forward: dilution 0.5 half");
}

int main() {
    testDepthInvariant();
    testHardnessNormalization();
    testFrameAndElongation();
    testCountAndCapCompensation();
    testTangentBoundSize50();
    testSpacing();
    testEdtTangent();
    testThinFitAndSink();

    if (g_fail == 0)
        std::printf("brush_executor_gate: PASS\n");
    return g_fail ? 1 : 0;
}
