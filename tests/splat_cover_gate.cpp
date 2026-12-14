// Splat coverage gate. Standalone: no Qt, no Vulkan. Measures 2D-mask
// coverage of the projected dab cloud using the REAL brush executor core
// (src/brush_executor.hpp) — not an inline re-implementation of the sizing:
//
//   * Glue path (deferred commit sampling): executor plan -> thin fit ->
//     eroded-EDT rejection sampling with the shared attempt budget and the
//     plan-driven widening retry -> per-sample EDT-tangent ellipses.
//   * Live path (camera-plane stamps): executor plan (dab-derived spacing,
//     cap 400) -> stamps along the path, disk-sampled centres, tangent
//     ellipses; coverage measured over the same stroke raster.
//
// Solid must cover thin / long / curved strokes in BOTH paths (the reported
// "Solid sometimes emits only part of the 2D stroke" bug: the old spherical
// visual radius 2.86*fill overshot the inradius, forcing shrink+ribbon
// sampling whose starved partial results were emitted silently). Points
// (and a manual low Fill/Density intent) must stay sparse. Deterministic.
//
// Raster px == logical px in this gate (devicePerLogical = 1).
//
// Pass criteria (exit 0).

#include "brush_executor.hpp"
#include "mask.hpp"
#include "splat_glue.hpp"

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

struct Pt { float x, y; };

static float distToSeg(float px, float py, Pt a, Pt b) {
    const float vx = b.x - a.x, vy = b.y - a.y;
    const float wx = px - a.x, wy = py - a.y;
    const float len2 = vx * vx + vy * vy;
    float t = len2 > 1e-12f ? (wx * vx + wy * vy) / len2 : 0.0f;
    t = std::max(0.0f, std::min(1.0f, t));
    const float dx = wx - t * vx, dy = wy - t * vy;
    return std::sqrt(dx * dx + dy * dy);
}

// Capsule raster (alpha=255) of a polyline stroke of radius `radiusPx`.
static std::vector<uint8_t> makeStrokeRaster(int w, int h, const std::vector<Pt> &path,
                                             float radiusPx) {
    std::vector<uint8_t> rgba(size_t(w) * size_t(h) * 4, 0);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            float d = 1e30f;
            for (size_t i = 1; i < path.size(); ++i)
                d = std::min(d, distToSeg(float(x), float(y), path[i - 1], path[i]));
            if (d <= radiusPx)
                rgba[(size_t(y) * size_t(w) + size_t(x)) * 4 + 3] = 255;
        }
    return rgba;
}

static toolintent::PaintIntent presetIntent(float hardness, int depth, float cov, float grain,
                                            float flow, int sizePx) {
    toolintent::PaintIntent in;
    in.sizePx = sizePx;
    in.depthPx = depth;
    in.rgba = toolintent::packRGBA(255, 0, 0, 255);
    in.hardness = hardness;
    in.coverage = cov;
    in.grain = grain;
    in.dabOpacity = flow;
    in.relief = 0.25f;
    return in;
}
// Recalibrated preset tuples (mirror of src/ui/context_panel.cpp).
static toolintent::PaintIntent pointsIntent(int sizePx) {
    return presetIntent(0.80f, 10, 0.50f, 0.21f, 0.50f, sizePx);
}
static toolintent::PaintIntent solidIntent(int sizePx) {
    return presetIntent(0.95f, 13, 0.90f, 0.70f, 1.00f, sizePx);
}

static void accumulateEllipse(std::vector<float> &acc, int w, int h, float cx, float cy,
                              float tangX, float tangY, float visualTang, float visualTrans,
                              float opacity) {
    const int R = int(std::ceil(std::max(visualTang, visualTrans)));
    const int x0 = std::max(0, int(std::floor(cx)) - R), x1 = std::min(w - 1, int(std::ceil(cx)) + R);
    const int y0 = std::max(0, int(std::floor(cy)) - R), y1 = std::min(h - 1, int(std::ceil(cy)) + R);
    const float tl = std::sqrt(tangX * tangX + tangY * tangY);
    float tx = 1.0f, ty = 0.0f;
    if (tl > 1e-9f) {
        tx = tangX / tl;
        ty = tangY / tl;
    }
    for (int y = y0; y <= y1; ++y)
        for (int x = x0; x <= x1; ++x) {
            const float dx = float(x) - cx, dy = float(y) - cy;
            const float along = dx * tx + dy * ty;
            const float across = -dx * ty + dy * tx;
            const float e = (along / std::max(visualTang, 1e-6f)) * (along / std::max(visualTang, 1e-6f)) +
                            (across / std::max(visualTrans, 1e-6f)) *
                                (across / std::max(visualTrans, 1e-6f));
            if (e <= 1.0f) {
                float &a = acc[size_t(y) * size_t(w) + size_t(x)];
                a = 1.0f - (1.0f - a) * (1.0f - opacity);
            }
        }
}

static float coverageOf(const std::vector<float> &acc, const std::vector<float> &edt) {
    int region = 0, covered = 0;
    for (size_t i = 0; i < edt.size(); ++i)
        if (edt[i] <= 0.0f) {
            ++region;
            if (acc[i] > 0.5f)
                ++covered;
        }
    return region > 0 ? float(covered) / float(region) : 0.0f;
}

struct SimResult { float coverage = 0; int requested = 0; int sampled = 0; bool degraded = false; };

// Glue/commit simulation: executor plan + thin fit + eroded sampling +
// widening retry + per-sample EDT tangent ellipses (mirrors commitSplatGlueStroke).
static SimResult simulateGlue(const std::vector<uint8_t> &rgba, int w, int h, int sizePx,
                              const toolintent::PaintIntent &intent, uint32_t seed) {
    SimResult out;
    const std::vector<float> edt = mask::signedDistanceField(rgba.data(), w, h, 0);
    splatglue::BBox bb;
    if (!splatglue::regionBBox(edt.data(), w, h, bb))
        return out;
    int areaPx = 0;
    float inradius = 0.0f;
    for (float v : edt)
        if (v <= 0.0f) {
            ++areaPx;
            inradius = std::max(inradius, -v);
        }
    const float footprintArea = brushexec::kPi * float(sizePx) * float(sizePx);
    int nCap = int(std::lround(float(splatcfg::kMaxSplatsPerStamp) * float(areaPx) / footprintArea));
    nCap = std::max(splatcfg::kMinSplatsPerStamp, nCap);
    const int cap = std::min(nCap, splatcfg::kMaxSplatsPerStroke);
    brushexec::Frame frame; // normal +Z, no tangent (per-sample tangents below)
    brushexec::DabPlan plan = brushexec::resolve(intent, 0.005f, float(sizePx), float(areaPx), cap,
                                                 0.01f, frame);
    out.requested = plan.splats;
    float shiftPx = brushexec::fitTransverseToInradius(plan, inradius);
    std::vector<float> edtShift;
    auto buildShifted = [&]() {
        edtShift.assign(edt.size(), 0.0f);
        int erodedPx = 0;
        for (size_t i = 0; i < edt.size(); ++i) {
            edtShift[i] = edt[i] + shiftPx;
            if (edtShift[i] <= 0.0f)
                ++erodedPx;
        }
        return erodedPx;
    };
    const float *edtSample = edt.data();
    int erodedPx = areaPx;
    if (shiftPx > 0.0f) {
        erodedPx = buildShifted();
        edtSample = edtShift.data();
    }
    const int nonce = (int(float(bb.x0) * 73.0f) * 131 + int(float(bb.y0) * 19.0f) * 17 + 7) ^
                      int(seed);
    const double bboxArea = double(bb.width()) * double(bb.height());
    std::vector<splatglue::Pt2> pts;
    splatglue::sampleRegion(edtSample, w, h, bb, plan.splats, nonce,
                            brushexec::samplingAttempts(plan.splats, erodedPx, bboxArea), pts, seed);
    for (int retry = 0; retry < 3 && shiftPx > 0.0f && int(pts.size()) < plan.splats; ++retry) {
        shiftPx *= 0.5f;
        brushexec::scaleInPlane(plan, 0.5f);
        pts.clear();
        erodedPx = buildShifted();
        edtSample = edtShift.data();
        splatglue::sampleRegion(edtSample, w, h, bb, plan.splats, nonce + 1 + retry,
                                brushexec::samplingAttempts(plan.splats, erodedPx, bboxArea), pts,
                                seed);
    }
    out.sampled = int(pts.size());
    out.degraded = out.sampled < out.requested || plan.degraded;

    std::vector<float> acc(size_t(w) * size_t(h), 0.0f);
    const int tangWin = std::max(4, std::min(20, sizePx));
    for (const auto &pt : pts) {
        float tang[2] = { 1.0f, 0.0f }, strength = 0.0f;
        const bool hasTang = brushexec::edtScreenTangent(edt.data(), w, h, pt.x, pt.y, tangWin,
                                                         tang, strength);
        brushexec::DabPlan dab = plan;
        brushexec::applyTangentialElongation(dab, hasTang, strength);
        accumulateEllipse(acc, w, h, pt.x, pt.y, tang[0], tang[1], dab.visualTangentLogicalPx,
                          dab.visualTransverseLogicalPx, dab.opacity);
    }
    out.coverage = coverageOf(acc, edt);
    return out;
}

// Live-stamp simulation: stamps along the polyline at the executor spacing,
// disk-sampled centres per stamp (mirrors emitSplatCloud + splatStamp).
static SimResult simulateLive(const std::vector<uint8_t> &rgba, int w, int h, int sizePx,
                              const std::vector<Pt> &path,
                              const toolintent::PaintIntent &intent, uint32_t seed) {
    SimResult out;
    const std::vector<float> edt = mask::signedDistanceField(rgba.data(), w, h, 0);
    std::vector<float> acc(size_t(w) * size_t(h), 0.0f);

    // Stamp positions along the path at the plan spacing (tangent strength 1
    // along the local segment direction; spacing itself is tangent-free).
    struct Stamp { Pt pos; Pt dir; };
    std::vector<Stamp> stamps;
    {
        brushexec::Frame f;
        f.tangent[0] = 1.0f;
        f.hasTangent = true;
        f.tangentStrength = 1.0f;
        const auto probe = brushexec::resolve(
            intent, 0.005f, float(sizePx), brushexec::kPi * float(sizePx) * float(sizePx),
            splatcfg::kMaxSplatsPerStamp, 0.01f, f);
        const float step = std::max(1.0f, probe.stampSpacingLogicalPx);
        float travelled = 0.0f;
        float nextAt = 0.0f;
        stamps.push_back({ path.front(), path.size() > 1 ? Pt{ path[1].x - path[0].x, path[1].y - path[0].y }
                                                        : Pt{ 1, 0 } });
        for (size_t i = 1; i < path.size(); ++i) {
            const Pt a = path[i - 1], b = path[i];
            const float segLen = std::sqrt((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y));
            const Pt dir{ segLen > 1e-9f ? (b.x - a.x) / segLen : 1.0f,
                          segLen > 1e-9f ? (b.y - a.y) / segLen : 0.0f };
            while (nextAt <= travelled + segLen && segLen > 0.0f) {
                const float t = (nextAt - travelled) / segLen;
                stamps.push_back({ Pt{ a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t }, dir });
                nextAt += step;
            }
            travelled += segLen;
        }
        stamps.push_back({ path.back(), stamps.empty() ? Pt{ 1, 0 } : stamps.back().dir });
    }

    int totalRequested = 0;
    for (size_t si = 0; si < stamps.size(); ++si) {
        const Stamp &st = stamps[si];
        brushexec::Frame f;
        f.tangent[0] = st.dir.x;
        f.tangent[1] = -st.dir.y; // screen Y-down -> model up
        f.hasTangent = true;
        f.tangentStrength = 1.0f;
        brushexec::DabPlan plan = brushexec::resolve(
            intent, 0.005f, float(sizePx), brushexec::kPi * float(sizePx) * float(sizePx),
            splatcfg::kMaxSplatsPerStamp, 0.01f, f);
        brushexec::fitTransverseToFootprint(plan, float(sizePx));
        out.requested = plan.splats;
        out.degraded = out.degraded || plan.degraded;
        totalRequested += plan.splats;
        const float sampleRad = std::max(0.0f, float(sizePx) - plan.visualTransverseLogicalPx);
        const int nonce = (int(st.pos.x * 73.0f) * 131 + int(st.pos.y * 19.0f) * 17 + 7) ^
                          int(seed) ^ int(si * 2654435761u);
        for (int s = 0; s < plan.splats; ++s) {
            const float u = splatglue::hash01(nonce + s * 131 + 1, s * 57 + 3);
            const float v = splatglue::hash01(nonce + s * 131 + 2, s * 57 + 5);
            const float rr = sampleRad * std::sqrt(u);
            const float th = float(2.0 * brushexec::kPi) * v;
            const float cx = st.pos.x + rr * std::cos(th);
            const float cy = st.pos.y + rr * std::sin(th);
            accumulateEllipse(acc, w, h, cx, cy, st.dir.x, st.dir.y, plan.visualTangentLogicalPx,
                              plan.visualTransverseLogicalPx, plan.opacity);
        }
    }
    out.sampled = totalRequested;
    out.coverage = coverageOf(acc, edt);
    return out;
}

int main() {
    const uint32_t seed = 0x1234567u;

    // Stroke geometries (raster px == logical px).
    const std::vector<Pt> thinPath = { { 20, 24 }, { 200, 24 } };
    const auto thinRaster = makeStrokeRaster(220, 48, thinPath, 8.0f);
    const std::vector<Pt> longPath = { { 20, 24 }, { 320, 24 } };
    const auto longRaster = makeStrokeRaster(340, 48, longPath, 8.0f);
    std::vector<Pt> curvePath;
    for (int i = 0; i <= 24; ++i) {
        const float a = float(i) / 24.0f;
        // J-curve: vertical drop then a horizontal sweep (quadratic-ish bend).
        const float x = 30.0f + 150.0f * a * a;
        const float y = 190.0f - 150.0f * a + 40.0f * std::sin(a * 3.14159265f);
        curvePath.push_back({ x, y });
    }
    const auto curveRaster = makeStrokeRaster(220, 220, curvePath, 8.0f);
    const std::vector<Pt> bigPath = { { 40, 80 }, { 340, 80 } };
    const auto bigRaster = makeStrokeRaster(380, 160, bigPath, 50.0f);

    std::printf("--- glue path: Solid coverage (thin / long / curved / size50) ---\n");
    {
        const auto r = simulateGlue(thinRaster, 220, 48, 8, solidIntent(8), seed);
        std::printf("    solid thin   cov=%.3f req=%d sampled=%d degraded=%d\n", r.coverage,
                    r.requested, r.sampled, int(r.degraded));
        CHECK(r.coverage >= 0.90f, "cover/glue: Solid thin stroke fully covered");
        CHECK(r.sampled == r.requested, "cover/glue: Solid thin sampling fills the plan (no starvation)");
    }
    {
        const auto r = simulateGlue(longRaster, 340, 48, 8, solidIntent(8), seed);
        std::printf("    solid long   cov=%.3f req=%d sampled=%d degraded=%d\n", r.coverage,
                    r.requested, r.sampled, int(r.degraded));
        CHECK(r.coverage >= 0.90f, "cover/glue: Solid long stroke fully covered");
        CHECK(r.sampled == r.requested, "cover/glue: Solid long sampling fills the plan");
    }
    {
        const auto r = simulateGlue(curveRaster, 220, 220, 8, solidIntent(8), seed);
        std::printf("    solid curved cov=%.3f req=%d sampled=%d degraded=%d\n", r.coverage,
                    r.requested, r.sampled, int(r.degraded));
        CHECK(r.coverage >= 0.85f, "cover/glue: Solid curved stroke covered (no joint holes)");
        CHECK(r.sampled == r.requested, "cover/glue: Solid curved sampling fills the plan");
    }
    {
        const auto r = simulateGlue(bigRaster, 380, 160, 50, solidIntent(50), seed);
        std::printf("    solid size50 cov=%.3f req=%d sampled=%d degraded=%d\n", r.coverage,
                    r.requested, r.sampled, int(r.degraded));
        CHECK(r.coverage >= 0.90f, "cover/glue: Solid size-50 long stroke covered under caps");
        CHECK(r.sampled == r.requested, "cover/glue: size-50 sampling fills the capped plan");
    }

    std::printf("--- live path: Solid coverage (thin / long / curved) ---\n");
    {
        const auto r = simulateLive(thinRaster, 220, 48, 8, thinPath, solidIntent(8), seed);
        std::printf("    solid thin   cov=%.3f perStamp=%d\n", r.coverage, r.requested);
        CHECK(r.coverage >= 0.85f, "cover/live: Solid thin stroke covered by stamps");
    }
    {
        const auto r = simulateLive(longRaster, 340, 48, 8, longPath, solidIntent(8), seed);
        std::printf("    solid long   cov=%.3f perStamp=%d\n", r.coverage, r.requested);
        CHECK(r.coverage >= 0.85f, "cover/live: Solid long stroke covered by stamps");
    }
    {
        const auto r = simulateLive(curveRaster, 220, 220, 8, curvePath, solidIntent(8), seed);
        std::printf("    solid curved cov=%.3f perStamp=%d\n", r.coverage, r.requested);
        CHECK(r.coverage >= 0.85f, "cover/live: Solid curved stroke covered (no joint holes)");
    }
    // Regression (Size 50 stray splats): bounded-tangent ellipses along a
    // long straight drag must still cover, now without 225px semi-major
    // streaks spiking out of the line (bound asserted in brush_executor_gate).
    {
        const auto r = simulateLive(bigRaster, 380, 160, 50, bigPath, solidIntent(50), seed);
        std::printf("    solid size50 cov=%.3f perStamp=%d degraded=%d\n", r.coverage, r.requested,
                    int(r.degraded));
        CHECK(r.coverage >= 0.85f, "cover/live: Solid size-50 long stroke covered by bounded dabs");
    }

    std::printf("--- Points stays sparse (glue + live), low manual intent sparse ---\n");
    float pointsGlueCov = 0.0f, solidGlueCov = 0.0f;
    {
        const auto r = simulateGlue(thinRaster, 220, 48, 8, pointsIntent(8), seed);
        pointsGlueCov = r.coverage;
        std::printf("    points glue  cov=%.3f req=%d sampled=%d\n", r.coverage, r.requested,
                    r.sampled);
        CHECK(r.coverage < 0.60f, "cover: Points glue coverage stays sparse");
        const auto s = simulateGlue(thinRaster, 220, 48, 8, solidIntent(8), seed);
        solidGlueCov = s.coverage;
        CHECK(pointsGlueCov < solidGlueCov - 0.25f, "cover: Points clearly sparser than Solid");
        const auto rl = simulateLive(thinRaster, 220, 48, 8, thinPath, pointsIntent(8), seed);
        std::printf("    points live  cov=%.3f perStamp=%d\n", rl.coverage, rl.requested);
        CHECK(rl.coverage < 0.85f, "cover: Points live coverage below Solid territory");
    }
    {
        auto low = presetIntent(0.70f, 8, 0.15f, 0.08f, 0.30f, 8);
        const auto r = simulateGlue(thinRaster, 220, 48, 8, low, seed);
        std::printf("    low manual   cov=%.3f req=%d sampled=%d\n", r.coverage, r.requested,
                    r.sampled);
        CHECK(r.coverage < 0.40f, "cover: low Fill/Density/Flow intent stays sparse");
    }

    std::printf("--- determinism ---\n");
    {
        const auto a = simulateGlue(thinRaster, 220, 48, 8, solidIntent(8), seed);
        const auto b = simulateGlue(thinRaster, 220, 48, 8, solidIntent(8), seed);
        CHECK(a.coverage == b.coverage && a.sampled == b.sampled,
              "cover: same seed -> identical glue simulation");
        const auto c = simulateLive(thinRaster, 220, 48, 8, thinPath, solidIntent(8), seed);
        const auto d = simulateLive(thinRaster, 220, 48, 8, thinPath, solidIntent(8), seed);
        CHECK(c.coverage == d.coverage, "cover: same seed -> identical live simulation");
    }

    std::printf(g_fail ? "splat_cover_gate: FAILED\n" : "splat_cover_gate: OK\n");
    return g_fail ? 1 : 0;
}
