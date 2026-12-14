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
// Shape metrics (brush-quality plan Task 1): coverage alone gave false
// confidence at Size 50 (Solid read ~0.999 coverage with a visibly distorted
// silhouette), so every simulation also records its dab placements and
// reports, per case:
//   * mean accumulated alpha over the ideal capsule (the preset look
//     baseline — recalibration must preserve it at reference Size 8);
//   * 2D silhouette deviation vs the ideal capsule: overshoot = farthest
//     alpha>0.5 silhouette pixel outside the capsule, undershoot = farthest
//     ideal-capsule pixel from the silhouette (via the silhouette SDF);
//   * orbit silhouette deviation (straight strokes only): the same cloud
//     projected into a side view (screen X = along stroke, vertical =
//     paint-normal depth) vs the ideal tube rectangle, with the analytic
//     oracle-slab frame choice per dab (nearest prism face: side wall when
//     the in-plane distance to the stroke edge is smaller than the distance
//     to the slab caps — the hypothesized orbit-spike mechanism, in
//     src/sdf_volume.hpp stampRegion). A shared-header EWA sanity check
//     (tests/ewa_ref.hpp, extracted from splat_project_gate) verifies the
//     projection axes against projectRef.
// Sparse presets (Points/Mist/Watercolor) are sparse by design: only their
// OVERSHOOT is budgeted (no stray splats outside the capsule at any preset);
// undershoot budgets apply to the dense Solid preset.
//
// Pass criteria (exit 0).

#include "brush_executor.hpp"
#include "ewa_ref.hpp"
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
static toolintent::PaintIntent presetIntentA(float hardness, int depth, float cov, float grain,
                                             float flow, int sizePx, int alpha) {
    toolintent::PaintIntent in = presetIntent(hardness, depth, cov, grain, flow, sizePx);
    in.rgba = toolintent::packRGBA(255, 0, 0, alpha);
    return in;
}
// Recalibrated preset tuples (mirror of src/ui/context_panel.cpp).
static toolintent::PaintIntent pointsIntent(int sizePx) {
    return presetIntent(0.80f, 10, 0.50f, 0.21f, 0.50f, sizePx);
}
static toolintent::PaintIntent mistIntent(int sizePx) {
    return presetIntentA(0.30f, 10, 0.35f, 0.51f, 0.35f, sizePx, 89);
}
static toolintent::PaintIntent watercolorIntent(int sizePx) {
    return presetIntentA(0.20f, 7, 0.60f, 0.67f, 0.25f, sizePx, 64);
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

// One emitted dab in gate/raster coordinates (logical px == raster px here),
// recorded by both simulations for the shape/orbit metrics. tangX/tangY is the
// screen-space tangent used for the 2D accumulation; jitterZ is the centre
// offset along the paint normal (logical px), visZ/jitterHalf its budget split.
struct DabRec {
    float cx = 0, cy = 0, tangX = 1, tangY = 0;
    float visTang = 0, visTrans = 0, visZ = 0, jitterZ = 0, jitterHalf = 0;
    float opacity = 0;
};

struct SimResult {
    float coverage = 0;
    int requested = 0;
    int sampled = 0;
    bool degraded = false;
    bool capCompensated = false;
    int uncapped = 0;
    float meanAlpha = 0;    // over the ideal capsule (edt<=0)
    float over2d = -1;      // px outside the capsule (silhouette)
    float under2d = -1;     // px from capsule interior to the silhouette
    float overOrbit = -1;   // px outside the ideal tube rectangle (straight only)
    float underOrbit = -1;  // px from the tube caps to the orbit silhouette (straight only)
    std::vector<DabRec> dabs;
};

// Simulation knobs for the Task-1 factorial (cap / elongation isolation).
// capOverride >= 0 replaces the default cap (0 = uncapped); elongate=false
// disables tangential elongation (no-tangent resolve / no per-sample growth).
struct SimOpts {
    int capOverride = -1;
    bool elongate = true;
};

static float distToPath(float px, float py, const std::vector<Pt> &path) {
    float d = 1e30f;
    for (size_t i = 1; i < path.size(); ++i)
        d = std::min(d, distToSeg(px, py, path[i - 1], path[i]));
    return d;
}

// 2D silhouette deviation of the accumulated cloud vs the ideal capsule
// (path dilated by radiusPx — the same set makeStrokeRaster builds).
static void shapeMetrics2d(const std::vector<float> &acc, const std::vector<float> &edt, int w,
                           int h, const std::vector<Pt> &path, float radiusPx,
                           float &meanAlpha, float &over2d, float &under2d) {
    double sum = 0.0;
    int region = 0;
    over2d = 0.0f;
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            const size_t i = size_t(y) * size_t(w) + size_t(x);
            if (edt[i] <= 0.0f) {
                sum += acc[i];
                ++region;
            }
            if (acc[i] > 0.5f) {
                const float over = distToPath(float(x), float(y), path) - radiusPx;
                if (over > over2d)
                    over2d = over;
            }
        }
    meanAlpha = region > 0 ? float(sum / double(region)) : 0.0f;
    // Undershoot: SDF of the silhouette (negative inside, positive outside ==
    // distance to the nearest silhouette pixel); the worst capsule pixel's
    // distance to the silhouette is the largest positive value over the capsule.
    std::vector<uint8_t> silh(size_t(w) * size_t(h) * 4, 0);
    for (size_t i = 0; i < acc.size(); ++i)
        if (acc[i] > 0.5f)
            silh[i * 4 + 3] = 255;
    const std::vector<float> sdf = mask::signedDistanceField(silh.data(), w, h, 0);
    under2d = 0.0f;
    for (size_t i = 0; i < edt.size(); ++i)
        if (edt[i] <= 0.0f && acc[i] <= 0.5f)
            under2d = std::max(under2d, std::min(sdf[i], 1e4f));
}

static void accumulateEllipseAxis(std::vector<float> &acc, int w, int h, float cx, float cy,
                                  float rx, float ry, float opacity) {
    const int R = int(std::ceil(std::max(rx, ry)));
    const int x0 = std::max(0, int(std::floor(cx)) - R), x1 = std::min(w - 1, int(std::ceil(cx)) + R);
    const int y0 = std::max(0, int(std::floor(cy)) - R), y1 = std::min(h - 1, int(std::ceil(cy)) + R);
    for (int y = y0; y <= y1; ++y)
        for (int x = x0; x <= x1; ++x) {
            const float ex = (float(x) - cx) / std::max(rx, 1e-6f);
            const float ey = (float(y) - cy) / std::max(ry, 1e-6f);
            if (ex * ex + ey * ey <= 1.0f) {
                float &a = acc[size_t(y) * size_t(w) + size_t(x)];
                a = 1.0f - (1.0f - a) * (1.0f - opacity);
            }
        }
}

// Orbit (side-view) silhouette metrics for a straight horizontal stroke: the
// cloud is accumulated in (along-stroke X, paint-normal Z) with each dab's
// frame chosen by the analytic prism nearest-face rule the hidden oracle slab
// (stampRegion) produces: side-wall normal (frame Z across the stroke, so the
// transverse axis lands along Z) when the centre's in-plane distance to the
// stroke edge is smaller than its distance to the slab caps; cap normal
// otherwise (vertical axis = visual sigma_z extent). Deviation is vs the
// ideal tube rectangle [pathX0-radius, pathX1+radius] x [-depth, depth].
static void orbitMetrics(const SimResult &res, const std::vector<float> &edt, int w, int h,
                         const std::vector<Pt> &path, float radiusPx, float depthTotalLogical,
                         float &overOrbit, float &underOrbit) {
    overOrbit = underOrbit = -1.0f;
    if (path.size() < 2)
        return;
    for (const Pt &p : path)
        if (std::fabs(p.y - path.front().y) > 1e-6f)
            return; // straight horizontal only
    const float depthTot = std::max(0.5f, depthTotalLogical);
    const float margin = 48.0f; // px beyond the tube on every side (spike headroom)
    const int H = int(std::ceil(2.0f * (depthTot + margin)));
    const float z0 = -depthTot - margin; // z of raster row 0 (row 0 = -depthTot-margin)
    std::vector<float> acc(size_t(w) * size_t(H), 0.0f);
    auto edtAt = [&](float x, float y) {
        const int ix = std::max(0, std::min(w - 1, int(std::lround(x))));
        const int iy = std::max(0, std::min(h - 1, int(std::lround(y))));
        return edt[size_t(iy) * size_t(w) + size_t(ix)];
    };
    for (const DabRec &d : res.dabs) {
        const float inradius = -edtAt(d.cx, d.cy); // >=0 inside the stroke
        const float dCap = depthTot - std::fabs(d.jitterZ);
        const bool sideWall = inradius >= 0.0f && inradius < dCap;
        const float vertAxis = sideWall ? d.visTrans : d.visZ;
        accumulateEllipseAxis(acc, w, H, d.cx, d.jitterZ - z0, std::max(d.visTang, 0.3f),
                              std::max(vertAxis, 0.3f), d.opacity);
    }
    const float rectX0 = path.front().x - radiusPx, rectX1 = path.back().x + radiusPx;
    const float rectZ0 = -depthTot, rectZ1 = depthTot;
    overOrbit = 0.0f;
    for (int row = 0; row < H; ++row) {
        const float z = z0 + float(row);
        for (int x = 0; x < w; ++x) {
            if (acc[size_t(row) * size_t(w) + size_t(x)] <= 0.5f)
                continue;
            const float dx = std::max({ rectX0 - float(x), 0.0f, float(x) - rectX1 });
            const float dz = std::max({ rectZ0 - z, 0.0f, z - rectZ1 });
            if (dx > 0.0f || dz > 0.0f)
                overOrbit = std::max(overOrbit, std::sqrt(dx * dx + dz * dz));
        }
    }
    // Undershoot at the tube caps over the mid-stroke columns (away from the
    // end caps, whose horizontal extent the overshoot term already covers).
    underOrbit = 0.0f;
    const int cx0 = int(std::ceil(rectX0 + radiusPx)), cx1 = int(std::floor(rectX1 - radiusPx));
    for (int x = std::max(0, cx0); x <= std::min(w - 1, cx1); ++x) {
        float zTop = -1e30f, zBot = 1e30f;
        for (int row = 0; row < H; ++row)
            if (acc[size_t(row) * size_t(w) + size_t(x)] > 0.5f) {
                const float z = z0 + float(row);
                zTop = std::max(zTop, z);
                zBot = std::min(zBot, z);
            }
        if (zTop < -1e29f) {
            underOrbit = std::max(underOrbit, depthTot + margin);
            continue;
        }
        underOrbit = std::max(underOrbit, std::max(depthTot - zTop, zBot + depthTot));
    }
}

// Sanity: the shared EWA reference (ewa_ref.hpp) projected at 90 degrees
// (camera looking along transverse Y, screen Y = paint-normal Z) reproduces
// the analytic orbit axes of a representative dab within the regularization
// tolerance, and maps centre (x,z) correctly.
static bool ewaOrbitSanity() {
    using namespace ewaref;
    const float wppL = 0.005f;
    const float visTang = 28.0f, visTrans = 15.0f, visZ = 6.5f; // logical px
    const float V = 2.9f;                                        // ~visualRadiusFactor
    const float scale[3] = { visTang * wppL / V, visTrans * wppL / V, visZ * wppL / V };
    const float quat[4] = { 0.0f, 0.0f, 0.0f, 1.0f }; // local (tang, trans, normal) == world (X, Y, Z)
    const float pos[3] = { 0.30f, 0.05f, 0.02f };     // x along stroke, y transverse, z paint-normal
    // View: x_v = x_w, y_v = z_w, z_v = -y_w - 3 (camera at y=-3 looking +Y).
    Mat4 view{};
    view.m[0] = 1.0f;  // row0 col0: x_v = x_w
    view.m[9] = 1.0f;  // row1 col2: y_v = z_w
    view.m[6] = -1.0f; // row2 col1: z_v = -y_w
    view.m[14] = -3.0f;
    const float viewport[2] = { 800.0f, 400.0f };
    const Mat4 mvp = mul(perspective(45.0f, 2.0f, 0.1f, 100.0f), view);
    const Projected p = projectRef(mvp, pos, scale, quat, viewport, 32, 25, 13);
    const float fPxPerWorld = (1.0f / std::tan(22.5f * 3.14159265358979323846f / 180.0f)) * 200.0f / 3.05f;
    const float pxPerLogical = fPxPerWorld * wppL;
    const float expectC[2] = { (pos[0] / 3.05f) * (1.0f / std::tan(22.5f * 3.14159265358979323846f / 180.0f)) * 200.0f + 400.0f,
                               (pos[2] / 3.05f) * (1.0f / std::tan(22.5f * 3.14159265358979323846f / 180.0f)) * 200.0f + 200.0f };
    if (std::fabs(p.s0[0] - expectC[0]) > 0.6f || std::fabs(p.s0[1] - expectC[1]) > 0.6f)
        return false;
    // Quad half-extents -> visual semi-axes (r_visual = r_quad * V/3), in px.
    const float axTang = p.r1 * V / 3.0f / pxPerLogical; // logical px along stroke
    const float axVert = p.r2 * V / 3.0f / pxPerLogical; // logical px along paint normal
    const float tolTang = 0.03f * visTang + 0.15f, tolVert = 0.12f * visZ + 0.35f;
    return std::fabs(axTang - visTang) <= tolTang && std::fabs(axVert - visZ) <= tolVert;
}

// Glue/commit simulation: executor plan + thin fit + eroded sampling +
// widening retry + per-sample EDT tangent ellipses (mirrors commitSplatGlueStroke).
static SimResult simulateGlue(const std::vector<uint8_t> &rgba, int w, int h, int sizePx,
                              const toolintent::PaintIntent &intent, uint32_t seed,
                              const std::vector<Pt> &path, const SimOpts &opts = SimOpts{}) {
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
    int cap = std::min(nCap, splatcfg::kMaxSplatsPerStroke);
    if (opts.capOverride >= 0)
        cap = opts.capOverride;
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
    out.capCompensated = plan.capCompensated;
    out.uncapped = plan.splatsUncapped;

    std::vector<float> acc(size_t(w) * size_t(h), 0.0f);
    const int tangWin = std::max(4, std::min(splatcfg::kEdtTangentWindowMaxPx, sizePx));
    const float wppL = 0.005f;
    for (size_t pi = 0; pi < pts.size(); ++pi) {
        const auto &pt = pts[pi];
        float tang[2] = { 1.0f, 0.0f }, strength = 0.0f;
        const bool hasTang = brushexec::edtScreenTangent(edt.data(), w, h, pt.x, pt.y, tangWin,
                                                         tang, strength);
        brushexec::DabPlan dab = plan;
        if (opts.elongate)
            brushexec::applyTangentialElongation(dab, hasTang, strength);
        accumulateEllipse(acc, w, h, pt.x, pt.y, tang[0], tang[1], dab.visualTangentLogicalPx,
                          dab.visualTransverseLogicalPx, dab.opacity);
        DabRec rec;
        rec.cx = pt.x; rec.cy = pt.y; rec.tangX = tang[0]; rec.tangY = tang[1];
        rec.visTang = dab.visualTangentLogicalPx;
        rec.visTrans = dab.visualTransverseLogicalPx;
        rec.visZ = dab.visualRadiusFactor * dab.sigmaNormalWorld / wppL;
        rec.jitterHalf = dab.jitterHalfWorld / wppL;
        rec.jitterZ = (splatglue::hash01(nonce + int(pi) * 131 + 3, int(pi) * 57 + 7) - 0.5f) *
                      2.0f * rec.jitterHalf;
        rec.opacity = dab.opacity;
        out.dabs.push_back(rec);
    }
    out.coverage = coverageOf(acc, edt);
    shapeMetrics2d(acc, edt, w, h, path, float(sizePx), out.meanAlpha, out.over2d, out.under2d);
    const float depthTot =
        splatcfg::halfThicknessWorld(intent.depthPx, wppL, 0.01f) / wppL;
    orbitMetrics(out, edt, w, h, path, float(sizePx), depthTot, out.overOrbit, out.underOrbit);
    return out;
}

// Live-stamp simulation: stamps along the polyline at the executor spacing,
// disk-sampled centres per stamp (mirrors emitSplatCloud + splatStamp).
static SimResult simulateLive(const std::vector<uint8_t> &rgba, int w, int h, int sizePx,
                              const std::vector<Pt> &path,
                              const toolintent::PaintIntent &intent, uint32_t seed,
                              const SimOpts &opts = SimOpts{}) {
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
        f.hasTangent = opts.elongate;
        f.tangentStrength = 1.0f;
        const int probeCap = opts.capOverride >= 0 ? opts.capOverride : splatcfg::kMaxSplatsPerStamp;
        const auto probe = brushexec::resolve(
            intent, 0.005f, float(sizePx), brushexec::kPi * float(sizePx) * float(sizePx),
            probeCap, 0.01f, f);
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
    const float wppL = 0.005f;
    const int stampCap = opts.capOverride >= 0 ? opts.capOverride : splatcfg::kMaxSplatsPerStamp;
    for (size_t si = 0; si < stamps.size(); ++si) {
        const Stamp &st = stamps[si];
        brushexec::Frame f;
        f.tangent[0] = st.dir.x;
        f.tangent[1] = -st.dir.y; // screen Y-down -> model up
        f.hasTangent = opts.elongate;
        f.tangentStrength = 1.0f;
        brushexec::DabPlan plan = brushexec::resolve(
            intent, 0.005f, float(sizePx), brushexec::kPi * float(sizePx) * float(sizePx),
            stampCap, 0.01f, f);
        brushexec::fitTransverseToFootprint(plan, float(sizePx));
        out.requested = plan.splats;
        out.degraded = out.degraded || plan.degraded;
        out.capCompensated = out.capCompensated || plan.capCompensated;
        out.uncapped = plan.splatsUncapped;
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
            DabRec rec;
            rec.cx = cx; rec.cy = cy; rec.tangX = st.dir.x; rec.tangY = st.dir.y;
            rec.visTang = plan.visualTangentLogicalPx;
            rec.visTrans = plan.visualTransverseLogicalPx;
            rec.visZ = plan.visualRadiusFactor * plan.sigmaNormalWorld / wppL;
            rec.jitterHalf = plan.jitterHalfWorld / wppL;
            rec.jitterZ = (splatglue::hash01(nonce + s * 131 + 3, s * 57 + 7) - 0.5f) *
                          2.0f * rec.jitterHalf;
            rec.opacity = plan.opacity;
            out.dabs.push_back(rec);
        }
    }
    out.sampled = totalRequested;
    out.coverage = coverageOf(acc, edt);
    shapeMetrics2d(acc, edt, w, h, path, float(sizePx), out.meanAlpha, out.over2d, out.under2d);
    const float depthTot =
        splatcfg::halfThicknessWorld(intent.depthPx, wppL, 0.01f) / wppL;
    orbitMetrics(out, edt, w, h, path, float(sizePx), depthTot, out.overOrbit, out.underOrbit);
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
    // Shape-metric rasters with full margins (the big raster above clips its
    // end caps, which would hide end overshoot). Straight paths are
    // horizontal so the orbit (side-view) metric applies.
    const std::vector<Pt> straight25Path = { { 45, 60 }, { 295, 60 } };
    const auto straight25Raster = makeStrokeRaster(340, 120, straight25Path, 25.0f);
    const std::vector<Pt> straight50Path = { { 60, 80 }, { 340, 80 } };
    const auto straight50Raster = makeStrokeRaster(400, 160, straight50Path, 50.0f);
    // Curved Size-50 stroke: quarter arc (radius 180px) turning 90 degrees.
    std::vector<Pt> curve50Path;
    for (int i = 0; i <= 24; ++i) {
        const float th = float(i) / 24.0f * 1.5707963f;
        curve50Path.push_back({ 80.0f + 180.0f * std::sin(th), 260.0f - 180.0f * std::cos(th) });
    }
    const auto curve50Raster = makeStrokeRaster(420, 320, curve50Path, 50.0f);

    std::printf("--- glue path: Solid coverage (thin / long / curved / size50) ---\n");
    {
        const auto r = simulateGlue(thinRaster, 220, 48, 8, solidIntent(8), seed, thinPath);
        std::printf("    solid thin   cov=%.3f req=%d sampled=%d degraded=%d\n", r.coverage,
                    r.requested, r.sampled, int(r.degraded));
        CHECK(r.coverage >= 0.90f, "cover/glue: Solid thin stroke fully covered");
        CHECK(r.sampled == r.requested, "cover/glue: Solid thin sampling fills the plan (no starvation)");
    }
    {
        const auto r = simulateGlue(longRaster, 340, 48, 8, solidIntent(8), seed, longPath);
        std::printf("    solid long   cov=%.3f req=%d sampled=%d degraded=%d\n", r.coverage,
                    r.requested, r.sampled, int(r.degraded));
        CHECK(r.coverage >= 0.90f, "cover/glue: Solid long stroke fully covered");
        CHECK(r.sampled == r.requested, "cover/glue: Solid long sampling fills the plan");
    }
    {
        const auto r = simulateGlue(curveRaster, 220, 220, 8, solidIntent(8), seed, curvePath);
        std::printf("    solid curved cov=%.3f req=%d sampled=%d degraded=%d\n", r.coverage,
                    r.requested, r.sampled, int(r.degraded));
        CHECK(r.coverage >= 0.85f, "cover/glue: Solid curved stroke covered (no joint holes)");
        CHECK(r.sampled == r.requested, "cover/glue: Solid curved sampling fills the plan");
    }
    {
        const auto r = simulateGlue(bigRaster, 380, 160, 50, solidIntent(50), seed, bigPath);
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
        const auto r = simulateGlue(thinRaster, 220, 48, 8, pointsIntent(8), seed, thinPath);
        pointsGlueCov = r.coverage;
        std::printf("    points glue  cov=%.3f req=%d sampled=%d\n", r.coverage, r.requested,
                    r.sampled);
        CHECK(r.coverage < 0.60f, "cover: Points glue coverage stays sparse");
        const auto s = simulateGlue(thinRaster, 220, 48, 8, solidIntent(8), seed, thinPath);
        solidGlueCov = s.coverage;
        CHECK(pointsGlueCov < solidGlueCov - 0.25f, "cover: Points clearly sparser than Solid");
        const auto rl = simulateLive(thinRaster, 220, 48, 8, thinPath, pointsIntent(8), seed);
        std::printf("    points live  cov=%.3f perStamp=%d\n", rl.coverage, rl.requested);
        CHECK(rl.coverage < 0.85f, "cover: Points live coverage below Solid territory");
    }
    {
        auto low = presetIntent(0.70f, 8, 0.15f, 0.08f, 0.30f, 8);
        const auto r = simulateGlue(thinRaster, 220, 48, 8, low, seed, thinPath);
        std::printf("    low manual   cov=%.3f req=%d sampled=%d\n", r.coverage, r.requested,
                    r.sampled);
        CHECK(r.coverage < 0.40f, "cover: low Fill/Density/Flow intent stays sparse");
    }

    std::printf("--- determinism ---\n");
    {
        const auto a = simulateGlue(thinRaster, 220, 48, 8, solidIntent(8), seed, thinPath);
        const auto b = simulateGlue(thinRaster, 220, 48, 8, solidIntent(8), seed, thinPath);
        CHECK(a.coverage == b.coverage && a.sampled == b.sampled,
              "cover: same seed -> identical glue simulation");
        const auto c = simulateLive(thinRaster, 220, 48, 8, thinPath, solidIntent(8), seed);
        const auto d = simulateLive(thinRaster, 220, 48, 8, thinPath, solidIntent(8), seed);
        CHECK(c.coverage == d.coverage, "cover: same seed -> identical live simulation");
    }

    // --- Shape metrics report (Task 1 baseline; budgets asserted below) ----
    auto report = [](const char *tag, const SimResult &r) {
        std::printf("    %-28s cov=%.3f meanA=%.3f over=%.1f under=%.1f orbOver=%.1f orbUnder=%.1f "
                    "req=%d unc=%d samp=%d capComp=%d degr=%d\n",
                    tag, r.coverage, r.meanAlpha, r.over2d, r.under2d, r.overOrbit, r.underOrbit,
                    r.requested, r.uncapped, r.sampled, int(r.capCompensated), int(r.degraded));
    };
    CHECK(ewaOrbitSanity(), "shape: ewa_ref projectRef reproduces analytic orbit axes at 90deg");

    std::printf("--- shape: per-preset Size-8 look baseline (glue + live, thin) ---\n");
    {
        const auto gp = simulateGlue(thinRaster, 220, 48, 8, pointsIntent(8), seed, thinPath);
        report("points8 glue", gp);
        const auto gm = simulateGlue(thinRaster, 220, 48, 8, mistIntent(8), seed, thinPath);
        report("mist8 glue", gm);
        const auto gw = simulateGlue(thinRaster, 220, 48, 8, watercolorIntent(8), seed, thinPath);
        report("watercolor8 glue", gw);
        const auto gs = simulateGlue(thinRaster, 220, 48, 8, solidIntent(8), seed, thinPath);
        report("solid8 glue", gs);
        const auto lp = simulateLive(thinRaster, 220, 48, 8, thinPath, pointsIntent(8), seed);
        report("points8 live", lp);
        const auto lm = simulateLive(thinRaster, 220, 48, 8, thinPath, mistIntent(8), seed);
        report("mist8 live", lm);
        const auto lw = simulateLive(thinRaster, 220, 48, 8, thinPath, watercolorIntent(8), seed);
        report("watercolor8 live", lw);
        const auto ls = simulateLive(thinRaster, 220, 48, 8, thinPath, solidIntent(8), seed);
        report("solid8 live", ls);
        // No stray splats outside the capsule for ANY preset (sparse presets
        // are budgeted on overshoot only; their undershoot is by design).
        // Budgets from the Task-1 baseline (pre-fix) vs post-fix measurements:
        // glue overshoot was already small at Size 8 (erosion + coherence);
        // live Solid overshoot was 6px at Size 8 (tangent bound 12px minus
        // transverse 5.6px at the first stamp) and is UNCHANGED by design —
        // below the absolute caps the executor is byte-identical at Size 8.
        CHECK(gp.over2d <= 3.0f && gm.over2d <= 3.0f && gw.over2d <= 3.0f && gs.over2d <= 3.0f,
              "shape: Size-8 glue overshoot <= 3px for all presets");
        CHECK(lp.over2d <= 3.0f && lm.over2d <= 3.0f && lw.over2d <= 3.0f,
              "shape: Size-8 live overshoot <= 3px for sparse presets");
        CHECK(ls.over2d <= 7.0f,
              "shape: Size-8 live Solid overshoot <= 7px (reference tangent bound, unchanged)");
        // Look-regression baseline (Task 4 criterion): mean accumulated alpha
        // at reference Size 8 must match the pre-reformulation values. The
        // bounded-lambda cap (16) sits above every sparse preset's Size-8
        // area term, and Solid saturates, so the tuples need no recalibration.
        CHECK(std::fabs(gp.meanAlpha - 0.419f) <= 0.02f && std::fabs(gm.meanAlpha - 0.366f) <= 0.02f &&
                  std::fabs(gw.meanAlpha - 0.563f) <= 0.02f && gs.meanAlpha >= 0.98f,
              "shape: Size-8 glue mean alpha preserved per preset (no recalibration needed)");
        CHECK(std::fabs(lp.meanAlpha - 0.689f) <= 0.03f && std::fabs(lm.meanAlpha - 0.538f) <= 0.03f &&
                  std::fabs(lw.meanAlpha - 0.682f) <= 0.03f && std::fabs(ls.meanAlpha - 0.889f) <= 0.03f,
              "shape: Size-8 live mean alpha preserved per preset");
    }

    std::printf("--- shape: Solid Size sweep + cap/elongation isolation (straight) ---\n");
    {
        struct Case { const char *tag; int size; const std::vector<uint8_t> *raster; int w, h; const std::vector<Pt> *path; };
        const Case cases[] = {
            { "size8", 8, &thinRaster, 220, 48, &thinPath },
            { "size25", 25, &straight25Raster, 340, 120, &straight25Path },
            { "size50", 50, &straight50Raster, 400, 160, &straight50Path },
        };
        for (const Case &c : cases) {
            char buf[64];
            std::snprintf(buf, sizeof(buf), "solid%s glue", c.tag);
            const auto g = simulateGlue(*c.raster, c.w, c.h, c.size, solidIntent(c.size), seed, *c.path);
            report(buf, g);
            std::snprintf(buf, sizeof(buf), "solid%s live", c.tag);
            const auto l = simulateLive(*c.raster, c.w, c.h, c.size, *c.path, solidIntent(c.size), seed);
            report(buf, l);
            std::snprintf(buf, sizeof(buf), "solid%s glue nocap", c.tag);
            const auto gnc = simulateGlue(*c.raster, c.w, c.h, c.size, solidIntent(c.size), seed, *c.path, SimOpts{ 0, true });
            report(buf, gnc);
            std::snprintf(buf, sizeof(buf), "solid%s glue noelong", c.tag);
            const auto gne = simulateGlue(*c.raster, c.w, c.h, c.size, solidIntent(c.size), seed, *c.path, SimOpts{ -1, false });
            report(buf, gne);
            std::snprintf(buf, sizeof(buf), "solid%s live nocap", c.tag);
            const auto lnc = simulateLive(*c.raster, c.w, c.h, c.size, *c.path, solidIntent(c.size), seed, SimOpts{ 0, true });
            report(buf, lnc);
            std::snprintf(buf, sizeof(buf), "solid%s live noelong", c.tag);
            const auto lne = simulateLive(*c.raster, c.w, c.h, c.size, *c.path, solidIntent(c.size), seed, SimOpts{ -1, false });
            report(buf, lne);
            // Budgets (Task-1 baseline -> post-fix; see ARCH §5.1): overshoot
            // was 15-33px at Size 50/25 driven by elongation (nocap == capped,
            // noelong == 0); undershoot was ~1px only because the legacy
            // unbounded layer count saturated every edge. Bounded lambda
            // trades a few px of edge scallop for bounded counts — the
            // budgets below sit just above the post-fix measurements.
            const float overG = c.size == 8 ? 3.0f : (c.size == 25 ? 4.0f : 3.0f);
            const float overL = c.size == 8 ? 7.0f : (c.size == 25 ? 8.0f : 6.0f);
            const float underG = c.size == 8 ? 3.0f : (c.size == 25 ? 5.0f : 7.0f);
            const float underL = c.size == 8 ? 3.0f : (c.size == 25 ? 5.0f : 8.0f);
            const float orbOverG = c.size == 8 ? 2.0f : (c.size == 25 ? 3.0f : 2.0f);
            const float orbOverL = c.size == 8 ? 7.0f : (c.size == 25 ? 8.0f : 6.0f);
            CHECK(g.over2d <= overG && l.over2d <= overL, "shape: Solid straight 2D overshoot within budget");
            CHECK(g.under2d <= underG && l.under2d <= underL, "shape: Solid straight 2D undershoot within budget");
            CHECK(g.overOrbit <= orbOverG && l.overOrbit <= orbOverL, "shape: Solid straight orbit overshoot within budget");
            CHECK(g.underOrbit <= 5.0f && l.underOrbit <= 5.0f, "shape: Solid straight orbit undershoot <= 5px");
            CHECK(!g.degraded && !l.degraded && !g.capCompensated && !l.capCompensated,
                  "shape: Solid straight never cap-compensated/degraded (caps are a safety path)");
            CHECK(gnc.requested == g.requested && lnc.requested == l.requested,
                  "shape: uncapped counts == capped counts (safety caps never bind for Solid)");
        }
    }

    std::printf("--- shape: Fill sweep at Size 50 (Solid sliders, glue) ---\n");
    {
        for (float grain : { 0.08f, 0.35f, 0.70f }) {
            auto in = solidIntent(50);
            in.grain = grain;
            char buf[64];
            std::snprintf(buf, sizeof(buf), "fill%.2f glue", grain);
            const auto fg = simulateGlue(straight50Raster, 400, 160, 50, in, seed, straight50Path);
            report(buf, fg);
            std::snprintf(buf, sizeof(buf), "fill%.2f live", grain);
            const auto fl = simulateLive(straight50Raster, 400, 160, 50, straight50Path, in, seed);
            report(buf, fl);
            CHECK(fg.over2d <= 7.0f && fl.over2d <= 7.0f && fg.under2d <= 9.0f && fl.under2d <= 9.0f,
                  "shape: Size-50 Fill sweep overshoot/undershoot within budget");
        }
    }

    std::printf("--- shape: curved strokes (Solid) ---\n");
    {
        const auto c8g = simulateGlue(curveRaster, 220, 220, 8, solidIntent(8), seed, curvePath);
        report("solid8 curved glue", c8g);
        const auto c50g = simulateGlue(curve50Raster, 420, 320, 50, solidIntent(50), seed, curve50Path);
        report("solid50 curved glue", c50g);
        const auto c50l = simulateLive(curve50Raster, 420, 320, 50, curve50Path, solidIntent(50), seed);
        report("solid50 curved live", c50l);
        // Baseline (pre-fix): curved Size-50 overshoot was 21px (glue) / 33px
        // (live) — the worst shape distortion measured. Post-fix <= ~5px.
        CHECK(c8g.over2d <= 3.0f && c8g.under2d <= 3.0f, "shape: curved Size-8 glue within budget");
        CHECK(c50g.over2d <= 3.0f && c50g.under2d <= 9.0f, "shape: curved Size-50 glue within budget");
        CHECK(c50l.over2d <= 6.0f && c50l.under2d <= 10.0f, "shape: curved Size-50 live within budget");
        CHECK(!c50g.degraded && !c50l.degraded && !c50g.capCompensated && !c50l.capCompensated,
              "shape: curved Size-50 never cap-compensated/degraded");
    }

    std::printf("--- shape: orbit at low Depth (Solid Size 50, Depth 2 vs 13) ---\n");
    {
        auto shallow = solidIntent(50);
        shallow.depthPx = 2;
        const auto dg = simulateGlue(straight50Raster, 400, 160, 50, shallow, seed, straight50Path);
        report("solid50 d2 glue", dg);
        const auto dl = simulateLive(straight50Raster, 400, 160, 50, straight50Path, shallow, seed);
        report("solid50 d2 live", dl);
        CHECK(dg.overOrbit <= 3.0f && dl.overOrbit <= 6.0f, "shape: Depth-2 orbit overshoot within budget");
        CHECK(dg.underOrbit <= 3.0f && dl.underOrbit <= 3.0f, "shape: Depth-2 orbit undershoot <= 3px");
    }

    std::printf("--- shape: all presets at Size 50 (glue, overshoot budget) ---\n");
    {
        const auto gp = simulateGlue(straight50Raster, 400, 160, 50, pointsIntent(50), seed, straight50Path);
        report("points50 glue", gp);
        const auto gm = simulateGlue(straight50Raster, 400, 160, 50, mistIntent(50), seed, straight50Path);
        report("mist50 glue", gm);
        const auto gw = simulateGlue(straight50Raster, 400, 160, 50, watercolorIntent(50), seed, straight50Path);
        report("watercolor50 glue", gw);
        const auto gs = simulateGlue(straight50Raster, 400, 160, 50, solidIntent(50), seed, straight50Path);
        report("solid50 glue", gs);
        CHECK(gp.over2d <= 3.0f && gm.over2d <= 3.0f && gw.over2d <= 3.0f && gs.over2d <= 3.0f,
              "shape: Size-50 glue overshoot <= 3px for all presets (no stray splats)");
        CHECK(!gp.capCompensated && !gm.capCompensated && !gw.capCompensated && !gs.capCompensated &&
                  !gp.degraded && !gm.degraded && !gw.degraded && !gs.degraded,
              "shape: no preset at Size 50 is cap-compensated/degraded (straight glue)");
    }

    std::printf(g_fail ? "splat_cover_gate: FAILED\n" : "splat_cover_gate: OK\n");
    return g_fail ? 1 : 0;
}
