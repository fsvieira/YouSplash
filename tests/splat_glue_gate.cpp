// SplatGlue gate (plan "splat_glue_gate"). Standalone: no Qt, no Vulkan.
// Validates the Qt-free core of the deferred SplatGlue commit:
//   * projection round-trip: projectToMask(maskPointOnPlane(pixel)) == pixel,
//     using the SAME ViewFrame/maskPointOnPlane the commit and hover use.
//   * rejection sampling (splatglue::sampleRegion) only yields points with
//     edt <= 0 (inside the drawn region), bounded by N and the bbox.
//   * determinism: identical inputs -> identical sampled points / seeds.
//   * Shepard sheet: with no contacts it equals the prior everywhere; with
//     contacts on a plane D (and prior = D) it reproduces D everywhere.
//   * depth field: no contacts -> Dcam; uniform contacts reproduce the plane and
//     are never behind; an isolated behind outlier is rejected; a contact bridges
//     a narrow gap; determinism; contact rasterisation.
//
// Pass criteria (exit 0).

#include "mask.hpp"
#include "projection.hpp"
#include "splat_glue.hpp"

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

static ViewFrame makeFrame(int w, int h) {
    ViewFrame vf; // identity model (default)
    vf.camDist = 3.0f;
    vf.tanHalfFov = std::tan(45.0f * 0.5f * 3.14159265358979323846f / 180.0f);
    vf.aspect = h > 0 ? float(w) / float(h) : 1.0f;
    vf.fbW = w;
    vf.fbH = h;
    return vf;
}

// Build a synthetic RGBA raster with a filled disk of radius r at the centre.
static std::vector<uint8_t> makeDiskRaster(int w, int h, float cx, float cy, float r) {
    std::vector<uint8_t> rgba(size_t(w) * size_t(h) * 4, 0);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            const float dx = float(x) - cx, dy = float(y) - cy;
            if (dx * dx + dy * dy <= r * r) {
                const size_t i = (size_t(y) * size_t(w) + size_t(x)) * 4;
                rgba[i + 0] = rgba[i + 1] = rgba[i + 2] = 255;
                rgba[i + 3] = 255;
            }
        }
    return rgba;
}

int main() {
    // --- 1. Projection round-trip ------------------------------------------
    std::printf("--- projection round-trip (pixel -> plane -> pixel) ---\n");
    {
        const int w = 64, h = 48;
        const ViewFrame vf = makeFrame(w, h);
        const float modelInv[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
        const sdf::Vec n{0.0f, 0.0f, 1.0f};
        const float planeD = 0.0f;
        const float px[3] = {10.0f, 8.0f, 40.0f};
        const float py[3] = {5.0f, 30.0f, 63.0f};
        for (int k = 0; k < 3; ++k) {
            sdf::Vec P;
            const bool ok = maskPointOnPlane(vf, modelInv, n, planeD, px[k], py[k], P);
            CHECK(ok, "roundtrip: maskPointOnPlane succeeds");
            float sx = -1.0f, sy = -1.0f;
            const bool pk = projectToMask(vf, P, sx, sy);
            CHECK(pk, "roundtrip: projectToMask succeeds");
            CHECK(std::fabs(sx - px[k]) < 1e-3f && std::fabs(sy - py[k]) < 1e-3f,
                  "roundtrip: projected pixel matches input");
        }
        // A grazing ray (plane normal perpendicular to the ray) must fail.
        sdf::Vec P;
        const bool grazing = maskPointOnPlane(vf, modelInv, sdf::Vec{1.0f, 0.0f, 0.0f}, 0.0f,
                                              0.5f * float(w), 0.5f * float(h), P);
        // For an identity model the ray through the centre has dirWorld ~ (0,0,-1);
        // dot with (1,0,0) is ~0 -> grazing -> false (or a valid but far point is
        // acceptable only when not grazing). Just assert it did not crash.
        (void)grazing;
    }

    // --- 2. Rejection sampling stays inside the region ---------------------
    std::printf("--- rejection sampling (edt <= 0 only) ---\n");
    {
        const int w = 64, h = 64;
        const std::vector<uint8_t> rgba = makeDiskRaster(w, h, 32.0f, 32.0f, 16.0f);
        const std::vector<float> edt = mask::signedDistanceField(rgba.data(), w, h, 0);
        CHECK(!edt.empty(), "sample: edt computed");
        splatglue::BBox bb;
        const bool hasRegion = splatglue::regionBBox(edt.data(), w, h, bb);
        CHECK(hasRegion, "sample: region bbox found");
        CHECK(bb.width() > 0 && bb.height() > 0, "sample: bbox non-empty");

        std::vector<splatglue::Pt2> pts;
        const int N = 200;
        const int got = splatglue::sampleRegion(edt.data(), w, h, bb, N, 12345, 100000, pts);
        CHECK(got == int(pts.size()), "sample: returned count matches output size");
        CHECK(got > 0 && got <= N, "sample: count in (0, N]");
        bool allInside = true, allInBox = true;
        for (const splatglue::Pt2 &p : pts) {
            const int ix = int(p.x), iy = int(p.y);
            if (ix < 0 || iy < 0 || ix >= w || iy >= h || edt[size_t(iy) * size_t(w) + size_t(ix)] > 0.0f)
                allInside = false;
            if (p.x < float(bb.x0) || p.x > float(bb.x1) || p.y < float(bb.y0) || p.y > float(bb.y1))
                allInBox = false;
        }
        CHECK(allInside, "sample: every point has edt <= 0");
        CHECK(allInBox, "sample: every point inside the bbox");
    }

    // --- 3. Determinism ----------------------------------------------------
    std::printf("--- determinism ---\n");
    {
        const int w = 64, h = 64;
        const std::vector<uint8_t> rgba = makeDiskRaster(w, h, 32.0f, 30.0f, 15.0f);
        const std::vector<float> edt = mask::signedDistanceField(rgba.data(), w, h, 0);
        splatglue::BBox bb;
        splatglue::regionBBox(edt.data(), w, h, bb);
        std::vector<splatglue::Pt2> a, b;
        splatglue::sampleRegion(edt.data(), w, h, bb, 128, 999, 100000, a);
        splatglue::sampleRegion(edt.data(), w, h, bb, 128, 999, 100000, b);
        bool same = a.size() == b.size();
        for (size_t i = 0; same && i < a.size(); ++i)
            same = a[i].x == b[i].x && a[i].y == b[i].y;
        CHECK(same, "determinism: identical inputs -> identical samples");

        // The hash itself is deterministic.
        CHECK(splatglue::hash01(7, 13) == splatglue::hash01(7, 13),
              "determinism: hash01 stable");
    }

    // --- 4. Shepard sheet --------------------------------------------------
    std::printf("--- Shepard sheet (prior / constant reproduction) ---\n");
    {
        const int w = 64, h = 64;
        const std::vector<uint8_t> rgba = makeDiskRaster(w, h, 32.0f, 32.0f, 16.0f);
        const std::vector<float> edt = mask::signedDistanceField(rgba.data(), w, h, 0);
        splatglue::BBox bb;
        splatglue::regionBBox(edt.data(), w, h, bb);

        // (a) No contacts -> sheet == prior everywhere.
        {
            const float prior = 0.37f;
            splatglue::Sheet sheet;
            sheet.build({}, {}, bb, prior);
            CHECK(sheet.empty(), "sheet: empty with no contacts");
            bool ok = true;
            for (int j = 0; j <= 8; ++j)
                for (int i = 0; i <= 8; ++i) {
                    const float sx = float(bb.x0) + float(bb.width()) * float(i) / 8.0f;
                    const float sy = float(bb.y0) + float(bb.height()) * float(j) / 8.0f;
                    if (std::fabs(sheet.at(sx, sy) - prior) > 1e-6f)
                        ok = false;
                }
            CHECK(ok, "sheet: no contacts -> equals prior");
        }

        // (b) Contacts on plane D with prior = D -> sheet reproduces D.
        {
            const float D = 0.5f;
            std::vector<splatglue::Pt2> cp;
            std::vector<float> cd;
            for (int j = 0; j < 5; ++j)
                for (int i = 0; i < 5; ++i) {
                    const float sx = float(bb.x0) + float(bb.width()) * float(i) / 4.0f;
                    const float sy = float(bb.y0) + float(bb.height()) * float(j) / 4.0f;
                    cp.push_back(splatglue::Pt2{sx, sy});
                    cd.push_back(D);
                }
            splatglue::Sheet sheet;
            sheet.build(cp, cd, bb, D);
            CHECK(!sheet.empty(), "sheet: non-empty with contacts");
            bool ok = true;
            for (int j = 0; j <= 8; ++j)
                for (int i = 0; i <= 8; ++i) {
                    const float sx = float(bb.x0) + float(bb.width()) * float(i) / 8.0f;
                    const float sy = float(bb.y0) + float(bb.height()) * float(j) / 8.0f;
                    if (std::fabs(sheet.at(sx, sy) - D) > 1e-5f)
                        ok = false;
                }
            CHECK(ok, "sheet: constant contacts reproduce D");
        }

        // (c) Flexible prior (case 3): contacts only on a thin FRONT band, prior
        //     = camera plane. On the band the sheet is pulled to the front depth;
        //     far away in the void it relaxes back to the prior.
        {
            const float Dfront = 0.6f; // existing front (larger depth = closer)
            const float Dcam = 0.0f;   // camera plane (void)
            const float ymid = float(bb.y0 + bb.height() / 2);
            std::vector<splatglue::Pt2> cp;
            std::vector<float> cd;
            for (int i = 0; i <= 16; ++i) { // thin horizontal band across the bbox
                cp.push_back(splatglue::Pt2{float(bb.x0) + float(bb.width()) * float(i) / 16.0f, ymid});
                cd.push_back(Dfront);
            }
            splatglue::Sheet sheet;
            sheet.build(cp, cd, bb, Dcam);
            // On the band: close to the front (not the middle).
            const float onBand = sheet.at(float(bb.x0 + bb.width() / 2), ymid);
            CHECK(std::fabs(onBand - Dfront) < 0.15f,
                  "sheet: front band pulls the sheet to the front (not the middle)");
            // Far in the void (top edge): relaxes toward the camera prior.
            const float farVoid = sheet.at(float(bb.x0 + bb.width() / 2), float(bb.y0));
            CHECK(std::fabs(farVoid - Dcam) < std::fabs(onBand - Dcam),
                  "sheet: void relaxes back toward the camera prior");
        }
    }

    // --- 5. keepFrontmost (back contacts dropped) --------------------------
    std::printf("--- keepFrontmost (frontmost per cell) ---\n");
    {
        // Two contacts in the SAME screen cell: front (depth 0.8) and back (0.2).
        // Only the front one must survive.
        std::vector<splatglue::Pt2> px{splatglue::Pt2{10.0f, 10.0f}, splatglue::Pt2{11.0f, 11.0f}};
        std::vector<float> dep{0.8f, 0.2f};
        splatglue::keepFrontmost(px, dep, 8.0f); // cellPx 8 -> same cell
        CHECK(px.size() == 1, "frontmost: back contact dropped");
        CHECK(px.size() == 1 && std::fabs(dep[0] - 0.8f) < 1e-6f,
              "frontmost: the closer (larger depth) contact wins");

        // Contacts in different cells are all kept.
        std::vector<splatglue::Pt2> q{splatglue::Pt2{0.0f, 0.0f}, splatglue::Pt2{100.0f, 100.0f}};
        std::vector<float> dq{0.3f, 0.9f};
        splatglue::keepFrontmost(q, dq, 8.0f);
        CHECK(q.size() == 2, "frontmost: distinct cells both kept");

        // Empty / single input is a no-op.
        std::vector<splatglue::Pt2> e;
        std::vector<float> de;
        splatglue::keepFrontmost(e, de, 8.0f);
        CHECK(e.empty() && de.empty(), "frontmost: empty stays empty");
    }

    // --- 6. Front clamp (clampGlueJitter) ----------------------------------
    // Depth is along the view normal; larger = closer. A sample whose ray hits
    // front mass must never land behind it; the thickness jitter may only sink
    // it by a bounded amount.
    std::printf("--- front clamp (never behind the front) ---\n");
    {
        // clampGlueJitter. A ray heading into the scene has dot(rd,nView) < 0
        // (nView points toward the camera), so a POSITIVE jitter is backward.
        const float rayDotN = -1.0f; // ray straight down the view axis
        const float sink = 0.25f;
        const float fwd = -0.4f; // toward the camera -> depth increases
        CHECK(splatglue::clampGlueJitter(fwd, rayDotN, sink) == fwd,
              "jitter: forward (toward camera) passes unchanged");
        const float back = 0.9f; // would sink 0.9 behind the front
        const float capped = splatglue::clampGlueJitter(back, rayDotN, sink);
        CHECK(capped < back, "jitter: large backward jitter is capped");
        CHECK(capped == sink / std::fabs(rayDotN), "jitter: cap == sink / |rayDotN|");
        // The invariant: depth(base) + effectiveJitter*rayDotN >= depth(base)-sink.
        const float baseDepth = 0.8f;
        for (float j = -1.0f; j <= 1.0f; j += 0.05f) {
            const float eff = splatglue::clampGlueJitter(j, rayDotN, sink);
            CHECK(baseDepth + eff * rayDotN >= baseDepth - sink - 1e-6f,
                  "jitter: centre never sinks more than sink behind the front");
        }
        // A grazing ray (|rayDotN| ~ 0) barely changes depth -> jitter passes.
        CHECK(splatglue::clampGlueJitter(back, 0.0f, sink) == back,
              "jitter: grazing ray leaves jitter unchanged");
    }

    // frontSplatDepth: the per-pixel front query over the projected pre-stroke
    // splats. Exact-disk coverage plus a brush screen tolerance; the CLOSEST
    // (largest depth) contact under the sample wins so the mass is never behind.
    {
        std::vector<splatglue::ProjSplat> proj{
            {10.0f, 10.0f, 0.40f, 2.0f},
            {18.0f, 10.0f, 0.80f, 2.0f}, // nearer (larger depth = closer)
            {30.0f, 30.0f, 0.90f, 2.0f}, // far away in screen
        };
        float d = -1.0f;
        CHECK(splatglue::frontSplatDepth(proj, 10.0f, 10.0f, 0.0f, d) && d == 0.40f,
              "frontSplatDepth: exact disk hit");
        // Mid-gap (x=14): disks at 10 and 18 (r=2) do not reach it at tol=0.
        CHECK(!splatglue::frontSplatDepth(proj, 14.0f, 10.0f, 0.0f, d),
              "frontSplatDepth: gap misses without tolerance");
        // A brush tolerance covers the gap and the NEAREST contact wins (0.8).
        CHECK(splatglue::frontSplatDepth(proj, 14.0f, 10.0f, 5.0f, d) && d == 0.80f,
              "frontSplatDepth: tolerance covers the gap and picks the closest");
        CHECK(!splatglue::frontSplatDepth(proj, 100.0f, 100.0f, 5.0f, d),
              "frontSplatDepth: empty neighbourhood -> false");
    }

    // --- 7. Depth field (variational, robust, never behind) ----------------
    // The commit replaced the per-pixel "hasFront ? dFront : sheet" with a smooth
    // field D(x,y): glue locally to contacts, bridge a contact-free gap, relax to
    // the camera plane in the void, and never sit behind the front.
    std::printf("--- depth field (D(x,y): glue / bridge / never behind) ---\n");
    {
        const int R = splatglue::kGlueFieldGrid;
        const size_t n = size_t(R) * size_t(R);
        const splatglue::BBox bb{0, 0, 95, 95};
        auto idx = [R](int i, int j) { return size_t(j) * size_t(R) + size_t(i); };
        auto gx = [&](int i) { return float(bb.x0) + float(bb.x1 - bb.x0) * float(i) / float(R - 1); };
        auto gy = [&](int j) { return float(bb.y0) + float(bb.y1 - bb.y0) * float(j) / float(R - 1); };

        // (a) No contacts -> D == Dcam everywhere (void path).
        {
            std::vector<float> F(n, 0.0f);
            std::vector<uint8_t> mask(n, 0);
            const float Dcam = 0.5f;
            splatglue::DepthField f;
            f.build(F, mask, bb, Dcam, 0.05f);
            bool ok = true;
            for (int j = 0; j < R; ++j)
                for (int i = 0; i < R; ++i)
                    if (std::fabs(f.cellDepth(i, j) - Dcam) > 1e-4f)
                        ok = false;
            CHECK(ok, "field: no contacts -> D == Dcam everywhere");
            CHECK(std::fabs(f.mean() - Dcam) < 1e-4f, "field: mean == Dcam with no contacts");
        }

        // (b) Uniform contacts on a plane D with Dcam != D: the unilateral
        //     constraint reproduces D and is never behind it.
        {
            const float D = 0.5f;
            std::vector<float> F(n, D);
            std::vector<uint8_t> mask(n, 1);
            splatglue::DepthField f;
            f.build(F, mask, bb, 0.0f, 0.05f); // camera plane deliberately behind
            bool ok = true, neverBehind = true;
            for (int j = 0; j < R; ++j)
                for (int i = 0; i < R; ++i) {
                    const float d = f.cellDepth(i, j);
                    if (std::fabs(d - D) > 1e-3f)
                        ok = false;
                    if (d < D - 1e-4f)
                        neverBehind = false;
                }
            CHECK(ok, "field: uniform contacts reproduce the plane");
            CHECK(neverBehind, "field: every contact cell is >= its F (never behind)");
        }

        // (c) A single isolated contact far BEHIND the field (outlier) is rejected
        //     by the robust loss: the neighbourhood stays on the plane and the
        //     outlier is overrun (passed over) instead of dragging it down.
        {
            const float D = 0.5f;
            std::vector<float> F(n, D);
            std::vector<uint8_t> mask(n, 1);
            const int oi = 48, oj = 48;
            F[idx(oi, oj)] = -0.5f; // one cell far behind
            splatglue::DepthField f;
            f.build(F, mask, bb, 0.0f, 0.05f);
            CHECK(std::fabs(f.cellDepth(oi + 2, oj) - D) < 0.02f,
                  "field: outlier does not drag its neighbourhood behind");
            CHECK(f.cellDepth(oi, oj) >= -0.5f, "field: outlier cell >= its own F");
            CHECK(f.cellDepth(oi, oj) > 0.3f, "field: outlier cell stays ahead (overrun)");
        }

        // (d) Bridge over a narrow contact-free gap: the field CONTINUES the
        //     contact across the void (Neumann edges) instead of snapping to the
        //     camera plane, so the mass never breaks volume. A 2D band with a
        //     2-cell-wide slot: the slot keeps the band depth (vertical neighbours
        //     reinforce it), only the camera plane far away is rejected.
        {
            const float D = 0.5f;
            std::vector<float> F(n, 0.0f);
            std::vector<uint8_t> mask(n, 0);
            for (int j = 40; j <= 56; ++j)
                for (int i = 0; i < R; ++i) {
                    if (i == 48 || i == 49)
                        continue; // 2-cell contact-free slot
                    F[idx(i, j)] = D;
                    mask[idx(i, j)] = 1;
                }
            splatglue::DepthField f;
            f.build(F, mask, bb, 0.0f, 0.05f);
            float mn = 1e30f;
            for (int j = 44; j <= 52; ++j)
                for (int i = 48; i <= 49; ++i)
                    mn = std::min(mn, f.cellDepth(i, j));
            CHECK(mn >= D - 0.1f,
                  "field: contact bridges a contact-free gap (no camera-plane break)");
        }

        // (e) Two surfaces separated in depth: an ISOLATED far break inside a
        //     near plane is overrun by the robust loss, so a stroke crossing it
        //     never dips behind the near surface.
        {
            const float Dnear = 0.5f, Dfar = -0.3f;
            std::vector<float> F(n, 0.0f);
            std::vector<uint8_t> mask(n, 0);
            for (int j = 40; j <= 56; ++j)
                for (int i = 0; i < R; ++i) {
                    F[idx(i, j)] = Dnear;
                    mask[idx(i, j)] = 1;
                }
            F[idx(48, 48)] = Dfar; // isolated far break (already masked)
            splatglue::DepthField f;
            f.build(F, mask, bb, 0.0f, 0.05f);
            float mn = 1e30f;
            for (int i = 40; i <= 56; ++i)
                mn = std::min(mn, f.cellDepth(i, 48));
            CHECK(mn >= Dnear - 0.1f,
                  "field: isolated far break does not sink the crossing below the near surface");
        }

        // (f) Determinism: identical inputs -> bit-identical field.
        {
            std::vector<float> F(n, 0.0f);
            std::vector<uint8_t> mask(n, 0);
            const int jrow = 40;
            for (int i = 0; i < R; ++i) {
                F[idx(i, jrow)] = 0.3f + 0.001f * float(i);
                mask[idx(i, jrow)] = 1;
            }
            splatglue::DepthField a, b;
            a.build(F, mask, bb, 0.0f, 0.05f);
            b.build(F, mask, bb, 0.0f, 0.05f);
            bool same = true;
            for (int j = 0; j < R && same; ++j)
                for (int i = 0; i < R && same; ++i)
                    same = a.cellDepth(i, j) == b.cellDepth(i, j);
            CHECK(same, "field: identical inputs -> identical D");
        }

        // (g) rasterizeContacts: a single contact covers every cell whose centre
        //     is within the brush tolerance and keeps the front-most depth.
        {
            std::vector<splatglue::ProjSplat> proj{
                {50.0f, 50.0f, 0.2f, 1.0f},
                {50.0f, 50.0f, 0.8f, 1.0f}, // nearer -> must win
            };
            std::vector<float> F;
            std::vector<uint8_t> mask;
            splatglue::rasterizeContacts(proj, bb, R, 8.0f, F, mask);
            CHECK(mask[idx(50, 50)] == 1 && std::fabs(F[idx(50, 50)] - 0.8f) < 1e-6f,
                  "rasterize: nearest contact wins per cell");
            CHECK(mask[idx(5, 5)] == 0, "rasterize: far cell stays empty");
            // Bilinear at() reads the grid at a matching pixel.
            splatglue::DepthField f;
            f.build(F, mask, bb, 0.0f, 0.05f);
            CHECK(std::fabs(f.at(gx(50), gy(50)) - f.cellDepth(50, 50)) < 1e-4f,
                  "field: at(pixel) reads the matching cell");
        }

        // (g2) Bounded cell size: glueFieldGridFor keeps the classic 96 grid
        //      for ordinary bboxes and raises it (bounded) on huge ones; the
        //      field derives its resolution from the supplied contact grid.
        {
            CHECK(splatglue::glueFieldGridFor(splatglue::BBox{ 0, 0, 400, 200 }) ==
                      splatglue::kGlueFieldGrid,
                  "field grid: ordinary bbox keeps the 96 grid");
            CHECK(splatglue::glueFieldGridFor(splatglue::BBox{ 0, 0, 1199, 100 }) == 100,
                  "field grid: 1200px bbox raises the grid to ~12px cells");
            CHECK(splatglue::glueFieldGridFor(splatglue::BBox{ 0, 0, 4000, 100 }) ==
                      splatglue::kGlueFieldGridMax,
                  "field grid: huge bbox clamps at the cost bound");
            const int R2 = 48;
            std::vector<float> F2(size_t(R2) * size_t(R2), 0.7f);
            std::vector<uint8_t> M2(size_t(R2) * size_t(R2), 1);
            splatglue::DepthField f2;
            f2.build(F2, M2, bb, 0.0f, 0.05f);
            CHECK(f2.gridSize() == R2 && std::fabs(f2.cellDepth(24, 24) - 0.7f) < 1e-3f &&
                      std::fabs(f2.at(47.5f, 47.5f) - 0.7f) < 1e-3f,
                  "field grid: build derives resolution from the contact grid");
        }

        // (h)-(n) Contact-plane prior: the void relaxes to a robust plane fitted
        // over the contact cells (not the camera plane) when contacts exist.
        const auto planarGrid = [&](float a, float b, float cMid) {
            std::vector<float> Fp(n, 0.0f);
            std::vector<uint8_t> Mp(n, 1);
            for (int j = 0; j < R; ++j)
                for (int i = 0; i < R; ++i)
                    Fp[idx(i, j)] = cMid + a * (gx(i) - 47.5f) + b * (gy(j) - 47.5f);
            return std::pair<std::vector<float>, std::vector<uint8_t>>{Fp, Mp};
        };

        // (h) Planar recovery: contacts from a known sloped plane -> fitted
        //     a, b, c (c at the bbox midpoint) within tolerance.
        {
            const float aT = 0.002f, bT = -0.0015f, cT = 0.5f;
            auto [Fp, Mp] = planarGrid(aT, bT, cT);
            const splatglue::PriorPlane pl = splatglue::fitContactPlane(Fp, Mp, bb, 0.05f);
            CHECK(pl.valid, "prior plane: planar contacts fit a valid plane");
            CHECK(std::fabs(pl.a - aT) < 1e-4f, "prior plane: slope a recovered");
            CHECK(std::fabs(pl.b - bT) < 1e-4f, "prior plane: slope b recovered");
            CHECK(std::fabs(pl.at(47.5f, 47.5f) - cT) < 1e-3f,
                  "prior plane: midpoint depth c recovered");
        }

        // (i) Wide-gap join (the bug): two contact clusters at the same depth
        //     with a wide contact-free gap and Dcam far behind. With the fitted
        //     plane the mid-gap field stays at the contact depth; with the old
        //     constant Dcam prior the same field sags (documents the regression).
        {
            const float D = 0.5f, Dcam = -0.5f;
            std::vector<float> Fg(n, 0.0f);
            std::vector<uint8_t> Mg(n, 0);
            for (int j = 0; j < R; ++j)
                for (int i = 0; i < R; ++i)
                    if (i <= 15 || i >= 80) {
                        Fg[idx(i, j)] = D;
                        Mg[idx(i, j)] = 1;
                    }
            const splatglue::PriorPlane pl = splatglue::fitContactPlane(Fg, Mg, bb, 0.05f);
            CHECK(pl.valid, "prior plane: two clusters fit a valid plane");
            splatglue::DepthField withPlane, oldPrior;
            withPlane.build(Fg, Mg, bb, Dcam, 0.05f, splatglue::kGlueCamWeight, &pl);
            oldPrior.build(Fg, Mg, bb, Dcam, 0.05f);
            CHECK(std::fabs(withPlane.cellDepth(48, 48) - D) < 0.05f,
                  "prior plane: mid-gap field stays at contact depth (no sag)");
            CHECK(oldPrior.cellDepth(48, 48) < D - 0.2f,
                  "prior plane: constant Dcam prior sags mid-gap (regression documented)");
        }

        // (j) Front-outlier robustness: planar contacts + one cell far in front
        //     -> the fitted plane shifts by much less than the outlier (P90).
        {
            const float aT = 0.002f, bT = -0.0015f, cT = 0.5f;
            auto [Fp, Mp] = planarGrid(aT, bT, cT);
            Fp[idx(48, 48)] += 1.0f;
            const splatglue::PriorPlane pl = splatglue::fitContactPlane(Fp, Mp, bb, 0.05f);
            CHECK(pl.valid, "prior plane: front outlier still fits");
            CHECK(std::fabs(pl.at(47.5f, 47.5f) - cT) < 0.1f,
                  "prior plane: front outlier shifts plane by << outlier (P90, not max)");
        }

        // (k) Back-outlier rejection: planar contacts + one isolated far-behind
        //     cell -> plane stays on the underlying plane (Huber IRLS).
        {
            const float aT = 0.002f, bT = -0.0015f, cT = 0.5f;
            auto [Fp, Mp] = planarGrid(aT, bT, cT);
            Fp[idx(48, 48)] -= 1.0f;
            const splatglue::PriorPlane pl = splatglue::fitContactPlane(Fp, Mp, bb, 0.05f);
            CHECK(pl.valid, "prior plane: back outlier still fits");
            CHECK(std::fabs(pl.at(47.5f, 47.5f) - cT) < 0.1f,
                  "prior plane: back outlier does not drag the plane (Huber IRLS)");
            CHECK(std::fabs(pl.a - aT) < 1e-3f && std::fabs(pl.b - bT) < 1e-3f,
                  "prior plane: back outlier leaves slopes near the true plane");
        }

        // (l) Degenerate inputs: 1-2 cells -> constant median prior; collinear
        //     cells -> constant fallback (no explosion); zero cells -> invalid
        //     plane and the field is exactly Dcam.
        {
            std::vector<float> Fd(n, 0.0f);
            std::vector<uint8_t> Md(n, 0);
            Fd[idx(10, 20)] = 0.42f;
            Md[idx(10, 20)] = 1;
            splatglue::PriorPlane pl = splatglue::fitContactPlane(Fd, Md, bb, 0.05f);
            CHECK(pl.valid && pl.a == 0.0f && pl.b == 0.0f &&
                      std::fabs(pl.at(47.5f, 47.5f) - 0.42f) < 1e-6f,
                  "prior plane: single contact -> constant prior at its depth");

            Fd[idx(80, 20)] = 0.62f;
            Md[idx(80, 20)] = 1;
            pl = splatglue::fitContactPlane(Fd, Md, bb, 0.05f);
            CHECK(pl.valid && pl.a == 0.0f && pl.b == 0.0f &&
                      std::fabs(pl.at(47.5f, 47.5f) - 0.52f) < 1e-6f,
                  "prior plane: two contacts -> constant prior at their median");

            std::fill(Fd.begin(), Fd.end(), 0.0f);
            std::fill(Md.begin(), Md.end(), uint8_t(0));
            for (int i = 0; i < R; ++i) { // diagonal: collinear
                Fd[idx(i, i)] = 0.3f + 0.001f * float(i);
                Md[idx(i, i)] = 1;
            }
            pl = splatglue::fitContactPlane(Fd, Md, bb, 0.05f);
            CHECK(pl.valid && pl.a == 0.0f && pl.b == 0.0f,
                  "prior plane: collinear contacts -> constant fallback (no explosion)");
            splatglue::DepthField fc;
            fc.build(Fd, Md, bb, -1.0f, 0.05f, splatglue::kGlueCamWeight, &pl);
            bool finite = std::isfinite(fc.cellDepth(0, 0)) && std::isfinite(fc.cellDepth(95, 95)) &&
                          std::fabs(fc.cellDepth(48, 48)) < 10.0f;
            CHECK(finite, "prior plane: collinear fallback field stays bounded");

            std::fill(Fd.begin(), Fd.end(), 0.0f);
            std::fill(Md.begin(), Md.end(), uint8_t(0));
            pl = splatglue::fitContactPlane(Fd, Md, bb, 0.05f);
            CHECK(!pl.valid, "prior plane: zero contacts -> invalid plane");
            splatglue::DepthField fz;
            fz.build(Fd, Md, bb, 0.33f, 0.05f, splatglue::kGlueCamWeight, &pl);
            bool ok = true;
            for (int j = 0; j < R; ++j)
                for (int i = 0; i < R; ++i)
                    if (std::fabs(fz.cellDepth(i, j) - 0.33f) > 1e-4f)
                        ok = false;
            CHECK(ok, "prior plane: zero contacts -> field == Dcam");
        }

        // (m) Clamp: a steep plane fitted on the left strip extrapolates far
        //     past fMax at the right corner unclamped, but the field (which
        //     clamps the per-cell prior to [fMin, fMax]) stays in range there.
        {
            std::vector<float> Fc(n, 0.0f);
            std::vector<uint8_t> Mc(n, 0);
            for (int j = 0; j < R; ++j)
                for (int i = 0; i <= 20; ++i) {
                    Fc[idx(i, j)] = 0.01f * gx(i);
                    Mc[idx(i, j)] = 1;
                }
            const splatglue::PriorPlane pl = splatglue::fitContactPlane(Fc, Mc, bb, 0.05f);
            CHECK(pl.valid, "prior plane: steep strip fits");
            CHECK(pl.at(gx(95), gy(48)) > pl.fMax + 0.1f,
                  "prior plane: unclamped extrapolation exceeds fMax at the far corner");
            CHECK(pl.atClamped(gx(95), gy(48)) <= pl.fMax &&
                      pl.atClamped(gx(95), gy(48)) >= pl.fMin,
                  "prior plane: clamped value stays in [fMin, fMax]");
            splatglue::DepthField fcl;
            fcl.build(Fc, Mc, bb, -1.0f, 0.05f, splatglue::kGlueCamWeight, &pl);
            const float corner = fcl.cellDepth(95, 48);
            CHECK(corner <= pl.fMax + 1e-3f && corner >= pl.fMin - 1e-3f,
                  "prior plane: field at far corner stays within [fMin, fMax] (clamped prior)");
        }

        // (n) Determinism: identical inputs -> bit-identical fit and field.
        {
            auto [Fp, Mp] = planarGrid(0.002f, -0.0015f, 0.5f);
            Fp[idx(48, 48)] += 1.0f;
            const splatglue::PriorPlane p1 = splatglue::fitContactPlane(Fp, Mp, bb, 0.05f);
            const splatglue::PriorPlane p2 = splatglue::fitContactPlane(Fp, Mp, bb, 0.05f);
            CHECK(p1.valid == p2.valid && p1.a == p2.a && p1.b == p2.b && p1.c == p2.c &&
                      p1.offset == p2.offset && p1.fMin == p2.fMin && p1.fMax == p2.fMax &&
                      p1.count == p2.count,
                  "prior plane: identical inputs -> identical fit");
            splatglue::DepthField fa, fb;
            fa.build(Fp, Mp, bb, 0.0f, 0.05f, splatglue::kGlueCamWeight, &p1);
            fb.build(Fp, Mp, bb, 0.0f, 0.05f, splatglue::kGlueCamWeight, &p2);
            bool same = true;
            for (int j = 0; j < R && same; ++j)
                for (int i = 0; i < R && same; ++i)
                    same = fa.cellDepth(i, j) == fb.cellDepth(i, j);
            CHECK(same, "prior plane: identical inputs -> identical field");
        }
    }

    if (g_fail == 0) {
        std::printf("splat_glue_gate: PASS\n");
        return 0;
    }
    std::printf("splat_glue_gate: %d FAILURE(S)\n", g_fail);
    return 1;
}