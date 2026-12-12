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
    }

    // --- 8. Tape field (film: patches / elastic mesh / spans) -------
    // Plan "glue-film-elastic-mesh" cases (1)-(15): planar patches grown
    // from dense contact zones (sparse contacts are shadowed inliers
    // only, kept purely to select supports), eligibility/ spans from
    // geodesic distances, and the elastic membrane (support-pinned,
    // slope-limited, tail-only camera pull). Case (11) is the per-case
    // bit-identical rebuild comparison.
    std::printf("--- tape field (D(x,y): film patches / elastic mesh / spans) ---\n");
    {
        const int R = 32;
        const splatglue::BBox bb{0, 0, 31, 31};
        auto idx = [R](int i, int j) { return size_t(j) * size_t(R) + size_t(i); };
        auto setRect = [&](std::vector<float> &F, std::vector<uint8_t> &cm, std::vector<uint8_t> &sm,
                           int i0, int i1, int j0, int j1, float v) {
            for (int j = j0; j <= j1; ++j)
                for (int i = i0; i <= i1; ++i) {
                    F[idx(i, j)] = v;
                    cm[idx(i, j)] = 1;
                    sm[idx(i, j)] = 1;
                }
        };
        auto setCell = [&](std::vector<float> &F, std::vector<uint8_t> &cm, int i, int j, float v) {
            F[idx(i, j)] = v;
            cm[idx(i, j)] = 1;
        };
        // (11) Bit-identical determinism: identical inputs -> identical field,
        // classification and counters.
        auto fieldsIdentical = [](const splatglue::TapeField &a, const splatglue::TapeField &b,
                                  int Rr) {
            if (a.gridSize() != b.gridSize() || a.patchCount() != b.patchCount() ||
                a.shadowedCount() != b.shadowedCount() || a.spanCells() != b.spanCells() ||
                a.bridgeCells() != b.bridgeCells())
                return false;
            for (int j = 0; j < Rr; ++j)
                for (int i = 0; i < Rr; ++i)
                    if (a.cellDepth(i, j) != b.cellDepth(i, j) || a.cellClass(i, j) != b.cellClass(i, j))
                        return false;
            return true;
        };
        const size_t nGrid = size_t(R) * size_t(R);

        // (1) No supported patch (sparse contacts only): contacts are promoted
        //     to point-anchor entities instead of being shadowed; Dcam prevails
        //     away from them.
        {
            std::vector<float> F(nGrid, 0.0f);
            std::vector<uint8_t> cm(nGrid, 0), sm(nGrid, 1);
            setRect(F, cm, sm, 10, 11, 10, 11, 0.8f); // 4 cells << footprint threshold
            setCell(F, cm, 24, 6, 0.9f);               // one isolated contact
            splatglue::TapeField f, f2;
            f.build(F, cm, sm, bb, 0.5f, 4.0f, 10.0f, 0.05f, 3.0f);
            f2.build(F, cm, sm, bb, 0.5f, 4.0f, 10.0f, 0.05f, 3.0f);
            CHECK(f.patchCount() == 0 && f.shadowedCount() == 0,
                  "tape: no patches, sparse contacts promoted to point anchors");
            CHECK(f.isAnchorCell(10, 10) && std::fabs(f.cellDepth(10, 10) - 0.8f) < 1e-3f,
                  "tape: cluster cells anchor at mean depth");
            CHECK(f.isAnchorCell(24, 6) && std::fabs(f.cellDepth(24, 6) - 0.9f) < 1e-3f,
                  "tape: isolated contact anchors at its depth");
            CHECK(f.anchorCells() == 5, "tape: all 5 contact cells are anchors");
            CHECK(fieldsIdentical(f, f2, R), "tape determinism: sparse-only field identical");
        }

        // (2) Single supported patch: supports pin the elastic membrane at
        //     their depth, the tail beyond the reach decays to Dcam. The
        //     in-reach tail is the harmonic extension of the support edge
        //     decaying toward the tail sink at the reach boundary — a
        //     sloped support does NOT extrapolate its plane into the tail.
        {
            std::vector<float> F(nGrid, 0.0f);
            std::vector<uint8_t> cm(nGrid, 0), sm(nGrid, 1);
            setRect(F, cm, sm, 4, 15, 10, 21, 0.5f); // 144 cells > 1.5 * pi*4^2 (~75)
            splatglue::TapeField f;
            f.build(F, cm, sm, bb, 0.0f, 4.0f, 12.0f, 0.05f, 3.0f);
            CHECK(f.patchCount() == 1 && f.shadowedCount() == 0, "tape: dense zone forms one patch");
            CHECK(std::fabs(f.cellDepth(10, 16) - 0.5f) < 1e-3f && f.isAnchorCell(10, 16),
                  "tape: patch plane reproduced at the support");
            CHECK(std::fabs(f.at(10.0f, 16.0f) - f.cellDepth(10, 16)) < 1e-4f,
                  "tape: at(pixel) reads the matching cell");
            CHECK(f.cellDepth(20, 16) > 0.20f && f.cellDepth(20, 16) < 0.49f,
                  "tape: in-reach tail stays well above Dcam while decaying toward the reach boundary");
            CHECK(f.cellDepth(30, 16) < 0.01f && f.cellDepth(31, 16) < 0.01f,
                  "tape: beyond the reach the tail decays to Dcam");

            std::vector<float> F2(nGrid, 0.0f);
            std::vector<uint8_t> cm2(nGrid, 0), sm2(nGrid, 1);
            for (int j = 10; j <= 21; ++j)
                for (int i = 4; i <= 15; ++i) {
                    F2[idx(i, j)] = 0.30f + 0.004f * float(i);
                    cm2[idx(i, j)] = 1;
                    sm2[idx(i, j)] = 1;
                }
            splatglue::TapeField f2, f2b;
            f2.build(F2, cm2, sm2, bb, 0.0f, 4.0f, 12.0f, 0.05f, 3.0f);
            f2b.build(F2, cm2, sm2, bb, 0.0f, 4.0f, 12.0f, 0.05f, 3.0f);
            CHECK(std::fabs(f2.cellDepth(10, 16) - 0.34f) < 0.005f,
                  "tape: sloped patch plane reproduced inside the zone");
            const float slopeTail = f2.cellDepth(20, 16); // (plane extrapolation would be 0.38)
            CHECK(slopeTail > 0.15f && slopeTail < 0.30f,
                  "tape: sloped tail is the edge-depth harmonic extension decayed by the tail pull, not the plane");
            CHECK(f2.cellDepth(26, 16) < slopeTail, "tape: tail relaxes toward Dcam near the reach");
            CHECK(fieldsIdentical(f2, f2b, R), "tape determinism: sloped patch identical");
        }

        // (3) Parallel lines (the reported scenario): two same-depth strips,
        //     Dcam = 0, short reach. The coplanar strips merge into one patch
        //     with two support clusters; the gap is a span of that patch, so
        //     mid-gap stays at strip depth and only the tails beyond the
        //     last strip decay.
        {
            std::vector<float> F(nGrid, 0.0f);
            std::vector<uint8_t> cm(nGrid, 0), sm(nGrid, 1);
            setRect(F, cm, sm, 2, 29, 8, 11, 0.5f);  // first parallel line
            setRect(F, cm, sm, 2, 29, 22, 25, 0.5f); // second parallel line
            splatglue::TapeField f, f2;
            f.build(F, cm, sm, bb, 0.0f, 4.0f, 4.0f, 0.05f, 3.0f);
            f2.build(F, cm, sm, bb, 0.0f, 4.0f, 4.0f, 0.05f, 3.0f);
            CHECK(f.patchCount() == 1 && f.shadowedCount() == 0,
                  "tape lines: coplanar strips merge into one patch");
            CHECK(std::fabs(f.cellDepth(16, 9) - 0.5f) < 1e-3f &&
                      std::fabs(f.cellDepth(16, 23) - 0.5f) < 1e-3f,
                  "tape lines: both strips anchor at their depth");
            CHECK(std::fabs(f.cellDepth(16, 16) - 0.5f) < 0.02f &&
                      std::fabs(f.cellDepth(16, 17) - 0.5f) < 0.02f,
                  "tape lines: gap stays on the connecting plane (no Dcam dip)");
            CHECK(f.isSpanCell(16, 16) && f.isBridgeCell(16, 16) && f.spanCells() >= 280 &&
                      f.bridgeCells() == 304, // pitch-scaled span tolerance widens the corridor by 2 cols/side
                  "tape lines: gap cells are contact-free span (bridge) cells");
            CHECK(f.classAtPixel(16.0f, 16.0f) == splatglue::TapeCellClass::Bridge &&
                      f.classAtPixel(16.0f, 9.0f) == splatglue::TapeCellClass::Anchor &&
                      f.classAtPixel(16.0f, 2.0f) == splatglue::TapeCellClass::Unclaimed,
                  "tape lines: classAtPixel maps strip/gap/tail pixels to Anchor/Bridge/Unclaimed");
            CHECK(f.cellDepth(16, 2) < 0.02f && f.cellDepth(16, 3) < 0.05f,
                  "tape lines: before the first strip the film decays to Dcam");
            CHECK(f.cellDepth(16, 30) < 0.05f && f.cellDepth(16, 31) < 0.02f &&
                      f.cellDepth(16, 30) > f.cellDepth(16, 31),
                  "tape lines: only after the second strip does it decay to Dcam");
            CHECK(fieldsIdentical(f, f2, R), "tape determinism: parallel lines identical");
        }

        // (4) Two patches at different depths, stroke mask = the horizontal
        //     band (rows 40..59) connecting them — the transversal-stroke
        //     geometry. The elastic membrane joins the actual support edges
        //     (0.6 at i=21, 0.2 at i=74) with the straight harmonic ramp
        //     between them: no front-plane plateau, no cliff, no Dcam dip.
        //     Intersecting sloped planes: the connection joins the support
        //     edges (≈0.67 → ≈0.66); the old envelope valley at the plane
        //     crossing was an extrapolation artefact and is gone.
        {
            const int R2 = 96;
            const splatglue::BBox bb2{0, 0, 95, 95};
            const size_t n2 = size_t(R2) * size_t(R2);
            auto idx2 = [R2](int i, int j) { return size_t(j) * size_t(R2) + size_t(i); };
            std::vector<float> F(n2, 0.0f);
            std::vector<uint8_t> cm(n2, 0), sm(n2, 0);
            for (int j = 40; j <= 59; ++j)
                for (int i = 0; i < R2; ++i)
                    sm[idx2(i, j)] = 1; // connecting band = the stroke mask
            for (int j = 40; j <= 59; ++j)
                for (int i = 2; i <= 21; ++i) {
                    F[idx2(i, j)] = 0.6f;
                    cm[idx2(i, j)] = 1;
                }
            for (int j = 40; j <= 59; ++j)
                for (int i = 74; i <= 93; ++i) {
                    F[idx2(i, j)] = 0.2f;
                    cm[idx2(i, j)] = 1;
                }
            splatglue::TapeField a, b;
            a.build(F, cm, sm, bb2, 0.0f, 4.0f, 10.0f, 0.05f, 3.0f);
            b.build(F, cm, sm, bb2, 0.0f, 4.0f, 10.0f, 0.05f, 3.0f);
            CHECK(a.patchCount() == 2, "tape: two dense zones form two patches");
            CHECK(std::fabs(a.cellDepth(10, 50) - 0.6f) < 1e-3f, "tape: front zone anchors at its depth");
            CHECK(std::fabs(a.cellDepth(85, 50) - 0.2f) < 0.005f,
                  "tape: behind zone anchors at its own depth");
            // Perspective-straight ramp 0.6 (i=21) -> 0.2 (i=74) (linear in
            // inverse axial depth, camD = 3): quarter i=35 ≈ 0.51,
            // mid i=48 ≈ 0.42, three-quarter i=61 ≈ 0.31.
            const float midSpan = a.cellDepth(48, 50);
            CHECK(midSpan > 0.37f && midSpan < 0.43f && a.isSpanCell(48, 50),
                  "tape: mid-span sits on the linear ramp between the edges (no plateau, no Dcam dip)");
            CHECK(std::fabs(a.cellDepth(35, 50) - 0.494f) < 0.03f &&
                      std::fabs(a.cellDepth(61, 50) - 0.298f) < 0.03f,
                  "tape: ramp checkpoints follow linear interpolation between the support edges");
            CHECK(a.cellDepth(30, 50) > midSpan && midSpan > a.cellDepth(66, 50) &&
                      a.cellDepth(40, 50) < 0.50f,
                  "tape: ramp is monotonic with no front-plane plateau mid-gap");
            CHECK(a.cellDepth(0, 50) > 0.55f && std::fabs(a.cellDepth(95, 50) - 0.2f) < 0.03f,
                  "tape: film extends flat to the mask edges within reach (no tail pull there)");
            CHECK(fieldsIdentical(a, b, R2), "tape determinism: two-patch span identical");

            // Intersecting planes: left D = 0.88 - 0.01x, right D = -0.08 +
            // 0.01x cross at x = 48, D = 0.40 — but the supports end at
            // x=21 (D=0.67) and restart at x=74 (D=0.66), so the membrane
            // connects the edges (≈0.67 → ≈0.66), never the extrapolated
            // crossing.
            std::vector<float> F3(n2, 0.0f);
            std::vector<uint8_t> cm3(n2, 0), sm3(n2, 0);
            for (int j = 40; j <= 59; ++j)
                for (int i = 0; i < R2; ++i)
                    sm3[idx2(i, j)] = 1; // connecting band = the stroke mask
            for (int j = 40; j <= 59; ++j)
                for (int i = 2; i <= 21; ++i) {
                    F3[idx2(i, j)] = 0.88f - 0.01f * float(i);
                    cm3[idx2(i, j)] = 1;
                }
            for (int j = 40; j <= 59; ++j)
                for (int i = 74; i <= 93; ++i) {
                    F3[idx2(i, j)] = -0.08f + 0.01f * float(i);
                    cm3[idx2(i, j)] = 1;
                }
            splatglue::TapeField c;
            c.build(F3, cm3, sm3, bb2, 0.0f, 4.0f, 10.0f, 0.05f, 3.0f);
            CHECK(c.patchCount() == 2, "tape: intersecting planes stay separate patches");
            CHECK(std::fabs(c.cellDepth(10, 50) - 0.78f) < 0.005f &&
                      std::fabs(c.cellDepth(85, 50) - 0.77f) < 0.005f,
                  "tape: supports keep their plane depths");
            CHECK(std::fabs(c.cellDepth(40, 50) - 0.666f) < 0.03f &&
                      std::fabs(c.cellDepth(56, 50) - 0.663f) < 0.03f,
                  "tape: gap connects the actual support edges (≈0.67 → ≈0.66)");
            const float midGap = c.cellDepth(48, 50);
            CHECK(midGap > 0.64f && midGap < 0.69f && midGap > 0.60f &&
                      std::fabs(midGap - 0.665f) < 0.03f,
                  "tape: no extrapolated valley at the plane crossing, no Dcam dip");
        }

        // (5) Intersecting planes at a cube-like edge: contiguous supports
        //     with a valley kink (left D = 0.80 - 0.02x, right D = 0.18 +
        //     0.02x, meeting at x = 15.5, D = 0.50). Depth follows each
        //     plane on its side; the crease at the edge rounds but survives.
        {
            std::vector<float> F(nGrid, 0.0f);
            std::vector<uint8_t> cm(nGrid, 0), sm(nGrid, 1);
            for (int j = 8; j <= 23; ++j)
                for (int i = 2; i <= 15; ++i) {
                    F[idx(i, j)] = 0.80f - 0.02f * float(i);
                    cm[idx(i, j)] = 1;
                }
            for (int j = 8; j <= 23; ++j)
                for (int i = 16; i <= 29; ++i) {
                    F[idx(i, j)] = 0.18f + 0.02f * float(i);
                    cm[idx(i, j)] = 1;
                }
            splatglue::TapeField f, f2;
            f.build(F, cm, sm, bb, 0.0f, 4.0f, 6.0f, 0.05f, 3.0f);
            f2.build(F, cm, sm, bb, 0.0f, 4.0f, 6.0f, 0.05f, 3.0f);
            CHECK(f.patchCount() == 2, "tape edge: the kink splits into two plane patches");
            CHECK(std::fabs(f.cellDepth(8, 16) - 0.64f) < 0.01f &&
                      std::fabs(f.cellDepth(12, 16) - 0.56f) < 0.01f,
                  "tape edge: left plane followed on its side");
            CHECK(std::fabs(f.cellDepth(20, 16) - 0.58f) < 0.01f &&
                      std::fabs(f.cellDepth(26, 16) - 0.70f) < 0.01f,
                  "tape edge: right plane followed on its side");
            const float edge = f.cellDepth(15, 16);
            CHECK(edge >= 0.50f - 1e-4f && edge <= 0.52f && edge < f.cellDepth(12, 16) &&
                      edge < f.cellDepth(20, 16),
                  "tape edge: valley preserved by the adjacent pins (edge ≈ its F, crease not erased)");
            CHECK(fieldsIdentical(f, f2, R), "tape determinism: cube-edge field identical");
        }

        // (6) Overlapping planes: supports are pinned — the behind patch
        //     (D = 0.3) keeps its own depth even where the front patch
        //     (D = 0.7) domain reaches over it; front precedence applies
        //     only to non-contact gap cells, which slope monotonically
        //     from the front support toward the behind patch.
        {
            std::vector<float> F(nGrid, 0.0f);
            std::vector<uint8_t> cm(nGrid, 0), sm(nGrid, 1);
            setRect(F, cm, sm, 4, 19, 8, 23, 0.7f); // front patch support
            for (int j = 14; j <= 29; ++j)          // behind patch support (L around the front)
                for (int i = 10; i <= 25; ++i) {
                    const size_t c = idx(i, j);
                    if (!cm[c]) {
                        F[c] = 0.3f;
                        cm[c] = 1;
                    }
                }
            splatglue::TapeField f;
            f.build(F, cm, sm, bb, 0.0f, 4.0f, 4.0f, 0.05f, 3.0f);
            CHECK(f.patchCount() == 2 && f.shadowedCount() == 0, "tape overlap: front and behind patches");
            CHECK(std::fabs(f.cellDepth(14, 18) - 0.7f) < 1e-3f, "tape overlap: front support at front depth");
            CHECK(std::fabs(f.cellDepth(21, 20) - 0.3f) < 0.03f && f.isAnchorCell(21, 20),
                  "tape overlap: behind support keeps its own depth inside the front domain (pinned)");
            CHECK(std::fabs(f.cellDepth(24, 28) - 0.3f) < 0.03f && f.isAnchorCell(24, 28),
                  "tape overlap: behind patch survives outside the front domain");
            CHECK(f.cellDepth(20, 13) > 0.40f && f.cellDepth(20, 13) < 0.60f &&
                      f.cellDepth(20, 13) > f.cellDepth(22, 13) &&
                      f.cellDepth(22, 13) > f.cellDepth(24, 13),
                  "tape overlap: non-contact gap slopes monotonically front -> behind");
        }

        // (7) Degenerate supports: point-like (coarse pitch, tiny domain) and
        //     line-like (along-line slope kept, across-line gradient dropped)
        //     patches produce finite, bounded fields with no spikes at the
        //     supports.
        {
            const splatglue::BBox bbP{0, 0, 310, 310}; // pitch 10px per cell
            std::vector<float> F(nGrid, 0.0f);
            std::vector<uint8_t> cm(nGrid, 0), sm(nGrid, 1);
            setRect(F, cm, sm, 14, 15, 14, 15, 0.5f); // 4 cells * 100px^2 > threshold
            splatglue::TapeField f;
            f.build(F, cm, sm, bbP, 0.0f, 4.0f, 15.0f, 0.05f, 3.0f);
            CHECK(f.patchCount() == 1 && f.shadowedCount() == 0, "tape degenerate: point-like patch");
            CHECK(std::fabs(f.cellDepth(14, 14) - 0.5f) < 1e-3f &&
                      std::fabs(f.cellDepth(15, 15) - 0.5f) < 1e-3f,
                  "tape degenerate: point-like supports keep their depth");
            bool finite = f.max() <= 0.5f + 1e-4f && f.min() >= -1e-4f;
            for (int j = 0; j < R && finite; ++j)
                for (int i = 0; i < R; ++i)
                    finite = finite && std::isfinite(f.cellDepth(i, j));
            CHECK(finite, "tape degenerate: point-like field finite and bounded (no spikes)");
            CHECK(f.cellDepth(17, 17) < 0.02f, "tape degenerate: point-like domain stays tiny");

            // Mask edge flush with the support's left edge: a pixel between
            // the outside cell (13, prior value) and a support cell (14)
            // must not be diluted toward the prior plane by the outside corner.
            {
                std::vector<float> Fe(nGrid, 0.0f);
                std::vector<uint8_t> cme(nGrid, 0), sme(nGrid, 0);
                setRect(Fe, cme, sme, 14, 15, 14, 15, 0.5f);
                for (int j = 12; j <= 17; ++j)
                    for (int i = 14; i <= 20; ++i)
                        sme[idx(i, j)] = 1;
                splatglue::TapeField fe;
                fe.build(Fe, cme, sme, bbP, 0.0f, 4.0f, 15.0f, 0.05f, 3.0f);
                CHECK(fe.patchCount() == 1 && std::fabs(fe.cellDepth(14, 14) - 0.5f) < 1e-3f &&
                          fe.at(135.0f, 140.0f) > 0.45f,
                      "tape degenerate: at() renormalises over in-mask corners at the film edge");
            }

            std::vector<float> F2(nGrid, 0.0f);
            std::vector<uint8_t> cm2(nGrid, 0), sm2(nGrid, 1);
            for (int i = 2; i <= 29; ++i)
                setCell(F2, cm2, i, 16, 0.30f + 0.005f * float(i)); // 1-cell-wide line
            splatglue::TapeField g;
            g.build(F2, cm2, sm2, bb, 0.0f, 1.0f, 4.0f, 0.05f, 3.0f);
            CHECK(g.patchCount() == 1 && g.shadowedCount() == 0, "tape degenerate: line-like patch");
            CHECK(std::fabs(g.cellDepth(10, 16) - 0.35f) < 0.005f &&
                      std::fabs(g.cellDepth(20, 16) - 0.40f) < 0.005f &&
                      std::fabs(g.cellDepth(29, 16) - 0.445f) < 0.005f,
                  "tape degenerate: along-line slope reproduced at the supports");
            CHECK(g.max() <= 0.445f + 1e-3f && g.min() >= -1e-4f && std::isfinite(g.cellDepth(20, 14)),
                  "tape degenerate: line-like field finite and bounded (no spikes)");
            CHECK(g.cellDepth(20, 14) > 0.2f && g.cellDepth(20, 14) < 0.41f,
                  "tape degenerate: line plane extends across (gradient regularised to the line slope)");
        }

        // (8) Sparse points are inliers only: a sparse behind point is
        //     shadowed by the front patch (no patch, no bridge fill, field
        //     stays ahead of its F); a sparse inlier point attached to the
        //     patch (even slightly behind its plane, within touchTol) joins
        //     the patch support.
        {
            std::vector<float> F(nGrid, 0.0f);
            std::vector<uint8_t> cm(nGrid, 0), sm(nGrid, 1);
            setRect(F, cm, sm, 2, 13, 10, 21, 0.5f);
            setCell(F, cm, 20, 16, -0.5f); // isolated behind point -> point anchor
            splatglue::TapeField f;
            f.build(F, cm, sm, bb, 0.0f, 4.0f, 12.0f, 0.05f, 3.0f);
            CHECK(f.patchCount() == 1 && f.shadowedCount() == 0,
                  "tape sparse: behind point becomes point anchor, no shadowed contacts");
            CHECK(f.isAnchorCell(20, 16) && std::fabs(f.cellDepth(20, 16) - (-0.5f)) < 1e-3f,
                  "tape sparse: point anchor pinned at its depth");
            CHECK(f.cellDepth(16, 16) > f.cellDepth(20, 16) && !f.isBridgeCell(20, 16) &&
                      f.cellClass(20, 16) == splatglue::TapeCellClass::Anchor,
                  "tape sparse: anchor cell is not a bridge cell, field decays from patch");

            std::vector<float> F2(nGrid, 0.0f);
            std::vector<uint8_t> cm2(nGrid, 0), sm2(nGrid, 1);
            setRect(F2, cm2, sm2, 2, 13, 10, 21, 0.5f);
            setCell(F2, cm2, 14, 16, 0.5f); // inlier protrusion on the patch plane
            splatglue::TapeField g;
            g.build(F2, cm2, sm2, bb, 0.0f, 4.0f, 12.0f, 0.05f, 3.0f);
            CHECK(g.patchCount() == 1 && g.shadowedCount() == 0 && g.isAnchorCell(14, 16) &&
                      std::fabs(g.cellDepth(14, 16) - 0.5f) < 1e-3f,
                  "tape sparse: inlier point joins the patch support");

            std::vector<float> F3(nGrid, 0.0f);
            std::vector<uint8_t> cm3(nGrid, 0), sm3(nGrid, 1);
            setRect(F3, cm3, sm3, 2, 13, 10, 21, 0.5f);
            setCell(F3, cm3, 14, 16, 0.47f); // within touchTol (0.05) behind the plane
            splatglue::TapeField h;
            h.build(F3, cm3, sm3, bb, 0.0f, 4.0f, 12.0f, 0.05f, 3.0f);
            CHECK(h.shadowedCount() == 0 && h.isAnchorCell(14, 16) && h.cellDepth(14, 16) > 0.45f,
                  "tape sparse: near-plane inlier joins the patch support");
        }

        // (9) U-shaped mask: no leak through bbox background (outside cells
        //     stay Dcam), propagation follows the mask, and the far arm top
        //     beyond geodesic reach stays Dcam.
        {
            std::vector<float> F(nGrid, 0.0f);
            std::vector<uint8_t> cm(nGrid, 0), sm(nGrid, 0);
            for (int j = 4; j <= 27; ++j)
                for (int i = 4; i <= 7; ++i)
                    sm[idx(i, j)] = 1; // left arm
            for (int j = 24; j <= 27; ++j)
                for (int i = 4; i <= 27; ++i)
                    sm[idx(i, j)] = 1; // bottom
            for (int j = 4; j <= 27; ++j)
                for (int i = 24; i <= 27; ++i)
                    sm[idx(i, j)] = 1; // right arm
            setRect(F, cm, sm, 4, 7, 4, 11, 0.5f); // patch at the top of the left arm
            splatglue::TapeField f, f2;
            f.build(F, cm, sm, bb, 0.0f, 1.0f, 32.0f, 0.05f, 3.0f); // small tol: arm is 4 cells wide
            f2.build(F, cm, sm, bb, 0.0f, 1.0f, 32.0f, 0.05f, 3.0f);
            CHECK(f.patchCount() == 1 && f.isAnchorCell(5, 8), "tape U: arm-top zone forms the patch");
            CHECK(f.cellClass(15, 8) == splatglue::TapeCellClass::Outside &&
                      std::fabs(f.cellDepth(15, 8)) < 1e-6f,
                  "tape U: bbox-background notch stays Dcam (no leak)");
            CHECK(f.cellDepth(15, 25) > 0.12f && f.cellDepth(5, 18) > f.cellDepth(15, 25),
                  "tape U: film propagates along the mask path to the bottom, decaying along it");
            CHECK(f.cellDepth(25, 5) < 0.02f, "tape U: far arm top beyond geodesic reach -> Dcam");
            CHECK(fieldsIdentical(f, f2, R), "tape determinism: U-mask field identical");
        }

        // (10) Bridge sampler on the span classification: points only in
        //      span ∩ mask ∩ no-contact (a point contact inside the span is
        //      now a point anchor, not a bridge cell), bounded and
        //      deterministic; the budget helper is unchanged.
        {
            const int w = 32, h = 32;
            std::vector<uint8_t> rgba(size_t(w) * size_t(h) * 4, 0);
            for (size_t p = 0; p < size_t(w) * size_t(h); ++p)
                rgba[p * 4 + 3] = 255; // full-square stroke region
            const std::vector<float> edt = mask::signedDistanceField(rgba.data(), w, h, 0);
            std::vector<float> F(nGrid, 0.0f);
            std::vector<uint8_t> cm(nGrid, 0), sm(nGrid, 1);
            setRect(F, cm, sm, 2, 29, 8, 11, 0.5f);
            setRect(F, cm, sm, 2, 29, 22, 25, 0.5f);
            setCell(F, cm, 16, 16, -0.5f); // point contact inside the span -> point anchor
            splatglue::TapeField f;
            f.build(F, cm, sm, bb, 0.0f, 4.0f, 4.0f, 0.05f, 3.0f);
            CHECK(f.patchCount() == 1 && f.shadowedCount() == 0,
                  "tape bridge: strips form one patch, point contact promoted to anchor");
            CHECK(f.isAnchorCell(16, 16) && std::fabs(f.cellDepth(16, 16) - (-0.5f)) < 1e-3f,
                  "tape bridge: point contact anchors at its depth inside the span");
            CHECK(f.isSpanCell(16, 16) && !f.isBridgeCell(16, 16),
                  "tape bridge: anchor cell is on the span but not a bridge cell");
            CHECK(f.bridgeCells() > 0, "tape bridge: bridge cells exist between the strips");
            CHECK(std::fabs(f.bridgeAreaPx2() - double(f.bridgeCells()) * 1.0f) < 1e-3f,
                  "tape bridge: bridge area = bridge cells x cell area");
            CHECK(splatglue::tapeBridgeFillBudget(f.bridgeAreaPx2(), 10.0f) > 0,
                  "tape bridge: budget from span area at splat-radius spacing");

            std::vector<splatglue::Pt2> pts, pts2;
            const int got = splatglue::sampleTapeBridge(edt.data(), w, h, bb, f, 20, 777, 200000, pts);
            CHECK(got > 0 && got <= 20, "tape bridge: sampler bounded by N");
            bool allBridge = true;
            for (const splatglue::Pt2 &p : pts) {
                const int ix = int(std::lround(p.x)), iy = int(std::lround(p.y));
                if (ix < 0 || iy < 0 || ix >= w || iy >= h ||
                    edt[size_t(iy) * size_t(w) + size_t(ix)] > 0.0f || !f.bridgeAtPixel(p.x, p.y) ||
                    !f.isSpanCell(ix, iy) || cm[idx(ix, iy)])
                    allBridge = false;
            }
            CHECK(allBridge, "tape bridge: every point inside span ∩ mask ∩ no-contact");
            splatglue::sampleTapeBridge(edt.data(), w, h, bb, f, 20, 777, 200000, pts2);
            bool same = pts.size() == pts2.size();
            for (size_t i = 0; same && i < pts.size(); ++i)
                same = pts[i].x == pts2[i].x && pts[i].y == pts2[i].y;
            CHECK(same, "tape bridge: identical inputs -> identical fill points");
            CHECK(splatglue::tapeBridgeFillBudget(2500.0f, 10.0f) == 25,
                  "tape bridge: budget = bridge area / spacing^2");
            CHECK(splatglue::tapeBridgeFillBudget(0.0f, 10.0f) == 0, "tape bridge: no bridge -> no budget");
        }

        // (12) Noisy disk-mosaic contacts (the real rasterizer's shape):
        //      existing splat centres lie on a plane with ±halfThick depth
        //      jitter, rasterized through rasterizeContacts (frontmost centre
        //      per cell, disk radius = brush tolerance). With the touch
        //      tolerance the commit derives (noise floor
        //      kTapeContactNoiseFrac * halfThick) patches must form and the
        //      field must grip the surface instead of falling back to the
        //      prior plane with most contacts shadowed.
        {
            const int R2 = 96;
            const splatglue::BBox bb2{0, 0, 95, 95};
            auto runMosaic = [&](const char *name, int spacing, float tolPx, float h,
                                  int shadowDiv, float centreLo, float centreHi, float rmsMax) {
                std::vector<splatglue::ProjSplat> proj;
                for (int y = 24; y <= 71; y += spacing)
                    for (int x = 8; x <= 87; x += spacing) {
                        const float jit =
                            (splatglue::hash01(x * 3 + 1, y * 5 + 2) - 0.5f) * 2.0f * h;
                        proj.push_back({float(x), float(y), 0.50f + 0.001f * float(x - 48) + jit, 1.0f});
                    }
                std::vector<float> F;
                std::vector<uint8_t> cm;
                splatglue::rasterizeContacts(proj, bb2, R2, tolPx, F, cm);
                std::vector<uint8_t> sm(size_t(R2) * size_t(R2), 1);
                const float touchTol = std::max(0.05f, splatglue::kTapeContactNoiseFrac * h);
                splatglue::TapeField f, f2;
                f.build(F, cm, sm, bb2, 0.0f, tolPx, 12.0f, touchTol, 3.0f);
                f2.build(F, cm, sm, bb2, 0.0f, tolPx, 12.0f, touchTol, 3.0f);
                int contacts = 0;
                double err2 = 0.0;
                for (int j = 24; j <= 71; ++j)
                    for (int i = 8; i <= 87; ++i) {
                        const size_t c = size_t(j) * size_t(R2) + size_t(i);
                        if (!cm[c])
                            continue;
                        ++contacts;
                        const double e = double(f.cellDepth(i, j)) - double(F[c]);
                        err2 += e * e;
                    }
                const float rms = float(std::sqrt(err2 / std::max(1, contacts)));
                char msg[128];
                std::snprintf(msg, sizeof(msg),
                              "tape mosaic %s: patches form and grip most contacts (shadowed %d/%d)",
                              name, f.shadowedCount(), contacts);
                CHECK(f.patchCount() >= 1 && f.shadowedCount() * shadowDiv < contacts, msg);
                std::snprintf(msg, sizeof(msg),
                              "tape mosaic %s: field follows the jittered surface (centre %.3f rms %.4f)",
                              name, f.cellDepth(48, 48), rms);
                CHECK(f.cellDepth(48, 48) > centreLo && f.cellDepth(48, 48) < centreHi && rms < rmsMax,
                      msg);
                CHECK(fieldsIdentical(f, f2, R2), "tape determinism: mosaic field identical");
            };
            // Sparse centres (disks barely touching) and dense centres (the
            // usual cloud), both with ±0.2 depth jitter around the plane.
            // The elastic membrane tracks the jittered supports without the
            // frontmost-jitter bias of the old envelope, so the sparse
            // centre sits near the true plane depth (0.50), not above it.
            runMosaic("sparse", 10, 5.0f, 0.20f, 4, 0.45f, 0.60f, 0.13f);
            runMosaic("dense", 3, 6.0f, 0.20f, 10, 0.60f, 0.73f, 0.04f);
        }

        // (13) Transversal stroke between two parallel traces at different
        //      depths (the reported scenario): mask = vertical band only,
        //      two horizontal contact strips (0.6 front, 0.2 behind)
        //      crossing it, Dcam = 0 (cursor plane behind both), short
        //      reach. The centreline must be a straight ruled ramp joining
        //      the strips (edges j=11/22; linear quarter points
        //      j=14 ≈ 0.49, j=19 ≈ 0.31): no front-plane plateau, no cliff
        //      at the behind strip, no Dcam dip; tails past the outer
        //      strips decay toward Dcam.
        {
            std::vector<float> F(nGrid, 0.0f);
            std::vector<uint8_t> cm(nGrid, 0), sm(nGrid, 0);
            for (int j = 0; j < R; ++j)
                for (int i = 12; i <= 19; ++i)
                    sm[idx(i, j)] = 1; // vertical transversal band
            for (int j = 8; j <= 11; ++j)
                for (int i = 12; i <= 19; ++i) {
                    F[idx(i, j)] = 0.6f;
                    cm[idx(i, j)] = 1;
                }
            for (int j = 22; j <= 25; ++j)
                for (int i = 12; i <= 19; ++i) {
                    F[idx(i, j)] = 0.2f;
                    cm[idx(i, j)] = 1;
                }
            splatglue::TapeField f, f2;
            f.build(F, cm, sm, bb, 0.0f, 1.0f, 4.0f, 0.05f, 3.0f);
            f2.build(F, cm, sm, bb, 0.0f, 1.0f, 4.0f, 0.05f, 3.0f);
            CHECK(f.patchCount() == 2 && f.shadowedCount() == 0,
                  "tape transversal: the two strips form two patches");
            CHECK(std::fabs(f.cellDepth(16, 9) - 0.6f) < 0.005f &&
                      std::fabs(f.cellDepth(16, 23) - 0.2f) < 0.005f,
                  "tape transversal: strip crossings anchor at their depths");
            CHECK(std::fabs(f.cellDepth(16, 14) - 0.49f) < 0.03f &&
                      std::fabs(f.cellDepth(16, 19) - 0.31f) < 0.03f,
                  "tape transversal: quarter points follow linear interpolation (≈0.5 / ≈0.3)");
            const float midGap = f.cellDepth(16, 16);
            CHECK(midGap > 0.36f && midGap < 0.45f && f.isSpanCell(16, 16) &&
                      f.isBridgeCell(16, 16) && f.bridgeCells() == 80,
                  "tape transversal: mid-gap on the ramp (no front plateau), gap cells are bridge cells");
            bool monotonic = true;
            for (int j = 11; j < 22; ++j)
                monotonic = monotonic && f.cellDepth(16, j) >= f.cellDepth(16, j + 1) - 1e-4f;
            CHECK(monotonic, "tape transversal: centreline monotonic between the strips (no cliff/plateau)");
            CHECK(f.cellDepth(16, 2) < 0.02f && f.cellDepth(16, 3) < f.cellDepth(16, 4) &&
                      f.cellDepth(16, 30) < 0.02f,
                  "tape transversal: tails past the outer strips decay toward Dcam");
            CHECK(fieldsIdentical(f, f2, R), "tape determinism: transversal field identical");
        }

        // (14) Perspective straightness: the membrane is solved in inverse
        //      axial depth W = 1/(camD - D) (here the identity camera at
        //      z = camDist = 3, so D is world z and camD = 3 — passed to
        //      every build above), under which a straight 3D segment is
        //      affine over the screen. Centreline points between the two
        //      different-depth strips must therefore lie ON the 3D segment
        //      A-B (stretched taut), not bow off it slack as a screen-linear
        //      D ramp does (mid-gap deviation ≈ 0.085 world units here).
        {
            ViewFrame vf;
            vf.camDist = 3.0f;
            vf.tanHalfFov = 0.41421356f;
            vf.aspect = 1.0f;
            vf.fbW = R;
            vf.fbH = R;
            const float ident[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
            const sdf::Vec nrm{0.0f, 0.0f, 1.0f};
            std::vector<float> F(nGrid, 0.0f);
            std::vector<uint8_t> cm(nGrid, 0), sm(nGrid, 0);
            for (int j = 0; j < R; ++j)
                for (int i = 12; i <= 19; ++i)
                    sm[idx(i, j)] = 1; // vertical transversal band
            for (int j = 8; j <= 11; ++j)
                for (int i = 12; i <= 19; ++i) {
                    F[idx(i, j)] = 0.6f;
                    cm[idx(i, j)] = 1;
                }
            for (int j = 22; j <= 25; ++j)
                for (int i = 12; i <= 19; ++i) {
                    F[idx(i, j)] = -0.6f;
                    cm[idx(i, j)] = 1;
                }
            splatglue::TapeField f, f2;
            f.build(F, cm, sm, bb, -0.9f, 1.0f, 4.0f, 0.05f, 3.0f);
            f2.build(F, cm, sm, bb, -0.9f, 1.0f, 4.0f, 0.05f, 3.0f);
            auto pointAt = [&](int j, sdf::Vec &out) {
                return maskPointOnPlane(vf, ident, nrm, f.cellDepth(16, j), 16.0f, float(j), out);
            };
            sdf::Vec A, B;
            const bool endsOk = pointAt(11, A) && pointAt(22, B);
            float worst = 1e30f;
            if (endsOk) {
                worst = 0.0f;
                const float abx = B.x - A.x, aby = B.y - A.y, abz = B.z - A.z;
                const float len2 = abx * abx + aby * aby + abz * abz;
                for (int j = 12; j <= 21; ++j) {
                    sdf::Vec P;
                    if (!pointAt(j, P))
                        continue;
                    float t = ((P.x - A.x) * abx + (P.y - A.y) * aby + (P.z - A.z) * abz) / len2;
                    t = std::max(0.0f, std::min(1.0f, t));
                    const float dx = P.x - (A.x + t * abx), dy = P.y - (A.y + t * aby),
                                dz = P.z - (A.z + t * abz);
                    worst = std::max(worst, std::sqrt(dx * dx + dy * dy + dz * dz));
                }
            }
            char msg[128];
            std::snprintf(msg, sizeof(msg),
                          "tape transversal perspective: centreline on straight 3D A-B (worst deviation %.4f)",
                          worst);
            CHECK(endsOk && worst < 0.01f, msg);
            CHECK(fieldsIdentical(f, f2, R), "tape determinism: perspective field identical");
        }

        // (15) App-geometry regression (the reported "transversal falls to
        //      the cursor plane between two parallel lines"): the real
        //      commit grid is 96x96 over a long thin bbox (pitchY >> pitchX),
        //      contacts come from jittered splat centres rasterised through
        //      rasterizeContacts, and the reach (30px) is shorter than half
        //      the gap — so mid-gap eligibility depends entirely on span
        //      detection. Jitter perforates the supports and, on this
        //      anisotropic grid, a one-cell fragment offset dwarfs the old
        //      relative span tolerance: spans must survive via hole-filled
        //      entities + pitch-scaled tolerance, or the membrane tails pull
        //      the mid-gap to Dcam (cursor plane behind both lines).
        {
            const int R2 = 96;
            const splatglue::BBox bbA{380, 200, 420, 600};
            auto idxA = [R2](int i, int j) { return size_t(j) * size_t(R2) + size_t(i); };
            std::vector<splatglue::ProjSplat> proj;
            for (int y = 262; y <= 318; y += 6)
                for (int x = 300; x <= 500; x += 6) {
                    const float jit =
                        (splatglue::hash01(x * 3 + 1, y * 5 + 2) - 0.5f) * 2.0f * 0.04f;
                    proj.push_back({float(x), float(y), 0.50f + jit, 6.0f});
                }
            for (int y = 462; y <= 518; y += 6)
                for (int x = 300; x <= 500; x += 6) {
                    const float jit =
                        (splatglue::hash01(x * 7 + 3, y * 11 + 4) - 0.5f) * 2.0f * 0.04f;
                    proj.push_back({float(x), float(y), 0.0f + jit, 6.0f});
                }
            std::vector<float> F;
            std::vector<uint8_t> cm;
            splatglue::rasterizeContacts(proj, bbA, R2, 20.0f, F, cm);
            std::vector<uint8_t> sm(size_t(R2) * size_t(R2), 1); // transversal band = bbox
            splatglue::TapeField f, f2;
            f.build(F, cm, sm, bbA, -0.5f, 20.0f, 30.0f, 0.03f, 3.0f);
            f2.build(F, cm, sm, bbA, -0.5f, 20.0f, 30.0f, 0.03f, 3.0f);
            CHECK(f.patchCount() == 2, "tape app-geometry: both trace crossings form patches");
            CHECK(f.spanCells() > 1000 && f.isSpanCell(48, 45) && f.isBridgeCell(48, 45),
                  "tape app-geometry: span survives anisotropic pitch + jitter-perforated supports");
            const float midGap = f.cellDepth(48, 45); // y≈390, halfway between the traces
            CHECK(midGap > 0.15f && midGap < 0.42f,
                  "tape app-geometry: mid-gap stays on the connecting ramp, not the cursor plane");
            CHECK(f.cellDepth(48, 36) > midGap && midGap > f.cellDepth(48, 54),
                  "tape app-geometry: centreline monotonic between the traces");
            CHECK(fieldsIdentical(f, f2, R2), "tape determinism: app-geometry field identical");
        }

        // (16) Two isolated point contacts at different depths connected by a
        //      mask band: both become Anchor at their depths, the gap is a
        //      straight ramp (no Dcam dip), and off-band cells stay Dcam.
        {
            std::vector<float> F(nGrid, 0.0f);
            std::vector<uint8_t> cm(nGrid, 0), sm(nGrid, 0);
            for (int i = 8; i <= 24; ++i) sm[idx(i, 16)] = 1; // connecting band
            F[idx(8, 16)] = 0.8f; cm[idx(8, 16)] = 1;          // front point contact
            F[idx(24, 16)] = 0.2f; cm[idx(24, 16)] = 1;        // behind point contact
            splatglue::TapeField f, f2;
            f.build(F, cm, sm, bb, 0.0f, 4.0f, 2.0f, 0.05f, 3.0f);
            f2.build(F, cm, sm, bb, 0.0f, 4.0f, 2.0f, 0.05f, 3.0f);
            CHECK(f.patchCount() == 0 && f.shadowedCount() == 0,
                  "tape point-anchor: no patches, both contacts promoted to anchors");
            CHECK(f.isAnchorCell(8, 16) && std::fabs(f.cellDepth(8, 16) - 0.8f) < 1e-3f,
                  "tape point-anchor: front contact anchors at its depth");
            CHECK(f.isAnchorCell(24, 16) && std::fabs(f.cellDepth(24, 16) - 0.2f) < 1e-3f,
                  "tape point-anchor: behind contact anchors at its depth");
            CHECK(f.isSpanCell(16, 16) && f.isBridgeCell(16, 16),
                  "tape point-anchor: mid-gap is a span (bridge) cell");
            const float midGap = f.cellDepth(16, 16);
            CHECK(midGap > 0.45f && midGap < 0.55f,
                  "tape point-anchor: mid-gap on straight ramp between the anchors");
            CHECK(f.cellDepth(12, 16) > midGap && midGap > f.cellDepth(20, 16),
                  "tape point-anchor: centreline monotonic between the anchors");
            CHECK(f.cellDepth(4, 16) < 0.02f && f.cellDepth(28, 16) < 0.02f,
                  "tape point-anchor: off-band cells stay Dcam");
            CHECK(fieldsIdentical(f, f2, R), "tape determinism: point-anchor field identical");
        }

        // (17) Point↔patch: one dense strip (patch) + one isolated point
        //      contact; a span connects them and the point keeps its depth.
        {
            std::vector<float> F(nGrid, 0.0f);
            std::vector<uint8_t> cm(nGrid, 0), sm(nGrid, 0);
            setRect(F, cm, sm, 4, 13, 10, 21, 0.5f);   // dense strip -> patch
            F[idx(20, 16)] = 0.8f; cm[idx(20, 16)] = 1; // isolated point contact
            for (int i = 14; i <= 20; ++i) sm[idx(i, 16)] = 1; // connecting band
            splatglue::TapeField f, f2;
            f.build(F, cm, sm, bb, 0.0f, 4.0f, 2.0f, 0.05f, 3.0f);
            f2.build(F, cm, sm, bb, 0.0f, 4.0f, 2.0f, 0.05f, 3.0f);
            CHECK(f.patchCount() == 1, "tape point-patch: strip forms one patch");
            CHECK(f.isAnchorCell(20, 16) && std::fabs(f.cellDepth(20, 16) - 0.8f) < 1e-3f,
                  "tape point-patch: point contact keeps its depth as anchor");
            CHECK(f.isSpanCell(16, 16) && f.isBridgeCell(16, 16),
                  "tape point-patch: gap between patch and point is a span (bridge)");
            CHECK(f.cellDepth(16, 16) > 0.5f && f.cellDepth(16, 16) < 0.8f,
                  "tape point-patch: gap interpolates between patch and point depths");
            CHECK(fieldsIdentical(f, f2, R), "tape determinism: point-patch field identical");
        }
    }

    if (g_fail == 0) {
        std::printf("splat_glue_gate: PASS\n");
        return 0;
    }
    std::printf("splat_glue_gate: %d FAILURE(S)\n", g_fail);
    return 1;
}