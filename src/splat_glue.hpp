#pragma once

// Qt-free helpers for the splat "cola" (SplatGlue) deferred commit. The whole
// stroke is rasterised to a 2D mask during the drag; on release the mask is
// turned into a single cloud of splats whose depth follows a smooth depth FIELD
// over the stroke region: it glues locally to the existing mass where there is a
// contact, relaxes to the camera plane ("intention") where there is none, and
// can never sit behind the front surface. These helpers are the deterministic,
// Qt-free core shared by PlaneRenderer::commitSplatGlueStroke (src/main_window.cpp)
// and tests/splat_glue_gate.cpp:
//   * regionBBox()      — pixel bbox of the drawn region (edt <= 0).
//   * sampleRegion()    — deterministic rejection sampling of N points inside it.
//   * ProjSplat/rasterizeContacts/frontSplatDepth — the projected contacts and
//     the per-pixel front query ("never behind").
//   * DepthField        — the variational depth field D(x,y) solved over the
//     bbox (Gauss–Seidel + Huber IRLS + the unilateral D >= F constraint).
//   * TapeField         — the film/tape depth field: geodesic propagation over
//     the stroke mask from dense seed zones, reach decay to the camera plane,
//     behind-candidate rejection, and the bridge classification for fill
//     sampling (same at()/cellDepth() query API as DepthField).
//   * clampGlueJitter() — cap the thickness jitter so a stuck sample cannot sink
//     behind the front.
// Legacy/utility (kept for reference and gate coverage, no longer used by the
// commit since the field replaced the Shepard sheet):
//   * Sheet / keepFrontmost.
//
// No Qt, no Vulkan: only the EDT array (mask::signedDistanceField) is passed in.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <queue>
#include <unordered_map>
#include <vector>

namespace splatglue {

// A 2D point in mask pixels (Y-down).
struct Pt2 {
    float x = 0.0f;
    float y = 0.0f;
};

// Integer pixel bbox of the region (edt <= 0). Returns false when the region is
// empty (all edt > 0) or the input is degenerate.
struct BBox {
    int x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    int width() const { return x1 - x0 + 1; }
    int height() const { return y1 - y0 + 1; }
};

inline bool regionBBox(const float *edt, int w, int h, BBox &bb) {
    if (!edt || w <= 0 || h <= 0)
        return false;
    int x0 = w, y0 = h, x1 = -1, y1 = -1;
    for (int y = 0; y < h; ++y) {
        const size_t row = size_t(y) * size_t(w);
        for (int x = 0; x < w; ++x) {
            if (edt[row + size_t(x)] <= 0.0f) {
                if (x < x0) x0 = x;
                if (x > x1) x1 = x;
                if (y < y0) y0 = y;
                if (y > y1) y1 = y;
            }
        }
    }
    if (x1 < x0 || y1 < y0)
        return false;
    bb = BBox{x0, y0, x1, y1};
    return true;
}

// Deterministic integer hash -> [0,1). Same input always yields the same value,
// so re-committing the same stroke never reshuffles the cloud. Line-for-line the
// same generator the spray uses (src/spray.hpp:sprayHash01), inlined here so the
// gate has no extra dependency.
inline float hash01(int a, int b) {
    uint32_t h = uint32_t(a) * 73856093u ^ uint32_t(b) * 19349663u;
    h ^= h >> 13;
    h *= 1274126177u;
    h ^= h >> 16;
    return float(h & 0x00FFFFFFu) / float(0x01000000u);
}

// Deterministically draw up to `N` points inside the region (edt <= 0) within
// `bb`, by rejection sampling the bbox. Each attempt hashes (nonce, attempt) to a
// pixel; a pixel is accepted only when edt <= 0, so no point ever lands outside
// the drawn area. `seed` (the advancing emission seed) is folded into the hash so
// repeated passes over the same region reshuffle. Bounded by `maxAttempts`; if the
// region is thin the result may hold fewer than N points (the caller fills with
// whatever it got). Appends to `out` and returns the number written this call.
inline int sampleRegion(const float *edt, int w, int h, const BBox &bb, int N, int nonce,
                        int maxAttempts, std::vector<Pt2> &out, uint32_t seed = 0) {
    if (!edt || w <= 0 || h <= 0 || N <= 0 || bb.width() <= 0 || bb.height() <= 0)
        return 0;
    const int start = int(out.size());
    const uint32_t n = uint32_t(nonce) ^ seed;
    int attempts = 0;
    while (int(out.size()) - start < N && attempts < maxAttempts) {
        const float u = hash01(int(n) + attempts * 131 + 1, attempts * 57 + 3);
        const float v = hash01(int(n) + attempts * 131 + 2, attempts * 57 + 5);
        int px = bb.x0 + int(std::min(size_t(bb.width() - 1), size_t(u * float(bb.width()))));
        int py = bb.y0 + int(std::min(size_t(bb.height() - 1), size_t(v * float(bb.height()))));
        ++attempts;
        if (edt[size_t(py) * size_t(w) + size_t(px)] <= 0.0f)
            out.push_back(Pt2{float(px), float(py)});
    }
    return int(out.size()) - start;
}

// Keep only the frontmost contact per screen cell (cellPx), so contacts on the
// BACK of a piece (e.g. the far face of a cube seen edge-on) do not pull the
// sheet to the middle. `depth` is along the view normal (dot(p, nView)) and the
// normal points toward the camera, so a LARGER depth is CLOSER -> it wins.
inline void keepFrontmost(std::vector<Pt2> &px, std::vector<float> &depth, float cellPx) {
    if (px.size() < 2 || cellPx <= 0.0f)
        return;
    std::unordered_map<int64_t, int> best; // cell key -> index into ox/od
    std::vector<Pt2> ox;
    std::vector<float> od;
    ox.reserve(px.size());
    od.reserve(px.size());
    for (size_t i = 0; i < px.size(); ++i) {
        const int64_t cx = int64_t(std::floor(px[i].x / cellPx));
        const int64_t cy = int64_t(std::floor(px[i].y / cellPx));
        const int64_t key = (cx << 32) ^ (cy & int64_t(0xffffffffu));
        auto it = best.find(key);
        if (it == best.end()) {
            best[key] = int(ox.size());
            ox.push_back(px[i]);
            od.push_back(depth[i]);
        } else if (depth[i] > od[size_t(it->second)]) {
            od[size_t(it->second)] = depth[i];
            ox[size_t(it->second)] = px[i];
        }
    }
    px.swap(ox);
    depth.swap(od);
}

// --- Front-stick (plan "splat-glue-front-stick") --------------------------
// Where a sample's camera ray hits existing mass (the SDF surface or a
// pre-stroke splat), the new splat must land ON that front surface, never
// behind it. Where there is no mass the sample keeps following the Shepard
// sheet (camera-plane continuation). Depth is along the view normal
// (dot(p, nView)), nView points toward the camera, so a LARGER depth is CLOSER.

// Max back-sink of a stuck splat's centre, as a fraction of its radius. Small
// enough that the disc is still clearly in front of the mass (a sunk disc keeps
// its front cap visible); large enough to let the stroke "bite" into the relief
// a little instead of floating perfectly on it.
inline constexpr float kGlueSinkRadiusFrac = 0.5f;

// --- Depth field (plan "splat-glue-depth-field") --------------------------
// The old per-pixel rule (hasFront ? dFront : sheet) forced the mass onto the
// surface where there was a contact and snapped it to the camera plane in the
// void, with a hard break between the two. The field replaces it with a single
// smooth D(x,y) over the stroke bbox solving
//     min_D  sum_c mu (D_c - Dcam)^2 + sum_(c,n) (D_c - D_n)^2
//            + sum_{c in contacts} rho_sigma(D_c - F_c),   s.t.  D_c >= F_c
// where F_c is the front-most contact depth per cell, Dcam the camera-plane
// depth at the cursor. mu is the (weak) pull back to the camera plane; contacts
// are a soft local "bite" (Huber-rho, finite influence) rather than a hard
// Dirichlet pin, so the field can still evolve into a cylinder; the unilateral
// D_c = max(D_c, F_c) is the exact "never behind" guarantee, applied every sweep.
//
// Grid resolution (cells per bbox axis). 96 over a full-screen stroke is ~ a few
// px per cell; the field solve is one-time (mouse-up) and cheap at this size.
inline constexpr int kGlueFieldGrid = 96;
// Gauss–Seidel sweeps per IRLS reweight. 200 converges the membrane (mu small).
inline constexpr int kGlueFieldIters = 200;
// IRLS outer iterations: each re-solves with the Huber weights from the last
// residuals, so an isolated behind contact is progressively down-weighted.
inline constexpr int kGlueFieldIrls = 4;
// Camera-plane weight mu. Small = the void relaxes slowly to the camera plane
// (longer glue reach); large = snaps back fast (shorter reach). 1/mu is the
// effective "gluing strength".
inline constexpr float kGlueCamWeight = 0.02f;
// Huber scale as a fraction of the contact-depth spread (Fmax - Fmin), with a
// voxel-scale floor applied by the caller. Larger = more tolerant (keeps more
// legitimate depth variation); smaller = rejects more aggressively.
inline constexpr float kGlueRobustScaleFrac = 0.15f;

// Clamp the symmetric thickness jitter so a STUCK sample's centre never sinks
// more than `sink` behind the front. `rayDotN` = dot(unit ray dir, nView); since
// cursorRay returns an already-normalised rd this is a pure cosine and a jitter
// of `wz` along the ray changes the depth by exactly `wz * rayDotN`. For a ray
// heading into the scene rayDotN <= 0, so a positive (backward) jitter lowers
// the depth; requiring depth >= dFront - sink gives wz <= sink / |rayDotN|.
// Forward jitter (toward the camera, negative here) is always allowed. With a
// grazing ray (|rayDotN| ~ 0) the cap is huge, which is correct: a step along
// the ray barely changes depth there. Returns the effective jitter.
inline float clampGlueJitter(float jitter, float rayDotN, float sink) {
    const float cap = sink / std::max(std::fabs(rayDotN), 1e-6f);
    return std::min(jitter, cap);
}

// One pre-stroke splat projected to a mask pixel with its disk radius (see
// commitSplatGlueStroke). `depth` is dot(pos, nView), so larger = closer.
struct ProjSplat {
    float x = 0.0f;        // mask pixel (device px, Y-down)
    float y = 0.0f;
    float depth = 0.0f;    // dot(pos, nView); larger = closer
    float radiusPx = 1.0f; // projected disk radius (mask px)
};

// Front-most (largest depth) projected splat covering the sample pixel. Coverage
// uses max(radiusPx, tolPx) where tolPx is the brush screen radius: an exact-disk
// test misses samples that fall between two dabs, and that miss is exactly what
// let the mass sink behind the existing surface. Returns false (leaving
// `depthOut` untouched) when no splat covers the pixel. This is the per-pixel
// "never behind" query the user asked for: evaluate the contacts near the
// sample and keep the drawing depth in front of all of them.
inline bool frontSplatDepth(const std::vector<ProjSplat> &proj, float sx, float sy, float tolPx,
                            float &depthOut) {
    bool found = false;
    float best = 0.0f;
    for (const ProjSplat &p : proj) {
        const float dx = sx - p.x, dy = sy - p.y;
        const float tol = std::max(p.radiusPx, tolPx);
        if (dx * dx + dy * dy > tol * tol)
            continue;
        if (!found || p.depth > best) {
            best = p.depth;
            found = true;
        }
    }
    if (found)
        depthOut = best;
    return found;
}

// Rasterise the projected contacts into an R x R contact grid over `bb`. Each
// contact marks every cell whose CENTRE is within max(radiusPx, tolPx) of it
// (same coverage the per-pixel frontSplatDepth uses), keeping the FRONT-most
// (max) depth per cell (larger depth = closer). `F`/`mask` are sized to R*R
// row-major (index = y*R + x); mask[c] != 0 means cell c holds a contact. Cells
// with no contact keep mask 0 and F 0 (unused by the solver).
inline void rasterizeContacts(const std::vector<ProjSplat> &proj, const BBox &bb, int R, float tolPx,
                              std::vector<float> &F, std::vector<uint8_t> &mask) {
    F.assign(size_t(R) * size_t(R), 0.0f);
    mask.assign(size_t(R) * size_t(R), 0);
    if (R < 2 || bb.width() <= 0 || bb.height() <= 0)
        return;
    const float bw = float(bb.x1 - bb.x0); // span in px between grid corners
    const float bh = float(bb.y1 - bb.y0);
    const float sx0 = float(bb.x0), sy0 = float(bb.y0);
    for (const ProjSplat &p : proj) {
        const float tol = std::max(p.radiusPx, tolPx);
        // Cell-index range whose centres can fall within `tol` of the contact.
        // Guard against the degenerate 0-span bbox (all cells collapse to one).
        const float gxs = bw > 0.0f ? float(R - 1) / bw : 0.0f;
        const float gys = bh > 0.0f ? float(R - 1) / bh : 0.0f;
        const int i0 = std::max(0, int(std::floor((p.x - tol - sx0) * gxs)));
        const int i1 = std::min(R - 1, int(std::ceil((p.x + tol - sx0) * gxs)));
        const int j0 = std::max(0, int(std::floor((p.y - tol - sy0) * gys)));
        const int j1 = std::min(R - 1, int(std::ceil((p.y + tol - sy0) * gys)));
        for (int j = j0; j <= j1; ++j) {
            const float cy = sy0 + (bh > 0.0f ? bh * float(j) / float(R - 1) : 0.0f);
            for (int i = i0; i <= i1; ++i) {
                const float cx = sx0 + (bw > 0.0f ? bw * float(i) / float(R - 1) : 0.0f);
                const float dx = cx - p.x, dy = cy - p.y;
                if (dx * dx + dy * dy > tol * tol)
                    continue;
                const size_t idx = size_t(j) * size_t(R) + size_t(i);
                if (!mask[idx] || p.depth > F[idx]) {
                    F[idx] = p.depth;
                    mask[idx] = 1;
                }
            }
        }
    }
}

// Variational depth field D(x,y) over the stroke bbox. See the constants above
// for the model. Deterministic: a fixed sweep order, no RNG, so re-committing
// the same stroke yields the identical field. Build from the rasterised contact
// grid, the camera-plane depth and the Huber scale; then query bilinearly in
// mask pixels with at(sx, sy).
class DepthField {
public:
    void build(const std::vector<float> &F, const std::vector<uint8_t> &mask, const BBox &bb,
               float Dcam, float sigma, float camWeight = kGlueCamWeight) {
        bb_ = bb;
        R_ = kGlueFieldGrid;
        const size_t n = size_t(R_) * size_t(R_);
        D_.assign(n, Dcam);
        rejected_ = 0;
        // Defensive: a mismatched grid is treated as "no contacts".
        const bool ok = F.size() == n && mask.size() == n;
        std::vector<float> w(n, 0.0f);
        bool any = false;
        if (ok) {
            for (size_t c = 0; c < n; ++c)
                if (mask[c]) {
                    w[c] = 1.0f;
                    any = true;
                }
        }
        if (!any) {
            stats(Dcam);
            return;
        }

        const float mu = std::max(1e-4f, camWeight);
        const float sig = std::max(sigma, 1e-6f);
        for (int irls = 0; irls < kGlueFieldIrls; ++irls) {
            for (int it = 0; it < kGlueFieldIters; ++it) {
                for (int j = 0; j < R_; ++j) {
                    for (int i = 0; i < R_; ++i) {
                        const size_t c = size_t(j) * size_t(R_) + size_t(i);
                        const float self = D_[c];
                        // Neumann boundaries: a missing neighbour copies the cell
                        // itself, so a contact continues outward into the void
                        // instead of snapping the border to the camera plane.
                        float S = 0.0f;
                        S += (i > 0) ? D_[c - 1] : self;
                        S += (i < R_ - 1) ? D_[c + 1] : self;
                        S += (j > 0) ? D_[c - R_] : self;
                        S += (j < R_ - 1) ? D_[c + R_] : self;
                        float num = mu * Dcam + S; // deg == 4 (in-grid edges)
                        float den = mu + 4.0f;
                        if (mask[c]) {
                            num += w[c] * F[c];
                            den += w[c];
                        }
                        float v = num / den;
                        // Unilateral "never behind": only ever raises, so an
                        // outlier far behind cannot be pulled up nor drag its
                        // neighbourhood down.
                        if (mask[c] && v < F[c])
                            v = F[c];
                        D_[c] = v;
                    }
                }
            }
            // IRLS: Huber weight from the last residual (D_c - F_c >= 0). A
            // behind outlier has a large residual against the (ahead) field, so
            // sigma/|r| shrinks and it stops pulling the neighbourhood.
            if (ok) {
                for (size_t c = 0; c < n; ++c) {
                    if (!mask[c])
                        continue;
                    const float r = D_[c] - F[c];
                    w[c] = (r <= sig) ? 1.0f : sig / std::max(r, 1e-6f);
                }
            }
        }
        // Count the isolated breaks the robust loss rejected: contact cells whose
        // solved depth ended up more than 2*sigma ahead of their own contact.
        if (ok) {
            const float brk = 2.0f * sig;
            for (size_t c = 0; c < n; ++c)
                if (mask[c] && (D_[c] - F[c]) > brk)
                    ++rejected_;
        }
        stats(Dcam);
    }

    // Bilinear depth at a mask pixel, clamped to the bbox (so samples on the
    // border are defined). Degenerate 0-span bbox returns the single value.
    float at(float sx, float sy) const {
        const float bw = float(bb_.x1 - bb_.x0);
        const float bh = float(bb_.y1 - bb_.y0);
        float gx = bw > 0.0f ? (sx - float(bb_.x0)) / bw * float(R_ - 1) : 0.0f;
        float gy = bh > 0.0f ? (sy - float(bb_.y0)) / bh * float(R_ - 1) : 0.0f;
        gx = std::max(0.0f, std::min(float(R_ - 1), gx));
        gy = std::max(0.0f, std::min(float(R_ - 1), gy));
        const int i0 = int(std::floor(gx)), j0 = int(std::floor(gy));
        const int i1 = std::min(i0 + 1, R_ - 1), j1 = std::min(j0 + 1, R_ - 1);
        const float fx = gx - float(i0), fy = gy - float(j0);
        const float a = D_[size_t(j0) * size_t(R_) + size_t(i0)];
        const float b = D_[size_t(j0) * size_t(R_) + size_t(i1)];
        const float c = D_[size_t(j1) * size_t(R_) + size_t(i0)];
        const float d = D_[size_t(j1) * size_t(R_) + size_t(i1)];
        return (a * (1.0f - fx) + b * fx) * (1.0f - fy) + (c * (1.0f - fx) + d * fx) * fy;
    }

    float cellDepth(int i, int j) const {
        return D_[size_t(std::max(0, std::min(R_ - 1, j))) * size_t(R_) +
                  size_t(std::max(0, std::min(R_ - 1, i)))];
    }
    int gridSize() const { return R_; }

    float min() const { return min_; }
    float max() const { return max_; }
    float mean() const { return mean_; }
    // Contacts whose solved depth stayed far ahead of their own contact depth
    // (|D_c - F_c| > thresh): the isolated "breaks" the robust loss rejected.
    int rejected() const { return rejected_; }

private:
    void stats(float Dcam) {
        min_ = Dcam;
        max_ = Dcam;
        mean_ = Dcam;
        double sum = 0.0;
        for (size_t c = 0; c < D_.size(); ++c) {
            if (c == 0) {
                min_ = max_ = D_[c];
            } else {
                min_ = std::min(min_, D_[c]);
                max_ = std::max(max_, D_[c]);
            }
            sum += double(D_[c]);
        }
        if (!D_.empty())
            mean_ = float(sum / double(D_.size()));
    }

    int R_ = kGlueFieldGrid;
    BBox bb_{};
    std::vector<float> D_;
    float min_ = 0.0f, max_ = 0.0f, mean_ = 0.0f;
    int rejected_ = 0;
};

// --- Tape / film field (plan "glue-film-mode") --------------------------------
// Second glue algorithm beside DepthField: a commit-time film propagation over
// the completed stroke mask. Dense contact zones seed the film; it stretches
// through the mask from the seeds (geodesic, never through bbox background),
// relaxes to the camera plane after a reach distance, and passes in front of
// isolated candidate contacts that lie behind its extrapolated plane. Depth
// convention is identical to DepthField (along the view normal, larger =
// closer); a rejected behind-point never pulls the field down, and the later
// per-sample max(field, ownRayFront) clamp in the commit still guarantees a
// sample never lands behind its own ray front.
//
// Tunables (house style: named constexpr here, tuned via the gate):
//   * kTapeSeedAreaFrac — seed-area threshold as a multiple of the brush
//     footprint disk (pi * brushTolPx^2). > 1 so a single brush-tolerance disk
//     (one isolated splat / trace point) stays a candidate, while a coalesced
//     dense zone spanning more than one footprint seeds independently.
//   * kTapeReachNeutralRadii — film reach at glue strength 1.0, in brush radii
//     (brushTolPx units): reachPx = strength * this * brushTolPx. In film mode
//     the "Cola em profundidade" slider scales this reach instead of 1/mu.
//   * kTapeRefitRadiusCells — accepted-candidate plane refit window (cells).
//   * kTapeSmoothIters/Blend — light Jacobi smoothing over claimed
//     non-anchor mask cells after the decay assignment.
//   * kTapeBridgeFillSpacingFrac — bridge-fill target spacing, as a multiple
//     of the new splat radius in px (budget helper below).
inline constexpr float kTapeSeedAreaFrac = 1.5f;
inline constexpr float kTapeReachNeutralRadii = 6.0f;
inline constexpr int kTapeRefitRadiusCells = 6;
inline constexpr int kTapeSmoothIters = 2;
inline constexpr float kTapeSmoothBlend = 0.5f;
inline constexpr float kTapeBridgeFillSpacingFrac = 1.0f;

// Per-cell classification of a TapeField, exposed for the bridge-fill sampler
// (samples are restricted to Bridge cells inside the stroke mask) and for the
// glue/tape debug log.
enum class TapeCellClass : uint8_t {
    Outside = 0,   // not inside the stroke mask (impassable, stays Dcam)
    Unclaimed = 1, // inside the mask but reached by no seed front (stays Dcam)
    Film = 2,      // claimed stretched film (non-anchor)
    Anchor = 3,    // seed-zone cell or accepted candidate contact
    Bridge = 4,    // rejected candidate contact (film passes in front of it)
};

// A local depth plane D(x,y) = a + b*x + c*y in mask pixels.
struct TapePlane {
    float a = 0.0f, b = 0.0f, c = 0.0f;
    float eval(float x, float y) const { return a + b * x + c * y; }
};

namespace detail {

// Least-squares plane fit over (xs[i], ys[i], ds[i]). Centered normal
// equations; a degenerate (collinear/constant) set collapses to a flat plane
// through the mean depth (b = c = 0). Returns false only for an empty set.
inline bool fitTapePlane(const std::vector<float> &xs, const std::vector<float> &ys,
                         const std::vector<float> &ds, TapePlane &out) {
    const size_t n = xs.size();
    if (n == 0 || ys.size() != n || ds.size() != n)
        return false;
    double mx = 0.0, my = 0.0, md = 0.0;
    for (size_t i = 0; i < n; ++i) {
        mx += double(xs[i]);
        my += double(ys[i]);
        md += double(ds[i]);
    }
    mx /= double(n);
    my /= double(n);
    md /= double(n);
    double sxx = 0.0, sxy = 0.0, syy = 0.0, sxd = 0.0, syd = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const double dx = double(xs[i]) - mx;
        const double dy = double(ys[i]) - my;
        const double dd = double(ds[i]) - md;
        sxx += dx * dx;
        sxy += dx * dy;
        syy += dy * dy;
        sxd += dx * dd;
        syd += dy * dd;
    }
    const double det = sxx * syy - sxy * sxy;
    double b = 0.0, c = 0.0;
    // Relative degeneracy test: a near-collinear spread carries no slope info.
    if (det > 1e-9 * std::max(1.0, sxx * syy)) {
        b = (syy * sxd - sxy * syd) / det;
        c = (sxx * syd - sxy * sxd) / det;
    }
    out.a = float(md - b * mx - c * my);
    out.b = float(b);
    out.c = float(c);
    return true;
}

} // namespace detail

// Downsample the stroke mask (edt array, device px) to the R x R field grid:
// a cell is inside iff its centre pixel has edt <= 0. Cells outside the stroke
// are impassable for the tape propagation.
inline void rasterizeStrokeMask(const float *edt, int w, int h, const BBox &bb, int R,
                                std::vector<uint8_t> &maskOut) {
    maskOut.assign(R > 0 ? size_t(R) * size_t(R) : size_t(0), 0);
    if (!edt || w <= 0 || h <= 0 || R < 2 || bb.width() <= 0 || bb.height() <= 0)
        return;
    const float spanX = float(bb.x1 - bb.x0);
    const float spanY = float(bb.y1 - bb.y0);
    for (int j = 0; j < R; ++j) {
        const float sy = float(bb.y0) + (spanY > 0.0f ? spanY * float(j) / float(R - 1) : 0.0f);
        const int py = std::max(0, std::min(h - 1, int(std::lround(sy))));
        for (int i = 0; i < R; ++i) {
            const float sx = float(bb.x0) + (spanX > 0.0f ? spanX * float(i) / float(R - 1) : 0.0f);
            const int px = std::max(0, std::min(w - 1, int(std::lround(sx))));
            maskOut[size_t(j) * size_t(R) + size_t(i)] =
                edt[size_t(py) * size_t(w) + size_t(px)] <= 0.0f ? 1 : 0;
        }
    }
}

// Film/tape depth field D(x,y) over the stroke bbox, same query API as
// DepthField (at()/cellDepth()/gridSize()/min/max/mean) plus the tape
// classification (rejected()/accepted()/seedCount()/cellClass()/bridgeAtPixel())
// the bridge-fill sampler needs. Deterministic: fixed Dijkstra tie-breaks
// (smallest cumulative geodesic distance, then smallest cell index, then
// smallest predecessor index) and a fixed Jacobi sweep order, so re-committing
// the same stroke yields the identical field.
//
// Build inputs: the rasterised contact grid F/contactMask (as produced by
// rasterizeContacts at the same R), the stroke mask downsampled to the grid
// (rasterizeStrokeMask), the bbox, the scalar camera-plane prior Dcam, the
// brush screen tolerance (px, for the seed-area threshold), the film reach
// (px) and the candidate touch tolerance (world depth units; the caller
// derives it from voxel/splat scales). With no seed components the field is
// Dcam everywhere (the classic void case).
class TapeField {
public:
    void build(const std::vector<float> &F, const std::vector<uint8_t> &contactMask,
               const std::vector<uint8_t> &strokeMask, const BBox &bb, float Dcam, float brushTolPx,
               float reachPx, float touchTol) {
        bb_ = bb;
        rejected_ = 0;
        accepted_ = 0;
        seedCount_ = 0;
        bridgeCells_ = 0;
        anchorCells_ = 0;
        bridgeAreaPx2_ = 0.0f;
        // Infer R from the contact grid (a perfect square); the commit passes
        // the 96x96 classic grid, gates may use smaller grids.
        int R = kGlueFieldGrid;
        {
            const double root = std::sqrt(double(contactMask.size()));
            const int ri = int(std::lround(root));
            if (ri >= 2 && size_t(ri) * size_t(ri) == contactMask.size())
                R = ri;
        }
        R_ = R;
        const size_t n = size_t(R_) * size_t(R_);
        D_.assign(n, Dcam);
        class_.assign(n, TapeCellClass::Outside);
        const bool ok = F.size() == n && contactMask.size() == n && strokeMask.size() == n &&
                        R_ >= 2;
        if (!ok) {
            for (size_t c = 0; c < n; ++c)
                class_[c] = strokeMask.size() == n && strokeMask[c] ? TapeCellClass::Unclaimed
                                                                    : TapeCellClass::Outside;
            stats(Dcam);
            return;
        }

        const float spanX = float(bb.x1 - bb.x0);
        const float spanY = float(bb.y1 - bb.y0);
        // Effective cell pitch in px (a 0-span axis collapses every centre onto
        // one pixel; treat its pitch as 1 px so areas/steps stay finite).
        const float pitchX = spanX > 0.0f ? spanX / float(R_ - 1) : 1.0f;
        const float pitchY = spanY > 0.0f ? spanY / float(R_ - 1) : 1.0f;
        auto centreX = [&](int i) { return float(bb.x0) + (spanX > 0.0f ? spanX * float(i) / float(R_ - 1) : 0.0f); };
        auto centreY = [&](int j) { return float(bb.y0) + (spanY > 0.0f ? spanY * float(j) / float(R_ - 1) : 0.0f); };
        auto cellIdx = [&](int i, int j) { return size_t(j) * size_t(R_) + size_t(i); };

        // 1. Seed components: 4-connected components of contact ∩ mask cells,
        //    in deterministic raster-scan order. A component is a seed when its
        //    area (px^2, cell pitch from the bbox span) reaches
        //    kTapeSeedAreaFrac brush footprints; smaller components are only
        //    candidate contacts the film must touch-test.
        std::vector<int> compId(n, -1);
        std::vector<std::vector<int>> comps;
        const int ndx[4] = {-1, 1, 0, 0};
        const int ndy[4] = {0, 0, -1, 1};
        for (int j = 0; j < R_; ++j) {
            for (int i = 0; i < R_; ++i) {
                const size_t c = cellIdx(i, j);
                if (!contactMask[c] || !strokeMask[c] || compId[c] >= 0)
                    continue;
                const int id = int(comps.size());
                std::vector<int> cells;
                std::vector<int> stack{int(c)};
                compId[c] = id;
                while (!stack.empty()) {
                    const int cur = stack.back();
                    stack.pop_back();
                    cells.push_back(cur);
                    const int ci = cur % R_, cj = cur / R_;
                    for (int k = 0; k < 4; ++k) {
                        const int ni = ci + ndx[k], nj = cj + ndy[k];
                        if (ni < 0 || ni >= R_ || nj < 0 || nj >= R_)
                            continue;
                        const size_t nc = cellIdx(ni, nj);
                        if (contactMask[nc] && strokeMask[nc] && compId[nc] < 0) {
                            compId[nc] = id;
                            stack.push_back(int(nc));
                        }
                    }
                }
                comps.push_back(std::move(cells));
            }
        }
        const float tol = std::max(brushTolPx, 1e-3f);
        const float kPi = 3.14159265358979323846f;
        const float footprintPx2 = kPi * tol * tol;
        const float seedAreaPx2 = kTapeSeedAreaFrac * footprintPx2;
        const float cellAreaPx2 = pitchX * pitchY;

        // 2. Seed planes: least-squares plane per seed component.
        std::vector<char> isSeedCell(n, 0);
        std::vector<int> compSeedIdx(comps.size(), -1);
        std::vector<TapePlane> seedPlanes;
        for (size_t cid = 0; cid < comps.size(); ++cid) {
            const float areaPx2 = float(comps[cid].size()) * cellAreaPx2;
            if (areaPx2 + 1e-6f < seedAreaPx2)
                continue; // candidate-only component
            std::vector<float> xs, ys, ds;
            xs.reserve(comps[cid].size());
            ys.reserve(comps[cid].size());
            ds.reserve(comps[cid].size());
            for (int cell : comps[cid]) {
                isSeedCell[size_t(cell)] = 1;
                xs.push_back(centreX(cell % R_));
                ys.push_back(centreY(cell / R_));
                ds.push_back(F[size_t(cell)]);
            }
            TapePlane plane;
            detail::fitTapePlane(xs, ys, ds, plane); // flat mean when degenerate
            compSeedIdx[cid] = int(seedPlanes.size());
            seedPlanes.push_back(plane);
        }
        seedCount_ = int(seedPlanes.size());
        if (seedPlanes.empty()) {
            // No seeds: the film never starts; Dcam everywhere (void case).
            for (size_t c = 0; c < n; ++c)
                class_[c] = strokeMask[c] ? TapeCellClass::Unclaimed : TapeCellClass::Outside;
            stats(Dcam);
            return;
        }

        // 3. Multi-source Dijkstra over mask cells (4-neighbour, cost = cell
        //    pitch in px). Each cell is claimed by the front with the smallest
        //    cumulative geodesic distance from its seed; ties break by cell
        //    index (priority queue) and then by predecessor index (relaxation).
        //    The claiming lineage carries its anchor plane and s = geodesic
        //    distance since the last anchor on that path.
        const float kInf = std::numeric_limits<float>::infinity();
        std::vector<float> bestDist(n, kInf), sinceAnchor(n, kInf);
        std::vector<int> owner(n, -1), pred(n, -1);
        std::vector<TapePlane> planes(n);
        std::vector<char> claimed(n, 0), anchor(n, 0), bridge(n, 0);
        struct Entry {
            float dist;
            int cell;
        };
        struct EntryCmp {
            bool operator()(const Entry &a, const Entry &b) const {
                if (a.dist != b.dist)
                    return a.dist > b.dist; // min-heap
                return a.cell > b.cell;     // tie-break by cell index
            }
        };
        std::priority_queue<Entry, std::vector<Entry>, EntryCmp> pq;
        for (size_t cid = 0; cid < comps.size(); ++cid) {
            const int sidx = compSeedIdx[cid];
            if (sidx < 0)
                continue;
            for (int cell : comps[cid]) {
                const size_t c = size_t(cell);
                bestDist[c] = 0.0f;
                sinceAnchor[c] = 0.0f;
                owner[c] = sidx;
                planes[c] = seedPlanes[size_t(sidx)];
                pq.push(Entry{0.0f, cell});
            }
        }

        while (!pq.empty()) {
            const Entry e = pq.top();
            pq.pop();
            const int cell = e.cell;
            const size_t c = size_t(cell);
            if (claimed[c] || e.dist != bestDist[c])
                continue; // stale queue entry
            claimed[c] = 1;
            const int i = cell % R_, j = cell / R_;
            if (isSeedCell[c]) {
                anchor[c] = 1;
                sinceAnchor[c] = 0.0f;
            } else if (contactMask[c]) {
                // 4. Candidate touch test against the claiming front's plane.
                const float cx = centreX(i), cy = centreY(j);
                const float dpred = planes[c].eval(cx, cy);
                if (F[c] >= dpred - touchTol) {
                    // Accept: reset s and refit/extend the plane from the
                    // accepted contacts near the candidate (the candidate
                    // itself included); fallback keeps the previous gradient
                    // and shifts the intercept through the candidate depth.
                    anchor[c] = 1;
                    ++accepted_;
                    sinceAnchor[c] = 0.0f;
                    std::vector<float> xs, ys, ds;
                    for (int dj = -kTapeRefitRadiusCells; dj <= kTapeRefitRadiusCells; ++dj) {
                        const int nj = j + dj;
                        if (nj < 0 || nj >= R_)
                            continue;
                        for (int di = -kTapeRefitRadiusCells; di <= kTapeRefitRadiusCells; ++di) {
                            const int ni = i + di;
                            if (ni < 0 || ni >= R_)
                                continue;
                            const size_t nc = cellIdx(ni, nj);
                            const bool isCand = nc == c;
                            if (!isCand && !(anchor[nc] && contactMask[nc]))
                                continue;
                            xs.push_back(centreX(ni));
                            ys.push_back(centreY(nj));
                            ds.push_back(F[nc]);
                        }
                    }
                    TapePlane refit;
                    if (xs.size() >= 3 && detail::fitTapePlane(xs, ys, ds, refit)) {
                        planes[c] = refit;
                    } else {
                        TapePlane p = planes[c];
                        p.a = F[c] - p.b * cx - p.c * cy;
                        planes[c] = p;
                    }
                } else {
                    // Reject: the film passes in front of the point. Front state
                    // (plane, s) is unchanged and the cell is never clamped to
                    // its F below; the commit's per-sample front clamp still
                    // guarantees never-behind on that sample's own ray.
                    bridge[c] = 1;
                    ++rejected_;
                }
            }
            // Relax the 4-neighbours inside the mask in a fixed order.
            for (int k = 0; k < 4; ++k) {
                const int ni = i + ndx[k], nj = j + ndy[k];
                if (ni < 0 || ni >= R_ || nj < 0 || nj >= R_)
                    continue;
                const size_t nc = cellIdx(ni, nj);
                if (claimed[nc] || !strokeMask[nc])
                    continue;
                const float step = ndx[k] != 0 ? pitchX : pitchY;
                const float nd = bestDist[c] + step;
                const float ns = anchor[c] ? step : sinceAnchor[c] + step;
                // First reach (bestDist still inf; seed cells have dist 0 and
                // pred -1, so they are never overwritten by a longer path), a
                // strictly shorter path, or an equal path via a smaller
                // predecessor index (deterministic tie-break).
                const bool better =
                    !std::isfinite(bestDist[nc]) || nd < bestDist[nc] - 1e-6f ||
                    (std::fabs(nd - bestDist[nc]) <= 1e-6f && pred[nc] >= 0 && cell < pred[nc]);
                if (better) {
                    bestDist[nc] = nd;
                    sinceAnchor[nc] = ns;
                    owner[nc] = owner[c];
                    pred[nc] = cell;
                    planes[nc] = planes[c];
                    pq.push(Entry{nd, int(nc)});
                }
            }
        }

        // 5. Depth decay from the anchor plane toward Dcam over the reach:
        //    w = 1 at s = 0, smoothstep to 0 at s = reachPx. Unclaimed mask
        //    components (no reachable front) and outside cells stay Dcam.
        for (size_t c = 0; c < n; ++c) {
            if (!strokeMask[c]) {
                class_[c] = TapeCellClass::Outside;
                continue;
            }
            if (!claimed[c]) {
                class_[c] = TapeCellClass::Unclaimed;
                continue;
            }
            if (bridge[c]) {
                class_[c] = TapeCellClass::Bridge;
            } else if (anchor[c]) {
                class_[c] = TapeCellClass::Anchor;
            } else {
                class_[c] = TapeCellClass::Film;
            }
            const int i = int(c % size_t(R_)), j = int(c / size_t(R_));
            const float dpred = planes[c].eval(centreX(i), centreY(j));
            float w = 0.0f;
            if (anchor[c]) {
                w = 1.0f;
            } else if (reachPx > 1e-6f) {
                const float t = std::max(0.0f, std::min(1.0f, sinceAnchor[c] / reachPx));
                w = 1.0f - t * t * (3.0f - 2.0f * t); // 1 - smoothstep(t)
            }
            D_[c] = w * dpred + (1.0f - w) * Dcam;
        }

        // 6. Light smoothing: a few Jacobi passes over claimed non-anchor mask
        //    cells only (neighbours restricted to claimed mask cells, so the
        //    blur never crosses the mask edge). Accepted-anchor cells are then
        //    re-clamped D >= F; rejected bridge cells are deliberately not.
        for (int it = 0; it < kTapeSmoothIters; ++it) {
            const std::vector<float> prev = D_;
            for (int j = 0; j < R_; ++j) {
                for (int i = 0; i < R_; ++i) {
                    const size_t c = cellIdx(i, j);
                    if (!claimed[c] || anchor[c] || !strokeMask[c])
                        continue;
                    float sum = 0.0f;
                    int cnt = 0;
                    for (int k = 0; k < 4; ++k) {
                        const int ni = i + ndx[k], nj = j + ndy[k];
                        if (ni < 0 || ni >= R_ || nj < 0 || nj >= R_)
                            continue;
                        const size_t nc = cellIdx(ni, nj);
                        if (claimed[nc] && strokeMask[nc]) {
                            sum += prev[nc];
                            ++cnt;
                        }
                    }
                    if (cnt > 0)
                        D_[c] = prev[c] + kTapeSmoothBlend * (sum / float(cnt) - prev[c]);
                }
            }
        }
        for (size_t c = 0; c < n; ++c) {
            if (anchor[c] && contactMask[c])
                D_[c] = std::max(D_[c], F[c]);
        }

        for (size_t c = 0; c < n; ++c) {
            if (class_[c] == TapeCellClass::Bridge) {
                ++bridgeCells_;
                bridgeAreaPx2_ += cellAreaPx2;
            } else if (class_[c] == TapeCellClass::Anchor) {
                ++anchorCells_;
            }
        }
        stats(Dcam);
    }

    // Bilinear depth at a mask pixel, clamped to the bbox (same as DepthField).
    float at(float sx, float sy) const {
        if (D_.empty() || R_ < 2)
            return 0.0f;
        const float bw = float(bb_.x1 - bb_.x0);
        const float bh = float(bb_.y1 - bb_.y0);
        float gx = bw > 0.0f ? (sx - float(bb_.x0)) / bw * float(R_ - 1) : 0.0f;
        float gy = bh > 0.0f ? (sy - float(bb_.y0)) / bh * float(R_ - 1) : 0.0f;
        gx = std::max(0.0f, std::min(float(R_ - 1), gx));
        gy = std::max(0.0f, std::min(float(R_ - 1), gy));
        const int i0 = int(std::floor(gx)), j0 = int(std::floor(gy));
        const int i1 = std::min(i0 + 1, R_ - 1), j1 = std::min(j0 + 1, R_ - 1);
        const float fx = gx - float(i0), fy = gy - float(j0);
        const float a = D_[size_t(j0) * size_t(R_) + size_t(i0)];
        const float b = D_[size_t(j0) * size_t(R_) + size_t(i1)];
        const float c = D_[size_t(j1) * size_t(R_) + size_t(i0)];
        const float d = D_[size_t(j1) * size_t(R_) + size_t(i1)];
        return (a * (1.0f - fx) + b * fx) * (1.0f - fy) + (c * (1.0f - fx) + d * fx) * fy;
    }

    float cellDepth(int i, int j) const {
        if (D_.empty())
            return 0.0f;
        return D_[size_t(std::max(0, std::min(R_ - 1, j))) * size_t(R_) +
                   size_t(std::max(0, std::min(R_ - 1, i)))];
    }
    int gridSize() const { return R_; }

    float min() const { return min_; }
    float max() const { return max_; }
    float mean() const { return mean_; }
    // Candidate contacts the claiming front rejected (behind its plane by more
    // than the touch tolerance): the isolated "falhas" the film passed over.
    int rejected() const { return rejected_; }
    // Candidate contacts accepted as new anchors (s reset, plane refit).
    int accepted() const { return accepted_; }
    // Dense contact zones that seeded the film.
    int seedCount() const { return seedCount_; }
    int bridgeCells() const { return bridgeCells_; }
    int anchorCells() const { return anchorCells_; }
    // Total bridge area in px^2 (bridge cells x pitchX*pitchY at build time).
    float bridgeAreaPx2() const { return bridgeAreaPx2_; }

    TapeCellClass cellClass(int i, int j) const {
        if (class_.empty())
            return TapeCellClass::Outside;
        return class_[size_t(std::max(0, std::min(R_ - 1, j))) * size_t(R_) +
                     size_t(std::max(0, std::min(R_ - 1, i)))];
    }
    bool isBridgeCell(int i, int j) const { return cellClass(i, j) == TapeCellClass::Bridge; }
    bool isAnchorCell(int i, int j) const { return cellClass(i, j) == TapeCellClass::Anchor; }

    // Nearest-cell bridge query at a mask pixel (fill-sampler membership test).
    bool bridgeAtPixel(float sx, float sy) const {
        if (class_.empty() || R_ < 2)
            return false;
        const float bw = float(bb_.x1 - bb_.x0);
        const float bh = float(bb_.y1 - bb_.y0);
        float gx = bw > 0.0f ? (sx - float(bb_.x0)) / bw * float(R_ - 1) : 0.0f;
        float gy = bh > 0.0f ? (sy - float(bb_.y0)) / bh * float(R_ - 1) : 0.0f;
        gx = std::max(0.0f, std::min(float(R_ - 1), gx));
        gy = std::max(0.0f, std::min(float(R_ - 1), gy));
        const int i = int(std::lround(gx)), j = int(std::lround(gy));
        return isBridgeCell(i, j);
    }

private:
    void stats(float Dcam) {
        min_ = Dcam;
        max_ = Dcam;
        mean_ = Dcam;
        double sum = 0.0;
        for (size_t c = 0; c < D_.size(); ++c) {
            if (c == 0) {
                min_ = max_ = D_[c];
            } else {
                min_ = std::min(min_, D_[c]);
                max_ = std::max(max_, D_[c]);
            }
            sum += double(D_[c]);
        }
        if (!D_.empty())
            mean_ = float(sum / double(D_.size()));
    }

    int R_ = kGlueFieldGrid;
    BBox bb_{};
    std::vector<float> D_;
    std::vector<TapeCellClass> class_;
    float min_ = 0.0f, max_ = 0.0f, mean_ = 0.0f;
    int rejected_ = 0;
    int accepted_ = 0;
    int seedCount_ = 0;
    int bridgeCells_ = 0;
    int anchorCells_ = 0;
    float bridgeAreaPx2_ = 0.0f;
};

// Bridge-fill budget (plan Task 2): one extra splat per spacing^2 of bridge
// area, spacing ~= kTapeBridgeFillSpacingFrac new-splat radii (px). The caller
// additionally hard-bounds by the remaining per-stroke cap.
inline int tapeBridgeFillBudget(float bridgeAreaPx2, float splatRadiusPx) {
    if (bridgeAreaPx2 <= 0.0f || splatRadiusPx <= 0.0f)
        return 0;
    const float spacing = std::max(1.0f, kTapeBridgeFillSpacingFrac * splatRadiusPx);
    return std::max(0, int(std::lround(double(bridgeAreaPx2) / (double(spacing) * double(spacing)))));
}

// Deterministically draw up to `N` extra points inside bridge-classified tape
// cells ∩ the stroke region (edt <= 0), by rejection sampling the bbox — the
// bridge counterpart of sampleRegion. Appends to `out` (the caller appends to
// the base sample list before placement, so front clamp / jitter / oracle
// apply uniformly) and returns the number written this call.
inline int sampleTapeBridge(const float *edt, int w, int h, const BBox &bb, const TapeField &tape,
                            int N, int nonce, int maxAttempts, std::vector<Pt2> &out,
                            uint32_t seed = 0) {
    if (!edt || w <= 0 || h <= 0 || N <= 0 || bb.width() <= 0 || bb.height() <= 0)
        return 0;
    const int start = int(out.size());
    const uint32_t nN = uint32_t(nonce) ^ seed;
    int attempts = 0;
    while (int(out.size()) - start < N && attempts < maxAttempts) {
        const float u = hash01(int(nN) + attempts * 131 + 1, attempts * 57 + 3);
        const float v = hash01(int(nN) + attempts * 131 + 2, attempts * 57 + 5);
        int px = bb.x0 + int(std::min(size_t(bb.width() - 1), size_t(u * float(bb.width()))));
        int py = bb.y0 + int(std::min(size_t(bb.height() - 1), size_t(v * float(bb.height()))));
        ++attempts;
        if (edt[size_t(py) * size_t(w) + size_t(px)] <= 0.0f &&
            tape.bridgeAtPixel(float(px), float(py)))
            out.push_back(Pt2{float(px), float(py)});
    }
    return int(out.size()) - start;
}

// A Shepard (inverse-distance-weighting) depth sheet over the region bbox. Each
// contact contributes its depth (along the view normal, model space) at its
// screen pixel; the sheet blends them with a constant `priorDepth` (the camera
// plane) so that where there are no contacts the sheet stays on the prior. With
// no contacts at all, at() returns the prior everywhere. G=64 grid, bilinear.
class Sheet {
public:
    static constexpr int kG = 64;

    void build(const std::vector<Pt2> &contacts, const std::vector<float> &depths,
               const BBox &bb, float priorDepth) {
        bb_ = bb;
        prior_ = priorDepth;
        contacts_ = contacts;
        depths_ = depths;
        grid_.assign(size_t(kG) * size_t(kG), priorDepth);
        if (contacts_.empty())
            return;

        const float bx0 = float(bb.x0), bx1 = float(bb.x1);
        const float by0 = float(bb.y0), by1 = float(bb.y1);
        const float diagPx = std::sqrt((bx1 - bx0) * (bx1 - bx0) + (by1 - by0) * (by1 - by0));
        // The camera plane is a FLEXIBLE prior: keep its weight low (large
        // priorDist) so the front contacts dominate where they exist (glue) and
        // the sheet only relaxes back to the camera plane in the void (create),
        // with a smooth transition. A strong prior (small priorDist) would pin
        // the sheet to the middle of the piece and stop it sticking.
        const float priorDist = std::max(1.0f, 1.0f * diagPx);
        const float rGrid = std::max(2.0f, 0.5f * std::max(bx1 - bx0, by1 - by0));
        const float rGrid2 = rGrid * rGrid;
        const float w0 = 1.0f / (priorDist * priorDist + rGrid2);

        for (int j = 0; j < kG; ++j) {
            const float sy = by0 + (by1 - by0) * float(j) / float(kG - 1);
            for (int i = 0; i < kG; ++i) {
                const float sx = bx0 + (bx1 - bx0) * float(i) / float(kG - 1);
                float wsum = w0, dsum = w0 * prior_;
                for (size_t c = 0; c < contacts_.size(); ++c) {
                    const float dx = sx - contacts_[c].x, dy = sy - contacts_[c].y;
                    const float w = 1.0f / (dx * dx + dy * dy + rGrid2);
                    wsum += w;
                    dsum += w * depths_[c];
                }
                grid_[size_t(j) * size_t(kG) + size_t(i)] = dsum / wsum;
            }
        }
    }

    float at(float sx, float sy) const {
        if (contacts_.empty())
            return prior_;
        const float bx0 = float(bb_.x0), bx1 = float(bb_.x1);
        const float by0 = float(bb_.y0), by1 = float(bb_.y1);
        float gx = (sx - bx0) / (bx1 - bx0) * float(kG - 1);
        float gy = (sy - by0) / (by1 - by0) * float(kG - 1);
        gx = std::max(0.0f, std::min(float(kG - 1), gx));
        gy = std::max(0.0f, std::min(float(kG - 1), gy));
        const int i0 = int(std::floor(gx)), j0 = int(std::floor(gy));
        const int i1 = std::min(i0 + 1, kG - 1), j1 = std::min(j0 + 1, kG - 1);
        const float fx = gx - float(i0), fy = gy - float(j0);
        const float a = grid_[size_t(j0) * size_t(kG) + size_t(i0)];
        const float b = grid_[size_t(j0) * size_t(kG) + size_t(i1)];
        const float c = grid_[size_t(j1) * size_t(kG) + size_t(i0)];
        const float d = grid_[size_t(j1) * size_t(kG) + size_t(i1)];
        return (a * (1.0f - fx) + b * fx) * (1.0f - fy) + (c * (1.0f - fx) + d * fx) * fy;
    }

    bool empty() const { return contacts_.empty(); }

private:
    BBox bb_{};
    float prior_ = 0.0f;
    std::vector<Pt2> contacts_;
    std::vector<float> depths_;
    std::vector<float> grid_;
};

} // namespace splatglue