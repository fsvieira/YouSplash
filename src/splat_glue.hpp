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
//   * TapeField         — the film/tape depth field: planar patches grown
//     from dense contact zones (kept purely to select trustworthy supports),
//     an elastic (slope-limited harmonic) membrane pinned at those supports
//     over geodesic spans between patches, and the contact-free span
//     (bridge) classification for fill sampling (same at()/cellDepth() query
//     API as DepthField).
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

// --- Tape / film field (plan "glue-film-elastic-mesh") ----------------------
// Second glue algorithm beside DepthField: a commit-time film over the
// completed stroke mask built from planar patches in the contact zones.
// Sparse contacts are inliers only — an isolated point never seeds a plane.
// Depth convention is identical to DepthField (along the view normal, larger =
// closer); a shadowed behind-point never pulls the field down, and the later
// per-sample max(field, ownRayFront) clamp in the commit still guarantees a
// sample never lands behind its own ray front.
//
// Model (three stages):
//   1. Planar patches: deterministic region growing over contact∩mask cells
//      (densest seed first, residual-gated against a refitted plane), accepted
//      only with footprint-scale support area, then merged when their planes
//      coincide over both supports (coplanar patches become one patch with
//      several support clusters; intersecting planes never merge).
//   2. Eligibility: per patch-support geodesic distances through the mask;
//      a patch is eligible within its reach or on a geodesic span between
//      two supports (different patches, or distinct clusters of one merged
//      patch). Span geometry uses hole-filled support entities (jitter
//      perforations must not shatter a support into fragments) and a
//      pitch-scaled span tolerance, without which spans vanish on
//      anisotropic grids and mid-gap cells fall to the cursor plane.
//      Eligibility only gates the camera-plane tail pull and the
//      cell classification — no plane is ever extrapolated into the field.
//      Patch planes survive solely as the merge-coincidence test of stage 1.
//   3. Elastic mesh: a slope-limited harmonic membrane over mask cells
//      only, initialised at Dcam and relaxed by alternating-direction
//      Gauss-Seidel sweeps. The membrane is solved in the inverse axial
//      depth W = 1/(camD - D) (camD = the camera centre's D along the view
//      normal; see build's camD parameter): under perspective projection a
//      straight 3D segment or plane is affine in W over the screen, so a
//      W-harmonic connection between two contact zones is stretched
//      straight from A to B in 3D — a D-harmonic one would bow off the
//      segment (slack in perspective, however straight it looks head-on).
//      Patch-support cells attract the membrane to their own contact
//      depth F (pin weight) and are clamped D >= F, so the mesh descends
//      to a surface behind the cursor plane and never falls behind a
//      support; a camera-plane pull applies only in non-eligible tails
//      (never on spans, so gaps cannot dip to Dcam); non-support
//      candidates are slope-limited against their neighbours (in D
//      units), so the gap between two contact zones becomes the straight
//      ruled surface joining them instead of a front-plane plateau or a
//      slack bow. Contact-free span cells are the bridge cells the
//      bridge-fill sampler draws from.
//
// Tunables (house style: named constexpr here, tuned via the gate):
//   * kTapePatchMinAreaFrac — patch support-area threshold as a multiple of
//     the brush footprint disk (pi * brushTolPx^2). > 1 so a single
//     brush-tolerance disk (one isolated splat / trace point) stays an
//     unassigned (shadowed/inlier) contact instead of seeding a plane.
//   * kTapeReachNeutralRadii — film reach at glue strength 1.0, in brush
//     radii (brushTolPx units): reachPx = strength * this * brushTolPx. In
//     film mode the "Cola em profundidade" slider scales this reach instead
//     of 1/mu; reach now drives eligibility and the tail-pull ramp.
//   * kTapePatchGrowRadiusCells — local window (cells) from which a growth
//     seed's initial plane is fitted before region growing.
//   * kTapeMaxPatches — deterministic cap on accepted patches (support area
//     descending; the rest stay unassigned), bounding the per-patch geodesic
//     work on the grid.
//   * kTapePatchEigenRegFrac — eigenvalue regularisation scale for degenerate
//     supports, in units of the mean cell pitch squared: the gradient along a
//     poorly supported covariance axis is shrunk toward 0 (a point-like
//     support collapses to a flat plane through its mean depth).
//   * kTapeRelaxIters — fixed Gauss-Seidel sweep count for the elastic
//     membrane (alternating direction per pass); sized from the gate so a
//     ~50-cell gap converges to the straight harmonic ramp between its
//     supports (the low-frequency GS modes of a long channel decay slowly
//     from the Dcam initialisation — 200 sweeps leaves the mid-gap sagging
//     well below the ramp).
//   * kTapePinWeight — support attraction weight: a patch-support cell's
//     candidate is pulled toward its own contact depth F with this weight
//     against its membrane/tail terms (plus the D >= F clamp), so supports
//     hold their depth even when a nearer support sits next door.
//   * kTapeElasticStepMul — elasticity (slope limit) for non-support cells
//     as a multiple of the touch tolerance tolGrow (which already carries
//     the commit's half-thickness noise floor): a candidate may sit at
//     most this far outside its in-mask neighbours' depth range. Support
//     cells are exempt after pinning, so real steps stay sharp.
//   * kTapeTailMuMax — camera-plane pull weight far into a tail (ramping in
//     beyond the reach); eligible cells (incl. spans) carry weight 0.
//   * kTapeBridgeFillSpacingFrac — bridge-fill target spacing, as a multiple
//     of the new splat radius in px (budget helper below).
//   * kTapeContactNoiseFrac — growth/merge tolerance as a fraction of the
//     brush half-thickness (the commit folds it into the touch tolerance it
//     passes): rasterised contacts are existing splat *centres* with
//     ±halfThick thickness jitter, so plane residuals on real data are a
//     sizeable fraction of halfThick, not of the splat radius. Without this
//     floor region growing stalls inside single contact disks.
inline constexpr float kTapeContactNoiseFrac = 0.75f;
inline constexpr float kTapePatchMinAreaFrac = 1.5f;
inline constexpr float kTapeReachNeutralRadii = 6.0f;
inline constexpr int kTapePatchGrowRadiusCells = 6;
inline constexpr int kTapeMaxPatches = 32;
inline constexpr float kTapePatchEigenRegFrac = 1.0f;
inline constexpr int kTapeRelaxIters = 4000;
inline constexpr float kTapePinWeight = 16.0f;
inline constexpr float kTapeElasticStepMul = 3.0f;
inline constexpr float kTapeTailMuMax = 16.0f;
inline constexpr float kTapeBridgeFillSpacingFrac = 1.0f;

// Per-cell classification of a TapeField, exposed for the bridge-fill sampler
// (samples are restricted to Bridge cells inside the stroke mask) and for the
// glue/tape debug log.
enum class TapeCellClass : uint8_t {
    Outside = 0,   // not inside the stroke mask (impassable, stays Dcam)
    Unclaimed = 1, // inside the mask but reached by no eligible patch (tail)
    Film = 2,      // eligible elastic film (non-support, non-bridge)
    Anchor = 3,    // patch-support cell (its F pins/clamps the membrane)
    Bridge = 4,    // contact-free cell on an inter-support span
};

// A local depth plane D(x,y) = a + b*x + c*y in mask pixels.
struct TapePlane {
    float a = 0.0f, b = 0.0f, c = 0.0f;
    float eval(float x, float y) const { return a + b * x + c * y; }
};

namespace detail {

// Least-squares plane fit over (xs[i], ys[i], ds[i]). Centered normal
// equations via an eigen-pseudoinverse: a collinear set keeps its along-axis
// slope and drops the unsupported across-axis gradient (a constant set
// collapses to a flat plane through the mean depth). Returns false only for
// an empty set.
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
    // Eigen-pseudoinverse of the centred covariance: a (near-)collinear
    // spread keeps the slope along its supported axis and carries no slope
    // info across it, so the across-line gradient regularises to 0 instead of
    // discarding the along-line slope as well.
    double b = 0.0, c = 0.0;
    {
        const double disc = std::sqrt(std::max(0.0, (sxx - syy) * (sxx - syy) + 4.0 * sxy * sxy));
        const double lam1 = std::max(0.0, 0.5 * (sxx + syy + disc));
        const double lam2 = std::max(0.0, 0.5 * (sxx + syy - disc));
        double ax = sxy, ay = lam1 - sxx;
        double bx = lam1 - syy, by = sxy;
        const double na = ax * ax + ay * ay;
        const double nb = bx * bx + by * by;
        if (nb > na) {
            ax = bx;
            ay = by;
        }
        const double nrm = std::sqrt(std::max(na, nb));
        double v1x = 1.0, v1y = 0.0;
        if (nrm > 1e-12) {
            v1x = ax / nrm;
            v1y = ay / nrm;
        }
        const double v2x = -v1y, v2y = v1x;
        if (lam1 > 0.0) {
            const double g1 = (v1x * sxd + v1y * syd) / lam1;
            b += g1 * v1x;
            c += g1 * v1y;
            if (lam2 > lam1 * 1e-9) {
                const double g2 = (v2x * sxd + v2y * syd) / lam2;
                b += g2 * v2x;
                c += g2 * v2y;
            }
        }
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
// DepthField (at()/cellDepth()/gridSize()/min/max/mean) plus the patch
// classification (patchCount()/shadowedCount()/spanCells()/cellClass()/
// bridgeAtPixel()) the bridge-fill sampler and the glue/tape log need.
// Deterministic: density-ordered extraction with raster tie-breaks, fixed
// Dijkstra tie-breaks (smallest cumulative geodesic distance, then smallest
// cell index), and a fixed alternating Gauss-Seidel sweep order, so
// re-committing the same stroke yields the identical field.
//
// Build inputs: the rasterised contact grid F/contactMask (as produced by
// rasterizeContacts at the same R), the stroke mask downsampled to the grid
// (rasterizeStrokeMask), the bbox, the scalar camera-plane prior Dcam, the
// brush screen tolerance (px, for the patch-area threshold), the film reach
// (px), the contact touch tolerance (world depth units; the caller derives
// it from voxel/splat scales) and camD — the camera centre's own D along
// the view normal (dot(cameraCentre, nView)). The membrane is solved in
// inverse axial depth W = 1/(camD - D) so connections come out straight
// in 3D under perspective (see stage 3 above); camD = +inf (the default)
// or any contact/Dcam reaching the camera's axial plane falls back to
// solving in D directly. With no supported patches the field is Dcam
// everywhere (the classic void case) and every contact is shadowed.
class TapeField {
public:
    void build(const std::vector<float> &F, const std::vector<uint8_t> &contactMask,
               const std::vector<uint8_t> &strokeMask, const BBox &bb, float Dcam, float brushTolPx,
               float reachPx, float touchTol,
               float camD = std::numeric_limits<float>::infinity()) {
        bb_ = bb;
        patchCount_ = 0;
        shadowedCount_ = 0;
        spanCells_ = 0;
        bridgeCells_ = 0;
        anchorCells_ = 0;
        bridgeAreaPx2_ = 0.0f;
        span_.clear();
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
        span_.assign(n, 0);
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
        const float pitchMean = 0.5f * (pitchX + pitchY);
        const float pitchMax = std::max(pitchX, pitchY);
        auto cellIdx = [&](int i, int j) { return size_t(j) * size_t(R_) + size_t(i); };
        std::vector<float> centreXs(n), centreYs(n);
        for (int j = 0; j < R_; ++j) {
            const float cy = float(bb.y0) + (spanY > 0.0f ? spanY * float(j) / float(R_ - 1) : 0.0f);
            for (int i = 0; i < R_; ++i) {
                const float cx = float(bb.x0) + (spanX > 0.0f ? spanX * float(i) / float(R_ - 1) : 0.0f);
                centreXs[cellIdx(i, j)] = cx;
                centreYs[cellIdx(i, j)] = cy;
            }
        }
        const int ndx[4] = {-1, 1, 0, 0};
        const int ndy[4] = {0, 0, -1, 1};
        const float kInf = std::numeric_limits<float>::infinity();
        const float tolBrush = std::max(brushTolPx, 1e-3f);
        const float tolGrow = std::max(touchTol, 1e-6f);
        const float cellAreaPx2 = pitchX * pitchY;

        std::vector<char> contactInMask(n, 0);
        for (size_t c = 0; c < n; ++c)
            contactInMask[c] = (contactMask[c] && strokeMask[c]) ? 1 : 0;

        // Incremental least-squares plane fit (same centred normal equations
        // as detail::fitTapePlane, aggregated so growth can refit in O(1)).
        struct FitAcc {
            double n = 0.0, sx = 0.0, sy = 0.0, sd = 0.0;
            double sxx = 0.0, sxy = 0.0, syy = 0.0, sxd = 0.0, syd = 0.0;
            void add(float x, float y, float d) {
                n += 1.0;
                sx += double(x);
                sy += double(y);
                sd += double(d);
                sxx += double(x) * double(x);
                sxy += double(x) * double(y);
                syy += double(y) * double(y);
                sxd += double(x) * double(d);
                syd += double(y) * double(d);
            }
            bool plane(TapePlane &out) const {
                if (n <= 0.0)
                    return false;
                const double mx = sx / n, my = sy / n, md = sd / n;
                const double cxx = sxx - n * mx * mx;
                const double cxy = sxy - n * mx * my;
                const double cyy = syy - n * my * my;
                const double cxd = sxd - n * mx * md;
                const double cyd = syd - n * my * md;
                // Eigen-pseudoinverse (as in detail::fitTapePlane): keep the
                // supported-axis slope, drop the unsupported across-axis one.
                double b = 0.0, cv = 0.0;
                {
                    const double disc =
                        std::sqrt(std::max(0.0, (cxx - cyy) * (cxx - cyy) + 4.0 * cxy * cxy));
                    const double lam1 = std::max(0.0, 0.5 * (cxx + cyy + disc));
                    const double lam2 = std::max(0.0, 0.5 * (cxx + cyy - disc));
                    double ax = cxy, ay = lam1 - cxx;
                    double bx = lam1 - cyy, by = cxy;
                    const double na = ax * ax + ay * ay;
                    const double nb = bx * bx + by * by;
                    if (nb > na) {
                        ax = bx;
                        ay = by;
                    }
                    const double nrm = std::sqrt(std::max(na, nb));
                    double v1x = 1.0, v1y = 0.0;
                    if (nrm > 1e-12) {
                        v1x = ax / nrm;
                        v1y = ay / nrm;
                    }
                    const double v2x = -v1y, v2y = v1x;
                    if (lam1 > 0.0) {
                        const double g1 = (v1x * cxd + v1y * cyd) / lam1;
                        b += g1 * v1x;
                        cv += g1 * v1y;
                        if (lam2 > lam1 * 1e-9) {
                            const double g2 = (v2x * cxd + v2y * cyd) / lam2;
                            b += g2 * v2x;
                            cv += g2 * v2y;
                        }
                    }
                }
                out.a = float(md - b * mx - cv * my);
                out.b = float(b);
                out.c = float(cv);
                return true;
            }
        };

        // Support covariance (mean centred moments, px^2) and its eigenbasis.
        struct PatchStats {
            double mx = 0.0, my = 0.0, md = 0.0;
            double lam1 = 0.0, lam2 = 0.0; // eigenvalues, lam1 >= lam2 >= 0
            double v1x = 1.0, v1y = 0.0;   // unit eigenvector for lam1
            double v2x = 0.0, v2y = 1.0;   // unit eigenvector for lam2
        };
        auto computeStats = [&](const std::vector<int> &cells, PatchStats &st) {
            const double m = double(std::max<size_t>(cells.size(), 1));
            double mx = 0.0, my = 0.0, md = 0.0;
            for (int cell : cells) {
                mx += double(centreXs[size_t(cell)]);
                my += double(centreYs[size_t(cell)]);
                md += double(F[size_t(cell)]);
            }
            mx /= m;
            my /= m;
            md /= m;
            double sxx = 0.0, sxy = 0.0, syy = 0.0;
            for (int cell : cells) {
                const double dx = double(centreXs[size_t(cell)]) - mx;
                const double dy = double(centreYs[size_t(cell)]) - my;
                sxx += dx * dx;
                sxy += dx * dy;
                syy += dy * dy;
            }
            sxx /= m;
            sxy /= m;
            syy /= m;
            const double disc = std::sqrt(std::max(0.0, (sxx - syy) * (sxx - syy) + 4.0 * sxy * sxy));
            st.mx = mx;
            st.my = my;
            st.md = md;
            st.lam1 = std::max(0.0, 0.5 * (sxx + syy + disc));
            st.lam2 = std::max(0.0, 0.5 * (sxx + syy - disc));
            double ax = sxy, ay = st.lam1 - sxx;
            double bx = st.lam1 - syy, by = sxy;
            const double na = ax * ax + ay * ay;
            const double nb = bx * bx + by * by;
            if (nb > na) {
                ax = bx;
                ay = by;
            }
            const double nrm = std::sqrt(std::max(na, nb));
            if (nrm > 1e-12) {
                st.v1x = ax / nrm;
                st.v1y = ay / nrm;
            } else {
                st.v1x = 1.0;
                st.v1y = 0.0;
            }
            st.v2x = -st.v1y;
            st.v2y = st.v1x;
        };
        // Shrink the gradient along poorly supported covariance axes toward 0
        // (line-like supports keep their along-line slope; point-like supports
        // collapse to a flat plane through the mean depth). The intercept is
        // re-anchored so the plane still passes through (mx, my, md).
        auto regularizePlane = [&](const PatchStats &st, TapePlane &plane) {
            const double reg =
                double(kTapePatchEigenRegFrac) * double(pitchMean) * double(pitchMean);
            double shrink1 = 1.0, shrink2 = 1.0;
            const bool pointLike = st.lam1 <= reg;
            if (pointLike) {
                shrink1 = st.lam1 / (st.lam1 + reg);
                shrink2 = st.lam2 / (st.lam2 + reg);
            } else if (st.lam1 > 0.0 && st.lam2 < 0.25 * st.lam1) {
                shrink2 = st.lam2 / (st.lam2 + reg);
            } else {
                return;
            }
            const double g1 = double(plane.b) * st.v1x + double(plane.c) * st.v1y;
            const double g2 = double(plane.b) * st.v2x + double(plane.c) * st.v2y;
            const double nb = (g1 * shrink1) * st.v1x + (g2 * shrink2) * st.v2x;
            const double nc = (g1 * shrink1) * st.v1y + (g2 * shrink2) * st.v2y;
            plane.b = float(nb);
            plane.c = float(nc);
            plane.a = float(st.md - nb * st.mx - nc * st.my);
        };

        struct Patch {
            TapePlane plane;
            PatchStats stats;
            std::vector<int> cells; // support cells, raster order
            float areaPx2 = 0.0f;
            float reachPx = 0.0f; // eligibility reach (tiny for point-like)
        };
        auto makePatch = [&](const std::vector<int> &cells) {
            Patch p;
            p.cells = cells;
            p.areaPx2 = float(cells.size()) * cellAreaPx2;
            FitAcc acc;
            for (int cell : cells)
                acc.add(centreXs[size_t(cell)], centreYs[size_t(cell)], F[size_t(cell)]);
            acc.plane(p.plane);
            computeStats(p.cells, p.stats);
            regularizePlane(p.stats, p.plane);
            p.reachPx = reachPx;
            const double reg =
                double(kTapePatchEigenRegFrac) * double(pitchMean) * double(pitchMean);
            if (p.stats.lam1 <= reg)
                p.reachPx = std::min(reachPx, 2.0f * pitchMax); // point-like: tiny domain
            return p;
        };

        // 1. Planar patch extraction. Seed order: support density (contact
        //    neighbours in a brush-radius window) descending, raster index
        //    tie-break. No RNG.
        std::vector<int> seedOrder;
        {
            const int radI = std::max(1, int(std::ceil(double(tolBrush) / double(pitchX))));
            const int radJ = std::max(1, int(std::ceil(double(tolBrush) / double(pitchY))));
            std::vector<int> density(n, 0);
            for (int j = 0; j < R_; ++j) {
                for (int i = 0; i < R_; ++i) {
                    const size_t c = cellIdx(i, j);
                    if (!contactInMask[c])
                        continue;
                    int cnt = 0;
                    for (int dj = -radJ; dj <= radJ; ++dj) {
                        const int nj = j + dj;
                        if (nj < 0 || nj >= R_)
                            continue;
                        for (int di = -radI; di <= radI; ++di) {
                            const int ni = i + di;
                            if (ni < 0 || ni >= R_)
                                continue;
                            if (contactInMask[cellIdx(ni, nj)])
                                ++cnt;
                        }
                    }
                    density[c] = cnt;
                    seedOrder.push_back(int(c));
                }
            }
            std::sort(seedOrder.begin(), seedOrder.end(), [&](int a, int b) {
                if (density[size_t(a)] != density[size_t(b)])
                    return density[size_t(a)] > density[size_t(b)];
                return a < b;
            });
        }

        const float kPi = 3.14159265358979323846f;
        const float patchAreaPx2 = kTapePatchMinAreaFrac * kPi * tolBrush * tolBrush;
        std::vector<char> assigned(n, 0), seedDead(n, 0);
        std::vector<Patch> patches;
        const int growR = kTapePatchGrowRadiusCells;
        for (int seed : seedOrder) {
            if (assigned[size_t(seed)] || seedDead[size_t(seed)])
                continue;
            const int si = seed % R_, sj = seed / R_;
            // Initial plane: contacts in a local window around the seed.
            std::vector<char> inWindow(n, 0);
            FitAcc winAcc;
            for (int dj = -growR; dj <= growR; ++dj) {
                const int nj = sj + dj;
                if (nj < 0 || nj >= R_)
                    continue;
                for (int di = -growR; di <= growR; ++di) {
                    const int ni = si + di;
                    if (ni < 0 || ni >= R_ || di * di + dj * dj > growR * growR)
                        continue;
                    const size_t nc = cellIdx(ni, nj);
                    if (contactInMask[nc] && !assigned[nc]) {
                        inWindow[nc] = 1;
                        winAcc.add(centreXs[nc], centreYs[nc], F[nc]);
                    }
                }
            }
            TapePlane windowPlane;
            const bool haveWindow = winAcc.plane(windowPlane);
            // Core: the seed-connected window contacts agreeing with the
            // window plane. A step edge inside the window stops the core at
            // the step; a core smaller than a plane fit falls back to a flat
            // plane through the seed (its own surface then grows cell by cell).
            std::vector<char> inPatch(n, 0);
            inPatch[size_t(seed)] = 1;
            int coreSize = 1;
            if (haveWindow) {
                std::vector<int> stack{seed};
                while (!stack.empty()) {
                    const int cur = stack.back();
                    stack.pop_back();
                    const int ci = cur % R_, cj = cur / R_;
                    for (int k = 0; k < 4; ++k) {
                        const int ni = ci + ndx[k], nj = cj + ndy[k];
                        if (ni < 0 || ni >= R_ || nj < 0 || nj >= R_)
                            continue;
                        const size_t nc = cellIdx(ni, nj);
                        if (!inWindow[nc] || inPatch[nc])
                            continue;
                        if (std::fabs(F[nc] - windowPlane.eval(centreXs[nc], centreYs[nc])) > tolGrow)
                            continue;
                        inPatch[nc] = 1;
                        ++coreSize;
                        stack.push_back(int(nc));
                    }
                }
            }
            FitAcc acc;
            if (coreSize >= 3) {
                for (size_t c = 0; c < n; ++c)
                    if (inPatch[c])
                        acc.add(centreXs[c], centreYs[c], F[c]);
            } else {
                std::fill(inPatch.begin(), inPatch.end(), 0);
                inPatch[size_t(seed)] = 1;
                acc.add(centreXs[size_t(seed)], centreYs[size_t(seed)], F[size_t(seed)]);
            }
            TapePlane plane;
            acc.plane(plane);
            // Region-grow 4-connected contact cells through the mask with
            // residual |F - plane| <= tolGrow, refitting as cells are agreed
            // (raster sweeps, so the order is deterministic).
            bool added = true;
            while (added) {
                added = false;
                for (int j = 0; j < R_; ++j) {
                    for (int i = 0; i < R_; ++i) {
                        const size_t c = cellIdx(i, j);
                        if (!contactInMask[c] || assigned[c] || inPatch[c])
                            continue;
                        bool frontier = false;
                        for (int k = 0; k < 4; ++k) {
                            const int ni = i + ndx[k], nj = j + ndy[k];
                            if (ni >= 0 && ni < R_ && nj >= 0 && nj < R_ && inPatch[cellIdx(ni, nj)]) {
                                frontier = true;
                                break;
                            }
                        }
                        if (!frontier)
                            continue;
                        if (std::fabs(F[c] - plane.eval(centreXs[c], centreYs[c])) > tolGrow)
                            continue;
                        inPatch[c] = 1;
                        acc.add(centreXs[c], centreYs[c], F[c]);
                        acc.plane(plane);
                        added = true;
                    }
                }
            }
            std::vector<int> candCells;
            for (size_t c = 0; c < n; ++c)
                if (inPatch[c])
                    candCells.push_back(int(c));
            Patch cand = makePatch(candCells);
            const bool accept = candCells.size() >= 3 && cand.areaPx2 + 1e-6f >= patchAreaPx2 &&
                                cand.stats.lam1 > 0.0;
            if (!accept) {
                // Unassigned (shadowed/inlier candidate only): no patch, no
                // constraint. Its cells never seed again, but a later patch
                // grown from elsewhere may still absorb them.
                for (int cell : candCells)
                    seedDead[size_t(cell)] = 1;
                continue;
            }
            for (int cell : candCells)
                assigned[size_t(cell)] = 1;
            patches.push_back(std::move(cand));
        }

        // 2. Merge patches whose planes coincide (within the touch tolerance)
        //    over the union of their supports, gradient closeness included.
        //    Distinct intersecting planes deviate over the union and stay
        //    separate facets (the membrane creases between their supports).
        auto planesCoincide = [&](const Patch &A, const Patch &B) {
            double maxDev = 0.0;
            for (int cell : A.cells) {
                const size_t c = size_t(cell);
                maxDev = std::max(maxDev,
                                  std::fabs(double(A.plane.eval(centreXs[c], centreYs[c])) -
                                            double(B.plane.eval(centreXs[c], centreYs[c]))));
            }
            for (int cell : B.cells) {
                const size_t c = size_t(cell);
                maxDev = std::max(maxDev,
                                  std::fabs(double(A.plane.eval(centreXs[c], centreYs[c])) -
                                            double(B.plane.eval(centreXs[c], centreYs[c]))));
            }
            if (maxDev > double(tolGrow))
                return false;
            const double dx = B.stats.mx - A.stats.mx;
            const double dy = B.stats.my - A.stats.my;
            const double len = std::sqrt(dx * dx + dy * dy) +
                               std::sqrt(std::max(0.0, A.stats.lam1)) +
                               std::sqrt(std::max(0.0, B.stats.lam1));
            const double gradDev =
                (std::fabs(double(A.plane.b) - double(B.plane.b)) +
                 std::fabs(double(A.plane.c) - double(B.plane.c))) *
                len;
            return gradDev <= double(tolGrow);
        };
        {
            std::vector<char> mark(n, 0);
            bool mergedAny = true;
            while (mergedAny) {
                mergedAny = false;
                for (size_t pi = 0; pi < patches.size() && !mergedAny; ++pi) {
                    for (size_t pj = pi + 1; pj < patches.size() && !mergedAny; ++pj) {
                        if (!planesCoincide(patches[pi], patches[pj]))
                            continue;
                        std::vector<int> touched;
                        for (int cell : patches[pi].cells)
                            if (!mark[size_t(cell)]) {
                                mark[size_t(cell)] = 1;
                                touched.push_back(cell);
                            }
                        for (int cell : patches[pj].cells)
                            if (!mark[size_t(cell)]) {
                                mark[size_t(cell)] = 1;
                                touched.push_back(cell);
                            }
                        std::vector<int> unionCells;
                        for (size_t c = 0; c < n; ++c)
                            if (mark[c])
                                unionCells.push_back(int(c));
                        for (int cell : touched)
                            mark[size_t(cell)] = 0;
                        Patch merged = makePatch(unionCells);
                        patches[pi] = std::move(merged);
                        patches.erase(patches.begin() + int(pj));
                        mergedAny = true;
                    }
                }
            }
        }

        // Deterministic cap by support area descending (raster tie-break);
        // capped-out patches' contacts become unassigned again.
        if (int(patches.size()) > kTapeMaxPatches) {
            std::vector<int> order(patches.size());
            for (size_t i = 0; i < patches.size(); ++i)
                order[i] = int(i);
            std::sort(order.begin(), order.end(), [&](int a, int b) {
                if (patches[size_t(a)].areaPx2 != patches[size_t(b)].areaPx2)
                    return patches[size_t(a)].areaPx2 > patches[size_t(b)].areaPx2;
                return patches[size_t(a)].cells.front() < patches[size_t(b)].cells.front();
            });
            std::vector<char> keep(patches.size(), 0);
            for (int i = 0; i < kTapeMaxPatches; ++i)
                keep[size_t(order[size_t(i)])] = 1;
            std::vector<Patch> kept;
            for (size_t i = 0; i < patches.size(); ++i)
                if (keep[i])
                    kept.push_back(std::move(patches[i]));
            patches = std::move(kept);
        }
        patchCount_ = int(patches.size());

        std::fill(assigned.begin(), assigned.end(), 0);
        std::vector<char> isSupport(n, 0);
        std::vector<int> supportPatch(n, -1);
        for (size_t pi = 0; pi < patches.size(); ++pi) {
            for (int cell : patches[pi].cells) {
                assigned[size_t(cell)] = 1;
                isSupport[size_t(cell)] = 1;
                supportPatch[size_t(cell)] = int(pi);
            }
        }
        struct Entity {
            int patch = -1;
            std::vector<int> cells;
        };
        std::vector<Entity> entities;
        std::vector<float> anchorDepth(n, 0.0f);
        std::vector<char> isPointAnchor(n, 0);
        // Point-anchor entities from shadowed contact∩mask cells: isolated
        // contacts (below the patch area threshold) become depth-pinned anchors
        // so a span can form point-to-point or point-to-patch. Each 4-connected
        // cluster is one anchor pinned at the cluster mean depth F; reach is
        // tiny (2*pitchMax, matching point-like patches) and patch = -1.
        {
            std::vector<char> visited(n, 0);
            for (size_t c = 0; c < n; ++c) {
                if (!contactInMask[c] || assigned[c] || visited[c])
                    continue;
                std::vector<int> cluster;
                std::vector<int> stack{int(c)};
                visited[c] = 1;
                while (!stack.empty()) {
                    const int cur = stack.back();
                    stack.pop_back();
                    cluster.push_back(cur);
                    const int ci = cur % R_, cj = cur / R_;
                    for (int k = 0; k < 4; ++k) {
                        const int ni = ci + ndx[k], nj = cj + ndy[k];
                        if (ni < 0 || ni >= R_ || nj < 0 || nj >= R_)
                            continue;
                        const size_t nc = cellIdx(ni, nj);
                        if (!visited[nc] && contactInMask[nc] && !assigned[nc]) {
                            visited[nc] = 1;
                            stack.push_back(int(nc));
                        }
                    }
                }
                float meanF = 0.0f;
                for (int cell : cluster)
                    meanF += F[size_t(cell)];
                meanF /= float(cluster.size());
                const int ei = int(entities.size());
                for (int cell : cluster) {
                    isSupport[size_t(cell)] = 1;
                    assigned[size_t(cell)] = 1;
                    supportPatch[size_t(cell)] = ei;
                    isPointAnchor[size_t(cell)] = 1;
                    anchorDepth[size_t(cell)] = meanF;
                }
                Entity e;
                e.patch = -1;
                e.cells = std::move(cluster);
                entities.push_back(std::move(e));
            }
        }
        for (size_t c = 0; c < n; ++c)
            if (contactInMask[c] && !assigned[c])
                ++shadowedCount_;

        if (patches.empty() && entities.empty()) {
            for (size_t c = 0; c < n; ++c)
                class_[c] = strokeMask[c] ? TapeCellClass::Unclaimed : TapeCellClass::Outside;
            stats(Dcam);
            return;
        }

        // 3. Support entities: 4-connected clusters of each patch's support
        //    (a merged patch may own several clusters separated by gaps).
        //    For span geometry only, the support is first hole-filled: a
        //    mask cell with >= 3 same-patch support neighbours joins that
        //    patch's entity set (iterated to a fixed point, bounded). Real
        //    rasterised supports are perforated by residual holes where
        //    jittered contacts missed the growth tolerance; without this
        //    the entity set shatters into fragments whose nearest-cell
        //    offsets silently break the span test below (the mid-gap then
        //    falls to the tail pull / cursor plane). Filled cells are NOT
        //    pins — isSupport above still governs pinning/clamping; they
        //    only source the geodesic distances. A >= 3-of-4 rule cannot
        //    grow across a genuine gap (a frontier cell has at most 2
        //    neighbours on one side), so distinct clusters stay distinct.
        {
            std::vector<int> entityPatch = supportPatch;
            for (int pass = 0; pass < 16; ++pass) {
                bool changed = false;
                for (int j = 0; j < R_; ++j) {
                    for (int i = 0; i < R_; ++i) {
                        const size_t c = cellIdx(i, j);
                        if (!strokeMask[c] || entityPatch[c] >= 0)
                            continue;
                        int nbPatch[4];
                        int cnt = 0;
                        for (int k = 0; k < 4; ++k) {
                            const int ni = i + ndx[k], nj = j + ndy[k];
                            if (ni < 0 || ni >= R_ || nj < 0 || nj >= R_)
                                continue;
                            nbPatch[cnt++] = entityPatch[cellIdx(ni, nj)];
                        }
                        for (int t = 0; t < cnt; ++t) {
                            const int pi = nbPatch[t];
                            if (pi < 0)
                                continue;
                            int same = 0;
                            for (int u = 0; u < cnt; ++u)
                                if (nbPatch[u] == pi)
                                    ++same;
                            if (same >= 3) {
                                entityPatch[c] = pi;
                                changed = true;
                                break;
                            }
                        }
                    }
                }
                if (!changed)
                    break;
            }
            std::vector<char> seen(n, 0);
            for (int j = 0; j < R_; ++j) {
                for (int i = 0; i < R_; ++i) {
                    const size_t startCell = cellIdx(i, j);
                    const int pi = entityPatch[startCell];
                    if (pi < 0 || seen[startCell] || isPointAnchor[startCell])
                        continue;
                    Entity e;
                    e.patch = pi;
                    std::vector<int> stack{int(startCell)};
                    seen[startCell] = 1;
                    while (!stack.empty()) {
                        const int cur = stack.back();
                        stack.pop_back();
                        e.cells.push_back(cur);
                        const int ci = cur % R_, cj = cur / R_;
                        for (int k = 0; k < 4; ++k) {
                            const int ni = ci + ndx[k], nj = cj + ndy[k];
                            if (ni < 0 || ni >= R_ || nj < 0 || nj >= R_)
                                continue;
                            const size_t nc = cellIdx(ni, nj);
                            if (!seen[nc] && entityPatch[nc] == pi) {
                                seen[nc] = 1;
                                stack.push_back(int(nc));
                            }
                        }
                    }
                    std::sort(e.cells.begin(), e.cells.end());
                    entities.push_back(std::move(e));
                }
            }
        }
        const int E = int(entities.size());

        // 3b. Geodesic distance per entity through mask cells only
        //     (multi-source Dijkstra, cost = cell pitch px, deterministic
        //     tie-break by cell index).
        struct DistEntry {
            float dist;
            int cell;
        };
        struct DistCmp {
            bool operator()(const DistEntry &a, const DistEntry &b) const {
                if (a.dist != b.dist)
                    return a.dist > b.dist; // min-heap
                return a.cell > b.cell;
            }
        };
        std::vector<std::vector<float>> entDist(size_t(E), std::vector<float>(n, kInf));
        for (int e = 0; e < E; ++e) {
            std::priority_queue<DistEntry, std::vector<DistEntry>, DistCmp> pq;
            for (int cell : entities[size_t(e)].cells) {
                entDist[size_t(e)][size_t(cell)] = 0.0f;
                pq.push(DistEntry{0.0f, cell});
            }
            while (!pq.empty()) {
                const DistEntry cur = pq.top();
                pq.pop();
                if (cur.dist != entDist[size_t(e)][size_t(cur.cell)])
                    continue;
                const int ci = cur.cell % R_, cj = cur.cell / R_;
                for (int k = 0; k < 4; ++k) {
                    const int ni = ci + ndx[k], nj = cj + ndy[k];
                    if (ni < 0 || ni >= R_ || nj < 0 || nj >= R_)
                        continue;
                    const size_t nc = cellIdx(ni, nj);
                    if (!strokeMask[nc])
                        continue;
                    const float step = ndx[k] != 0 ? pitchX : pitchY;
                    const float nd = cur.dist + step;
                    if (nd < entDist[size_t(e)][nc] - 1e-6f) {
                        entDist[size_t(e)][nc] = nd;
                        pq.push(DistEntry{nd, int(nc)});
                    }
                }
            }
        }
        // Geodesic support-to-support distances between entity pairs.
        std::vector<std::vector<float>> pairDist(size_t(E), std::vector<float>(size_t(E), kInf));
        for (int a = 0; a < E; ++a) {
            pairDist[size_t(a)][size_t(a)] = 0.0f;
            for (int b = a + 1; b < E; ++b) {
                float best = kInf;
                for (int cell : entities[size_t(b)].cells)
                    best = std::min(best, entDist[size_t(a)][size_t(cell)]);
                pairDist[size_t(a)][size_t(b)] = best;
                pairDist[size_t(b)][size_t(a)] = best;
            }
        }

        // 4. Eligibility + tail pull. A patch is eligible at a cell when its
        //    geodesic distance is within its reach, or when the cell lies on
        //    a geodesic span between two supports (dA + dB <= dist(A,B) for
        //    some entity pair — different patches or distinct clusters of one
        //    merged patch). Eligibility only gates the camera-plane tail
        //    pull below (0 on eligible/span cells, so gaps cannot dip to
        //    Dcam) and the classification; no plane depth is taken from the
        //    patches here — the elastic solve in step 6 builds the field.
        std::vector<char> hasEligible(n, 0);
        std::vector<float> muTail(n, 0.0f);
        const int P = int(patches.size());
        {
            std::vector<char> patchElig(static_cast<size_t>(P));
            std::vector<float> patchDist(static_cast<size_t>(P));
            const float tailRampDenom = std::max(reachPx * 0.5f, 2.0f * pitchMax);
            for (size_t c = 0; c < n; ++c) {
                if (!strokeMask[c])
                    continue;
                std::fill(patchElig.begin(), patchElig.end(), 0);
                std::fill(patchDist.begin(), patchDist.end(), kInf);
                int nearE1 = -1, nearE2 = -1;
                float nd1 = kInf, nd2 = kInf;
                for (int e = 0; e < E; ++e) {
                    const float d = entDist[size_t(e)][c];
                    const int pi = entities[size_t(e)].patch;
                    if (pi >= 0 && d < patchDist[size_t(pi)])
                        patchDist[size_t(pi)] = d;
                    if (d < nd1) {
                        nd2 = nd1;
                        nearE2 = nearE1;
                        nd1 = d;
                        nearE1 = e;
                    } else if (d < nd2) {
                        nd2 = d;
                        nearE2 = e;
                    }
                }
                bool span = false;
                auto onSpan = [&](int a, int b) {
                    const float pd = pairDist[size_t(a)][size_t(b)];
                    if (!std::isfinite(pd))
                        return false;
                    const float da = entDist[size_t(a)][c];
                    const float db = entDist[size_t(b)][c];
                    if (!std::isfinite(da) || !std::isfinite(db))
                        return false;
                    // Pitch-scaled slack: the nearest entity cells to a gap
                    // cell need not be the geometrically aligned pair (a
                    // one-cell detour in the coarse grid direction costs
                    // ~2*pitchMax px of da+db-pd), which on anisotropic app
                    // grids (long thin bbox, pitchMax >> pitchMin) is orders
                    // of magnitude above a relative tolerance — the old
                    // 1e-4*pd term silently disabled spans there and mid-gap
                    // cells fell to the cursor-plane tail pull.
                    const float tolSpan = 1e-3f + 1e-4f * pd + 2.0f * pitchMax;
                    if (da + db > pd + tolSpan)
                        return false;
                    span = true;
                    if (entities[size_t(a)].patch >= 0)
                        patchElig[size_t(entities[size_t(a)].patch)] = 1;
                    if (entities[size_t(b)].patch >= 0)
                        patchElig[size_t(entities[size_t(b)].patch)] = 1;
                    return true;
                };
                if (E >= 2 && E <= 64) {
                    for (int a = 0; a < E; ++a)
                        for (int b = a + 1; b < E; ++b)
                            onSpan(a, b);
                } else if (nearE2 >= 0) {
                    onSpan(nearE1, nearE2);
                }
                span_[c] = span ? 1 : 0;
                for (int pi = 0; pi < P; ++pi)
                    if (patchDist[size_t(pi)] <= patches[size_t(pi)].reachPx)
                        patchElig[size_t(pi)] = 1;
                bool any = false;
                float dNear = kInf;
                for (int pi = 0; pi < P; ++pi) {
                    dNear = std::min(dNear, patchDist[size_t(pi)]);
                    if (patchElig[size_t(pi)])
                        any = true;
                }
                hasEligible[c] = (any || span) ? 1 : 0;
                if (!any && !span) {
                    // Tail: camera-plane pull ramping in beyond the reach
                    // from the nearest support (geodesic). Span cells are
                    // eligible by construction, so they never carry a pull
                    // and the region between patches cannot dip to Dcam.
                    float t = 1.0f;
                    if (std::isfinite(dNear))
                        t = std::max(0.0f, std::min(1.0f, (dNear - reachPx) / std::max(tailRampDenom, 1e-6f)));
                    muTail[c] = kTapeTailMuMax * t * t * (3.0f - 2.0f * t);
                }
            }
        }

        // 5. Classification. Bridge cells are the eligible span cells with
        //    no contact (the fill sampler draws only there). The field
        //    itself starts at Dcam on every cell (assigned at build entry);
        //    outside-mask cells stay Dcam (no leak).
        for (size_t c = 0; c < n; ++c) {
            if (!strokeMask[c]) {
                class_[c] = TapeCellClass::Outside;
                continue;
            }
            if (span_[c]) {
                ++spanCells_;
                if (!contactMask[c])
                    class_[c] = TapeCellClass::Bridge;
            }
            if (isSupport[c]) {
                class_[c] = TapeCellClass::Anchor;
                ++anchorCells_;
            } else if (class_[c] != TapeCellClass::Bridge) {
                class_[c] = hasEligible[c] ? TapeCellClass::Film : TapeCellClass::Unclaimed;
            }
            if (class_[c] == TapeCellClass::Bridge) {
                ++bridgeCells_;
                bridgeAreaPx2_ += cellAreaPx2;
            }
        }

        // 6. Elastic membrane: Gauss-Seidel relaxation over mask cells only
        //    (outside-mask neighbours excluded, so nothing leaks through the
        //    bbox background), in place with the sweep direction alternating
        //    per pass for symmetry. The solve variable is the inverse axial
        //    depth W = 1/(camD - D) (stage 3: straight in screen W is
        //    straight in 3D); with camD = +inf, or any contact/Dcam reaching
        //    the camera's axial plane, W degenerates to D itself. The
        //    membrane candidate averages the latest in-mask neighbours; a
        //    camera-plane pull (muTail) is weighted in only in tails (0 on
        //    eligible cells and spans, so gaps cannot dip to Dcam); a
        //    patch-support cell additionally attracts toward its own contact
        //    depth F with kTapePinWeight — an attraction, not only the
        //    D >= F clamp after it (W >= W_F, W increasing in D), so the
        //    mesh also descends to a surface behind the cursor plane.
        //    Non-support candidates are slope-limited to within maxStep of
        //    their neighbours' current depth range (applied in D units via
        //    the W extremes), so gap surfaces stay straight ramps between
        //    contact zones and cannot spike; support cells are exempt after
        //    pinning/clamping, so a real step between pinned supports stays
        //    sharp. Unassigned contacts get no attraction and no clamp
        //    here — the commit's per-sample front clamp remains their
        //    guarantee.
        bool perspective = std::isfinite(camD);
        if (perspective) {
            float dMax = Dcam;
            for (size_t c = 0; c < n; ++c)
                if (contactInMask[c])
                    dMax = std::max(dMax, F[c]);
            if (!(camD - dMax > 1e-3f))
                perspective = false;
        }
        auto toW = [&](float D) { return perspective ? 1.0f / (camD - D) : D; };
        auto fromW = [&](float W) { return perspective ? camD - 1.0f / W : W; };
        const float wCam = toW(Dcam);
        std::vector<float> Wgrid(n, wCam);
        std::vector<float> wPin(n, 0.0f);
        for (size_t c = 0; c < n; ++c)
            if (isSupport[c])
                wPin[c] = toW(isPointAnchor[c] ? anchorDepth[c] : F[c]);
        const float maxStep = kTapeElasticStepMul * tolGrow;
        for (int it = 0; it < kTapeRelaxIters; ++it) {
            const bool forward = (it % 2) == 0;
            for (int jj = 0; jj < R_; ++jj) {
                const int j = forward ? jj : (R_ - 1 - jj);
                for (int ii = 0; ii < R_; ++ii) {
                    const int i = forward ? ii : (R_ - 1 - ii);
                    const size_t c = cellIdx(i, j);
                    if (!strokeMask[c])
                        continue;
                    float sum = 0.0f;
                    int deg = 0;
                    float wMin = kInf, wMax = -kInf;
                    for (int k = 0; k < 4; ++k) {
                        const int ni = i + ndx[k], nj = j + ndy[k];
                        if (ni < 0 || ni >= R_ || nj < 0 || nj >= R_)
                            continue;
                        const size_t nc = cellIdx(ni, nj);
                        if (!strokeMask[nc])
                            continue;
                        const float nv = Wgrid[nc];
                        sum += nv;
                        ++deg;
                        wMin = std::min(wMin, nv);
                        wMax = std::max(wMax, nv);
                    }
                    const float pin = isSupport[c] ? kTapePinWeight : 0.0f;
                    const float denom = float(deg) + muTail[c] + pin;
                    float candidate = Wgrid[c];
                    if (denom > 0.0f) {
                        candidate = (sum + muTail[c] * wCam + pin * wPin[c]) / denom;
                    }
                    if (isSupport[c]) {
                        if (isPointAnchor[c])
                            candidate = wPin[c];      // hard pin: depth exactly at cluster mean F
                        else
                            candidate = std::max(candidate, wPin[c]);  // clamp: never below contact depth
                    } else if (deg > 0) {
                        // Slope limit in D units: W increases with D, so the
                        // neighbours' D range comes from the W extremes.
                        float candD = fromW(candidate);
                        candD = std::max(fromW(wMin) - maxStep,
                                         std::min(candD, fromW(wMax) + maxStep));
                        if (perspective)
                            candD = std::min(candD, camD - 1e-3f);
                        candidate = toW(candD);
                    }
                    Wgrid[c] = candidate;
                }
            }
        }
        for (size_t c = 0; c < n; ++c)
            if (strokeMask[c])
                D_[c] = fromW(Wgrid[c]);
        stats(Dcam);
    }

    // Bilinear depth at a mask pixel, clamped to the bbox (same as DepthField).
    // Weights are renormalised over in-mask corners only: outside-mask cells
    // carry the camera-plane prior, and blending them into edge/thin-stroke
    // samples would pull the film edge back to that prior plane.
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
        const float plain = (a * (1.0f - fx) + b * fx) * (1.0f - fy) + (c * (1.0f - fx) + d * fx) * fy;
        if (class_.size() == D_.size()) {
            const float wgt[4] = {(1.0f - fx) * (1.0f - fy), fx * (1.0f - fy),
                                  (1.0f - fx) * fy, fx * fy};
            const float val[4] = {a, b, c, d};
            const size_t cidx[4] = {size_t(j0) * size_t(R_) + size_t(i0),
                                    size_t(j0) * size_t(R_) + size_t(i1),
                                    size_t(j1) * size_t(R_) + size_t(i0),
                                    size_t(j1) * size_t(R_) + size_t(i1)};
            float wsum = 0.0f, vsum = 0.0f;
            for (int k = 0; k < 4; ++k) {
                if (class_[cidx[k]] == TapeCellClass::Outside)
                    continue;
                wsum += wgt[k];
                vsum += wgt[k] * val[k];
            }
            if (wsum > 1e-6f)
                return vsum / wsum;
        }
        return plain;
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
    // Supported planar patches that seeded the film.
    int patchCount() const { return patchCount_; }
    // Contact∩mask cells belonging to no accepted patch (sparse/shadowed
    // contacts, kept only as per-sample front-clamp witnesses in the commit).
    int shadowedCount() const { return shadowedCount_; }
    // Mask cells lying on a geodesic span between two supports (distinct
    // patches, or distinct clusters of one merged patch): eligible (no tail
    // pull) regardless of the reach.
    int spanCells() const { return spanCells_; }
    int bridgeCells() const { return bridgeCells_; }
    int anchorCells() const { return anchorCells_; }
    bool isSpanCell(int i, int j) const {
        if (span_.empty())
            return false;
        return span_[size_t(std::max(0, std::min(R_ - 1, j))) * size_t(R_) +
                       size_t(std::max(0, std::min(R_ - 1, i)))] != 0;
    }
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

    // Nearest-cell classification at a mask pixel (shared by the bridge query
    // and the commit's film-continuity jitter clamp).
    TapeCellClass classAtPixel(float sx, float sy) const {
        if (class_.empty() || R_ < 2)
            return TapeCellClass::Outside;
        const float bw = float(bb_.x1 - bb_.x0);
        const float bh = float(bb_.y1 - bb_.y0);
        float gx = bw > 0.0f ? (sx - float(bb_.x0)) / bw * float(R_ - 1) : 0.0f;
        float gy = bh > 0.0f ? (sy - float(bb_.y0)) / bh * float(R_ - 1) : 0.0f;
        gx = std::max(0.0f, std::min(float(R_ - 1), gx));
        gy = std::max(0.0f, std::min(float(R_ - 1), gy));
        const int i = int(std::lround(gx)), j = int(std::lround(gy));
        return cellClass(i, j);
    }

    // Nearest-cell bridge query at a mask pixel (fill-sampler membership test).
    bool bridgeAtPixel(float sx, float sy) const {
        return classAtPixel(sx, sy) == TapeCellClass::Bridge;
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
    int patchCount_ = 0;
    int shadowedCount_ = 0;
    int bridgeCells_ = 0;
    int anchorCells_ = 0;
    int spanCells_ = 0;
    std::vector<char> span_;
    float bridgeAreaPx2_ = 0.0f;
};

// Bridge-fill budget: one extra splat per spacing^2 of bridge (contact-free
// span) area, spacing ~= kTapeBridgeFillSpacingFrac new-splat radii
// (px). The caller additionally hard-bounds by the remaining per-stroke cap.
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