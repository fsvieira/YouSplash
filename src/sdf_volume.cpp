#include "sdf_volume.hpp"

#include "math.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

namespace {

constexpr int   kAxis = sdfcfg::kBrick;
constexpr int   kN    = kAxis * kAxis * kAxis;
constexpr int   kShift = 21;
constexpr uint64_t kMask = (uint64_t(1) << kShift) - 1;

// Minimum brick count before a stamp* call fans out to worker threads. Below
// this the thread spawn/join overhead outweighs the per-brick work.
constexpr size_t kParallelMinBricks = 4;

// Run `fn(i)` for i in [0, n) using `std::thread` workers (one per hardware
// thread up to n), falling back to a serial loop on tiny inputs or single-core
// machines. Each call spawns and joins its workers; a persistent pool is left
// for a later refinement if profiling shows spawn cost matters.
template <typename Fn>
void parallelFor(size_t n, Fn &&fn) {
    const unsigned hw = std::thread::hardware_concurrency();
    if (n < kParallelMinBricks || hw <= 1) {
        for (size_t i = 0; i < n; ++i)
            fn(i);
        return;
    }
    const size_t workers = std::min<size_t>(n, hw);
    std::atomic<size_t> next{0};
    std::vector<std::thread> pool;
    pool.reserve(workers - 1);
    auto run = [&] {
        for (;;) {
            const size_t i = next.fetch_add(1, std::memory_order_relaxed);
            if (i >= n)
                break;
            fn(i);
        }
    };
    for (size_t w = 1; w < workers; ++w)
        pool.emplace_back(run);
    run();
    for (auto &t : pool)
        t.join();
}

// One brick's parallel result: the slot index into `lists` (== position in the
// PendingBrick vector), the original key and brick origin, the modified local
// brick, and whether anything changed. Produced in Phase A (parallel, read-only
// on m_bricks), consumed in Phase B (serial, all mutation).
struct PendingBrick {
    size_t   slot = 0;
    int64_t  key = 0;
    int      x0 = 0, y0 = 0, z0 = 0;
    SdfVolume::Brick local;
    bool     changed = false;
};

// Segment->brick attribution radii in STROKE-LOCAL axes: `inR` in the two in-plane
// directions and `nR` along the plane normal. Together they bound exactly the set
// of segments that can change a written voxel:
//   - a segment farther than `inR` in-plane cannot bring its in-plane capsule
//     within the joint smin blend range (k = halfWidth/2) of a written voxel, so
//     omitting it leaves the restricted chain bit-identical (margin `m`);
//   - a voxel is written only when |dot(p, n) - planeD| < halfThick + kEmpty, and
//     every stroke segment already lies on the plane, so a segment cannot reach a
//     written voxel from farther than `nR` along the normal.
// Using two local radii instead of a single isotropic radius (the old
// sqrt(a^2 + b^2)) avoids inflating the normal axis by the much larger in-plane
// radius: for a planar stroke that wasted ~20x bricks on the mostly empty normal
// direction and dominated the commit time.
inline void strokeAttribRadii(float halfWidth, float halfThick, float &inR, float &nR) {
    const float e = sdfcfg::kEmpty;
    const float m = 4.0f * sdfcfg::kVoxelSize;
    inR = 1.5f * halfWidth + e + m;
    nR = halfThick + e;
}

// Per-brick segment lists in CSR form: brick `i` owns the segment indices
// segIdx[starts[i] .. starts[i+1]); they are stored in ASCENDING segment order so
// the restricted smin chain preserves the full polyline chain (see plan).
struct BrickSegLists {
    std::vector<int64_t> keys;   // brick key per slot (index == slot)
    std::vector<int>     starts; // CSR offsets, size keys.size() + 1
    std::vector<int>     segIdx; // flattened segment start indices
};

// Build, for each brick touched by the stroke, the exact list of segments whose
// stroke-local box (in-plane `inR`, normal `nR`) overlaps that brick, in ascending
// segment index order. Visiting only these bricks skips the vast empty volume of a
// long stroke's AABB. Segments outside a brick's list cannot change a written
// voxel (see strokeAttribRadii), so the restricted chain equals the full chain.
//
// Two passes keep the hot per-voxel loop free of per-brick vector allocation and
// hashing: pass 1 counts brick incidences (deduplicating bricks through `slot`),
// pass 2 scatters the ascending segment indices into a flat contiguous array.
void buildBrickSegLists(const sdf::Vec *pts, int n, const sdf::Vec &nrm, float inR, float nR,
                        BrickSegLists &out) {
    out.keys.clear();
    out.starts.clear();
    out.segIdx.clear();
    const int nseg = n - 1;
    if (nseg <= 0)
        return;

    // Expand the axis-aligned box of a segment by the projection of the
    // stroke-local cylinder (in-plane disk radius inR, normal half-height nR):
    // proj_i = inR * sqrt(1 - n_i^2) + nR * |n_i|.
    const sdf::Vec nn = sdf::normalize(nrm);
    const float ex[3] = {
        inR * std::sqrt(std::max(0.0f, 1.0f - nn.x * nn.x)) + nR * std::fabs(nn.x),
        inR * std::sqrt(std::max(0.0f, 1.0f - nn.y * nn.y)) + nR * std::fabs(nn.y),
        inR * std::sqrt(std::max(0.0f, 1.0f - nn.z * nn.z)) + nR * std::fabs(nn.z),
    };

    const float bw = float(kAxis) * sdfcfg::kVoxelSize;
    // One brick of margin guards boundaries between neighbouring bricks.
    auto forEachBrick = [&](int s, auto &&fn) {
        const sdf::Vec &a = pts[s], &b = pts[s + 1];
        const float lox = std::min(a.x, b.x) - ex[0], hix = std::max(a.x, b.x) + ex[0];
        const float loy = std::min(a.y, b.y) - ex[1], hiy = std::max(a.y, b.y) + ex[1];
        const float loz = std::min(a.z, b.z) - ex[2], hiz = std::max(a.z, b.z) + ex[2];
        const int bx0 = int(std::floor(lox / bw)) - 1, bx1 = int(std::floor(hix / bw)) + 1;
        const int by0 = int(std::floor(loy / bw)) - 1, by1 = int(std::floor(hiy / bw)) + 1;
        const int bz0 = int(std::floor(loz / bw)) - 1, bz1 = int(std::floor(hiz / bw)) + 1;
        for (int bz = bz0; bz <= bz1; ++bz)
            for (int by = by0; by <= by1; ++by)
                for (int bx = bx0; bx <= bx1; ++bx)
                    fn(SdfVolume::packBrickKey(bx, by, bz));
    };

    // Pass 1: brick-key -> slot and per-slot incidence count.
    std::unordered_map<int64_t, int> slot;
    std::vector<int>                 count;
    for (int s = 0; s < nseg; ++s)
        forEachBrick(s, [&](int64_t key) {
            auto [it, inserted] = slot.try_emplace(key, int(count.size()));
            if (inserted)
                count.push_back(0);
            ++count[it->second];
        });

    // Prefix sum -> CSR offsets; slot -> key.
    out.keys.resize(count.size());
    for (const auto &kv : slot)
        out.keys[kv.second] = kv.first;
    out.starts.assign(count.size() + 1, 0);
    for (size_t i = 0; i < count.size(); ++i)
        out.starts[i + 1] = out.starts[i] + count[i];
    out.segIdx.resize(size_t(out.starts.back()));
    std::vector<int> cursor(out.starts.begin(), out.starts.end() - 1);

    // Pass 2: scatter segment indices (ascending s) into each brick's slice.
    for (int s = 0; s < nseg; ++s)
        forEachBrick(s, [&](int64_t key) { out.segIdx[size_t(cursor[slot[key]]++)] = s; });
}

// Per-brick seed lists in CSR form (metaball mode): brick `i` owns the seed
// indices seedIdx[starts[i] .. starts[i+1]). A seed is attributed to every brick
// its isotropic support sphere (radius R_i) overlaps, so the per-voxel kernel sum
// only visits seeds that can contribute at that voxel. Same two-pass
// count+scatter structure as buildBrickSegLists, keeping the hot loop free of
// per-brick allocation/hashing.
struct SeedLists {
    std::vector<int64_t> keys;    // brick key per slot (index == slot)
    std::vector<int>     starts;  // CSR offsets, size keys.size() + 1
    std::vector<int>     seedIdx; // flattened seed indices
};

void buildSeedBrickLists(const std::vector<sdf::Vec> &centers, const std::vector<float> &radii,
                         SeedLists &out) {
    out.keys.clear();
    out.starts.clear();
    out.seedIdx.clear();
    const int n = int(centers.size());
    if (n <= 0 || radii.size() != centers.size())
        return;

    const float bw = float(kAxis) * sdfcfg::kVoxelSize;
    auto forEachBrick = [&](int i, auto &&fn) {
        const sdf::Vec &c = centers[i];
        const float R = radii[i];
        const int bx0 = int(std::floor((c.x - R) / bw)) - 1, bx1 = int(std::floor((c.x + R) / bw)) + 1;
        const int by0 = int(std::floor((c.y - R) / bw)) - 1, by1 = int(std::floor((c.y + R) / bw)) + 1;
        const int bz0 = int(std::floor((c.z - R) / bw)) - 1, bz1 = int(std::floor((c.z + R) / bw)) + 1;
        for (int bz = bz0; bz <= bz1; ++bz)
            for (int by = by0; by <= by1; ++by)
                for (int bx = bx0; bx <= bx1; ++bx)
                    fn(SdfVolume::packBrickKey(bx, by, bz));
    };

    // Pass 1: brick-key -> slot and per-slot incidence count.
    std::unordered_map<int64_t, int> slot;
    std::vector<int>                 count;
    for (int i = 0; i < n; ++i)
        forEachBrick(i, [&](int64_t key) {
            auto [it, inserted] = slot.try_emplace(key, int(count.size()));
            if (inserted)
                count.push_back(0);
            ++count[it->second];
        });

    out.keys.resize(count.size());
    for (const auto &kv : slot)
        out.keys[kv.second] = kv.first;
    out.starts.assign(count.size() + 1, 0);
    for (size_t i = 0; i < count.size(); ++i)
        out.starts[i + 1] = out.starts[i] + count[i];
    out.seedIdx.resize(size_t(out.starts.back()));
    std::vector<int> cursor(out.starts.begin(), out.starts.end() - 1);

    // Pass 2: scatter seed indices into each brick's slice.
    for (int i = 0; i < n; ++i)
        forEachBrick(i, [&](int64_t key) { out.seedIdx[size_t(cursor[slot[key]]++)] = i; });
}

inline int localIndex(int lx, int ly, int lz) { return (lz * kAxis + ly) * kAxis + lx; }

// Scan the mask EDT for foreground pixels (edt <= 0) and return their pixel
// bbox. Returns false when the region is empty (nothing to stamp). Shared by
// stampRegion, stampRegionTransition and stampRegionMetaball.
inline bool findRegionBbox(const float *edt, int mw, int mh,
                           int &rx0, int &ry0, int &rx1, int &ry1) {
    rx0 = mw; ry0 = mh; rx1 = -1; ry1 = -1;
    for (int y = 0; y < mh; ++y) {
        const float *row = edt + size_t(y) * size_t(mw);
        for (int x = 0; x < mw; ++x) {
            if (row[x] <= 0.0f) {
                if (x < rx0) rx0 = x;
                if (x > rx1) rx1 = x;
                if (y < ry0) ry0 = y;
                if (y > ry1) ry1 = y;
            }
        }
    }
    return rx1 >= rx0 && ry1 >= ry0;
}

// Shepard depth grid over a screen bbox: z(i,j) = sum_k w_k*d_k / sum_k w_k,
// optionally with a camera-plane prior weight (metaball mode). Sampled
// bilinearly per voxel via at(sx, sy). Shared by stampRegionTransition
// (no prior) and stampRegionMetaball (camera-plane prior).
struct ShepardGrid {
    static constexpr int kG = 64;
    int rx0 = 0, ry0 = 0, rx1 = 0, ry1 = 0;
    std::vector<float> zgrid; // kG*kG
    float cursorPlaneD = 0.0f; // prior depth
    float w0 = 0.0f;           // prior weight (0 = no prior, transition mode)
    bool hasContacts = false;

    void build(const SdfVolume::SheetContact *contacts, int nContacts,
               int rx0_, int ry0_, int rx1_, int ry1_,
               float priorWeight = 0.0f, float cursorPlaneD_ = 0.0f, float r2 = 0.0f) {
        rx0 = rx0_; ry0 = ry0_; rx1 = rx1_; ry1 = ry1_;
        cursorPlaneD = cursorPlaneD_;
        w0 = priorWeight;
        hasContacts = nContacts > 0;
        zgrid.assign(size_t(kG) * size_t(kG), 0.0f);
        const float spanX = float(rx1 - rx0);
        const float spanY = float(ry1 - ry0);
        for (int j = 0; j < kG; ++j) {
            const float sy = float(ry0) + spanY * float(j) / float(kG - 1);
            for (int i = 0; i < kG; ++i) {
                const float sx = float(rx0) + spanX * float(i) / float(kG - 1);
                float wsum = w0, dsum = w0 * cursorPlaneD;
                for (int k = 0; k < nContacts; ++k) {
                    const float dx = sx - contacts[k].sx;
                    const float dy = sy - contacts[k].sy;
                    const float w = 1.0f / (dx * dx + dy * dy + r2);
                    wsum += w;
                    dsum += w * contacts[k].depth;
                }
                zgrid[size_t(j) * size_t(kG) + size_t(i)] = dsum / wsum;
            }
        }
    }

    float at(float sx, float sy) const {
        if (!hasContacts)
            return cursorPlaneD; // no contacts -> flat sheet on the prior plane
        float gx = (sx - float(rx0)) / (float(rx1) - float(rx0)) * float(kG - 1);
        float gy = (sy - float(ry0)) / (float(ry1) - float(ry0)) * float(kG - 1);
        gx = std::max(0.0f, std::min(float(kG - 1), gx));
        gy = std::max(0.0f, std::min(float(kG - 1), gy));
        const int i0 = int(std::floor(gx)), j0 = int(std::floor(gy));
        const int i1 = std::min(i0 + 1, kG - 1), j1 = std::min(j0 + 1, kG - 1);
        const float fx = gx - float(i0), fy = gy - float(j0);
        const float a = zgrid[size_t(j0) * size_t(kG) + size_t(i0)];
        const float b = zgrid[size_t(j0) * size_t(kG) + size_t(i1)];
        const float c = zgrid[size_t(j1) * size_t(kG) + size_t(i0)];
        const float d = zgrid[size_t(j1) * size_t(kG) + size_t(i1)];
        return (a * (1.0f - fx) + b * fx) * (1.0f - fy) + (c * (1.0f - fx) + d * fx) * fy;
    }
};

// Generic Phase-A/Phase-B brick loop shared by the stamp* methods.
//   vol         - the SdfVolume (for brick lookup/commit)
//   keys        - brick keys to visit (Phase A processes each in parallel)
//   acceptBrick - optional per-brick early reject; return false to skip a brick
//   perVoxel    - per-voxel work; receives (pb, x, y, z, li) and should
//                 read/modify pb.local.dist[li]/pb.local.color[li],
//                 setting pb.changed = true when anything is written.
//   commitBrick - optional per-brick commit callback; invoked in Phase B for
//                 each changed brick (default: ensureBrick + m_dirty.insert).
template <typename PerVoxelFn, typename AcceptBrickFn, typename CommitFn>
void forEachBrick(SdfVolume *vol, const std::vector<int64_t> &keys,
                  AcceptBrickFn &&acceptBrick, PerVoxelFn &&perVoxel,
                  CommitFn &&commitBrick) {
    std::vector<PendingBrick> pending(keys.size());
    parallelFor(keys.size(), [&](size_t bi) {
        PendingBrick &pb = pending[bi];
        pb.slot = bi;
        pb.key = keys[bi];
        int bx, by, bz;
        vol->unpackBrickKey(pb.key, bx, by, bz);
        pb.x0 = bx * kAxis; pb.y0 = by * kAxis; pb.z0 = bz * kAxis;
        const int x0 = pb.x0, y0 = pb.y0, z0 = pb.z0;

        if (!acceptBrick(pb))
            return;

        auto it = vol->bricks().find(pb.key);
        if (it != vol->bricks().end()) {
            pb.local = it->second;
        } else {
            std::fill(pb.local.dist, pb.local.dist + kN, sdfcfg::kEmpty);
            std::fill(pb.local.color, pb.local.color + kN, 0x00FFFFFFu);
        }

        for (int z = z0; z < z0 + kAxis; ++z) {
            for (int y = y0; y < y0 + kAxis; ++y) {
                for (int x = x0; x < x0 + kAxis; ++x) {
                    const int li = localIndex(x - x0, y - y0, z - z0);
                    perVoxel(pb, x, y, z, li);
                }
            }
        }
    });

    // Phase B (serial commit).
    for (PendingBrick &pb : pending) {
        if (!pb.changed)
            continue;
        commitBrick(pb);
    }
}

template <typename PerVoxelFn, typename CommitFn>
void forEachBrick(SdfVolume *vol, const std::vector<int64_t> &keys,
                  PerVoxelFn &&perVoxel, CommitFn &&commitBrick) {
    forEachBrick(vol, keys, [](const PendingBrick &) { return true; },
                 std::forward<PerVoxelFn>(perVoxel),
                 std::forward<CommitFn>(commitBrick));
}

template <typename PerVoxelFn>
void forEachBrick(SdfVolume *vol, const std::vector<int64_t> &keys,
                  PerVoxelFn &&perVoxel) {
    forEachBrick(vol, keys, [](const PendingBrick &) { return true; },
                 std::forward<PerVoxelFn>(perVoxel),
                 [](PendingBrick &) {});
}

// Clamp a stored distance to the bounded empty-space sentinel so the field
// never mixes a true distance with a far sentinel near the halo boundary.
inline float clEmpty(float d) {
    if (d > sdfcfg::kEmpty) return sdfcfg::kEmpty;
    if (d < -sdfcfg::kEmpty) return -sdfcfg::kEmpty;
    return d;
}

// Column-major 4x4 affine inverse. The model matrix is rotation + translation
// with no scale (see makeModelMatrix), so inv = [R^T | -R^T t]. Column-major
// element (row r, col c) lives at index c*4 + r.
inline void invertModel(const float *m, float *inv) {
    for (int c = 0; c < 3; ++c)
        for (int r = 0; r < 3; ++r)
            inv[c * 4 + r] = m[r * 4 + c]; // R^T
    const float tx = m[12], ty = m[13], tz = m[14];
    for (int r = 0; r < 3; ++r)
        inv[12 + r] = -(m[r * 4 + 0] * tx + m[r * 4 + 1] * ty + m[r * 4 + 2] * tz);
    inv[3] = inv[7] = inv[11] = 0.0f;
    inv[15] = 1.0f;
}

// world = model * point (column-major, affine); direction = linear(model) * dir;
// projectToMask / maskPointOnPlane all live in projection.hpp (shared with the
// splat "cola" commit/hover and the gates).

// Bilinear sample of the EDT (pixels) at mask pixel (sx,sy). Caller guarantees
// the sample is in bounds.
inline float edtBilinear(const float *edt, int mw, int mh, float sx, float sy) {
    const int x0 = int(std::floor(sx));
    const int y0 = int(std::floor(sy));
    const int x1 = std::min(x0 + 1, mw - 1);
    const int y1 = std::min(y0 + 1, mh - 1);
    const float fx = sx - float(x0);
    const float fy = sy - float(y0);
    const float a = edt[size_t(y0) * size_t(mw) + size_t(x0)];
    const float b = edt[size_t(y0) * size_t(mw) + size_t(x1)];
    const float c = edt[size_t(y1) * size_t(mw) + size_t(x0)];
    const float d = edt[size_t(y1) * size_t(mw) + size_t(x1)];
    return (a * (1.0f - fx) + b * fx) * (1.0f - fy) + (c * (1.0f - fx) + d * fx) * fy;
}

// GLSL-style smoothstep with a guard for edge0 == edge1 (hard disk).
inline float smoothstep(float e0, float e1, float x) {
    if (e0 == e1)
        return x < e0 ? 0.0f : 1.0f;
    const float t = std::max(0.0f, std::min(1.0f, (x - e0) / (e1 - e0)));
    return t * t * (3.0f - 2.0f * t);
}

// Polynomial smooth-min (quadratic, C1). With k <= 0 it returns the exact min, so
// the historical hard union is reproduced bit-for-bit. For a == b it yields
// a - k/4 (the fillet radius), so callers must gate k to 0 where the field must
// stay exact (e.g. the empty halo).
inline float smin(float a, float b, float k) {
    if (k <= 0.0f)
        return a < b ? a : b;
    const float h = std::max(0.0f, std::min(1.0f, 0.5f + 0.5f * (b - a) / k));
    return b * (1.0f - h) + a * h - k * h * (1.0f - h);
}

// C1 smooth max (smax(a,b,k) = -smin(-a,-b,k)); k<=0 -> exact max.
inline float smax(float a, float b, float k) {
    if (k <= 0.0f)
        return a > b ? a : b;
    return -smin(-a, -b, k);
}

// Smooth (metaball-like) union of the new shape distance `d` with the stored
// `oldD`. `kMerge = 0` keeps the exact hard union (min). The blend is gated to
// voxels inside the halo on BOTH sides: smin(a,a,k) = a - k/4 would otherwise
// eat the exact-empty sentinel and break the far halo / 1-Lipschitz field.
inline float smoothUnion(float oldD, float d, float kMerge) {
    if (kMerge <= 0.0f)
        return d < oldD ? d : oldD;
    if (oldD >= sdfcfg::kEmpty - 1e-4f || d >= sdfcfg::kEmpty - 1e-4f)
        return d < oldD ? d : oldD;
    return smin(oldD, d, kMerge);
}

// Source-over (straight alpha) blend of source color (sr,sg,sb) at alpha `a =
// sa * coverage` onto dstColor (packed R | G<<8 | B<<16 | A<<24). Returns the
// premultiplied result repacked as R | G<<8 | B<<16 | A<<24. When a <= 0 the
// dstColor is returned unchanged.
inline uint32_t blendSourceOver(uint32_t dstColor, float sr, float sg, float sb,
                                float sa, float coverage) {
    const float a = sa * coverage;
    if (a <= 0.0f)
        return dstColor;
    const float dr = (dstColor & 0xFFu) / 255.0f;
    const float dg = ((dstColor >> 8) & 0xFFu) / 255.0f;
    const float db = ((dstColor >> 16) & 0xFFu) / 255.0f;
    const float da = ((dstColor >> 24) & 0xFFu) / 255.0f;
    const float outA = a + da * (1.0f - a);
    float outR = sr, outG = sg, outB = sb;
    if (outA > 1e-5f) {
        outR = (sr * a + dr * da * (1.0f - a)) / outA;
        outG = (sg * a + dg * da * (1.0f - a)) / outA;
        outB = (sb * a + db * da * (1.0f - a)) / outA;
    }
    const uint32_t R = uint32_t(std::max(0.0f, std::min(1.0f, outR)) * 255.0f + 0.5f);
    const uint32_t G = uint32_t(std::max(0.0f, std::min(1.0f, outG)) * 255.0f + 0.5f);
    const uint32_t B = uint32_t(std::max(0.0f, std::min(1.0f, outB)) * 255.0f + 0.5f);
    const uint32_t A = uint32_t(std::max(0.0f, std::min(1.0f, outA)) * 255.0f + 0.5f);
    return R | (G << 8) | (B << 16) | (A << 24);
}

// Per-voxel color/union decision shared by stampStroke (flat) and stampStrokeTube
// (round tube). Given the new shape distance `d` (already the restricted-chain
// SDF, NOT yet clamped) and the stored voxel (oldD/dstColor), it returns whether
// the voxel must be allocated/written and the resulting distance/color:
//   - shape union always applies (min distance), regardless of alpha;
//   - opaque (sa >= 0.999): closest-wins, keep the nearest solid's color;
//   - translucent: source-over with per-voxel coverage from the hardness falloff,
//     `t = clamp(-d / covWidth)`, `q = 1-t`, `cov = 1 - smoothstep(hardness,1,q)`.
// `covWidth` is the local radius (halfWidth for the flat stroke, the tube radius
// for the tube). `needAlloc` is true when the distance or color must be written.
struct VoxelWrite {
    bool     needAlloc = false;
    bool     closer = false;
    bool     doColor = false;
    uint32_t outColor = 0;
};

inline VoxelWrite writeStrokeVoxel(float d, float oldD, uint32_t dstColor, uint32_t rgba,
                                   float sa, float hardness, bool opaque, float covWidth, float sr,
                                   float sg, float sb) {
    VoxelWrite w;
    w.closer = d < oldD;
    w.needAlloc = w.closer;
    w.outColor = dstColor;
    if (opaque) {
        if (w.closer) {
            w.outColor = (rgba & 0x00FFFFFFu) | 0xFF000000u;
            w.doColor = true;
        }
    } else {
        const float t = std::max(0.0f, std::min(1.0f, -d / covWidth));
        const float q = 1.0f - t; // 0 center .. 1 rim
        const float cov = 1.0f - smoothstep(hardness, 1.0f, q);
        const float a = sa * cov;
        if (a > 0.0f) {
            w.needAlloc = true;
            w.outColor = blendSourceOver(dstColor, sr, sg, sb, sa, cov);
            w.doColor = true;
        }
    }
    return w;
}

} // namespace

int64_t SdfVolume::packBrickKey(int bx, int by, int bz) {
    const uint64_t k = ((uint64_t(uint32_t(bx)) & kMask) << (2 * kShift)) |
                       ((uint64_t(uint32_t(by)) & kMask) << kShift) |
                       (uint64_t(uint32_t(bz)) & kMask);
    return int64_t(k);
}

void SdfVolume::unpackBrickKey(int64_t key, int &bx, int &by, int &bz) {
    const uint64_t k = uint64_t(key);
    auto sext = [&](uint64_t v) {
        v &= kMask;
        if (v & (uint64_t(1) << (kShift - 1)))
            return int(v) - int(uint64_t(1) << kShift);
        return int(v);
    };
    bx = sext(k >> (2 * kShift));
    by = sext(k >> kShift);
    bz = sext(k);
}

SdfVolume::SdfVolume() {}

void SdfVolume::clear() {
    m_bricks.clear();
    m_dirty.clear();
    m_boundsValid = false;
}

sdf::Vec SdfVolume::voxelCenter(int x, int y, int z) const {
    const float v = sdfcfg::kVoxelSize;
    return sdf::Vec{(x + 0.5f) * v, (y + 0.5f) * v, (z + 0.5f) * v};
}

sdf::Vec SdfVolume::worldToGrid(const sdf::Vec &p) const {
    const float v = sdfcfg::kVoxelSize;
    return sdf::Vec{p.x / v, p.y / v, p.z / v};
}

float SdfVolume::distAt(int x, int y, int z) const {
    const int bx = floorDiv(x, kAxis), by = floorDiv(y, kAxis), bz = floorDiv(z, kAxis);
    auto it = m_bricks.find(packBrickKey(bx, by, bz));
    if (it == m_bricks.end())
        return sdfcfg::kEmpty;
    const int lx = x - bx * kAxis, ly = y - by * kAxis, lz = z - bz * kAxis;
    return it->second.dist[localIndex(lx, ly, lz)];
}

uint32_t SdfVolume::colorAt(int x, int y, int z) const {
    const int bx = floorDiv(x, kAxis), by = floorDiv(y, kAxis), bz = floorDiv(z, kAxis);
    auto it = m_bricks.find(packBrickKey(bx, by, bz));
    if (it == m_bricks.end())
        return 0x00FFFFFFu;
    const int lx = x - bx * kAxis, ly = y - by * kAxis, lz = z - bz * kAxis;
    return it->second.color[localIndex(lx, ly, lz)];
}

SdfVolume::Brick &SdfVolume::ensureBrick(int x, int y, int z) {
    const int bx = floorDiv(x, kAxis), by = floorDiv(y, kAxis), bz = floorDiv(z, kAxis);
    const int64_t key = packBrickKey(bx, by, bz);
    auto it = m_bricks.find(key);
    if (it != m_bricks.end())
        return it->second;

    Brick b;
    std::fill(b.dist, b.dist + kN, sdfcfg::kEmpty);
    std::fill(b.color, b.color + kN, 0x00FFFFFFu);

    // Grow the dynamic AABB to include this brick's world extent.
    const float v = sdfcfg::kVoxelSize;
    const float x0 = bx * kAxis * v, y0 = by * kAxis * v, z0 = bz * kAxis * v;
    const float x1 = x0 + kAxis * v, y1 = y0 + kAxis * v, z1 = z0 + kAxis * v;
    if (!m_boundsValid) {
        m_bmin = sdf::Vec{x0, y0, z0};
        m_bmax = sdf::Vec{x1, y1, z1};
        m_boundsValid = true;
    } else {
        m_bmin.x = std::min(m_bmin.x, x0); m_bmin.y = std::min(m_bmin.y, y0); m_bmin.z = std::min(m_bmin.z, z0);
        m_bmax.x = std::max(m_bmax.x, x1); m_bmax.y = std::max(m_bmax.y, y1); m_bmax.z = std::max(m_bmax.z, z1);
    }

    m_dirty.insert(key);
    return m_bricks.emplace(key, std::move(b)).first->second;
}

void SdfVolume::restoreBrick(int64_t key, const Brick &brick) {
    int bx = 0, by = 0, bz = 0;
    unpackBrickKey(key, bx, by, bz);
    // Grow the AABB with the exact formula ensureBrick() uses.
    const float v = sdfcfg::kVoxelSize;
    const float x0 = bx * kAxis * v, y0 = by * kAxis * v, z0 = bz * kAxis * v;
    const float x1 = x0 + kAxis * v, y1 = y0 + kAxis * v, z1 = z0 + kAxis * v;
    if (!m_boundsValid) {
        m_bmin = sdf::Vec{x0, y0, z0};
        m_bmax = sdf::Vec{x1, y1, z1};
        m_boundsValid = true;
    } else {
        m_bmin.x = std::min(m_bmin.x, x0); m_bmin.y = std::min(m_bmin.y, y0); m_bmin.z = std::min(m_bmin.z, z0);
        m_bmax.x = std::max(m_bmax.x, x1); m_bmax.y = std::max(m_bmax.y, y1); m_bmax.z = std::max(m_bmax.z, z1);
    }
    // Insert without dirty-marking: a restored volume is clean by definition;
    // the next relayout()/full upload supersedes any GPU state.
    m_bricks[key] = brick;
}

void SdfVolume::setVoxel(int x, int y, int z, float d, uint32_t color) {
    const int bx = floorDiv(x, kAxis), by = floorDiv(y, kAxis), bz = floorDiv(z, kAxis);
    Brick &b = ensureBrick(x, y, z);
    const int lx = x - bx * kAxis, ly = y - by * kAxis, lz = z - bz * kAxis;
    const int li = localIndex(lx, ly, lz);
    b.dist[li] = clEmpty(d);
    b.color[li] = color;
    m_dirty.insert(packBrickKey(bx, by, bz));
}

void SdfVolume::eraseVoxel(int x, int y, int z) {
    const int bx = floorDiv(x, kAxis), by = floorDiv(y, kAxis), bz = floorDiv(z, kAxis);
    const int64_t key = packBrickKey(bx, by, bz);
    auto it = m_bricks.find(key);
    if (it == m_bricks.end())
        return;
    const int lx = x - bx * kAxis, ly = y - by * kAxis, lz = z - bz * kAxis;
    const int li = localIndex(lx, ly, lz);
    it->second.dist[li] = sdfcfg::kEmpty;
    it->second.color[li] = 0x00FFFFFFu;
    m_dirty.insert(key);
}

uint32_t SdfVolume::colorNearest(const sdf::Vec &p) const {
    const sdf::Vec g = worldToGrid(p);
    return colorAt(int(std::floor(g.x)), int(std::floor(g.y)), int(std::floor(g.z)));
}

float SdfVolume::sampleDist(const sdf::Vec &p) const {
    const sdf::Vec g = worldToGrid(p);
    const int x0 = int(std::floor(g.x)), y0 = int(std::floor(g.y)), z0 = int(std::floor(g.z));
    const float fx = g.x - x0, fy = g.y - y0, fz = g.z - z0;
    auto at = [&](int x, int y, int z) { return distAt(x, y, z); };
    const float c00 = at(x0, y0, z0) * (1 - fx) + at(x0 + 1, y0, z0) * fx;
    const float c10 = at(x0, y0 + 1, z0) * (1 - fx) + at(x0 + 1, y0 + 1, z0) * fx;
    const float c01 = at(x0, y0, z0 + 1) * (1 - fx) + at(x0 + 1, y0, z0 + 1) * fx;
    const float c11 = at(x0, y0 + 1, z0 + 1) * (1 - fx) + at(x0 + 1, y0 + 1, z0 + 1) * fx;
    const float c0 = c00 * (1 - fy) + c10 * fy;
    const float c1 = c01 * (1 - fy) + c11 * fy;
    return c0 * (1 - fz) + c1 * fz;
}

sdf::Vec SdfVolume::sampleGrad(const sdf::Vec &p, float h) const {
    const float xp = sampleDist(p + sdf::Vec{h, 0.0f, 0.0f});
    const float xm = sampleDist(p - sdf::Vec{h, 0.0f, 0.0f});
    const float yp = sampleDist(p + sdf::Vec{0.0f, h, 0.0f});
    const float ym = sampleDist(p - sdf::Vec{0.0f, h, 0.0f});
    const float zp = sampleDist(p + sdf::Vec{0.0f, 0.0f, h});
    const float zm = sampleDist(p - sdf::Vec{0.0f, 0.0f, h});
    const float inv = 1.0f / (2.0f * h);
    const sdf::Vec g{(xp - xm) * inv, (yp - ym) * inv, (zp - zm) * inv};
    const float len = sdf::length(g);
    if (len < 1e-9f)
        return sdf::Vec{0.0f, 0.0f, 1.0f};
    return g * (1.0f / len);
}

float SdfVolume::brickMinDist(const Brick &b) {
    float m = b.dist[0];
    for (int i = 1; i < kN; ++i)
        m = std::min(m, b.dist[i]);
    return m;
}

void SdfVolume::stampStroke(const sdf::Vec *pts, int n, const sdf::Vec &nrm, float planeD, float halfWidth,
                            float halfThick, uint32_t rgba, float hardness, sdf::BrushTip tip,
                            const float *halfWidths) {
    if (n < 2)
        return;

    const float sa = ((rgba >> 24) & 0xFFu) / 255.0f;
    if (sa <= 0.0f)
        return;
    hardness = std::max(0.0f, std::min(1.0f, hardness));
    const bool opaque = sa >= 0.999f;

    // A distance halo is written so the field stays continuous into empty space
    // (unallocated voxels beyond the halo read kEmpty == the true distance at the
    // halo edge). Only the bricks touched by the stroke are visited, not the whole
    // AABB, which for a long polyline is mostly empty space far from it.
    // The attribution radius uses the widest point so a tapered stroke still
    // visits every brick its widest segment can touch.
    float maxHalfWidth = halfWidth;
    if (halfWidths) {
        for (int i = 0; i < n; ++i)
            maxHalfWidth = std::max(maxHalfWidth, halfWidths[i]);
    }
    float inR, nR;
    strokeAttribRadii(maxHalfWidth, halfThick, inR, nR);
    BrickSegLists lists;
    buildBrickSegLists(pts, n, nrm, inR, nR, lists);

    const float sr = ((rgba >>  0) & 0xFFu) / 255.0f;
    const float sg = ((rgba >>  8) & 0xFFu) / 255.0f;
    const float sb = ((rgba >> 16) & 0xFFu) / 255.0f;

    forEachBrick(this, lists.keys,
        [&](PendingBrick &pb, int x, int y, int z, int li) {
            const int *seg = lists.segIdx.data() + lists.starts[pb.slot];
            const int nseg = lists.starts[pb.slot + 1] - lists.starts[pb.slot];
            const sdf::Vec p = voxelCenter(x, y, z);
            float d =
                clEmpty(sdf::sdStrokeSegments(p, pts, seg, nseg, nrm, planeD, halfWidth, halfThick, tip,
                                              halfWidths));
            const float oldD = pb.local.dist[li];
            d = smoothUnion(oldD, d, m_mergeRadius);
            const VoxelWrite w = writeStrokeVoxel(d, oldD, pb.local.color[li], rgba, sa,
                                                  hardness, opaque, halfWidth, sr, sg, sb);
            if (!w.needAlloc)
                return;
            if (w.closer)
                pb.local.dist[li] = d;
            if (w.doColor)
                pb.local.color[li] = w.outColor;
            pb.changed = true;
        },
        [&](PendingBrick &pb) {
            ensureBrick(pb.x0, pb.y0, pb.z0) = std::move(pb.local);
            m_dirty.insert(pb.key);
        });

    // Serial instrumentation reduction (never touched inside the parallel loop).
    for (size_t bi = 0; bi < lists.keys.size(); ++bi) {
        const int nseg = lists.starts[bi + 1] - lists.starts[bi];
        ++m_visitedBricks;
        m_segEvals += uint64_t(kN) * uint64_t(nseg);
        if (uint32_t(nseg) > m_maxBrickSeg)
            m_maxBrickSeg = uint32_t(nseg);
    }
}

void SdfVolume::stampRegion(const float *edt, int mw, int mh, const RegionXform &xf,
                            const sdf::Vec &nrm, float planeD, float halfThick, uint32_t rgba,
                            float hardness) {
    if (!edt || mw <= 0 || mh <= 0 || xf.fbW <= 0 || xf.fbH <= 0)
        return;

    const float sa = ((rgba >> 24) & 0xFFu) / 255.0f;
    if (sa <= 0.0f)
        return;
    hardness = std::max(0.0f, std::min(1.0f, hardness));
    const bool opaque = sa >= 0.999f;
    const sdf::Vec n = sdf::normalize(nrm);
    const float ht = std::max(0.0f, halfThick);

    // Region bbox in mask pixels: the drawn foreground is `edt <= 0` (inside is
    // negative, foreground boundary is 0, outside is positive). The 3D footprint
    // is exactly this region, so the AABB is built from its corners.
    int rx0, ry0, rx1, ry1;
    if (!findRegionBbox(edt, mw, mh, rx0, ry0, rx1, ry1))
        return; // empty region

    // Unproject the 4 screen corners of the region bbox onto the plane (model
    // space) and take their AABB. A grazing corner is clamped to a far depth so
    // the AABB stays bounded; per-voxel depth<=0 still skips the write.
    float inv[16];
    invertModel(xf.model, inv);
    const float csx[4] = {float(rx0), float(rx1), float(rx0), float(rx1)};
    const float csy[4] = {float(ry0), float(ry0), float(ry1), float(ry1)};
    float lox = 1e30f, loy = 1e30f, loz = 1e30f;
    float hix = -1e30f, hiy = -1e30f, hiz = -1e30f;
    for (int i = 0; i < 4; ++i) {
        sdf::Vec m;
        if (!maskPointOnPlane(xf, inv, n, planeD, csx[i], csy[i], m))
            continue;
        lox = std::min(lox, m.x); hix = std::max(hix, m.x);
        loy = std::min(loy, m.y); hiy = std::max(hiy, m.y);
        loz = std::min(loz, m.z); hiz = std::max(hiz, m.z);
    }
    if (lox > hix)
        return; // every corner grazing -> nothing well-defined to fill

    // Grow by the halo (+2 voxels of slack) so the distance field is written
    // continuously into empty space, then enumerate the covering bricks.
    const float v = sdfcfg::kVoxelSize;
    const float margin = (sdfcfg::kHalo + 2.0f) * v;
    lox -= margin; loy -= margin; loz -= margin;
    hix += margin; hiy += margin; hiz += margin;
    const float bw = float(kAxis) * v;
    const int bx0 = int(std::floor(lox / bw)), bx1 = int(std::floor(hix / bw));
    const int by0 = int(std::floor(loy / bw)), by1 = int(std::floor(hiy / bw));
    const int bz0 = int(std::floor(loz / bw)), bz1 = int(std::floor(hiz / bw));

    const float sr = ((rgba >>  0) & 0xFFu) / 255.0f;
    const float sg = ((rgba >>  8) & 0xFFu) / 255.0f;
    const float sb = ((rgba >> 16) & 0xFFu) / 255.0f;
    const float invFbH = 1.0f / float(xf.fbH);

    // Brick keys to visit (row-major over the brick box).
    std::vector<int64_t> keys;
    keys.reserve(size_t(bx1 - bx0 + 1) * size_t(by1 - by0 + 1) * size_t(bz1 - bz0 + 1));
    for (int bz = bz0; bz <= bz1; ++bz)
        for (int by = by0; by <= by1; ++by)
            for (int bx = bx0; bx <= bx1; ++bx)
                keys.push_back(packBrickKey(bx, by, bz));

    forEachBrick(this, keys,
        [&](const PendingBrick &pb) -> bool {
            // Cheap reject: if all 8 brick corners project outside the framebuffer
            // (or behind the camera) the brick cannot touch the drawn region.
            bool anyInside = false;
            for (int i = 0; i < 8 && !anyInside; ++i) {
                const sdf::Vec c = voxelCenter(pb.x0 + ((i & 1) ? kAxis : 0),
                                               pb.y0 + ((i & 2) ? kAxis : 0),
                                               pb.z0 + ((i & 4) ? kAxis : 0));
                const sdf::Vec w = xformPoint(xf.model, c);
                float sx, sy;
                if (projectToMask(xf, w, sx, sy) && sx >= 0.0f && sx < float(xf.fbW) && sy >= 0.0f &&
                    sy < float(xf.fbH))
                    anyInside = true;
            }
            return anyInside;
        },
        [&](PendingBrick &pb, int x, int y, int z, int li) {
            const sdf::Vec p = voxelCenter(x, y, z);
            const sdf::Vec world = xformPoint(xf.model, p);
            const float depth = xf.camDist - world.z;
            if (depth <= 1e-4f)
                return; // behind / at the camera -> outside
            const float halfH = depth * xf.tanHalfFov;
            const float halfW = halfH * xf.aspect;
            if (halfW <= 1e-6f || halfH <= 1e-6f)
                return;
            const float sx = (world.x / halfW + 1.0f) * 0.5f * float(xf.fbW);
            const float sy = (1.0f - world.y / halfH) * 0.5f * float(xf.fbH);
            if (sx < 0.0f || sy < 0.0f || sx > float(mw - 1) || sy > float(mh - 1))
                return; // projects outside the mask -> outside

            const float edtPx = edtBilinear(edt, mw, mh, sx, sy);
            const float worldPerPx = 2.0f * depth * xf.tanHalfFov * invFbH;
            const float d2D = edtPx * worldPerPx; // in-plane world distance
            const float along = sdf::dot(p, n) - planeD;
            float dPrism = std::max(d2D, std::fabs(along) - ht);
            dPrism = clEmpty(dPrism);

            const float oldD = pb.local.dist[li];
            dPrism = smoothUnion(oldD, dPrism, m_mergeRadius);
            const VoxelWrite w = writeStrokeVoxel(dPrism, oldD, pb.local.color[li],
                                                  rgba, sa, hardness, opaque, ht, sr, sg, sb);
            if (!w.needAlloc)
                return;
            if (w.closer)
                pb.local.dist[li] = dPrism;
            if (w.doColor)
                pb.local.color[li] = w.outColor;
            pb.changed = true;
        },
        [&](PendingBrick &pb) {
            ensureBrick(pb.x0, pb.y0, pb.z0) = std::move(pb.local);
            m_dirty.insert(pb.key);
        });

    // Instrumentation: one "segment" per visited brick (region fill has no
    // segments; count the 512-voxel brick visits for the commit-cost gates).
    for (size_t bi = 0; bi < keys.size(); ++bi) {
        ++m_visitedBricks;
        m_segEvals += uint64_t(kN);
    }
}

void SdfVolume::stampStrokeTube(const sdf::Vec *pts, int n, const float *radii, uint32_t rgba,
                                float hardness) {
    if (n < 2 || !radii)
        return;

    const float sa = ((rgba >> 24) & 0xFFu) / 255.0f;
    if (sa <= 0.0f)
        return;
    hardness = std::max(0.0f, std::min(1.0f, hardness));
    const bool opaque = sa >= 0.999f;

    // Widest radius drives the isotropic attribution box and the coverage width.
    float maxR = radii[0];
    for (int i = 1; i < n; ++i)
        maxR = std::max(maxR, radii[i]);

    // Tube attribution is isotropic: a segment farther than inR (3D) from a voxel
    // cannot bring its capsule within the joint smin range (k = 0.5*maxR). The
    // normal is a dummy +Z; buildBrickSegLists then expands equally on all axes.
    const float e = sdfcfg::kEmpty;
    const float m = 4.0f * sdfcfg::kVoxelSize;
    const float inR = 1.5f * maxR + e + m;
    const sdf::Vec nrm{0.0f, 0.0f, 1.0f};
    BrickSegLists lists;
    buildBrickSegLists(pts, n, nrm, inR, inR, lists);

    const float sr = ((rgba >>  0) & 0xFFu) / 255.0f;
    const float sg = ((rgba >>  8) & 0xFFu) / 255.0f;
    const float sb = ((rgba >> 16) & 0xFFu) / 255.0f;

    forEachBrick(this, lists.keys,
        [&](PendingBrick &pb, int x, int y, int z, int li) {
            const int *seg = lists.segIdx.data() + lists.starts[pb.slot];
            const int nseg = lists.starts[pb.slot + 1] - lists.starts[pb.slot];
            const sdf::Vec p = voxelCenter(x, y, z);
            float d = clEmpty(sdf::sdStrokeTubeSegments(p, pts, seg, nseg, radii));

            const float oldD = pb.local.dist[li];
            d = smoothUnion(oldD, d, m_mergeRadius);
            const VoxelWrite w = writeStrokeVoxel(d, oldD, pb.local.color[li], rgba, sa,
                                                  hardness, opaque, maxR, sr, sg, sb);
            if (!w.needAlloc)
                return;
            if (w.closer)
                pb.local.dist[li] = d;
            if (w.doColor)
                pb.local.color[li] = w.outColor;
            pb.changed = true;
        },
        [&](PendingBrick &pb) {
            ensureBrick(pb.x0, pb.y0, pb.z0) = std::move(pb.local);
            m_dirty.insert(pb.key);
        });

    for (size_t bi = 0; bi < lists.keys.size(); ++bi) {
        const int nseg = lists.starts[bi + 1] - lists.starts[bi];
        ++m_visitedBricks;
        m_segEvals += uint64_t(kN) * uint64_t(nseg);
        if (uint32_t(nseg) > m_maxBrickSeg)
            m_maxBrickSeg = uint32_t(nseg);
    }
}

void SdfVolume::stampStrokeTubeFlat(const sdf::Vec *pts, int n, const sdf::Vec &nrm,
                                    const float *radiiWide, float flat, uint32_t rgba, float hardness) {
    if (n < 2 || !radiiWide)
        return;

    const float sa = ((rgba >> 24) & 0xFFu) / 255.0f;
    if (sa <= 0.0f)
        return;
    hardness = std::max(0.0f, std::min(1.0f, hardness));
    const bool opaque = sa >= 0.999f;

    // Widest semi-axis (in-plane radius, or the taller normal radius if flat > 1)
    // drives the isotropic attribution box and the coverage width.
    float maxR = radiiWide[0];
    for (int i = 1; i < n; ++i)
        maxR = std::max(maxR, radiiWide[i]);
    maxR *= flat > 1.0f ? flat : 1.0f;

    const float e = sdfcfg::kEmpty;
    const float m = 4.0f * sdfcfg::kVoxelSize;
    const float inR = 1.5f * maxR + e + m;
    BrickSegLists lists;
    buildBrickSegLists(pts, n, nrm, inR, inR, lists); // isotropic: covers both semi-axes

    const float sr = ((rgba >>  0) & 0xFFu) / 255.0f;
    const float sg = ((rgba >>  8) & 0xFFu) / 255.0f;
    const float sb = ((rgba >> 16) & 0xFFu) / 255.0f;

    forEachBrick(this, lists.keys,
        [&](PendingBrick &pb, int x, int y, int z, int li) {
            const int *seg = lists.segIdx.data() + lists.starts[pb.slot];
            const int nseg = lists.starts[pb.slot + 1] - lists.starts[pb.slot];
            const sdf::Vec p = voxelCenter(x, y, z);
            float d = clEmpty(sdf::sdStrokeTubeFlatSegments(p, pts, seg, nseg, nrm, radiiWide, flat));

            const float oldD = pb.local.dist[li];
            d = smoothUnion(oldD, d, m_mergeRadius);
            const VoxelWrite w = writeStrokeVoxel(d, oldD, pb.local.color[li], rgba, sa,
                                                  hardness, opaque, maxR, sr, sg, sb);
            if (!w.needAlloc)
                return;
            if (w.closer)
                pb.local.dist[li] = d;
            if (w.doColor)
                pb.local.color[li] = w.outColor;
            pb.changed = true;
        },
        [&](PendingBrick &pb) {
            ensureBrick(pb.x0, pb.y0, pb.z0) = std::move(pb.local);
            m_dirty.insert(pb.key);
        });

    for (size_t bi = 0; bi < lists.keys.size(); ++bi) {
        const int nseg = lists.starts[bi + 1] - lists.starts[bi];
        ++m_visitedBricks;
        m_segEvals += uint64_t(kN) * uint64_t(nseg);
        if (uint32_t(nseg) > m_maxBrickSeg)
            m_maxBrickSeg = uint32_t(nseg);
    }
}

void SdfVolume::stampStrokeTubeMetaball(const sdf::Vec *pts, int n, const sdf::Vec &nrm,
                                        const float *radiiWide, float flat,
                                        const MetaParams &mp, uint32_t rgba, float hardness) {
    if (n < 2 || !pts || !radiiWide)
        return;

    const float sa = ((rgba >> 24) & 0xFFu) / 255.0f;
    if (sa <= 0.0f)
        return;
    hardness = std::max(0.0f, std::min(1.0f, hardness));
    const bool opaque = sa >= 0.999f;

    const float v = sdfcfg::kVoxelSize;
    const float kScale = std::max(0.05f, mp.kernelScale);
    const float threshold = std::max(1e-4f, mp.threshold);
    const float edge = std::max(v, mp.edge);
    const bool precise = mp.precision >= 0.5f;
    const float flatC = std::max(0.02f, flat);
    const float merge = m_mergeRadius;

    // Widest semi-axis drives the isotropic attribution box and coverage width.
    float maxR = radiiWide[0];
    for (int i = 1; i < n; ++i)
        maxR = std::max(maxR, radiiWide[i]);
    maxR = std::max(v, maxR * (flatC > 1.0f ? flatC : 1.0f));

    const float e = sdfcfg::kEmpty;
    const float m = 4.0f * v;
    const float inR = 1.5f * maxR + e + m;
    BrickSegLists lists;
    buildBrickSegLists(pts, n, nrm, inR, inR, lists); // isotropic: covers both semi-axes

    // Seeds along the tube, resampled so the compact field is continuous (a
    // coarse polyline would otherwise leave a weak middle -> two lobes). The
    // support is the TRUE kernel radius R = kernelScale * local radius.
    std::vector<sdf::Vec> centers;
    std::vector<float>     support;
    centers.reserve(size_t(n) * 2);
    support.reserve(size_t(n) * 2);
    for (int i = 0; i < n; ++i) {
        centers.push_back(pts[i]);
        support.push_back(std::max(2.0f * v, kScale * radiiWide[i]));
        if (i + 1 >= n)
            continue;
        const sdf::Vec a = pts[i], b = pts[i + 1];
        const float rmin = std::max(v, std::min(radiiWide[i], radiiWide[i + 1]));
        const float step = std::max(2.0f * v, 0.5f * rmin);
        const float len = sdf::length(b - a);
        const int k = int(std::floor(len / step));
        for (int j = 1; j <= k; ++j) {
            const float t = float(j) / float(k + 1);
            centers.push_back(a + (b - a) * t);
            support.push_back(std::max(2.0f * v, kScale * rmin));
        }
    }
    SeedLists seedLists;
    buildSeedBrickLists(centers, support, seedLists);

    // Unified brick set + per-slot segment/seed slices.
    std::vector<int64_t> keys = seedLists.keys;
    std::unordered_map<int64_t, int> keyToSlot;
    keyToSlot.reserve(seedLists.keys.size() + lists.keys.size());
    for (size_t i = 0; i < keys.size(); ++i)
        keyToSlot[keys[i]] = int(i);
    for (const int64_t k : lists.keys) {
        if (keyToSlot.emplace(k, int(keys.size())).second)
            keys.push_back(k);
    }
    std::vector<int> segSlot(keys.size(), -1), seedSlot(keys.size(), -1);
    for (size_t i = 0; i < lists.keys.size(); ++i)
        segSlot[keyToSlot[lists.keys[i]]] = int(i);
    for (size_t i = 0; i < seedLists.keys.size(); ++i)
        seedSlot[keyToSlot[seedLists.keys[i]]] = int(i);

    const float sr = ((rgba >>  0) & 0xFFu) / 255.0f;
    const float sg = ((rgba >>  8) & 0xFFu) / 255.0f;
    const float sb = ((rgba >> 16) & 0xFFu) / 255.0f;

    forEachBrick(this, keys,
        [&](PendingBrick &pb, int x, int y, int z, int li) {
            const int s = segSlot[pb.slot];
            const int nseg = (s >= 0) ? lists.starts[s + 1] - lists.starts[s] : 0;
            const int *seg = (s >= 0) ? lists.segIdx.data() + lists.starts[s] : nullptr;
            const int q = seedSlot[pb.slot];
            const int nseed = (q >= 0) ? seedLists.starts[q + 1] - seedLists.starts[q] : 0;
            const int *sidx = (q >= 0) ? seedLists.seedIdx.data() + seedLists.starts[q] : nullptr;

            const sdf::Vec p = voxelCenter(x, y, z);

            // Precise tube SDF (the silhouette; kEmpty if no segment here).
            const float dTube = (nseg > 0)
                ? clEmpty(sdf::sdStrokeTubeFlatSegments(p, pts, seg, nseg, nrm, radiiWide, flatC))
                : sdfcfg::kEmpty;

            // Metaball potential + gradient over this brick's seed list.
            float F = 0.0f, gx = 0.0f, gy = 0.0f, gz = 0.0f;
            for (int si = 0; si < nseed; ++si) {
                const sdf::Vec d = p - centers[sidx[si]];
                const float R = support[sidx[si]];
                const float R2 = R * R;
                const float r2 = sdf::dot(d, d);
                if (r2 >= R2)
                    continue;
                const float q = 1.0f - r2 / R2;
                const float q2 = q * q;
                F += q2 * q;
                const float w = -6.0f * q2 / R2;
                gx += d.x * w; gy += d.y * w; gz += d.z * w;
            }

            float dBody;
            if (F <= 1e-6f) {
                dBody = dTube; // no metaball support -> the exact tube
            } else {
                const float g = std::sqrt(gx * gx + gy * gy + gz * gz);
                float dMeta = (threshold - F) / std::max(g, 1e-6f);
                dMeta = std::max(-e, std::min(e, dMeta));
                dBody = precise ? smin(dMeta, dTube, edge) : dMeta;
            }

            const float oldD = pb.local.dist[li];
            const float dNew = smoothUnion(oldD, dBody, merge);
            const VoxelWrite w = writeStrokeVoxel(dNew, oldD, pb.local.color[li], rgba, sa,
                                                  hardness, opaque, maxR, sr, sg, sb);
            if (!w.needAlloc)
                return;
            if (w.closer)
                pb.local.dist[li] = dNew;
            if (w.doColor)
                pb.local.color[li] = w.outColor;
            pb.changed = true;
        },
        [&](PendingBrick &pb) {
            ensureBrick(pb.x0, pb.y0, pb.z0) = std::move(pb.local);
            m_dirty.insert(pb.key);
        });

    // Instrumentation: count the 512-voxel brick visits and the largest seed list.
    for (size_t bi = 0; bi < keys.size(); ++bi) {
        const int q = seedSlot[bi];
        const int nseed = (q >= 0) ? seedLists.starts[q + 1] - seedLists.starts[q] : 0;
        ++m_visitedBricks;
        m_segEvals += uint64_t(kN) * uint64_t(std::max(1, nseed));
        if (uint32_t(nseed) > m_maxBrickSeg)
            m_maxBrickSeg = uint32_t(nseed);
    }
}

void SdfVolume::stampRegionTransition(const float *edt, int mw, int mh, const RegionXform &xf,
                                      const sdf::Vec &nrm, const SheetContact *contacts, int nContacts,
                                      float halfThick, float falloff, uint32_t rgba, float hardness) {
    if (!edt || mw <= 0 || mh <= 0 || xf.fbW <= 0 || xf.fbH <= 0)
        return;
    if (nContacts < 0)
        nContacts = 0;

    const float sa = ((rgba >> 24) & 0xFFu) / 255.0f;
    if (sa <= 0.0f)
        return;
    hardness = std::max(0.0f, std::min(1.0f, hardness));
    const bool opaque = sa >= 0.999f;
    const sdf::Vec n = sdf::normalize(nrm);
    const float ht = std::max(0.0f, halfThick);
    const float rFall = std::max(0.0f, falloff);

    // Region bbox in mask pixels: the drawn footprint is `edt <= 0`. The 3D
    // footprint is exactly this region, so the AABB comes from its corners.
    int rx0, ry0, rx1, ry1;
    if (!findRegionBbox(edt, mw, mh, rx0, ry0, rx1, ry1))
        return; // empty region

    // Unproject the 4 screen corners of the region bbox onto the cursor plane
    // (depth = camDist, model space) and take their AABB. The per-voxel depth<=0
    // test still skips anything behind the camera.
    float inv[16];
    invertModel(xf.model, inv);
    const float cursorPlaneD = 0.0f; // world z of the cursor plane (model space)
    const float csx[4] = {float(rx0), float(rx1), float(rx0), float(rx1)};
    const float csy[4] = {float(ry0), float(ry0), float(ry1), float(ry1)};
    float lox = 1e30f, loy = 1e30f, loz = 1e30f;
    float hix = -1e30f, hiy = -1e30f, hiz = -1e30f;
    for (int i = 0; i < 4; ++i) {
        sdf::Vec m;
        if (!maskPointOnPlane(xf, inv, n, cursorPlaneD, csx[i], csy[i], m))
            continue;
        lox = std::min(lox, m.x); hix = std::max(hix, m.x);
        loy = std::min(loy, m.y); hiy = std::max(hiy, m.y);
        loz = std::min(loz, m.z); hiz = std::max(hiz, m.z);
    }
    if (lox > hix)
        return; // every corner grazing

    // The sheet depth varies with the contour contacts (along `n`), and the plate
    // straddles it (along in [-ht,0]). Seed the AABB with the contact extents along
    // `n` and pad by the plate half-thickness so the whole body + halo is covered.
    for (int k = 0; k < nContacts; ++k) {
        const float dn = contacts[k].depth;
        const sdf::Vec base = n * dn;
        lox = std::min(lox, base.x); hix = std::max(hix, base.x);
        loy = std::min(loy, base.y); hiy = std::max(hiy, base.y);
        loz = std::min(loz, base.z); hiz = std::max(hiz, base.z);
    }
    {
        const sdf::Vec pad = n * ht;
        const float px = std::fabs(pad.x), py = std::fabs(pad.y), pz = std::fabs(pad.z);
        lox -= px; loy -= py; loz -= pz;
        hix += px; hiy += py; hiz += pz;
    }

    // Grow by the halo (+2 voxels of slack) so the field is written continuously
    // into empty space, then enumerate the covering bricks.
    const float v = sdfcfg::kVoxelSize;
    const float margin = (sdfcfg::kHalo + 2.0f) * v;
    lox -= margin; loy -= margin; loz -= margin;
    hix += margin; hiy += margin; hiz += margin;
    const float bw = float(kAxis) * v;
    const int bx0 = int(std::floor(lox / bw)), bx1 = int(std::floor(hix / bw));
    const int by0 = int(std::floor(loy / bw)), by1 = int(std::floor(hiy / bw));
    const int bz0 = int(std::floor(loz / bw)), bz1 = int(std::floor(hiz / bw));

    const float sr = ((rgba >>  0) & 0xFFu) / 255.0f;
    const float sg = ((rgba >>  8) & 0xFFu) / 255.0f;
    const float sb = ((rgba >> 16) & 0xFFu) / 255.0f;
    const float invFbH = 1.0f / float(xf.fbH);

    // Shepard depth grid over the screen bbox: z(i,j) = sum_k w_k d_k / sum_k w_k,
    // w_k = 1/((sx_i-sx_k)^2 + (sy_j-sy_k)^2 + r^2), r = max(2*voxel, falloff). The
    // grid is sampled bilinearly per voxel; `along = dot(p,n) - sheet` is then the
    // exact signed distance to the (piecewise-bilinear) height field.
    constexpr int kG = 64;
    const float r2 = std::pow(std::max(2.0f * v, rFall), 2.0f);
    ShepardGrid sheet;
    sheet.build(contacts, nContacts, rx0, ry0, rx1, ry1,
                0.0f /* priorWeight */, cursorPlaneD, r2);
    auto sheetAt = [&](float sx, float sy) -> float { return sheet.at(sx, sy); };

    std::vector<int64_t> keys;
    keys.reserve(size_t(bx1 - bx0 + 1) * size_t(by1 - by0 + 1) * size_t(bz1 - bz0 + 1));
    for (int bz = bz0; bz <= bz1; ++bz)
        for (int by = by0; by <= by1; ++by)
            for (int bx = bx0; bx <= bx1; ++bx)
                keys.push_back(packBrickKey(bx, by, bz));

    // Phase A + B via forEachBrick.
    forEachBrick(this, keys,
        [&](const PendingBrick &pb) -> bool {
            // Cheap reject: if all 8 brick corners project outside the framebuffer (or
            // behind the camera) the brick cannot touch the drawn region.
            bool anyInside = false;
            for (int i = 0; i < 8 && !anyInside; ++i) {
                const sdf::Vec c = voxelCenter(pb.x0 + ((i & 1) ? kAxis : 0),
                                               pb.y0 + ((i & 2) ? kAxis : 0),
                                               pb.z0 + ((i & 4) ? kAxis : 0));
                const sdf::Vec w = xformPoint(xf.model, c);
                float sx, sy;
                if (projectToMask(xf, w, sx, sy) && sx >= 0.0f && sx < float(xf.fbW) && sy >= 0.0f &&
                    sy < float(xf.fbH))
                    anyInside = true;
            }
            return anyInside;
        },
        [&](PendingBrick &pb, int x, int y, int z, int li) {
            const sdf::Vec p = voxelCenter(x, y, z);
            const sdf::Vec world = xformPoint(xf.model, p);
            const float depth = xf.camDist - world.z;
            if (depth <= 1e-4f)
                return; // behind / at the camera -> outside
            const float halfH = depth * xf.tanHalfFov;
            const float halfW = halfH * xf.aspect;
            if (halfW <= 1e-6f || halfH <= 1e-6f)
                return;
            const float sx = (world.x / halfW + 1.0f) * 0.5f * float(xf.fbW);
            const float sy = (1.0f - world.y / halfH) * 0.5f * float(xf.fbH);
            if (sx < 0.0f || sy < 0.0f || sx > float(mw - 1) || sy > float(mh - 1))
                return; // projects outside the mask -> outside the brush

            const float edtPx = edtBilinear(edt, mw, mh, sx, sy);
            const float worldPerPx = 2.0f * depth * xf.tanHalfFov * invFbH;
            const float lat = edtPx * worldPerPx; // lateral distance (neg inside)
            const float cover = -lat;             // >0 only inside the footprint

            // Flexible sheet: depth varies smoothly with (sx,sy) to fit the
            // contour contacts. `along` is the exact signed distance to it.
            const float sheet = sheetAt(sx, sy);
            const float along = sdf::dot(p, n) - sheet;

            const float oldD = pb.local.dist[li];
            // Fold the piece front back to the sheet (only where there is
            // piece; the void is left empty so the body can fill it). Gate
            // on oldD<kEmpty so the deep interior is never shifted.
            const float carveFront = smin(along, cover, rFall);
            const float dPiece = (oldD < sdfcfg::kEmpty - 1e-4f)
                ? std::max(oldD, carveFront)
                : sdfcfg::kEmpty;
            // One-sided body straddling the sheet: a slab of height `ht`
            // (along in [-ht,0]) that is 1:1 with the footprint. In the void
            // this is the new mass; over the piece it fuses (union).
            const float dBody = smax(std::max(-ht - along, along), -cover, rFall);
            const float dNew = clEmpty(smin(dPiece, dBody, rFall));
            if (dNew == oldD)
                return;

            uint32_t outColor = pb.local.color[li];
            bool doColor = false;
            // Color only the NEW mass (union made the voxel more solid) and the
            // exposed sheet; the piece keeps its color where it was already solid.
            const bool newMass = dNew < oldD - 1e-6f;
            const bool onSheet = oldD < 0.0f && dNew >= -sdfcfg::kSurfBand;
            if (opaque) {
                if (newMass || onSheet) { // new mass / exposed sheet -> stroke color
                    outColor = (rgba & 0x00FFFFFFu) | 0xFF000000u;
                    doColor = true;
                }
            } else if (newMass || onSheet) {
                // Edge fade over the last ~2 voxels of the footprint.
                const float t = std::max(0.0f, std::min(1.0f, -lat / (2.0f * sdfcfg::kSurfBand)));
                const float cov = 1.0f - smoothstep(hardness, 1.0f, 1.0f - t);
                const float a = sa * cov;
                if (a > 0.0f) {
                    outColor = blendSourceOver(outColor, sr, sg, sb, sa, cov);
                    doColor = true;
                }
            }

            pb.local.dist[li] = dNew;
            if (doColor)
                pb.local.color[li] = outColor;
            pb.changed = true;
        },
        [&](PendingBrick &pb) {
            ensureBrick(pb.x0, pb.y0, pb.z0) = std::move(pb.local);
            m_dirty.insert(pb.key);
        });

    // Instrumentation: one "segment" per visited brick (region transition has no
    // segments; count the 512-voxel brick visits for the commit-cost gates).
    for (size_t bi = 0; bi < keys.size(); ++bi) {
        ++m_visitedBricks;
        m_segEvals += uint64_t(kN);
    }
}

void SdfVolume::stampRegionMetaball(const float *edt, int mw, int mh, const RegionXform &xf,
                                    const sdf::Vec &nrm, const SheetContact *contacts, int nContacts,
                                    float cursorPlaneD, const MetaSeed2D *seeds, int nSeeds,
                                    const MetaParams &mp, uint32_t rgba, float hardness) {
    if (!edt || mw <= 0 || mh <= 0 || xf.fbW <= 0 || xf.fbH <= 0)
        return;
    if (nContacts < 0)
        nContacts = 0;
    if (nSeeds <= 0 || !seeds)
        return; // no seeds -> nothing to add

    const float sa = ((rgba >> 24) & 0xFFu) / 255.0f;
    if (sa <= 0.0f)
        return;
    hardness = std::max(0.0f, std::min(1.0f, hardness));
    const bool opaque = sa >= 0.999f;
    const sdf::Vec n = sdf::normalize(nrm);
    const float v = sdfcfg::kVoxelSize;
    const float ht = std::max(0.0f, mp.height);
    const float rFall = std::max(0.0f, mp.falloff);
    const float bury = std::min(rFall, 0.5f * ht);
    const float kScale = std::max(0.05f, mp.kernelScale);
    const float radiusScale = std::max(0.05f, mp.radiusScale);
    const float threshold = std::max(1e-4f, mp.threshold);
    const bool precise = mp.precision >= 0.5f;

    // Region bbox in mask pixels: the drawn footprint is `edt <= 0` (1:1).
    int rx0, ry0, rx1, ry1;
    if (!findRegionBbox(edt, mw, mh, rx0, ry0, rx1, ry1))
        return; // empty region

    // Inverse model + inverse framebuffer height (used to project seeds onto the
    // sheet). The brick set comes from the per-brick seed lists below, so no AABB
    // enumeration is needed here.
    float inv[16];
    invertModel(xf.model, inv);
    const float invFbH = 1.0f / float(xf.fbH);

    const float sr = ((rgba >>  0) & 0xFFu) / 255.0f;
    const float sg = ((rgba >>  8) & 0xFFu) / 255.0f;
    const float sb = ((rgba >> 16) & 0xFFu) / 255.0f;

    // Shepard depth grid over the screen bbox with the CAMERA PLANE as a fixed
    // prior (weight w0): z = (sum_k w_k d_k + w0*cursorPlaneD) / (sum_k w_k + w0),
    // w_k = 1/((sx-sx_k)^2 + (sy-sy_k)^2 + r^2). w0 is a pseudo-contact at a
    // distance proportional to the region diagonal, so 0 contacts -> the camera
    // plane, 1-2 contacts pull the sheet locally, >=3 contacts follow the piece.
    constexpr int kG = 64;
    constexpr float kPriorFrac = 0.2f; // prior distance = kPriorFrac * region diagonal
    const float rGrid = std::max(2.0f * v, rFall);
    const float r2 = rGrid * rGrid;
    const float diagPx = std::sqrt(float((rx1 - rx0) * (rx1 - rx0) + (ry1 - ry0) * (ry1 - ry0)));
    const float priorDist = kPriorFrac * diagPx;
    const float w0 = 1.0f / (priorDist * priorDist + r2);
    ShepardGrid sheet;
    sheet.build(contacts, nContacts, rx0, ry0, rx1, ry1,
                w0 /* priorWeight */, cursorPlaneD, r2);
    auto sheetAt = [&](float sx, float sy) -> float { return sheet.at(sx, sy); };

    // Project each 2D seed onto the sheet (so it is glued to the piece), convert
    // its pixel radius to world units at that depth, half-bury it, and size the
    // compact kernel support R = kernelScale * r.
    std::vector<sdf::Vec>  centers;
    std::vector<float>     support;
    centers.reserve(size_t(nSeeds));
    support.reserve(size_t(nSeeds));
    for (int i = 0; i < nSeeds; ++i) {
        const MetaSeed2D &s = seeds[i];
        const float sheet = sheetAt(s.sx, s.sy);
        sdf::Vec c;
        if (!maskPointOnPlane(xf, inv, n, sheet, s.sx, s.sy, c))
            continue; // grazing ray -> skip this seed
        c = c + n * s.along; // depth-layer offset (Spray); 0 for the classic path
        const sdf::Vec world = xformPoint(xf.model, c);
        const float depth = std::max(1e-4f, xf.camDist - world.z);
        const float worldPerPx = 2.0f * depth * xf.tanHalfFov * invFbH;
        float r = std::max(v, s.rPx * worldPerPx * radiusScale);
        c = c - n * std::min(bury, 0.5f * r); // half-bury -> guaranteed fusion
        const float R = std::max(2.0f * v, kScale * r);
        centers.push_back(c);
        support.push_back(R);
    }
    if (centers.empty())
        return;

    // Per-brick seed lists (CSR): only seeds whose support sphere overlaps the
    // brick are evaluated at its voxels, keeping the kernel sum local.
    SeedLists lists;
    buildSeedBrickLists(centers, support, lists);
    std::vector<int64_t> keys = lists.keys;

    // Phase A + B via forEachBrick.
    forEachBrick(this, keys,
        [&](const PendingBrick &pb) -> bool {
            // Cheap reject: if all 8 brick corners project outside the framebuffer (or
            // behind the camera) the brick cannot touch the drawn region.
            bool anyInside = false;
            for (int i = 0; i < 8 && !anyInside; ++i) {
                const sdf::Vec c = voxelCenter(pb.x0 + ((i & 1) ? kAxis : 0),
                                               pb.y0 + ((i & 2) ? kAxis : 0),
                                               pb.z0 + ((i & 4) ? kAxis : 0));
                const sdf::Vec w = xformPoint(xf.model, c);
                float sx, sy;
                if (projectToMask(xf, w, sx, sy) && sx >= 0.0f && sx < float(xf.fbW) && sy >= 0.0f &&
                    sy < float(xf.fbH))
                    anyInside = true;
            }
            return anyInside;
        },
        [&](PendingBrick &pb, int x, int y, int z, int li) {
            const int *sidx = lists.seedIdx.data() + lists.starts[pb.slot];
            const int nseed = lists.starts[pb.slot + 1] - lists.starts[pb.slot];

            const sdf::Vec p = voxelCenter(x, y, z);
            const sdf::Vec world = xformPoint(xf.model, p);
            const float depth = xf.camDist - world.z;
            if (depth <= 1e-4f)
                return; // behind / at the camera -> outside
            const float halfH = depth * xf.tanHalfFov;
            const float halfW = halfH * xf.aspect;
            if (halfW <= 1e-6f || halfH <= 1e-6f)
                return;
            const float sx = (world.x / halfW + 1.0f) * 0.5f * float(xf.fbW);
            const float sy = (1.0f - world.y / halfH) * 0.5f * float(xf.fbH);
            if (sx < 0.0f || sy < 0.0f || sx > float(mw - 1) || sy > float(mh - 1))
                return; // projects outside the mask -> outside the brush

            const float edtPx = edtBilinear(edt, mw, mh, sx, sy);
            const float worldPerPx = 2.0f * depth * xf.tanHalfFov * invFbH;
            const float lat = edtPx * worldPerPx; // lateral distance (neg inside)

            // Flexible sheet with the camera-plane prior. `along` is the
            // exact signed distance to it (0 on the sheet, + toward camera).
            const float sheet = sheetAt(sx, sy);
            const float along = sdf::dot(p, n) - sheet;

            float dBody;
            if (precise) {
                // Precise mode: the CONTINUOUS 1:1 region prism (lateral
                // EDT + base at/under the sheet + flat top). No discrete
                // metaball lobes -> no "scattered balls". The smooth union
                // with the piece (below) gives the metaball-style merge.
                dBody = std::max(std::max(lat, -along - bury), along - ht);
            } else {
                // Organic mode: metaball potential F(p) and gradient over
                // this brick's seed list only (compact support).
                float F = 0.0f, gx = 0.0f, gy = 0.0f, gz = 0.0f;
                for (int si = 0; si < nseed; ++si) {
                    const sdf::Vec d = p - centers[sidx[si]];
                    const float R = support[sidx[si]];
                    const float R2 = R * R;
                    const float r2 = sdf::dot(d, d);
                    if (r2 >= R2)
                        continue;
                    const float q = 1.0f - r2 / R2;
                    const float q2 = q * q;
                    F += q2 * q;
                    const float w = -6.0f * q2 / R2;
                    gx += d.x * w; gy += d.y * w; gz += d.z * w;
                }
                if (F <= 1e-6f)
                    return; // outside every seed support -> empty
                const float g = std::sqrt(gx * gx + gy * gy + gz * gz);
                dBody = (threshold - F) / std::max(g, 1e-6f);
                dBody = std::max(-sdfcfg::kEmpty, std::min(sdfcfg::kEmpty, dBody));
            }

            const float oldD = pb.local.dist[li];
            // no removal): existing material only gets more solid.
            const float dNew = clEmpty(smin(oldD, dBody, rFall));
            if (dNew == oldD)
                return;

            uint32_t outColor = pb.local.color[li];
            bool doColor = false;
            // Color only the NEW mass; the piece keeps its color.
            const bool newMass = dNew < oldD - 1e-6f;
            if (opaque) {
                if (newMass) {
                    outColor = (rgba & 0x00FFFFFFu) | 0xFF000000u;
                    doColor = true;
                }
            } else if (newMass) {
                // Edge fade over the last ~2 voxels of the footprint.
                const float t = std::max(0.0f, std::min(1.0f, -lat / (2.0f * sdfcfg::kSurfBand)));
                const float cov = 1.0f - smoothstep(hardness, 1.0f, 1.0f - t);
                const float a = sa * cov;
                if (a > 0.0f) {
                    outColor = blendSourceOver(outColor, sr, sg, sb, sa, cov);
                    doColor = true;
                }
            }

            pb.local.dist[li] = dNew;
            if (doColor)
                pb.local.color[li] = outColor;
            pb.changed = true;
        },
        [&](PendingBrick &pb) {
            ensureBrick(pb.x0, pb.y0, pb.z0) = std::move(pb.local);
            m_dirty.insert(pb.key);
        });

    // Instrumentation: count the 512-voxel brick visits and the largest seed list
    // (the metaball commit cost is local to each brick's seed list).
    for (size_t bi = 0; bi < keys.size(); ++bi) {
        const int nseed = lists.starts[bi + 1] - lists.starts[bi];
        ++m_visitedBricks;
        m_segEvals += uint64_t(kN) * uint64_t(std::max(1, nseed));
        if (uint32_t(nseed) > m_maxBrickSeg)
            m_maxBrickSeg = uint32_t(nseed);
    }
}

void SdfVolume::paintStroke(const sdf::Vec *pts, int n, const sdf::Vec &nrm, float planeD, float halfWidth,
                            float halfThick, uint32_t rgba, float hardness) {
    if (n < 2)
        return;

    const float sa = ((rgba >> 24) & 0xFFu) / 255.0f;
    if (sa <= 0.0f)
        return;
    hardness = std::max(0.0f, std::min(1.0f, hardness));

    // In-plane attribution radius from strokeAttribRadii (bounds the in-plane
    // footprint). The normal radius is enlarged to cover the model's extent along
    // `nrm` (derived from the volume AABB): paint is screen-space, so any surface
    // under the brush is reachable regardless of depth. buildBrickSegLists then
    // visits the full depth column under the stroke, not just the stroke plane.
    if (!m_boundsValid)
        return; // no surface exists yet
    float inR, nR;
    strokeAttribRadii(halfWidth, halfThick, inR, nR);
    {
        const sdf::Vec &lo = m_bmin;
        const sdf::Vec &hi = m_bmax;
        float minN = 1e30f, maxN = -1e30f;
        for (int i = 0; i < 8; ++i) {
            const sdf::Vec c{(i & 1) ? hi.x : lo.x, (i & 2) ? hi.y : lo.y, (i & 4) ? hi.z : lo.z};
            const float dn = sdf::dot(c, nrm);
            minN = std::min(minN, dn);
            maxN = std::max(maxN, dn);
        }
        const float m = 4.0f * sdfcfg::kVoxelSize;
        nR = std::max(std::fabs(maxN - planeD), std::fabs(minN - planeD)) + sdfcfg::kEmpty + m;
    }
    BrickSegLists lists;
    buildBrickSegLists(pts, n, nrm, inR, nR, lists);

    const float sr = ((rgba >>  0) & 0xFFu) / 255.0f;
    const float sg = ((rgba >>  8) & 0xFFu) / 255.0f;
    const float sb = ((rgba >> 16) & 0xFFu) / 255.0f;
    for (size_t bi = 0; bi < lists.keys.size(); ++bi) {
        ++m_visitedBricks;
        const int64_t key = lists.keys[bi];
        const int *seg = lists.segIdx.data() + lists.starts[bi];
        const int nseg = lists.starts[bi + 1] - lists.starts[bi];
        m_segEvals += uint64_t(kN) * uint64_t(nseg);
        if (uint32_t(nseg) > m_maxBrickSeg)
            m_maxBrickSeg = uint32_t(nseg);
        int bx, by, bz;
        unpackBrickKey(key, bx, by, bz);
        const int x0 = bx * kAxis, y0 = by * kAxis, z0 = bz * kAxis;

        // Work on a local copy so the 512-voxel loop does no hash lookups.
        auto it = m_bricks.find(key);
        const bool present = it != m_bricks.end();
        Brick local;
        if (present) {
            local = it->second;
        } else {
            std::fill(local.dist, local.dist + kN, sdfcfg::kEmpty);
            std::fill(local.color, local.color + kN, 0x00FFFFFFu);
        }
        bool changed = false;

        for (int z = z0; z < z0 + kAxis; ++z) {
            for (int y = y0; y < y0 + kAxis; ++y) {
                for (int x = x0; x < x0 + kAxis; ++x) {
                    const sdf::Vec p = voxelCenter(x, y, z);

                    const int li = localIndex(x - x0, y - y0, z - z0);
                    const float    oldD     = local.dist[li];
                    const uint32_t dstColor = local.color[li];

                    // Only paint voxels already on the surface (|dist| within band).
                    if (std::fabs(oldD) > sdfcfg::kSurfBand)
                        continue;

                    // Screen-space coverage: in-plane (2D) distance to the stroke,
                    // ignoring depth along the normal, so any surface under the
                    // brush is painted regardless of how far it sits from the plane.
                    const float d = sdf::sdStrokeInPlane(p, pts, seg, nseg, nrm, halfWidth);
                    const float t = std::max(0.0f, std::min(1.0f, -d / halfWidth));
                    const float q = 1.0f - t; // 0 center .. 1 rim
                    const float cov = 1.0f - smoothstep(hardness, 1.0f, q);
                    const float a = sa * cov;
                    if (a <= 0.0f)
                        continue;

                    // Front-face only: the SDF gradient (outward normal) must point
                    // toward the camera (along +nrm) so paint does not bleed through
                    // the model onto the back face. Paint never writes distance, so
                    // distAt is stable here. 6 taps, paid only by surface-shell
                    // voxels already inside the brush footprint.
                    const float gx = distAt(x + 1, y, z) - distAt(x - 1, y, z);
                    const float gy = distAt(x, y + 1, z) - distAt(x, y - 1, z);
                    const float gz = distAt(x, y, z + 1) - distAt(x, y, z - 1);
                    if (sdf::dot(sdf::Vec{gx, gy, gz}, nrm) <= 0.0f)
                        continue;

                    local.color[li] = blendSourceOver(dstColor, sr, sg, sb, sa, cov);
                    changed = true;
                }
            }
        }

        if (changed) {
            ensureBrick(x0, y0, z0) = std::move(local);
            m_dirty.insert(key);
        }
    }
}
