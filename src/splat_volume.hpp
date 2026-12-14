#pragma once

#include "splat.hpp"
#include "splat_config.hpp"

#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <vector>

// One world-space emission seed: center, per-axis world sigmas along the
// local axes defined by `quat` (scale[0] = tangent, scale[1] = transverse,
// scale[2] = normal for brush dabs — the executor's convention; scale still
// maps 1:1 onto Splat::scale, so any consistent (quat, scale) pair works),
// orientation quaternion, color, opacity, edge softness and surface normal.
// The commit (Qt side) unprojects the 2D spray seeds onto the cursor plane
// and fills these; SplatVolume stays Qt-free and only stores. Seeds are
// anisotropic by construction (the old radius+flat spherical forcing is gone;
// brush_executor.hpp derives scale[3] from the Depth budget).
struct SplatSeed {
    float pos[3] = { 0.0f, 0.0f, 0.0f };
    float scale[3] = { 1e-6f, 1e-6f, 1e-6f }; // world sigmas along local axes (floored at 1e-6 on emit)
    float quat[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
    float rgb[3] = { 1.0f, 1.0f, 1.0f };
    float opacity = 1.0f;
    float falloff = splatcfg::kEdgeSoftMin; // edge softness s in [0,1] (Dureza)
    float normal[3] = { 0.0f, 0.0f, 1.0f }; // model-space surface normal (unit)
    float ao = 1.0f;          // baked ambient occlusion in [0,1] (1 = open)
    float relief = splatcfg::kReliefDefault; // baked per-splat relief dome in [0,1]
};

// Sparse persistent-splat store: the single source of truth for the prototype.
// Splats are bucketed by a spatial cell (packing like src/brick_hash.hpp: 21
// signed bits per axis, two's complement) so a stroke touches a bounded set of
// cells and the GPU upload consumes only the dirty cells. The world domain is
// unbounded; a dynamic AABB grows as splats are emitted and bounds the draw.
//
// Qt-free and Vulkan-free so tests/splat_volume_gate.cpp can validate emission,
// bucketing, dirty tracking, bounds growth, the cap and determinism.
class SplatVolume {
public:
    SplatVolume();

    void clear();

    // Emit a batch of world-space seeds (each becomes one anisotropic splat).
    // Marks the touched cells dirty and grows the AABB. Enforces the hard cap
    // (splatcfg::kMaxSplats): seeds beyond the remaining capacity are dropped.
    // Returns the number of splats actually emitted.
    int emitSeeds(const SplatSeed *seeds, int n);

    // Convenience: emit a single seed.
    int emitOne(const SplatSeed &seed) { return emitSeeds(&seed, 1); }

    // Bulk restore from raw stored splats (project load): replaces the whole
    // store, bucketing each splat by the cell of its CURRENT position (not its
    // emission cell) and recomputing the AABB exactly as removeCulled() does
    // (position +/- maximum scale axis). Dirty state is cleared. Unlike
    // emitSeeds this preserves arbitrary anisotropic scales verbatim.
    void restoreFromSplats(const Splat *splats, size_t n);
    void restoreFromSplats(const std::vector<Splat> &splats) {
        restoreFromSplats(splats.data(), splats.size());
    }
    // Alias matching the plan wording ("restore from a raw Splat array").
    void restore(const Splat *splats, size_t n) { restoreFromSplats(splats, n); }
    void restore(const std::vector<Splat> &splats) { restoreFromSplats(splats); }

    // Total resident splat count.
    size_t totalSplats() const { return m_count; }

    // Buckets modified since the last clearDirty() (cell keys). The GPU upload
    // consumes only these, so a stroke never triggers a full re-upload.
    const std::unordered_set<int64_t> &dirtyCells() const { return m_dirty; }
    void clearDirty() { m_dirty.clear(); }

    // Read-only access to the spatial buckets (cell key -> splats in that cell).
    const std::unordered_map<int64_t, std::vector<Splat>> &buckets() const { return m_buckets; }

    // Collect the splats whose center is within world radius `R` of `p` (spatial
    // bucket query over the cells the ball overlaps). Qt-free; used by the splat
    // "cola" (add-mass) brush to find the existing cloud under the brush.
    std::vector<Splat> gatherInRadius(const float p[3], float R) const;

    // Per-bucket resident counts at a point in time (cell key -> bucket size).
    // The splat "cola" brush captures this at stroke start and passes it to the
    // filtered gatherInRadius below, so only PRE-STROKE splats act as contacts
    // (the mass created during the stroke never feeds back into the snap plane).
    std::unordered_map<int64_t, size_t> captureBaseSizes() const;

    // Like gatherInRadius, but only the first `base[key]` splats of each bucket are
    // considered (buckets absent from `base` are skipped entirely). `base` is a map
    // from captureBaseSizes(): splats appended after the capture are ignored.
    std::vector<Splat> gatherInRadius(const float p[3], float R,
                                      const std::unordered_map<int64_t, size_t> &base) const;

    // Mutate, in place, the `pos` of every stored splat whose center is within
    // world radius `R` of `p`. `mutate` receives each matching splat by mutable
    // reference and must return true when it actually changed the splat (so only
    // buckets with real changes are flagged dirty). Touched/dirty cells are recorded
    // in m_dirty for the GPU upload path. Qt-free; no re-bucketing is performed, so
    // a splat stays in the cell it was emitted into even after its position moves.
    template <typename Fn>
    void modifyInRadius(const float p[3], float R, Fn &&mutate) {
        const float R2 = R * R;
        const float inv = 1.0f / splatcfg::kCellSize;
        const int cx0 = int(std::floor((p[0] - R) * inv)), cx1 = int(std::floor((p[0] + R) * inv));
        const int cy0 = int(std::floor((p[1] - R) * inv)), cy1 = int(std::floor((p[1] + R) * inv));
        const int cz0 = int(std::floor((p[2] - R) * inv)), cz1 = int(std::floor((p[2] + R) * inv));
        for (int cz = cz0; cz <= cz1; ++cz) {
            for (int cy = cy0; cy <= cy1; ++cy) {
                for (int cx = cx0; cx <= cx1; ++cx) {
                    const int64_t key = packCellKey(cx, cy, cz);
                    auto it = m_buckets.find(key);
                    if (it == m_buckets.end())
                        continue;
                    bool cellDirty = false;
                    for (Splat &sp : it->second) {
                        const float dx = sp.pos[0] - p[0];
                        const float dy = sp.pos[1] - p[1];
                        const float dz = sp.pos[2] - p[2];
                        if (dx * dx + dy * dy + dz * dz <= R2 && mutate(sp))
                            cellDirty = true;
                    }
                    if (cellDirty)
                        m_dirty.insert(key);
                }
            }
        }
    }

    // Iterate EVERY stored splat (all buckets) and mutate in place the ones
    // `mutate` selects. `mutate` is called as mutate(key, index, sp) with the
    // splat's EMISSION bucket key and its index inside that bucket, and must
    // return true when it actually changed the splat. Only buckets containing
    // a real change are flagged dirty — always under the ORIGINAL emission
    // key, never a key recomputed from the (possibly moved) position, so the
    // bucket[i] <-> localIndex[emissionKey][i] composite pairing is preserved
    // even when a mutation moves a splat into a neighbouring cell. Returns
    // the number of splats changed. `mutate` must not emit or remove splats
    // (that would invalidate the iteration); no re-bucketing is performed.
    // This is the region-selection counterpart of modifyInRadius (ball-only):
    // the two-phase modifier commit (src/splat_modifier.hpp) selects by
    // screen projection + front-relative depth, which a ball cannot express.
    template <typename Fn>
    int modifyAll(Fn &&mutate) {
        int changed = 0;
        for (auto &kv : m_buckets) {
            bool cellDirty = false;
            std::vector<Splat> &bucket = kv.second;
            for (size_t i = 0; i < bucket.size(); ++i) {
                if (mutate(kv.first, i, bucket[i])) {
                    cellDirty = true;
                    ++changed;
                }
            }
            if (cellDirty)
                m_dirty.insert(kv.first);
        }
        return changed;
    }

    // Physically remove every stored splat whose opacity is <= `opacityEps`
    // (used by the Eraser compaction on mouse-up). Empty buckets are dropped,
    // touched cells are marked dirty, m_count is updated and the AABB is
    // RECOMPUTED from the survivors (m_boundsValid = false when nothing is left,
    // so sceneRadius() returns 0 like the empty-scene path). Returns the number
    // of splats removed. Qt-free.
    int removeCulled(float opacityEps);

    // Dynamic world-space AABB (grows as splats are emitted).
    bool boundsValid() const { return m_boundsValid; }
    const float *boundsMin() const { return m_bmin; }
    const float *boundsMax() const { return m_bmax; }

    // Cell key packing (21 signed bits per axis, two's complement) used by both
    // the sparse map and the GPU side so addressing matches the CPU.
    static int64_t packCellKey(int cx, int cy, int cz);
    static void    unpackCellKey(int64_t key, int &cx, int &cy, int &cz);

private:
    std::unordered_map<int64_t, std::vector<Splat>> m_buckets;
    std::unordered_set<int64_t> m_dirty;
    size_t m_count = 0;
    float m_bmin[3] = { 0.0f, 0.0f, 0.0f };
    float m_bmax[3] = { 0.0f, 0.0f, 0.0f };
    bool m_boundsValid = false;
};