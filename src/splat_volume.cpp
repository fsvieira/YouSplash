#include "splat_volume.hpp"

#include <algorithm>
#include <cmath>

SplatVolume::SplatVolume() = default;

void SplatVolume::clear() {
    m_buckets.clear();
    m_dirty.clear();
    m_count = 0;
    m_bmin[0] = m_bmin[1] = m_bmin[2] = 0.0f;
    m_bmax[0] = m_bmax[1] = m_bmax[2] = 0.0f;
    m_boundsValid = false;
}

int SplatVolume::emitSeeds(const SplatSeed *seeds, int n) {
    if (!seeds || n <= 0)
        return 0;
    const float cell = splatcfg::kCellSize;
    const float inv = 1.0f / cell;
    int emitted = 0;
    for (int i = 0; i < n; ++i) {
        if (m_count >= size_t(splatcfg::kMaxSplats))
            break; // hard cap: drop the rest (prototype limitation)
        const SplatSeed &sd = seeds[i];
        Splat sp{};
        sp.pos[0] = sd.pos[0];
        sp.pos[1] = sd.pos[1];
        sp.pos[2] = sd.pos[2];
        sp.scale[0] = std::max(1e-6f, sd.scale[0]);
        sp.scale[1] = std::max(1e-6f, sd.scale[1]);
        sp.scale[2] = std::max(1e-6f, sd.scale[2]);
        sp.quat[0] = sd.quat[0];
        sp.quat[1] = sd.quat[1];
        sp.quat[2] = sd.quat[2];
        sp.quat[3] = sd.quat[3];
        sp.rgb[0] = sd.rgb[0];
        sp.rgb[1] = sd.rgb[1];
        sp.rgb[2] = sd.rgb[2];
        sp.opacity = std::max(0.0f, std::min(1.0f, sd.opacity));
        sp.falloff = sd.falloff;
        sp.normal[0] = sd.normal[0];
        sp.normal[1] = sd.normal[1];
        sp.normal[2] = sd.normal[2];
        sp.ao = sd.ao;
        sp.relief = sd.relief;

        const int cx = int(std::floor(sd.pos[0] * inv));
        const int cy = int(std::floor(sd.pos[1] * inv));
        const int cz = int(std::floor(sd.pos[2] * inv));
        const int64_t key = packCellKey(cx, cy, cz);
        m_buckets[key].push_back(sp);
        m_dirty.insert(key);
        ++m_count;
        ++emitted;

        // Grow the AABB by the splat center +- its max world extent (a rotation-
        // invariant bound: the largest scale axis).
        const float ext = std::max(sp.scale[0], std::max(sp.scale[1], sp.scale[2]));
        for (int k = 0; k < 3; ++k) {
            const float lo = sd.pos[k] - ext;
            const float hi = sd.pos[k] + ext;
            if (!m_boundsValid) {
                m_bmin[k] = lo;
                m_bmax[k] = hi;
            } else {
                m_bmin[k] = std::min(m_bmin[k], lo);
                m_bmax[k] = std::max(m_bmax[k], hi);
            }
        }
        m_boundsValid = true;
    }
    return emitted;
}

void SplatVolume::restoreFromSplats(const Splat *splats, size_t n) {
    clear();
    if (!splats || n == 0)
        return;
    const float inv = 1.0f / splatcfg::kCellSize;
    m_buckets.reserve(n / 4 + 16);
    for (size_t i = 0; i < n; ++i) {
        const Splat &sp = splats[i];
        const int cx = int(std::floor(sp.pos[0] * inv));
        const int cy = int(std::floor(sp.pos[1] * inv));
        const int cz = int(std::floor(sp.pos[2] * inv));
        m_buckets[packCellKey(cx, cy, cz)].push_back(sp);
        ++m_count;
        // AABB recomputation identical to removeCulled(): center +/- the
        // largest scale axis (rotation-invariant bound).
        const float ext = std::max(sp.scale[0], std::max(sp.scale[1], sp.scale[2]));
        for (int k = 0; k < 3; ++k) {
            const float lo = sp.pos[k] - ext;
            const float hi = sp.pos[k] + ext;
            if (!m_boundsValid) {
                m_bmin[k] = lo;
                m_bmax[k] = hi;
            } else {
                m_bmin[k] = std::min(m_bmin[k], lo);
                m_bmax[k] = std::max(m_bmax[k], hi);
            }
        }
        m_boundsValid = true;
    }
    m_dirty.clear();
}

std::vector<Splat> SplatVolume::gatherInRadius(const float p[3], float R) const {
    return gatherInRadius(p, R, std::unordered_map<int64_t, size_t>{});
}

std::unordered_map<int64_t, size_t> SplatVolume::captureBaseSizes() const {
    std::unordered_map<int64_t, size_t> base;
    base.reserve(m_buckets.size());
    for (const auto &kv : m_buckets)
        base.emplace(kv.first, kv.second.size());
    return base;
}

std::vector<Splat> SplatVolume::gatherInRadius(const float p[3], float R,
                                               const std::unordered_map<int64_t, size_t> &base) const {
    std::vector<Splat> out;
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
                size_t limit = it->second.size();
                if (!base.empty()) {
                    auto bit = base.find(key);
                    if (bit == base.end())
                        continue; // bucket created after the capture -> all new
                    limit = std::min(limit, bit->second);
                }
                for (size_t i = 0; i < limit; ++i) {
                    const Splat &sp = it->second[i];
                    const float dx = sp.pos[0] - p[0];
                    const float dy = sp.pos[1] - p[1];
                    const float dz = sp.pos[2] - p[2];
                    if (dx * dx + dy * dy + dz * dz <= R2)
                        out.push_back(sp);
                }
            }
        }
    }
    return out;
}

int SplatVolume::removeCulled(float opacityEps) {
    // Eraser compaction: drop the splats at/below the opacity threshold in place
    // (bucket order is preserved, so the survivors keep their relative order).
    int removed = 0;
    for (auto it = m_buckets.begin(); it != m_buckets.end();) {
        std::vector<Splat> &vec = it->second;
        const size_t before = vec.size();
        vec.erase(std::remove_if(vec.begin(), vec.end(),
                                 [opacityEps](const Splat &sp) { return sp.opacity <= opacityEps; }),
                  vec.end());
        const size_t removedHere = before - vec.size();
        if (removedHere > 0) {
            removed += int(removedHere);
            m_dirty.insert(it->first);
        }
        if (vec.empty())
            it = m_buckets.erase(it);
        else
            ++it;
    }
    m_count -= size_t(removed);

    // Recompute the AABB from the survivors so the projection/zoom clamps shrink
    // with the scene. Empty store => invalid bounds (sceneRadius() == 0), the
    // same state as clearAll().
    m_boundsValid = false;
    for (const auto &kv : m_buckets) {
        for (const Splat &sp : kv.second) {
            const float ext = std::max(sp.scale[0], std::max(sp.scale[1], sp.scale[2]));
            for (int k = 0; k < 3; ++k) {
                const float lo = sp.pos[k] - ext;
                const float hi = sp.pos[k] + ext;
                if (!m_boundsValid) {
                    m_bmin[k] = lo;
                    m_bmax[k] = hi;
                } else {
                    m_bmin[k] = std::min(m_bmin[k], lo);
                    m_bmax[k] = std::max(m_bmax[k], hi);
                }
            }
            m_boundsValid = true;
        }
    }
    if (!m_boundsValid) {
        m_bmin[0] = m_bmin[1] = m_bmin[2] = 0.0f;
        m_bmax[0] = m_bmax[1] = m_bmax[2] = 0.0f;
    }
    return removed;
}

int64_t SplatVolume::packCellKey(int cx, int cy, int cz) {
    // 21 signed bits per axis (two's complement), mirroring SdfVolume::packBrickKey
    // / brick_hash so the CPU and GPU addressing agree.
    const int64_t mask = (int64_t(1) << 21) - 1;
    const int64_t ux = int64_t(cx) & mask;
    const int64_t uy = int64_t(cy) & mask;
    const int64_t uz = int64_t(cz) & mask;
    return (ux << 42) | (uy << 21) | uz;
}

void SplatVolume::unpackCellKey(int64_t key, int &cx, int &cy, int &cz) {
    const int64_t mask = (int64_t(1) << 21) - 1;
    const int64_t ux = (key >> 42) & mask;
    const int64_t uy = (key >> 21) & mask;
    const int64_t uz = key & mask;
    // Sign-extend the 21-bit two's-complement values.
    auto sext = [](int64_t v) -> int {
        if (v & (int64_t(1) << 20))
            v -= (int64_t(1) << 21);
        return int(v);
    };
    cx = sext(ux);
    cy = sext(uy);
    cz = sext(uz);
}