#include "splat_layers.hpp"

#include <algorithm>
#include <cmath>

SplatLayers::SplatLayers() {
    resetToSingleLayer();
}

size_t SplatLayers::addLayer(const std::string &name) {
    SplatLayer L;
    L.name = name.empty() ? ("Camada " + std::to_string(m_nextLayerId++)) : name;
    L.visible = true;
    m_layers.push_back(std::move(L));
    m_active = m_layers.size() - 1;
    relayout();
    return m_active;
}

bool SplatLayers::removeLayer(size_t index) {
    if (m_layers.size() <= 1 || index >= m_layers.size())
        return false;
    m_layers.erase(m_layers.begin() + static_cast<std::ptrdiff_t>(index));
    if (m_active == index) {
        // Pick the nearest neighbour (the next one, or the last if we removed the
        // last): never leave zero layers.
        m_active = (index < m_layers.size()) ? index : m_layers.size() - 1;
    } else if (m_active > index) {
        --m_active;
    }
    relayout();
    return true;
}

bool SplatLayers::moveLayer(size_t from, size_t to) {
    if (from >= m_layers.size() || to >= m_layers.size() || from == to)
        return false;
    SplatLayer tmp = std::move(m_layers[from]);
    m_layers.erase(m_layers.begin() + static_cast<std::ptrdiff_t>(from));
    m_layers.insert(m_layers.begin() + static_cast<std::ptrdiff_t>(to), std::move(tmp));
    // Keep the active layer pointing at the SAME layer after the reorder.
    if (m_active == from)
        m_active = to;
    else if (from < m_active && to >= m_active)
        --m_active;
    else if (from > m_active && to <= m_active)
        ++m_active;
    relayout();
    return true;
}

bool SplatLayers::renameLayer(size_t index, const std::string &name) {
    if (index >= m_layers.size() || m_layers[index].name == name)
        return false;
    m_layers[index].name = name;
    return true;
}

bool SplatLayers::setVisible(size_t index, bool visible) {
    if (index >= m_layers.size() || m_layers[index].visible == visible)
        return false;
    m_layers[index].visible = visible;
    relayout();
    return true;
}

bool SplatLayers::setHit(size_t index, bool hit) {
    if (index >= m_layers.size() || m_layers[index].hit == hit)
        return false;
    m_layers[index].hit = hit;
    // Deliberately no relayout(): hit does not affect the composite.
    return true;
}

bool SplatLayers::hitEffective(size_t index) const {
    return index < m_layers.size() && m_layers[index].hit && m_layers[index].visible;
}

std::vector<size_t> SplatLayers::hitLayerIndices() const {
    std::vector<size_t> out;
    for (size_t i = 0; i < m_layers.size(); ++i)
        if (m_layers[i].hit && m_layers[i].visible)
            out.push_back(i);
    return out;
}

std::vector<Splat> SplatLayers::gatherHitInRadius(
    const float p[3], float R,
    const std::unordered_map<size_t, std::unordered_map<int64_t, size_t>> &bases) const {
    std::vector<Splat> out;
    for (size_t idx : hitLayerIndices()) {
        const SplatVolume &vol = m_layers[idx].volume;
        auto bit = bases.find(idx);
        std::vector<Splat> part = (bit != bases.end()) ? vol.gatherInRadius(p, R, bit->second)
                                                       : vol.gatherInRadius(p, R);
        out.insert(out.end(), part.begin(), part.end());
    }
    return out;
}

bool SplatLayers::setActive(size_t index) {
    if (index >= m_layers.size() || index == m_active)
        return false;
    m_active = index;
    relayout();
    return true;
}

bool SplatLayers::ensureActiveVisible() {
    if (m_layers.empty() || m_layers[m_active].visible)
        return false;
    m_layers[m_active].visible = true;
    relayout();
    return true;
}

size_t SplatLayers::residentSplats() const {
    size_t n = 0;
    for (const SplatLayer &L : m_layers)
        n += L.volume.totalSplats();
    return n;
}

size_t SplatLayers::visibleSplats() const {
    return m_composite.size();
}

size_t SplatLayers::remainingCapacity() const {
    const size_t resident = residentSplats();
    const size_t cap = size_t(splatcfg::kMaxSplats);
    return resident < cap ? cap - resident : 0;
}

Splat SplatLayers::splatFromSeed(const SplatSeed &sd) {
    Splat sp{};
    sp.pos[0] = sd.pos[0];
    sp.pos[1] = sd.pos[1];
    sp.pos[2] = sd.pos[2];
    sp.scale[0] = std::max(1e-6f, sd.scale[0]);
    sp.scale[1] = std::max(1e-6f, sd.scale[1]);
    sp.scale[2] = std::max(1e-6f, sd.scale[2]);
    for (int k = 0; k < 4; ++k)
        sp.quat[k] = sd.quat[k];
    for (int k = 0; k < 3; ++k)
        sp.rgb[k] = sd.rgb[k];
    sp.opacity = std::max(0.0f, std::min(1.0f, sd.opacity));
    sp.falloff = sd.falloff;
    for (int k = 0; k < 3; ++k)
        sp.normal[k] = sd.normal[k];
    sp.ao = sd.ao;
    sp.relief = sd.relief;
    return sp;
}

int64_t SplatLayers::cellKeyOf(const float pos[3]) {
    const float inv = 1.0f / splatcfg::kCellSize;
    return SplatVolume::packCellKey(int(std::floor(pos[0] * inv)), int(std::floor(pos[1] * inv)),
                                    int(std::floor(pos[2] * inv)));
}

void SplatLayers::appendActiveSplat(const Splat &sp, int64_t key) {
    m_composite.push_back(sp);
    activeLayer().localIndex[key].push_back(m_composite.size() - 1);
}

int SplatLayers::emitSeedsActive(const SplatSeed *seeds, int n) {
    if (!seeds || n <= 0)
        return 0;
    const size_t room = remainingCapacity();
    const int cap = int(std::min<size_t>(size_t(n), room));
    if (cap <= 0)
        return 0;
    SplatLayer &A = activeLayer();
    const int emitted = A.volume.emitSeeds(seeds, cap);
    if (A.visible) {
        for (int i = 0; i < emitted; ++i) {
            const Splat sp = splatFromSeed(seeds[i]);
            appendActiveSplat(sp, cellKeyOf(sp.pos));
        }
    }
    return emitted;
}

int SplatLayers::removeCulledActive(float opacityEps) {
    const int removed = activeLayer().volume.removeCulled(opacityEps);
    if (removed <= 0) {
        activeLayer().volume.clearDirty();
        return 0;
    }
    relayout();
    return removed;
}

void SplatLayers::syncActiveDirtyToComposite() {
    SplatLayer &A = activeLayer();
    const auto &dirty = A.volume.dirtyCells();
    for (int64_t key : dirty) {
        auto mit = A.localIndex.find(key);
        if (mit == A.localIndex.end())
            continue;
        auto bit = A.volume.buckets().find(key);
        if (bit == A.volume.buckets().end())
            continue;
        const auto &bucket = bit->second;
        const auto &idxs = mit->second;
        for (size_t i = 0; i < idxs.size() && i < bucket.size(); ++i) {
            Splat &mir = m_composite[idxs[i]];
            const Splat &src = bucket[i];
            if (mir.pos[0] != src.pos[0] || mir.pos[1] != src.pos[1] ||
                mir.pos[2] != src.pos[2] || mir.opacity != src.opacity) {
                mir.pos[0] = src.pos[0];
                mir.pos[1] = src.pos[1];
                mir.pos[2] = src.pos[2];
                mir.opacity = src.opacity;
                m_compositeDirty.insert(idxs[i]);
            }
        }
    }
    A.volume.clearDirty();
}

void SplatLayers::markCompositeUploaded() {
    m_compositeUploaded = m_composite.size();
    m_compositeDirty.clear();
    clearActiveDirty();
}

void SplatLayers::relayout() {
    m_composite.clear();
    m_compositeDirty.clear();
    for (SplatLayer &L : m_layers) {
        L.localIndex.clear();
        L.base = 0;
        L.volume.clearDirty();
    }

    auto appendLayer = [&](SplatLayer &L) {
        L.base = m_composite.size();
        for (const auto &kv : L.volume.buckets()) {
            const int64_t key = kv.first;
            for (const Splat &sp : kv.second) {
                m_composite.push_back(sp);
                L.localIndex[key].push_back(m_composite.size() - 1);
            }
        }
    };

    // All visible layers except the active, in storage order.
    for (size_t i = 0; i < m_layers.size(); ++i) {
        if (i == m_active || !m_layers[i].visible)
            continue;
        appendLayer(m_layers[i]);
    }
    // The active layer last (so its emissions are always a tail append).
    if (!m_layers.empty() && m_layers[m_active].visible)
        appendLayer(m_layers[m_active]);

    m_compositeUploaded = 0;
}

float SplatLayers::sceneRadiusVisible() const {
    bool any = false;
    float mn[3] = {0.0f, 0.0f, 0.0f};
    float mx[3] = {0.0f, 0.0f, 0.0f};
    for (const SplatLayer &L : m_layers) {
        if (!L.visible || !L.volume.boundsValid())
            continue;
        const float *bmin = L.volume.boundsMin();
        const float *bmax = L.volume.boundsMax();
        if (!any) {
            for (int k = 0; k < 3; ++k) {
                mn[k] = bmin[k];
                mx[k] = bmax[k];
            }
            any = true;
        } else {
            for (int k = 0; k < 3; ++k) {
                mn[k] = std::min(mn[k], bmin[k]);
                mx[k] = std::max(mx[k], bmax[k]);
            }
        }
    }
    if (!any)
        return 0.0f;
    // The old sceneRadius() was the farthest box corner from the bbox center, which
    // equals half the AABB diagonal (the corner with all-same-sign offsets maximizes
    // the distance). Computed with plain floats to stay Qt-free.
    const float dx = 0.5f * (mx[0] - mn[0]);
    const float dy = 0.5f * (mx[1] - mn[1]);
    const float dz = 0.5f * (mx[2] - mn[2]);
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

void SplatLayers::replaceAll(std::vector<SplatLayer> layers, size_t active, int nextLayerId) {
    if (layers.empty())
        return;
    m_layers = std::move(layers);
    m_active = std::min(active, m_layers.size() - 1);
    m_nextLayerId = nextLayerId > 0 ? nextLayerId : 2;
    relayout();
}

void SplatLayers::resetToSingleLayer() {
    m_layers.clear();
    m_layers.emplace_back();
    m_layers[0].name = "Camada 1";
    m_layers[0].visible = true;
    m_active = 0;
    m_nextLayerId = 2;
    relayout();
}
