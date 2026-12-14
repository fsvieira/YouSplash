#pragma once

#include "sdf_volume.hpp"
#include "splat_volume.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

// SplatLayers: independent, ordered layers of persistent splats (drawing-program
// style), plus the single COMPOSITE mirror the GPU uploads. Qt-free and
// Vulkan-free so tests/splat_layers_gate.cpp can validate layer add/remove/
// visibility/active/relayout, dirty mapping, the global cap and determinism.
//
// Each layer owns its own SplatVolume (the source of truth for that layer's
// splats), so brushes that operate on the active layer stay isolated from the
// others. Each layer also carries a persisted SdfVolume oracle field, retained
// solely for project-format compatibility (see the member below).
//
// COMPOSITE MIRROR
// ----------------
// `composite()` is the concatenation of the splats of the VISIBLE layers, in
// storage order, with the ACTIVE layer forced to the END. The order is irrelevant
// to rendering (the GPU re-sorts every frame back-to-front by view depth); the
// active-at-the-end invariant exists only so that emissions (which always happen
// on the active layer) are a `push_back` tail of the composite, reusing the
// existing "tail append" upload path without ever inserting in the middle.
struct SplatLayer {
    std::string name;
    bool visible = true;
    // Glue hit surface (placement only): when effective (hit && visible) this
    // layer's splats decide where glue strokes land, never where they are
    // emitted/normalled (those stay active-only). Default ON.
    bool hit = true;
    SplatVolume volume;
    // Persisted oracle field, retained ONLY for project-format compatibility:
    // it is serialized per layer, so removing it would be a format bump.
    // Emission no longer stamps or samples it (normals come from neighbor PCA,
    // AO from density); new drawings serialize an empty oracle. Removal is a
    // deferred follow-up.
    SdfVolume oracle;
    // Cell key (emission cell) -> absolute indices into the composite where this
    // layer's splats live. Rebuilt by relayout(); appended to by emission.
    std::unordered_map<int64_t, std::vector<size_t>> localIndex;
    // First composite index of this layer's segment (0 when hidden / not visible).
    size_t base = 0;
};

class SplatLayers {
public:
    SplatLayers();

    // --- Layer management (return true when something actually changed) --------
    // Append a new visible layer, make it active and relayout. An empty `name`
    // gets an auto-generated "Camada N".
    size_t addLayer(const std::string &name = std::string());
    // Remove layer `index`; refuses to drop the last layer (always keeps >= 1).
    bool removeLayer(size_t index);
    // Move layer `from` to position `to` (both are list positions); keeps the
    // active layer pointing at the same layer.
    bool moveLayer(size_t from, size_t to);
    bool renameLayer(size_t index, const std::string &name);
    // Show/hide a layer; relayouts the composite (its splats appear/disappear).
    bool setVisible(size_t index, bool visible);
    // Set the glue-hit-surface flag; returns true only on change and
    // deliberately does NOT relayout() (hit does not affect compositing or
    // rendering, so no dirty set is cleared and no full re-upload forced).
    bool setHit(size_t index, bool hit);
    // Effective hit: flag on AND visible. Out-of-range indices are false.
    bool hitEffective(size_t index) const;
    // Indices of the effective-hit layers, in list order.
    std::vector<size_t> hitLayerIndices() const;
    // Union gather over the effective-hit layers: per layer, filtered by that
    // layer's base map when one is present in `bases` (layer index -> per-bucket
    // sizes from SplatVolume::captureBaseSizes()), unfiltered otherwise.
    std::vector<Splat> gatherHitInRadius(
        const float p[3], float R,
        const std::unordered_map<size_t, std::unordered_map<int64_t, size_t>> &bases) const;
    // Change the active layer; relayouts so the active is forced to the end.
    bool setActive(size_t index);
    // Auto-show policy: if the active layer is hidden, make it visible and
    // relayout. Returns true when it changed. Called before a splat stroke so a
    // hidden layer becomes visible as it is painted.
    bool ensureActiveVisible();

    size_t count() const { return m_layers.size(); }
    const SplatLayer &layer(size_t index) const { return m_layers[index]; }
    size_t activeIndex() const { return m_active; }

    SplatLayer &activeLayer() { return m_layers[m_active]; }
    const SplatLayer &activeLayer() const { return m_layers[m_active]; }
    SplatVolume &activeVolume() { return m_layers[m_active].volume; }
    const SplatVolume &activeVolume() const { return m_layers[m_active].volume; }
    SdfVolume &activeOracle() { return m_layers[m_active].oracle; }
    const SdfVolume &activeOracle() const { return m_layers[m_active].oracle; }

    // --- Capacity / counts (the device buffer is a single global budget) -------
    size_t residentSplats() const;   // sum over ALL layers (visible or not)
    size_t visibleSplats() const;    // sum over VISIBLE layers (== composite size)
    size_t remainingCapacity() const; // splatcfg::kMaxSplats - residentSplats()

    // --- Emission / mutation on the active layer ------------------------------
    // Emit into the active volume, clamped to the GLOBAL remaining capacity. When
    // the active layer is visible the emitted splats are appended to the composite
    // tail. Returns the number emitted. (Seeds are emitted in order, matching
    // SplatVolume::emitSeeds.)
    int emitSeedsActive(const SplatSeed *seeds, int n);
    // Delegate a radius mutation to the active volume (Flatten/Smooth/Erase).
    template <typename Fn>
    void modifyActiveInRadius(const float p[3], float R, Fn &&mutate) {
        activeVolume().modifyInRadius(p, R, static_cast<Fn &&>(mutate));
    }
    // Delegate an iterate-and-mutate-all pass to the active volume (the
    // two-phase modifier commit). Same (key, index, splat) -> changed contract
    // as SplatVolume::modifyAll; returns the number of splats changed.
    template <typename Fn>
    int modifyActiveAll(Fn &&mutate) {
        return activeVolume().modifyAll(static_cast<Fn &&>(mutate));
    }
    // Compact the active volume (drop splats <= opacityEps) and relayout the
    // composite (forces a full re-upload). Returns the number removed.
    int removeCulledActive(float opacityEps);
    // Copy pos/opacity of the active volume's dirty cells into the composite and
    // flag those composite indices dirty; clears the active volume's dirty set.
    void syncActiveDirtyToComposite();
    void clearActiveDirty() { activeVolume().clearDirty(); }

    // --- Composite (GPU upload source) ----------------------------------------
    const std::vector<Splat> &composite() const { return m_composite; }
    const std::unordered_set<size_t> &compositeDirty() const { return m_compositeDirty; }
    size_t compositeUploaded() const { return m_compositeUploaded; }
    // After a successful upload: mark the whole composite uploaded, drop the
    // dirty set and clear the active volume's dirty cells.
    void markCompositeUploaded();

    // --- Layout ----------------------------------------------------------------
    // Rebuild composite + per-layer base/localIndex from the visible layers
    // (active forced last) and force a full re-upload (compositeUploaded = 0).
    // Clears every layer's dirty set (the full re-upload supersedes it).
    void relayout();

    // Rotation-invariant radius of the union AABB of the VISIBLE layers, or 0 when
    // none is visible/has bounds. Mirrors the old PlaneRenderer::sceneRadius().
    float sceneRadiusVisible() const;

    // Reset to a single empty visible layer named "Camada 1" (clearAll).
    void resetToSingleLayer();

    // --- Bulk restore (project load) ------------------------------------------
    // Next auto-generated "Camada N" id (preserved across save/load so new
    // layer names never collide with restored ones).
    int nextLayerId() const { return m_nextLayerId; }
    // Replace the whole layer set (already-restored volumes/oracles), set the
    // active index and nextLayerId, then relayout() (rebuilds the composite
    // and forces a full GPU re-upload). No-op on an empty layer list.
    void replaceAll(std::vector<SplatLayer> layers, size_t active, int nextLayerId);

    // Spatial cell key of a world-space position (same packing as SplatVolume).
    static int64_t cellKeyOf(const float pos[3]);

private:
    // Build the Splat as SplatVolume::emitSeeds would store it (radius/opacity
    // clamped), so the composite matches the source-of-truth volume exactly.
    static Splat splatFromSeed(const SplatSeed &sd);
    void appendActiveSplat(const Splat &sp, int64_t key);

    std::vector<SplatLayer> m_layers;
    std::vector<Splat> m_composite;
    std::unordered_set<size_t> m_compositeDirty;
    size_t m_compositeUploaded = 0;
    size_t m_active = 0;
    int m_nextLayerId = 1; // for default "Camada N" names
};
