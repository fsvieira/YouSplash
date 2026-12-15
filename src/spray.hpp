#pragma once

// Spray brush ("cloud of additive metaballs"): a Qt-free seed generator shared by
// the Draw commit (src/main_window.cpp) and tests/sdf_spray_gate.cpp. Instead of a
// smooth surface it distributes several SPACED metaballs across the drawn footprint
// AND through the thickness (3D jitter). The balls act as "surface not yet defined";
// repeated passes sum the field (additive build-up) and solidify into a smooth
// surface via `smin`. Gluing reuses the Metaball contact-set + Shepard sheet (the
// camera plane is the prior), so it always sticks to the relief.
//
// Anti-"giant blob" guarantees (the core of the reliability):
//   1. rMin = 2*voxel, rMax = min(0.5*refHalfWidth, kRadiusCap) -> bounded radius.
//   2. spacing s = r * spacingFactor, spacingFactor in [kSpacingMin, kSpacingMax]
//      (low density = distinct balls; high = fuse/solidify).
//   3. kernel support R = kKernelScale * r (small) -> bounded effective iso-radius.
//   4. seed cap kMaxSeeds; on overflow the SPACING grows (fewer seeds), never r.
//   5. union is additive-only (smin, never removes) + Merge fillet (m_mergeRadius).

#include "mask.hpp"
#include "splat_config.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

struct MetaSeed2D { float sx = 0.0f, sy = 0.0f, rPx = 0.0f, along = 0.0f; };

namespace spraycfg {
inline constexpr float  kKernelScale = 2.0f;  // kernel support R = kKernelScale * r
inline constexpr float  kSpacingMin  = 1.6f;  // spacing factor at max density
inline constexpr float  kSpacingMax  = 3.5f;  // spacing factor at min density
inline constexpr float  kRadiusCap   = 0.02f; // hard cap on the world radius
inline constexpr size_t kMaxSeeds    = 1024;  // per-commit seed budget
inline constexpr int    kMaxLayers   = 6;     // depth layers per footprint cell
inline constexpr float  kJitterFrac  = 0.35f; // jitter as a fraction of spacing (min)
inline constexpr float  kJitterMax   = 0.9f;  // jitter fraction at max Randomizacao
} // namespace spraycfg

// Deterministic integer hash -> [0,1). Same input always yields the same value, so
// re-tracing the same stroke never reshuffles the cloud.
inline float sprayHash01(int a, int b) {
    uint32_t h = uint32_t(a) * 73856093u ^ uint32_t(b) * 19349663u;
    h ^= h >> 13;
    h *= 1274126177u;
    h ^= h >> 16;
    return float(h & 0x00FFFFFFu) / float(0x01000000u);
}

// Inputs for the spray generator (all world units unless noted).
struct SprayParams {
    float worldPerPx  = 1.0f;  // world units per device pixel at the footprint centre
    float refHalfWidth = 0.01f; // in-plane half width of the brush at the centre (world)
    float halfThick   = 0.01f;  // half thickness of the stroke body (world)
    float thickness   = 0.5f;   // Espessura slider 0..1 (scales the radius)
    float density     = 0.5f;   // Densidade slider 0..1 (spacing / fuse)
    float jitter      = 0.0f;   // Randomizacao slider 0..1 (0 = kJitterFrac)
};

// Generated cloud plus the derived quantities (exposed so the gate can assert the
// anti-blob bounds directly).
struct SprayResult {
    std::vector<MetaSeed2D> seeds;
    float rWorld       = 0.0f;  // world radius of every seed
    float spacingWorld = 0.0f;  // nominal in-plane centre spacing (world)
    int   layers       = 0;     // depth layers per footprint cell
};

// Build the 3D spray seeds from the drawn footprint (`edt <= 0`, in pixels). The
// footprint bbox is walked on a `spacingPx` grid with bounded jitter; each accepted
// cell emits `layers` seeds spread through [-halfThick,+halfThick] along the normal
// (`along`). If the count exceeds the cap, the spacing is scaled up once and the
// cloud regenerated (never the radius). Deterministic.
inline SprayResult sprayGenerate(const float *edt, int w, int h, const SprayParams &p) {
    SprayResult res;
    if (!edt || w <= 0 || h <= 0)
        return res;

    // Footprint bbox in mask pixels (1:1 drawn region).
    int rx0 = w, ry0 = h, rx1 = -1, ry1 = -1;
    for (int y = 0; y < h; ++y) {
        const float *row = edt + size_t(y) * size_t(w);
        for (int x = 0; x < w; ++x) {
            if (row[x] <= 0.0f) {
                if (x < rx0) rx0 = x;
                if (x > rx1) rx1 = x;
                if (y < ry0) ry0 = y;
                if (y > ry1) ry1 = y;
            }
        }
    }
    if (rx1 < rx0 || ry1 < ry0)
        return res; // empty region

    const float wpp  = std::max(1e-6f, p.worldPerPx);
    const float rMin = 2.0f * splatcfg::kVoxelSize;
    const float rMax = std::max(rMin, std::min(0.5f * p.refHalfWidth, spraycfg::kRadiusCap));
    const float rWorld = std::clamp(p.refHalfWidth * (0.25f + 0.5f * p.thickness), rMin, rMax);

    const float density = std::clamp(p.density, 0.0f, 1.0f);
    const float spacingFactor =
        spraycfg::kSpacingMax + (spraycfg::kSpacingMin - spraycfg::kSpacingMax) * density;
    float spacingWorld = std::max(1e-6f, rWorld * spacingFactor);
    float spacingPx    = std::max(2.0f, spacingWorld / wpp);
    const float rPx    = rWorld / wpp;

    int layers = int(std::lround(2.0f * p.halfThick / spacingWorld)) + 1;
    layers = std::max(1, std::min(spraycfg::kMaxLayers, layers));

    res.rWorld       = rWorld;
    res.spacingWorld = spacingWorld;
    res.layers       = layers;

    const float jitterFrac = spraycfg::kJitterFrac +
                             (spraycfg::kJitterMax - spraycfg::kJitterFrac) *
                                 std::clamp(p.jitter, 0.0f, 1.0f);
    const float jitterPx    = jitterFrac * spacingPx;
    const float jitterWorld = jitterFrac * spacingWorld;

    // Generate, and on overflow grow the spacing once and regenerate.
    for (int pass = 0; pass < 2; ++pass) {
        res.seeds.clear();
        const int nx = int(std::floor(float(rx1 - rx0) / spacingPx)) + 1;
        const int ny = int(std::floor(float(ry1 - ry0) / spacingPx)) + 1;
        bool overflow = false;
        for (int j = 0; j < ny && !overflow; ++j) {
            for (int i = 0; i < nx; ++i) {
                const float gx = float(rx0) + (float(i) + 0.5f) * spacingPx;
                const float gy = float(ry0) + (float(j) + 0.5f) * spacingPx;
                const int ix = int(std::floor(gx + 0.5f));
                const int iy = int(std::floor(gy + 0.5f));
                if (ix < 0 || iy < 0 || ix >= w || iy >= h)
                    continue;
                if (edt[size_t(iy) * size_t(w) + ix] > 0.0f)
                    continue; // grid point outside the drawn footprint
                const float sx = gx + (sprayHash01(i, j) - 0.5f) * 2.0f * jitterPx;
                const float sy = gy + (sprayHash01(i + 131, j + 57) - 0.5f) * 2.0f * jitterPx;
                for (int k = 0; k < layers; ++k) {
                    float along = 0.0f;
                    if (layers > 1) {
                        along = -p.halfThick + 2.0f * p.halfThick * float(k) / float(layers - 1);
                        along += (sprayHash01(i + 7 * k, j + 13 * k) - 0.5f) * 2.0f * jitterWorld;
                    }
                    res.seeds.push_back(MetaSeed2D{sx, sy, rPx, along});
                }
                if (res.seeds.size() > spraycfg::kMaxSeeds) {
                    overflow = true;
                    break;
                }
            }
        }
        if (!overflow)
            break;
        // Overflow: grow spacing (fewer seeds), never the radius.
        spacingPx *= std::sqrt(float(res.seeds.size()) / float(spraycfg::kMaxSeeds));
    }
    if (res.seeds.size() > spraycfg::kMaxSeeds)
        res.seeds.resize(spraycfg::kMaxSeeds);
    return res;
}