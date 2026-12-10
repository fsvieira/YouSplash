#pragma once

// SDF oracle for per-splat normals/AO (Qt-free, deterministic). The renderer
// still draws splats; the SDF (SdfVolume, model-space) is only an oracle consulted
// at EMISSION time. Wherever there is MASS near the point (d < kEmpty - gradEps)
// it returns the real surface normal (normalized SDF gradient, outward) and a
// cheap AO (taps along that normal); else it returns false and the caller keeps its
// view/PCA fallback. There is deliberately NO band cutoff: the gradient points to
// the NEAREST surface even inside the solid, so deep-interior splats still adopt
// the nearest face normal (this is what makes a filled box show distinct faces).
//
// Shared by src/main_window.cpp (the three splat emitters) and
// tests/splat_sdf_oracle_gate.cpp. No Qt, no Vulkan: only sdf_volume.hpp +
// splat_config.hpp, matching the other Qt-free helpers in src/.

#include "sdf_volume.hpp"
#include "splat_config.hpp"

#include <algorithm>
#include <cmath>

namespace splatoracle {

// Sample the SDF at model-space point `p`.
//   Where there is mass near `p` (sampleDist < kEmpty - kSdfGradEps*voxelSize):
//   `n` = unit outward normal (gradient), `ao` in [kSdfAoMin, 1] from taps along
//   `n`; returns true.
//   Off the mass: returns false and leaves `n`/`ao` untouched (caller keeps its
//   fallback). Deterministic: same (vol, p) -> same (n, ao).
inline bool sample(const SdfVolume &vol, const sdf::Vec &p, sdf::Vec &n, float &ao) {
    const float vs = vol.voxelSize();
    const float d = vol.sampleDist(p);
    // No mass near this point (the unallocated sentinel reads kEmpty).
    if (d >= sdfcfg::kEmpty - splatcfg::kSdfGradEps * vs)
        return false;

    // Outward unit normal from the normalized central-difference gradient.
    n = vol.sampleGrad(p, splatcfg::kSdfGradEps * vs);

    // AO: sample the field along the normal; where the surface is farther than the
    // expected step there is free space (little occlusion), where it is closer the
    // point sits in a crevice (occluded). occ accumulates the positive gap.
    double occ = 0.0;
    double wsum = 0.0;
    for (int i = 1; i <= splatcfg::kSdfAoSteps; ++i) {
        const float h = splatcfg::kSdfAoStepScale * float(i) * vs;
        const float di = vol.sampleDist(p + n * h);
        const double w = std::pow(0.5, i);
        occ += w * std::max(0.0, double(h) - double(di));
        wsum += w;
    }
    if (wsum > 0.0)
        occ /= wsum;
    float a = 1.0f - splatcfg::kSdfAoStrength * float(occ);
    ao = std::max(splatcfg::kSdfAoMin, std::min(1.0f, a));
    return true;
}

} // namespace splatoracle