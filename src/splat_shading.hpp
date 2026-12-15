#pragma once

#include "splat_config.hpp"

#include <algorithm>
#include <cmath>

// Qt-free CPU mirror of the preview shading in shaders/splat.frag.
// GLSL mirror in shaders/splat.frag -- keep in sync (cross-reference there too).
//
// Hue-preservation invariant: every coloured preview mode is
// `albedo * shade` with a single scalar shade clamped to [0,1]. No additive
// white/grey term is ever added, so no channel can exceed its albedo
// channel and saturation/hue cannot be destroyed by the light. The preview
// constants live in splat_config.hpp (kMatcapColorFloor/kMatcapSheen,
// kNeutral*). The Neutral shade is also shared with the optional PLY bake
// for unlit viewers (src/ply_export.cpp); the official PLY export is raw.
//
// `aoEff` is the already strength-mixed AO the shader computes as
// `mix(1, clamp(inAO), aoStrength)` with aoStrength = splatcfg::kAoStrength;
// strength is not re-applied here (Neutral applies its own attenuation).
namespace splatshading {

// Neutral scalar shade (fixed mid/solar reference for judging final colour):
// wrap = clamp((ndl + kNeutralWrap) / (1 + kNeutralWrap), 0, 1);
// shade = clamp((kNeutralAmbient + (1-kNeutralAmbient)*wrap)
//               * mix(1, aoEff, kNeutralAoStrength), 0, 1).
// `aoEff` is already strength-mixed by splatcfg::kAoStrength (see header);
// the neutral AO attenuation (kNeutralAoStrength) is applied here so that
// contract does not change. No fresnel, no pow contrast curve.
inline float neutralShade(float ndl, float aoEff) {
    const float ao = std::max(0.0f, std::min(1.0f, aoEff));
    const float wrap = std::max(0.0f, std::min(1.0f,
        (ndl + splatcfg::kNeutralWrap) / (1.0f + splatcfg::kNeutralWrap)));
    const float aoAtten = 1.0f + (ao - 1.0f) * splatcfg::kNeutralAoStrength;
    const float shade = (splatcfg::kNeutralAmbient +
                         (1.0f - splatcfg::kNeutralAmbient) * wrap) * aoAtten;
    return std::max(0.0f, std::min(1.0f, shade));
}

} // namespace splatshading
