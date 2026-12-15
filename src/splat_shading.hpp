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
// constants live in splat_config.hpp (kDiffuseFloor*, kMatcapFloor*, ...).
// The Neutral shade is also shared with the optional PLY bake for unlit
// viewers (src/ply_export.cpp); the official PLY export is raw colour.
//
// `aoEff` is the already strength-mixed AO the shader computes as
// `mix(1, clamp(inAO), params2.y)` with params2.y = splatcfg::kAoStrength;
// the preview AO exponent applies to that value, strength is not re-applied.
namespace splatshading {

inline float clampLightStrength(float s) {
    return std::max(0.0f, std::min(1.0f, s));
}

inline float diffuseFloor(float s) {
    s = clampLightStrength(s);
    return splatcfg::kDiffuseFloorSoft +
           (splatcfg::kDiffuseFloorHard - splatcfg::kDiffuseFloorSoft) * s;
}

inline float matcapFloor(float s) {
    s = clampLightStrength(s);
    return splatcfg::kMatcapFloorSoft +
           (splatcfg::kMatcapFloorHard - splatcfg::kMatcapFloorSoft) * s;
}

// Diffuse scalar shade: t = pow(max(ndl,0), kDiffusePow);
// diff = mix(floor(s), 1, t);
// shade = clamp(diff * pow(aoEff, kAoPreviewPow) + fres*kDiffuseRim, 0, 1).
// The rim raises the scalar shade toward 1 instead of adding white.
inline float diffuseShade(float ndl, float aoEff, float fres, float s) {
    s = clampLightStrength(s);
    const float ao = std::max(0.0f, std::min(1.0f, aoEff));
    const float f = std::max(0.0f, std::min(1.0f, fres));
    const float t = std::pow(std::max(ndl, 0.0f), splatcfg::kDiffusePow);
    const float floorS = diffuseFloor(s);
    const float diff = floorS + (1.0f - floorS) * t;
    const float shade = diff * std::pow(ao, splatcfg::kAoPreviewPow) + f * splatcfg::kDiffuseRim;
    return std::max(0.0f, std::min(1.0f, shade));
}

// MatCap-color scalar shade: base = mix(matcapFloor(s), 1, m);
// sheen = pow(m,10) * mix(kSheenMin, kSheenMax, s);
// shade = clamp(base*aoEff + sheen, 0, 1). `m` is the analytic matcap
// coordinate clamp(0.5 + 0.5*dot(N,L), 0, 1). The sheen enters via the
// scalar, so it is tinted per-channel by the albedo (a red stays red).
inline float matcapColorShade(float m, float aoEff, float s) {
    s = clampLightStrength(s);
    const float mm = std::max(0.0f, std::min(1.0f, m));
    const float ao = std::max(0.0f, std::min(1.0f, aoEff));
    const float floorS = matcapFloor(s);
    const float base = floorS + (1.0f - floorS) * mm;
    const float sheenAmp = splatcfg::kSheenMin +
                           (splatcfg::kSheenMax - splatcfg::kSheenMin) * s;
    const float sheen = std::pow(mm, 10.0f) * sheenAmp;
    const float shade = base * ao + sheen;
    return std::max(0.0f, std::min(1.0f, shade));
}

// Neutral scalar shade (fixed mid/solar reference, not modelling contrast):
// wrap = clamp((ndl + kNeutralWrap) / (1 + kNeutralWrap), 0, 1);
// shade = clamp((kNeutralAmbient + (1-kNeutralAmbient)*wrap)
//               * mix(1, aoEff, kNeutralAoStrength), 0, 1).
// `aoEff` is already strength-mixed by splatcfg::kAoStrength (see header);
// the neutral AO attenuation (kNeutralAoStrength) is applied here so that
// contract does not change. No fresnel, no pow contrast curve. The Light
// slider does not affect this mode.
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
