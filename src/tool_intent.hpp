#pragma once

// Qt-free tool-intent layer: what the USER asked a tool to do, frozen at
// press. Tools/UI speak only this vocabulary; the splat executor
// (PlaneRenderer) translates intent into world-space emission (splat scale,
// count, half-thickness, footprint erosion, depth fields) and ignores its
// live settings members for the duration of a stroke, so mid-drag slider
// changes apply from the NEXT stroke. No world units, no world-per-pixel, no
// splat radius, no fill/camera factors appear here — those are executor-side
// translations that may change without touching tools or UI.
//
// Intent contract (known executor leaks, deferred behind this same intent):
//   * ModifierIntent means "affect the VISIBLE paint inside the region,
//     front-relative". The current executor instead selects splats of the
//     ACTIVE layer whose CENTRE projects inside the region. So the eraser
//     misses visible disks centred outside the region and visible paint on
//     other layers, and Flatten/Smooth ignore visible paint from other
//     layers in front. A future executor (disk-vs-region candidate selection
//     + visible-layer front) fixes this behind this struct with no UI or
//     tool change.
//   * PaintIntent carries the whole press-frozen footprint settings, so the
//     ellipsoid executor (src/brush_executor.hpp) derives stroke tangents at
//     submit time (mask EDT structure tensor / live stamp direction)
//     without any interface change; it emits anisotropic ellipsoid dabs
//     whose shape/count come from this intent alone.
//   * ModifierIntent.depth is the ERASER carve band (fraction of splat
//     radius behind the front) — a different intent from PaintIntent.depthPx
//     (cloud half-thickness in Size units). Do not conflate them.
//
// Same style as src/splat_modifier.hpp / src/splat_glue.hpp: header-only,
// Qt-free, includable from the gates (tests/tool_intent_gate.cpp).

#include "splat_config.hpp"

#include <algorithm>
#include <cstdint>

namespace toolintent {

enum class Kind { Paint, Flatten, Smooth, Erase };

// ARGB packing for PaintIntent::rgba (Qt-free replacement for QColor in the
// intent; matches QColor::rgba() bit layout).
inline uint32_t packRGBA(int r, int g, int b, int a) {
    auto byte = [](int v) { return uint32_t(std::max(0, std::min(255, v))); };
    return (byte(a) << 24) | (byte(r) << 16) | (byte(g) << 8) | byte(b);
}

// Frozen paint settings at press. All slider-unit conversions to executor
// quantities (world half-thickness, splat scale, splat count, opacity) live
// in the executor; floats here are the 0..1 slider fractions as today.
struct PaintIntent {
    int   sizePx = 8;     // Size slider, logical (dpr=1) footprint radius 1..50
    int   depthPx = splatcfg::kDepthDefault; // cloud half-thickness in Size units, 0..100, Size-independent
    uint32_t rgba = packRGBA(255, 0, 0, 255); // brush color + alpha (ARGB)
    float hardness = 0.7f;    // Dureza 0..1 edge profile intent
    float coverage = 0.5f;    // Densidade 0..1: how much of the footprint area is filled (drives N)
    float grain = splatcfg::kFillDefault; // Preenchimento 0.05..0.70: dab texture intent (drives splat scale)
    float dabOpacity = splatcfg::kFlowDefault; // Fluxo 0..1 per-dab opacity intent (multiplies alpha)
    float relief = splatcfg::kReliefDefault;   // Relevo 0..1 per-dab dome intent
    float glueReach = 1.0f;   // "Cola em profundidade" neutral = 1
    float dilution = splatcfg::kDilutionDefault; // glue dilution (sink depth) 0..1
};

// Frozen modifier settings at press (Flatten / Smooth / Erase).
struct ModifierIntent {
    Kind  kind = Kind::Paint;
    int   sizePx = 8;      // Size slider (logical px); the executor scales by dpr itself
    float strength = 0.0f; // total effect of the stroke, 0..1
    float depth = 0.0f;    // Erase only: carve band behind the front, 0..1 x splat radius
    float fill = 0.0f;     // Smooth only: densify sparse areas, 0..1
};

} // namespace toolintent
