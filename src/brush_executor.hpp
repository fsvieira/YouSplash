#pragma once

// Qt-free brush execution core: the ONE place that translates a press-frozen
// toolintent::PaintIntent into world-space dab shape/count/placement numbers.
// Both placement strategies consume it — live camera-plane stamps
// (PlaneRenderer::emitSplatCloud) and the deferred DepthField glue commit
// (PlaneRenderer::commitSplatGlueStroke) — so the same slider values mean the
// same thing in both modes, every preset and every Size. Only centre
// PLACEMENT differs between the strategies (camera plane vs front-clamped
// depth field); dab resolution here is shared.
//
// Invariants (asserted in tests/brush_executor_gate.cpp / tool_intent_gate):
//   * Depth = TOTAL cloud half-thickness (centre jitter + visual z-extent)
//     in logical px. jitterHalf + visualRadiusFactor*sigma_z == total
//     EXACTLY, at every Fill/Size: the split is computed from the budget
//     alone (absolute visual sigma_z floor, soft-capped by the total; the
//     relative cap only shifts budget between jitter and sigma_z).
//   * Fill = VISUAL in-plane dab radius as a fraction of the brush radius,
//     after hardness normalization: sigma = fill*brushRadiusWorld /
//     visualRadiusFactor(falloff), always (not only on overshoot), so the
//     rendered grain size does not vary with Hardness. Shape precision is
//     budgeted in ABSOLUTE logical px: above kVisualTransverseKneeLogicalPx
//     the visual radius bends along a soft knee toward
//     kMaxVisualTransverseLogicalPx (identity below the knee, Fill never
//     fully dead), and the tangential semi-major is bounded by
//     min(1.5*brushRadius, kMaxTangentVisualLogicalPx) — so absolute shape
//     error no longer scales linearly with Size.
//   * Density = a BOUNDED mean layer count lambda = max(coverageLambda,
//     min(lambdaArea, kMaxLambda)) with N = lambda*area/dabArea, one formula
//     for stamps and strokes. The legacy unbounded per-area term made the
//     implied layers grow with dabArea (~Size^2) and forced cap
//     compensation (dab enlargement) on every large stamp; with the bound
//     the safety caps are rare again. When a cap still binds the executor
//     enlarges/elongates dabs (inside the same absolute bounds) to preserve
//     dab AREA (coverage) instead of silently leaving holes, and flags
//     `degraded` when the bounds cannot compensate (callers log it).
//   * Alpha x Flow = per-dab opacity (unchanged); live stamp spacing derives
//     from the transverse visual radius (bounded by the brush footprint).
//   * Relief is shading only — never geometry/count.
//   * Glue sink/dilution are fractions of the Depth budget, not of rEff.
//
// Per-dab frame: local +Z = final surface normal, local +X = stroke tangent
// (orthonormalized against the normal; degenerate/click = deterministic
// isotropic basis from splatTangentBasis), local +Y = transverse = Z x X.
// scale[0..2] are the sigmas along (tangent, transverse, normal). Tangential
// elongation is capped (aspect AND a hard 1.5x brush-radius semi-major
// bound) and only applied where it buys coverage (large + dense intents
// with a confident tangent); Points/Mist stay isotropic at every Size.
//
// Deterministic: pure functions of (intent, frame, sizes), no RNG, no
// unordered iteration. Same style as src/splat_glue.hpp / src/tool_intent.hpp
// so the gates link without Qt/Vulkan.

#include "splat.hpp"
#include "splat_config.hpp"
#include "tool_intent.hpp"

#include <algorithm>
#include <cmath>

namespace brushexec {

inline constexpr float kPi = 3.14159265358979323846f;

inline float clamp01(float v) { return std::max(0.0f, std::min(1.0f, v)); }

inline float ramp01(float v, float lo, float hi) {
    if (!(hi > lo))
        return v >= hi ? 1.0f : 0.0f;
    return clamp01((v - lo) / (hi - lo));
}

// How much tangential elongation this intent can use: large grain AND high
// density (Solid-like). Points (small grain) and Mist (low density) score 0
// and stay isotropic even with a confident tangent.
inline float solidnessOf(const toolintent::PaintIntent &intent) {
    const float grain = ramp01(intent.grain, splatcfg::kElongGrainLo, splatcfg::kElongGrainHi);
    const float dens = ramp01(intent.coverage, splatcfg::kElongDensityLo, splatcfg::kElongDensityHi);
    return grain * dens;
}

// Soft-knee absolute cap for the transverse visual radius (logical px):
// identity at/below the knee, then an exponential approach to the asymptote
// with unit slope at the knee (C1-smooth, never a hard clamp — Fill keeps a
// diminishing but nonzero effect at large Sizes).
inline float softCapTransverse(float visualPx) {
    const float knee = splatcfg::kVisualTransverseKneeLogicalPx;
    const float cap = splatcfg::kMaxVisualTransverseLogicalPx;
    if (!(visualPx > knee) || !(cap > knee))
        return visualPx;
    const float span = cap - knee;
    return knee + span * (1.0f - std::exp(-(visualPx - knee) / span));
}

// Absolute bound on the tangential VISUAL semi-major (logical px): the
// footprint fraction, additionally capped in absolute px so elongation
// cannot grow with Size without limit. 0 when the footprint is degenerate.
inline float tangentBoundLogicalPx(float footprintPx) {
    if (!(footprintPx > 0.0f))
        return 0.0f;
    return std::min(splatcfg::kMaxTangentVisualFootprintFrac * footprintPx,
                    splatcfg::kMaxTangentVisualLogicalPx);
}

// Per-dab frame input (model space). `tangentStrength` 0..1: live stamps use
// the smoothed stamp-to-stamp direction confidence, the glue commit uses the
// EDT structure-tensor coherence at the sample. Ignored when hasTangent is
// false (click / degenerate -> isotropic dab).
struct Frame {
    float normal[3] = { 0.0f, 0.0f, 1.0f };
    float tangent[3] = { 0.0f, 0.0f, 0.0f };
    bool hasTangent = false;
    float tangentStrength = 1.0f;
};

struct DabPlan {
    float scale[3] = { 1e-6f, 1e-6f, 1e-6f }; // world sigmas: [tangent, transverse, normal]
    float quat[4] = { 0.0f, 0.0f, 0.0f, 1.0f }; // (x,y,z,w) from the frame basis
    float tangentAxis[3] = { 1.0f, 0.0f, 0.0f };    // local +X in model space
    float transverseAxis[3] = { 0.0f, 1.0f, 0.0f }; // local +Y in model space
    float normalAxis[3] = { 0.0f, 0.0f, 1.0f };     // local +Z in model space
    bool tangentUsed = false;
    float opacity = 0.0f;
    float falloff = 0.0f;
    float relief = 0.0f;
    float sigmaTangentWorld = 0.0f;
    float sigmaTransverseWorld = 0.0f;
    float sigmaNormalWorld = 0.0f;
    float visualTangentLogicalPx = 0.0f;    // rendered radius along tangent (logical px)
    float visualTransverseLogicalPx = 0.0f; // rendered radius across the stroke (logical px)
    float footprintRadiusLogicalPx = 0.0f;  // brush radius this plan was resolved for (tangent bound)
    float visualRadiusFactor = 1.0f;
    float jitterHalfWorld = 0.0f;  // centre spread half-extent along the normal
    float totalHalfWorld = 0.0f;   // whole Depth budget (jitter + V*sigma_z)
    float stampSpacingLogicalPx = 1.0f;
    int splats = 0;          // planned dab count for the region (after caps)
    int splatsUncapped = 0;  // count before safety caps (diagnostics)
    bool capCompensated = false; // caps bound and dabs were enlarged to compensate
    bool degraded = false;       // caps bound and compensation hit the aspect ceiling
    float elongation = 1.0f;     // sigma_tangent / sigma_transverse actually used
    float solidness = 0.0f;
    float layerLambda = 0.0f;    // mean layers the count formula asked for (before caps)
};

// Orthonormal frame from (normal, tangent): normal normalized (degenerate ->
// +Z), tangent Gram-Schmidt orthonormalized against it. Returns true when a
// caller-supplied tangent was usable. Deterministic fallback basis otherwise.
inline bool basisFromFrame(const Frame &f, float tOut[3], float bOut[3], float nOut[3]) {
    float n[3] = { f.normal[0], f.normal[1], f.normal[2] };
    float nl = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    if (!(nl > 1e-12f) || !std::isfinite(nl)) {
        n[0] = 0.0f; n[1] = 0.0f; n[2] = 1.0f; nl = 1.0f;
    }
    n[0] /= nl; n[1] /= nl; n[2] /= nl;
    for (int k = 0; k < 3; ++k) nOut[k] = n[k];
    bool used = false;
    if (f.hasTangent) {
        const float d = f.tangent[0] * n[0] + f.tangent[1] * n[1] + f.tangent[2] * n[2];
        float t[3] = { f.tangent[0] - d * n[0], f.tangent[1] - d * n[1], f.tangent[2] - d * n[2] };
        const float tl = std::sqrt(t[0] * t[0] + t[1] * t[1] + t[2] * t[2]);
        if (tl > 1e-6f && std::isfinite(tl)) {
            t[0] /= tl; t[1] /= tl; t[2] /= tl;
            tOut[0] = t[0]; tOut[1] = t[1]; tOut[2] = t[2];
            used = true;
        }
    }
    if (!used) {
        splatTangentBasis(n, tOut, bOut);
        return false;
    }
    // Right-handed: X x Y = Z with Y = Z x X.
    bOut[0] = n[1] * tOut[2] - n[2] * tOut[1];
    bOut[1] = n[2] * tOut[0] - n[0] * tOut[2];
    bOut[2] = n[0] * tOut[1] - n[1] * tOut[0];
    return true;
}

// Unit quaternion (x,y,z,w) for the rotation whose COLUMNS are (X,Y,Z)
// (Shepperd's method, same branch structure as splatCovarianceToQuatScale).
inline void quatFromBasis(const float xAxis[3], const float yAxis[3], const float zAxis[3],
                          float q[4]) {
    const float m00 = xAxis[0], m01 = yAxis[0], m02 = zAxis[0];
    const float m10 = xAxis[1], m11 = yAxis[1], m12 = zAxis[1];
    const float m20 = xAxis[2], m21 = yAxis[2], m22 = zAxis[2];
    const float tr = m00 + m11 + m22;
    float x, y, z, w;
    if (tr > 0.0f) {
        const float S = std::sqrt(tr + 1.0f) * 2.0f;
        w = 0.25f * S; x = (m21 - m12) / S; y = (m02 - m20) / S; z = (m10 - m01) / S;
    } else if (m00 > m11 && m00 > m22) {
        const float S = std::sqrt(1.0f + m00 - m11 - m22) * 2.0f;
        w = (m21 - m12) / S; x = 0.25f * S; y = (m01 + m10) / S; z = (m02 + m20) / S;
    } else if (m11 > m22) {
        const float S = std::sqrt(1.0f + m11 - m00 - m22) * 2.0f;
        w = (m02 - m20) / S; x = (m01 + m10) / S; y = 0.25f * S; z = (m12 + m21) / S;
    } else {
        const float S = std::sqrt(1.0f + m22 - m00 - m11) * 2.0f;
        w = (m10 - m01) / S; x = (m02 + m20) / S; y = (m12 + m21) / S; z = 0.25f * S;
    }
    const float l = std::sqrt(x * x + y * y + z * z + w * w);
    if (!(l > 1e-12f) || !std::isfinite(l)) {
        q[0] = 0.0f; q[1] = 0.0f; q[2] = 0.0f; q[3] = 1.0f;
        return;
    }
    q[0] = x / l; q[1] = y / l; q[2] = z / l; q[3] = w / l;
}

// Mean overlapping layers the coverage floor asks for: the density-implied
// accumulated (source-over) alpha target, solved for the Poisson mean with
// the per-dab effective opacity (the fragment averages below the centre
// alpha over the half-max disk, hence the 0.8 factor). Clamped so a near-
// zero Flow cannot request an unbounded cloud (the dabs would be invisible
// anyway; the area term still emits the legacy count).
inline float coverageLambda(float coverage, float opacity) {
    const float cov = clamp01(coverage);
    if (!(cov > 0.0f))
        return 0.0f;
    const float target = std::min(0.95f, std::pow(cov, 1.5f) * 0.9f);
    const float opEff = std::max(0.03f, std::min(1.0f, opacity)) * 0.8f;
    const float lam = -std::log(1.0f - target) / opEff;
    return std::max(0.0f, std::min(20.0f, lam));
}

// Resolve one stamp/stroke region into a dab plan. `cap` is the caller's
// safety budget for THIS region (live: kMaxSplatsPerStamp; glue: the
// footprint-scaled kMaxSplatsPerStroke); cap <= 0 means uncapped.
inline DabPlan resolve(const toolintent::PaintIntent &intent, float worldPerLogicalPx,
                       float footprintRadiusLogicalPx, float regionAreaLogicalPx2, int cap,
                       float voxelFloorWorld, const Frame &frame) {
    DabPlan plan;
    const float wppL = std::max(0.0f, worldPerLogicalPx);
    const float footprintPx = std::max(0.0f, footprintRadiusLogicalPx);
    const float footprintWorld = footprintPx * wppL;

    const float alphaF = float((intent.rgba >> 24) & 0xFFu) / 255.0f;
    plan.opacity = clamp01(alphaF * clamp01(intent.dabOpacity));
    plan.falloff = splatcfg::kEdgeSoftMin +
                   (splatcfg::kEdgeSoftMax - splatcfg::kEdgeSoftMin) * (1.0f - clamp01(intent.hardness));
    plan.relief = clamp01(intent.relief);
    const float V = splatcfg::visualRadiusFactor(plan.falloff);
    plan.visualRadiusFactor = V;

    const bool tangentUsed = basisFromFrame(frame, plan.tangentAxis, plan.transverseAxis,
                                            plan.normalAxis);
    plan.tangentUsed = tangentUsed;
    quatFromBasis(plan.tangentAxis, plan.transverseAxis, plan.normalAxis, plan.quat);

    plan.solidness = solidnessOf(intent);
    const float tStrength = tangentUsed ? clamp01(frame.tangentStrength) : 0.0f;
    // Elongation drive in [0,1]: only a usable tangent on a Solid-like intent
    // earns tangential growth — everywhere below (base elongation AND cap
    // compensation) aspect ceilings scale with this, so Points/clicks/blobs
    // can never acquire a streak axis.
    const float tangDrive = tStrength * plan.solidness;
    plan.elongation = 1.0f + (splatcfg::kMaxTangentialAspect - 1.0f) * tangDrive;
    plan.footprintRadiusLogicalPx = footprintPx;
    // Hard footprint+absolute bound: the semi-major axis never exceeds
    // 1.5 brush radii nor kMaxTangentVisualLogicalPx — a longer ellipse
    // spikes out of the stroke at every direction change, joint and end.
    const float tangBoundPx = tangentBoundLogicalPx(footprintPx);

    // Hardness-normalized in-plane grain: sigma = visual / V, ALWAYS. The
    // visual radius is `fill * brushRadius` (logical px), floored so tiny
    // brushes keep a visible dot, then soft-capped in absolute px (identity
    // below the knee) so shape error stops scaling with Size.
    const float fill = std::max(splatcfg::kFillMin, std::min(splatcfg::kFillMax, intent.grain));
    float visualTransPx =
        softCapTransverse(std::max(splatcfg::kMinVisualRadiusLogicalPx, fill * footprintPx));
    float visualTangPx = visualTransPx * plan.elongation;
    if (tangBoundPx > 0.0f && visualTangPx > tangBoundPx) {
        visualTangPx = tangBoundPx;
        plan.elongation = visualTransPx > 0.0f ? visualTangPx / visualTransPx : 1.0f;
    }

    // ---- Count: one bounded-lambda formula for stamps and strokes ----------
    // lambda = max(lambda_cov, min(lambda_area, kMaxLambda)), N = lambda *
    // area / dabArea. lambda_area (= Density*kSplatsPerLogicalArea*dabArea,
    // the old per-area term expressed as layers) is BOUNDED: unbounded it
    // grew ~Size^2 (dabArea), so at Size 50 every stamp hit the safety cap
    // and cap compensation enlarged dabs — the opposite of shape precision.
    // The opacity-aware coverage floor is unchanged and still dominates for
    // low-opacity presets (Watercolor lambda_cov ~11-17). Both terms scale
    // with region area; the count scales inversely with dab area, so a
    // normalized (smaller) dab automatically requests more of them.
    const float areaPx2 = std::max(0.0f, regionAreaLogicalPx2);
    const float coverage = clamp01(intent.coverage);
    const float dabAreaPx2 = std::max(1e-9f, kPi * visualTransPx * visualTangPx);
    const float lambdaAreaRaw =
        float(double(coverage) * double(splatcfg::kSplatsPerLogicalArea) * double(dabAreaPx2));
    const float lambdaArea = std::min(lambdaAreaRaw, splatcfg::kMaxLambda);
    const float lambda = std::max(coverageLambda(coverage, plan.opacity), lambdaArea);
    plan.layerLambda = lambda;
    double nRawD = double(lambda) * double(areaPx2) / double(dabAreaPx2);
    nRawD = std::max(nRawD, double(splatcfg::kMinSplatsPerStamp));
    const int nRaw = int(std::lround(nRawD));
    plan.splatsUncapped = nRaw;
    plan.splats = nRaw;

    // ---- Cap compensation: preserve dab AREA, never silently hole ---------
    // Compensation respects the same shape policy as the base dab: tangent
    // growth is scaled by tangDrive (Solid-like + usable tangent only) and
    // hard-bounded by tangBoundPx (footprint fraction AND absolute cap).
    // Unbounded tangent growth here was the Size-50 stray-splat bug
    // (225 logical px semi-major vs a 50px brush). With bounded-lambda
    // counts this path is a rare safety net, not the large-Size default.
    // When the bounds prevent full area preservation the count stays capped
    // and `degraded` is set (logged by the emitters) — a slightly thinner
    // cloud beats ellipses spiking out of the stroke.
    if (cap > 0 && nRaw > cap) {
        plan.splats = cap;
        plan.capCompensated = true;
        float neededArea = float(nRaw) / float(cap); // > 1
        const float aspectCeil =
            1.0f + (splatcfg::kMaxCapAspect - 1.0f) * tangDrive; // 1 (Points/click) .. 6 (Solid drag)
        auto tangCapFor = [&](float transPx) {
            float c = aspectCeil * transPx;
            if (tangBoundPx > 0.0f)
                c = std::min(c, tangBoundPx);
            return c;
        };
        // 1) Elongate along the tangent first (free area along a stroke;
        //    across the stroke the footprint fit would shrink it back).
        if (visualTransPx > 0.0f && neededArea > 1.0f) {
            const float maxTang = std::max(tangCapFor(visualTransPx), visualTangPx);
            const float wantTang = visualTangPx * neededArea;
            const float newTang = std::min(wantTang, maxTang);
            neededArea *= visualTangPx / std::max(newTang, 1e-12f);
            visualTangPx = newTang;
        }
        // 2) Grow both axes, but keep the transverse visual radius inside
        //    the brush (centres need a band to sample in); push any leftover
        //    area into the tangent up to the (solidness-scaled) aspect
        //    ceiling and the footprint bound.
        if (neededArea > 1.0f && visualTransPx > 0.0f) {
            const float sUniform = std::sqrt(neededArea);
            // Compensation growth respects the same absolute shape bounds as
            // the base dab (soft-knee asymptote on the transverse axis, the
            // tangent bound above): enlarging past them to chase the legacy
            // layer count would trade shape precision away again. Whatever
            // the bounds cannot preserve is flagged `degraded` below.
            const float transCap = std::max(
                visualTransPx,
                std::min(splatcfg::kCapCompMaxTransverseFrac * footprintPx,
                         splatcfg::kMaxVisualTransverseLogicalPx));
            const float sTrans = std::min(sUniform, transCap / visualTransPx);
            const float sTang = neededArea / std::max(sTrans, 1e-12f);
            visualTransPx *= sTrans;
            visualTangPx *= sTang;
            const float tangLimit = tangCapFor(visualTransPx);
            if (visualTangPx > tangLimit) {
                visualTangPx = tangLimit;
                plan.degraded = true;
            }
        }
        if (visualTransPx > 0.0f)
            plan.elongation = visualTangPx / visualTransPx;
    }

    plan.visualTransverseLogicalPx = visualTransPx;
    plan.visualTangentLogicalPx = visualTangPx;

    // World sigmas (rendered radius = V * sigma by construction).
    plan.sigmaTransverseWorld = V > 0.0f ? visualTransPx * wppL / V : 0.0f;
    plan.sigmaTangentWorld = V > 0.0f ? visualTangPx * wppL / V : 0.0f;
    (void)footprintWorld;

    // ---- Depth budget split (after final in-plane sizes) -------------------
    // Fill/Size/elongation do NOT enter here: the split is computed in visual
    // (logical px) units from the budget alone — a fixed jitter share, an
    // absolute anti-flicker visual floor soft-capped by the total, and the
    // split-only relative cap (needle guard; jitter absorbs any remainder).
    // Hence jitter + V*sigma_z == total EXACTLY at every Fill/Size — with
    // flattened splats sigma_z is a free executor choice, and no in-plane
    // quantity may override the Depth budget (the old relative floor
    // 0.20*sigma_tangent let Fill/Size inflate the total beyond Depth).
    plan.totalHalfWorld = splatcfg::halfThicknessWorld(intent.depthPx, wppL, voxelFloorWorld);
    const float totalLogicalPx = wppL > 0.0f ? plan.totalHalfWorld / wppL : 0.0f;
    float visualZLogicalPx = (1.0f - splatcfg::kDepthJitterFrac) * totalLogicalPx;
    visualZLogicalPx =
        std::max(visualZLogicalPx,
                 std::min(splatcfg::kMinSigmaZVisualLogicalPx, totalLogicalPx));
    float sigmaZWorld =
        V > 0.0f ? std::max(1e-6f, visualZLogicalPx * wppL / V) : 1e-6f;
    const float capZWorld = std::max(1e-6f, splatcfg::kMaxSigmaZFactor * plan.sigmaTransverseWorld);
    plan.sigmaNormalWorld = std::min(sigmaZWorld, capZWorld);
    plan.jitterHalfWorld = std::max(0.0f, plan.totalHalfWorld - V * plan.sigmaNormalWorld);

    plan.scale[0] = std::max(1e-6f, plan.sigmaTangentWorld);
    plan.scale[1] = std::max(1e-6f, plan.sigmaTransverseWorld);
    plan.scale[2] = plan.sigmaNormalWorld;

    // ---- Live stamp spacing: dab-driven, footprint-bounded -----------------
    float spacingLo = std::max(1.0f, splatcfg::kSpacingMinFootprintFrac * footprintPx);
    float spacingHi = std::max(spacingLo, splatcfg::kSpacingMaxFootprintFrac * footprintPx);
    plan.stampSpacingLogicalPx = std::max(spacingLo, std::min(spacingHi, 2.0f * visualTransPx));

    return plan;
}

// Re-derive the plan's quat/scale for a different per-dab final normal (the
// count/in-plane sizes/total budget are frame-independent, so counts resolved
// once per stamp/stroke stay valid): keeps scale[3], recomputes the basis
// from the new normal and the plan's tangent axis (re-orthonormalized).
inline void reframe(DabPlan &plan, const float normal[3], const float tangent[3], bool hasTangent,
                    float tangentStrength) {
    Frame f;
    for (int k = 0; k < 3; ++k) f.normal[k] = normal[k];
    if (hasTangent && tangent) {
        for (int k = 0; k < 3; ++k) f.tangent[k] = tangent[k];
    } else {
        for (int k = 0; k < 3; ++k) f.tangent[k] = plan.tangentAxis[k];
        hasTangent = plan.tangentUsed;
    }
    f.hasTangent = hasTangent;
    f.tangentStrength = tangentStrength;
    plan.tangentUsed = basisFromFrame(f, plan.tangentAxis, plan.transverseAxis, plan.normalAxis);
    quatFromBasis(plan.tangentAxis, plan.transverseAxis, plan.normalAxis, plan.quat);
}

// Scale both in-plane axes by `factor` (visual radii, sigmas and scale[0..1];
// sigma_z/jitter untouched so the Depth total is preserved). Used by the
// glue starvation-widening retry, which halves the centre shift AND the dab
// size together so the visual disk stays inside the widened band.
inline void scaleInPlane(DabPlan &plan, float factor) {
    if (!(factor > 0.0f))
        return;
    plan.visualTransverseLogicalPx *= factor;
    plan.visualTangentLogicalPx *= factor;
    plan.sigmaTransverseWorld *= factor;
    plan.sigmaTangentWorld *= factor;
    plan.scale[0] = std::max(1e-6f, plan.sigmaTangentWorld);
    plan.scale[1] = std::max(1e-6f, plan.sigmaTransverseWorld);
}

// Per-dab tangential elongation on an already-resolved plan (glue path: the
// base plan is resolved without a tangent so the COUNT is conservative, then
// each sample sets its tangent axis from its own EDT tangent + coherence).
// SETS the tangent visual radius to the coherence-scaled target — growing
// AND shrinking: at joints, caps and blobs (low coherence / no tangent) the
// dab falls back toward isotropic instead of keeping a long axis oriented
// arbitrarily, which is what sent stray splats out of the line at Size 50
// (the old grow-only version preserved cap-compensation's huge tangent
// even where the tangent estimate was meaningless). The target is bounded
// by kMaxTangentialAspect (solidness x coherence) and by the tangent bound
// (1.5 brush radii AND the absolute px cap). Transverse/sigma_z untouched.
inline void applyTangentialElongation(DabPlan &plan, bool tangentUsed, float tangentStrength) {
    if (!(plan.sigmaTransverseWorld > 0.0f) || !(plan.visualTransverseLogicalPx > 0.0f))
        return;
    const float elong =
        tangentUsed ? 1.0f + (splatcfg::kMaxTangentialAspect - 1.0f) * clamp01(tangentStrength) *
                                 plan.solidness
                    : 1.0f;
    float targetVisual = plan.visualTransverseLogicalPx * elong;
    if (plan.footprintRadiusLogicalPx > 0.0f) {
        const float bound = tangentBoundLogicalPx(plan.footprintRadiusLogicalPx);
        targetVisual = std::min(targetVisual, bound);
    }
    targetVisual = std::max(targetVisual, plan.visualTransverseLogicalPx);
    if (targetVisual != plan.visualTangentLogicalPx) {
        plan.sigmaTangentWorld =
            plan.sigmaTransverseWorld * (targetVisual / plan.visualTransverseLogicalPx);
        plan.visualTangentLogicalPx = targetVisual;
        plan.scale[0] = std::max(1e-6f, plan.sigmaTangentWorld);
        plan.elongation = plan.visualTangentLogicalPx / plan.visualTransverseLogicalPx;
    }
}

// Thin-stroke fit (glue): the transverse visual radius must fit the region
// inradius so centres can sit at least one visual radius inside the mask.
// Returns the centre-sample shift (logical px): normally the transverse
// visual radius; when it exceeds the inradius, both in-plane sigmas shrink
// by the medial-ribbon recipe (visual == shift == kMedialBandFrac*inradius)
// so the footprint still fits with no overshoot. Rare under normalization
// (visual <= 0.7*brushRadius <= inradius); guards tiny brushes and cap
// compensation. sigma_z/jitter are untouched (total budget preserved).
inline float fitTransverseToInradius(DabPlan &plan, float inradiusLogicalPx) {
    if (!(inradiusLogicalPx > 0.0f) || !(plan.visualTransverseLogicalPx > 0.0f))
        return std::max(0.0f, plan.visualTransverseLogicalPx);
    if (plan.visualTransverseLogicalPx <= inradiusLogicalPx)
        return plan.visualTransverseLogicalPx;
    const float shift = inradiusLogicalPx * splatcfg::kMedialBandFrac;
    const float factor = shift / plan.visualTransverseLogicalPx;
    plan.visualTransverseLogicalPx = shift;
    plan.visualTangentLogicalPx *= factor;
    plan.sigmaTransverseWorld *= factor;
    plan.sigmaTangentWorld *= factor;
    plan.scale[0] = std::max(1e-6f, plan.sigmaTangentWorld);
    plan.scale[1] = std::max(1e-6f, plan.sigmaTransverseWorld);
    return shift;
}

// Live-stamp fit: a stamp smaller than the transverse visual disk shrinks
// ONLY the transverse sigma so the visual disk fits the footprint (the
// tangent axis may legitimately exceed the radius — an ellipse centred on
// the stamp with transverse == radius still covers the footprint disk).
inline void fitTransverseToFootprint(DabPlan &plan, float footprintRadiusLogicalPx) {
    if (!(footprintRadiusLogicalPx > 0.0f) || !(plan.visualTransverseLogicalPx > footprintRadiusLogicalPx))
        return;
    const float factor = footprintRadiusLogicalPx / plan.visualTransverseLogicalPx;
    plan.visualTransverseLogicalPx = footprintRadiusLogicalPx;
    plan.sigmaTransverseWorld *= factor;
    plan.scale[1] = std::max(1e-6f, plan.sigmaTransverseWorld);
}

// Rejection-sampling attempt budget for `n` samples accepted with probability
// erodedPx/bboxAreaPx2 (the glue commit samples the eroded EDT inside the
// region bbox): 20x the expected attempts to fill, clamped to a hard ceiling
// so a degenerate sliver cannot spin forever (the widening retry and the
// degraded log handle the rest). Shared by the commit and the cover gate.
inline int samplingAttempts(int n, int erodedPx, double bboxAreaPx2) {
    if (n <= 0 || erodedPx <= 0)
        return 0;
    const double acceptance = std::max(1e-9, double(erodedPx) / std::max(1.0, bboxAreaPx2));
    const double want = std::min(4000000.0, 20.0 * double(n) / acceptance);
    return std::max(1000, int(std::lround(want)));
}

// Glue dilution sink (world): backward centre travel allowed behind the
// front, as a fraction of the TOTAL Depth budget (never of the dab radius).
inline float glueSinkWorld(float dilution, float totalHalfWorld) {
    const float d = clamp01(dilution);
    const float frac = splatcfg::kDilutionSinkMinFrac +
                       d * (splatcfg::kDilutionSinkMaxFrac - splatcfg::kDilutionSinkMinFrac);
    return frac * std::max(0.0f, totalHalfWorld);
}

// Forward (toward-camera) jitter allowance over existing mass: full at
// dilution 0, zero at dilution 1 (backward-only sink densifies in place).
inline float glueForwardWorld(float dilution, float jitterHalfWorld) {
    return std::max(0.0f, jitterHalfWorld) * (1.0f - clamp01(dilution));
}

// Screen-space stroke tangent at (x,y) from the EDT structure tensor over a
// window (device px, step 2): the dominant gradient axis is ACROSS the
// stroke, so the tangent is its perpendicular. The tensor form works on the
// medial axis too (where the raw EDT gradient vanishes/flips): both flanks
// contribute the same outer-product axis. `strength` is the tensor coherence
// (lambda_max-lambda_min)/(lambda_max+lambda_min) in [0,1] — low at joints,
// crossings and blobs, where elongation should fade out. Returns false when
// the field is flat there (no usable direction).
inline bool edtScreenTangent(const float *edt, int w, int h, float x, float y, int windowPx,
                             float outTangent[2], float &strength) {
    strength = 0.0f;
    if (!edt || w <= 0 || h <= 0)
        return false;
    const int win = std::max(2, windowPx);
    const int cx = int(std::lround(x)), cy = int(std::lround(y));
    double sxx = 0.0, sxy = 0.0, syy = 0.0;
    for (int oy = -win; oy <= win; oy += 2) {
        const int py = cy + oy;
        if (py < 1 || py >= h - 1)
            continue;
        for (int ox = -win; ox <= win; ox += 2) {
            const int px = cx + ox;
            if (px < 1 || px >= w - 1)
                continue;
            const float gx = 0.5f * (edt[size_t(py) * size_t(w) + size_t(px + 1)] -
                                     edt[size_t(py) * size_t(w) + size_t(px - 1)]);
            const float gy = 0.5f * (edt[size_t(py + 1) * size_t(w) + size_t(px)] -
                                     edt[size_t(py - 1) * size_t(w) + size_t(px)]);
            sxx += double(gx) * double(gx);
            sxy += double(gx) * double(gy);
            syy += double(gy) * double(gy);
        }
    }
    const double tr = sxx + syy;
    if (!(tr > 1e-12))
        return false;
    const double disc = std::sqrt(std::max(0.0, (sxx - syy) * (sxx - syy) + 4.0 * sxy * sxy));
    const double lmax = 0.5 * (tr + disc);
    const double lmin = 0.5 * (tr - disc);
    if (!(lmax > 1e-12))
        return false;
    // Dominant gradient eigenvector: candidate angle theta, pick the root
    // with the larger quadratic form (guards the atan2 branch).
    const double theta = 0.5 * std::atan2(2.0 * sxy, sxx - syy);
    double gx = std::cos(theta), gy = std::sin(theta);
    const double q1 = sxx * gx * gx + 2.0 * sxy * gx * gy + syy * gy * gy;
    const double hx = -gy, hy = gx;
    const double q2 = sxx * hx * hx + 2.0 * sxy * hx * hy + syy * hy * hy;
    if (q2 > q1) {
        gx = hx;
        gy = hy;
    }
    const double gl = std::sqrt(gx * gx + gy * gy);
    if (!(gl > 1e-12))
        return false;
    gx /= gl;
    gy /= gl;
    // Tangent = gradient direction rotated 90 degrees.
    outTangent[0] = float(-gy);
    outTangent[1] = float(gx);
    strength = float((lmax - lmin) / (lmax + lmin + 1e-12));
    return strength > 0.02f;
}

} // namespace brushexec
