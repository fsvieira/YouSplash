#version 450

// Forward splat shading. One fragment per covered pixel of the EWA quad. The
// per-pixel normal is the splat's surface normal perturbed by a subtle radial
// "dome" in its tangent plane (Rellevo slider), then the render mode is applied
// analytically (0 diffuse+fresnel, 1 matcap tinted, 2 matcap gray, 3 unlit,
// 4 neutral fixed reference).
// Lighting is done in MODEL space: `params.xyz` is the model-space light dir
// (CPU pre-transforms the world light by mat3(modelInv)); the dot is
// rotation-invariant so diffuse/matcap match the ray-marched SDF. The view dir
// for the fresnel term is the model-space camera direction (viewport.zw +
// params2.z). AO is the baked per-splat occlusion scaled by params2.y. The
// Light strength (params2.x, 0..1) drives only modes 0/1. Coloured modes are
// hue-preserving: `albedo * shade` with one scalar shade clamped to [0,1]
// (no additive white/grey) -- CPU mirror in src/splat_shading.hpp, constants
// in src/splat_config.hpp; keep in sync. Output is straight alpha, matching
// the SRC_ALPHA / ONE_MINUS_SRC_ALPHA blend state.

layout(location = 0) in vec2 inQuad;       // -1..1
layout(location = 1) in vec3 inColor;      // albedo
layout(location = 2) in float inOpacity;
layout(location = 3) in float inFalloff;   // per-splat edge softness (Dureza)
layout(location = 4) in vec3 inNormal;     // splat surface normal (unit)
layout(location = 5) in vec3 inTangent;    // tangent basis around inNormal
layout(location = 6) in vec3 inBitangent;  // b = n x t
layout(location = 7) in float inAO;        // baked ambient occlusion
layout(location = 8) in float inRelief;    // baked per-splat relief dome

layout(push_constant) uniform PC {
    mat4 mvp;
    vec4 viewport; // xy = framebuffer size (px); zw = model-space view dir (x,y)
    vec4 params;   // xyz = L_model, w = render mode
    vec4 params2;  // x = light strength (0..1), y = ao strength, z = view dir z, w = unused
};

layout(location = 0) out vec4 outColor;

void main() {
    // Unit quad; discard outside the unit disk.
    float r = length(inQuad);
    if (r > 1.0)
        discard;
    // Edge softness s -> smoothstep band width. s=1 -> a thin, crisp rim;
    // s=0 -> a wide, gradual falloff.
    float edge = mix(0.05, 0.90, clamp(inFalloff, 0.0, 1.0));
    float cov = 1.0 - smoothstep(1.0 - edge, 1.0, r);
    float alpha = inOpacity * cov;
    if (alpha < 1.0 / 255.0)
        discard;

    // Per-pixel normal: base surface normal + a radial dome in the tangent
    // plane (inQuad is -1..1). relief = 0 -> flat disk (shades the mass face).
    vec3 N = normalize(inNormal + vec3(1e-9));
    float relief = clamp(inRelief, 0.0, 1.0);
    vec3 Np = normalize(N + (inTangent * inQuad.x + inBitangent * inQuad.y) * relief);

    vec3 L = normalize(params.xyz + vec3(1e-9));
    vec3 V = normalize(vec3(viewport.z, viewport.w, params2.z) + vec3(1e-9));
    float mode = params.w;
    float ao = mix(1.0, clamp(inAO, 0.0, 1.0), clamp(params2.y, 0.0, 1.0));
    float lightS = clamp(params2.x, 0.0, 1.0);
    vec3 albedo = inColor;

    vec3 lit;
    if (mode > 3.5) {
        // Neutral light: fixed mid/solar reference (wrap + ambient, attenuated
        // AO, no fresnel/pow modelling curve); Light slider has no effect.
        // Mirror of splatshading::neutralShade (src/splat_shading.hpp);
        // constants mirror splatcfg kNeutralAmbient/Wrap/AoStrength.
        // Must stay before the unlit branch (mode > 2.5 would swallow it).
        float wrap = clamp((dot(Np, L) + 0.35) / 1.35, 0.0, 1.0);
        float shade = clamp((0.45 + 0.55 * wrap) * mix(1.0, ao, 0.30), 0.0, 1.0);
        lit = albedo * shade;
    } else if (mode > 2.5) {
        lit = albedo; // Unlit
    } else if (mode > 1.5) {
        // MatCap without color: analytic sphere shading, gray.
        float m = clamp(0.5 + 0.5 * dot(Np, L), 0.0, 1.0);
        float spec = pow(m, 10.0) * 0.5;
        float base = 0.25 + 0.75 * m;
        lit = vec3(base * ao) + spec;
    } else if (mode > 0.5) {
        // MatCap tinted by the albedo: scalar shade only (hue-preserving).
        // Mirror of splatshading::matcapColorShade (src/splat_shading.hpp);
        // constants mirror splatcfg kMatcapFloorSoft/Hard, kSheenMin/Max.
        float m = clamp(0.5 + 0.5 * dot(Np, L), 0.0, 1.0);
        float base = mix(mix(0.45, 0.22, lightS), 1.0, m);
        float sheen = pow(m, 10.0) * mix(0.02, 0.15, lightS);
        float shade = clamp(base * ao + sheen, 0.0, 1.0);
        lit = albedo * shade;
    } else {
        // Diffuse with a subtle fresnel rim: scalar shade only.
        // Mirror of splatshading::diffuseShade (src/splat_shading.hpp);
        // constants mirror splatcfg kDiffuseFloorSoft/Hard, kDiffusePow,
        // kAoPreviewPow, kDiffuseRim.
        float floorS = mix(0.55, 0.08, lightS);
        float t = pow(max(dot(Np, L), 0.0), 1.30);
        float diff = mix(floorS, 1.0, t);
        float fres = pow(1.0 - clamp(dot(Np, V), 0.0, 1.0), 2.5);
        float shade = clamp(diff * pow(ao, 1.25) + fres * 0.10, 0.0, 1.0);
        lit = albedo * shade;
    }
    outColor = vec4(lit, alpha);
}
