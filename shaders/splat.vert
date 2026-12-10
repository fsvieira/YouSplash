#version 450

// Instanced 3D Gaussian Splat draw with FORWARD shading. One instance == one
// splat, already ordered back-to-front by the global bitonic sort
// (splat_sort.comp); the per-instance index buffer maps instance -> splat.
// Empty/padding instances are never drawn (the draw uses exactly N instances).
// The splat is projected with the finite-difference EWA covariance (project the
// center + the 3 scaled principal axes, Sigma2D = sum (s_k - s0)(s_k - s0)^T +
// 0.3 I) so the CPU reference in tests/splat_project_gate.cpp mirrors this
// exactly. No depth buffer: correctness relies on the global back-to-front sort.
//
// Lighting is applied per pixel in splat.frag from the splat's stored surface
// normal (SDF-oracle gradient where the splat lands on the mass, view/PCA
// fallback otherwise) + a baked AO. This stage forwards the normal, a
// deterministic tangent basis (for the per-dab "dome") and the AO.

layout(std430, binding = 0) readonly buffer Splats {
    float splatData[]; // 20 floats per splat
} splats;

layout(std430, binding = 1) readonly buffer SortIndex {
    uint sortIndex[]; // splat index per instance (sorted)
} sidx;

layout(push_constant) uniform PC {
    mat4 mvp;          // projView * model
    vec4 viewport;     // xy = framebuffer size (px); zw = model-space view dir (x,y)
    vec4 params;       // xyz = model-space light dir, w = render mode (0..3)
    vec4 params2;      // x = unused (relief is baked per splat), y = ao strength, z = view dir z, w = unused
};

layout(location = 0) out vec2  outQuad;      // -1..1 quad coords
layout(location = 1) out vec3  outColor;     // albedo
layout(location = 2) out float outOpacity;
layout(location = 3) out float outFalloff;   // per-splat edge softness (Dureza)
layout(location = 4) out vec3  outNormal;    // splat surface normal (unit)
layout(location = 5) out vec3  outTangent;   // tangent basis around outNormal
layout(location = 6) out vec3  outBitangent; // b = n x t
layout(location = 7) out float outAO;        // baked ambient occlusion
layout(location = 8) out float outRelief;    // baked per-splat relief dome

void main() {
    const uint splatIdx = sidx.sortIndex[gl_InstanceIndex];
    const int base = int(splatIdx) * 20;
    vec3 pos   = vec3(splats.splatData[base + 0], splats.splatData[base + 1], splats.splatData[base + 2]);
    vec3 scale = vec3(splats.splatData[base + 3], splats.splatData[base + 4], splats.splatData[base + 5]);
    vec4 quat  = vec4(splats.splatData[base + 6], splats.splatData[base + 7], splats.splatData[base + 8], splats.splatData[base + 9]);
    vec3 rgb   = vec3(splats.splatData[base + 10], splats.splatData[base + 11], splats.splatData[base + 12]);
    float op   = splats.splatData[base + 13];
    float fall = splats.splatData[base + 14];
    vec3 nrm   = vec3(splats.splatData[base + 15], splats.splatData[base + 16], splats.splatData[base + 17]);
    float ao   = splats.splatData[base + 18];
    float relief = splats.splatData[base + 19];

    // Rotation matrix from the unit quaternion (x,y,z,w).
    float n = inversesqrt(dot(quat, quat) + 1e-12);
    vec3 q = quat.xyz * n;
    float w = quat.w * n;
    mat3 R = mat3(
        1.0 - 2.0 * (q.y*q.y + q.z*q.z), 2.0 * (q.x*q.y + q.z*w), 2.0 * (q.x*q.z - q.y*w),
        2.0 * (q.x*q.y - q.z*w), 1.0 - 2.0 * (q.x*q.x + q.z*q.z), 2.0 * (q.y*q.z + q.x*w),
        2.0 * (q.x*q.z + q.y*w), 2.0 * (q.y*q.z - q.x*w), 1.0 - 2.0 * (q.x*q.x + q.y*q.y));

    // Project center.
    vec4 clip0 = mvp * vec4(pos, 1.0);
    vec2 s0 = (clip0.xy / clip0.w) * 0.5 + 0.5; // NDC -> 0..1
    s0 *= viewport.xy;

    // Project the 3 scaled principal axes and accumulate the 2D covariance.
    vec3 axis0 = R[0] * scale.x;
    vec3 axis1 = R[1] * scale.y;
    vec3 axis2 = R[2] * scale.z;
    vec2 d0, d1, d2;
    {
        vec4 c = mvp * vec4(pos + axis0, 1.0);
        d0 = (c.xy / c.w) * 0.5 + 0.5; d0 = d0 * viewport.xy - s0;
    }
    {
        vec4 c = mvp * vec4(pos + axis1, 1.0);
        d1 = (c.xy / c.w) * 0.5 + 0.5; d1 = d1 * viewport.xy - s0;
    }
    {
        vec4 c = mvp * vec4(pos + axis2, 1.0);
        d2 = (c.xy / c.w) * 0.5 + 0.5; d2 = d2 * viewport.xy - s0;
    }
    float a = d0.x*d0.x + d1.x*d1.x + d2.x*d2.x + 0.3;
    float b = d0.x*d0.y + d1.x*d1.y + d2.x*d2.y;
    float c = d0.y*d0.y + d1.y*d1.y + d2.y*d2.y + 0.3;

    // 2x2 eigen-decomposition -> quad half-extents (screen px).
    float mid = 0.5 * (a + c);
    float rad = length(vec2(0.5 * (a - c), b));
    float l1 = mid + rad;
    float l2 = max(mid - rad, 0.1);
    float r1 = 3.0 * sqrt(l1);
    float r2 = 3.0 * sqrt(l2);
    vec2 dir1 = rad > 1e-6 ? normalize(vec2(0.5 * (a - c) + rad, b)) : vec2(1.0, 0.0);
    vec2 dir2 = vec2(-dir1.y, dir1.x);

    // Quad corner (triangle-list via gl_VertexIndex 0..5).
    const vec2 corners[6] = vec2[6](
        vec2(-1.0, -1.0), vec2( 1.0, -1.0), vec2(-1.0,  1.0),
        vec2(-1.0,  1.0), vec2( 1.0, -1.0), vec2( 1.0,  1.0));
    vec2 qc = corners[gl_VertexIndex];
    vec2 offset = dir1 * (qc.x * r1) + dir2 * (qc.y * r2);

    // Screen (px, top-left origin) -> NDC. `s0`/offset are already in the same
    // y-down pixel space as the marker shader (mvp carries the Vulkan Y-down
    // clip correction), so no extra Y flip is applied here.
    vec2 screenPx = s0 + offset;
    vec2 ndc = screenPx / viewport.xy * 2.0 - 1.0;
    gl_Position = vec4(ndc, clip0.z / clip0.w, 1.0);

    // Normalize the surface normal and build a deterministic tangent basis for
    // the per-pixel relief dome (splat.frag perturbs N along (T,B)).
    vec3 N = nrm;
    float nl = length(N);
    N = nl > 1e-6 ? N / nl : vec3(0.0, 0.0, 1.0);
    vec3 T, B;
    {
        vec3 axis = abs(N.z) > 0.9 ? vec3(1.0, 0.0, 0.0) : vec3(0.0, 0.0, 1.0);
        T = cross(axis, N);
        float tl = length(T);
        T = tl > 1e-6 ? T / tl : vec3(1.0, 0.0, 0.0);
        B = cross(N, T);
    }

    outQuad = qc;
    outColor = rgb;
    outNormal = N;
    outTangent = T;
    outBitangent = B;
    outOpacity = op;
    outFalloff = fall;
    outAO = ao;
    outRelief = relief;
}
