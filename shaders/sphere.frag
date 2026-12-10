#version 450

// Navigation sphere fragment: reconstruct the world-space ray for this pixel from
// the inverse view-projection, intersect the fixed sphere analytically and shade a
// translucent glass shell with a soft rim. Fragments outside the silhouette (or
// behind the near plane) are discarded. gl_FragDepth is written with the sphere
// surface depth so the scene depth buffer (test ON, write OFF) occludes the back
// hemisphere / geometry in front, giving the "glass ball" look.

layout(push_constant) uniform PC {
    mat4 mvp;          // world -> clip (projView)
    mat4 invViewProj;  // clip -> world
    vec4 centerWorld;  // xyz = sphere center (world), w = radius
    vec4 tint;         // rgba
    vec4 viewport;     // xy = viewport size in px
};

layout(location = 0) in vec2 inNdc;

layout(location = 0) out vec4 outFragColor;

void main()
{
    vec3 C = centerWorld.xyz;
    float R = centerWorld.w;

    // Reconstruct a world-space ray through this pixel.
    vec4 pn = invViewProj * vec4(inNdc, 0.0, 1.0);
    vec4 pf = invViewProj * vec4(inNdc, 1.0, 1.0);
    vec3 ro = pn.xyz / pn.w;
    vec3 rf = pf.xyz / pf.w;
    vec3 rd = rf - ro;
    float rlen = length(rd);
    if (rlen < 1e-6)
        discard;
    rd /= rlen;

    // Ray/sphere (nearest positive root; fall back to the far root when inside).
    vec3 oc = ro - C;
    float b = dot(oc, rd);
    float c = dot(oc, oc) - R * R;
    float disc = b * b - c;
    if (disc < 0.0)
        discard;
    float sq = sqrt(disc);
    float t = -b - sq;
    if (t < 0.0)
        t = -b + sq;
    if (t < 0.0)
        discard;

    vec3 P = ro + rd * t;
    vec3 N = normalize(P - C);
    vec3 V = -rd;

    // Soft glass rim: brighter, more opaque at grazing angles.
    float ndv = clamp(abs(dot(N, V)), 0.0, 1.0);
    float rim = pow(1.0 - ndv, 2.5);
    vec3 col = tint.rgb + rim * 0.6;
    float a = clamp(tint.a + rim * 0.35, 0.0, 1.0);

    // Depth of the sphere surface for the (read-only) depth test.
    vec4 clip = mvp * vec4(P, 1.0);
    gl_FragDepth = clamp(clip.z / clip.w, 0.0, 1.0);

    outFragColor = vec4(col, a);
}