#version 450

// Navigation sphere: a screen-space quad (triangle-list, 6 vertices) that covers
// the sphere's projected bounding box. The fragment stage reconstructs the world
// ray per pixel from the inverse view-projection and solves the ray/sphere
// analytically, discarding outside the silhouette. Push constants are shared with
// the fragment stage (mvp, invViewProj, centerWorld.xyz + radius in .w, tint,
// viewport.xy). The quad is emitted fullscreen; the fragment does the real work.

layout(push_constant) uniform PC {
    mat4 mvp;          // world -> clip (projView)
    mat4 invViewProj;  // clip -> world
    vec4 centerWorld;  // xyz = sphere center (world), w = radius
    vec4 tint;         // rgba
    vec4 viewport;     // xy = viewport size in px
};

layout(location = 0) out vec2 outNdc;

const vec2 corners[6] = vec2[6](
    vec2(-1.0, -1.0), vec2( 1.0, -1.0), vec2(-1.0,  1.0),
    vec2(-1.0,  1.0), vec2( 1.0, -1.0), vec2( 1.0,  1.0)
);

void main()
{
    vec2 c = corners[gl_VertexIndex];
    outNdc = c;
    gl_Position = vec4(c, 0.0, 1.0);
}