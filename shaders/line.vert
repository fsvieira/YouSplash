#version 450

// Screen-space colored line list: vertex = device-pixel position (Y-down) + RGBA
// color. The push constant carries only the viewport, so the vertex stage maps
// px -> NDC exactly like the orientation gizmo (gizmo.vert). Used for the
// selection bbox wireframe and the transform gizmo (lines/rings/boxes).

layout(location = 0) in vec2 inPosPx;
layout(location = 1) in vec4 inColor;

layout(push_constant) uniform PC {
    vec4 viewport; // xy = viewport size in px
};

layout(location = 0) out vec4 outColor;

void main()
{
    vec2 ndc = vec2(inPosPx.x / (0.5 * viewport.x) - 1.0,
                    inPosPx.y / (0.5 * viewport.y) - 1.0);
    gl_Position = vec4(ndc, 0.0, 1.0);
    outColor = inColor;
}
