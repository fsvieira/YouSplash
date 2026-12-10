#version 450

layout(push_constant) uniform PC {
    vec4 color;
    vec2 centerPx;
    vec2 halfSizePx;
    vec2 viewportPx;
};

layout(location = 0) out vec2 local;

void main()
{
    int i = gl_VertexIndex;
    vec2 corner = vec2((i == 1 || i == 3) ? 1.0 : -1.0,
                       (i >= 2) ? 1.0 : -1.0);
    vec2 px = centerPx + corner * halfSizePx;
    vec2 ndc = vec2(px.x / (0.5 * viewportPx.x) - 1.0,
                    px.y / (0.5 * viewportPx.y) - 1.0);
    gl_Position = vec4(ndc, 0.0, 1.0);
    local = corner;
}