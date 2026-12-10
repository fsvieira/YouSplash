#version 450

layout(push_constant) uniform PC {
    vec4 color;
    vec2 centerPx;
    vec2 halfSizePx;
    vec2 viewportPx;
};

layout(location = 0) in vec2 local;

layout(location = 0) out vec4 outFragColor;

void main()
{
    if (length(local) > 1.0)
        discard;
    outFragColor = color;
}