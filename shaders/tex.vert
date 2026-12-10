#version 450

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec2 inUV;

layout(location = 0) out vec2 outUV;

layout(push_constant) uniform MVP {
    mat4 mvp;
};

void main()
{
    gl_Position = mvp * vec4(inPos, 1.0);
    outUV = inUV;
}