#version 450

// Fullscreen contrast overlay: a solid tint (with alpha) drawn over the scene.
// The vertex stage only reads the mvp; the tint lives at offset 64 of the push
// constant block (mat4 mvp + vec4 tint = 80 bytes).

layout(push_constant) uniform PC {
    mat4 mvp;
    vec4 tint;
};

layout(location = 0) out vec4 outFragColor;

void main()
{
    outFragColor = tint;
}