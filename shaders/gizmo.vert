#version 450

// Orientation gizmo: a center disk, 3 colored axis lines and a filled handle at
// each axis tip, all in device-pixel space. Everything is driven by push
// constants. Primitive id = gl_VertexIndex / 6:
//   0        -> center disk
//   1,2,3    -> axis lines (X,Y,Z)
//   4,5,6    -> tip handles (X,Y,Z)
// center.w carries the hovered element id (0 none, 1 center, 2..4 axis).

layout(push_constant) uniform PC {
    vec4 center;    // xy = center px, w = hover id
    vec4 viewport;  // xy = viewport size in px
    vec4 tip[3];    // xy = axis tip px
    vec4 color[3];  // rgba
};

layout(location = 0) out vec4 outColor;

const vec2 corners[6] = vec2[6](
    vec2(-1.0, -1.0), vec2( 1.0, -1.0), vec2(-1.0,  1.0),
    vec2( 1.0, -1.0), vec2( 1.0,  1.0), vec2(-1.0,  1.0)
);

vec4 toNdc(vec2 px)
{
    vec2 ndc = vec2(px.x / (0.5 * viewport.x) - 1.0,
                    px.y / (0.5 * viewport.y) - 1.0);
    return vec4(ndc, 0.0, 1.0);
}

void main()
{
    const int id     = gl_VertexIndex / 6;
    const int corner = gl_VertexIndex % 6;
    const vec2 c = corners[corner];
    const int hover = int(center.w + 0.5);

    // Center disk.
    if (id == 0) {
        vec4 col = hover == 1 ? vec4(1.0, 1.0, 1.0, 1.0)
                              : vec4(0.85, 0.85, 0.85, 1.0);
        gl_Position = toNdc(center.xy + c * 5.0);
        outColor = col;
        return;
    }

    // Axis line.
    if (id <= 3) {
        const int ai = id - 1;
        vec4 col = color[ai];
        if (hover == ai + 2) col = mix(col, vec4(1.0), 0.6);
        else col = col * 0.8;

        vec2 dir = tip[ai].xy - center.xy;
        float len = length(dir);
        dir = len > 0.001 ? dir / len : vec2(1.0, 0.0);
        vec2 nrm = vec2(-dir.y, dir.x) * 2.0;
        vec2 p0 = center.xy + nrm;
        vec2 p1 = center.xy - nrm;
        vec2 p2 = tip[ai].xy + nrm;
        vec2 p3 = tip[ai].xy - nrm;

        vec2 px;
        if (corner == 0)      px = p0;
        else if (corner == 1) px = p1;
        else if (corner == 2) px = p2;
        else if (corner == 3) px = p1;
        else if (corner == 4) px = p3;
        else                  px = p2;

        gl_Position = toNdc(px);
        outColor = col;
        return;
    }

    // Tip handle disk.
    const int ai = id - 4;
    vec4 col = color[ai];
    if (hover == ai + 2) col = mix(col, vec4(1.0), 0.6);
    gl_Position = toNdc(tip[ai].xy + c * 8.0);
    outColor = col;
}