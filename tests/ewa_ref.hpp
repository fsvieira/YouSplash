#pragma once

// Shared CPU reference of the shader's finite-difference EWA projection
// (splat.vert / splat_bin.comp): project the center + the 3 scaled principal
// axes, form the 2D covariance, eigen-decompose it, and derive the quad
// half-extents + tile AABB. Extracted line-for-line from
// tests/splat_project_gate.cpp (which now includes this header) so the shape
// gate can project the same cloud in orbit views without a copy-paste fork.
// No shader change: the formula here is kept line-for-line with the shader.

#include <algorithm>
#include <cmath>

namespace ewaref {

// Column-major 4x4 (matches QMatrix4x4::constData()).
struct Mat4 {
    float m[16];
};

inline Mat4 mul(const Mat4 &a, const Mat4 &b) {
    Mat4 r{};
    for (int c = 0; c < 4; ++c)
        for (int row = 0; row < 4; ++row) {
            float s = 0.0f;
            for (int k = 0; k < 4; ++k)
                s += a.m[k * 4 + row] * b.m[c * 4 + k];
            r.m[c * 4 + row] = s;
        }
    return r;
}

inline void xform(const Mat4 &a, const float p[3], float out[4]) {
    for (int row = 0; row < 4; ++row)
        out[row] = a.m[0 * 4 + row] * p[0] + a.m[1 * 4 + row] * p[1] +
                   a.m[2 * 4 + row] * p[2] + a.m[3 * 4 + row];
}

inline Mat4 perspective(float fovDeg, float aspect, float nearP, float farP) {
    Mat4 r{};
    const float f = 1.0f / std::tan(fovDeg * 0.5f * 3.14159265358979323846f / 180.0f);
    r.m[0] = f / aspect;
    r.m[5] = f;
    r.m[10] = farP / (nearP - farP);
    r.m[11] = -1.0f;
    r.m[14] = (farP * nearP) / (nearP - farP);
    return r;
}

inline Mat4 translate(float x, float y, float z) {
    Mat4 r{};
    r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f;
    r.m[12] = x; r.m[13] = y; r.m[14] = z;
    return r;
}

// Rotation matrix (row-major 3x3) from unit quaternion (x,y,z,w) — mirrors the shader.
inline void quatMat3(const float q[4], float R[9]) {
    const float n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    const float x = q[0] / n, y = q[1] / n, z = q[2] / n, w = q[3] / n;
    R[0] = 1 - 2 * (y * y + z * z); R[1] = 2 * (x * y - z * w); R[2] = 2 * (x * z + y * w);
    R[3] = 2 * (x * y + z * w); R[4] = 1 - 2 * (x * x + z * z); R[5] = 2 * (y * z - x * w);
    R[6] = 2 * (x * z - y * w); R[7] = 2 * (y * z + x * w); R[8] = 1 - 2 * (x * x + y * y);
}

struct Projected {
    float s0[2];     // screen center (px)
    float r1, r2;    // quad half-extents (px)
    float dir1[2], dir2[2];
    int x0, y0, x1, y1; // tile AABB
};

// Line-for-line mirror of splat.vert / splat_bin.comp.
inline Projected projectRef(const Mat4 &mvp, const float pos[3], const float scale[3],
                            const float quat[4], const float viewport[2], int tileSize,
                            int tilesX, int tilesY) {
    Projected o{};
    float clip0[4];
    xform(mvp, pos, clip0);
    o.s0[0] = (clip0[0] / clip0[3]) * 0.5f + 0.5f;
    o.s0[1] = (clip0[1] / clip0[3]) * 0.5f + 0.5f;
    o.s0[0] *= viewport[0];
    o.s0[1] *= viewport[1];

    float R[9];
    quatMat3(quat, R);
    float axis[3][3] = { { R[0] * scale[0], R[1] * scale[0], R[2] * scale[0] },
                         { R[3] * scale[1], R[4] * scale[1], R[5] * scale[1] },
                         { R[6] * scale[2], R[7] * scale[2], R[8] * scale[2] } };
    float d[3][2];
    for (int k = 0; k < 3; ++k) {
        float p[3] = { pos[0] + axis[k][0], pos[1] + axis[k][1], pos[2] + axis[k][2] };
        float c[4];
        xform(mvp, p, c);
        d[k][0] = ((c[0] / c[3]) * 0.5f + 0.5f) * viewport[0] - o.s0[0];
        d[k][1] = ((c[1] / c[3]) * 0.5f + 0.5f) * viewport[1] - o.s0[1];
    }
    const float a = d[0][0] * d[0][0] + d[1][0] * d[1][0] + d[2][0] * d[2][0] + 0.3f;
    const float b = d[0][0] * d[0][1] + d[1][0] * d[1][1] + d[2][0] * d[2][1];
    const float c = d[0][1] * d[0][1] + d[1][1] * d[1][1] + d[2][1] * d[2][1] + 0.3f;
    const float mid = 0.5f * (a + c);
    const float rad = std::sqrt(0.5f * (a - c) * 0.5f * (a - c) + b * b);
    const float l1 = mid + rad;
    const float l2 = std::max(mid - rad, 0.1f);
    o.r1 = 3.0f * std::sqrt(l1);
    o.r2 = 3.0f * std::sqrt(l2);
    if (rad > 1e-6f) {
        const float dl = std::sqrt((0.5f * (a - c) + rad) * (0.5f * (a - c) + rad) + b * b);
        o.dir1[0] = (0.5f * (a - c) + rad) / dl;
        o.dir1[1] = b / dl;
    } else {
        o.dir1[0] = 1.0f; o.dir1[1] = 0.0f;
    }
    o.dir2[0] = -o.dir1[1];
    o.dir2[1] = o.dir1[0];

    // Conservative tile AABB (bin shader): max scale axis extent + 1 px.
    const float maxScale = std::max(scale[0], std::max(scale[1], scale[2]));
    float pa[3] = { pos[0] + R[0] * (3.0f * maxScale), pos[1] + R[3] * (3.0f * maxScale),
                    pos[2] + R[6] * (3.0f * maxScale) };
    float cc[4];
    xform(mvp, pa, cc);
    const float rpx = std::sqrt((((cc[0] / cc[3]) * 0.5f + 0.5f) * viewport[0] - o.s0[0]) *
                                    (((cc[0] / cc[3]) * 0.5f + 0.5f) * viewport[0] - o.s0[0]) +
                                (((cc[1] / cc[3]) * 0.5f + 0.5f) * viewport[1] - o.s0[1]) *
                                    (((cc[1] / cc[3]) * 0.5f + 0.5f) * viewport[1] - o.s0[1])) +
                      1.0f;
    o.x0 = std::max(0, int(std::floor((o.s0[0] - rpx) / tileSize)));
    o.y0 = std::max(0, int(std::floor((o.s0[1] - rpx) / tileSize)));
    o.x1 = std::min(tilesX - 1, int(std::floor((o.s0[0] + rpx) / tileSize)));
    o.y1 = std::min(tilesY - 1, int(std::floor((o.s0[1] + rpx) / tileSize)));
    return o;
}

} // namespace ewaref
