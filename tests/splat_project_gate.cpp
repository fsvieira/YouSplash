// Splat projection gate (plan "splat_project_gate"). Standalone: no Qt, no Vulkan.
// CPU reference of the shader's finite-difference EWA projection (splat.vert /
// splat_bin.comp): project the center + the 3 scaled principal axes, form the 2D
// covariance, eigen-decompose it, and derive the quad half-extents + tile AABB.
// Asserts the projected center matches a direct mvp*pos, the quad corners fall
// inside the conservative tile AABB, the radii are positive, and the result is
// deterministic. The formula here is kept line-for-line with the shader.
//
// Pass criteria (exit 0).

#include <cmath>
#include <cstdint>
#include <cstdio>

static int g_fail = 0;
#define CHECK(cond, msg)                                                                           \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            std::printf("FAIL: %s\n", msg);                                                        \
            ++g_fail;                                                                              \
        }                                                                                          \
    } while (0)

// Column-major 4x4 (matches QMatrix4x4::constData()).
struct Mat4 {
    float m[16];
};
static Mat4 mul(const Mat4 &a, const Mat4 &b) {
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
static void xform(const Mat4 &a, const float p[3], float out[4]) {
    for (int row = 0; row < 4; ++row)
        out[row] = a.m[0 * 4 + row] * p[0] + a.m[1 * 4 + row] * p[1] +
                   a.m[2 * 4 + row] * p[2] + a.m[3 * 4 + row];
}

static Mat4 perspective(float fovDeg, float aspect, float nearP, float farP) {
    Mat4 r{};
    const float f = 1.0f / std::tan(fovDeg * 0.5f * 3.14159265358979323846f / 180.0f);
    r.m[0] = f / aspect;
    r.m[5] = f;
    r.m[10] = farP / (nearP - farP);
    r.m[11] = -1.0f;
    r.m[14] = (farP * nearP) / (nearP - farP);
    return r;
}
static Mat4 translate(float x, float y, float z) {
    Mat4 r{};
    r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f;
    r.m[12] = x; r.m[13] = y; r.m[14] = z;
    return r;
}

// Rotation matrix (row-major 3x3) from unit quaternion (x,y,z,w) — mirrors the shader.
static void quatMat3(const float q[4], float R[9]) {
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
static Projected projectRef(const Mat4 &mvp, const float pos[3], const float scale[3],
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

int main() {
    std::printf("--- EWA projection: center / radii / tile AABB ---\n");
    const float viewport[2] = { 1024.0f, 768.0f };
    const int tileSize = 32;
    const int tilesX = int(std::ceil(viewport[0] / tileSize));
    const int tilesY = int(std::ceil(viewport[1] / tileSize));
    const Mat4 mvp = mul(perspective(45.0f, viewport[0] / viewport[1], 0.1f, 100.0f),
                         translate(0.0f, 0.0f, -3.0f));

    const float pos[3] = { 0.2f, -0.1f, 0.0f };
    const float scale[3] = { 0.05f, 0.03f, 0.02f };
    const float quat[4] = { 0.1f, 0.2f, 0.3f, 0.9f };

    const Projected p = projectRef(mvp, pos, scale, quat, viewport, tileSize, tilesX, tilesY);

    // Center matches a direct mvp*pos.
    float clip0[4];
    xform(mvp, pos, clip0);
    const float sx = ((clip0[0] / clip0[3]) * 0.5f + 0.5f) * viewport[0];
    const float sy = ((clip0[1] / clip0[3]) * 0.5f + 0.5f) * viewport[1];
    CHECK(std::fabs(p.s0[0] - sx) < 1e-4f && std::fabs(p.s0[1] - sy) < 1e-4f,
          "proj: center matches direct mvp*pos");

    // Radii positive and finite.
    CHECK(p.r1 > 0.0f && p.r2 > 0.0f, "proj: radii positive");
    CHECK(std::isfinite(p.r1) && std::isfinite(p.r2), "proj: radii finite");

    // The 4 quad corners lie inside the conservative tile AABB (px).
    bool inside = true;
    for (int i = 0; i < 4; ++i) {
        const float qx = (i & 1) ? 1.0f : -1.0f;
        const float qy = (i & 2) ? 1.0f : -1.0f;
        const float px = p.s0[0] + p.dir1[0] * (qx * p.r1) + p.dir2[0] * (qy * p.r2);
        const float py = p.s0[1] + p.dir1[1] * (qx * p.r1) + p.dir2[1] * (qy * p.r2);
        if (px < p.x0 * tileSize || px > (p.x1 + 1) * tileSize) inside = false;
        if (py < p.y0 * tileSize || py > (p.y1 + 1) * tileSize) inside = false;
    }
    CHECK(inside, "proj: quad corners inside the tile AABB");

    // The center tile is within the AABB.
    const int ctx = int(p.s0[0] / tileSize);
    const int cty = int(p.s0[1] / tileSize);
    CHECK(ctx >= p.x0 && ctx <= p.x1 && cty >= p.y0 && cty <= p.y1,
          "proj: center tile within AABB");

    // Determinism.
    const Projected q = projectRef(mvp, pos, scale, quat, viewport, tileSize, tilesX, tilesY);
    CHECK(p.s0[0] == q.s0[0] && p.r1 == q.r1 && p.x1 == q.x1, "proj: deterministic");

    if (g_fail == 0) {
        std::printf("splat_project_gate: PASS\n");
        return 0;
    }
    std::printf("splat_project_gate: %d FAILURE(S)\n", g_fail);
    return 1;
}