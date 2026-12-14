// Splat projection gate (plan "splat_project_gate"). Standalone: no Qt, no Vulkan.
// CPU reference of the shader's finite-difference EWA projection (splat.vert /
// splat_bin.comp): project the center + the 3 scaled principal axes, form the 2D
// covariance, eigen-decompose it, and derive the quad half-extents + tile AABB.
// Asserts the projected center matches a direct mvp*pos, the quad corners fall
// inside the conservative tile AABB, the radii are positive, and the result is
// deterministic. The reference lives in tests/ewa_ref.hpp (shared with the
// shape metrics in tests/splat_cover_gate.cpp); the formula there is kept
// line-for-line with the shader.
//
// Pass criteria (exit 0).

#include "ewa_ref.hpp"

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

using namespace ewaref;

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
