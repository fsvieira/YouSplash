// Splat SDF-oracle gate (plan "SDF Oracle for normals/AO of splats").
// Standalone: no Qt, no Vulkan. Validates the Qt-free oracle in
// src/splat_oracle.hpp (splatoracle::sample) against small hand-built SdfVolumes:
//   (a) a point on a sphere surface -> sample true and n ~= radial (outward);
//   (b) a point far off the surface -> sample false (caller keeps its fallback);
//   (c) AO ~= 1 on an open flat surface;
//   (d) AO < 1 inside a concave corner;
//   (e) determinism (same volume + point -> identical n/ao).
//
// Pass criteria (exit 0).

#include "splat_oracle.hpp"

#include <cmath>
#include <cstdio>

static int g_fail = 0;
#define CHECK(cond, msg)                                                                           \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            std::printf("FAIL: %s\n", msg);                                                        \
            ++g_fail;                                                                              \
        }                                                                                          \
    } while (0)

// Solid ball of radius R centred at the world origin, with a distance halo.
static void fillSphere(SdfVolume &v, float R) {
    const float vs = v.voxelSize();
    const float kE = sdfcfg::kEmpty;
    const int N = int(std::ceil((R + kE) / vs)) + 1;
    for (int x = -N; x <= N; ++x)
        for (int y = -N; y <= N; ++y)
            for (int z = -N; z <= N; ++z) {
                const sdf::Vec c = v.voxelCenter(x, y, z);
                const float d = sdf::length(c) - R;
                if (d <= kE)
                    v.setVoxel(x, y, z, d, 0xFFFFFFFFu);
            }
}

// Solid half-space z <= 0 (open flat surface at z = 0), with a halo.
static void fillFlat(SdfVolume &v) {
    const float vs = v.voxelSize();
    const float kE = sdfcfg::kEmpty;
    const int Nz = int(std::ceil(kE / vs)) + 1;
    const int Nh = 16;
    for (int x = -Nh; x <= Nh; ++x)
        for (int y = -Nh; y <= Nh; ++y)
            for (int z = -Nz; z <= Nz; ++z) {
                const sdf::Vec c = v.voxelCenter(x, y, z);
                if (c.z <= kE)
                    v.setVoxel(x, y, z, c.z, 0xFFFFFFFFu);
            }
}

// Concave corner: union of two half-spaces {x<=0} U {z<=0}; empty quadrant is
// x>0 AND z>0. SDF = min(x, z).
static void fillCorner(SdfVolume &v) {
    const float vs = v.voxelSize();
    const float kE = sdfcfg::kEmpty;
    const int N = int(std::ceil(kE / vs)) + 2;
    const int Nh = 16;
    for (int x = -Nh; x <= Nh; ++x)
        for (int y = -Nh; y <= Nh; ++y)
            for (int z = -N; z <= N; ++z) {
                const sdf::Vec c = v.voxelCenter(x, y, z);
                const float d = std::min(c.x, c.z);
                if (d <= kE)
                    v.setVoxel(x, y, z, d, 0xFFFFFFFFu);
            }
}

// Solid box [-h,h]^3 (SDF = max(|x|,|y|,|z|) - h), with a halo. Interior points
// near a face must read that face's normal (the no-band oracle used inside mass).
static void fillBox(SdfVolume &v, float h) {
    const float vs = v.voxelSize();
    const float kE = sdfcfg::kEmpty;
    const int N = int(std::ceil((h + kE) / vs)) + 1;
    for (int x = -N; x <= N; ++x)
        for (int y = -N; y <= N; ++y)
            for (int z = -N; z <= N; ++z) {
                const sdf::Vec c = v.voxelCenter(x, y, z);
                const float d = std::max(std::fabs(c.x), std::max(std::fabs(c.y), std::fabs(c.z))) - h;
                if (d <= kE)
                    v.setVoxel(x, y, z, d, 0xFFFFFFFFu);
            }
}

// (a)+(b)+(e) sphere.
static void testSphere() {
    std::printf("--- sphere: on-surface radial normal; far -> false; deterministic ---\n");
    SdfVolume v;
    const float R = 0.02f;
    fillSphere(v, R);

    const sdf::Vec p{R, 0.0f, 0.0f}; // on the +X surface
    sdf::Vec n; float ao = 0.0f;
    const bool ok = splatoracle::sample(v, p, n, ao);
    CHECK(ok, "sphere: on-surface sample returns true");
    // Outward normal at (R,0,0) is +X (small tangential terms are the expected
    // trilinear artifact of the origin lying on a voxel corner).
    CHECK(n.x > 0.95f && std::sqrt(n.y * n.y + n.z * n.z) < 0.15f,
          "sphere: normal is radial (+X)");
    CHECK(std::fabs(sdf::length(n) - 1.0f) < 1e-4f, "sphere: normal is unit");
    CHECK(ao >= splatcfg::kSdfAoMin - 1e-6f && ao <= 1.0f + 1e-6f, "sphere: ao in [kSdfAoMin,1]");

    // A point well outside the band -> false (fallback kept).
    const sdf::Vec far{R + 0.1f, 0.0f, 0.0f};
    sdf::Vec n2; float ao2 = 123.0f;
    const bool ok2 = splatoracle::sample(v, far, n2, ao2);
    CHECK(!ok2, "sphere: far point returns false");
    CHECK(ao2 == 123.0f, "sphere: far point leaves ao untouched");

    // Determinism.
    sdf::Vec n3; float ao3 = 0.0f;
    splatoracle::sample(v, p, n3, ao3);
    CHECK(n.x == n3.x && n.y == n3.y && n.z == n3.z && ao == ao3,
          "sphere: deterministic (same n/ao)");
}

// (c) flat surface AO ~ 1.
static void testFlatAO() {
    std::printf("--- flat: open surface -> AO ~ 1 ---\n");
    SdfVolume v;
    fillFlat(v);
    const sdf::Vec p{0.0f, 0.0f, 0.0f};
    sdf::Vec n; float ao = 0.0f;
    const bool ok = splatoracle::sample(v, p, n, ao);
    CHECK(ok, "flat: on-surface sample returns true");
    CHECK(n.z > 0.99f, "flat: normal is +Z");
    CHECK(ao > 0.99f, "flat: open surface AO ~ 1");
}

// (d) concave corner AO < 1.
static void testCornerAO() {
    std::printf("--- concave corner: AO < 1 ---\n");
    SdfVolume v;
    fillCorner(v);
    const sdf::Vec p{0.001f, 0.0f, 0.003f}; // in the empty quadrant near the corner
    sdf::Vec n; float ao = 1.0f;
    const bool ok = splatoracle::sample(v, p, n, ao);
    CHECK(ok, "corner: near-surface sample returns true");
    CHECK(ao < 0.995f, "corner: concave AO < 1");
}

// (f) INTERIOR point of a box: nearest-face normal (cube regression). The oracle
// has NO band cutoff, so a deep-interior splat adopts the normal of the nearest
// face (front +Z vs side +X/-Y). This is what makes a filled box show distinct
// shaded faces instead of one flat tone.
static void testBoxInterior() {
    std::printf("--- box interior: nearest-face normal (+Z / +X / -Y) ---\n");
    SdfVolume v;
    const float h = 0.02f;
    fillBox(v, h);
    const float t = 0.016f; // 0.004 from the face (interior, > gradEps from the face)

    {
        const sdf::Vec p{0.0f, 0.0f, t}; // nearest face = +Z
        sdf::Vec n; float ao = 0.0f;
        const bool ok = splatoracle::sample(v, p, n, ao);
        CHECK(ok, "box interior (+Z): sample returns true");
        CHECK(n.z > 0.9f && std::fabs(n.x) < 0.25f && std::fabs(n.y) < 0.25f,
              "box interior (+Z): normal is +Z");
    }
    {
        const sdf::Vec p{t, 0.0f, 0.0f}; // nearest face = +X
        sdf::Vec n; float ao = 0.0f;
        const bool ok = splatoracle::sample(v, p, n, ao);
        CHECK(ok, "box interior (+X): sample returns true");
        CHECK(n.x > 0.9f && std::fabs(n.y) < 0.25f && std::fabs(n.z) < 0.25f,
              "box interior (+X): normal is +X");
    }
    {
        const sdf::Vec p{0.0f, -t, 0.0f}; // nearest face = -Y
        sdf::Vec n; float ao = 0.0f;
        const bool ok = splatoracle::sample(v, p, n, ao);
        CHECK(ok, "box interior (-Y): sample returns true");
        CHECK(n.y < -0.9f && std::fabs(n.x) < 0.25f && std::fabs(n.z) < 0.25f,
              "box interior (-Y): normal is -Y");
    }
}

int main() {
    testSphere();
    testFlatAO();
    testCornerAO();
    testBoxInterior();

    if (g_fail == 0) {
        std::printf("splat_sdf_oracle_gate: PASS\n");
        return 0;
    }
    std::printf("splat_sdf_oracle_gate: %d FAILURE(S)\n", g_fail);
    return 1;
}