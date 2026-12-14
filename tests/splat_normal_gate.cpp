// Splat normal gate (plan "Iluminação no modo Splats"). Standalone: no Qt, no
// Vulkan. Validates the Qt-free normal helpers in src/splat.hpp:
//   (a) splatHemisphereNormal -> unit normals, deterministic, inside the
//       hemisphere around the view normal (kept as a utility; the live free-spray
//       path now uses the plain view normal);
//   (b) splatSheetNormal -> reproduces a sheet gradient, and a flat sheet gives
//       exactly planeN (kept as a utility; the live cola path uses the PCA mean
//       plane via splatLocalFrame, covered by splat_frame_gate);
//   (c) combineSplats keeps the merged normal unit and deterministic.
//
// Pass criteria (exit 0).

#include "splat.hpp"
#include "splat_smooth.hpp"
#include "spray.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <vector>

static int g_fail = 0;
#define CHECK(cond, msg)                                                                           \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            std::printf("FAIL: %s\n", msg);                                                        \
            ++g_fail;                                                                              \
        }                                                                                          \
    } while (0)

static float len3(const float v[3]) { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }
static float dot3(const float a[3], const float b[3]) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static Splat mkSplat(float px, float py, float pz, float op, const float n[3]) {
    Splat s{};
    s.pos[0] = px; s.pos[1] = py; s.pos[2] = pz;
    s.scale[0] = s.scale[1] = s.scale[2] = 0.01f;
    s.quat[0] = s.quat[1] = s.quat[2] = 0.0f; s.quat[3] = 1.0f;
    s.rgb[0] = s.rgb[1] = s.rgb[2] = 1.0f;
    s.opacity = op;
    s.falloff = splatcfg::kEdgeSoftMin;
    s.normal[0] = n[0]; s.normal[1] = n[1]; s.normal[2] = n[2];
    return s;
}

// (a) Free-spray hemisphere normals.
static void testSprayHemisphere() {
    std::printf("--- spray: unit, deterministic, inside the view hemisphere ---\n");
    const float n[3] = { 0.0f, 0.0f, 1.0f };
    const int nonce = 12345;
    for (int s = 0; s < 64; ++s) {
        const float h1 = sprayHash01(nonce + s * 131 + 4, s * 57 + 9);
        const float h2 = sprayHash01(nonce + s * 131 + 9, s * 57 + 9);
        float a[3], b[3];
        splatHemisphereNormal(n, h1, h2, a);
        splatHemisphereNormal(n, h1, h2, b);
        CHECK(std::fabs(len3(a) - 1.0f) < 1e-4f, "spray: normal is unit");
        CHECK(a[0] == b[0] && a[1] == b[1] && a[2] == b[2], "spray: deterministic per seed");
        // Hemisphere around +Z: the z component is >= 0.
        CHECK(a[2] >= -1e-4f, "spray: normal in the +n hemisphere");
    }
    // A tilted view normal still yields normals in its hemisphere.
    const float nt[3] = { 0.6f, 0.0f, 0.8f };
    for (int s = 0; s < 16; ++s) {
        const float h1 = sprayHash01(nonce + s * 131 + 4, s * 57 + 9);
        const float h2 = sprayHash01(nonce + s * 131 + 9, s * 57 + 9);
        float a[3];
        splatHemisphereNormal(nt, h1, h2, a);
        CHECK(dot3(a, nt) >= -1e-4f, "spray: tilted hemisphere contains the normal");
    }
    // Different seeds -> (generally) different normals (hash reshuffles).
    float a[3], b[3];
    splatHemisphereNormal(n, sprayHash01(nonce + 4, 9), sprayHash01(nonce + 9, 9), a);
    splatHemisphereNormal(n, sprayHash01(nonce + 131 + 4, 57 + 9), sprayHash01(nonce + 131 + 9, 57 + 9), b);
    CHECK(!(a[0] == b[0] && a[1] == b[1] && a[2] == b[2]), "spray: different seed -> different normal");
}

// (b) Cola sheet-gradient normal.
static void testColaSheet() {
    std::printf("--- cola: sheet gradient normal; flat sheet -> planeN ---\n");
    // Flat sheet (no contacts): zero gradient -> exactly planeN.
    const float planeN[3] = { 0.0f, 0.0f, 1.0f };
    const float tx[3] = { 1.0f, 0.0f, 0.0f }; // screen +x tangent (model)
    const float ty[3] = { 0.0f, 1.0f, 0.0f }; // screen +y tangent (model)
    float n0[3];
    splatSheetNormal(0.0f, 0.0f, planeN, tx, ty, n0);
    CHECK(std::fabs(n0[0]) < 1e-6f && std::fabs(n0[1]) < 1e-6f && std::fabs(n0[2] - 1.0f) < 1e-6f,
          "cola: flat sheet -> planeN");

    // Tilted sheet: z = a*x + b*y -> normal ∝ (-a, -b, 1) (unit, toward planeN).
    const float a = 0.4f, b = -0.3f;
    const float dsdx = a, dsdy = b; // dz/dx, dz/dy per px (tx,ty are unit per px)
    float n1[3];
    splatSheetNormal(dsdx, dsdy, planeN, tx, ty, n1);
    const float expect[3] = { -a, -b, 1.0f };
    const float el = len3(expect);
    CHECK(std::fabs(n1[0] - expect[0] / el) < 1e-4f && std::fabs(n1[1] - expect[1] / el) < 1e-4f &&
              std::fabs(n1[2] - expect[2] / el) < 1e-4f,
          "cola: tilted sheet matches the analytic gradient normal");
    CHECK(std::fabs(len3(n1) - 1.0f) < 1e-4f, "cola: sheet normal is unit");

    // Normal is oriented toward planeN (never flips to the back side).
    const float steep[3] = { 0.0f, 0.0f, -1.0f };
    float n2[3];
    splatSheetNormal(2.0f, 2.0f, steep, tx, ty, n2);
    CHECK(dot3(n2, steep) >= 0.0f, "cola: normal oriented toward planeN");
}

// (c) combineSplats keeps a unit, deterministic normal.
static void testCombineNormal() {
    std::printf("--- combineSplats: merged normal is unit + deterministic ---\n");
    const float nA[3] = { 0.0f, 0.0f, 1.0f };
    const float nB[3] = { 1.0f, 0.0f, 0.0f };
    Splat a = mkSplat(-0.02f, 0.0f, 0.0f, 1.0f, nA);
    Splat b = mkSplat(0.02f, 0.0f, 0.0f, 1.0f, nB);
    Splat arr[2] = { a, b };
    const Splat m1 = combineSplats(arr, 2);
    const Splat m2 = combineSplats(arr, 2);
    CHECK(std::fabs(len3(m1.normal) - 1.0f) < 1e-4f, "combine: merged normal is unit");
    CHECK(m1.normal[0] == m2.normal[0] && m1.normal[1] == m2.normal[1] &&
              m1.normal[2] == m2.normal[2],
          "combine: normal is deterministic");
    // Equal weights of +Z and +X -> the (normalized) diagonal.
    const float diag = 1.0f / std::sqrt(2.0f);
    CHECK(std::fabs(m1.normal[0] - diag) < 1e-3f && std::fabs(m1.normal[2] - diag) < 1e-3f,
          "combine: normal is the weighted mean");

    // Single splat -> its own normal (identity).
    const Splat one = combineSplats(&a, 1);
    CHECK(std::fabs(one.normal[0]) < 1e-6f && std::fabs(one.normal[1]) < 1e-6f &&
              std::fabs(one.normal[2] - 1.0f) < 1e-6f,
          "combine: single splat keeps its normal");
}

// (d) quatFromZTo: the quaternion rotates +Z onto the target normal.
static void testQuatFromZTo() {
    std::printf("--- quatFromZTo: maps +Z onto the normal, unit + deterministic ---\n");
    const float normals[][3] = {
        {0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, -1.0f}, {1.0f, 0.0f, 0.0f},
        {0.0f, 1.0f, 0.0f}, {0.0f, -1.0f, 0.0f}, {0.6f, 0.0f, 0.8f},
        {-0.5f, 0.5f, 0.7071f},
    };
    for (const auto &n : normals) {
        float q[4], q2[4];
        quatFromZTo(n, q);
        quatFromZTo(n, q2);
        CHECK(q[0] == q2[0] && q[1] == q2[1] && q[2] == q2[2] && q[3] == q2[3],
              "quatFromZTo: deterministic");
        const float ql = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
        CHECK(std::fabs(ql - 1.0f) < 1e-4f, "quatFromZTo: unit");
        // R * (0,0,1) must equal the (unit) normal.
        float R[9];
        splatQuatToMat3(q, R);
        const float z[3] = { R[2], R[5], R[8] };
        const float nl = len3(n) > 1e-9f ? len3(n) : 1.0f;
        CHECK(std::fabs(z[0] - n[0] / nl) < 1e-4f && std::fabs(z[1] - n[1] / nl) < 1e-4f &&
                  std::fabs(z[2] - n[2] / nl) < 1e-4f,
              "quatFromZTo: rotates +Z onto n");
    }
}

// (e) splatTangentBasis: orthonormal (t, b) around n, b = n x t.
static void testTangentBasis() {
    std::printf("--- splatTangentBasis: t n-orthogonal, b = n x t ---\n");
    const float normals[][3] = {
        {0.0f, 0.0f, 1.0f}, {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f},
        {0.5f, 0.5f, 0.7071f},
    };
    for (const auto &n : normals) {
        // normalize n (the helper assumes a unit normal).
        const float nl = len3(n);
        const float u[3] = { n[0] / nl, n[1] / nl, n[2] / nl };
        float t[3], b[3];
        splatTangentBasis(u, t, b);
        CHECK(std::fabs(len3(t) - 1.0f) < 1e-4f, "tangent: |t| = 1");
        CHECK(std::fabs(len3(b) - 1.0f) < 1e-4f, "tangent: |b| = 1");
        CHECK(std::fabs(dot3(t, u)) < 1e-4f, "tangent: t orthogonal to n");
        CHECK(std::fabs(dot3(b, u)) < 1e-4f, "tangent: b orthogonal to n");
        // b = n x t.
        const float cx = u[1] * t[2] - u[2] * t[1];
        const float cy = u[2] * t[0] - u[0] * t[2];
        const float cz = u[0] * t[1] - u[1] * t[0];
        CHECK(std::fabs(b[0] - cx) < 1e-4f && std::fabs(b[1] - cy) < 1e-4f &&
                  std::fabs(b[2] - cz) < 1e-4f,
              "tangent: b = n x t");
    }
}

// (f) Per-dab relief dome (the splat.frag normal formula): at the disk centre the
// pixel normal equals the surface normal; at the rim it tilts along (t,b) and
// stays unit.
static void testReliefDome() {
    std::printf("--- relief dome: centre = N, rim tilts, unit ---\n");
    const float N[3] = { 0.0f, 0.0f, 1.0f };
    float t[3], b[3];
    splatTangentBasis(N, t, b);
    const float relief = 0.25f;
    auto pixelNormal = [&](float qx, float qy) {
        float n[3] = { N[0] + (t[0] * qx + b[0] * qy) * relief,
                       N[1] + (t[1] * qx + b[1] * qy) * relief,
                       N[2] + (t[2] * qx + b[2] * qy) * relief };
        const float l = len3(n);
        n[0] /= l; n[1] /= l; n[2] /= l;
        return std::array<float, 3>{ n[0], n[1], n[2] };
    };
    const auto c = pixelNormal(0.0f, 0.0f);
    CHECK(std::fabs(c[0] - N[0]) < 1e-5f && std::fabs(c[1] - N[1]) < 1e-5f &&
              std::fabs(c[2] - N[2]) < 1e-5f,
          "dome: centre normal = N");
    const auto r = pixelNormal(1.0f, 0.0f);
    CHECK(std::fabs(len3(r.data()) - 1.0f) < 1e-5f, "dome: rim normal is unit");
    CHECK(dot3(r.data(), N) < 1.0f - 1e-3f, "dome: rim normal tilts off N");
}

// (g) Neighbor-PCA normal estimation (planeConf + blendSplatNormal): a tilted
// plane cloud estimates the analytic normal smoothly, a sphere shell estimates
// radial normals, an isotropic ball yields ~zero confidence, and the blend
// interpolates continuously toward the fallback.
static float angleDeg(const float a[3], const float b[3]) {
    const float d = std::max(-1.0f, std::min(1.0f, std::fabs(dot3(a, b)) / (len3(a) * len3(b))));
    return std::acos(d) * 57.29577951308232f;
}

static void testNeighborNormal() {
    std::printf("--- neighbor PCA: plane, continuity, sphere, isotropic, blend ---\n");
    const float fallback[3] = { 0.0f, 0.0f, 1.0f };

    // Tilted plane z = 0.3x - 0.2y, jittered positions on a lattice.
    {
        std::vector<float> pts;
        const float step = 0.05f;
        for (int iy = -10; iy <= 10; ++iy) {
            for (int ix = -10; ix <= 10; ++ix) {
                const float x = float(ix) * step, y = float(iy) * step;
                const float j = 0.001f * std::sin(float(ix * 37 + iy * 91));
                pts.push_back(x);
                pts.push_back(y);
                pts.push_back(0.3f * x - 0.2f * y + j);
            }
        }
        splatsmooth::NeighborGrid grid;
        grid.build(pts.data(), int(pts.size() / 3), 0.15f);
        const float an[3] = { -0.3f, 0.2f, 1.0f };
        const float anL = len3(an);
        const float analytic[3] = { an[0] / anL, an[1] / anL, an[2] / anL };

        std::vector<std::array<float, 3>> est; // estimates along a row (continuity)
        for (int ix = -6; ix <= 6; ++ix) {
            const float x = float(ix) * step;
            const float p[3] = { x, 0.0f, 0.3f * x };
            float nrm[3], conf = -1.0f;
            int nn = 0;
            CHECK(grid.planeConf(p, nrm, conf, nn), "neighbor: plane query succeeds");
            CHECK(nn >= splatcfg::kNormalFullNeighborCount, "neighbor: dense plane has neighbors");
            CHECK(angleDeg(nrm, analytic) < 5.0f, "neighbor: plane normal within 5 deg");
            CHECK(conf > 0.8f, "neighbor: plane confidence > 0.8");
            CHECK(std::fabs(len3(nrm) - 1.0f) < 1e-4f, "neighbor: plane normal is unit");
            // Determinism: identical inputs -> identical outputs.
            float nrm2[3], conf2 = -1.0f;
            int nn2 = 0;
            CHECK(grid.planeConf(p, nrm2, conf2, nn2), "neighbor: plane query succeeds (repeat)");
            CHECK(nrm[0] == nrm2[0] && nrm[1] == nrm2[1] && nrm[2] == nrm2[2] && conf == conf2 &&
                      nn == nn2,
                  "neighbor: deterministic");
            est.push_back({ nrm[0], nrm[1], nrm[2] });
        }
        float maxAdj = 0.0f;
        for (size_t i = 1; i < est.size(); ++i)
            maxAdj = std::max(maxAdj, angleDeg(est[i].data(), est[i - 1].data()));
        CHECK(maxAdj < 10.0f, "neighbor: adjacent plane estimates continuous (<10 deg)");
    }

    // Sphere shell (Fibonacci): estimates point radially.
    {
        std::vector<float> pts;
        const int count = 500;
        const float radius = 0.5f;
        const float ga = 3.14159265358979323846f * (3.0f - std::sqrt(5.0f));
        for (int i = 0; i < count; ++i) {
            const float y = 1.0f - (float(i) / float(count - 1)) * 2.0f;
            const float r = std::sqrt(std::max(0.0f, 1.0f - y * y));
            const float th = ga * float(i);
            pts.push_back(radius * std::cos(th) * r);
            pts.push_back(radius * y);
            pts.push_back(radius * std::sin(th) * r);
        }
        splatsmooth::NeighborGrid grid;
        grid.build(pts.data(), count, 0.12f);
        for (int i = 0; i < count; i += 37) {
            const float p[3] = { pts[3 * size_t(i) + 0], pts[3 * size_t(i) + 1],
                                 pts[3 * size_t(i) + 2] };
            float radial[3] = { p[0] / radius, p[1] / radius, p[2] / radius };
            float nrm[3], conf = -1.0f;
            int nn = 0;
            CHECK(grid.planeConf(p, nrm, conf, nn), "neighbor: sphere query succeeds");
            CHECK(angleDeg(nrm, radial) < 10.0f, "neighbor: sphere normal radial (<10 deg)");
        }
    }

    // Isotropic ball: confidence ~0 and the blend returns the fallback.
    {
        std::vector<float> pts;
        const float step = 0.06f;
        for (int iz = -5; iz <= 5; ++iz) {
            for (int iy = -5; iy <= 5; ++iy) {
                for (int ix = -5; ix <= 5; ++ix) {
                    const float x = float(ix) * step, y = float(iy) * step, z = float(iz) * step;
                    if (x * x + y * y + z * z <= 0.09f) { // radius 0.3
                        pts.push_back(x);
                        pts.push_back(y);
                        pts.push_back(z);
                    }
                }
            }
        }
        splatsmooth::NeighborGrid grid;
        grid.build(pts.data(), int(pts.size() / 3), 0.15f);
        const float p[3] = { 0.0f, 0.0f, 0.0f };
        float nrm[3], conf = -1.0f;
        int nn = 0;
        CHECK(grid.planeConf(p, nrm, conf, nn), "neighbor: ball query succeeds");
        CHECK(conf < 0.05f, "neighbor: isotropic ball confidence ~0");
        float out[3];
        blendSplatNormal(fallback, nrm, conf, out);
        CHECK(std::fabs(out[0] - fallback[0]) < 1e-6f && std::fabs(out[1] - fallback[1]) < 1e-6f &&
                  std::fabs(out[2] - fallback[2]) < 1e-6f,
              "neighbor: ~0 conf blend returns fallback");
    }

    // Too few neighbors -> false, conf 0.
    {
        const float pts[6] = { 0.0f, 0.0f, 0.0f, 0.01f, 0.0f, 0.0f };
        splatsmooth::NeighborGrid grid;
        grid.build(pts, 2, 0.05f);
        const float p[3] = { 0.0f, 0.0f, 0.0f };
        float nrm[3], conf = -1.0f;
        int nn = -1;
        CHECK(!grid.planeConf(p, nrm, conf, nn), "neighbor: nn<3 -> false");
        CHECK(conf == 0.0f && nn == 2, "neighbor: nn<3 -> conf 0, nn reported");
    }

    // Blend endpoints + sign flip + unit at mid-conf.
    {
        const float surf[3] = { -0.6f, 0.0f, -0.8f }; // opposite hemisphere to fallback
        float out[3];
        blendSplatNormal(fallback, surf, 0.0f, out);
        CHECK(std::fabs(out[0]) < 1e-6f && std::fabs(out[1]) < 1e-6f &&
                  std::fabs(out[2] - 1.0f) < 1e-6f,
              "blend: conf 0 -> fallback");
        blendSplatNormal(fallback, surf, 1.0f, out);
        CHECK(std::fabs(out[0] - 0.6f) < 1e-6f && std::fabs(out[1]) < 1e-6f &&
                  std::fabs(out[2] - 0.8f) < 1e-6f,
              "blend: conf 1 -> sign-flipped surface normal");
        blendSplatNormal(fallback, surf, 0.5f, out);
        CHECK(std::fabs(len3(out) - 1.0f) < 1e-5f, "blend: mid-conf is unit");
        CHECK(dot3(out, fallback) > 0.0f, "blend: stays in fallback hemisphere");
    }
}

int main() {
    testSprayHemisphere();
    testColaSheet();
    testCombineNormal();
    testQuatFromZTo();
    testTangentBasis();
    testReliefDome();
    testNeighborNormal();

    if (g_fail == 0) {
        std::printf("splat_normal_gate: PASS\n");
        return 0;
    }
    std::printf("splat_normal_gate: %d FAILURE(S)\n", g_fail);
    return 1;
}