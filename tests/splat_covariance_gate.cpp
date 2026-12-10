// Splat covariance gate (plan "Config + primitivo"). Standalone: no Qt, no Vulkan.
// Validates src/splat.hpp:
//   - Sigma = R*diag(scale^2)*R^T from the quat+scale, reconstructed via the
//     symmetric eigen solve (splatCovarianceToQuatScale) back to the same Sigma;
//   - combineSplats conserves the opacity/volume-weighted centroid and color, uses
//     the parallel-axis theorem for the covariance, and saturates opacity;
//   - combineSplats is deterministic.
//
// Pass criteria (exit 0).

#include "splat.hpp"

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

static Splat mk(float px, float py, float pz, float sx, float sy, float sz, float r, float g,
                float b, float op) {
    Splat s{};
    s.pos[0] = px; s.pos[1] = py; s.pos[2] = pz;
    s.scale[0] = sx; s.scale[1] = sy; s.scale[2] = sz;
    // Normalize quaternion (x,y,z,w).
    float qx = 0.3f, qy = -0.2f, qz = 0.5f, qw = 0.8f;
    const float n = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
    s.quat[0] = qx / n; s.quat[1] = qy / n; s.quat[2] = qz / n; s.quat[3] = qw / n;
    s.rgb[0] = r; s.rgb[1] = g; s.rgb[2] = b;
    s.opacity = op;
    return s;
}

static void testCovarianceReconstruct() {
    std::printf("--- Sigma from quat+scale reconstructs via eigen ---\n");
    const Splat s = mk(0, 0, 0, 0.02f, 0.01f, 0.005f, 1, 0, 0, 1);
    float cov[9];
    splatCovariance(s.quat, s.scale, cov);
    // Symmetry.
    CHECK(std::fabs(cov[1] - cov[3]) < 1e-7f, "cov: symmetric .01/.10");
    CHECK(std::fabs(cov[2] - cov[6]) < 1e-7f, "cov: symmetric .02/.20");
    CHECK(std::fabs(cov[5] - cov[7]) < 1e-7f, "cov: symmetric .12/.21");
    // Re-encode -> decode gives the same covariance.
    float q2[4], sc2[3];
    splatCovarianceToQuatScale(cov, q2, sc2);
    float cov2[9];
    splatCovariance(q2, sc2, cov2);
    for (int i = 0; i < 9; ++i)
        CHECK(std::fabs(cov[i] - cov2[i]) < 1e-6f, "cov: eigen roundtrip preserves Sigma");
    // Eigenvalues of a diagonal R=I case equal scale^2.
    Splat id{};
    id.pos[0] = id.pos[1] = id.pos[2] = 0.0f;
    id.scale[0] = 0.02f; id.scale[1] = 0.03f; id.scale[2] = 0.04f;
    id.quat[0] = id.quat[1] = id.quat[2] = 0.0f; id.quat[3] = 1.0f;
    id.rgb[0] = id.rgb[1] = id.rgb[2] = 1.0f; id.opacity = 1.0f;
    float covI[9];
    splatCovariance(id.quat, id.scale, covI);
    CHECK(std::fabs(covI[0] - 0.0004f) < 1e-7f, "cov: xx = sx^2 (identity)");
    CHECK(std::fabs(covI[4] - 0.0009f) < 1e-7f, "cov: yy = sy^2 (identity)");
    CHECK(std::fabs(covI[8] - 0.0016f) < 1e-7f, "cov: zz = sz^2 (identity)");
}

static void testCombineCentroidColor() {
    std::printf("--- combineSplats conserves centroid + weighted color ---\n");
    Splat a = mk(0.0f, 0.0f, 0.0f, 0.01f, 0.01f, 0.01f, 1.0f, 0.0f, 0.0f, 1.0f);
    Splat b = mk(0.1f, 0.0f, 0.0f, 0.01f, 0.01f, 0.01f, 0.0f, 1.0f, 0.0f, 1.0f);
    a.relief = 0.2f;
    b.relief = 0.8f;
    Splat c = combineSplats(&a, 1);
    CHECK(std::fabs(c.pos[0]) < 1e-6f && std::fabs(c.opacity - 1.0f) < 1e-6f,
          "combine: single splat is identity");
    CHECK(std::fabs(c.relief - 0.2f) < 1e-6f, "combine: single splat relief identity");
    Splat ab[2] = { a, b };
    Splat m = combineSplats(ab, 2);
    // Equal volume/opacity -> centroid at the midpoint.
    CHECK(std::fabs(m.pos[0] - 0.05f) < 1e-5f, "combine: centroid is the midpoint");
    // Color is the weighted mean (equal weights -> 0.5, 0.5, 0).
    CHECK(std::fabs(m.rgb[0] - 0.5f) < 1e-4f && std::fabs(m.rgb[1] - 0.5f) < 1e-4f,
          "combine: color is the weighted mean");
    // Opacity saturates: 1 - (1-1)(1-1) = 1.
    CHECK(std::fabs(m.opacity - 1.0f) < 1e-6f, "combine: opacity saturates");
    // Relief is the weighted mean (equal weights -> midpoint), like AO.
    CHECK(std::fabs(m.relief - 0.5f) < 1e-5f, "combine: relief is the weighted mean");
}

static void testCombineMassAndDeterminism() {
    std::printf("--- combineSplats: parallel-axis mass + determinism ---\n");
    Splat s[3] = {
        mk(-0.02f, 0.0f, 0.0f, 0.01f, 0.01f, 0.01f, 1, 0, 0, 0.5f),
        mk(0.0f, 0.0f, 0.0f, 0.01f, 0.01f, 0.01f, 0, 1, 0, 0.5f),
        mk(0.02f, 0.0f, 0.0f, 0.01f, 0.01f, 0.01f, 0, 0, 1, 0.5f),
    };
    const Splat m1 = combineSplats(s, 3);
    const Splat m2 = combineSplats(s, 3);
    CHECK(m1.pos[0] == m2.pos[0] && m1.scale[0] == m2.scale[0] && m1.quat[3] == m2.quat[3],
          "combine: deterministic");
    // Centroid at the mean (symmetric).
    CHECK(std::fabs(m1.pos[0]) < 1e-5f, "combine: symmetric centroid at 0");
    // Parallel-axis: the combined covariance must be larger than a single splat's
    // (the spread of the centers adds variance).
    float cov1[9];
    splatCovariance(m1.quat, m1.scale, cov1);
    const float varX = cov1[0];
    CHECK(varX > 0.01f * 0.01f, "combine: parallel-axis adds spread variance");
    // Opacity saturation for three 0.5 layers: 1 - 0.5^3 = 0.875.
    CHECK(std::fabs(m1.opacity - 0.875f) < 1e-5f, "combine: opacity 1-prod(1-op)");
}

int main() {
    testCovarianceReconstruct();
    testCombineCentroidColor();
    testCombineMassAndDeterminism();

    if (g_fail == 0) {
        std::printf("splat_covariance_gate: PASS\n");
        return 0;
    }
    std::printf("splat_covariance_gate: %d FAILURE(S)\n", g_fail);
    return 1;
}