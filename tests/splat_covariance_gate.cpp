// Splat covariance gate (plan "Config + primitivo"). Standalone: no Qt, no Vulkan.
// Validates src/splat.hpp:
//   - Sigma = R*diag(scale^2)*R^T from the quat+scale is symmetric, and for an
//     identity rotation the diagonal equals scale^2.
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

int main() {
    testCovarianceReconstruct();

    if (g_fail == 0) {
        std::printf("splat_covariance_gate: PASS\n");
        return 0;
    }
    std::printf("splat_covariance_gate: %d FAILURE(S)\n", g_fail);
    return 1;
}