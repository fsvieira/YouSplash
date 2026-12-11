// Trackball gate (plan "constant-trackball-radius"). Standalone: no Qt, no
// Vulkan; header-only on src/projection.hpp. Validates the pure radius helper
// (trackballRadiusWorld) behind PlaneRenderer::sphereRadius() / spherePick:
//   * regression anchor: R == 0.5 at the reference distance (3, pivot dist 3);
//   * zoom invariance: with the pivot at the origin (camToPivotDist == camDist)
//     the angular size R/camDist is constant -- the function takes no scene
//     parameter at all, so rotation speed cannot depend on scene size;
//   * linear camDist scaling when the safety clamp does not engage;
//   * safety clamp: R == 0.8 * camToPivotDist when the pivot is near the camera
//     (camera stays strictly outside the sphere);
//   * degenerate pivot-on-camera distance still floors at 1e-3 (never 0/NaN).
//
// Pass criteria (exit 0).

#include "projection.hpp"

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

static bool near(float a, float b) { return std::fabs(a - b) < 1e-6f; }

int main() {
    // --- constants ------------------------------------------------------------
    std::printf("--- constants ---\n");
    CHECK(near(kRefCamDist, 3.0f), "kRefCamDist == 3");
    CHECK(near(kTrackballRefRadius, 0.5f), "kTrackballRefRadius == 0.5");

    // --- (a) regression anchor --------------------------------------------------
    std::printf("--- regression anchor ---\n");
    CHECK(near(trackballRadiusWorld(3.0f, 3.0f), 0.5f), "anchor: R(3,3) == 0.5");

    // --- (b) zoom invariance, pivot at origin -----------------------------------
    // camToPivotDist == camDist (camera (0,0,camDist) to origin pivot): the
    // ratio R/camDist (angular size proxy) must be constant for every zoom.
    std::printf("--- zoom invariance ---\n");
    const float zooms[] = {0.5f, 3.0f, 12.0f};
    for (float camDist : zooms) {
        const float r = trackballRadiusWorld(camDist, camDist);
        CHECK(near(r / camDist, 0.5f / 3.0f), "zoom: R/camDist == 0.5/3 (angular size constant)");
        CHECK(r > 0.0f && std::isfinite(r), "zoom: radius positive and finite");
    }

    // --- (c) linear camDist scaling when the clamp does not engage --------------
    std::printf("--- scaling ---\n");
    CHECK(near(trackballRadiusWorld(6.0f, 6.0f), 1.0f), "scale: R(6,6) == 1.0");
    CHECK(near(trackballRadiusWorld(1.5f, 10.0f), 0.25f), "scale: R(1.5,10) == 0.25");
    CHECK(near(trackballRadiusWorld(12.0f, 100.0f), 2.0f), "scale: R(12,100) == 2.0");

    // --- (d) safety clamp near the camera ---------------------------------------
    // Pivot dragged close: R clamps to 0.8 * d (camera strictly outside sphere).
    std::printf("--- safety clamp ---\n");
    CHECK(near(trackballRadiusWorld(3.0f, 0.1f), 0.08f), "clamp: R(3,0.1) == 0.08");
    // Clamp engages exactly when d < camDist/4.8 (0.8*d < 0.5*camDist/3).
    CHECK(near(trackballRadiusWorld(3.0f, 0.625f), 0.5f), "clamp boundary: R(3,0.625) == 0.5");
    CHECK(near(trackballRadiusWorld(3.0f, 0.6f), 0.48f), "clamp: R(3,0.6) == 0.48");

    // --- (e) degenerate pivot-on-camera distance floors, never 0/NaN ------------
    std::printf("--- degenerate floor ---\n");
    const float r0 = trackballRadiusWorld(3.0f, 0.0f);
    CHECK(r0 >= 1e-3f && std::isfinite(r0), "floor: R(3,0) >= 1e-3, finite");
    const float rTiny = trackballRadiusWorld(3.0f, 1e-9f);
    CHECK(rTiny >= 1e-3f && std::isfinite(rTiny), "floor: R(3,1e-9) >= 1e-3, finite");
    // A zero camera distance likewise floors instead of returning 0.
    const float rCam0 = trackballRadiusWorld(0.0f, 0.0f);
    CHECK(rCam0 >= 1e-3f && std::isfinite(rCam0), "floor: R(0,0) >= 1e-3, finite");

    if (g_fail == 0) {
        std::printf("trackball_gate: PASS\n");
        return 0;
    }
    std::printf("trackball_gate: %d FAILURE(S)\n", g_fail);
    return 1;
}
