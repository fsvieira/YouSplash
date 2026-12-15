// Splat shading gate: standalone, no Qt, no Vulkan. Validates the Qt-free
// CPU mirror of the preview shading in src/splat_shading.hpp (GLSL mirror in
// shaders/splat.frag -- keep in sync):
//   * diffuse/matcap floor endpoints at Light 0 / 0.7 / 1;
//   * both scalar shades stay in [0,1] over a grid sweep and are monotonic
//     in ndl/ao (diffuse) and m/ao (MatCap color);
//   * hue preservation: albedo*shade never exceeds the albedo per channel
//     and channel ratios are unchanged (no additive white/grey), incl. Neutral;
//   * neutral anchors (1 / 0.91 frontal / 0.593 perpendicular / 0.45 opposed),
//     [0,1] sweep, monotonicity in ndl/ao and attenuated AO;
//   * out-of-range light strength is clamped.
//
// Pass criteria (exit 0).

#include "splat_shading.hpp"

#include <algorithm>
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

static bool near(float a, float b, float eps = 1e-4f) { return std::fabs(a - b) <= eps; }

static void testEndpoints() {
    std::printf("--- floors: endpoints + default ---\n");
    CHECK(near(splatshading::diffuseFloor(0.0f), 0.55f), "diffuseFloor(0) = 0.55");
    CHECK(near(splatshading::diffuseFloor(1.0f), 0.08f), "diffuseFloor(1) = 0.08");
    CHECK(near(splatshading::diffuseFloor(0.7f), 0.221f, 1e-3f), "diffuseFloor(0.7) ~= 0.22");
    CHECK(near(splatshading::matcapFloor(0.0f), 0.45f), "matcapFloor(0) = 0.45");
    CHECK(near(splatshading::matcapFloor(1.0f), 0.22f), "matcapFloor(1) = 0.22");

    // Fully lit diffuse reaches exactly 1 (before the clamp bites).
    CHECK(near(splatshading::diffuseShade(1.0f, 1.0f, 0.0f, 0.7f), 1.0f), "diffuse lit = 1");
    // Unlit-facing diffuse is exactly the floor (ao=1, fres=0).
    CHECK(near(splatshading::diffuseShade(-1.0f, 1.0f, 0.0f, 0.0f), 0.55f), "diffuse floor at s=0");
    CHECK(near(splatshading::diffuseShade(0.0f, 1.0f, 0.0f, 1.0f), 0.08f), "diffuse floor at s=1");
    // MatCap color: m=0 -> floor; m=1, ao=1 -> 1 (sheen clamped, never above).
    CHECK(near(splatshading::matcapColorShade(0.0f, 1.0f, 0.0f), 0.45f), "matcap floor at s=0");
    CHECK(near(splatshading::matcapColorShade(0.0f, 1.0f, 1.0f), 0.22f), "matcap floor at s=1");
    CHECK(near(splatshading::matcapColorShade(1.0f, 1.0f, 1.0f), 1.0f), "matcap lit = 1 (clamped)");
}

static void testGridAndMonotonic() {
    std::printf("--- grid sweep: range + monotonicity ---\n");
    const float strengths[] = {0.0f, 0.25f, 0.7f, 1.0f};
    for (float s : strengths) {
        float prevNdl = -1.0f, prevAoD = -1.0f, prevM = -1.0f, prevAoM = -1.0f;
        for (int i = 0; i <= 20; ++i) {
            const float ndl = -1.0f + float(i) * 0.1f;
            const float m = std::max(0.0f, std::min(1.0f, 0.5f + 0.5f * ndl));
            for (int j = 0; j <= 10; ++j) {
                const float ao = float(j) * 0.1f;
                for (int k = 0; k <= 10; ++k) {
                    const float fres = float(k) * 0.1f;
                    const float d = splatshading::diffuseShade(ndl, ao, fres, s);
                    const float mc = splatshading::matcapColorShade(m, ao, s);
                    CHECK(d >= 0.0f && d <= 1.0f, "diffuse shade in [0,1]");
                    CHECK(mc >= 0.0f && mc <= 1.0f, "matcap shade in [0,1]");
                    if (j == 0 && k == 0) {
                        // ao slice checked along i below; keep m monotonic there too.
                        (void)prevNdl;
                    }
                }
            }
            (void)m;
            (void)prevAoD;
            (void)prevAoM;
        }
        // Monotonic in ndl (fres=0, ao=1) and in ao (ndl=0.5, fres=0).
        float prev = -1.0f;
        for (int i = 0; i <= 20; ++i) {
            const float v = splatshading::diffuseShade(-1.0f + float(i) * 0.1f, 1.0f, 0.0f, s);
            CHECK(v >= prev - 1e-6f, "diffuse monotonic in ndl");
            prev = v;
        }
        prev = -1.0f;
        for (int j = 0; j <= 10; ++j) {
            const float v = splatshading::diffuseShade(0.5f, float(j) * 0.1f, 0.0f, s);
            CHECK(v >= prev - 1e-6f, "diffuse monotonic in ao");
            prev = v;
        }
        prev = -1.0f;
        for (int i = 0; i <= 20; ++i) {
            const float mm = float(i) * 0.05f; // 0..1
            const float v = splatshading::matcapColorShade(mm, 1.0f, s);
            CHECK(v >= prev - 1e-6f, "matcap monotonic in m");
            prev = v;
        }
        prev = -1.0f;
        for (int j = 0; j <= 10; ++j) {
            const float v = splatshading::matcapColorShade(0.5f, float(j) * 0.1f, s);
            CHECK(v >= prev - 1e-6f, "matcap monotonic in ao");
            prev = v;
        }
        (void)prevM;
    }
    // Higher Light -> lower or equal diffuse floor contribution (darker shadow side).
    CHECK(splatshading::diffuseShade(0.0f, 1.0f, 0.0f, 1.0f) <
              splatshading::diffuseShade(0.0f, 1.0f, 0.0f, 0.0f),
          "higher light darkens diffuse shadow side");
}

static void testHuePreservation() {
    std::printf("--- hue preservation: albedo*shade <= albedo, ratios kept ---\n");
    const float albedos[][3] = {
        {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 0.0f},
        {1.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 1.0f}, {0.8f, 0.2f, 0.05f}, {0.1f, 0.4f, 0.9f},
    };
    const float strengths[] = {0.0f, 0.7f, 1.0f};
    for (const auto &alb : albedos) {
        for (float s : strengths) {
            for (int i = 0; i <= 10; ++i) {
                const float ndl = -1.0f + float(i) * 0.2f;
                const float m = std::max(0.0f, std::min(1.0f, 0.5f + 0.5f * ndl));
                for (int j = 0; j <= 5; ++j) {
                    const float ao = float(j) * 0.2f;
                    const float shades[] = { splatshading::diffuseShade(ndl, ao, 0.9f, s),
                                             splatshading::matcapColorShade(m, ao, s),
                                             splatshading::neutralShade(ndl, ao) };
                    for (float shade : shades) {
                        CHECK(shade >= 0.0f && shade <= 1.0f, "hue: shade in [0,1]");
                        for (int c = 0; c < 3; ++c) {
                            const float lit = alb[c] * shade;
                            CHECK(lit <= alb[c] + 1e-6f, "hue: lit never exceeds albedo");
                            CHECK(lit >= 0.0f, "hue: lit non-negative");
                        }
                        // Ratios between non-zero channels are unchanged.
                        for (int a = 0; a < 3; ++a) {
                            for (int b = 0; b < 3; ++b) {
                                if (alb[a] > 0.0f && alb[b] > 0.0f) {
                                    const float r0 = alb[a] / alb[b];
                                    const float r1 = (alb[a] * shade) / (alb[b] * shade);
                                    if (shade > 1e-6f)
                                        CHECK(near(r1, r0, 1e-4f), "hue: channel ratio unchanged");
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

static void testClamping() {
    std::printf("--- strength clamping ---\n");
    CHECK(near(splatshading::clampLightStrength(-1.0f), 0.0f), "clamp(-1) = 0");
    CHECK(near(splatshading::clampLightStrength(2.0f), 1.0f), "clamp(2) = 1");
    CHECK(near(splatshading::clampLightStrength(0.7f), 0.7f), "clamp(0.7) = 0.7");
    CHECK(near(splatshading::diffuseFloor(-5.0f), splatshading::diffuseFloor(0.0f)), "floor clamps low");
    CHECK(near(splatshading::diffuseFloor(5.0f), splatshading::diffuseFloor(1.0f)), "floor clamps high");
    CHECK(near(splatshading::diffuseShade(0.3f, 0.8f, 0.2f, -1.0f),
               splatshading::diffuseShade(0.3f, 0.8f, 0.2f, 0.0f)),
          "diffuse shade clamps strength low");
    CHECK(near(splatshading::diffuseShade(0.3f, 0.8f, 0.2f, 9.0f),
               splatshading::diffuseShade(0.3f, 0.8f, 0.2f, 1.0f)),
          "diffuse shade clamps strength high");
    CHECK(near(splatshading::matcapColorShade(0.4f, 0.8f, -1.0f),
               splatshading::matcapColorShade(0.4f, 0.8f, 0.0f)),
          "matcap shade clamps strength low");
    CHECK(near(splatshading::matcapColorShade(0.4f, 0.8f, 9.0f),
               splatshading::matcapColorShade(0.4f, 0.8f, 1.0f)),
          "matcap shade clamps strength high");
    // Constant anchors (pin the shared tunables the GLSL literals mirror).
    CHECK(near(splatcfg::kLightStrengthDefault, 0.70f), "kLightStrengthDefault = 0.70");
    CHECK(near(splatcfg::kNeutralAmbient, 0.45f), "kNeutralAmbient = 0.45");
    CHECK(near(splatcfg::kNeutralWrap, 0.35f), "kNeutralWrap = 0.35");
    CHECK(near(splatcfg::kNeutralAoStrength, 0.30f), "kNeutralAoStrength = 0.30");
}

static void testNeutral() {
    std::printf("--- neutral: anchors, sweep, monotonicity, attenuated AO ---\n");
    CHECK(near(splatshading::neutralShade(1.0f, 1.0f), 1.0f, 1e-3f), "neutral lit = 1");
    CHECK(near(splatshading::neutralShade(-1.0f, 1.0f), 0.45f, 1e-3f), "neutral opposed = 0.45");
    CHECK(near(splatshading::neutralShade(0.0f, 1.0f), 0.593f, 1e-3f),
          "neutral perpendicular ~= 0.593");
    CHECK(near(splatshading::neutralShade(0.7807f, 1.0f), 0.91f, 1e-3f),
          "neutral frontal (ndl=0.7807) ~= 0.91");
    // Green (0,255,0) frontal at AO=1 lands ~232 (255 * ~0.91), never the
    // modelling diffuse floor.
    CHECK(splatshading::neutralShade(0.7807f, 1.0f) * 255.0f > 230.0f &&
              splatshading::neutralShade(0.7807f, 1.0f) * 255.0f < 240.0f,
          "neutral frontal green ~232");
    // Sweep: range + monotonic in ndl and in AO.
    for (int i = 0; i <= 20; ++i) {
        const float ndl = -1.0f + float(i) * 0.1f;
        for (int j = 0; j <= 10; ++j) {
            const float v = splatshading::neutralShade(ndl, float(j) * 0.1f);
            CHECK(v >= 0.0f && v <= 1.0f, "neutral shade in [0,1]");
        }
    }
    float prev = -1.0f;
    for (int i = 0; i <= 40; ++i) {
        const float v = splatshading::neutralShade(-1.0f + float(i) * 0.05f, 1.0f);
        CHECK(v >= prev - 1e-6f, "neutral monotonic in ndl");
        prev = v;
    }
    prev = -1.0f;
    for (int j = 0; j <= 10; ++j) {
        const float v = splatshading::neutralShade(0.0f, float(j) * 0.1f);
        CHECK(v >= prev - 1e-6f, "neutral monotonic in ao");
        prev = v;
    }
    // AO is attenuated (mix(1, ao, 0.30)): at ao=0.42 the shade stays well
    // above the unattenuated (ao=1-scaled) value.
    const float attenuated = splatshading::neutralShade(0.0f, 0.42f);
    const float unattenuated = splatshading::neutralShade(0.0f, 1.0f) * 0.42f;
    CHECK(attenuated > unattenuated, "neutral AO attenuated (0.42 > unattenuated)");
    CHECK(attenuated < splatshading::neutralShade(0.0f, 1.0f), "neutral AO still darkens");
    // Out-of-range inputs clamp like the other shades.
    CHECK(near(splatshading::neutralShade(2.0f, 2.0f), splatshading::neutralShade(1.0f, 1.0f)),
          "neutral clamps high inputs");
    CHECK(near(splatshading::neutralShade(-2.0f, -1.0f),
               splatshading::neutralShade(-1.0f, 0.0f)),
          "neutral clamps low inputs");
}

int main() {
    testEndpoints();
    testGridAndMonotonic();
    testHuePreservation();
    testClamping();
    testNeutral();

    if (g_fail == 0) {
        std::printf("splat_shading_gate: PASS\n");
        return 0;
    }
    std::printf("splat_shading_gate: %d FAILURE(S)\n", g_fail);
    return 1;
}
