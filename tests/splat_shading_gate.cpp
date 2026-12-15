// Splat shading gate: standalone, no Qt, no Vulkan. Validates the Qt-free
// CPU mirror of the preview shading in src/splat_shading.hpp (GLSL mirror in
// shaders/splat.frag -- keep in sync). There is no Diffuse mode and no Light
// slider anymore; every mode uses fixed constants:
//   * MatCap color: fixed floor (0.289) + sheen (0.111), the former
//     Light=70% defaults; endpoints, [0,1] sweep, monotonic in m/ao;
//   * Neutral: anchors (1 / 0.91 frontal / 0.593 perpendicular / 0.45
//     opposed), [0,1] sweep, monotonicity in ndl/ao and attenuated AO;
//   * hue preservation (MatCap color + Neutral): albedo*shade never exceeds
//     the albedo per channel and channel ratios are unchanged;
//   * out-of-range m/ao/ndl inputs are clamped.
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
    std::printf("--- matcap floor: fixed endpoints ---\n");
    // m=0, ao=1 -> exactly the fixed floor (sheen is pow(0,10)=0).
    CHECK(near(splatshading::matcapColorShade(0.0f, 1.0f), 0.289f), "matcap floor = 0.289");
    // m=1, ao=1 -> 1 (sheen clamped, never above).
    CHECK(near(splatshading::matcapColorShade(1.0f, 1.0f), 1.0f), "matcap lit = 1 (clamped)");
    // m=0, ao=0 -> 0 (AO kills the base; no sheen at m=0).
    CHECK(near(splatshading::matcapColorShade(0.0f, 0.0f), 0.0f), "matcap ao=0 at m=0");
}

static void testGridAndMonotonic() {
    std::printf("--- grid sweep: range + monotonicity ---\n");
    for (int i = 0; i <= 20; ++i) {
        const float m = float(i) * 0.05f; // 0..1
        for (int j = 0; j <= 10; ++j) {
            const float ao = float(j) * 0.1f;
            const float mc = splatshading::matcapColorShade(m, ao);
            CHECK(mc >= 0.0f && mc <= 1.0f, "matcap shade in [0,1]");
        }
    }
    float prev = -1.0f;
    for (int i = 0; i <= 20; ++i) {
        const float mm = float(i) * 0.05f; // 0..1
        const float v = splatshading::matcapColorShade(mm, 1.0f);
        CHECK(v >= prev - 1e-6f, "matcap monotonic in m");
        prev = v;
    }
    prev = -1.0f;
    for (int j = 0; j <= 10; ++j) {
        const float v = splatshading::matcapColorShade(0.5f, float(j) * 0.1f);
        CHECK(v >= prev - 1e-6f, "matcap monotonic in ao");
        prev = v;
    }
}

static void testHuePreservation() {
    std::printf("--- hue preservation: albedo*shade <= albedo, ratios kept ---\n");
    const float albedos[][3] = {
        {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 0.0f},
        {1.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 1.0f}, {0.8f, 0.2f, 0.05f}, {0.1f, 0.4f, 0.9f},
    };
    for (const auto &alb : albedos) {
        for (int i = 0; i <= 10; ++i) {
            const float ndl = -1.0f + float(i) * 0.2f;
            const float m = std::max(0.0f, std::min(1.0f, 0.5f + 0.5f * ndl));
            for (int j = 0; j <= 5; ++j) {
                const float ao = float(j) * 0.2f;
                const float shades[] = { splatshading::matcapColorShade(m, ao),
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

static void testClampingAndAnchors() {
    std::printf("--- input clamping + constant anchors ---\n");
    CHECK(near(splatshading::matcapColorShade(-1.0f, 0.8f),
               splatshading::matcapColorShade(0.0f, 0.8f)),
          "matcap clamps m low");
    CHECK(near(splatshading::matcapColorShade(9.0f, 0.8f),
               splatshading::matcapColorShade(1.0f, 0.8f)),
          "matcap clamps m high");
    CHECK(near(splatshading::matcapColorShade(0.4f, -1.0f),
               splatshading::matcapColorShade(0.4f, 0.0f)),
          "matcap clamps ao low");
    CHECK(near(splatshading::matcapColorShade(0.4f, 9.0f),
               splatshading::matcapColorShade(0.4f, 1.0f)),
          "matcap clamps ao high");
    // Constant anchors (pin the shared tunables the GLSL literals mirror).
    CHECK(near(splatcfg::kMatcapColorFloor, 0.289f), "kMatcapColorFloor = 0.289");
    CHECK(near(splatcfg::kMatcapSheen, 0.111f), "kMatcapSheen = 0.111");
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
    // Green (0,255,0) frontal at AO=1 lands ~232 (255 * ~0.91).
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
    testClampingAndAnchors();
    testNeutral();

    if (g_fail == 0) {
        std::printf("splat_shading_gate: PASS\n");
        return 0;
    }
    std::printf("splat_shading_gate: %d FAILURE(S)\n", g_fail);
    return 1;
}
