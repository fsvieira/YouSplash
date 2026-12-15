// PLY export gate (plan "Export visible splats to PLY (3DGS)" + plan
// "PLY export fixes for SuperSplat"). Standalone: no Qt, no Vulkan.
// Validates the Qt-free codec (src/ply_export.hpp/.cpp):
//   * visible layers only, in list order (active-last composite order must not
//     leak in), bucket-sorted within a layer;
//   * opacity <= kEraseCullEps splats dropped;
//   * exact ASCII header, element vertex N == surviving count;
//   * orientation (always): decoded pos == Rz180.pos, decoded normal ==
//     Rz180.normalize(n), decoded covariance == Rz180 . Sigma . Rz180^T
//     (sign-free quat check), for every option combination;
//   * baked shading on: 0.5 + C0*f_dc ~= clamp(rgb*neutralShade) with the
//     canonical model-space light, wrap neutro and AO atenuado (0.30), incl.
//     degenerate-normal -> (0,0,1); off (the default): ~= clamp(rgb);
//   * alpha-profile compensation on: exp(scale_i) ~= scale_i*factor(falloff)
//     for falloff in {0, 0.2, 0.37, 0.7, 1} (factor locks the half-max
//     formula with the shader band 0.05..0.90); off: ~= scale_i; opacity
//     round-trips unchanged in all cases;
//   * edges: zero quat -> rotated identity (qz180), zero/negative scale ->
//     finite clamped log (factor applied before the guard), zero normal
//     -> 0,0,0, empty set -> `element vertex 0`;
//   * serialization is byte-identical across runs per option combination.
//
// Pass criteria (exit 0).

#include "ply_export.hpp"
#include "splat.hpp"
#include "splat_config.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>

static int g_fail = 0;
#define CHECK(cond, msg)                                                                           \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            std::printf("FAIL: %s\n", msg);                                                        \
            ++g_fail;                                                                              \
        }                                                                                            \
    } while (0)

static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

static double clamp01(double v) {
    if (std::isnan(v))
        return 0.0;
    return std::max(0.0, std::min(1.0, v));
}

// Independent re-derivation of the profile factor (plan formula): internal
// half-max at 3*sigma*(1-e/2), e = mix(0.05, 0.90, clamp(falloff,0,1))
// (shaders/splat.frag:40); Gaussian half-max at sigma'*sqrt(2*ln2).
static double expectedFactor(float falloff) {
    const double f = clamp01(double(falloff));
    const double e = 0.05 + (0.90 - 0.05) * f;
    return 3.0 * (1.0 - e / 2.0) / std::sqrt(2.0 * std::log(2.0));
}

// Independent re-derivation of the baked colour (plan formula).
static void expectedBaked(const Splat &sp, double out[3]) {
    double nx = sp.normal[0], ny = sp.normal[1], nz = sp.normal[2];
    const double nlen = std::sqrt(nx * nx + ny * ny + nz * nz);
    if (nlen > plyexport::kVectorEps) {
        nx /= nlen;
        ny /= nlen;
        nz /= nlen;
    } else {
        nx = 0.0;
        ny = 0.0;
        nz = 1.0; // degenerate-normal fallback (splat.vert:116-118)
    }
    const double llen = std::sqrt(0.4 * 0.4 + 0.5 * 0.5 + 0.8 * 0.8);
    const double lx = 0.4 / llen, ly = 0.5 / llen, lz = 0.8 / llen;
    // Neutral formula (independent literals, pinning splatcfg::kNeutral*):
    // wrap = clamp((ndl + 0.35) / 1.35, 0, 1);
    // shade = clamp((0.45 + 0.55*wrap) * mix(1, aoEff, 0.30), 0, 1), where
    // aoEff is already strength-mixed by splatcfg::kAoStrength.
    const double ndl = nx * lx + ny * ly + nz * lz;
    const double wrap = clamp01((ndl + 0.35) / 1.35);
    const double aoEff = 1.0 + (clamp01(double(sp.ao)) - 1.0) * double(splatcfg::kAoStrength);
    const double aoAtten = 1.0 + (aoEff - 1.0) * 0.30;
    const double shade = clamp01((0.45 + 0.55 * wrap) * aoAtten);
    for (int k = 0; k < 3; ++k)
        out[k] = double(sp.rgb[k]) * shade;
}

static Splat mkSplat(float x, float y, float z, const float scale[3], const float quatXyzw[4],
                     const float rgb[3], float opacity, const float normal[3]) {
    Splat sp{};
    sp.pos[0] = x; sp.pos[1] = y; sp.pos[2] = z;
    for (int k = 0; k < 3; ++k) {
        sp.scale[k] = scale[k];
        sp.rgb[k] = rgb[k];
        sp.normal[k] = normal[k];
    }
    for (int k = 0; k < 4; ++k)
        sp.quat[k] = quatXyzw[k];
    sp.opacity = opacity;
    sp.falloff = 0.37f; // drives the profile factor; not written as a property
    sp.ao = 0.42f;      // drives the bake; not written as a property
    sp.relief = 0.83f;  // dropped by the export
    return sp;
}

static std::string bytesToString(const std::vector<uint8_t> &b) {
    return std::string(reinterpret_cast<const char *>(b.data()), b.size());
}

// Parse the header by property name (not by assumed byte offsets) and decode
// the binary body as little-endian float32 in property order.
struct ParsedPly {
    std::vector<std::string> headerLines;              // without trailing '\n'
    std::vector<std::string> properties;               // in file order
    std::map<std::string, size_t> propertyIndex;       // name -> float index
    size_t vertexCount = 0;
    std::vector<float> body;                           // all vertex floats
    bool ok = false;

    float get(size_t vertex, const char *name) const {
        return body[vertex * properties.size() + propertyIndex.at(name)];
    }
};

static float readF32LE(const uint8_t *p) {
    const uint32_t bits = uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) |
                            (uint32_t(p[3]) << 24);
    float v;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}

static ParsedPly parsePly(const std::vector<uint8_t> &bytes) {
    ParsedPly out;
    const std::string text = bytesToString(bytes);
    if (text.find('\r') != std::string::npos)
        return out;
    size_t pos = 0;
    bool sawEnd = false;
    while (pos < text.size()) {
        const size_t nl = text.find('\n', pos);
        if (nl == std::string::npos)
            return out;
        const std::string line = text.substr(pos, nl - pos);
        pos = nl + 1;
        out.headerLines.push_back(line);
        if (line.rfind("element vertex ", 0) == 0)
            out.vertexCount = size_t(std::stoull(line.substr(15)));
        else if (line.rfind("property float ", 0) == 0) {
            const std::string name = line.substr(15);
            out.propertyIndex[name] = out.properties.size();
            out.properties.push_back(name);
        }
        if (line == "end_header") {
            sawEnd = true;
            break;
        }
    }
    if (!sawEnd)
        return out;
    const size_t headerBytes = pos;
    if ((bytes.size() - headerBytes) % sizeof(float) != 0)
        return out;
    const size_t nFloats = (bytes.size() - headerBytes) / sizeof(float);
    out.body.reserve(nFloats);
    for (size_t i = 0; i < nFloats; ++i)
        out.body.push_back(readF32LE(bytes.data() + headerBytes + i * sizeof(float)));
    out.ok = (nFloats == out.vertexCount * out.properties.size());
    return out;
}

static double sigmoid(double x) { return 1.0 / (1.0 + std::exp(-x)); }

// Decode vertex `vi` and assert every mapped field against the source splat
// under the given export options (Rz180 always; bake/profile per options).
static void checkVertex(const ParsedPly &ply, size_t vi, const Splat &sp,
                        const plyexport::PlyExportOptions &options) {
    char msg[128];
    auto fail = [&](const char *what) {
        std::snprintf(msg, sizeof(msg), "vertex %zu: %s", vi, what);
        CHECK(false, msg);
    };

    // Position: Rz180 . pos = (-x, -y, z), always.
    {
        const double expect[3] = { -double(sp.pos[0]), -double(sp.pos[1]), double(sp.pos[2]) };
        const char *axis[3] = { "x", "y", "z" };
        for (int k = 0; k < 3; ++k)
            if (!near(ply.get(vi, axis[k]), expect[k], 1e-6))
                fail("pos == Rz180.pos");
    }

    // Normal: Rz180 . normalize(n); zero stays zero.
    {
        const double len = std::sqrt(double(sp.normal[0]) * sp.normal[0] +
                                     double(sp.normal[1]) * sp.normal[1] +
                                     double(sp.normal[2]) * sp.normal[2]);
        const char *names[3] = { "nx", "ny", "nz" };
        const double sign[3] = { -1.0, -1.0, 1.0 };
        for (int k = 0; k < 3; ++k) {
            const double expect = len > plyexport::kVectorEps
                                      ? sign[k] * sp.normal[k] / len
                                      : 0.0;
            if (!near(ply.get(vi, names[k]), expect, 1e-6))
                fail("normal == Rz180.normalize(n) (zero stays zero)");
        }
    }

    // Color: rgb = 0.5 + C0 * f_dc, clamped to [0,1] on write. Baked when
    // the bake option is on, verbatim rgb when off.
    {
        double expect[3];
        if (options.bakeShading) {
            expectedBaked(sp, expect);
        } else {
            for (int k = 0; k < 3; ++k)
                expect[k] = double(sp.rgb[k]);
        }
        const char *names[3] = { "f_dc_0", "f_dc_1", "f_dc_2" };
        for (int k = 0; k < 3; ++k) {
            const double rgb = 0.5 + plyexport::kShC0 * ply.get(vi, names[k]);
            if (!near(rgb, clamp01(expect[k]), 2e-6))
                fail(options.bakeShading ? "f_dc == baked rgb (clamped)"
                                         : "f_dc == rgb clamped (bake off)");
        }
    }

    // Opacity: sigmoid(logit) ~= clamped o (o=1 clamps to 1-eps); unchanged
    // by both options.
    {
        double o = double(sp.opacity);
        if (std::isnan(o) || o < plyexport::kOpacityEps)
            o = plyexport::kOpacityEps;
        else if (o > 1.0 - plyexport::kOpacityEps)
            o = 1.0 - plyexport::kOpacityEps;
        // float32 logit near +/-13.8 has ~1e-6 spacing; at o near 1 the
        // sigmoid derivative shrinks it, so 2e-6 covers both ends.
        if (!near(sigmoid(ply.get(vi, "opacity")), o, 2e-6))
            fail("opacity logit round-trip (incl. clamp)");
    }

    // Scale: exp(log scale) ~= clamped effective scale. The profile factor
    // (when on) multiplies before the kMinScale guard.
    const double factor = options.compensateProfile ? expectedFactor(sp.falloff) : 1.0;
    double effScale[3];
    {
        const char *names[3] = { "scale_0", "scale_1", "scale_2" };
        for (int k = 0; k < 3; ++k) {
            const float logged = ply.get(vi, names[k]);
            if (!std::isfinite(logged))
                fail("scale log finite");
            double eff = double(sp.scale[k]) * factor;
            if (std::isnan(eff) || eff < plyexport::kMinScale)
                eff = plyexport::kMinScale;
            effScale[k] = eff;
            const double got = std::exp(double(logged));
            if (std::fabs(got - eff) > 1e-5 * eff && std::fabs(got - eff) > 1e-18)
                fail(options.compensateProfile ? "exp(scale_i) == scale*factor(falloff)"
                                               : "exp(scale_i) == scale (profile off)");
        }
    }

    // Rotation: quat' = qz180 (x) quat, reordered to wxyz, renormalized;
    // degenerate -> rotated identity qz180 = (wxyz) (0,0,0,1).
    {
        const double len = std::sqrt(double(sp.quat[0]) * sp.quat[0] +
                                     double(sp.quat[1]) * sp.quat[1] +
                                     double(sp.quat[2]) * sp.quat[2] +
                                     double(sp.quat[3]) * sp.quat[3]);
        const char *names[4] = { "rot_0", "rot_1", "rot_2", "rot_3" };
        double expect[4];
        if (len > plyexport::kVectorEps) {
            // quat'(xyzw) = (-y, x, w, -z); wxyz = (-z, -y, x, w) / len.
            expect[0] = -double(sp.quat[2]) / len;
            expect[1] = -double(sp.quat[1]) / len;
            expect[2] = double(sp.quat[0]) / len;
            expect[3] = double(sp.quat[3]) / len;
        } else {
            expect[0] = 0.0;
            expect[1] = 0.0;
            expect[2] = 0.0;
            expect[3] = 1.0;
        }
        for (int k = 0; k < 4; ++k)
            if (!near(ply.get(vi, names[k]), expect[k], 1e-6))
                fail("rot == wxyz(qz180 (x) quat) (degenerate -> rotated identity)");
    }

    // Covariance (sign-free quat check): decoded Sigma must equal
    // Rz180 . Sigma_eff . Rz180^T, Sigma_eff from the original quat and the
    // effective (factored, clamped) scales. Rz180 = diag(-1,-1,1).
    {
        float covGot[9], covSrc[9];
        const float decodedQuatXyzw[4] = { ply.get(vi, "rot_1"), ply.get(vi, "rot_2"),
                                           ply.get(vi, "rot_3"), ply.get(vi, "rot_0") };
        float decodedScale[3];
        for (int k = 0; k < 3; ++k) {
            const char *names[3] = { "scale_0", "scale_1", "scale_2" };
            decodedScale[k] = float(std::exp(double(ply.get(vi, names[k]))));
        }
        float effScaleF[3];
        for (int k = 0; k < 3; ++k)
            effScaleF[k] = float(effScale[k]);
        splatCovariance(decodedQuatXyzw, decodedScale, covGot);
        splatCovariance(sp.quat, effScaleF, covSrc);
        const double sign[3] = { -1.0, -1.0, 1.0 };
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                const double expect = sign[i] * sign[j] * double(covSrc[i * 3 + j]);
                const double got = double(covGot[i * 3 + j]);
                if (std::fabs(got - expect) > 1e-6 + 1e-4 * std::fabs(expect))
                    fail("covariance == Rz180.Sigma.Rz180^T");
            }
        }
    }
}

int main() {
    // --- Synthetic layers: visible A, hidden B, visible C ----------------------
    // A (list index 0): two surviving anisotropic splats (increasing cell keys)
    // plus two opacity-culled ones at unique positions.
    const float aScale1[3] = { 0.01f, 0.02f, 0.03f };
    const float aQuat1[4] = { 1.0f, 2.0f, 3.0f, 4.0f }; // xyzw, non-unit on purpose
    const float aRgb1[3] = { 0.2f, 0.5f, 1.0f };
    const float aNormal1[3] = { 0.0f, 3.0f, 4.0f };     // non-unit on purpose
    const Splat a1 = mkSplat(0.0f, 0.0f, 0.0f, aScale1, aQuat1, aRgb1, 0.5f, aNormal1);

    const float aScale2[3] = { 0.04f, 0.005f, 0.02f };
    const float aQuat2[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
    const float aRgb2[3] = { 0.0f, 0.25f, 0.75f };
    const float aNormal2[3] = { 1.0f, 0.0f, 0.0f };
    const Splat a2 = mkSplat(0.1f, 0.0f, 0.0f, aScale2, aQuat2, aRgb2, 0.8f, aNormal2);

    const float unitScale[3] = { 0.01f, 0.01f, 0.01f };
    const float unitQuat[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
    const float unitRgb[3] = { 1.0f, 1.0f, 1.0f };
    const float unitNormal[3] = { 0.0f, 0.0f, 1.0f };
    const Splat culledAtEps =
        mkSplat(-5.0f, -5.0f, -5.0f, unitScale, unitQuat, unitRgb,
                splatcfg::kEraseCullEps, unitNormal); // == eps -> dropped
    const Splat culledZero =
        mkSplat(-6.0f, -6.0f, -6.0f, unitScale, unitQuat, unitRgb, 0.0f, unitNormal);

    // B (list index 1, hidden): must never appear.
    const Splat b1 = mkSplat(99.0f, 99.0f, 99.0f, unitScale, unitQuat, unitRgb, 1.0f,
                             unitNormal);

    // C (list index 2): the edge-case splat — o=1, zero quat, zero scale,
    // zero normal, out-of-range rgb components (clamped on write).
    const float cScale[3] = { 0.0f, 0.02f, -1.0f };
    const float cQuat[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    const float cRgb[3] = { 1.5f, -0.5f, 0.25f };
    const float cNormal[3] = { 0.0f, 0.0f, 0.0f };
    const Splat c1 = mkSplat(0.2f, 0.0f, 0.0f, cScale, cQuat, cRgb, 1.0f, cNormal);

    auto makeLayer = [](const char *name, bool visible, const std::vector<Splat> &splats) {
        SplatLayer L;
        L.name = name;
        L.visible = visible;
        L.volume.restoreFromSplats(splats);
        return L;
    };

    std::vector<SplatLayer> layerList;
    layerList.push_back(makeLayer("A", true, { a1, a2, culledAtEps, culledZero }));
    layerList.push_back(makeLayer("B", false, { b1 }));
    layerList.push_back(makeLayer("C", true, { c1 }));

    SplatLayers layers;
    layers.replaceAll(std::move(layerList), /*active=*/1, /*nextLayerId=*/4);
    CHECK(layers.activeIndex() == 1, "setup: hidden layer B is active");
    CHECK(layers.count() == 3, "setup: three layers");

    // Export order is list order (A survivors by sorted bucket key, then C) —
    // regardless of which layer is active.
    const std::vector<Splat> expected = { a1, a2, c1 };
    const std::vector<Splat> visible = collectVisibleSplatsForPly(layers);
    CHECK(visible.size() == expected.size(),
          "collect: hidden + opacity-culled splats excluded");
    bool orderOk = visible.size() == expected.size();
    for (size_t i = 0; orderOk && i < expected.size(); ++i)
        orderOk = visible[i].pos[0] == expected[i].pos[0] &&
                  visible[i].pos[1] == expected[i].pos[1] &&
                  visible[i].pos[2] == expected[i].pos[2];
    CHECK(orderOk, "collect: list order A then C (B hidden active does not leak)");

    // Stronger active-last probe: activating A moves it to the END of the
    // composite (C first), but the export order must stay A then C.
    CHECK(layers.setActive(0), "setup: activate A");
    // Composite holds every visible splat (4 in A incl. culled + 1 in C); the
    // opacity filter is export-only.
    CHECK(layers.composite().size() == 5, "composite: 5 visible splats (unfiltered)");
    CHECK(!layers.composite().empty() && layers.composite().front().pos[0] == c1.pos[0],
          "composite: active-last puts C first");
    const std::vector<Splat> visible2 = collectVisibleSplatsForPly(layers);
    bool order2 = visible2.size() == expected.size();
    for (size_t i = 0; order2 && i < expected.size(); ++i)
        order2 = visible2[i].pos[0] == expected[i].pos[0];
    CHECK(order2, "collect: export order ignores active-last composite order");
    CHECK(layers.setActive(1), "setup: restore B active");

    // --- Pure helpers lock the formulas ----------------------------------------
    {
        const float falloffs[5] = { 0.0f, 0.2f, 0.37f, 0.7f, 1.0f };
        for (float f : falloffs) {
            char msg[96];
            std::snprintf(msg, sizeof(msg), "profileScaleFactor(%g) == formula", double(f));
            CHECK(near(plyexport::profileScaleFactor(f), expectedFactor(f), 1e-12), msg);
        }
        // Pinned anchors from the plan (shader band 0.05..0.90).
        CHECK(near(plyexport::profileScaleFactor(0.2f), 2.27, 0.01),
              "profileScaleFactor(Points 0.2) ~= 2.27");
        CHECK(near(plyexport::profileScaleFactor(1.0f), 1.40, 0.01),
              "profileScaleFactor(1) ~= 1.40");
        float baked[3];
        double expect[3];
        plyexport::bakedRgb(a1, baked);
        expectedBaked(a1, expect);
        for (int k = 0; k < 3; ++k)
            CHECK(near(baked[k], expect[k], 1e-6), "bakedRgb(a1) == rgb*diff*ao");
        plyexport::bakedRgb(c1, baked); // zero normal -> (0,0,1) fallback
        expectedBaked(c1, expect);
        for (int k = 0; k < 3; ++k)
            CHECK(near(baked[k], expect[k], 1e-6),
                  "bakedRgb(c1) degenerate normal -> (0,0,1)");
    }

    // --- Serialize + parse (default options: raw bake off + profile on) ----------
    const plyexport::PlyExportOptions defaults{};
    CHECK(!defaults.bakeShading && defaults.compensateProfile,
          "options: raw by default (bake off, profile on)");
    const std::vector<uint8_t> bytes = serializePly(visible);
    const ParsedPly ply = parsePly(bytes);
    CHECK(ply.ok, "parse: header/body consistent");

    const std::vector<std::string> expectHeader = {
        "ply",
        "format binary_little_endian 1.0",
        "element vertex 3",
        "property float x",
        "property float y",
        "property float z",
        "property float nx",
        "property float ny",
        "property float nz",
        "property float f_dc_0",
        "property float f_dc_1",
        "property float f_dc_2",
        "property float opacity",
        "property float scale_0",
        "property float scale_1",
        "property float scale_2",
        "property float rot_0",
        "property float rot_1",
        "property float rot_2",
        "property float rot_3",
        "end_header",
    };
    CHECK(ply.headerLines == expectHeader, "header: exact lines and property order");
    CHECK(ply.properties.size() == plyexport::kVertexFloats, "header: 17 properties");
    CHECK(ply.vertexCount == expected.size(), "header: vertex count == survivors");

    if (ply.ok) {
        for (size_t i = 0; i < expected.size(); ++i)
            checkVertex(ply, i, expected[i], defaults);
        // Hidden / culled positions absent (in ROTATED coordinates: hidden
        // (99,99,99) -> x=-99; culled (-5,..) -> x=5, (-6,..) -> x=6).
        bool absent = true;
        for (size_t i = 0; i < ply.vertexCount; ++i) {
            const float x = ply.get(i, "x");
            absent = absent && x != -99.0f && x != 5.0f && x != 6.0f;
        }
        CHECK(absent, "body: hidden B and culled splats absent");
    }

    // --- All four option combinations ------------------------------------------
    // Orientation (pos/normal/rot/covariance) must hold in every combo;
    // bake/profile expectations switch with the options.
    const plyexport::PlyExportOptions combos[4] = {
        { true, true }, { true, false }, { false, true }, { false, false },
    };
    for (const auto &options : combos) {
        const std::vector<uint8_t> comboBytes = serializePly(visible, options);
        const ParsedPly comboPly = parsePly(comboBytes);
        CHECK(comboPly.ok, "combo: parses");
        if (comboPly.ok) {
            for (size_t i = 0; i < expected.size(); ++i)
                checkVertex(comboPly, i, expected[i], options);
        }
        // Determinism per combination.
        const std::vector<uint8_t> comboBytes2 =
            serializePly(collectVisibleSplatsForPly(layers), options);
        CHECK(comboBytes == comboBytes2,
              "determinism: two serializations byte-identical per combo");
    }
    CHECK(bytes == serializePly(visible, plyexport::PlyExportOptions{ false, true }),
          "defaults: serializePly(visible) == explicit {raw,profile} (pure colour)");

    // --- Profile factor sweep over falloff -------------------------------------
    // Same anisotropic splat at several baked falloffs; scale round-trip
    // must follow factor(falloff) with the option on, verbatim with it off.
    {
        std::vector<Splat> sweep;
        const float falloffs[5] = { 0.0f, 0.2f, 0.37f, 0.7f, 1.0f };
        for (int i = 0; i < 5; ++i) {
            Splat sp = mkSplat(float(i + 1), 0.0f, 0.0f, aScale1, aQuat1, aRgb1, 0.6f,
                              aNormal1);
            sp.falloff = falloffs[i];
            sweep.push_back(sp);
        }
        const plyexport::PlyExportOptions on{ false, true };
        const plyexport::PlyExportOptions off{ false, false };
        const ParsedPly onPly = parsePly(serializePly(sweep, on));
        const ParsedPly offPly = parsePly(serializePly(sweep, off));
        CHECK(onPly.ok && offPly.ok, "sweep: parses");
        if (onPly.ok && offPly.ok) {
            for (size_t i = 0; i < sweep.size(); ++i) {
                checkVertex(onPly, i, sweep[i], on);
                checkVertex(offPly, i, sweep[i], off);
            }
        }
    }

    // --- Empty visible set -------------------------------------------------------
    {
        SplatLayers emptyLayers;
        emptyLayers.replaceAll({ makeLayer("hidden", false, { b1 }) }, 0, 2);
        CHECK(collectVisibleSplatsForPly(emptyLayers).empty(),
              "empty: hidden-only layers collect nothing");
        const std::vector<uint8_t> emptyBytes = serializePly({});
        const ParsedPly emptyPly = parsePly(emptyBytes);
        CHECK(emptyPly.ok, "empty: parses");
        CHECK(emptyPly.vertexCount == 0, "empty: element vertex 0");
        CHECK(emptyPly.body.empty(), "empty: no body floats");
        bool headerOk = emptyPly.headerLines.size() == expectHeader.size();
        for (size_t i = 0; headerOk && i < expectHeader.size(); ++i) {
            const std::string expect =
                (i == 2) ? "element vertex 0" : expectHeader[i];
            headerOk = emptyPly.headerLines[i] == expect;
        }
        CHECK(headerOk, "empty: header exact apart from vertex 0");
        const ParsedPly emptyOff =
            parsePly(serializePly({}, plyexport::PlyExportOptions{ false, false }));
        CHECK(emptyOff.ok && emptyOff.vertexCount == 0 && emptyOff.body.empty(),
              "empty: vertex 0 with options off");
    }

    if (g_fail == 0) {
        std::printf("ply_export_gate: PASS\n");
        return 0;
    }
    std::printf("ply_export_gate: %d FAILURE(S)\n", g_fail);
    return 1;
}
