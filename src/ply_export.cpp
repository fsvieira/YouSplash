#include "ply_export.hpp"

#include "splat_shading.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>

namespace {

// --- Little-endian writers (same style as project_io.cpp) --------------------
void putU32(std::vector<uint8_t> &out, uint32_t v) {
    out.push_back(uint8_t(v & 0xFF));
    out.push_back(uint8_t((v >> 8) & 0xFF));
    out.push_back(uint8_t((v >> 16) & 0xFF));
    out.push_back(uint8_t((v >> 24) & 0xFF));
}
void putF32(std::vector<uint8_t> &out, float v) {
    uint32_t bits = 0;
    std::memcpy(&bits, &v, sizeof(bits));
    putU32(out, bits);
}

// Clamp to [lo, hi]; NaN maps to `lo` (restored data bypasses emission-time
// validation, so a degenerate value must not poison the output).
double clampFinite(double v, double lo, double hi) {
    if (std::isnan(v))
        return lo;
    if (v < lo)
        return lo;
    if (v > hi)
        return hi;
    return v;
}

void putShDc(std::vector<uint8_t> &out, float rgb) {
    const double c = clampFinite(double(rgb), 0.0, 1.0);
    putF32(out, float((c - 0.5) / plyexport::kShC0));
}

void putOpacityLogit(std::vector<uint8_t> &out, float opacity) {
    const double eps = plyexport::kOpacityEps;
    const double o = clampFinite(double(opacity), eps, 1.0 - eps);
    putF32(out, float(std::log(o / (1.0 - o))));
}

void putLogScale(std::vector<uint8_t> &out, float scale) {
    double s = double(scale);
    if (std::isnan(s) || s < plyexport::kMinScale)
        s = plyexport::kMinScale;
    putF32(out, float(std::log(s)));
}

// Renormalized normal; a (near-)zero vector is written as 0,0,0, not fabricated.
void putNormal(std::vector<uint8_t> &out, const Splat &sp) {
    const double x = sp.normal[0], y = sp.normal[1], z = sp.normal[2];
    const double len = std::sqrt(x * x + y * y + z * z);
    if (!(len > plyexport::kVectorEps)) {
        putF32(out, 0.0f);
        putF32(out, 0.0f);
        putF32(out, 0.0f);
        return;
    }
    putF32(out, float(x / len));
    putF32(out, float(y / len));
    putF32(out, float(z / len));
}

// Quaternion reordered xyzw -> wxyz, renormalized; degenerate -> identity.
void putRot(std::vector<uint8_t> &out, const Splat &sp) {
    const double x = sp.quat[0], y = sp.quat[1], z = sp.quat[2], w = sp.quat[3];
    const double len = std::sqrt(x * x + y * y + z * z + w * w);
    if (!(len > plyexport::kVectorEps)) {
        putF32(out, 1.0f); // rot_0 = w
        putF32(out, 0.0f);
        putF32(out, 0.0f);
        putF32(out, 0.0f);
        return;
    }
    putF32(out, float(w / len));
    putF32(out, float(x / len));
    putF32(out, float(y / len));
    putF32(out, float(z / len));
}

} // namespace

namespace plyexport {

double profileScaleFactor(float falloff) {
    const double f = clampFinite(double(falloff), 0.0, 1.0);
    const double e = kEdgeBandMin + (kEdgeBandMax - kEdgeBandMin) * f;
    return kQuadSigmaRadius * (1.0 - e / 2.0) / kGaussianHalfMaxSigma;
}

void bakedRgb(const Splat &sp, float outRgb[3]) {
    // Normalized splat normal; degenerate -> (0,0,1), mirroring the
    // fallback in shaders/splat.vert:116-118.
    double nx = double(sp.normal[0]), ny = double(sp.normal[1]), nz = double(sp.normal[2]);
    const double nlen = std::sqrt(nx * nx + ny * ny + nz * nz);
    if (nlen > kVectorEps) {
        nx /= nlen;
        ny /= nlen;
        nz /= nlen;
    } else {
        nx = 0.0;
        ny = 0.0;
        nz = 1.0;
    }
    // Canonical light, normalized from the raw model-space vector.
    const double llen = std::sqrt(kCanonicalLight[0] * kCanonicalLight[0] +
                                  kCanonicalLight[1] * kCanonicalLight[1] +
                                  kCanonicalLight[2] * kCanonicalLight[2]);
    const double lx = kCanonicalLight[0] / llen;
    const double ly = kCanonicalLight[1] / llen;
    const double lz = kCanonicalLight[2] / llen;
    const double ndl = nx * lx + ny * ly + nz * lz;
    const double aoClamped = clampFinite(double(sp.ao), 0.0, 1.0);
    // Already strength-mixed AO (the neutralShade contract); the neutral
    // AO attenuation is applied inside neutralShade.
    const double ao = 1.0 + (aoClamped - 1.0) * double(splatcfg::kAoStrength);
    const double shade = double(splatshading::neutralShade(float(ndl), float(ao)));
    for (int k = 0; k < 3; ++k)
        outRgb[k] = float(double(sp.rgb[k]) * shade);
}

} // namespace plyexport

std::vector<Splat> collectVisibleSplatsForPly(const SplatLayers &layers) {
    std::vector<Splat> out;
    out.reserve(layers.visibleSplats());
    for (size_t i = 0; i < layers.count(); ++i) {
        const SplatLayer &L = layers.layer(i);
        if (!L.visible)
            continue;
        // Buckets by sorted cell key ascending (never iterate the unordered_map
        // directly); within-bucket order is preserved.
        std::vector<int64_t> keys;
        keys.reserve(L.volume.buckets().size());
        for (const auto &kv : L.volume.buckets())
            keys.push_back(kv.first);
        std::sort(keys.begin(), keys.end());
        for (int64_t k : keys) {
            for (const Splat &sp : L.volume.buckets().at(k)) {
                if (sp.opacity > splatcfg::kEraseCullEps)
                    out.push_back(sp);
            }
        }
    }
    return out;
}

std::vector<uint8_t> serializePly(std::span<const Splat> visible,
                                  plyexport::PlyExportOptions options) {
    std::string header = "ply\n";
    header += "format binary_little_endian 1.0\n";
    header += "element vertex " + std::to_string(visible.size()) + "\n";
    header += "property float x\n";
    header += "property float y\n";
    header += "property float z\n";
    header += "property float nx\n";
    header += "property float ny\n";
    header += "property float nz\n";
    header += "property float f_dc_0\n";
    header += "property float f_dc_1\n";
    header += "property float f_dc_2\n";
    header += "property float opacity\n";
    header += "property float scale_0\n";
    header += "property float scale_1\n";
    header += "property float scale_2\n";
    header += "property float rot_0\n";
    header += "property float rot_1\n";
    header += "property float rot_2\n";
    header += "property float rot_3\n";
    header += "end_header\n";

    std::vector<uint8_t> out;
    out.reserve(header.size() + visible.size() * plyexport::kVertexFloats * sizeof(float));
    out.insert(out.end(), header.begin(), header.end());

    for (const Splat &sp : visible) {
        // Per-splat copy (input untouched): (a) bake colour from the
        // original splat, (b) profile scale factor, (c) Rz(180 deg).
        Splat t = sp;
        if (options.bakeShading) {
            float baked[3];
            plyexport::bakedRgb(sp, baked);
            for (int k = 0; k < 3; ++k)
                t.rgb[k] = baked[k];
        }
        if (options.compensateProfile) {
            const double factor = plyexport::profileScaleFactor(sp.falloff);
            for (int k = 0; k < 3; ++k)
                t.scale[k] = float(double(sp.scale[k]) * factor);
        }
        // Rz(180 deg): proper rotation diag(-1,-1,1), always applied.
        t.pos[0] = -sp.pos[0];
        t.pos[1] = -sp.pos[1];
        t.pos[2] = sp.pos[2];
        t.normal[0] = -sp.normal[0];
        t.normal[1] = -sp.normal[1];
        t.normal[2] = sp.normal[2];
        {
            const double qx = sp.quat[0], qy = sp.quat[1], qz = sp.quat[2], qw = sp.quat[3];
            const double len = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
            if (len > plyexport::kVectorEps) {
                // quat' = qz180 (x) quat, qz180(xyzw) = (0,0,1,0).
                t.quat[0] = float(-qy);
                t.quat[1] = float(qx);
                t.quat[2] = float(qw);
                t.quat[3] = float(-qz);
            } else {
                // Degenerate -> rotated identity: qz180 (x) identity = qz180.
                t.quat[0] = 0.0f;
                t.quat[1] = 0.0f;
                t.quat[2] = 1.0f;
                t.quat[3] = 0.0f;
            }
        }
        // (d) Existing writers, including their clamps/renormalisation.
        // The profile factor multiplies before putLogScale's kMinScale guard.
        putF32(out, t.pos[0]);
        putF32(out, t.pos[1]);
        putF32(out, t.pos[2]);
        putNormal(out, t);
        for (int k = 0; k < 3; ++k)
            putShDc(out, t.rgb[k]);
        putOpacityLogit(out, t.opacity);
        for (int k = 0; k < 3; ++k)
            putLogScale(out, t.scale[k]);
        putRot(out, t);
    }
    return out;
}
