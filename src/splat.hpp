#pragma once

// Persistent splat primitive + the math shared by the CPU source of truth, the
// GPU shaders and the Qt-free gates. A splat is an oriented anisotropic Gaussian
// with diffuse RGB, opacity, a surface normal, a baked AO and baked relief
// (no SH):
// pos(3) + scale(3) + quat(4) + rgb(3) + opacity(1) + falloff(1) + normal(3) +
// ao(1) + relief(1) = 20 floats.
//
// Two CPU-side operations live here so the gates can validate them without Qt or
// Vulkan:
//   * splatCovariance(): Σ = R·diag(scale²)·Rᵀ from the orientation quaternion.
//     The 3DGS shaders project this 3D covariance to a 2D screen covariance (EWA)
//     and evaluate the Gaussian; the CPU reference in splat_project_gate mirrors
//     that projection formula exactly.
//   * combineSplats(): a weighted (opacity/volume) merge using the parallel-axis
//     theorem, re-encoding the combined covariance back into (quat, scale) via a
//     symmetric 3x3 eigen solve. Used by the 2nd-cut merge; kept here so the
//     covariance gate can assert centroid/mass/color conservation.

#include "splat_config.hpp"

#include <cmath>

// One persistent splat (20 floats, tightly packed for the GPU buffer).
struct Splat {
    float pos[3];    // model-space center
    float scale[3];  // per-axis standard deviation (world units)
    float quat[4];   // orientation quaternion (x, y, z, w), unit length
    float rgb[3];    // diffuse color, linear 0..1
    float opacity;   // 0..1
    float falloff;   // edge softness s in [0,1] (Dureza, baked per splat)
    float normal[3]; // model-space surface normal (unit), for matcap/neutral shading
    float ao;        // baked ambient occlusion in [0,1] (1 = open, low = crevice)
    float relief;    // baked per-splat normal-dome amount in [0,1] (Relevo, offset 19)
};

// 3x3 rotation matrix (row-major) from a unit quaternion (x,y,z,w).
inline void splatQuatToMat3(const float q[4], float R[9]) {
    const float x = q[0], y = q[1], z = q[2], w = q[3];
    const float n = std::sqrt(x * x + y * y + z * z + w * w);
    const float s = n > 1e-12f ? 1.0f / n : 0.0f;
    const float xx = x * s, yy = y * s, zz = z * s, ww = w * s;
    R[0] = 1.0f - 2.0f * (yy * yy + zz * zz);
    R[1] = 2.0f * (xx * yy - zz * ww);
    R[2] = 2.0f * (xx * zz + yy * ww);
    R[3] = 2.0f * (xx * yy + zz * ww);
    R[4] = 1.0f - 2.0f * (xx * xx + zz * zz);
    R[5] = 2.0f * (yy * zz - xx * ww);
    R[6] = 2.0f * (xx * zz - yy * ww);
    R[7] = 2.0f * (yy * zz + xx * ww);
    R[8] = 1.0f - 2.0f * (xx * xx + yy * yy);
}

// Σ = R·diag(scale²)·Rᵀ (row-major 3x3) from a splat's quat + scale.
inline void splatCovariance(const float quat[4], const float scale[3], float cov[9]) {
    float R[9];
    splatQuatToMat3(quat, R);
    const float s2[3] = { scale[0] * scale[0], scale[1] * scale[1], scale[2] * scale[2] };
    // cov = R * diag(s2) * R^T. Column j of R scaled by s2[j], then dot with rows.
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            float acc = 0.0f;
            for (int k = 0; k < 3; ++k)
                acc += R[i * 3 + k] * s2[k] * R[j * 3 + k];
            cov[i * 3 + j] = acc;
        }
    }
}

// Cyclic Jacobi eigen-decomposition of a symmetric 3x3 matrix (row-major `a`).
// On return `eval` holds the eigenvalues (ascending) and `evec` the corresponding
// orthonormal eigenvectors as columns (row-major: column k is evec[0..2][k]).
// Deterministic (fixed sweep count) so the covariance gate is reproducible.
inline void splatEigenSym3(const float a[9], float eval[3], float evec[9]) {
    float A[9];
    for (int i = 0; i < 9; ++i) A[i] = a[i];
    float V[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
    for (int sweep = 0; sweep < 16; ++sweep) {
        // Sum of off-diagonal magnitudes; stop when negligible.
        float off = std::fabs(A[1]) + std::fabs(A[2]) + std::fabs(A[5]);
        if (off < 1e-18f)
            break;
        for (int p = 0; p < 2; ++p) {
            for (int q = p + 1; q < 3; ++q) {
                const float apq = A[p * 3 + q];
                if (std::fabs(apq) < 1e-30f)
                    continue;
                const float app = A[p * 3 + p];
                const float aqq = A[q * 3 + q];
                const float phi = 0.5f * std::atan2(2.0f * apq, aqq - app);
                const float c = std::cos(phi), s = std::sin(phi);
                // Rotate A: A' = J^T A J for the (p,q) plane.
                for (int k = 0; k < 3; ++k) {
                    const float akp = A[k * 3 + p];
                    const float akq = A[k * 3 + q];
                    A[k * 3 + p] = c * akp - s * akq;
                    A[k * 3 + q] = s * akp + c * akq;
                }
                for (int k = 0; k < 3; ++k) {
                    const float apk = A[p * 3 + k];
                    const float aqk = A[q * 3 + k];
                    A[p * 3 + k] = c * apk - s * aqk;
                    A[q * 3 + k] = s * apk + c * aqk;
                }
                for (int k = 0; k < 3; ++k) {
                    const float vkp = V[k * 3 + p];
                    const float vkq = V[k * 3 + q];
                    V[k * 3 + p] = c * vkp - s * vkq;
                    V[k * 3 + q] = s * vkp + c * vkq;
                }
            }
        }
    }
    // Sort eigenvalues ascending, permuting eigenvector columns to match.
    int order[3] = { 0, 1, 2 };
    for (int i = 0; i < 3; ++i)
        for (int j = i + 1; j < 3; ++j)
            if (A[order[j] * 3 + order[j]] < A[order[i] * 3 + order[i]]) {
                const int t = order[i]; order[i] = order[j]; order[j] = t;
            }
    for (int k = 0; k < 3; ++k) {
        eval[k] = A[order[k] * 3 + order[k]];
        for (int r = 0; r < 3; ++r)
            evec[r * 3 + k] = V[r * 3 + order[k]];
    }
}

// Build a (quat, scale) that reconstructs a symmetric covariance `cov` (row-major):
// eigen-decompose, scale = sqrt(eigenvalue), quat = eigenvector matrix → quaternion.
inline void splatCovarianceToQuatScale(const float cov[9], float quat[4], float scale[3]) {
    float eval[3], evec[9];
    splatEigenSym3(cov, eval, evec);
    // Ensure a proper rotation (det +1): a reflection would break the quaternion
    // extraction. Negating one eigenvector column leaves R*diag*R^T unchanged.
    const float det = evec[0] * (evec[4] * evec[8] - evec[5] * evec[7]) -
                      evec[1] * (evec[3] * evec[8] - evec[5] * evec[6]) +
                      evec[2] * (evec[3] * evec[7] - evec[4] * evec[6]);
    if (det < 0.0f) {
        evec[2] = -evec[2];
        evec[5] = -evec[5];
        evec[8] = -evec[8];
    }
    for (int k = 0; k < 3; ++k)
        scale[k] = std::sqrt(std::max(0.0f, eval[k]));
    // Rotation matrix whose columns are the eigenvectors → quaternion (Shepperd).
    const float m00 = evec[0], m01 = evec[1], m02 = evec[2];
    const float m10 = evec[3], m11 = evec[4], m12 = evec[5];
    const float m20 = evec[6], m21 = evec[7], m22 = evec[8];
    const float tr = m00 + m11 + m22;
    float x, y, z, w;
    if (tr > 0.0f) {
        const float S = std::sqrt(tr + 1.0f) * 2.0f;
        w = 0.25f * S; x = (m21 - m12) / S; y = (m02 - m20) / S; z = (m10 - m01) / S;
    } else if (m00 > m11 && m00 > m22) {
        const float S = std::sqrt(1.0f + m00 - m11 - m22) * 2.0f;
        w = (m21 - m12) / S; x = 0.25f * S; y = (m01 + m10) / S; z = (m02 + m20) / S;
    } else if (m11 > m22) {
        const float S = std::sqrt(1.0f + m11 - m00 - m22) * 2.0f;
        w = (m02 - m20) / S; x = (m01 + m10) / S; y = 0.25f * S; z = (m12 + m21) / S;
    } else {
        const float S = std::sqrt(1.0f + m22 - m00 - m11) * 2.0f;
        w = (m10 - m01) / S; x = (m02 + m20) / S; y = (m12 + m21) / S; z = 0.25f * S;
    }
    quat[0] = x; quat[1] = y; quat[2] = z; quat[3] = w;
}

// Orthonormal tangent basis (t, b) around a unit normal `n` (deterministic):
// t ⟂ n, b = n × t. Used to build synthetic normals around a view direction.
inline void splatTangentBasis(const float n[3], float t[3], float b[3]) {
    // Pick the world axis least aligned with n so the cross product is stable.
    float a[3] = { 0.0f, 0.0f, 1.0f };
    if (std::fabs(n[2]) > 0.9f) { a[0] = 1.0f; a[1] = 0.0f; a[2] = 0.0f; }
    float tx = a[1] * n[2] - a[2] * n[1];
    float ty = a[2] * n[0] - a[0] * n[2];
    float tz = a[0] * n[1] - a[1] * n[0];
    const float l = std::sqrt(tx * tx + ty * ty + tz * tz);
    if (l < 1e-12f) { t[0] = 1.0f; t[1] = 0.0f; t[2] = 0.0f; }
    else { t[0] = tx / l; t[1] = ty / l; t[2] = tz / l; }
    b[0] = n[1] * t[2] - n[2] * t[1];
    b[1] = n[2] * t[0] - n[0] * t[2];
    b[2] = n[0] * t[1] - n[1] * t[0];
}

// Unit quaternion (x,y,z,w) rotating +Z onto the unit vector `n` (the shortest
// arc). Deterministic; used to orient a splat's local +Z (the dome axis) to the
// surface normal. Falls back to a 180-degree flip about X for n ~= -Z.
inline void quatFromZTo(const float n[3], float q[4]) {
    const float l = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    float nz = l > 1e-12f ? n[0] / l : 0.0f;
    float ny = l > 1e-12f ? n[1] / l : 0.0f;
    float nzz = l > 1e-12f ? n[2] / l : 1.0f;
    // axis = Z x n = (-n.y, n.x, 0); angle = acos(n.z).
    float ax = -ny, ay = nz, az = 0.0f;
    const float al = std::sqrt(ax * ax + ay * ay + az * az);
    if (al < 1e-8f) {
        // n parallel to +/-Z.
        if (nzz >= 0.0f) { q[0] = 0.0f; q[1] = 0.0f; q[2] = 0.0f; q[3] = 1.0f; }
        else             { q[0] = 1.0f; q[1] = 0.0f; q[2] = 0.0f; q[3] = 0.0f; }
        return;
    }
    ax /= al; ay /= al;
    const float ang = std::acos(std::max(-1.0f, std::min(1.0f, nzz)));
    const float s = std::sin(0.5f * ang), c = std::cos(0.5f * ang);
    q[0] = ax * s; q[1] = ay * s; q[2] = 0.0f; q[3] = c;
}

// Random unit normal in the hemisphere around unit `n` from two hashes h1,h2 in
// [0,1]: h2 -> polar (1 = along n, 0 = rim), h1 -> azimuth. Deterministic in
// (n, h1, h2); used by the free spray brush for a 3D grain look.
inline void splatHemisphereNormal(const float n[3], float h1, float h2, float out[3]) {
    float t[3], b[3];
    splatTangentBasis(n, t, b);
    const float cosT = std::max(0.0f, std::min(1.0f, h2));
    const float sinT = std::sqrt(std::max(0.0f, 1.0f - cosT * cosT));
    const float az = 6.28318530717958647692f * h1;
    const float ca = std::cos(az), sa = std::sin(az);
    out[0] = t[0] * ca * sinT + b[0] * sa * sinT + n[0] * cosT;
    out[1] = t[1] * ca * sinT + b[1] * sa * sinT + n[1] * cosT;
    out[2] = t[2] * ca * sinT + b[2] * sa * sinT + n[2] * cosT;
}

// Model-space normal of a depth sheet from its screen-space gradients. `tx`/`ty`
// are the model-space surface tangents per screen pixel (d pos/d sx, d pos/d sy);
// `dsdx`/`dsdy` are the sheet depth gradients (along `planeN`) per screen pixel.
// Returns a unit normal oriented toward `planeN` (== planeN for a flat sheet).
inline void splatSheetNormal(const float dsdx, const float dsdy, const float planeN[3],
                             const float tx[3], const float ty[3], float out[3]) {
    const float dtx = tx[0] * planeN[0] + tx[1] * planeN[1] + tx[2] * planeN[2];
    const float dty = ty[0] * planeN[0] + ty[1] * planeN[1] + ty[2] * planeN[2];
    const float dpx[3] = { tx[0] + planeN[0] * (dsdx - dtx),
                           tx[1] + planeN[1] * (dsdx - dtx),
                           tx[2] + planeN[2] * (dsdx - dtx) };
    const float dpy[3] = { ty[0] + planeN[0] * (dsdy - dty),
                           ty[1] + planeN[1] * (dsdy - dty),
                           ty[2] + planeN[2] * (dsdy - dty) };
    float n[3] = { dpx[1] * dpy[2] - dpx[2] * dpy[1],
                   dpx[2] * dpy[0] - dpx[0] * dpy[2],
                   dpx[0] * dpy[1] - dpx[1] * dpy[0] };
    const float l = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    if (l < 1e-12f) { out[0] = planeN[0]; out[1] = planeN[1]; out[2] = planeN[2]; return; }
    n[0] /= l; n[1] /= l; n[2] /= l;
    if (n[0] * planeN[0] + n[1] * planeN[1] + n[2] * planeN[2] < 0.0f) {
        n[0] = -n[0]; n[1] = -n[1]; n[2] = -n[2];
    }
    out[0] = n[0]; out[1] = n[1]; out[2] = n[2];
}

// Blend a coherent fallback normal with a surface (neighbor-PCA) normal by
// `conf` in [0,1]: orient `surfN` toward `fallback` (flip when dot < 0, sign of
// an eigenvector is arbitrary), then out = normalize(fallback + (surfN -
// fallback) * conf). Degenerate blended sum -> fallback. At conf 0 this returns
// the (normalized) fallback exactly; at conf 1 the oriented surface normal.
// Aliasing-safe (inputs are copied first).
inline void blendSplatNormal(const float fallback[3], const float surfN[3], float conf, float out[3]) {
    const float fb[3] = { fallback[0], fallback[1], fallback[2] };
    float sn[3] = { surfN[0], surfN[1], surfN[2] };
    const float c = std::max(0.0f, std::min(1.0f, conf));
    if (sn[0] * fb[0] + sn[1] * fb[1] + sn[2] * fb[2] < 0.0f) {
        sn[0] = -sn[0]; sn[1] = -sn[1]; sn[2] = -sn[2];
    }
    float v[3] = { fb[0] + (sn[0] - fb[0]) * c,
                   fb[1] + (sn[1] - fb[1]) * c,
                   fb[2] + (sn[2] - fb[2]) * c };
    const float l = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (!(l > 1e-12f) || !std::isfinite(l)) {
        out[0] = fb[0]; out[1] = fb[1]; out[2] = fb[2];
        return;
    }
    out[0] = v[0] / l; out[1] = v[1] / l; out[2] = v[2] / l;
}

// Weighted merge of `n` splats (opacity/volume weighted, parallel-axis theorem).
// The combined covariance is re-encoded into (quat, scale); color is the weighted
// mean; opacity saturates (source-over composition 1 - Π(1 - op_i)). Deterministic
// (pairwise order-independent up to float rounding). Used by the 2nd-cut merge.
inline Splat combineSplats(const Splat *s, int n) {
    Splat out{};
    if (!s || n <= 0)
        return out;
    double wsum = 0.0;
    double c[3] = { 0.0, 0.0, 0.0 };
    double col[3] = { 0.0, 0.0, 0.0 };
    double nrm[3] = { 0.0, 0.0, 0.0 };
    double aoSum = 0.0;
    double reliefSum = 0.0;
    double opSat = 1.0;
    for (int i = 0; i < n; ++i) {
        const double vol = double(s[i].scale[0]) * s[i].scale[1] * s[i].scale[2];
        const double w = double(s[i].opacity) * std::max(vol, 1e-12);
        wsum += w;
        for (int k = 0; k < 3; ++k) {
            c[k] += w * s[i].pos[k];
            col[k] += w * s[i].rgb[k];
            nrm[k] += w * s[i].normal[k];
        }
        aoSum += w * s[i].ao;
        reliefSum += w * s[i].relief;
        opSat *= (1.0 - double(s[i].opacity));
    }
    if (wsum <= 0.0) {
        out = s[0];
        return out;
    }
    for (int k = 0; k < 3; ++k) {
        out.pos[k] = float(c[k] / wsum);
        out.rgb[k] = float(col[k] / wsum);
    }
    // Combined AO: weighted mean (deterministic).
    out.ao = float(aoSum / wsum);
    // Combined relief: weighted mean, same weights as AO (deterministic).
    out.relief = float(reliefSum / wsum);
    // Combined normal: weighted mean, re-normalized (deterministic).
    double nl = std::sqrt(nrm[0] * nrm[0] + nrm[1] * nrm[1] + nrm[2] * nrm[2]);
    if (nl > 1e-12) {
        out.normal[0] = float(nrm[0] / nl);
        out.normal[1] = float(nrm[1] / nl);
        out.normal[2] = float(nrm[2] / nl);
    } else {
        for (int k = 0; k < 3; ++k) out.normal[k] = s[0].normal[k];
    }
    out.opacity = float(1.0 - opSat);
    // Combined covariance: weighted sum of (Σ_i + (p_i - c)(p_i - c)^T).
    double cov[9] = { 0, 0, 0, 0, 0, 0, 0, 0, 0 };
    for (int i = 0; i < n; ++i) {
        const double vol = double(s[i].scale[0]) * s[i].scale[1] * s[i].scale[2];
        const double w = double(s[i].opacity) * std::max(vol, 1e-12);
        float ci[9];
        splatCovariance(s[i].quat, s[i].scale, ci);
        const double d[3] = { double(s[i].pos[0]) - c[0], double(s[i].pos[1]) - c[1],
                              double(s[i].pos[2]) - c[2] };
        for (int r = 0; r < 3; ++r)
            for (int q = 0; q < 3; ++q)
                cov[r * 3 + q] += w * (double(ci[r * 3 + q]) + d[r] * d[q]);
    }
    float covf[9];
    for (int i = 0; i < 9; ++i)
        covf[i] = float(cov[i] / wsum);
    float q[4], sc[3];
    splatCovarianceToQuatScale(covf, q, sc);
    for (int k = 0; k < 4; ++k) out.quat[k] = q[k];
    for (int k = 0; k < 3; ++k) out.scale[k] = sc[k];
    return out;
}

// Local frame of a splat cloud: volume/opacity-weighted centroid, the mean-plane
// normal (smallest-eigenvalue direction of the combined covariance) and the
// per-axis standard deviations. Used by the splat "cola" (add-mass) brush to grow
// new splats along the local normal. Qt-free so the frame gate can validate it.
struct SplatFrame {
    float center[3] = { 0.0f, 0.0f, 0.0f };
    float normal[3] = { 0.0f, 0.0f, 1.0f }; // unit, smallest-eigenvalue direction
    float scale[3]  = { 0.0f, 0.0f, 0.0f }; // sqrt eigenvalues (ascending)
    float radius    = 0.0f;                 // characteristic extent (max scale)
    int   count     = 0;
    bool  valid     = false;                // enough splats for a defined plane
};

// Build the local frame of `n` splats. `fallbackNormal` is used (and the computed
// normal is oriented toward it, so the sign is deterministic) when the cloud is too
// small or too isotropic for a stable mean plane. Weights are opacity*volume, the
// same as combineSplats, so the centroid matches a merge.
inline SplatFrame splatLocalFrame(const Splat *s, int n, const float fallbackNormal[3]) {
    SplatFrame f;
    if (fallbackNormal)
        for (int k = 0; k < 3; ++k) f.normal[k] = fallbackNormal[k];
    if (!s || n <= 0)
        return f;
    f.count = n;

    double wsum = 0.0;
    double c[3] = { 0.0, 0.0, 0.0 };
    for (int i = 0; i < n; ++i) {
        const double vol = double(s[i].scale[0]) * s[i].scale[1] * s[i].scale[2];
        const double w = double(s[i].opacity) * std::max(vol, 1e-12);
        wsum += w;
        for (int k = 0; k < 3; ++k) c[k] += w * s[i].pos[k];
    }
    if (!(wsum > 0.0)) {
        // Degenerate (all opacity/volume 0): fall back to equal weights.
        wsum = double(n);
        for (int k = 0; k < 3; ++k) c[k] = 0.0;
        for (int i = 0; i < n; ++i)
            for (int k = 0; k < 3; ++k) c[k] += s[i].pos[k];
    }
    const double mean[3] = { c[0] / wsum, c[1] / wsum, c[2] / wsum };
    for (int k = 0; k < 3; ++k) f.center[k] = float(mean[k]);

    // Combined covariance (weighted, parallel-axis theorem).
    double cov[9] = { 0, 0, 0, 0, 0, 0, 0, 0, 0 };
    for (int i = 0; i < n; ++i) {
        const double vol = double(s[i].scale[0]) * s[i].scale[1] * s[i].scale[2];
        const double w = double(s[i].opacity) * std::max(vol, 1e-12);
        float ci[9];
        splatCovariance(s[i].quat, s[i].scale, ci);
        const double d[3] = { double(s[i].pos[0]) - mean[0], double(s[i].pos[1]) - mean[1],
                              double(s[i].pos[2]) - mean[2] };
        for (int r = 0; r < 3; ++r)
            for (int q = 0; q < 3; ++q)
                cov[r * 3 + q] += w * (double(ci[r * 3 + q]) + d[r] * d[q]);
    }
    float covf[9];
    for (int i = 0; i < 9; ++i)
        covf[i] = float(cov[i] / wsum);

    float eval[3], evec[9];
    splatEigenSym3(covf, eval, evec);
    // Eigenvalues ascending: column 0 (smallest) is the mean-plane normal.
    float nrm[3] = { evec[0], evec[3], evec[6] };
    float nl = std::sqrt(nrm[0] * nrm[0] + nrm[1] * nrm[1] + nrm[2] * nrm[2]);
    if (nl > 1e-12f) {
        nrm[0] /= nl; nrm[1] /= nl; nrm[2] /= nl;
    } else {
        nrm[0] = 0.0f; nrm[1] = 0.0f; nrm[2] = 1.0f;
    }
    // Orient toward the fallback so the offset direction is deterministic.
    if (fallbackNormal &&
        (nrm[0] * fallbackNormal[0] + nrm[1] * fallbackNormal[1] + nrm[2] * fallbackNormal[2]) < 0.0f) {
        nrm[0] = -nrm[0]; nrm[1] = -nrm[1]; nrm[2] = -nrm[2];
    }
    for (int k = 0; k < 3; ++k) {
        f.normal[k] = nrm[k];
        f.scale[k] = std::sqrt(std::max(0.0f, eval[k]));
    }
    f.radius = std::max(f.scale[0], std::max(f.scale[1], f.scale[2]));
    // A mean plane is well-defined only with >=3 splats and a clear thin axis.
    f.valid = (n >= 3) && (f.scale[2] > 1e-6f) && (f.scale[0] < 0.5f * f.scale[2]);
    // Invalid cloud (too small / isotropic): the mean plane is meaningless, so the
    // caller must use the fallback normal.
    if (!f.valid && fallbackNormal)
        for (int k = 0; k < 3; ++k) f.normal[k] = fallbackNormal[k];
    return f;
}