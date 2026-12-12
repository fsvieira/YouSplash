#include "main_window.hpp"
#include "debug_log.hpp"
#include "mask.hpp"
#include "math.hpp"
#include "projection.hpp"
#include "splat_glue.hpp"
#include "splat_modifier.hpp"
#include "splat_oracle.hpp"
#include "splat_smooth.hpp"
#include "spray.hpp"

#include <QVulkanFunctions>
#include <QFile>
#include <QKeyEvent>
#include <QMatrix4x4>
#include <QMouseEvent>
#include <QSize>
#include <QVector3D>
#include <QWheelEvent>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <unordered_set>
#include <vector>

// The camera sits on +Z at a runtime distance `camDist` (zoom) and the scene is
// orbited by rotating the model, so a plane at the origin with identity
// orientation always faces the camera. The view matrix is a pure translation,
// hence view-space normal == world-space normal.
static const float kFovDeg = 45.0f;

// Fixed world-space thickness of an extruded stroke plank.
static const float kThickness = 0.02f;

// kRefCamDist (the reference camera distance / fallback paint depth) lives in
// projection.hpp alongside the trackball radius helper, so the app and the
// standalone gates share one definition.

// Glue mode (Draw) commit-time post-process. The contact set is sphere-traced
// under the stroke samples; the fitted plane is the tangent patch where the paint
// lands. The free ends are tapered and capped so the new mass reads as a smooth
// continuation of the piece instead of a floating plank.
static const size_t kGlueMaxSamples = 256;       // contact-set raycasts per commit
static const size_t kGlueMaxStampSamples = 512;  // max polyline points sent to the stamp
static const float  kGlueMaxExtension = 6.0f;    // free-end cap, in brush diameters
static const float  kGlueTaperMin = 0.5f;        // width factor at the free end
static const float  kGlueMaxPaintDepth = 8.0f;   // safety clamp for ray-plane t

// Blend mode: the C1 smooth-min fillet radius is capped to the empty sentinel
// (the stroke field saturates at kEmpty, so a larger blend would eat the halo).
static const float  kBlendMax = sdfcfg::kEmpty;  // 0.01 world (~4 voxels)

// Glue "Suavidade" (smoothness) parameter, s in [0,1]: 0 = the plain clay tube
// (cord), 1 = a fatter, more buried, more relaxed tube (smooth swell that still
// fills empty space and never recolors the existing surface). s=0 is bit-for-bit
// the historical clay (radius x1, burial 0.5, 24 iters, beta 0.1).
static const float  kSmoothRadiusGain = 0.8f;    // radius *= 1 + gain*s
static const float  kSmoothBuryGain   = 0.35f;   // burial = 0.5 + gain*s
static const float  kSmoothIterGain   = 60.0f;   // relax iters = 24 + gain*s
static const float  kSmoothBetaGain   = 0.2f;    // relax beta  = 0.1 + gain*s

// Metaball mode: compact Wyvill kernel support R = kMetaKernelScale * seed radius,
// iso level F = kMetaThreshold, and the seed cap. The 2D region is sampled at
// ~0.6 brush widths (medial-axis NMS in mask::regionSeeds) and capped so the
// per-brick kernel sum stays local and the commit cost is bounded.
static const float  kMetaKernelScale = 2.5f;
static const float  kMetaThreshold   = 0.5f;
static const size_t kMetaMaxSeeds    = 512;

static const float kDeg2Rad = 3.14159265358979323846f / 180.0f;

// Frames an atlas image/image-view/memory survives after being retired by a growth
// before it is destroyed.
static const uint32_t kAtlasRetireFrames = 3;

// Orientation gizmo geometry (device pixels), shared by the draw and hit-test.
static const float kGizmoOff = 60.0f;     // center offset from top/right edges
static const float kGizmoLen = 34.0f;     // axis length
static const float kGizmoHandleR = 8.0f;  // tip handle radius
static const float kGizmoCenterR = 5.0f;  // center disk radius
static const float kGizmoLineHalf = 2.0f; // axis line half-thickness

// Transform (proxy) gizmo geometry (device pixels). Larger than the orientation
// gizmo so the handles are easy to grab. Shared by the CPU draw and hit-test.
static const float kProxyGizmoLen = 60.0f;      // axis arrow / box length
static const float kProxyGizmoHandleR = 9.0f;   // tip (box) half-size
static const float kProxyGizmoCenterR = 7.0f;   // center disk radius
static const float kProxyGizmoLineHalf = 2.5f;  // axis line half-thickness
static const float kProxyRingR = 46.0f;         // rotate ring radius (px)

// Max vertices in the per-frame screen-space line buffer (bbox + gizmo fit easily).
static const uint32_t kLineVertsMax = 16384;

// Projection with a near/far plane adapted to the camera distance and the scene
// bounding radius. `panLen` accounts for a lateral pan offset.
static QMatrix4x4 makeProjection(const QSize &sz, float camDist, float sceneRadius, float panLen)
{
    QMatrix4x4 p;
    const float aspect = sz.height() > 0 ? float(sz.width()) / float(sz.height()) : 1.0f;
    const float nearP = std::max(0.001f, (camDist - sceneRadius) * 0.5f);
    const float farP = camDist + sceneRadius * 2.0f + panLen + kThickness * 2.0f + 0.5f;
    p.perspective(kFovDeg, aspect, nearP, farP);
    return p;
}

static QMatrix4x4 makeView(float camDist)
{
    QMatrix4x4 v;
    v.translate(0.0f, 0.0f, -camDist);
    return v;
}

// Model transform: orbit about `pivot` (model space), bring that pivot to the
// world origin, then translate by the world-space `pan` offset.
// M = T(pan) * rot * T(-pivot).
static QMatrix4x4 makeModelMatrix(const QQuaternion &rot, const QVector3D &pivot,
                                  const QVector3D &pan)
{
    QMatrix4x4 m; // identity; the rotation goes in the upper-left 3x3
    const QMatrix3x3 r = rot.toRotationMatrix();
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            m(i, j) = r(i, j);
    QMatrix4x4 tinv;
    tinv.translate(-pivot);
    QMatrix4x4 tpan;
    tpan.translate(pan);
    return tpan * m * tinv;
}

// Uniform scale that makes the unit quad ([-1,1] at z=0) exactly fill the
// viewport when placed at the origin facing the camera.
static QMatrix4x4 makeFillScale(const QSize &sz, float camDist)
{
    const float aspect = sz.height() > 0 ? float(sz.width()) / float(sz.height()) : 1.0f;
    const float sy = camDist * std::tan(kFovDeg * 0.5f * kDeg2Rad);
    const float sx = sy * aspect;
    QMatrix4x4 s;
    s.scale(sx, sy, 1.0f);
    return s;
}

// World size of one device pixel at distance `d` from the camera.
static float worldPerPx(float d, int viewportH)
{
    if (viewportH <= 0)
        return 0.0f;
    return (2.0f * d * std::tan(kFovDeg * 0.5f * kDeg2Rad)) / float(viewportH);
}

// R8G8B8A8_UNORM reads bytes [R,G,B,A] in little-endian, so pack as
// R | (G<<8) | (B<<16) | (A<<24).
static uint32_t packRgba(const QColor &c)
{
    return uint32_t(c.red()) | (uint32_t(c.green()) << 8) | (uint32_t(c.blue()) << 16) |
           (uint32_t(c.alpha()) << 24);
}

// Unproject a device-pixel screen point (Y-down) onto the camera-facing plane at
// distance `depth` from the camera, in world space (orbit-independent).
static QVector3D screenToWorld(const QPointF &px, float depth, const QSize &sz, float camDist)
{
    const float w = float(sz.width());
    const float h = float(sz.height());
    const float aspect = h > 0.0f ? w / h : 1.0f;
    const float halfH = depth * std::tan(kFovDeg * 0.5f * kDeg2Rad);
    const float halfW = halfH * aspect;
    const float ndcX = 2.0f * float(px.x()) / w - 1.0f;
    const float ndcYgl = 1.0f - 2.0f * float(px.y()) / h; // undo Y-down flip
    return QVector3D(ndcX * halfW, ndcYgl * halfH, camDist - depth);
}

// Project a world-space point to device-pixel screen coords (Y-down). Inverse of
// screenToWorld: the point sits `camDist - w.z()` in front of the fixed camera.
// Returns false (leaving px untouched) when the point is at/behind the camera.
static bool worldToScreen(const QVector3D &w, const QSize &sz, float camDist, QPointF &px)
{
    const float depth = camDist - w.z();
    if (depth <= 1e-4f)
        return false;
    const float width = float(sz.width());
    const float height = float(sz.height());
    const float aspect = height > 0.0f ? width / height : 1.0f;
    const float halfH = depth * std::tan(kFovDeg * 0.5f * kDeg2Rad);
    const float halfW = halfH * aspect;
    if (halfW <= 1e-6f || halfH <= 1e-6f)
        return false;
    const float ndcX = w.x() / halfW;
    const float ndcYgl = w.y() / halfH;
    px = QPointF((ndcX + 1.0f) * 0.5f * width, (1.0f - ndcYgl) * 0.5f * height);
    return true;
}

// World-space unit axes (X/Y/Z), shared by the orientation and proxy gizmos.
static const QVector3D kAxisDirW[3] = {QVector3D(1.0f, 0.0f, 0.0f), QVector3D(0.0f, 1.0f, 0.0f),
                                       QVector3D(0.0f, 0.0f, 1.0f)};

// Distance in device pixels from `p` to the segment [a,b].
static float distToSegPx(const QPointF &p, const QPointF &a, const QPointF &b)
{
    const QPointF ab = b - a;
    const float len2 = float(ab.x() * ab.x() + ab.y() * ab.y());
    float t = 0.0f;
    if (len2 > 1e-6f) {
        const QPointF da = p - a;
        t = float(da.x() * ab.x() + da.y() * ab.y()) / len2;
    }
    t = std::max(0.0f, std::min(1.0f, t));
    const QPointF proj = a + ab * qreal(t);
    const float dx = float(p.x() - proj.x());
    const float dy = float(p.y() - proj.y());
    return std::sqrt(dx * dx + dy * dy);
}

// Screen geometry of the transform gizmo for a given mode, computed once on the
// CPU and shared by the draw and the hit-test (so what is drawn is exactly what
// is clickable). Move/Scale expose one tip per axis; Rotate exposes a projected
// 3D ring per axis (closed loop of kRingSegs samples).
struct ProxyGizmoGeom
{
    static constexpr int kRingSegs = 40;
    bool valid = false;
    QPointF center;              // projected ghost centroid
    QPointF tip[3];              // axis ends (Move arrows / Scale boxes)
    QPointF ring[3][kRingSegs];  // Rotate rings (world-space circles projected)
};

static void proxyGizmoBuild(const QSize &sz, float camDist, const QMatrix4x4 &ghostModel,
                            const QVector3D &centroid, GizmoMode mode, ProxyGizmoGeom &g)
{
    g = ProxyGizmoGeom{};
    const QVector3D cw = ghostModel.map(centroid);
    if (!worldToScreen(cw, sz, camDist, g.center))
        return;
    const float depth = camDist - cw.z();
    const float lenWorld = worldPerPx(depth, sz.height()) * kProxyGizmoLen;
    for (int i = 0; i < 3; ++i) {
        const QVector3D aw = ghostModel.mapVector(kAxisDirW[i]);
        const float l = aw.length();
        const QVector3D tipw = l > 1e-6f ? cw + aw * (lenWorld / l) : cw;
        if (!worldToScreen(tipw, sz, camDist, g.tip[i]))
            return;
    }
    if (mode == GizmoMode::Rotate) {
        const float kPi = 3.14159265358979323846f;
        const float rWorld = worldPerPx(depth, sz.height()) * kProxyRingR;
        for (int i = 0; i < 3; ++i) {
            // World-space axis of the ghost; the ring lies in the plane orthogonal
            // to it, centred on the ghost centroid (so it tracks the ghost).
            QVector3D aw = ghostModel.mapVector(kAxisDirW[i]);
            const float l = aw.length();
            aw = l > 1e-6f ? aw / l : kAxisDirW[i];
            const QVector3D ref =
                std::fabs(aw.x()) < 0.9f ? QVector3D(1.0f, 0.0f, 0.0f) : QVector3D(0.0f, 1.0f, 0.0f);
            QVector3D u = QVector3D::crossProduct(aw, ref);
            if (u.lengthSquared() < 1e-8f)
                u = QVector3D(0.0f, 1.0f, 0.0f);
            u.normalize();
            const QVector3D v = QVector3D::crossProduct(aw, u);
            for (int s = 0; s < ProxyGizmoGeom::kRingSegs; ++s) {
                const float th = 2.0f * kPi * float(s) / float(ProxyGizmoGeom::kRingSegs);
                const QVector3D p = cw + (u * std::cos(th) + v * std::sin(th)) * rWorld;
                if (!worldToScreen(p, sz, camDist, g.ring[i][s]))
                    return;
            }
        }
    }
    g.valid = true;
}

// Reduce a commit polyline before it reaches the SDF stamp: drop samples that
// duplicate the last kept point (within half a voxel) and points that are
// collinear (in-plane, within kEps) with the line from the last kept point to the
// next sample. Long input strokes (paintTo records every ~radiusPx*0.25 px) thus
// carry only the geometrically relevant segments into the per-brick slices.
static void simplifyPolyline(std::vector<sdf::Vec> &pts, const sdf::Vec &nrm)
{
    if (pts.size() < 3)
        return;
    const float dup2 = (0.5f * sdfcfg::kVoxelSize) * (0.5f * sdfcfg::kVoxelSize);
    std::vector<sdf::Vec> out;
    out.reserve(pts.size());
    out.push_back(pts.front());
    for (size_t i = 1; i + 1 < pts.size(); ++i) {
        const sdf::Vec &p = pts[i];
        const sdf::Vec dlast = p - out.back();
        if (sdf::dot(dlast, dlast) < dup2)
            continue; // sub-voxel duplicate
        // In-plane perpendicular distance from p to the line (out.back(), pts[i+1]).
        const sdf::Vec dir = pts[i + 1] - out.back();
        const sdf::Vec w = p - out.back();
        const sdf::Vec dirIn = dir - nrm * sdf::dot(dir, nrm);
        const sdf::Vec wIn = w - nrm * sdf::dot(w, nrm);
        const float dirIn2 = sdf::dot(dirIn, dirIn);
        const float dist = dirIn2 > 1e-12f ? sdf::length(sdf::cross(wIn, dirIn)) / std::sqrt(dirIn2) : 1e30f;
        if (dist > sdfcfg::kEps)
            out.push_back(p);
    }
    const sdf::Vec dlast = pts.back() - out.back();
    if (out.size() == 1 || sdf::dot(dlast, dlast) >= dup2)
        out.push_back(pts.back());
    if (out.size() >= 2)
        pts.swap(out);
}

// Build the model-space ray for a cursor position. `modelInv` is the inverse of
// the active mode's model matrix (TriangleWindow::modelMatrix); the camera stays
// fixed at (0,0,camDist) in world space.
static void cursorRay(const QSize &sz, const QMatrix4x4 &modelInv, float camDist,
                      const QPointF &cursorDevicePx, QVector3D &ro, QVector3D &rd)
{
    const QVector3D camWorld(0.0f, 0.0f, camDist);
    ro = modelInv.map(camWorld);
    const QVector3D pw = screenToWorld(cursorDevicePx, camDist, sz, camDist);
    rd = modelInv.mapVector(pw - camWorld);
    if (rd.lengthSquared() < 1e-12f)
        rd = QVector3D(0.0f, 0.0f, -1.0f);
    rd.normalize();
}

// Ray/box (slab) intersection in model space. Returns true and sets tN/tF.
static bool rayBox(const QVector3D &ro, const QVector3D &rd, const QVector3D &lo, const QVector3D &hi,
                   float &tN, float &tF)
{
    const float lo_[3] = {lo.x(), lo.y(), lo.z()};
    const float hi_[3] = {hi.x(), hi.y(), hi.z()};
    const float o[3] = {ro.x(), ro.y(), ro.z()};
    const float d[3] = {rd.x(), rd.y(), rd.z()};
    float tn = -std::numeric_limits<float>::infinity();
    float tf = std::numeric_limits<float>::infinity();
    for (int a = 0; a < 3; ++a) {
        if (std::fabs(d[a]) < 1e-12f) {
            if (o[a] < lo_[a] || o[a] > hi_[a])
                return false;
        } else {
            float t0 = (lo_[a] - o[a]) / d[a];
            float t1 = (hi_[a] - o[a]) / d[a];
            if (t0 > t1)
                std::swap(t0, t1);
            tn = std::max(tn, t0);
            tf = std::min(tf, t1);
            if (tn > tf)
                return false;
        }
    }
    tN = tn;
    tF = tf;
    return tf > std::max(tn, 0.0f);
}

// Delta from a point p (inside a brick cell) along unit `rd` to the cell's exit
// face. Brick cells are indexed in the half-shifted brick grid: cell `bc` spans
// [bc*bw, (bc+1)*bw] world with bw = kBrick * kVoxelSize, matching the shader's
// `bc`. Returns a delta from p (never absolute), matching the march-step rule.
static float brickExitDelta(const QVector3D &p, const QVector3D &rd, const QVector3D &bc)
{
    const float bw = float(sdfcfg::kBrick) * sdfcfg::kVoxelSize;
    const float lo[3] = {bc.x() * bw, bc.y() * bw, bc.z() * bw};
    const float o[3] = {p.x(), p.y(), p.z()};
    const float d[3] = {rd.x(), rd.y(), rd.z()};
    float tExit = std::numeric_limits<float>::infinity();
    for (int a = 0; a < 3; ++a) {
        if (std::fabs(d[a]) < 1e-12f)
            continue;
        const float bound = d[a] > 0.0f ? lo[a] + bw : lo[a];
        tExit = std::min(tExit, (bound - o[a]) / d[a]);
    }
    return std::max(tExit, 0.0f);
}

// Extract the 6 world-space frustum planes (Gribb-Hartmann) from a world->clip
// matrix, each normalized so (a,b,c,d) gives signed distance a*x+b*y+c*z+d;
// inside a plane is >= 0.
static void extractFrustumPlanes(const QMatrix4x4 &m, float planes[6][4])
{
    const float r[4][4] = {
        { m(0, 0), m(0, 1), m(0, 2), m(0, 3) },
        { m(1, 0), m(1, 1), m(1, 2), m(1, 3) },
        { m(2, 0), m(2, 1), m(2, 2), m(2, 3) },
        { m(3, 0), m(3, 1), m(3, 2), m(3, 3) },
    };
    // left/right from row0, bottom/top from row1, near/far from row2.
    const int row[6] = { 0, 0, 1, 1, 2, 2 };
    const float sgn[6] = { 1.0f, -1.0f, 1.0f, -1.0f, 1.0f, -1.0f };
    for (int i = 0; i < 6; ++i) {
        float a = r[3][0] + sgn[i] * r[row[i]][0];
        float b = r[3][1] + sgn[i] * r[row[i]][1];
        float c = r[3][2] + sgn[i] * r[row[i]][2];
        float d = r[3][3] + sgn[i] * r[row[i]][3];
        const float n = std::sqrt(a * a + b * b + c * c);
        if (n > 1e-12f) { a /= n; b /= n; c /= n; d /= n; }
        planes[i][0] = a; planes[i][1] = b; planes[i][2] = c; planes[i][3] = d;
    }
}

// Conservative AABB-vs-frustum: false only when all 8 transformed corners are
// strictly outside one plane. `model` maps model space -> world; planes are world.
static bool aabbIntersectsFrustum(const QVector3D &lo, const QVector3D &hi,
                                  const QMatrix4x4 &model, const float planes[6][4])
{
    for (int p = 0; p < 6; ++p) {
        const float a = planes[p][0], b = planes[p][1], c = planes[p][2], d = planes[p][3];
        bool allOut = true;
        for (int i = 0; i < 8 && allOut; ++i) {
            const QVector3D corner(lo.x() + ((i & 1) ? (hi.x() - lo.x()) : 0.0f),
                                   lo.y() + ((i & 2) ? (hi.y() - lo.y()) : 0.0f),
                                   lo.z() + ((i & 4) ? (hi.z() - lo.z()) : 0.0f));
            const QVector3D w = model.map(corner);
            if (a * w.x() + b * w.y() + c * w.z() + d >= 0.0f)
                allOut = false;
        }
        if (allOut)
            return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
// PlaneRenderer
// ---------------------------------------------------------------------------

PlaneRenderer::PlaneRenderer(TriangleWindow *w)
    : m_window(w)
{
}

VkShaderModule PlaneRenderer::createShader(const QString &name)
{
    QFile file(name);
    if (!file.open(QIODevice::ReadOnly)) {
        qWarning("Failed to read shader %s", qPrintable(name));
        return VK_NULL_HANDLE;
    }
    const QByteArray blob = file.readAll();
    file.close();

    VkShaderModuleCreateInfo shaderInfo{};
    shaderInfo.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
    shaderInfo.codeSize = blob.size();
    shaderInfo.pCode = reinterpret_cast<const uint32_t *>(blob.constData());

    VkShaderModule shaderModule = VK_NULL_HANDLE;
    const VkResult err = m_devFuncs->vkCreateShaderModule(m_window->device(), &shaderInfo, nullptr, &shaderModule);
    if (err != VK_SUCCESS) {
        qWarning("Failed to create shader module: %d", err);
        return VK_NULL_HANDLE;
    }
    return shaderModule;
}

static void createBuffer(VkDevice dev, QVulkanDeviceFunctions *f, VkDeviceSize size,
                         VkBufferUsageFlags usage, uint32_t memTypeIndex,
                         VkBuffer *buf, VkDeviceMemory *mem)
{
    VkBufferCreateInfo bi{};
    bi.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    bi.size = size;
    bi.usage = usage;
    bi.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    if (f->vkCreateBuffer(dev, &bi, nullptr, buf) != VK_SUCCESS)
        qFatal("Failed to create buffer");

    VkMemoryRequirements req;
    f->vkGetBufferMemoryRequirements(dev, *buf, &req);

    VkMemoryAllocateInfo ai{};
    ai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    ai.allocationSize = req.size;
    ai.memoryTypeIndex = memTypeIndex;
    if (f->vkAllocateMemory(dev, &ai, nullptr, mem) != VK_SUCCESS)
        qFatal("Failed to allocate buffer memory");

    if (f->vkBindBufferMemory(dev, *buf, *mem, 0) != VK_SUCCESS)
        qFatal("Failed to bind buffer memory");
}

static void createImage3D(VkDevice dev, QVulkanDeviceFunctions *f, VkFormat fmt, uint32_t w, uint32_t h,
                          uint32_t d, uint32_t memType, VkImage *img, VkDeviceMemory *mem,
                          VkImageView *view)
{
    VkImageCreateInfo ii{};
    ii.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    ii.imageType = VK_IMAGE_TYPE_3D;
    ii.format = fmt;
    ii.extent = { w, h, d };
    ii.mipLevels = 1;
    ii.arrayLayers = 1;
    ii.samples = VK_SAMPLE_COUNT_1_BIT;
    ii.tiling = VK_IMAGE_TILING_OPTIMAL;
    ii.usage = VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    ii.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    ii.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    if (f->vkCreateImage(dev, &ii, nullptr, img) != VK_SUCCESS)
        qFatal("Failed to create 3D image");

    VkMemoryRequirements req;
    f->vkGetImageMemoryRequirements(dev, *img, &req);
    VkMemoryAllocateInfo ai{};
    ai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    ai.allocationSize = req.size;
    ai.memoryTypeIndex = memType;
    if (f->vkAllocateMemory(dev, &ai, nullptr, mem) != VK_SUCCESS)
        qFatal("Failed to allocate 3D image memory");
    if (f->vkBindImageMemory(dev, *img, *mem, 0) != VK_SUCCESS)
        qFatal("Failed to bind 3D image memory");

    VkImageViewCreateInfo vi{};
    vi.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    vi.image = *img;
    vi.viewType = VK_IMAGE_VIEW_TYPE_3D;
    vi.format = fmt;
    vi.subresourceRange = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1 };
    if (f->vkCreateImageView(dev, &vi, nullptr, view) != VK_SUCCESS)
        qFatal("Failed to create 3D image view");
}

static void imageBarrier(VkCommandBuffer cb, QVulkanDeviceFunctions *f, VkImage img, VkImageLayout oldL,
                         VkImageLayout newL, VkPipelineStageFlags srcStage, VkPipelineStageFlags dstStage,
                         VkAccessFlags srcAccess, VkAccessFlags dstAccess)
{
    VkImageMemoryBarrier b{};
    b.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
    b.oldLayout = oldL;
    b.newLayout = newL;
    b.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.image = img;
    b.subresourceRange = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1 };
    b.srcAccessMask = srcAccess;
    b.dstAccessMask = dstAccess;
    f->vkCmdPipelineBarrier(cb, srcStage, dstStage, 0, 0, nullptr, 0, nullptr, 1, &b);
}

// ---------------------------------------------------------------------------
// Splat (3DGS) renderer
// ---------------------------------------------------------------------------

void PlaneRenderer::initSplatResources()
{
    VkDevice dev = m_window->device();
    const QString shaderDir = QString::fromLatin1(YOUSPLASH_SHADER_DIR);

    // Persistent device-local splat buffer (sizeof(Splat) * kMaxSplats).
    const VkDeviceSize splatBytes = VkDeviceSize(splatcfg::kMaxSplats) * sizeof(Splat);
    createBuffer(dev, m_devFuncs, splatBytes,
                 VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                 m_window->deviceLocalMemoryIndex(), &m_splatBuf, &m_splatMem);

    // Global sort scratch: index (uint) + depth (float) per splat slot. Written by
    // the init shader and permuted by the bitonic sort; no per-tile cap.
    createBuffer(dev, m_devFuncs, VkDeviceSize(splatcfg::kMaxSplats) * sizeof(uint32_t),
                 VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
                 m_window->deviceLocalMemoryIndex(), &m_splatIndexBuf, &m_splatIndexMem);
    createBuffer(dev, m_devFuncs, VkDeviceSize(splatcfg::kMaxSplats) * sizeof(float),
                 VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
                 m_window->deviceLocalMemoryIndex(), &m_splatDepthBuf, &m_splatDepthMem);

    // One descriptor set layout: 3 storage buffers shared by compute + graphics.
    VkDescriptorSetLayoutBinding bindings[3]{};
    for (int i = 0; i < 3; ++i) {
        bindings[i].binding = uint32_t(i);
        bindings[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        bindings[i].descriptorCount = 1;
        bindings[i].stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT |
                                 VK_SHADER_STAGE_COMPUTE_BIT;
    }
    VkDescriptorSetLayoutCreateInfo dli{};
    dli.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    dli.bindingCount = 3;
    dli.pBindings = bindings;
    if (m_devFuncs->vkCreateDescriptorSetLayout(dev, &dli, nullptr, &m_splatDescLayout) != VK_SUCCESS)
        qFatal("Failed to create splat descriptor set layout");

    VkDescriptorPoolSize poolSize{};
    poolSize.type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    poolSize.descriptorCount = 3;
    VkDescriptorPoolCreateInfo pi{};
    pi.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pi.maxSets = 1;
    pi.poolSizeCount = 1;
    pi.pPoolSizes = &poolSize;
    if (m_devFuncs->vkCreateDescriptorPool(dev, &pi, nullptr, &m_splatDescPool) != VK_SUCCESS)
        qFatal("Failed to create splat descriptor pool");

    VkDescriptorSetAllocateInfo ai{};
    ai.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    ai.descriptorPool = m_splatDescPool;
    ai.descriptorSetCount = 1;
    ai.pSetLayouts = &m_splatDescLayout;
    if (m_devFuncs->vkAllocateDescriptorSets(dev, &ai, &m_splatDescSet) != VK_SUCCESS)
        qFatal("Failed to allocate splat descriptor set");

    VkDescriptorBufferInfo b0{ m_splatBuf, 0, VK_WHOLE_SIZE };
    VkDescriptorBufferInfo b1{ m_splatIndexBuf, 0, VK_WHOLE_SIZE };
    VkDescriptorBufferInfo b2{ m_splatDepthBuf, 0, VK_WHOLE_SIZE };
    VkDescriptorBufferInfo *bufs[3] = { &b0, &b1, &b2 };
    VkWriteDescriptorSet writes[3]{};
    for (int i = 0; i < 3; ++i) {
        writes[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[i].dstSet = m_splatDescSet;
        writes[i].dstBinding = uint32_t(i);
        writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        writes[i].descriptorCount = 1;
        writes[i].pBufferInfo = bufs[i];
    }
    m_updateDesc(dev, 3, writes, 0, nullptr);

    // Compute layout (init + sort): mvp(64) + params(16) = 80.
    VkPushConstantRange computePush{};
    computePush.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    computePush.offset = 0;
    computePush.size = 80;
    VkPipelineLayoutCreateInfo computeLayoutInfo{};
    computeLayoutInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    computeLayoutInfo.setLayoutCount = 1;
    computeLayoutInfo.pSetLayouts = &m_splatDescLayout;
    computeLayoutInfo.pushConstantRangeCount = 1;
    computeLayoutInfo.pPushConstantRanges = &computePush;
    if (m_devFuncs->vkCreatePipelineLayout(dev, &computeLayoutInfo, nullptr,
                                           &m_splatComputeLayout) != VK_SUCCESS)
        qFatal("Failed to create splat compute pipeline layout");

    VkShaderModule initModule = createShader(shaderDir + QStringLiteral("/splat_init.comp.spv"));
    VkShaderModule sortModule = createShader(shaderDir + QStringLiteral("/splat_sort.comp.spv"));
    if (!initModule || !sortModule)
        qFatal("Failed to load splat compute shaders");

    VkComputePipelineCreateInfo cpi{};
    cpi.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    cpi.layout = m_splatComputeLayout;
    cpi.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    cpi.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    cpi.stage.pName = "main";
    cpi.stage.module = initModule;
    if (m_devFuncs->vkCreateComputePipelines(dev, m_pipelineCache, 1, &cpi, nullptr,
                                             &m_splatInitPipeline) != VK_SUCCESS)
        qFatal("Failed to create splat init pipeline");
    cpi.stage.module = sortModule;
    if (m_devFuncs->vkCreateComputePipelines(dev, m_pipelineCache, 1, &cpi, nullptr,
                                             &m_splatSortPipeline) != VK_SUCCESS)
        qFatal("Failed to create splat sort pipeline");
    m_devFuncs->vkDestroyShaderModule(dev, initModule, nullptr);
    m_devFuncs->vkDestroyShaderModule(dev, sortModule, nullptr);

    // Graphics layout: mvp(64) + viewport(16) + params(16) + params2(16) = 112.
    VkPushConstantRange gfxPush{};
    gfxPush.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
    gfxPush.offset = 0;
    gfxPush.size = 112;
    VkPipelineLayoutCreateInfo gfxLayoutInfo{};
    gfxLayoutInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    gfxLayoutInfo.setLayoutCount = 1;
    gfxLayoutInfo.pSetLayouts = &m_splatDescLayout;
    gfxLayoutInfo.pushConstantRangeCount = 1;
    gfxLayoutInfo.pPushConstantRanges = &gfxPush;
    if (m_devFuncs->vkCreatePipelineLayout(dev, &gfxLayoutInfo, nullptr, &m_splatLayout) != VK_SUCCESS)
        qFatal("Failed to create splat graphics pipeline layout");

    VkShaderModule vertModule = createShader(shaderDir + QStringLiteral("/splat.vert.spv"));
    VkShaderModule fragModule = createShader(shaderDir + QStringLiteral("/splat.frag.spv"));
    if (!vertModule || !fragModule)
        qFatal("Failed to load splat graphics shaders");

    VkPipelineShaderStageCreateInfo stages[2]{};
    stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
    stages[0].module = vertModule;
    stages[0].pName = "main";
    stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
    stages[1].module = fragModule;
    stages[1].pName = "main";

    VkPipelineVertexInputStateCreateInfo vi{};
    vi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
    VkPipelineInputAssemblyStateCreateInfo ia{};
    ia.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
    ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkPipelineViewportStateCreateInfo vp{};
    vp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
    vp.viewportCount = 1;
    vp.scissorCount = 1;
    VkPipelineRasterizationStateCreateInfo rs{};
    rs.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
    rs.polygonMode = VK_POLYGON_MODE_FILL;
    rs.cullMode = VK_CULL_MODE_NONE;
    rs.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
    rs.lineWidth = 1.0f;
    VkPipelineMultisampleStateCreateInfo ms{};
    ms.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
    ms.rasterizationSamples = m_window->sampleCountFlagBits();
    // No depth buffer: per-tile back-to-front sort gives correct alpha blending.
    VkPipelineDepthStencilStateCreateInfo ds{};
    ds.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
    ds.depthTestEnable = VK_FALSE;
    ds.depthWriteEnable = VK_FALSE;
    VkPipelineColorBlendAttachmentState att{};
    att.blendEnable = VK_TRUE;
    att.colorWriteMask = 0xF;
    att.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
    att.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    att.colorBlendOp = VK_BLEND_OP_ADD;
    att.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
    att.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    att.alphaBlendOp = VK_BLEND_OP_ADD;
    // One color attachment: forward shading writes the lit color directly into the
    // main render pass (defaultRenderPass), alpha-blended over the scene.
    VkPipelineColorBlendStateCreateInfo cb{};
    cb.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
    cb.attachmentCount = 1;
    cb.pAttachments = &att;
    VkDynamicState dynEnable[] = { VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR };
    VkPipelineDynamicStateCreateInfo dyn{};
    dyn.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
    dyn.dynamicStateCount = 2;
    dyn.pDynamicStates = dynEnable;
    VkGraphicsPipelineCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
    info.stageCount = 2;
    info.pStages = stages;
    info.pVertexInputState = &vi;
    info.pInputAssemblyState = &ia;
    info.pViewportState = &vp;
    info.pRasterizationState = &rs;
    info.pMultisampleState = &ms;
    info.pDepthStencilState = &ds;
    info.pColorBlendState = &cb;
    info.pDynamicState = &dyn;
    info.layout = m_splatLayout;
    info.renderPass = m_window->defaultRenderPass();
    if (m_devFuncs->vkCreateGraphicsPipelines(dev, m_pipelineCache, 1, &info, nullptr,
                                              &m_splatPipeline) != VK_SUCCESS)
        qFatal("Failed to create splat graphics pipeline");
    m_devFuncs->vkDestroyShaderModule(dev, vertModule, nullptr);
    m_devFuncs->vkDestroyShaderModule(dev, fragModule, nullptr);

    // Rebuild the composite and force a full re-upload: the CPU layers survived a
    // possible device release, but the device-local buffer is brand new/empty.
    m_layers.relayout();
}

void PlaneRenderer::ensureSplatSize(const QSize &sz)
{
    // Forward shading draws the splats directly into the main render pass, so no
    // per-framebuffer offscreen targets are needed. Kept as a no-op.
    (void)sz;
}

void PlaneRenderer::uploadSplatDirty(VkCommandBuffer cb)
{
    const std::vector<Splat> &composite = m_layers.composite();
    const bool hasTail = m_layers.compositeUploaded() < composite.size();
    const bool hasDirty = !m_layers.compositeDirty().empty();
    if (!hasTail && !hasDirty)
        return;
    VkDevice dev = m_window->device();

    // Grow the staging ring lazily (3 slots, one per frame-in-flight).
    if (m_splatStaging.empty()) {
        m_splatStaging.resize(3);
        m_splatStagingIdx = 0;
    }
    StagingSlot &slot = m_splatStaging[m_splatStagingIdx];

    // Collect the copy regions: the append tail plus any modified mirror indices.
    struct Region {
        VkDeviceSize srcOffset;
        VkDeviceSize dstOffset;
        VkDeviceSize size;
    };
    std::vector<Region> regions;
    VkDeviceSize stageOff = 0;
    const VkDeviceSize splatSize = VkDeviceSize(sizeof(Splat));
    auto addRange = [&](VkDeviceSize dstOffset, VkDeviceSize size) {
        if (size == 0)
            return;
        regions.push_back({stageOff, dstOffset, size});
        stageOff += size;
    };
    if (hasTail) {
        const VkDeviceSize tailStart = VkDeviceSize(m_layers.compositeUploaded()) * splatSize;
        const VkDeviceSize tailSize =
            VkDeviceSize(composite.size() - m_layers.compositeUploaded()) * splatSize;
        addRange(tailStart, tailSize);
    }
    if (hasDirty) {
        std::vector<size_t> idx(m_layers.compositeDirty().begin(), m_layers.compositeDirty().end());
        std::sort(idx.begin(), idx.end());
        size_t i = 0;
        while (i < idx.size()) {
            size_t j = i;
            while (j + 1 < idx.size() && idx[j + 1] == idx[j] + 1)
                ++j;
            const VkDeviceSize dst = VkDeviceSize(idx[i]) * splatSize;
            const VkDeviceSize size = VkDeviceSize(j - i + 1) * splatSize;
            addRange(dst, size);
            i = j + 1;
        }
    }
    const VkDeviceSize bytes = stageOff;
    if (slot.cap < bytes) {
        if (slot.buf) { m_devFuncs->vkDestroyBuffer(dev, slot.buf, nullptr); slot.buf = VK_NULL_HANDLE; }
        if (slot.mem) { m_devFuncs->vkFreeMemory(dev, slot.mem, nullptr); slot.mem = VK_NULL_HANDLE; slot.ptr = nullptr; }
        VkDeviceSize newCap = slot.cap ? slot.cap : 4096;
        while (newCap < bytes)
            newCap *= 2;
        createBuffer(dev, m_devFuncs, newCap, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                     m_window->hostVisibleMemoryIndex(), &slot.buf, &slot.mem);
        if (m_devFuncs->vkMapMemory(dev, slot.mem, 0, newCap, 0, &slot.ptr) != VK_SUCCESS)
            qFatal("Failed to map splat staging buffer");
        slot.cap = newCap;
    }
    char *stage = static_cast<char *>(slot.ptr);
    std::vector<VkBufferCopy> copies;
    copies.reserve(regions.size());
    for (const auto &rg : regions) {
        std::memcpy(stage + rg.srcOffset,
                    composite.data() + size_t(rg.dstOffset / splatSize),
                    size_t(rg.size));
        VkBufferCopy cp{};
        cp.srcOffset = rg.srcOffset;
        cp.dstOffset = rg.dstOffset;
        cp.size = rg.size;
        copies.push_back(cp);
    }
    m_devFuncs->vkCmdCopyBuffer(cb, slot.buf, m_splatBuf, uint32_t(copies.size()), copies.data());
    m_layers.markCompositeUploaded();
    m_splatStagingIdx = (m_splatStagingIdx + 1u) % uint32_t(m_splatStaging.size());
}

void PlaneRenderer::beginModifierStroke(const toolintent::ModifierIntent &intent)
{
    m_modifierActive = true;
    m_modIntent = intent;
    m_modifierKind = intent.kind == toolintent::Kind::Smooth   ? StrokeKind::Smooth
                     : intent.kind == toolintent::Kind::Erase ? StrokeKind::Erase
                                                              : StrokeKind::Flatten;
    m_outlineValid = false;
    m_modifierOutline.clear();
}

void PlaneRenderer::cancelModifierStroke()
{
    if (!m_modifierActive)
        return;
    m_modifierActive = false;
    m_outlineValid = false;
    m_modifierOutline.clear();
    m_canvas.clear();
}

void PlaneRenderer::commitModifierStrokeRequest()
{
    requestCommit();
    // No painted content -> nothing pending; always drop the active-stroke
    // state so a queued commit can never fire into a later scene.
    m_modifierActive = false;
    m_outlineValid = false;
    m_modifierOutline.clear();
    m_pendingKind = m_pendingCommit ? PendingKind::Modifier : PendingKind::None;
}

void PlaneRenderer::syncMirrorDirtyCells()
{
    // The dirty -> composite mapping now lives in SplatLayers (positional pairing
    // by emission cell key; pos + opacity are compared/copied; the active volume's
    // dirty set is cleared). Kept as a thin delegate so the brush call sites read
    // naturally.
    m_layers.syncActiveDirtyToComposite();
}

void PlaneRenderer::eraseFinish()
{
    // Physically compact the ACTIVE layer (drop splats <= kEraseCullEps) and
    // rebuild the composite from its survivors (via SplatLayers::relayout, which
    // re-indexes by the EMISSION bucket key and forces a full re-upload). Other
    // layers are untouched.
    m_layers.removeCulledActive(splatcfg::kEraseCullEps);
}

bool PlaneRenderer::commitModifierStroke(const Stroke &s, const QSize &sz, float camDist,
                                         const QMatrix4x4 &modelInv, uint32_t seed)
{
    // Two-phase modifier commit (Flatten/Smooth/Erase): ONE application over
    // the whole painted screen region. Selection is screen-region projection
    // + front-relative depth (src/splat_modifier.hpp), never a 3D ball/shell
    // around a marching stamp centre, and the SDF oracle is not consulted
    // (it is stale after any modifier move/carve). Strength is the TOTAL
    // effect of the stroke, so drag speed and stamp overlap do not compound.
    if (sz.isEmpty())
        return false;
    const uint8_t *rasterBits = reinterpret_cast<const uint8_t *>(s.raster.constBits());
    const int rw = s.raster.width();
    const int rh = s.raster.height();
    if (!rasterBits || rw <= 0 || rh <= 0)
        return false;

    const std::vector<float> edt = mask::signedDistanceField(rasterBits, rw, rh, 0);
    splatglue::BBox bb;
    if (!splatglue::regionBBox(edt.data(), rw, rh, bb))
        return false; // empty region: no-op

    const toolintent::ModifierIntent &intent = s.modifier;
    const float dprDev = m_window ? float(m_window->devicePixelRatio()) : 1.0f;
    const float strength = std::max(0.0f, std::min(1.0f, intent.strength));
    // Device-px brush radius (EDT feather / band scale), derived from the
    // logical Size intent just like the preview stamp at press.
    const float brushRadiusPx = std::max(1.0f, float(intent.sizePx) * dprDev);
    const float featherPx = brushRadiusPx; // frozen at press, screen-constant
    const float frontTol = splatmodifier::frontTolWorld();
    const float tanHalfFov = std::tan(kFovDeg * 0.5f * kDeg2Rad);

    const QMatrix4x4 model = modelInv.inverted();
    const QVector3D viewN = modelInv.mapVector(QVector3D(0.0f, 0.0f, 1.0f));
    const QVector3D nView = viewN.lengthSquared() > 1e-8f ? viewN.normalized() : QVector3D(0, 0, 1);

    ViewFrame vf;
    std::copy(model.constData(), model.constData() + 16, vf.model);
    vf.camDist = camDist;
    vf.tanHalfFov = tanHalfFov;
    vf.aspect = sz.height() > 0 ? float(sz.width()) / float(sz.height()) : 1.0f;
    vf.fbW = sz.width();
    vf.fbH = sz.height();

    // --- Candidates: active-layer splats projecting inside the region -------
    // Enumerated deterministically (bucket keys sorted, bucket order kept)
    // over the whole active layer: the old ball-gather approximation could
    // miss splats projecting into the region, which is unacceptable for
    // erase correctness. Each candidate is its own front witness.
    struct Cand {
        int64_t key = 0;   // EMISSION bucket key (never recomputed)
        size_t idx = 0;    // index inside that bucket
        Splat splat{};     // pre-stroke copy (appearance + transform inputs)
        float sx = 0.0f, sy = 0.0f;
        float depthDot = 0.0f;  // dot(pos, nView); larger = closer
        float radiusPx = 1.0f;
        float camDepth = 0.0f;  // camera distance of the splat (world)
        float weight = 0.0f;    // EDT feather weight at the pixel
        float behind = 0.0f;
        bool affected = false;
    };
    const SplatVolume &vol = m_layers.activeVolume();
    std::vector<int64_t> keys;
    keys.reserve(vol.buckets().size());
    for (const auto &kv : vol.buckets())
        keys.push_back(kv.first);
    std::sort(keys.begin(), keys.end());

    const bool wantSnapshot = s.kind == StrokeKind::Smooth;
    std::vector<float> allPos; // Smooth grid snapshot: EVERY active splat's
                               // position, in the same sorted order. The grid
                               // only ever queries Rn neighbourhoods, so a
                               // superset snapshot gives identical planes/
                               // counts to "affected + Rn neighbours" while
                               // keeping neighbour context outside the region.
    if (wantSnapshot)
        allPos.reserve(3 * vol.totalSplats());

    std::vector<Cand> cands;
    const float marginPx = 4.0f; // bbox expansion for the projection prune
    for (int64_t key : keys) {
        const auto bit = vol.buckets().find(key);
        if (bit == vol.buckets().end())
            continue;
        for (size_t idx = 0; idx < bit->second.size(); ++idx) {
            const Splat &sp = bit->second[idx];
            if (wantSnapshot) {
                allPos.push_back(sp.pos[0]);
                allPos.push_back(sp.pos[1]);
                allPos.push_back(sp.pos[2]);
            }
            const sdf::Vec w = xformPoint(vf.model, sdf::Vec{sp.pos[0], sp.pos[1], sp.pos[2]});
            float sx = 0.0f, sy = 0.0f;
            if (!projectToMask(vf, w, sx, sy))
                continue; // at/behind the camera
            if (sx < float(bb.x0) - marginPx || sx > float(bb.x1) + marginPx ||
                sy < float(bb.y0) - marginPx || sy > float(bb.y1) + marginPx)
                continue;
            const int ix = int(std::lround(sx));
            const int iy = int(std::lround(sy));
            if (ix < 0 || ix >= rw || iy < 0 || iy >= rh)
                continue;
            const float edtVal = edt[size_t(iy) * size_t(rw) + size_t(ix)];
            if (edtVal > 0.0f)
                continue; // projected pixel outside the painted region
            const float depthW = camDist - w.z;
            if (depthW <= 1e-3f)
                continue;
            const float rWorld = splatmodifier::maxScaleOf(sp.scale);
            const float radiusPx =
                std::max(1.0f, rWorld * (0.5f * float(sz.height())) / (depthW * tanHalfFov));
            Cand c;
            c.key = key;
            c.idx = idx;
            c.splat = sp;
            c.sx = sx;
            c.sy = sy;
            c.depthDot = sp.pos[0] * nView.x() + sp.pos[1] * nView.y() + sp.pos[2] * nView.z();
            c.radiusPx = radiusPx;
            c.camDepth = depthW;
            c.weight = splatmodifier::weightFromEdt(edtVal, featherPx);
            cands.push_back(c);
        }
    }
    if (cands.empty())
        return false;

    // --- Front raster + behind-front band selection --------------------------
    std::vector<splatglue::ProjSplat> proj;
    proj.reserve(cands.size());
    for (const Cand &c : cands)
        proj.push_back(splatglue::ProjSplat{c.sx, c.sy, c.depthDot, c.radiusPx});
    splatmodifier::FrontRaster front;
    front.build(proj, bb, 4.0f);

    std::vector<size_t> affectedIdx;
    for (size_t i = 0; i < cands.size(); ++i) {
        Cand &c = cands[i];
        float behind = 0.0f;
        if (!front.behind(c.sx, c.sy, c.depthDot, behind))
            continue; // cannot happen for candidates (own witness), defensive
        c.behind = behind;
        bool aff = false;
        if (s.kind == StrokeKind::Erase) {
            const float wpp = worldPerPx(c.camDepth, sz.height());
            const float maxBehind =
                splatmodifier::eraseMaxBehind(intent.depth, brushRadiusPx, wpp);
            aff = splatmodifier::inEraseBand(behind, frontTol, maxBehind);
        } else {
            aff = splatmodifier::inFrontLayer(behind, frontTol,
                                              splatmodifier::maxScaleOf(c.splat.scale));
        }
        c.affected = aff;
        if (aff)
            affectedIdx.push_back(i);
    }
    if (affectedIdx.empty())
        return false;

    // Emission-bucket locators -> per-splat data for the mutation passes.
    struct Loc {
        int64_t key;
        size_t idx;
        bool operator==(const Loc &o) const { return key == o.key && idx == o.idx; }
    };
    struct LocHash {
        size_t operator()(const Loc &l) const noexcept {
            uint64_t h = uint64_t(l.key) * 0x9E3779B97F4A7C15ull ^
                         (uint64_t(l.idx) + 0x9E3779B97F4A7C15ull);
            h ^= h >> 33;
            h *= 0xFF51AFD7ED558CCDull;
            h ^= h >> 33;
            return size_t(h);
        }
    };

    bool anyApplied = false;

    if (s.kind == StrokeKind::Erase) {
        std::unordered_map<Loc, float, LocHash> wByLoc;
        wByLoc.reserve(affectedIdx.size());
        for (size_t i : affectedIdx)
            wByLoc[{cands[i].key, cands[i].idx}] = cands[i].weight;
        const int applied = m_layers.activeVolume().modifyAll(
            [&](int64_t key, size_t idx, Splat &sp) -> bool {
                const auto it = wByLoc.find(Loc{key, idx});
                if (it == wByLoc.end())
                    return false;
                const float op = std::max(0.0f, sp.opacity - strength * it->second);
                if (op == sp.opacity)
                    return false;
                sp.opacity = op;
                return true;
            });
        if (applied > 0) {
            // Sync first (partial cuts with no culled splat still reach the
            // composite), then compact: eraseFinish -> removeCulledActive
            // relayouts when anything was culled, superseding the sync.
            syncMirrorDirtyCells();
            eraseFinish();
            anyApplied = true;
        }
    } else if (s.kind == StrokeKind::Flatten) {
        // ONE plane per stroke from all affected front splats (pre-stroke
        // positions); fallback = camera-facing plane through their centroid.
        std::vector<Splat> aff;
        aff.reserve(affectedIdx.size());
        for (size_t i : affectedIdx)
            aff.push_back(cands[i].splat);
        const float fb[3] = {nView.x(), nView.y(), nView.z()};
        const SplatFrame frame = splatLocalFrame(aff.data(), int(aff.size()), fb);
        float planeN[3];
        if (frame.valid) {
            planeN[0] = frame.normal[0];
            planeN[1] = frame.normal[1];
            planeN[2] = frame.normal[2];
        } else {
            planeN[0] = fb[0];
            planeN[1] = fb[1];
            planeN[2] = fb[2];
        }
        const float planeD =
            frame.center[0] * planeN[0] + frame.center[1] * planeN[1] + frame.center[2] * planeN[2];

        std::unordered_map<Loc, float, LocHash> wByLoc;
        wByLoc.reserve(affectedIdx.size());
        for (size_t i : affectedIdx)
            wByLoc[{cands[i].key, cands[i].idx}] = cands[i].weight;
        const int applied = m_layers.activeVolume().modifyAll(
            [&](int64_t key, size_t idx, Splat &sp) -> bool {
                const auto it = wByLoc.find(Loc{key, idx});
                if (it == wByLoc.end())
                    return false;
                const float d = sp.pos[0] * planeN[0] + sp.pos[1] * planeN[1] +
                                sp.pos[2] * planeN[2] - planeD;
                const float step = d * strength * it->second; // <= 1x: never overshoots
                if (step == 0.0f)
                    return false;
                sp.pos[0] -= step * planeN[0];
                sp.pos[1] -= step * planeN[1];
                sp.pos[2] -= step * planeN[2];
                return true;
            });
        if (applied > 0) {
            syncMirrorDirtyCells();
            anyApplied = true;
        }
    } else { // Smooth
        // Rn from the affected set's median camera depth (one value).
        std::vector<float> depths;
        depths.reserve(affectedIdx.size());
        for (size_t i : affectedIdx)
            depths.push_back(cands[i].camDepth);
        std::sort(depths.begin(), depths.end());
        const float medianDepth = depths[depths.size() / 2];
        const float Rn = std::max(0.5f * brushRadiusPx * worldPerPx(medianDepth, sz.height()),
                                  4.0f * splatcfg::kCellSize);
        splatsmooth::NeighborGrid grid;
        grid.build(allPos.data(), int(allPos.size() / 3), Rn);

        // Packed affected positions (pre-move snapshot), in candidate order.
        std::vector<float> affPos;
        affPos.reserve(3 * affectedIdx.size());
        for (size_t i : affectedIdx) {
            affPos.push_back(cands[i].splat.pos[0]);
            affPos.push_back(cands[i].splat.pos[1]);
            affPos.push_back(cands[i].splat.pos[2]);
        }

        // Move pass: one Jacobi (snapshot) step per affected splat — pull
        // onto the local mean plane + tangential relax, scaled by
        // strength * w, step clamped per splat. Moves are computed fully
        // from the snapshot BEFORE any mutation or emission.
        std::unordered_map<Loc, std::array<float, 3>, LocHash> moveByLoc;
        moveByLoc.reserve(affectedIdx.size());
        const float kT = splatcfg::kSmoothTangential;
        for (size_t j = 0; j < affectedIdx.size(); ++j) {
            const Cand &c = cands[affectedIdx[j]];
            float cent[3], nrm[3];
            int nn = 0;
            if (!grid.plane(c.splat.pos, cent, nrm, nn)) {
                // Too few / isotropic neighbours: keep the centroid (plane()
                // still writes it) with the splat's own stored normal.
                nrm[0] = c.splat.normal[0];
                nrm[1] = c.splat.normal[1];
                nrm[2] = c.splat.normal[2];
            }
            const float d0 = cent[0] - c.splat.pos[0];
            const float d1 = cent[1] - c.splat.pos[1];
            const float d2 = cent[2] - c.splat.pos[2];
            const float dn = d0 * nrm[0] + d1 * nrm[1] + d2 * nrm[2];
            float mx = (nrm[0] * dn + (d0 - nrm[0] * dn) * kT) * strength * c.weight;
            float my = (nrm[1] * dn + (d1 - nrm[1] * dn) * kT) * strength * c.weight;
            float mz = (nrm[2] * dn + (d2 - nrm[2] * dn) * kT) * strength * c.weight;
            const float len2 = mx * mx + my * my + mz * mz;
            if (len2 <= 1e-14f)
                continue;
            const float rSplat = brushRadiusPx * worldPerPx(c.camDepth, sz.height());
            const float stepMax = splatcfg::kSmoothStepMaxScale * rSplat;
            const float len = std::sqrt(len2);
            if (len > stepMax && len > 0.0f) {
                const float sc = stepMax / len;
                mx *= sc;
                my *= sc;
                mz *= sc;
            }
            moveByLoc[{c.key, c.idx}] = {mx, my, mz};
        }

        // Fill candidates from the PRE-MOVE snapshot (sources = affected
        // front splats only, in sorted candidate order -> reproducible).
        std::vector<splatsmooth::Candidate> fillCands;
        if (intent.fill > 0.0f) {
            const int target =
                int(std::lround(intent.fill * float(splatcfg::kSmoothTargetNeighborsMax)));
            if (target > 0) {
                splatsmooth::densify(affPos.data(), int(affectedIdx.size()), grid, target,
                                     splatcfg::kSmoothEmitPerSplat,
                                     splatcfg::kSmoothEmitRadiusScale, seed, fillCands);
            }
        }

        // Apply the moves (mutation pass, separate from emission so emitting
        // into buckets mid-sweep cannot invalidate the snapshot).
        const int appliedMoves = m_layers.activeVolume().modifyAll(
            [&](int64_t key, size_t idx, Splat &sp) -> bool {
                const auto it = moveByLoc.find(Loc{key, idx});
                if (it == moveByLoc.end())
                    return false;
                sp.pos[0] += it->second[0];
                sp.pos[1] += it->second[1];
                sp.pos[2] += it->second[2];
                return true;
            });

        // Fill pass: emit after the move pass, bounded by the per-stroke cap
        // and the global remaining capacity. Fill splats copy the source
        // (pre-stroke) appearance; only `pos` differs. They are NOT stamped
        // into the SDF oracle (same as the old per-stamp fill).
        const size_t budget = std::min<size_t>(size_t(splatcfg::kSmoothMaxFillPerStroke),
                                               m_layers.remainingCapacity());
        size_t emitted = 0;
        for (const splatsmooth::Candidate &fc : fillCands) {
            if (emitted >= budget)
                break;
            if (fc.src < 0 || size_t(fc.src) >= affectedIdx.size())
                continue;
            const Splat &srcSplat = cands[affectedIdx[size_t(fc.src)]].splat;
            SplatSeed sd;
            sd.pos[0] = fc.pos[0];
            sd.pos[1] = fc.pos[1];
            sd.pos[2] = fc.pos[2];
            sd.radius = srcSplat.scale[0];
            sd.flat = srcSplat.scale[0] > 1e-6f ? srcSplat.scale[2] / srcSplat.scale[0]
                                                 : splatcfg::kFlat;
            for (int k = 0; k < 4; ++k) sd.quat[k] = srcSplat.quat[k];
            for (int k = 0; k < 3; ++k) sd.rgb[k] = srcSplat.rgb[k];
            sd.opacity = srcSplat.opacity;
            sd.falloff = srcSplat.falloff;
            for (int k = 0; k < 3; ++k) sd.normal[k] = srcSplat.normal[k];
            sd.ao = srcSplat.ao;
            sd.relief = srcSplat.relief;
            if (m_layers.emitSeedsActive(&sd, 1) == 0)
                break; // hard cap reached
            ++emitted;
        }

        if (appliedMoves > 0 || emitted > 0) {
            syncMirrorDirtyCells();
            anyApplied = true;
        }
    }

    if (anyApplied && m_window)
        m_window->markProjectDirty();
    return anyApplied;
}

void PlaneRenderer::splatCompute(VkCommandBuffer cb)
{
    if (m_layers.composite().empty() || !m_splatInitPipeline)
        return;
    const QSize sz = m_window->swapChainImageSize();
    const float camDist = m_window->camDist();
    const QMatrix4x4 mvp = m_window->clipCorrectionMatrix() *
                           makeProjection(sz, camDist, sceneRadius(), m_window->frameOffsetLen()) *
                           makeView(camDist) * m_window->modelMatrix();

    // Global back-to-front sort (no per-tile cap): init per-splat depth + index,
    // then a bitonic sort over P = next_pow2(N) slots (multi-dispatch, one (k,j)
    // pass each). Padding slots (index >= N) sink to the end and are not drawn.
    const uint32_t N = uint32_t(m_layers.composite().size());
    uint32_t P = 1;
    while (P < N)
        P <<= 1;
    const uint32_t groups = (P + 255u) / 256u;

    struct ComputePush {
        float mvp[16];
        float params[4]; // x = N, y = P, z = k, w = j
    } pc;
    std::memcpy(pc.mvp, mvp.constData(), sizeof(pc.mvp));

    auto barrier = [&]() {
        VkMemoryBarrier b{};
        b.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
        b.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
        b.dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT;
        m_devFuncs->vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                                         VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0, 1, &b, 0, nullptr, 0, nullptr);
    };

    // 1) Init depth + index.
    pc.params[0] = float(N); pc.params[1] = float(P); pc.params[2] = 0.0f; pc.params[3] = 0.0f;
    m_devFuncs->vkCmdBindPipeline(cb, VK_PIPELINE_BIND_POINT_COMPUTE, m_splatInitPipeline);
    m_devFuncs->vkCmdBindDescriptorSets(cb, VK_PIPELINE_BIND_POINT_COMPUTE, m_splatComputeLayout,
                                        0, 1, &m_splatDescSet, 0, nullptr);
    m_devFuncs->vkCmdPushConstants(cb, m_splatComputeLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                                   sizeof(pc), &pc);
    m_devFuncs->vkCmdDispatch(cb, groups, 1, 1);
    barrier();

    // 2) Bitonic sort (descending by depth = far to near).
    m_devFuncs->vkCmdBindPipeline(cb, VK_PIPELINE_BIND_POINT_COMPUTE, m_splatSortPipeline);
    m_devFuncs->vkCmdBindDescriptorSets(cb, VK_PIPELINE_BIND_POINT_COMPUTE, m_splatComputeLayout,
                                        0, 1, &m_splatDescSet, 0, nullptr);
    for (uint32_t k = 2; k <= P; k <<= 1) {
        for (uint32_t j = k >> 1; j > 0; j >>= 1) {
            pc.params[0] = float(N); pc.params[1] = float(P);
            pc.params[2] = float(k); pc.params[3] = float(j);
            m_devFuncs->vkCmdPushConstants(cb, m_splatComputeLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                                           sizeof(pc), &pc);
            m_devFuncs->vkCmdDispatch(cb, groups, 1, 1);
            barrier();
        }
    }

    VkMemoryBarrier sortDone{};
    sortDone.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
    sortDone.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
    sortDone.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    m_devFuncs->vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                                     VK_PIPELINE_STAGE_VERTEX_SHADER_BIT, 0, 1, &sortDone, 0, nullptr, 0, nullptr);
}

void PlaneRenderer::drawSplats(VkCommandBuffer cb)
{
    if (m_layers.composite().empty() || !m_splatPipeline)
        return;
    const QSize sz = m_window->swapChainImageSize();
    const float camDist = m_window->camDist();
    const QMatrix4x4 mvp = m_window->clipCorrectionMatrix() *
                           makeProjection(sz, camDist, sceneRadius(), m_window->frameOffsetLen()) *
                           makeView(camDist) * m_window->modelMatrix();

    // Model-space light + view directions. The model matrix is rigid (rotation +
    // translation), so dot products equal the world-space ones the ray-march uses;
    // the splat normal is stored in model space. viewport.zw + params2.z carry the
    // model-space view direction so the fragment shader can do the fresnel term.
    const QMatrix4x4 modelInv = m_window->modelMatrix().inverted();
    const QVector3D Lw = QVector3D(0.4f, 0.5f, 0.8f).normalized();
    const QVector3D Lm = modelInv.mapVector(Lw);
    const QVector3D Lmodel =
        Lm.lengthSquared() > 1e-8f ? Lm.normalized() : QVector3D(0.0f, 0.0f, 1.0f);
    const QVector3D Vm = modelInv.mapVector(QVector3D(0.0f, 0.0f, 1.0f));
    const QVector3D Vmodel =
        Vm.lengthSquared() > 1e-8f ? Vm.normalized() : QVector3D(0.0f, 0.0f, 1.0f);

    struct GfxPush {
        float mvp[16];
        float viewport[4]; // xy = framebuffer size (px); zw = V_model.xy
        float params[4];   // xyz = L_model, w = render mode
        float params2[4];  // x = unused (relief baked per splat), y = ao strength, z = V_model.z
    } pc;
    std::memcpy(pc.mvp, mvp.constData(), sizeof(pc.mvp));
    pc.viewport[0] = float(sz.width());
    pc.viewport[1] = float(sz.height());
    pc.viewport[2] = float(Vmodel.x());
    pc.viewport[3] = float(Vmodel.y());
    pc.params[0] = float(Lmodel.x());
    pc.params[1] = float(Lmodel.y());
    pc.params[2] = float(Lmodel.z());
    pc.params[3] = float(m_renderMode);
    pc.params2[0] = 0.0f; // relief is baked per splat; slot kept for push-constant layout stability
    pc.params2[1] = splatcfg::kAoStrength;
    pc.params2[2] = float(Vmodel.z());
    pc.params2[3] = 0.0f;

    m_devFuncs->vkCmdBindPipeline(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, m_splatPipeline);
    m_devFuncs->vkCmdBindDescriptorSets(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, m_splatLayout,
                                        0, 1, &m_splatDescSet, 0, nullptr);
    m_devFuncs->vkCmdPushConstants(cb, m_splatLayout,
                                   VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0,
                                   sizeof(pc), &pc);
    // One instance per splat, already sorted back-to-front (index buffer).
    m_devFuncs->vkCmdDraw(cb, 6, uint32_t(m_layers.composite().size()), 0, 0);
}

void PlaneRenderer::destroySplatResources()
{
    VkDevice dev = m_window->device();
    if (m_splatPipeline) { m_devFuncs->vkDestroyPipeline(dev, m_splatPipeline, nullptr); m_splatPipeline = VK_NULL_HANDLE; }
    if (m_splatInitPipeline) { m_devFuncs->vkDestroyPipeline(dev, m_splatInitPipeline, nullptr); m_splatInitPipeline = VK_NULL_HANDLE; }
    if (m_splatSortPipeline) { m_devFuncs->vkDestroyPipeline(dev, m_splatSortPipeline, nullptr); m_splatSortPipeline = VK_NULL_HANDLE; }
    if (m_splatLayout) { m_devFuncs->vkDestroyPipelineLayout(dev, m_splatLayout, nullptr); m_splatLayout = VK_NULL_HANDLE; }
    if (m_splatComputeLayout) { m_devFuncs->vkDestroyPipelineLayout(dev, m_splatComputeLayout, nullptr); m_splatComputeLayout = VK_NULL_HANDLE; }
    if (m_splatDescPool) { m_devFuncs->vkDestroyDescriptorPool(dev, m_splatDescPool, nullptr); m_splatDescPool = VK_NULL_HANDLE; }
    if (m_splatDescLayout) { m_devFuncs->vkDestroyDescriptorSetLayout(dev, m_splatDescLayout, nullptr); m_splatDescLayout = VK_NULL_HANDLE; }
    if (m_splatIndexBuf) { m_devFuncs->vkDestroyBuffer(dev, m_splatIndexBuf, nullptr); m_splatIndexBuf = VK_NULL_HANDLE; }
    if (m_splatIndexMem) { m_devFuncs->vkFreeMemory(dev, m_splatIndexMem, nullptr); m_splatIndexMem = VK_NULL_HANDLE; }
    if (m_splatDepthBuf) { m_devFuncs->vkDestroyBuffer(dev, m_splatDepthBuf, nullptr); m_splatDepthBuf = VK_NULL_HANDLE; }
    if (m_splatDepthMem) { m_devFuncs->vkFreeMemory(dev, m_splatDepthMem, nullptr); m_splatDepthMem = VK_NULL_HANDLE; }
    for (StagingSlot &s : m_splatStaging) {
        if (s.buf) { m_devFuncs->vkDestroyBuffer(dev, s.buf, nullptr); s.buf = VK_NULL_HANDLE; }
        if (s.mem) { m_devFuncs->vkFreeMemory(dev, s.mem, nullptr); s.mem = VK_NULL_HANDLE; s.ptr = nullptr; }
        s.cap = 0;
    }
    m_splatStaging.clear();
    m_splatStagingIdx = 0;
    if (m_splatBuf) { m_devFuncs->vkDestroyBuffer(dev, m_splatBuf, nullptr); m_splatBuf = VK_NULL_HANDLE; }
    if (m_splatMem) { m_devFuncs->vkFreeMemory(dev, m_splatMem, nullptr); m_splatMem = VK_NULL_HANDLE; }
}

void PlaneRenderer::drawSphere(VkCommandBuffer cb, const QMatrix4x4 &projView, const QSize &sz)
{
    if (!m_spherePipeline)
        return;

    // The sphere is fixed in world space at the orbit pivot (cursorWorld() == pan).
    const QVector3D center = m_window->cursorWorld();
    const float radius = sphereRadius();

    struct SpherePush {
        float mvp[16];
        float invViewProj[16];
        float centerWorld[4];
        float tint[4];
        float viewport[4];
    } pc;
    const QMatrix4x4 invViewProj = projView.inverted();
    std::memcpy(pc.mvp, projView.constData(), sizeof(pc.mvp));
    std::memcpy(pc.invViewProj, invViewProj.constData(), sizeof(pc.invViewProj));
    pc.centerWorld[0] = center.x();
    pc.centerWorld[1] = center.y();
    pc.centerWorld[2] = center.z();
    pc.centerWorld[3] = radius;
    // Translucent cyan glass.
    pc.tint[0] = 0.30f;
    pc.tint[1] = 0.75f;
    pc.tint[2] = 1.00f;
    pc.tint[3] = 0.22f;
    pc.viewport[0] = float(sz.width());
    pc.viewport[1] = float(sz.height());
    pc.viewport[2] = 0.0f;
    pc.viewport[3] = 0.0f;

    m_devFuncs->vkCmdBindPipeline(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, m_spherePipeline);
    m_devFuncs->vkCmdPushConstants(cb, m_sphereLayout,
                                   VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0,
                                   sizeof(pc), &pc);
    m_devFuncs->vkCmdDraw(cb, 6, 1, 0, 0);
}

void PlaneRenderer::uploadCanvas(VkDeviceSize stagingOffset)
{
    const uint32_t w = m_canvas.width();
    const uint32_t h = m_canvas.height();
    const VkDeviceSize imageSize = static_cast<VkDeviceSize>(w) * h * 4;
    std::memcpy(static_cast<char *>(m_stagingPtr) + stagingOffset, m_canvas.image().constBits(), imageSize);

    VkCommandBuffer cb = m_window->currentCommandBuffer();

    VkImageMemoryBarrier toDst{};
    toDst.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
    toDst.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    toDst.oldLayout = m_activeLayout;
    toDst.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    toDst.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    toDst.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    toDst.image = m_activeImage;
    toDst.subresourceRange = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1 };
    m_devFuncs->vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                                     VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0, nullptr, 1, &toDst);

    VkBufferImageCopy region{};
    region.bufferOffset = stagingOffset;
    region.imageSubresource = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1 };
    region.imageExtent = { w, h, 1 };
    m_devFuncs->vkCmdCopyBufferToImage(cb, m_stagingBuf, m_activeImage,
                                       VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &region);

    VkImageMemoryBarrier toRead{};
    toRead.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
    toRead.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    toRead.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    toRead.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    toRead.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    toRead.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    toRead.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    toRead.image = m_activeImage;
    toRead.subresourceRange = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1 };
    m_devFuncs->vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_TRANSFER_BIT,
                                     VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0, nullptr, 0, nullptr, 1, &toRead);

    m_activeLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    m_canvas.clearDirty();
}

void PlaneRenderer::initResources()
{
    VkDevice dev = m_window->device();
    m_devFuncs = m_window->vulkanInstance()->deviceFunctions(dev);
    m_updateDesc = reinterpret_cast<PFN_vkUpdateDescriptorSets>(
        m_window->vulkanInstance()->functions()->vkGetDeviceProcAddr(dev, "vkUpdateDescriptorSets"));

    const QString shaderDir = QString::fromLatin1(YOUSPLASH_SHADER_DIR);

    VkPipelineCacheCreateInfo pci{};
    pci.sType = VK_STRUCTURE_TYPE_PIPELINE_CACHE_CREATE_INFO;
    if (m_devFuncs->vkCreatePipelineCache(dev, &pci, nullptr, &m_pipelineCache) != VK_SUCCESS)
        qFatal("Failed to create pipeline cache");

    // Splat (3DGS) persistent buffer + tile bin/sort pipelines.
    initSplatResources();

    // --- Active-stroke textured quad ---
    {
        // Quad: 6 vertices, position (vec3) + uv (vec2), local [-1,1] at z=0.
        static const float quad[] = {
            -1.0f,  1.0f, 0.0f, 0.0f, 0.0f,
             1.0f,  1.0f, 0.0f, 1.0f, 0.0f,
            -1.0f, -1.0f, 0.0f, 0.0f, 1.0f,
            -1.0f, -1.0f, 0.0f, 0.0f, 1.0f,
             1.0f,  1.0f, 0.0f, 1.0f, 0.0f,
             1.0f, -1.0f, 0.0f, 1.0f, 1.0f,
        };
        createBuffer(dev, m_devFuncs, sizeof(quad), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT,
                     m_window->hostVisibleMemoryIndex(), &m_quadBuf, &m_quadBufMem);
        void *p = nullptr;
        if (m_devFuncs->vkMapMemory(dev, m_quadBufMem, 0, sizeof(quad), 0, &p) != VK_SUCCESS)
            qFatal("Failed to map quad buffer");
        std::memcpy(p, quad, sizeof(quad));
        m_devFuncs->vkUnmapMemory(dev, m_quadBufMem);

        // The active-stroke image/view/staging are created lazily in
        // ensureCanvasSize() once the framebuffer size is known.

        VkSamplerCreateInfo si{};
        si.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
        si.magFilter = VK_FILTER_LINEAR;
        si.minFilter = VK_FILTER_LINEAR;
        si.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        si.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        si.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        si.borderColor = VK_BORDER_COLOR_INT_OPAQUE_BLACK;
        si.unnormalizedCoordinates = VK_FALSE;
        si.compareEnable = VK_FALSE;
        si.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
        si.minLod = 0.0f;
        si.maxLod = 0.0f;
        si.mipLodBias = 0.0f;
        if (m_devFuncs->vkCreateSampler(dev, &si, nullptr, &m_sampler) != VK_SUCCESS)
            qFatal("Failed to create sampler");

        VkDescriptorSetLayoutBinding binding{};
        binding.binding = 0;
        binding.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        binding.descriptorCount = 1;
        binding.stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
        VkDescriptorSetLayoutCreateInfo dli{};
        dli.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        dli.bindingCount = 1;
        dli.pBindings = &binding;
        if (m_devFuncs->vkCreateDescriptorSetLayout(dev, &dli, nullptr, &m_descLayout) != VK_SUCCESS)
            qFatal("Failed to create descriptor set layout");

        VkDescriptorPoolSize poolSize{};
        poolSize.type = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        poolSize.descriptorCount = 1;
        VkDescriptorPoolCreateInfo pi{};
        pi.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
        pi.maxSets = 1;
        pi.poolSizeCount = 1;
        pi.pPoolSizes = &poolSize;
        if (m_devFuncs->vkCreateDescriptorPool(dev, &pi, nullptr, &m_descPool) != VK_SUCCESS)
            qFatal("Failed to create descriptor pool");

        VkDescriptorSetAllocateInfo ai{};
        ai.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        ai.descriptorPool = m_descPool;
        ai.descriptorSetCount = 1;
        ai.pSetLayouts = &m_descLayout;
        if (m_devFuncs->vkAllocateDescriptorSets(dev, &ai, &m_activeSet) != VK_SUCCESS)
            qFatal("Failed to allocate active descriptor set");

        // The descriptor write (image view) is deferred to ensureCanvasSize().

        VkPushConstantRange texPush{};
        texPush.stageFlags = VK_SHADER_STAGE_VERTEX_BIT;
        texPush.offset = 0;
        texPush.size = 64;
        VkPipelineLayoutCreateInfo texLayoutInfo{};
        texLayoutInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        texLayoutInfo.setLayoutCount = 1;
        texLayoutInfo.pSetLayouts = &m_descLayout;
        texLayoutInfo.pushConstantRangeCount = 1;
        texLayoutInfo.pPushConstantRanges = &texPush;
        if (m_devFuncs->vkCreatePipelineLayout(dev, &texLayoutInfo, nullptr, &m_texLayout) != VK_SUCCESS)
            qFatal("Failed to create tex pipeline layout");

        VkShaderModule vertModule = createShader(shaderDir + QStringLiteral("/tex.vert.spv"));
        VkShaderModule fragModule = createShader(shaderDir + QStringLiteral("/tex.frag.spv"));
        VkPipelineShaderStageCreateInfo stages[2]{};
        stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
        stages[0].module = vertModule;
        stages[0].pName = "main";
        stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
        stages[1].module = fragModule;
        stages[1].pName = "main";

        VkVertexInputBindingDescription texBinding{};
        texBinding.binding = 0;
        texBinding.stride = 5 * sizeof(float);
        texBinding.inputRate = VK_VERTEX_INPUT_RATE_VERTEX;
        VkVertexInputAttributeDescription texAttrs[2]{};
        texAttrs[0].location = 0;
        texAttrs[0].binding = 0;
        texAttrs[0].format = VK_FORMAT_R32G32B32_SFLOAT;
        texAttrs[0].offset = 0;
        texAttrs[1].location = 1;
        texAttrs[1].binding = 0;
        texAttrs[1].format = VK_FORMAT_R32G32_SFLOAT;
        texAttrs[1].offset = 3 * sizeof(float);
        VkPipelineVertexInputStateCreateInfo texVi{};
        texVi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
        texVi.vertexBindingDescriptionCount = 1;
        texVi.pVertexBindingDescriptions = &texBinding;
        texVi.vertexAttributeDescriptionCount = 2;
        texVi.pVertexAttributeDescriptions = texAttrs;

        VkPipelineInputAssemblyStateCreateInfo ia{};
        ia.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
        ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;

        VkPipelineViewportStateCreateInfo vp{};
        vp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
        vp.viewportCount = 1;
        vp.scissorCount = 1;

        VkPipelineRasterizationStateCreateInfo rs{};
        rs.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
        rs.polygonMode = VK_POLYGON_MODE_FILL;
        rs.cullMode = VK_CULL_MODE_NONE;
        rs.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
        rs.lineWidth = 1.0f;

        VkPipelineMultisampleStateCreateInfo ms{};
        ms.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
        ms.rasterizationSamples = m_window->sampleCountFlagBits();

        VkPipelineDepthStencilStateCreateInfo ds{};
        ds.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
        ds.depthTestEnable = VK_FALSE;
        ds.depthWriteEnable = VK_FALSE;

        VkPipelineColorBlendAttachmentState att{};
        att.blendEnable = VK_TRUE;
        att.colorWriteMask = 0xF;
        // Canvas is premultiplied: blend ONE / ONE_MINUS_SRC_ALPHA.
        att.srcColorBlendFactor = VK_BLEND_FACTOR_ONE;
        att.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
        att.colorBlendOp = VK_BLEND_OP_ADD;
        att.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
        att.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
        att.alphaBlendOp = VK_BLEND_OP_ADD;
        VkPipelineColorBlendStateCreateInfo cb{};
        cb.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
        cb.attachmentCount = 1;
        cb.pAttachments = &att;

        VkDynamicState dynEnable[] = { VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR };
        VkPipelineDynamicStateCreateInfo dyn{};
        dyn.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
        dyn.dynamicStateCount = 2;
        dyn.pDynamicStates = dynEnable;

        VkGraphicsPipelineCreateInfo info{};
        info.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
        info.stageCount = 2;
        info.pStages = stages;
        info.pVertexInputState = &texVi;
        info.pInputAssemblyState = &ia;
        info.pViewportState = &vp;
        info.pRasterizationState = &rs;
        info.pMultisampleState = &ms;
        info.pDepthStencilState = &ds;
        info.pColorBlendState = &cb;
        info.pDynamicState = &dyn;
        info.layout = m_texLayout;
        info.renderPass = m_window->defaultRenderPass();
        if (m_devFuncs->vkCreateGraphicsPipelines(dev, m_pipelineCache, 1, &info, nullptr, &m_texPipeline) != VK_SUCCESS)
            qFatal("Failed to create tex graphics pipeline");

        if (vertModule)
            m_devFuncs->vkDestroyShaderModule(dev, vertModule, nullptr);
        if (fragModule)
            m_devFuncs->vkDestroyShaderModule(dev, fragModule, nullptr);
    }

    // --- Fullscreen contrast overlay quad (solid tint, alpha blended, depth off) ---
    {
        VkPushConstantRange overlayPush{};
        overlayPush.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
        overlayPush.offset = 0;
        overlayPush.size = 80; // mat4 mvp + vec4 tint
        VkPipelineLayoutCreateInfo overlayLayoutInfo{};
        overlayLayoutInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        overlayLayoutInfo.pushConstantRangeCount = 1;
        overlayLayoutInfo.pPushConstantRanges = &overlayPush;
        if (m_devFuncs->vkCreatePipelineLayout(dev, &overlayLayoutInfo, nullptr, &m_overlayLayout) != VK_SUCCESS)
            qFatal("Failed to create overlay pipeline layout");

        VkShaderModule vertModule = createShader(shaderDir + QStringLiteral("/overlay.vert.spv"));
        VkShaderModule fragModule = createShader(shaderDir + QStringLiteral("/overlay.frag.spv"));

        if (vertModule && fragModule) {
        VkPipelineShaderStageCreateInfo stages[2]{};
        stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
        stages[0].module = vertModule;
        stages[0].pName = "main";
        stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
        stages[1].module = fragModule;
        stages[1].pName = "main";

        // Same vertex format as the tex quad: position (vec3) + uv (vec2).
        VkVertexInputBindingDescription binding{};
        binding.binding = 0;
        binding.stride = 5 * sizeof(float);
        binding.inputRate = VK_VERTEX_INPUT_RATE_VERTEX;
        VkVertexInputAttributeDescription attrs[2]{};
        attrs[0].location = 0;
        attrs[0].binding = 0;
        attrs[0].format = VK_FORMAT_R32G32B32_SFLOAT;
        attrs[0].offset = 0;
        attrs[1].location = 1;
        attrs[1].binding = 0;
        attrs[1].format = VK_FORMAT_R32G32_SFLOAT;
        attrs[1].offset = 3 * sizeof(float);
        VkPipelineVertexInputStateCreateInfo vi{};
        vi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
        vi.vertexBindingDescriptionCount = 1;
        vi.pVertexBindingDescriptions = &binding;
        vi.vertexAttributeDescriptionCount = 2;
        vi.pVertexAttributeDescriptions = attrs;

        VkPipelineInputAssemblyStateCreateInfo ia{};
        ia.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
        ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;

        VkPipelineViewportStateCreateInfo vp{};
        vp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
        vp.viewportCount = 1;
        vp.scissorCount = 1;

        VkPipelineRasterizationStateCreateInfo rs{};
        rs.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
        rs.polygonMode = VK_POLYGON_MODE_FILL;
        rs.cullMode = VK_CULL_MODE_NONE;
        rs.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
        rs.lineWidth = 1.0f;

        VkPipelineMultisampleStateCreateInfo ms{};
        ms.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
        ms.rasterizationSamples = m_window->sampleCountFlagBits();

        VkPipelineDepthStencilStateCreateInfo ds{};
        ds.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
        ds.depthTestEnable = VK_FALSE;
        ds.depthWriteEnable = VK_FALSE;

        VkPipelineColorBlendAttachmentState att{};
        att.blendEnable = VK_TRUE;
        att.colorWriteMask = 0xF;
        att.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
        att.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
        att.colorBlendOp = VK_BLEND_OP_ADD;
        att.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
        att.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
        att.alphaBlendOp = VK_BLEND_OP_ADD;
        VkPipelineColorBlendStateCreateInfo cb{};
        cb.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
        cb.attachmentCount = 1;
        cb.pAttachments = &att;

        VkDynamicState dynEnable[] = { VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR };
        VkPipelineDynamicStateCreateInfo dyn{};
        dyn.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
        dyn.dynamicStateCount = 2;
        dyn.pDynamicStates = dynEnable;

        VkGraphicsPipelineCreateInfo info{};
        info.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
        info.stageCount = 2;
        info.pStages = stages;
        info.pVertexInputState = &vi;
        info.pInputAssemblyState = &ia;
        info.pViewportState = &vp;
        info.pRasterizationState = &rs;
        info.pMultisampleState = &ms;
        info.pDepthStencilState = &ds;
        info.pColorBlendState = &cb;
        info.pDynamicState = &dyn;
        info.layout = m_overlayLayout;
        info.renderPass = m_window->defaultRenderPass();
        if (m_devFuncs->vkCreateGraphicsPipelines(dev, m_pipelineCache, 1, &info, nullptr, &m_overlayPipeline) != VK_SUCCESS)
            qFatal("Failed to create overlay graphics pipeline");
        }

        if (vertModule)
            m_devFuncs->vkDestroyShaderModule(dev, vertModule, nullptr);
        if (fragModule)
            m_devFuncs->vkDestroyShaderModule(dev, fragModule, nullptr);
    }

    // --- Hover marker pipeline (2D, push constants only) ---
    {
        VkPushConstantRange markerPush{};
        markerPush.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
        markerPush.offset = 0;
        markerPush.size = 40;

        VkPipelineLayoutCreateInfo markerLayoutInfo{};
        markerLayoutInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        markerLayoutInfo.pushConstantRangeCount = 1;
        markerLayoutInfo.pPushConstantRanges = &markerPush;
        if (m_devFuncs->vkCreatePipelineLayout(dev, &markerLayoutInfo, nullptr, &m_markerLayout) != VK_SUCCESS)
            qFatal("Failed to create marker pipeline layout");

        VkShaderModule markerVert = createShader(shaderDir + QStringLiteral("/marker.vert.spv"));
        VkShaderModule markerFrag = createShader(shaderDir + QStringLiteral("/marker.frag.spv"));

        VkGraphicsPipelineCreateInfo info{};
        info.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
        VkPipelineShaderStageCreateInfo stages[2]{};
        stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
        stages[0].module = markerVert;
        stages[0].pName = "main";
        stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
        stages[1].module = markerFrag;
        stages[1].pName = "main";
        info.stageCount = 2;
        info.pStages = stages;

        VkPipelineVertexInputStateCreateInfo markerVertexInput{};
        markerVertexInput.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
        info.pVertexInputState = &markerVertexInput;

        VkPipelineInputAssemblyStateCreateInfo markerIa{};
        markerIa.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
        markerIa.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP;
        info.pInputAssemblyState = &markerIa;

        VkPipelineViewportStateCreateInfo markerVp{};
        markerVp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
        markerVp.viewportCount = 1;
        markerVp.scissorCount = 1;
        info.pViewportState = &markerVp;

        VkPipelineRasterizationStateCreateInfo markerRs{};
        markerRs.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
        markerRs.polygonMode = VK_POLYGON_MODE_FILL;
        markerRs.cullMode = VK_CULL_MODE_NONE;
        markerRs.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
        markerRs.lineWidth = 1.0f;
        info.pRasterizationState = &markerRs;

        VkPipelineMultisampleStateCreateInfo markerMs{};
        markerMs.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
        markerMs.rasterizationSamples = m_window->sampleCountFlagBits();
        info.pMultisampleState = &markerMs;

        VkPipelineDepthStencilStateCreateInfo markerDs{};
        markerDs.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
        markerDs.depthTestEnable = VK_FALSE;
        markerDs.depthWriteEnable = VK_FALSE;
        info.pDepthStencilState = &markerDs;

        VkPipelineColorBlendAttachmentState markerAtt{};
        markerAtt.blendEnable = VK_TRUE;
        markerAtt.colorWriteMask = 0xF;
        markerAtt.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
        markerAtt.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
        markerAtt.colorBlendOp = VK_BLEND_OP_ADD;
        markerAtt.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
        markerAtt.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
        markerAtt.alphaBlendOp = VK_BLEND_OP_ADD;
        VkPipelineColorBlendStateCreateInfo markerCb{};
        markerCb.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
        markerCb.attachmentCount = 1;
        markerCb.pAttachments = &markerAtt;
        info.pColorBlendState = &markerCb;

        VkDynamicState markerDynEnable[] = { VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR };
        VkPipelineDynamicStateCreateInfo markerDyn{};
        markerDyn.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
        markerDyn.dynamicStateCount = 2;
        markerDyn.pDynamicStates = markerDynEnable;
        info.pDynamicState = &markerDyn;

        info.layout = m_markerLayout;
        info.renderPass = m_window->defaultRenderPass();
        if (m_devFuncs->vkCreateGraphicsPipelines(dev, m_pipelineCache, 1, &info, nullptr, &m_markerPipeline) != VK_SUCCESS)
            qFatal("Failed to create marker graphics pipeline");

        if (markerVert)
            m_devFuncs->vkDestroyShaderModule(dev, markerVert, nullptr);
        if (markerFrag)
            m_devFuncs->vkDestroyShaderModule(dev, markerFrag, nullptr);
    }

    // --- Orientation gizmo pipeline (3 colored axes + center dot, push only) ---
    {
        VkPushConstantRange gizmoPush{};
        gizmoPush.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
        gizmoPush.offset = 0;
        gizmoPush.size = 128; // center + viewport + 3*(tip + color), all vec4

        VkPipelineLayoutCreateInfo gizmoLayoutInfo{};
        gizmoLayoutInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        gizmoLayoutInfo.pushConstantRangeCount = 1;
        gizmoLayoutInfo.pPushConstantRanges = &gizmoPush;
        if (m_devFuncs->vkCreatePipelineLayout(dev, &gizmoLayoutInfo, nullptr, &m_gizmoLayout) != VK_SUCCESS)
            qFatal("Failed to create gizmo pipeline layout");

        VkShaderModule gizmoVert = createShader(shaderDir + QStringLiteral("/gizmo.vert.spv"));
        VkShaderModule gizmoFrag = createShader(shaderDir + QStringLiteral("/gizmo.frag.spv"));

        if (gizmoVert && gizmoFrag) {
            VkGraphicsPipelineCreateInfo info{};
            info.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
            VkPipelineShaderStageCreateInfo stages[2]{};
            stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
            stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
            stages[0].module = gizmoVert;
            stages[0].pName = "main";
            stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
            stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
            stages[1].module = gizmoFrag;
            stages[1].pName = "main";
            info.stageCount = 2;
            info.pStages = stages;

            VkPipelineVertexInputStateCreateInfo gizmoVi{};
            gizmoVi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
            info.pVertexInputState = &gizmoVi;

            VkPipelineInputAssemblyStateCreateInfo gizmoIa{};
            gizmoIa.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
            gizmoIa.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
            info.pInputAssemblyState = &gizmoIa;

            VkPipelineViewportStateCreateInfo gizmoVp{};
            gizmoVp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
            gizmoVp.viewportCount = 1;
            gizmoVp.scissorCount = 1;
            info.pViewportState = &gizmoVp;

            VkPipelineRasterizationStateCreateInfo gizmoRs{};
            gizmoRs.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
            gizmoRs.polygonMode = VK_POLYGON_MODE_FILL;
            gizmoRs.cullMode = VK_CULL_MODE_NONE;
            gizmoRs.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
            gizmoRs.lineWidth = 1.0f;
            info.pRasterizationState = &gizmoRs;

            VkPipelineMultisampleStateCreateInfo gizmoMs{};
            gizmoMs.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
            gizmoMs.rasterizationSamples = m_window->sampleCountFlagBits();
            info.pMultisampleState = &gizmoMs;

            VkPipelineDepthStencilStateCreateInfo gizmoDs{};
            gizmoDs.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
            gizmoDs.depthTestEnable = VK_FALSE;
            gizmoDs.depthWriteEnable = VK_FALSE;
            info.pDepthStencilState = &gizmoDs;

            VkPipelineColorBlendAttachmentState gizmoAtt{};
            gizmoAtt.blendEnable = VK_TRUE;
            gizmoAtt.colorWriteMask = 0xF;
            gizmoAtt.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
            gizmoAtt.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
            gizmoAtt.colorBlendOp = VK_BLEND_OP_ADD;
            gizmoAtt.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
            gizmoAtt.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
            gizmoAtt.alphaBlendOp = VK_BLEND_OP_ADD;
            VkPipelineColorBlendStateCreateInfo gizmoCb{};
            gizmoCb.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
            gizmoCb.attachmentCount = 1;
            gizmoCb.pAttachments = &gizmoAtt;
            info.pColorBlendState = &gizmoCb;

            VkDynamicState gizmoDynEnable[] = { VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR };
            VkPipelineDynamicStateCreateInfo gizmoDyn{};
            gizmoDyn.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
            gizmoDyn.dynamicStateCount = 2;
            gizmoDyn.pDynamicStates = gizmoDynEnable;
            info.pDynamicState = &gizmoDyn;

            info.layout = m_gizmoLayout;
            info.renderPass = m_window->defaultRenderPass();
            if (m_devFuncs->vkCreateGraphicsPipelines(dev, m_pipelineCache, 1, &info, nullptr, &m_gizmoPipeline) != VK_SUCCESS)
                qFatal("Failed to create gizmo graphics pipeline");
        }

        if (gizmoVert)
            m_devFuncs->vkDestroyShaderModule(dev, gizmoVert, nullptr);
        if (gizmoFrag)
            m_devFuncs->vkDestroyShaderModule(dev, gizmoFrag, nullptr);
    }

    // --- Navigation sphere pipeline (translucent 3D ball, depth test read-only) ---
    {
        // mvp(64) + invViewProj(64) + centerWorld(16) + tint(16) + viewport(16) = 176.
        VkPushConstantRange spherePush{};
        spherePush.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
        spherePush.offset = 0;
        spherePush.size = 176;

        VkPipelineLayoutCreateInfo sphereLayoutInfo{};
        sphereLayoutInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        sphereLayoutInfo.pushConstantRangeCount = 1;
        sphereLayoutInfo.pPushConstantRanges = &spherePush;
        if (m_devFuncs->vkCreatePipelineLayout(dev, &sphereLayoutInfo, nullptr, &m_sphereLayout) != VK_SUCCESS)
            qFatal("Failed to create sphere pipeline layout");

        VkShaderModule sphereVert = createShader(shaderDir + QStringLiteral("/sphere.vert.spv"));
        VkShaderModule sphereFrag = createShader(shaderDir + QStringLiteral("/sphere.frag.spv"));

        VkGraphicsPipelineCreateInfo info{};
        info.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
        VkPipelineShaderStageCreateInfo stages[2]{};
        stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
        stages[0].module = sphereVert;
        stages[0].pName = "main";
        stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
        stages[1].module = sphereFrag;
        stages[1].pName = "main";
        info.stageCount = 2;
        info.pStages = stages;

        VkPipelineVertexInputStateCreateInfo sphereVi{};
        sphereVi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
        info.pVertexInputState = &sphereVi;

        VkPipelineInputAssemblyStateCreateInfo sphereIa{};
        sphereIa.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
        sphereIa.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
        info.pInputAssemblyState = &sphereIa;

        VkPipelineViewportStateCreateInfo sphereVp{};
        sphereVp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
        sphereVp.viewportCount = 1;
        sphereVp.scissorCount = 1;
        info.pViewportState = &sphereVp;

        VkPipelineRasterizationStateCreateInfo sphereRs{};
        sphereRs.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
        sphereRs.polygonMode = VK_POLYGON_MODE_FILL;
        sphereRs.cullMode = VK_CULL_MODE_NONE;
        sphereRs.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
        sphereRs.lineWidth = 1.0f;
        info.pRasterizationState = &sphereRs;

        VkPipelineMultisampleStateCreateInfo sphereMs{};
        sphereMs.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
        sphereMs.rasterizationSamples = m_window->sampleCountFlagBits();
        info.pMultisampleState = &sphereMs;

        // Depth test OFF (pure translucent overlay, like the gizmo/marker): the ball
        // never clips or occludes the model as the world spins, so the piece can't
        // appear to "invert" behind the shell. Only the near (front) hemisphere is
        // emitted by the fragment shader, so it reads as a clean glass ball.
        VkPipelineDepthStencilStateCreateInfo sphereDs{};
        sphereDs.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
        sphereDs.depthTestEnable = VK_FALSE;
        sphereDs.depthWriteEnable = VK_FALSE;
        sphereDs.depthCompareOp = VK_COMPARE_OP_LESS;
        info.pDepthStencilState = &sphereDs;

        VkPipelineColorBlendAttachmentState sphereAtt{};
        sphereAtt.blendEnable = VK_TRUE;
        sphereAtt.colorWriteMask = 0xF;
        sphereAtt.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
        sphereAtt.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
        sphereAtt.colorBlendOp = VK_BLEND_OP_ADD;
        sphereAtt.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
        sphereAtt.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
        sphereAtt.alphaBlendOp = VK_BLEND_OP_ADD;
        VkPipelineColorBlendStateCreateInfo sphereCb{};
        sphereCb.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
        sphereCb.attachmentCount = 1;
        sphereCb.pAttachments = &sphereAtt;
        info.pColorBlendState = &sphereCb;

        VkDynamicState sphereDynEnable[] = { VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR };
        VkPipelineDynamicStateCreateInfo sphereDyn{};
        sphereDyn.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
        sphereDyn.dynamicStateCount = 2;
        sphereDyn.pDynamicStates = sphereDynEnable;
        info.pDynamicState = &sphereDyn;

        info.layout = m_sphereLayout;
        info.renderPass = m_window->defaultRenderPass();
        if (m_devFuncs->vkCreateGraphicsPipelines(dev, m_pipelineCache, 1, &info, nullptr, &m_spherePipeline) != VK_SUCCESS)
            qFatal("Failed to create sphere graphics pipeline");

        if (sphereVert)
            m_devFuncs->vkDestroyShaderModule(dev, sphereVert, nullptr);
        if (sphereFrag)
            m_devFuncs->vkDestroyShaderModule(dev, sphereFrag, nullptr);
    }

    // --- Screen-space line pipeline (selection bbox + transform gizmo) ---
    {
        VkPushConstantRange linePush{};
        linePush.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
        linePush.offset = 0;
        linePush.size = 16; // vec4 viewport

        VkPipelineLayoutCreateInfo lineLayoutInfo{};
        lineLayoutInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        lineLayoutInfo.pushConstantRangeCount = 1;
        lineLayoutInfo.pPushConstantRanges = &linePush;
        if (m_devFuncs->vkCreatePipelineLayout(dev, &lineLayoutInfo, nullptr, &m_lineLayout) != VK_SUCCESS)
            qFatal("Failed to create line pipeline layout");

        // One host-visible vertex buffer written each frame (device px + rgba).
        const VkDeviceSize lineBytes = VkDeviceSize(kLineVertsMax) * 6 * sizeof(float);
        createBuffer(dev, m_devFuncs, lineBytes, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT,
                     m_window->hostVisibleMemoryIndex(), &m_lineBuf, &m_lineBufMem);
        if (m_devFuncs->vkMapMemory(dev, m_lineBufMem, 0, lineBytes, 0, &m_lineBufPtr) != VK_SUCCESS)
            qFatal("Failed to map line vertex buffer");
        m_lineBufCap = lineBytes;

        VkShaderModule lineVert = createShader(shaderDir + QStringLiteral("/line.vert.spv"));
        VkShaderModule lineFrag = createShader(shaderDir + QStringLiteral("/line.frag.spv"));

        if (lineVert && lineFrag) {
            VkGraphicsPipelineCreateInfo info{};
            info.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
            VkPipelineShaderStageCreateInfo stages[2]{};
            stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
            stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
            stages[0].module = lineVert;
            stages[0].pName = "main";
            stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
            stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
            stages[1].module = lineFrag;
            stages[1].pName = "main";
            info.stageCount = 2;
            info.pStages = stages;

            VkVertexInputBindingDescription lineBinding{};
            lineBinding.binding = 0;
            lineBinding.stride = 6 * sizeof(float);
            lineBinding.inputRate = VK_VERTEX_INPUT_RATE_VERTEX;
            VkVertexInputAttributeDescription lineAttrs[2]{};
            lineAttrs[0].location = 0;
            lineAttrs[0].binding = 0;
            lineAttrs[0].format = VK_FORMAT_R32G32_SFLOAT; // posPx
            lineAttrs[0].offset = 0;
            lineAttrs[1].location = 1;
            lineAttrs[1].binding = 0;
            lineAttrs[1].format = VK_FORMAT_R32G32B32A32_SFLOAT; // color
            lineAttrs[1].offset = 2 * sizeof(float);
            VkPipelineVertexInputStateCreateInfo lineVi{};
            lineVi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
            lineVi.vertexBindingDescriptionCount = 1;
            lineVi.pVertexBindingDescriptions = &lineBinding;
            lineVi.vertexAttributeDescriptionCount = 2;
            lineVi.pVertexAttributeDescriptions = lineAttrs;
            info.pVertexInputState = &lineVi;

            VkPipelineInputAssemblyStateCreateInfo lineIa{};
            lineIa.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
            lineIa.topology = VK_PRIMITIVE_TOPOLOGY_LINE_LIST;
            info.pInputAssemblyState = &lineIa;

            VkPipelineViewportStateCreateInfo lineVp{};
            lineVp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
            lineVp.viewportCount = 1;
            lineVp.scissorCount = 1;
            info.pViewportState = &lineVp;

            VkPipelineRasterizationStateCreateInfo lineRs{};
            lineRs.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
            lineRs.polygonMode = VK_POLYGON_MODE_FILL;
            lineRs.cullMode = VK_CULL_MODE_NONE;
            lineRs.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
            lineRs.lineWidth = 1.0f;
            info.pRasterizationState = &lineRs;

            VkPipelineMultisampleStateCreateInfo lineMs{};
            lineMs.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
            lineMs.rasterizationSamples = m_window->sampleCountFlagBits();
            info.pMultisampleState = &lineMs;

            VkPipelineDepthStencilStateCreateInfo lineDs{};
            lineDs.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
            lineDs.depthTestEnable = VK_FALSE;
            lineDs.depthWriteEnable = VK_FALSE;
            info.pDepthStencilState = &lineDs;

            VkPipelineColorBlendAttachmentState lineAtt{};
            lineAtt.blendEnable = VK_TRUE;
            lineAtt.colorWriteMask = 0xF;
            lineAtt.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
            lineAtt.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
            lineAtt.colorBlendOp = VK_BLEND_OP_ADD;
            lineAtt.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
            lineAtt.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
            lineAtt.alphaBlendOp = VK_BLEND_OP_ADD;
            VkPipelineColorBlendStateCreateInfo lineCb{};
            lineCb.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
            lineCb.attachmentCount = 1;
            lineCb.pAttachments = &lineAtt;
            info.pColorBlendState = &lineCb;

            VkDynamicState lineDynEnable[] = { VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR };
            VkPipelineDynamicStateCreateInfo lineDyn{};
            lineDyn.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
            lineDyn.dynamicStateCount = 2;
            lineDyn.pDynamicStates = lineDynEnable;
            info.pDynamicState = &lineDyn;

            info.layout = m_lineLayout;
            info.renderPass = m_window->defaultRenderPass();
            if (m_devFuncs->vkCreateGraphicsPipelines(dev, m_pipelineCache, 1, &info, nullptr,
                                                      &m_linePipeline) != VK_SUCCESS)
                qFatal("Failed to create line graphics pipeline");
        }

        if (lineVert)
            m_devFuncs->vkDestroyShaderModule(dev, lineVert, nullptr);
        if (lineFrag)
            m_devFuncs->vkDestroyShaderModule(dev, lineFrag, nullptr);
    }
}

void PlaneRenderer::initSwapChainResources()
{
}

void PlaneRenderer::releaseSwapChainResources()
{
}

void PlaneRenderer::ensureCanvasSize(const QSize &sz)
{
    const uint32_t w = static_cast<uint32_t>(sz.width());
    const uint32_t h = static_cast<uint32_t>(sz.height());
    if (w == 0 || h == 0)
        return;
    if (m_activeImage && m_activeW == w && m_activeH == h)
        return;

    VkDevice dev = m_window->device();

    // Tear down the old active-stroke resources (if any).
    if (m_activeView) { m_devFuncs->vkDestroyImageView(dev, m_activeView, nullptr); m_activeView = VK_NULL_HANDLE; }
    if (m_activeImage) { m_devFuncs->vkDestroyImage(dev, m_activeImage, nullptr); m_activeImage = VK_NULL_HANDLE; }
    if (m_activeMem) { m_devFuncs->vkFreeMemory(dev, m_activeMem, nullptr); m_activeMem = VK_NULL_HANDLE; }
    if (m_stagingBuf) { m_devFuncs->vkDestroyBuffer(dev, m_stagingBuf, nullptr); m_stagingBuf = VK_NULL_HANDLE; }
    if (m_stagingMem) { m_devFuncs->vkFreeMemory(dev, m_stagingMem, nullptr); m_stagingMem = VK_NULL_HANDLE; m_stagingPtr = nullptr; }

    // Staging buffer (host visible) sized to the new image.
    const VkDeviceSize imageSize = static_cast<VkDeviceSize>(w) * h * 4;
    createBuffer(dev, m_devFuncs, imageSize, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                 m_window->hostVisibleMemoryIndex(), &m_stagingBuf, &m_stagingMem);
    if (m_devFuncs->vkMapMemory(dev, m_stagingMem, 0, imageSize, 0, &m_stagingPtr) != VK_SUCCESS)
        qFatal("Failed to map staging buffer");

    // Device-local sampled image.
    VkImageCreateInfo ii{};
    ii.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    ii.imageType = VK_IMAGE_TYPE_2D;
    ii.format = VK_FORMAT_R8G8B8A8_UNORM;
    ii.extent = { w, h, 1 };
    ii.mipLevels = 1;
    ii.arrayLayers = 1;
    ii.samples = VK_SAMPLE_COUNT_1_BIT;
    ii.tiling = VK_IMAGE_TILING_OPTIMAL;
    ii.usage = VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    ii.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    ii.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    if (m_devFuncs->vkCreateImage(dev, &ii, nullptr, &m_activeImage) != VK_SUCCESS)
        qFatal("Failed to create active image");

    VkMemoryRequirements ireq;
    m_devFuncs->vkGetImageMemoryRequirements(dev, m_activeImage, &ireq);
    VkMemoryAllocateInfo iai{};
    iai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    iai.allocationSize = ireq.size;
    iai.memoryTypeIndex = m_window->deviceLocalMemoryIndex();
    if (m_devFuncs->vkAllocateMemory(dev, &iai, nullptr, &m_activeMem) != VK_SUCCESS)
        qFatal("Failed to allocate active image memory");
    if (m_devFuncs->vkBindImageMemory(dev, m_activeImage, m_activeMem, 0) != VK_SUCCESS)
        qFatal("Failed to bind active image memory");

    VkImageViewCreateInfo vi{};
    vi.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    vi.image = m_activeImage;
    vi.viewType = VK_IMAGE_VIEW_TYPE_2D;
    vi.format = VK_FORMAT_R8G8B8A8_UNORM;
    vi.subresourceRange = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1 };
    if (m_devFuncs->vkCreateImageView(dev, &vi, nullptr, &m_activeView) != VK_SUCCESS)
        qFatal("Failed to create active image view");

    // Re-point the descriptor set at the new view.
    VkDescriptorImageInfo imageInfo{};
    imageInfo.imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    imageInfo.imageView = m_activeView;
    imageInfo.sampler = m_sampler;
    VkWriteDescriptorSet write{};
    write.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    write.dstSet = m_activeSet;
    write.dstBinding = 0;
    write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    write.descriptorCount = 1;
    write.pImageInfo = &imageInfo;
    m_updateDesc(dev, 1, &write, 0, nullptr);

    m_activeW = w;
    m_activeH = h;
    m_activeLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    m_canvas.resize(int(w), int(h));
}

void PlaneRenderer::requestCommit()
{
    // The stroke is the painted raster: snapshot it (copy-on-write, cheap) and
    // clear the live canvas. Nothing is kept between strokes.
    if (!m_canvas.hasContent())
        return;
    m_pending.raster = m_canvas.image();
    if (m_modifierActive) {
        // Two-phase modifier stroke: carry the press-frozen intent; the kind
        // field routes the deferred dispatch to commitModifierStroke.
        m_pending.kind = m_modifierKind;
        m_pending.modifier = m_modIntent;
    } else {
        // Glue stroke: the press-frozen paint intent (frozen by the window at
        // press, handed in via beginSplatGlue) — immune to later slider moves.
        m_pending.kind = StrokeKind::Glue;
        m_pending.paint = m_gluePaint;
    }
    m_canvas.clear();
    m_modifierActive = false;
    m_outlineValid = false;
    m_modifierOutline.clear();
    m_pendingCommit = true;
}

void PlaneRenderer::commitStroke(bool splatGlue)
{
    // Actual work is deferred to startNextFrame (needs the current orbit/size).
    requestCommit();
    // Only mark the pending commit as Glue when there is actually a raster
    // to commit (an empty canvas leaves m_pendingCommit false).
    m_pendingKind = (splatGlue && m_pendingCommit) ? PendingKind::Glue : PendingKind::None;
}

void PlaneRenderer::clearAll()
{
    cancelTransientStroke();
    // Drop every layer and its oracle, back to a single empty default layer
    // (composite + upload watermark reset inside SplatLayers).
    m_layers.resetToSingleLayer();
}

void PlaneRenderer::cancelTransientStroke()
{
    m_pending = Stroke{};
    m_canvas.clear();
    m_hover = Nearest{};
    m_anchor = Nearest{};
    m_pendingCommit = false;
    m_pendingKind = PendingKind::None;
    // Modifier-stroke state must never fire into a swapped-in layer either.
    m_modifierActive = false;
    m_outlineValid = false;
    m_modifierOutline.clear();
    // Glue-stroke base/contact state must never fire into a swapped-in layer.
    m_glueStroke = false;
    m_glueBase.clear();
    m_glueHitBase.clear();
    m_glueHoverValid = false;
    m_gluePlaneValid = false;
    m_usePlane = false;
    m_planeUser = false;
    m_lineData.clear();
}

ProjectData PlaneRenderer::collectProjectData() const
{
    ProjectData data = ::collectProjectData(m_layers);
    data.splatSeed = m_splatSeed;
    return data;
}

bool PlaneRenderer::applyProjectData(const ProjectData &data)
{
    // Validate + build the replacement off to the side first; the live
    // layers stay untouched when the data is invalid.
    SplatLayers temp;
    if (!restoreProjectLayers(temp, data))
        return false;
    // No queued glue commit / pending stroke may survive into the new scene.
    cancelTransientStroke();
    m_layers = std::move(temp);
    m_splatSeed = data.splatSeed;
    return true;
}

bool PlaneRenderer::addLayer()
{
    m_layers.addLayer();
    return true;
}

bool PlaneRenderer::removeLayer(size_t i) { return m_layers.removeLayer(i); }
bool PlaneRenderer::moveLayer(size_t from, size_t to) { return m_layers.moveLayer(from, to); }
bool PlaneRenderer::renameLayer(size_t i, const std::string &name)
{
    return m_layers.renameLayer(i, name);
}
bool PlaneRenderer::setLayerVisible(size_t i, bool visible) { return m_layers.setVisible(i, visible); }
bool PlaneRenderer::setLayerHit(size_t i, bool hit) { return m_layers.setHit(i, hit); }
bool PlaneRenderer::setActiveLayer(size_t i) { return m_layers.setActive(i); }

float PlaneRenderer::sceneRadius() const
{
    // Union AABB of the VISIBLE layers (the composite), so hiding a layer shrinks
    // the projection/zoom bounds. 0 when nothing is visible.
    return m_layers.sceneRadiusVisible();
}

float PlaneRenderer::sphereRadius() const
{
    // Constant reference radius scaled by camDist (see trackballRadiusWorld in
    // projection.hpp): independent of sceneRadius(), so the trackball's
    // degrees-per-pixel does not slow down as splats are added, and identical
    // for picking, the drawn sphere and the hover marker. The helper keeps the
    // camera strictly outside the sphere (clamp to 80% of the camera-to-pivot
    // distance): with the pivot panned very close to the camera a larger ball
    // would engulf it and spherePick would grab the far (back) shell, which
    // reads as the world "inverting" on a tiny drag.
    const QVector3D C = m_window->cursorWorld();
    const float camDist = m_window->camDist();
    const float dx = C.x();
    const float dy = C.y();
    const float dz = camDist - C.z();
    const float d = std::sqrt(dx * dx + dy * dy + dz * dz);
    return trackballRadiusWorld(camDist, d);
}

void PlaneRenderer::setStrokePlane(const QVector3D &p0, const QVector3D &p1, const QVector3D &p2,
                                   const QVector3D &n, float d, float depth)
{
    m_usePlane = true;
    m_planePts[0] = p0;
    m_planePts[1] = p1;
    m_planePts[2] = p2;
    m_planeN = n;
    m_planeD = d;
    m_paintDepth = depth;
}

float PlaneRenderer::paintDepth() const
{
    return m_usePlane ? m_paintDepth : kRefCamDist;
}

bool PlaneRenderer::sphereTraceModel(const QVector3D &ro, const QVector3D &rd, float &t) const
{
    // Splat-only front query: ray-march the splat AABB and return the first point
    // that falls inside any splat's oriented ellipsoid. Used by the SplatGlue
    // hover and the "never behind" front clamp; with an empty cloud it returns
    // false (callers then fall back to the camera-plane prior / field alone).
    // Contact queries trace the effective-hit layers (hit && visible) and keep
    // the global minimum t; hit layers only decide placement, never emission.
    const float step = std::max(1.0f * splatcfg::kCellSize, 0.005f);
    const float rGather = std::max(1.5f * splatcfg::kCellSize, 0.02f);
    bool found = false;
    float bestT = 0.0f;
    for (size_t idx : m_layers.hitLayerIndices()) {
        const SplatVolume &vol = m_layers.layer(idx).volume;
        if (!vol.boundsValid() || vol.totalSplats() == 0)
            continue;
        const float *bmin = vol.boundsMin();
        const float *bmax = vol.boundsMax();
        const QVector3D lo(bmin[0], bmin[1], bmin[2]);
        const QVector3D hi(bmax[0], bmax[1], bmax[2]);
        float tN = 0.0f, tF = 0.0f;
        if (!rayBox(ro, rd, lo, hi, tN, tF))
            continue;
        const float tStart = std::max(tN, 0.0f);
        if (!found)
            bestT = tStart; // placeholder until the first hit; only read when found
        for (float tt = tStart; tt <= tF; tt += step) {
            if (found && tt >= bestT)
                break; // this volume cannot beat the global front any more
            const QVector3D p = ro + rd * tt;
            const float pf[3] = { float(p.x()), float(p.y()), float(p.z()) };
            const std::vector<Splat> cand = vol.gatherInRadius(pf, rGather);
            bool hitHere = false;
            for (const Splat &sp : cand) {
                const float sx = sp.scale[0], sy = sp.scale[1], sz = sp.scale[2];
                if (sx <= 1e-6f || sy <= 1e-6f || sz <= 1e-6f)
                    continue;
                const QQuaternion q(sp.quat[1], sp.quat[2], sp.quat[3], sp.quat[0]);
                const QVector3D d = p - QVector3D(sp.pos[0], sp.pos[1], sp.pos[2]);
                const QVector3D l = q.conjugated().rotatedVector(d);
                const float e = (l.x() * l.x()) / (sx * sx) + (l.y() * l.y()) / (sy * sy) +
                                (l.z() * l.z()) / (sz * sz);
                if (e <= 1.0f) {
                    if (!found || tt < bestT) {
                        bestT = tt;
                        found = true;
                    }
                    hitHere = true;
                    break;
                }
            }
            if (hitHere)
                break; // first hit in this volume is its frontmost (tt ascends)
        }
    }
    if (found)
        t = bestT;
    return found;
}

// Hover/glue disabled (see plan); kept dormant for a future revision. Without an
// updateHover() call, m_hover stays invalid, so no marker is drawn and the weld
// anchor (m_anchor) stays invalid.
void PlaneRenderer::updateHover(const QPointF &cursorDevicePx)
{
    m_hover = Nearest{};
    const QSize sz = m_window->swapChainImageSize();
    if (sz.isEmpty())
        return;

    QVector3D ro, rd;
    cursorRay(sz, m_window->modelMatrix().inverted(), m_window->camDist(), cursorDevicePx, ro, rd);

    float t = 0.0f;
    if (sphereTraceModel(ro, rd, t) && t <= m_window->camDist() + 0.5f) {
        m_hover.valid = true;
        m_hover.screenPx = cursorDevicePx;
        m_hover.depth = t;
        m_hover.modelPoint = ro + rd * t;
    }
}

void PlaneRenderer::clearHover()
{
    m_hover = Nearest{};
}

void PlaneRenderer::captureAnchor()
{
    m_anchor = m_hover;
}

// Pack signed voxel coords into an int64 (21 bits per axis, two's complement),
// matching the flood-fill keying.
static int64_t packVoxelCoord(int x, int y, int z)
{
    const uint64_t m = (uint64_t(1) << 21) - 1;
    return int64_t(((uint64_t(uint32_t(x)) & m) << 42) | ((uint64_t(uint32_t(y)) & m) << 21) |
                   (uint64_t(uint32_t(z)) & m));
}

// Nearest surface voxel (|dist| < kSurfBand) to the grid coord (sx,sy,sz) in a
// 5^3 neighbourhood. Returns false when none is within the band.
static bool nearestSurfaceVoxel(const SdfVolume &vol, int sx, int sy, int sz, int out[3])
{
    int bestX = 0, bestY = 0, bestZ = 0;
    bool haveBest = false;
    float bestAbs = std::numeric_limits<float>::max();
    for (int dz = -2; dz <= 2; ++dz)
        for (int dy = -2; dy <= 2; ++dy)
            for (int dx = -2; dx <= 2; ++dx) {
                const int x = sx + dx, y = sy + dy, z = sz + dz;
                const float a = std::fabs(vol.distAt(x, y, z));
                if (a < bestAbs) { bestAbs = a; bestX = x; bestY = y; bestZ = z; haveBest = true; }
            }
    if (!haveBest || bestAbs > sdfcfg::kSurfBand)
        return false;
    out[0] = bestX;
    out[1] = bestY;
    out[2] = bestZ;
    return true;
}

// Flood fill 6-connected over solid voxels (dist < band: includes the negative
// interior so the selection has mass) into m_selVoxels.
// --- Screen-space line overlay (load-bbox + transform gizmo) ---------------
void PlaneRenderer::lineBegin()
{
    m_lineData.clear();
}

void PlaneRenderer::lineSeg(const QPointF &aPx, const QPointF &bPx, const QVector3D &color)
{
    // 2 vertices * (vec2 pos + vec4 color).
    if (m_lineData.size() + 12 > size_t(kLineVertsMax) * 6)
        return; // buffer full: drop extra segments (not expected in practice)
    const float a[2] = {float(aPx.x()), float(aPx.y())};
    const float b[2] = {float(bPx.x()), float(bPx.y())};
    const float c[4] = {color.x(), color.y(), color.z(), 1.0f};
    m_lineData.insert(m_lineData.end(),
                      {a[0], a[1], c[0], c[1], c[2], c[3], b[0], b[1], c[0], c[1], c[2], c[3]});
}

void PlaneRenderer::lineFlush(VkCommandBuffer cb, const QSize &sz)
{
    if (m_lineData.empty() || !m_linePipeline || !m_lineBufPtr)
        return;
    const size_t n = std::min(m_lineData.size(), size_t(kLineVertsMax) * 6);
    std::memcpy(m_lineBufPtr, m_lineData.data(), n * sizeof(float));
    const VkDeviceSize bytes = VkDeviceSize(n) * sizeof(float);
    VkMappedMemoryRange range{};
    range.sType = VK_STRUCTURE_TYPE_MAPPED_MEMORY_RANGE;
    range.memory = m_lineBufMem;
    range.offset = 0;
    range.size = bytes;
    m_devFuncs->vkFlushMappedMemoryRanges(m_window->device(), 1, &range);

    struct LinePush {
        float viewport[4];
    } pc;
    pc.viewport[0] = float(sz.width());
    pc.viewport[1] = float(sz.height());
    pc.viewport[2] = 0.0f;
    pc.viewport[3] = 0.0f;
    m_devFuncs->vkCmdBindPipeline(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, m_linePipeline);
    VkDeviceSize vbOffset = 0;
    m_devFuncs->vkCmdBindVertexBuffers(cb, 0, 1, &m_lineBuf, &vbOffset);
    m_devFuncs->vkCmdPushConstants(cb, m_lineLayout,
                                   VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0,
                                   sizeof(pc), &pc);
    m_devFuncs->vkCmdDraw(cb, uint32_t(n / 6), 1, 0, 0);
    m_lineData.clear();
}

void PlaneRenderer::releaseResources()
{
    VkDevice dev = m_window->device();

    // The CPU layers (volumes + oracles + composite) persist across a device
    // release; only the GPU resources below are torn down. initSplatResources
    // forces a full re-upload so the recreated buffer is refilled.
    m_canvas.clear();

    if (m_texPipeline) {
        m_devFuncs->vkDestroyPipeline(dev, m_texPipeline, nullptr);
        m_texPipeline = VK_NULL_HANDLE;
    }
    if (m_overlayPipeline) {
        m_devFuncs->vkDestroyPipeline(dev, m_overlayPipeline, nullptr);
        m_overlayPipeline = VK_NULL_HANDLE;
    }
    if (m_markerPipeline) {
        m_devFuncs->vkDestroyPipeline(dev, m_markerPipeline, nullptr);
        m_markerPipeline = VK_NULL_HANDLE;
    }
    if (m_gizmoPipeline) {
        m_devFuncs->vkDestroyPipeline(dev, m_gizmoPipeline, nullptr);
        m_gizmoPipeline = VK_NULL_HANDLE;
    }
    if (m_spherePipeline) {
        m_devFuncs->vkDestroyPipeline(dev, m_spherePipeline, nullptr);
        m_spherePipeline = VK_NULL_HANDLE;
    }
    if (m_linePipeline) {
        m_devFuncs->vkDestroyPipeline(dev, m_linePipeline, nullptr);
        m_linePipeline = VK_NULL_HANDLE;
    }
    if (m_lineBuf) {
        m_devFuncs->vkDestroyBuffer(dev, m_lineBuf, nullptr);
        m_lineBuf = VK_NULL_HANDLE;
    }
    if (m_lineBufMem) {
        if (m_lineBufPtr) { m_devFuncs->vkUnmapMemory(dev, m_lineBufMem); m_lineBufPtr = nullptr; }
        m_devFuncs->vkFreeMemory(dev, m_lineBufMem, nullptr);
        m_lineBufMem = VK_NULL_HANDLE;
    }
    m_lineBufCap = 0;
    if (m_texLayout) {
        m_devFuncs->vkDestroyPipelineLayout(dev, m_texLayout, nullptr);
        m_texLayout = VK_NULL_HANDLE;
    }
    if (m_overlayLayout) {
        m_devFuncs->vkDestroyPipelineLayout(dev, m_overlayLayout, nullptr);
        m_overlayLayout = VK_NULL_HANDLE;
    }
    if (m_markerLayout) {
        m_devFuncs->vkDestroyPipelineLayout(dev, m_markerLayout, nullptr);
        m_markerLayout = VK_NULL_HANDLE;
    }
    if (m_gizmoLayout) {
        m_devFuncs->vkDestroyPipelineLayout(dev, m_gizmoLayout, nullptr);
        m_gizmoLayout = VK_NULL_HANDLE;
    }
    if (m_sphereLayout) {
        m_devFuncs->vkDestroyPipelineLayout(dev, m_sphereLayout, nullptr);
        m_sphereLayout = VK_NULL_HANDLE;
    }
    if (m_lineLayout) {
        m_devFuncs->vkDestroyPipelineLayout(dev, m_lineLayout, nullptr);
        m_lineLayout = VK_NULL_HANDLE;
    }
    if (m_pipelineCache) {
        m_devFuncs->vkDestroyPipelineCache(dev, m_pipelineCache, nullptr);
        m_pipelineCache = VK_NULL_HANDLE;
    }
    if (m_descPool) {
        m_devFuncs->vkDestroyDescriptorPool(dev, m_descPool, nullptr);
        m_descPool = VK_NULL_HANDLE;
    }
    if (m_descLayout) {
        m_devFuncs->vkDestroyDescriptorSetLayout(dev, m_descLayout, nullptr);
        m_descLayout = VK_NULL_HANDLE;
    }
    if (m_sampler) {
        m_devFuncs->vkDestroySampler(dev, m_sampler, nullptr);
        m_sampler = VK_NULL_HANDLE;
    }
    if (m_activeView) {
        m_devFuncs->vkDestroyImageView(dev, m_activeView, nullptr);
        m_activeView = VK_NULL_HANDLE;
    }
    if (m_activeImage) {
        m_devFuncs->vkDestroyImage(dev, m_activeImage, nullptr);
        m_activeImage = VK_NULL_HANDLE;
    }
    if (m_activeMem) {
        m_devFuncs->vkFreeMemory(dev, m_activeMem, nullptr);
        m_activeMem = VK_NULL_HANDLE;
    }
    if (m_stagingBuf) {
        m_devFuncs->vkDestroyBuffer(dev, m_stagingBuf, nullptr);
        m_stagingBuf = VK_NULL_HANDLE;
    }
    if (m_stagingMem) {
        m_devFuncs->vkFreeMemory(dev, m_stagingMem, nullptr);
        m_stagingMem = VK_NULL_HANDLE;
        m_stagingPtr = nullptr;
    }
    if (m_quadBuf) {
        m_devFuncs->vkDestroyBuffer(dev, m_quadBuf, nullptr);
        m_quadBuf = VK_NULL_HANDLE;
    }
    if (m_quadBufMem) {
        m_devFuncs->vkFreeMemory(dev, m_quadBufMem, nullptr);
        m_quadBufMem = VK_NULL_HANDLE;
    }

    destroySplatResources();
}

bool PlaneRenderer::commitSplatGlueStroke(const Stroke &s, const QSize &sz, float camDist,
                                          const QMatrix4x4 &modelInv, uint32_t seed)
{
    if (sz.isEmpty())
        return false;

    const uint8_t *rasterBits = reinterpret_cast<const uint8_t *>(s.raster.constBits());
    const int rw = s.raster.width();
    const int rh = s.raster.height();
    if (rw <= 0 || rh <= 0)
        return false;

    // Whole-stroke region (edt <= 0) and its pixel bbox. Everything below is
    // driven by this 2D region: contacts, sheet, N and the rejection sampling.
    const std::vector<float> edt = mask::signedDistanceField(rasterBits, rw, rh, 0);
    splatglue::BBox bb;
    if (!splatglue::regionBBox(edt.data(), rw, rh, bb))
        return false;

    // Reference sizing at the stroke plane depth. The plane is armed to the
    // cursor depth on press (step 2), so the 2D preview and the emitted splats
    // share the same world size (paintDepth() == cursorDepth()).
    const float centerDepth = std::max(0.05f, paintDepth());
    const float wpp = worldPerPx(centerDepth, sz.height());
    // Match SplatPaint's scaling exactly: the footprint radius (device px) is
    // brushRadius*dpr*(centerDepth/camDist), so refHalfWidth carries the same
    // (centerDepth/camDist) compensation. Without it the splats balloon when
    // zoomed in and the cloud reads as a solid mass instead of distinct points.
    // Executor translation of the press-frozen paint intent (the commit reads
    // ONLY the intent, never the live settings members). Device-px width and
    // world-per-logical-px derive from the logical Size exactly as the old
    // widthPx path did (widthPx was 2*size*dpr), so dpr and the
    // centerDepth/camDist factors are not double-counted.
    const toolintent::PaintIntent &intent = s.paint;
    const bool filmMode = intent.glueMode == toolintent::kGlueFilm;
    const float intentAlphaF = float((intent.rgba >> 24) & 0xFFu) / 255.0f;
    const float dprDev = m_window ? float(m_window->devicePixelRatio()) : 1.0f;
    const float widthPxDev = 2.0f * float(intent.sizePx) * dprDev;
    const float refHalfWidth = 0.5f * widthPxDev * (centerDepth / camDist) * wpp;
    // Depth (0..100 logical px, Size-independent): one helper shared by all
    // three emitters; world per logical px = refHalfWidth / logical Size.
    const float wppLogical =
        intent.sizePx > 0 ? refHalfWidth / float(intent.sizePx) : 0.0f;
    const float halfThick = splatcfg::halfThicknessWorld(intent.depthPx, wppLogical,
                                                         2.0f * sdfcfg::kVoxelSize);

    // View normal (model space) and the shared projection frame.
    const QVector3D viewN = modelInv.mapVector(QVector3D(0.0f, 0.0f, 1.0f));
    const QVector3D nView = viewN.lengthSquared() > 1e-8f ? viewN.normalized() : QVector3D(0, 0, 1);
    const sdf::Vec n{float(nView.x()), float(nView.y()), float(nView.z())};

    ViewFrame vf;
    const QMatrix4x4 model = modelInv.inverted();
    std::copy(model.constData(), model.constData() + 16, vf.model);
    vf.camDist = camDist;
    vf.tanHalfFov = std::tan(kFovDeg * 0.5f * kDeg2Rad);
    vf.aspect = sz.height() > 0 ? float(sz.width()) / float(sz.height()) : 1.0f;
    vf.fbW = sz.width();
    vf.fbH = sz.height();

    // --- Contacts: SDF surface + pre-stroke splats under the region -----------
    // Two gathers with different roles: `hitNear` is the union over the
    // effective-hit layers and feeds ONLY the projected contacts (placement);
    // `activeNear` is today's active-only gather and feeds ONLY the PCA
    // surface normal and the cheap AO neighbour count.
    std::vector<Splat> activeNear;
    std::vector<Splat> hitNear;

    // Projected contacts, the single contact source for BOTH the per-sample front
    // query ("never behind") and the depth field D(x,y): the SDF grid hits plus
    // every pre-stroke splat projected near the region. For each sample pixel we
    // take the front-most contact within the brush tolerance, so a camera ray
    // that finds no SDF surface of its own still sticks to the existing cloud
    // ("glue over glue") and never sinks behind the mass.
    std::vector<splatglue::ProjSplat> projSplats;

    // (a) SDF surface: sphere-trace a GRID over the WHOLE filled region (not
    // just the contour). A filled stroke's interior has no contour, so with
    // contour-only contacts the interior falls back to the camera-plane prior
    // and the body sinks to the middle of the piece. Sampling the interior
    // gives front-surface contacts everywhere, so the stroke sticks to the
    // visible face. 16x16 = 256 rays (== kGlueMaxSamples budget).
    {
        const int G = 16;
        for (int j = 0; j < G; ++j) {
            const float sy = float(bb.y0) + (float(bb.height()) - 1.0f) * float(j) / float(G - 1);
            for (int i = 0; i < G; ++i) {
                const float sx = float(bb.x0) + (float(bb.width()) - 1.0f) * float(i) / float(G - 1);
                const int ix = int(sx), iy = int(sy);
                if (ix < 0 || iy < 0 || ix >= rw || iy >= rh)
                    continue;
                if (edt[size_t(iy) * size_t(rw) + size_t(ix)] > 0.0f)
                    continue; // only the drawn region gets surface contacts
                QVector3D ro, rd;
                cursorRay(sz, modelInv, camDist, QPointF(sx, sy), ro, rd);
                float t = 0.0f;
                if (!sphereTraceModel(ro, rd, t) || t > camDist + 0.5f)
                    continue;
                const QVector3D qw = ro + rd * t; // model space (frontmost)
                const float dq = QVector3D::dotProduct(qw, nView);
                // Feed the per-pixel front query and the field contact grid
                // (radiusPx 0 -> the brush tolerance drives coverage), so a sample
                // just off the grid that has no hit of its own still sees this
                // front and cannot sink behind it.
                projSplats.push_back(splatglue::ProjSplat{sx, sy, dq, 0.0f});
            }
        }
    }

    // Screen-space coverage tolerance for the splat front query (device px): the
    // brush screen radius, matching updateGlueHover. Splats are only a few px, so
    // an exact-disk test lets a sample fall between two dabs; the tolerance keeps
    // the front found there. Used both to bound which splats enter the query and
    // as the per-pixel coverage in frontSplatDepth. (Intent-derived width,
    // so mid-drag Size changes cannot move this stroke's tolerance.)
    const float brushTolPx = std::max(4.0f, 0.5f * widthPxDev);

    // (b) Pre-stroke splats projected into the region (edt <= 0): contacts from
    // the effective-hit union (m_glueHitBase), PCA/AO from the active layer only
    // (m_glueBase).
    {
        const QPointF cpx(float(bb.x0) + 0.5f * float(bb.width()),
                          float(bb.y0) + 0.5f * float(bb.height()));
        const QVector3D cm = modelInv.map(screenToWorld(cpx, centerDepth, sz, camDist));
        const float cf[3] = {float(cm.x()), float(cm.y()), float(cm.z())};
        const float diagPx =
            std::sqrt(float(bb.width()) * float(bb.width()) + float(bb.height()) * float(bb.height()));
        const float gatherR =
            0.5f * diagPx * wpp + 2.0f * refHalfWidth + 4.0f * splatcfg::kCellSize;
        if (m_glueStroke)
            activeNear = m_layers.activeVolume().gatherInRadius(cf, gatherR, m_glueBase);
        else
            activeNear = m_layers.activeVolume().gatherInRadius(cf, gatherR);
        if (m_glueStroke)
            hitNear = m_layers.gatherHitInRadius(cf, gatherR, m_glueHitBase);
        else {
            const std::unordered_map<size_t, std::unordered_map<int64_t, size_t>> noBases;
            hitNear = m_layers.gatherHitInRadius(cf, gatherR, noBases);
        }
        for (size_t i = 0; i < hitNear.size(); ++i) {
            const QVector3D sp(hitNear[i].pos[0], hitNear[i].pos[1], hitNear[i].pos[2]);
            const sdf::Vec w =
                xformPoint(vf.model, sdf::Vec{float(sp.x()), float(sp.y()), float(sp.z())});
            float sx = 0.0f, sy = 0.0f;
            if (!projectToMask(vf, w, sx, sy))
                continue;
            // Skip splats too far from the stroke to matter. The margin is the
            // brush tolerance, so a splat just outside the region whose disk still
            // reaches a sample is kept (over-coverage is safe: never behind).
            if (sx < float(bb.x0) - brushTolPx || sx > float(bb.x1) + brushTolPx ||
                sy < float(bb.y0) - brushTolPx || sy > float(bb.y1) + brushTolPx)
                continue;
            // Projected disk radius (mask px), same formula the hover uses:
            // rWorld * (0.5*H) / (depthW * tanHalfFov). Drives the per-sample
            // front coverage query below.
            const float depthW = camDist - w.z;
            float rPx = 0.0f;
            if (depthW > 1e-3f) {
                const float rWorld = std::max(hitNear[i].scale[0], std::max(hitNear[i].scale[1], hitNear[i].scale[2]));
                rPx = rWorld * (0.5f * float(sz.height())) / (depthW * vf.tanHalfFov);
            }
            projSplats.push_back(
                splatglue::ProjSplat{sx, sy, QVector3D::dotProduct(sp, nView), std::max(rPx, 1.0f)});
        }
    }

    // --- Camera-plane prior + field anchor ------------------------------------
    const QPointF midPx(float(bb.x0) + 0.5f * float(bb.width()),
                        float(bb.y0) + 0.5f * float(bb.height()));
    const QVector3D P0m = modelInv.map(screenToWorld(midPx, centerDepth, sz, camDist));
    const float cameraPlaneD = QVector3D::dotProduct(P0m, nView);
    // The camera plane (the "intention": where the cursor draws) is a first-class
    // target of the field, not a fallback: the field relaxes back to it in the
    // void, which is what lets the stroke evolve shape (glue a plane, orbit, glue
    // an inclined plane, repeat). When the hover (orange guide) froze a front
    // surface, anchor BOTH the camera-plane target and the contacts to it: on a
    // thin tip / tiny surface the 16x16 contact grid can miss the feature the
    // cursor ray saw, so seed a contact at the bbox midpoint (radiusPx 0 ->
    // brushTolPx coverage) or the thin tip loses its anchor.
    float priorD = cameraPlaneD;
    // Film mode only: the camera plane through the cursor (at press) is the
    // film's Dcam. It decides ONLY where points go when the film lands
    // nowhere (unclaimed cells / tails past the last patch). The hover plane
    // below must not substitute for it in film mode: substituting it would
    // relax every void part of the stroke to a view-parallel plane through
    // the press hover point, wherever the stroke actually travelled.
    const float filmDcam = cameraPlaneD;
    // The camera centre's own D along nView: the film membrane is solved in
    // inverse axial depth 1/(filmCamD - D) so the sheet stretches straight
    // between contact zones in 3D perspective instead of bowing slack
    // between them (straight head-on, bent from any other angle).
    const float filmCamD =
        QVector3D::dotProduct(modelInv.map(QVector3D(0.0f, 0.0f, camDist)), nView);
    if (m_gluePlaneValid) {
        priorD = m_gluePlaneD;
        // Classic injects the midpoint contact unconditionally (unchanged):
        // it anchors the variational field on thin tips the contact grid can
        // miss. Film never injects it: a synthetic hover-depth disk at the
        // bbox midpoint would fake a contact in void parts of the stroke
        // (and the bbox midpoint can sit in a U/L notch), pulling samples
        // there to the hover plane instead of the cursor plane.
        if (!filmMode)
            projSplats.push_back(
                splatglue::ProjSplat{float(midPx.x()), float(midPx.y()), m_gluePlaneD, 0.0f});
    }

    // --- Depth field D(x,y) (variational / film tape, never behind) -----------
    // Classic solves the variational field below; film builds a TapeField over
    // the mask instead. Both share the contact raster, prior and sampling.
    // Rasterise the projected contacts into the field grid, then solve. The
    // Huber scale is the contact-depth spread (so a legitimately sloped surface
    // is kept) with a voxel-scale floor. This replaces the per-pixel
    // "hasFront ? dFront : sheet": the field glues near contacts, bridges a
    // contact-free gap, and relaxes to the camera plane in the void.
    std::vector<float> fieldF;
    std::vector<uint8_t> fieldMask;
    splatglue::rasterizeContacts(projSplats, bb, splatglue::kGlueFieldGrid, brushTolPx, fieldF,
                                 fieldMask);
    float fmin = 0.0f, fmax = 0.0f;
    bool anyContact = false;
    for (size_t c = 0; c < fieldF.size(); ++c) {
        if (!fieldMask[c])
            continue;
        if (!anyContact) {
            fmin = fmax = fieldF[c];
            anyContact = true;
        } else {
            fmin = std::min(fmin, fieldF[c]);
            fmax = std::max(fmax, fieldF[c]);
        }
    }
    const float fieldSigma =
        std::max(4.0f * sdfcfg::kVoxelSize,
                 splatglue::kGlueRobustScaleFrac * (anyContact ? (fmax - fmin) : 0.0f));
    splatglue::DepthField field;
    splatglue::TapeField tapeField;
    float tapeReachPx = 0.0f;
    float tapeTouchTol = 0.0f;
    const auto fieldT0 = std::chrono::steady_clock::now();
    if (filmMode) {
        // Film algorithm: planar patches grown from dense contact zones,
        // kept to select trustworthy supports, then an elastic membrane
        // pinned at those supports over the stroke mask, solved in inverse
        // axial depth so connections stretch straight in 3D (see TapeField).
        // The slider scales the reach distance here instead of 1/mu
        // (eligibility + tail pull); the touch
        // tolerance derives from the voxel size and the new-splat radius
        // (same r formula as the splat look below), floored by the contact
        // noise scale: rasterised contacts are existing splat centres with
        // ±halfThick thickness jitter, so plane residuals on real data are a
        // fraction of halfThick (kTapeContactNoiseFrac), not of the splat
        // radius. The film's Dcam is the cursor camera plane (filmDcam),
        // used only where the film lands nowhere.
        std::vector<uint8_t> strokeMask;
        splatglue::rasterizeStrokeMask(edt.data(), rw, rh, bb, splatglue::kGlueFieldGrid,
                                       strokeMask);
        const float fillForR =
            std::max(splatcfg::kFillMin, std::min(splatcfg::kFillMax, intent.grain));
        const float rSplatWorld = std::max(1.5f * wpp, fillForR * refHalfWidth);
        tapeTouchTol = std::max({4.0f * sdfcfg::kVoxelSize,
                                 splatglue::kGlueSinkRadiusFrac * rSplatWorld,
                                 splatglue::kTapeContactNoiseFrac * halfThick});
        tapeReachPx = std::max(0.0f, intent.glueReach) * splatglue::kTapeReachNeutralRadii *
                      brushTolPx;
        tapeField.build(fieldF, fieldMask, strokeMask, bb, filmDcam, brushTolPx, tapeReachPx,
                        tapeTouchTol, filmCamD);
    } else {
        // "Cola em profundidade" scales 1/mu: intent.glueReach > 1 -> smaller mu ->
        // longer reach; 1.0 is the plan default (mu = kGlueCamWeight).
        const float fieldMu = splatglue::kGlueCamWeight / std::max(0.1f, intent.glueReach);
        field.build(fieldF, fieldMask, bb, priorD, fieldSigma, fieldMu);
    }
    const float fieldMs =
        std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - fieldT0).count();

    // --- N (area-driven, capped per stroke) -----------------------------------
    const float dens = std::max(0.0f, std::min(1.0f, intent.coverage)); // Densidade intent
    int areaPx = 0;
    for (float v : edt)
        if (v <= 0.0f)
            ++areaPx;
    const float areaWorld = float(areaPx) * wpp * wpp;
    int N = int(std::lround(dens * splatcfg::kSplatsPerArea * areaWorld));
    // Cap the density to SplatPaint's: kMaxSplatsPerStamp per brush footprint
    // (π*refHalfWidth²). The per-stroke cap alone (kMaxSplatsPerStroke) lets a
    // short/dense stroke pack far more splats per area than SplatPaint, fusing
    // the cloud into a solid; this keeps the airy "aguarela" look consistent.
    const float kPi = 3.14159265358979323846f;
    const float footprint = std::max(1e-9f, kPi * refHalfWidth * refHalfWidth);
    int nCap = int(std::lround(splatcfg::kMaxSplatsPerStamp * areaWorld / footprint));
    nCap = std::max(splatcfg::kMinSplatsPerStamp, nCap);
    N = std::max(splatcfg::kMinSplatsPerStamp,
                 std::min({N, nCap, splatcfg::kMaxSplatsPerStroke}));

    // --- Splat look (same as the free splat brush) ----------------------------
    // r = fill * refHalfWidth (Preenchimento), with a ~1.5px minimum so tiny
    // brushes do not collapse to a few sub-pixel points.
    const float fill = std::max(splatcfg::kFillMin, std::min(splatcfg::kFillMax, intent.grain));
    const float r = std::max(1.5f * wpp, fill * refHalfWidth);
    const float flat = splatcfg::kFlat;
    const float cr = float((intent.rgba >> 16) & 0xFFu) / 255.0f;
    const float cg = float((intent.rgba >> 8) & 0xFFu) / 255.0f;
    const float cb = float(intent.rgba & 0xFFu) / 255.0f;
    // Opacity: Alfa is the global cap; Fluxo is the per-dab opacity.
    const float flow = std::max(0.0f, std::min(1.0f, intent.dabOpacity)); // Fluxo intent
    const float opacity = std::max(0.0f, std::min(1.0f, intentAlphaF * flow));
    // Dureza -> edge softness (0 = soft, 1 = crisp), baked per splat.
    const float falloff =
        splatcfg::kEdgeSoftMin +
        (splatcfg::kEdgeSoftMax - splatcfg::kEdgeSoftMin) *
            (1.0f - std::max(0.0f, std::min(1.0f, intent.hardness)));

    // --- WYSIWYG footprint compensation (execution only) ----------------------
    // The rendered disk is ~visualRadiusFactor(falloff) times the splat scale
    // (3-sigma quad, half-max contour), so sampling centres anywhere inside
    // the mask overshoots the preview by up to ~1.7 brush radii (Solid). The
    // previewed mask IS the intent: contacts/field/bbox/area/N/oracle above
    // keep the ORIGINAL edt, only centre placement changes — sample with the
    // EDT shifted by the visual radius (centres at least one visual radius
    // inside), shrinking the splat scale when the stroke is thinner than the
    // visual disk (thin fallback: centres on the medial band, smaller dabs).
    float inradiusPx = 0.0f;
    for (float v : edt)
        if (v <= 0.0f)
            inradiusPx = std::max(inradiusPx, -v);
    const float rPxNom = wpp > 0.0f ? r / wpp : 0.0f;
    const bool compOk = wpp > 0.0f && inradiusPx > 0.0f && rPxNom > 0.0f;
    const splatcfg::FootprintComp compG =
        compOk ? splatcfg::compensateFootprint(inradiusPx, rPxNom, falloff)
               : splatcfg::FootprintComp{};
    float shiftPx = compOk ? std::max(0.0f, inradiusPx - compG.sampleRadiusPx) : 0.0f;
    float rEff = compOk ? compG.effectiveSplatRadiusPx * wpp : r;
    const bool thinFallback = compOk && compG.sampleRadiusPx <= 0.0f &&
                              splatcfg::visualRadiusFactor(falloff) * rPxNom > inradiusPx;
    if (thinFallback) {
        // Sample a medial RIBBON, not the exact medial line: shift==inradius
        // accepts only pixels attaining the raster EDT maximum (sparse
        // clusters along a drag -> intermittent gaps, Solid only since
        // 2.86*0.60 > 1). Shrinking the scale by the same fraction keeps
        // visual radius == shift, so the footprint still fits with no
        // overshoot, and ribbon centres cover the full width.
        shiftPx *= splatcfg::kMedialBandFrac;
        rEff *= splatcfg::kMedialBandFrac;
    }
    // Sampling EDT (shifted copy when eroding; otherwise the original).
    std::vector<float> edtShift;
    const float *edtSample = edt.data();
    auto buildShifted = [&]() {
        edtShift.assign(edt.size(), 0.0f);
        int erodedPx = 0;
        for (size_t i = 0; i < edt.size(); ++i) {
            edtShift[i] = edt[i] + shiftPx;
            if (edtShift[i] <= 0.0f)
                ++erodedPx;
        }
        return erodedPx;
    };
    if (shiftPx > 0.0f) {
        buildShifted();
        edtSample = edtShift.data();
    }

    // --- Rejection sampling inside the (eroded) region (deterministic) -------
    // N still derives from the ORIGINAL mask area (above); the attempt budget
    // scales by original/eroded area so erosion does not starve the count.
    const int nonce = (int(float(bb.x0) * 73.0f) * 131 + int(float(bb.y0) * 19.0f) * 17 + 7) ^
                       int(seed);
    std::vector<splatglue::Pt2> pts;
    pts.reserve(size_t(N));
    {
        int erodedPx = 0;
        if (edtSample == edt.data()) {
            erodedPx = areaPx;
        } else {
            for (float v : edtShift)
                if (v <= 0.0f)
                    ++erodedPx;
        }
        const float areaRatio =
            erodedPx > 0 ? std::max(1.0f, std::min(50.0f, float(areaPx) / float(erodedPx))) : 50.0f;
        const int maxAttempts =
            std::max(1000, int(std::lround(50.0f * float(N) * areaRatio)));
        splatglue::sampleRegion(edtSample, rw, rh, bb, N, nonce, maxAttempts, pts, seed);
    }
    // Starved band safeguard: widen the band (halve the shift AND the scale,
    // so visual radius stays == shift at any width) and resample with the
    // same area-scaled attempt budget as the main sampling.
    for (int retry = 0; retry < 3 && shiftPx > 0.0f &&
                        int(pts.size()) < std::max(splatcfg::kMinSplatsPerStamp, N / 2);
         ++retry) {
        shiftPx *= 0.5f;
        rEff *= 0.5f;
        pts.clear();
        const int erodedPx = buildShifted();
        edtSample = edtShift.data();
        const float areaRatio =
            erodedPx > 0 ? std::max(1.0f, std::min(50.0f, float(areaPx) / float(erodedPx))) : 50.0f;
        const int maxAttempts =
            std::max(1000, int(std::lround(50.0f * float(N) * areaRatio)));
        splatglue::sampleRegion(edtSample, rw, rh, bb, N, nonce + 1 + retry, maxAttempts, pts,
                                seed);
    }
    if (pts.empty())
        return false;

    // --- Bridge fill (film only): extra samples on the contact-free spans --
    // between patches, where the film bridges one contact zone to the next.
    // Restricted to bridge-classified tape cells (span ∩ mask ∩ no contact),
    // budgeted from the bridge area at ~one splat radius spacing and
    // hard-bounded by the remaining per-stroke cap (the global cap still
    // applies downstream in emitSeedsActive). Appended to pts BEFORE
    // placement so the front clamp / jitter / oracle below apply uniformly;
    // a distinct nonce keeps the fill off the base samples.
    int bridgeFillCount = 0;
    if (filmMode) {
        // Bridge fill obeys the same WYSIWYG erosion as the base samples
        // (shifted EDT + effective radius), or bridge splats would re-fatten
        // the spans the compensation just fitted to the preview.
        const float rPx = wpp > 0.0f ? rEff / wpp : 0.0f;
        int budget = splatglue::tapeBridgeFillBudget(tapeField.bridgeAreaPx2(), rPx);
        const int remaining =
            std::max(0, splatcfg::kMaxSplatsPerStroke - int(pts.size()));
        budget = std::min(budget, remaining);
        if (budget > 0) {
            const int before = int(pts.size());
            splatglue::sampleTapeBridge(edtSample, rw, rh, bb, tapeField, budget,
                                        nonce ^ 0x05B21D6E, std::max(1000, 50 * budget), pts, seed);
            bridgeFillCount = int(pts.size()) - before;
        }
    }

    // The splat orientation (local +Z = the dome axis) is derived PER SPLAT from
    // the final surface normal below (SDF gradient where the splat lands on the
    // mass, view/PCA fallback otherwise), so it is not built here.

    // --- Place each splat: snap to the front (never behind), jitter along ray -
    // Per sample we take the front depth along its own camera ray (SDF + existing
    // splats) and stick to it; only over the void does the Shepard sheet (camera
    // plane) drive the depth. The thickness jitter is capped so a stuck splat
    // cannot sink behind the mass.
    const float *modelInvArr = modelInv.constData();
    // Cola: ONE coherent surface normal per stamp from the local cloud geometry
    // (PCA mean plane, splatLocalFrame), SOFTLY blended with the view normal by a
    // continuous anisotropy confidence (no hard flip when the cloud is isotropic).
    const float planeNf[3] = { float(nView.x()), float(nView.y()), float(nView.z()) };
    const SplatFrame frame = splatLocalFrame(activeNear.data(), int(activeNear.size()), planeNf);
    float conf = 0.0f;
    if (frame.scale[2] > 1e-6f) {
        conf = std::max(0.0f,
                        std::min(1.0f, (0.5f * frame.scale[2] - frame.scale[0]) /
                                           (0.5f * frame.scale[2] + 1e-9f)));
    }
    float outN[3];
    for (int k = 0; k < 3; ++k) outN[k] = planeNf[k] + (frame.normal[k] - planeNf[k]) * conf;
    const float onl = std::sqrt(outN[0] * outN[0] + outN[1] * outN[1] + outN[2] * outN[2]);
    if (onl > 1e-6f) { outN[0] /= onl; outN[1] /= onl; outN[2] /= onl; }
    // (2) Cheap AO from the local neighbour count.
    const float aoT = float(activeNear.size()) / splatcfg::kAoRefCount;
    float ao = std::max(splatcfg::kAoMin, 1.0f / (1.0f + aoT));
    ao = 1.0f + (ao - 1.0f) * splatcfg::kAoStrength;
    // Stamp this stroke's footprint slab into the (non-rendered) SDF oracle so the
    // per-splat oracle below reads the real box surface instead of the PCA/view
    // fallback. `vf`/`n`/`priorD` are this stroke's projection frame and snap plane.
    m_layers.activeOracle().stampRegion(edt.data(), rw, rh, vf, n, priorD, halfThick, 0xFFFFFFFFu, 1.0f);

    std::vector<SplatSeed> seeds;
    seeds.reserve(pts.size());
    int nSdfFront = 0, nSplatFront = 0, nVoid = 0;
    for (size_t i = 0; i < pts.size(); ++i) {
        const float sx = pts[i].x, sy = pts[i].y;
        // One model-space camera ray per sample, reused for the thickness jitter
        // AND the front queries. cursorRay returns an already-normalised rd, so
        // dot(rd, nView) is a pure cosine and a jitter `wz` moves the depth by
        // exactly wz * dot(rd, nView).
        QVector3D ro, rd;
        cursorRay(sz, modelInv, camDist, QPointF(sx, sy), ro, rd);

        // (1) Front mass along this sample's ray: the frontmost SDF surface and
        // the closest pre-stroke splat whose projected disk covers the pixel.
        // Depth is along nView (larger = closer), so the front is the maximum.
        // hasFront=false means this pixel found no mass of its own and follows the
        // field alone. The splat coverage uses a BRUSH-screen-radius tolerance
        // (like updateGlueHover), NOT the exact splat disk: splats are a few px
        // and a sample can fall between two dabs, and missing the front there is
        // exactly what made the mass sink behind the existing surface.
        bool hasFront = false;
        bool splatWon = false;
        float dFront = 0.0f;
        {
            float t = 0.0f;
            if (sphereTraceModel(ro, rd, t) && t <= camDist + 0.5f) {
                dFront = QVector3D::dotProduct(ro + rd * t, nView);
                hasFront = true;
            }
        }
        float dSplat = 0.0f;
        if (splatglue::frontSplatDepth(projSplats, sx, sy, brushTolPx, dSplat)) {
            if (!hasFront || dSplat > dFront) {
                dFront = dSplat;
                hasFront = true;
                splatWon = true;
            }
        }
        if (!hasFront)
            ++nVoid;
        else if (splatWon)
            ++nSplatFront;
        else
            ++nSdfFront;

        // (2) Base depth from the field, lifted to the sample's own front where
        // that ray found mass: sh = max(D(x,y), dFront_i). Since maskPointOnPlane
        // intersects THIS sample's ray with the view-normal plane at depth sh,
        // sh == dFront reproduces the traced surface point (and the splat sits in
        // front of the cloud) with no extra math. The field alone drives the void
        // and the within-region continuation.
        const float shField = filmMode ? tapeField.at(sx, sy) : field.at(sx, sy);
        const float sh = hasFront ? std::max(shField, dFront) : shField;
        sdf::Vec P;
        if (!maskPointOnPlane(vf, modelInvArr, n, sh, sx, sy, P))
            continue;
        // Espessura -> jitter along the camera ray (rd), so the pixel does not
        // move on screen; only its depth varies. Over existing mass (hasFront) the
        // backward sink cap and the forward allowance are both driven by Diluição:
        //   0   -> original: symmetric jitter, splats protrude toward the camera
        //          (the mass grows toward the viewer, as before).
        //   max -> backward-only: the splat never protrudes in front of the front,
        //          so repeated strokes densify in place instead of growing.
        //   in between -> the forward half is progressively clamped, so the mass
        //          still rises toward the camera but more slowly.
        // Over the void (no front) the symmetric jitter builds the initial volume.
        float wz = (splatglue::hash01(nonce + int(i) * 131 + 3, int(i) * 57 + 7) - 0.5f) *
                   2.0f * halfThick;
        const float rayDotN = QVector3D::dotProduct(rd, nView);
        if (filmMode) {
            // Film continuity: over eligible film (support/span/film cells)
            // the sheet must stay a sheet — cap the depth displacement to
            // half a splat radius in both directions, instead of scattering
            // centres ±halfThick around (and behind) the film. Unclaimed
            // cells (film lands nowhere, cursor plane) keep the symmetric
            // thickness jitter that builds volume in the void.
            const splatglue::TapeCellClass cls = tapeField.classAtPixel(sx, sy);
            if (cls == splatglue::TapeCellClass::Film || cls == splatglue::TapeCellClass::Anchor ||
                cls == splatglue::TapeCellClass::Bridge) {
                const float cap = splatglue::kGlueSinkRadiusFrac * rEff /
                                  std::max(std::fabs(rayDotN), 1e-6f);
                wz = std::min(std::max(wz, -cap), cap);
            }
        }
        if (hasFront) {
            const float sinkFrac = splatglue::kGlueSinkRadiusFrac +
                                   intent.dilution *
                                       (splatcfg::kDilutionSinkMax - splatglue::kGlueSinkRadiusFrac);
            const float cap = sinkFrac * rEff / std::max(std::fabs(rayDotN), 1e-6f);
            // Forward (toward camera, negative wz) allowance shrinks to 0 at max
            // dilution; at 0 it is the full -halfThick (original behaviour).
            const float fwdLimit = -halfThick * (1.0f - intent.dilution);
            wz = std::min(std::max(wz, fwdLimit), cap);
        }
        const QVector3D pos = QVector3D(P.x, P.y, P.z) + rd * wz;

        SplatSeed sd;
        sd.pos[0] = pos.x();
        sd.pos[1] = pos.y();
        sd.pos[2] = pos.z();
        sd.radius = rEff; // WYSIWYG-compensated scale (thin strokes shrink)
        sd.rgb[0] = cr;
        sd.rgb[1] = cg;
        sd.rgb[2] = cb;
        sd.opacity = opacity;
        sd.flat = flat;
        sd.falloff = falloff;
        sd.relief = intent.relief;
        // Surface normal + AO: the PCA/view fallback, overridden by the SDF oracle
        // wherever there is mass near the splat (gradient normal + SDF AO).
        float finalN[3] = { outN[0], outN[1], outN[2] };
        float finalAO = ao;
        {
            sdf::Vec on; float oao = 0.0f;
            if (splatoracle::sample(m_layers.activeOracle(), sdf::Vec{sd.pos[0], sd.pos[1], sd.pos[2]}, on, oao)) {
                finalN[0] = on.x; finalN[1] = on.y; finalN[2] = on.z;
                finalAO = oao;
            }
        }
        sd.normal[0] = finalN[0];
        sd.normal[1] = finalN[1];
        sd.normal[2] = finalN[2];
        sd.ao = finalAO;
        // Orient the splat's local +Z (dome axis) to the surface normal.
        quatFromZTo(finalN, sd.quat);
        seeds.push_back(sd);
    }
    // --- Debug logging (opt-in; one block per commit, never per mouse-move) ---
    YS_LOG("glue/front", "samples=%zu front(sdf=%d splat=%d) void=%d frontPts=%zu brushTolPx=%.1f",
            pts.size(), nSdfFront, nSplatFront, nVoid, projSplats.size(), brushTolPx);
    if (filmMode) {
        YS_LOG("glue/tape",
                "grid=%d patches=%d shadowed=%d spanCells=%d bridgeCells=%d bridgeFill=%d "
                "reachPx=%.1f "
                "touchTol=%.5f Dcam=%.5f min=%.5f max=%.5f mean=%.5f ms=%.1f",
                splatglue::kGlueFieldGrid, tapeField.patchCount(), tapeField.shadowedCount(),
                tapeField.spanCells(), tapeField.bridgeCells(), bridgeFillCount,
                tapeReachPx,
                tapeTouchTol, filmDcam, tapeField.min(), tapeField.max(), tapeField.mean(), fieldMs);
    } else {
        YS_LOG("glue/field",
                "grid=%d sigma=%.5f Dcam=%.5f min=%.5f max=%.5f mean=%.5f irls=%d iters=%d ms=%.1f",
                splatglue::kGlueFieldGrid, fieldSigma, priorD, field.min(), field.max(), field.mean(),
                splatglue::kGlueFieldIrls, splatglue::kGlueFieldIters, fieldMs);
    }
    // glue/break: the isolated breaks the robust loss rejected (D far ahead of F).
    // Classic only (film mode reports its shadowed contacts in glue/tape).
    if (!filmMode && dbg::enabled("glue/break")) {
        const float thr = 2.0f * fieldSigma;
        int shown = 0;
        char pos[256];
        int off = 0;
        pos[0] = '\0';
        for (int j = 0; j < splatglue::kGlueFieldGrid; ++j)
            for (int i = 0; i < splatglue::kGlueFieldGrid; ++i) {
                const size_t c = size_t(j) * size_t(splatglue::kGlueFieldGrid) + size_t(i);
                if (!fieldMask[c] || (field.cellDepth(i, j) - fieldF[c]) <= thr)
                    continue;
                if (shown < 6 && off < int(sizeof(pos)) - 24)
                    off += std::snprintf(pos + off, sizeof(pos) - size_t(off), " (%d,%d)", i, j);
                ++shown;
            }
        YS_LOG("glue/break", "rejected=%d/%zu thr=%.5f pos%s", field.rejected(), projSplats.size(),
                thr, shown ? pos : "");
    }
    YS_LOG("glue/commit",
            "samples=%zu areaPx=%d contacts=%zu N=%d Dcam=%.5f brushTolPx=%.1f ms=%.1f", pts.size(),
            areaPx, projSplats.size(), N, filmMode ? filmDcam : priorD, brushTolPx, fieldMs);
    // glue/dump: the whole field as CSV (x,y,F,D) for offline inspection.
    if (dbg::enabled("glue/dump")) {
        const char *csvFile = std::getenv("YOUSPLASH_GLUE_DUMP");
        if (!csvFile || !*csvFile)
            csvFile = "yousplash_glue_field.csv";
        FILE *fp = std::fopen(csvFile, "w");
        if (fp) {
            std::fprintf(fp, "x,y,F,D\n");
            const float spanX = float(bb.x1 - bb.x0), spanY = float(bb.y1 - bb.y0);
            for (int j = 0; j < splatglue::kGlueFieldGrid; ++j) {
                const float gy =
                    float(bb.y0) + spanY * float(j) / float(splatglue::kGlueFieldGrid - 1);
                for (int i = 0; i < splatglue::kGlueFieldGrid; ++i) {
                    const float gx =
                        float(bb.x0) + spanX * float(i) / float(splatglue::kGlueFieldGrid - 1);
                    const size_t c = size_t(j) * size_t(splatglue::kGlueFieldGrid) + size_t(i);
                    const float dCell =
                        filmMode ? tapeField.cellDepth(i, j) : field.cellDepth(i, j);
                    std::fprintf(fp, "%.2f,%.2f,%.6f,%.6f\n", gx, gy,
                                 fieldMask[c] ? fieldF[c] : 0.0f, dCell);
                }
            }
            std::fclose(fp);
            YS_LOG("glue/dump", "wrote %s", csvFile);
        }
    }
    if (seeds.empty())
        return false;

    const auto stampT0 = std::chrono::steady_clock::now();
    // Emit into the active layer; the visible emission appends to the composite
    // tail (SplatLayers clamps to the global remaining capacity).
    m_layers.emitSeedsActive(seeds.data(), int(seeds.size()));
    m_dbg.stampMs = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - stampT0).count();

    // Stroke done: drop the pre-stroke base and the deferred flag (the base must
    // survive until here so the commit could still read it).
    m_glueStroke = false;
    m_glueBase.clear();
    m_glueHitBase.clear();
    m_gluePlaneValid = false;
    m_glueHoverValid = false;
    m_pendingKind = PendingKind::None;
    return true;
}

void PlaneRenderer::emitSplatCloud(const std::vector<float> &edt, int rw, int rh,
                                   float centerDepth, const QSize &sz, float camDist,
                                   const QPointF &centerPx, const toolintent::PaintIntent &intent,
                                   uint32_t seed)
{
    if (rw <= 0 || rh <= 0 || edt.empty())
        return;

    // Splats mirror the Draw Spray sizing model: the synthetic footprint radius
    // (device px) -> refHalfWidth (world, Tamanho), Espessura -> cloud depth
    // (halfThick) and splat flatness, Densidade -> splat count. The cloud is
    // emitted on the camera plane through the mouse (centerPx).
    const float wpp = worldPerPx(centerDepth, sz.height());
    const float refHalfWidth = 0.5f * float(rw - 1) * wpp;
    // Espessura -> depth: the seeds spread through +/-halfThick along the view
    // normal, so a thicker brush gives a cloud distributed in depth (visible as
    // separated points when orbiting), not a flat film. Depth is absolute
    // (0..100 logical px, Size-independent): the footprint radius already
    // carries dpr*(centerDepth/camDist), so world-per-logical-px is
    // wpp*dpr*(centerDepth/camDist) — the same derivation as the glue commit
    // (refHalfWidth / logical Size), no Size factor.
    const float dprDev = m_window ? float(m_window->devicePixelRatio()) : 1.0f;
    const float wppLogical = wpp * dprDev * (centerDepth / camDist);
    const float halfThick = splatcfg::halfThicknessWorld(intent.depthPx, wppLogical,
                                                         2.0f * sdfcfg::kVoxelSize);

    const QMatrix4x4 modelInv = m_window->modelMatrix().inverted();
    const QVector3D viewN = modelInv.mapVector(QVector3D(0.0f, 0.0f, 1.0f));
    const QVector3D n = viewN.lengthSquared() > 1e-8f ? viewN.normalized() : QVector3D(0, 0, 1);
    // The per-splat orientation (local +Z = dome axis) is derived from the final
    // surface normal in the loop below (SDF gradient or the view-normal fallback).

    // --- Splat cloud model (SplatPaint) -------------------------------------
    // N points placed uniformly at random (by area) inside the brush disk; N is
    // driven by Densidade as a fraction of the disk area (so the look is
    // zoom-consistent). Profundidade -> random depth (model +Z) through
    // +/-halfThick; Preenchimento -> per-splat radius; Fluxo -> per-dab opacity;
    // Dureza -> edge softness.
    const float dens = std::max(0.0f, std::min(1.0f, intent.coverage)); // Densidade intent
    const float radPx = 0.5f * float(rw - 1); // footprint radius (px)
    const float kPi = 3.14159265358979323846f;

    // Density -> N (2D): a fraction of the disk area, clamped to [min,max].
    const float areaMundo = kPi * refHalfWidth * refHalfWidth;
    int N = int(std::lround(dens * splatcfg::kSplatsPerArea * areaMundo));
    N = std::max(splatcfg::kMinSplatsPerStamp,
                 std::min(splatcfg::kMaxSplatsPerStamp, N));

    // Splat radius (world) = fill * brush radius (Preenchimento), with a ~1.5px
    // minimum so tiny brushes do not collapse to a few sub-pixel points.
    const float fill = std::max(splatcfg::kFillMin, std::min(splatcfg::kFillMax, intent.grain));
    const float r = std::max(1.5f * wpp, fill * refHalfWidth);
    const float flat = splatcfg::kFlat;
    const float cr = float((intent.rgba >> 16) & 0xFFu) / 255.0f;
    const float cg = float((intent.rgba >> 8) & 0xFFu) / 255.0f;
    const float cb = float(intent.rgba & 0xFFu) / 255.0f;
    const float intentAlphaF = float((intent.rgba >> 24) & 0xFFu) / 255.0f;
    // Opacity: Alfa is the global cap; Fluxo is the per-dab opacity.
    const float flow = std::max(0.0f, std::min(1.0f, intent.dabOpacity)); // Fluxo intent
    const float opacity = std::max(0.0f, std::min(1.0f, intentAlphaF * flow));
    // Dureza -> edge softness (0 = soft, 1 = crisp), baked per splat.
    const float falloff =
        splatcfg::kEdgeSoftMin +
        (splatcfg::kEdgeSoftMax - splatcfg::kEdgeSoftMin) *
            (1.0f - std::max(0.0f, std::min(1.0f, intent.hardness)));

    // WYSIWYG compensation: centres sample within radPx - visualRadius (the
    // rendered disk is ~visualRadiusFactor x the scale); a stamp smaller
    // than the visual disk shrinks the scale so one click = one intent-sized
    // disk. N and the oracle footprint stay based on the original disk.
    const bool compOk = wpp > 0.0f && radPx > 0.0f;
    const splatcfg::FootprintComp compL =
        compOk ? splatcfg::compensateFootprint(radPx, r / wpp, falloff) : splatcfg::FootprintComp{};
    const float sampleRadPx = compOk ? compL.sampleRadiusPx : radPx;
    const float rEff = compOk ? compL.effectiveSplatRadiusPx * wpp : r;

    // Per-stamp nonce from the click position, XOR the advancing seed so repeated
    // passes over the same pixels reshuffle (fill in) instead of coinciding.
    const int nonce = (int(centerPx.x() * 73.0f) * 131 + int(centerPx.y() * 19.0f) * 17 + 7) ^
                      int(seed);

    // Camera-base unprojection: footprint centre P0 on the camera plane; +X is
    // screen-right, +Y is screen-up (camera fixed). `wz` is the model +Z depth.
    const QVector3D P0 = screenToWorld(centerPx, centerDepth, sz, camDist);

    // (2) Cheap AO from the existing local density (spray over mass darkens; open
    // air stays bright). One gather per stamp, applied to all its splats.
    const QVector3D P0m = modelInv.map(P0);
    const float aoq[3] = { float(P0m.x()), float(P0m.y()), float(P0m.z()) };
    const float aoR = std::max(2.0f * refHalfWidth, 4.0f * r) * splatcfg::kAoRadiusScale;
    const std::vector<Splat> aoNear = m_layers.activeVolume().gatherInRadius(aoq, aoR);
    const float aoT = float(aoNear.size()) / splatcfg::kAoRefCount;
    float ao = std::max(splatcfg::kAoMin, 1.0f / (1.0f + aoT));
    ao = 1.0f + (ao - 1.0f) * splatcfg::kAoStrength;

    // Stamp this cloud's footprint slab into the (non-rendered) SDF oracle so a
    // splat landing on the piece gets the real surface normal (spray in air stays
    // on the view-normal fallback). Plane = camera plane through the cursor.
    {
        ViewFrame vf;
        const QMatrix4x4 model = m_window->modelMatrix();
        std::copy(model.constData(), model.constData() + 16, vf.model);
        vf.camDist = camDist;
        vf.tanHalfFov = std::tan(kFovDeg * 0.5f * kDeg2Rad);
        vf.aspect = sz.height() > 0 ? float(sz.width()) / float(sz.height()) : 1.0f;
        vf.fbW = sz.width();
        vf.fbH = sz.height();
        const float planeD = QVector3D::dotProduct(P0m, n);
        m_layers.activeOracle().stampRegion(edt.data(), rw, rh, vf,
                               sdf::Vec{float(n.x()), float(n.y()), float(n.z())}, planeD,
                               halfThick, 0xFFFFFFFFu, 1.0f);
    }

    std::vector<SplatSeed> seeds;
    seeds.reserve(size_t(N));
    for (int s = 0; s < N; ++s) {
        // Uniform-by-area disk sampling within the compensated radius:
        // rr = sampleRadPx*sqrt(u), th = 2*pi*v.
        const float u = sprayHash01(nonce + s * 131 + 1, s * 57 + 3);
        const float v = sprayHash01(nonce + s * 131 + 2, s * 57 + 5);
        const float rr = sampleRadPx * std::sqrt(u);
        const float th = float(2.0 * kPi) * v;
        const float px = rr * std::cos(th);
        const float py = rr * std::sin(th);
        // Espessura -> random depth through +/-halfThick along the model +Z.
        const float wz = (sprayHash01(nonce + s * 131 + 3, s * 57 + 7) - 0.5f) *
                         2.0f * halfThick;
        const QVector3D mb = modelInv.map(P0 + QVector3D(px * wpp, -py * wpp, 0.0f));
        SplatSeed sd;
        sd.pos[0] = mb.x();
        sd.pos[1] = mb.y();
        sd.pos[2] = mb.z() + wz;
        sd.radius = rEff; // WYSIWYG-compensated scale (thin stamps shrink)
        sd.rgb[0] = cr;
        sd.rgb[1] = cg;
        sd.rgb[2] = cb;
        sd.opacity = opacity;
        sd.flat = flat;
        sd.falloff = falloff;
        sd.relief = intent.relief;
        // Free spray has no real surface to derive a normal from, so the fallback
        // is the view normal (soft, coherent); the SDF oracle overrides it where
        // the spray lands on the real mass.
        float finalN[3] = { float(n.x()), float(n.y()), float(n.z()) };
        float finalAO = ao;
        {
            sdf::Vec on; float oao = 0.0f;
            if (splatoracle::sample(m_layers.activeOracle(), sdf::Vec{sd.pos[0], sd.pos[1], sd.pos[2]}, on, oao)) {
                finalN[0] = on.x; finalN[1] = on.y; finalN[2] = on.z;
                finalAO = oao;
            }
        }
        sd.normal[0] = finalN[0];
        sd.normal[1] = finalN[1];
        sd.normal[2] = finalN[2];
        sd.ao = finalAO;
        quatFromZTo(finalN, sd.quat);
        seeds.push_back(sd);
    }
    if (seeds.empty())
        return;

    const auto stampT0 = std::chrono::steady_clock::now();
    // Emit into the active layer; the visible emission appends to the composite
    // tail (SplatLayers clamps to the global remaining capacity).
    m_layers.emitSeedsActive(seeds.data(), int(seeds.size()));
    m_dbg.stampMs = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - stampT0).count();
}

void PlaneRenderer::beginSplatGlue(const toolintent::PaintIntent &intent)
{
    // Freeze the press intent: the deferred commit executes exactly this,
    // immune to slider changes during the drag.
    m_gluePaint = intent;
    // Freeze the pre-stroke splat set: only these act as snap contacts for the
    // whole stroke, so the mass created mid-stroke never feeds back.
    m_glueStroke = true;
    m_glueBase = m_layers.activeVolume().captureBaseSizes();
    // Freeze the effective-hit set's pre-stroke bases too (snapshot at press;
    // mid-stroke toggles do not affect this stroke).
    m_glueHitBase.clear();
    for (size_t idx : m_layers.hitLayerIndices())
        m_glueHitBase.emplace(idx, m_layers.layer(idx).volume.captureBaseSizes());
    // Freeze the hover-computed front-surface plane for the whole stroke.
    if (m_glueHoverValid) {
        m_gluePlaneValid = true;
        m_gluePlaneN = m_glueHoverN;
        m_gluePlaneD = m_glueHoverD;
    } else {
        m_gluePlaneValid = false;
    }
}

void PlaneRenderer::endSplatGlue()
{
    m_glueStroke = false;
    m_glueBase.clear();
    m_glueHitBase.clear();
    m_gluePlaneValid = false;
    m_glueHoverValid = false;
}

void PlaneRenderer::clearGlueHover()
{
    m_glueHoverValid = false;
}

void PlaneRenderer::updateGlueHover(const QPointF &cursorDevicePx)
{
    const QSize sz = m_window->swapChainImageSize();
    if (sz.isEmpty())
        return;
    const float camDist = m_window->camDist();
    const QMatrix4x4 model = m_window->modelMatrix();
    const QMatrix4x4 modelInv = model.inverted();
    const QVector3D viewN = modelInv.mapVector(QVector3D(0.0f, 0.0f, 1.0f));
    const QVector3D nView = viewN.lengthSquared() > 1e-8f ? viewN.normalized() : QVector3D(0, 0, 1);

    QVector3D ro, rd;
    cursorRay(sz, modelInv, camDist, cursorDevicePx, ro, rd);
    const float rayLen = rd.length();
    if (rayLen < 1e-6f)
        return;
    const QVector3D rdN = rd / rayLen;

    // Frontmost hit along the ray (world t). Start with the SDF surface.
    float bestT = 1e30f;
    bool found = false;
    {
        float t = 0.0f;
        if (sphereTraceModel(ro, rd, t) && t <= camDist + 0.5f) {
            bestT = t;
            found = true;
        }
    }

    // Frontmost splat covering the cursor: ray-march in model space, gather a
    // small ball at each step, keep the closest splat whose projected disk covers
    // the cursor pixel.
    const float tanHalfFov = std::tan(kFovDeg * 0.5f * kDeg2Rad);
    // cursorRay already returns ro/rd in MODEL space (it applies modelInv); use
    // them directly (do NOT transform again).
    const QVector3D rdM = rdN;
    const float tmax = camDist + 2.0f * sceneRadius() + 1.0f;
    const float step = std::max(2.0f * splatcfg::kCellSize, 0.01f);
    const float rGather = std::max(1.5f * splatcfg::kCellSize, 0.02f);
    const QPointF cur = cursorDevicePx;
    // Hit tolerance: the splats are tiny (a few px), so use the BRUSH screen
    // radius, otherwise the cursor falls between splats and never hits the cloud.
    const float brushTolPx = std::max(4.0f, 0.5f * m_brushWidthPx);
    int nCand = 0, nHit = 0;
    const std::unordered_map<size_t, std::unordered_map<int64_t, size_t>> noBases;
    for (float t = 0.0f; t <= tmax; t += step) {
        const QVector3D pm = ro + rdM * t;
        const float pf[3] = { float(pm.x()), float(pm.y()), float(pm.z()) };
        const std::vector<Splat> cand = m_layers.gatherHitInRadius(pf, rGather, noBases);
        for (const Splat &sp : cand) {
            ++nCand;
            const QVector3D spm(sp.pos[0], sp.pos[1], sp.pos[2]); // model space
            const QVector3D w = model.map(spm);                   // world (for screen)
            QPointF scr;
            const bool wok = worldToScreen(w, sz, camDist, scr);
            const float depthW = camDist - w.z();
            if (!wok)
                continue;
            if (depthW <= 1e-3f)
                continue;
            const float rWorld = std::max(sp.scale[0], std::max(sp.scale[1], sp.scale[2]));
            const float rPx = rWorld * (0.5f * float(sz.height())) / (depthW * tanHalfFov);
            const float tolPx = std::max(rPx, brushTolPx);
            const float dx = scr.x() - cur.x(), dy = scr.y() - cur.y();
            if (dx * dx + dy * dy > tolPx * tolPx)
                continue;
            ++nHit;
            // Depth along the ray in MODEL space (ro/rdN are model; spm is model).
            const float tw = QVector3D::dotProduct(spm - ro, rdN);
            if (tw < bestT) {
                bestT = tw;
                found = true;
            }
        }
    }

    // glue/hover: one summary line (opt-in; not the per-step spam the old
    // hover-dbg loop printed on every mouse-move).
    YS_LOG("glue/hover", "cand=%d hit=%d bestT=%.4f found=%d", nCand, nHit, bestT, int(found));

    if (!found) {
        m_glueHoverValid = false;
        return;
    }
    const QVector3D qM = ro + rdN * bestT;
    m_glueHoverN = nView;
    m_glueHoverD = QVector3D::dotProduct(qM, nView);
    m_glueHoverValid = true;
}

void PlaneRenderer::emitAddMassCloud(const std::vector<float> &edt, int rw, int rh,
                                     float centerDepth, const QSize &sz, float camDist,
                                     const QPointF &centerPx, const toolintent::PaintIntent &intent,
                                     uint32_t seed)
{
    if (rw <= 0 || rh <= 0 || edt.empty())
        return;

    // Same sizing model as emitSplatCloud (footprint -> refHalfWidth, Profundidade ->
    // depth, Densidade -> count, Preenchimento -> radius, Fluxo -> opacity,
    // Dureza -> edge softness).
    const float wpp = worldPerPx(centerDepth, sz.height());
    const float refHalfWidth = 0.5f * float(rw - 1) * wpp;
    // Depth absolute (0..100 logical px, Size-independent), same derivation as
    // emitSplatCloud: footprint carries dpr*(centerDepth/camDist).
    const float dprDev = m_window ? float(m_window->devicePixelRatio()) : 1.0f;
    const float wppLogical = wpp * dprDev * (centerDepth / camDist);
    const float halfThick = splatcfg::halfThicknessWorld(intent.depthPx, wppLogical,
                                                         2.0f * sdfcfg::kVoxelSize);

    const QMatrix4x4 model = m_window->modelMatrix();
    const QMatrix4x4 modelInv = model.inverted();
    const QVector3D viewN = modelInv.mapVector(QVector3D(0.0f, 0.0f, 1.0f));
    const QVector3D nView = viewN.lengthSquared() > 1e-8f ? viewN.normalized() : QVector3D(0, 0, 1);

    // Per-splat orientation (local +Z = dome axis) is derived from the final
    // surface normal in the loop below (PCA/view fallback or SDF gradient).

    const float dens = std::max(0.0f, std::min(1.0f, intent.coverage)); // Densidade intent
    const float radPx = 0.5f * float(rw - 1);
    const float kPi = 3.14159265358979323846f;

    const float areaMundo = kPi * refHalfWidth * refHalfWidth;
    int N = int(std::lround(dens * splatcfg::kSplatsPerArea * areaMundo));
    N = std::max(splatcfg::kMinSplatsPerStamp,
                 std::min(splatcfg::kMaxSplatsPerStamp, N));

    const float fill = std::max(splatcfg::kFillMin, std::min(splatcfg::kFillMax, intent.grain));
    const float r = std::max(1.5f * wpp, fill * refHalfWidth);
    const float flat = splatcfg::kFlat;
    const float cr = float((intent.rgba >> 16) & 0xFFu) / 255.0f;
    const float cg = float((intent.rgba >> 8) & 0xFFu) / 255.0f;
    const float cb = float(intent.rgba & 0xFFu) / 255.0f;
    const float intentAlphaF = float((intent.rgba >> 24) & 0xFFu) / 255.0f;
    const float flow = std::max(0.0f, std::min(1.0f, intent.dabOpacity)); // Fluxo intent
    const float opacity = std::max(0.0f, std::min(1.0f, intentAlphaF * flow));
    const float falloff =
        splatcfg::kEdgeSoftMin +
        (splatcfg::kEdgeSoftMax - splatcfg::kEdgeSoftMin) *
            (1.0f - std::max(0.0f, std::min(1.0f, intent.hardness)));

    // WYSIWYG compensation (same as emitSplatCloud): centres within
    // radPx - visualRadius; thin stamps shrink the scale to fit. N and the
    // oracle footprint keep the original disk.
    const bool compOk = wpp > 0.0f && radPx > 0.0f;
    const splatcfg::FootprintComp compL =
        compOk ? splatcfg::compensateFootprint(radPx, r / wpp, falloff) : splatcfg::FootprintComp{};
    const float sampleRadPx = compOk ? compL.sampleRadiusPx : radPx;
    const float rEff = compOk ? compL.effectiveSplatRadiusPx * wpp : r;

    const int nonce = (int(centerPx.x() * 73.0f) * 131 + int(centerPx.y() * 19.0f) * 17 + 7) ^
                      int(seed);

    // Footprint centre on the camera plane (same as the free splat brush).
    const QVector3D P0 = screenToWorld(centerPx, centerDepth, sz, camDist);
    // SplatVolume stores splats in MODEL space, so the gather/snap use P0m.
    const QVector3D P0m = modelInv.map(P0);

    // --- Splat "cola" = depth snap (Shepard sheet, camera-plane prior) --------
    // Contacts come from BOTH the existing SDF piece under the brush (sphere-trace,
    // like the spray metaball) AND the pre-stroke splats (m_glueBase filters out
    // anything created this stroke). Each contact contributes its depth along the
    // view normal; the sheet blends them with the camera plane as prior, so where
    // there is no surface the sheet stays on the camera plane and the stroke has a
    // plane to continue on.
    // Gather radius: cover the brush footprint plus margin (the splats are sparse,
    // so a tight radius can fall between them and miss the surface entirely).
    const float brushWorldR = std::max(2.0f * refHalfWidth, 4.0f * r);
    const float cameraPlaneD = QVector3D::dotProduct(P0m, nView);
    // Frozen hover plane (front surface) is the snap prior; fall back to the camera
    // plane when no hover surface was found. The gather is centred on the point of
    // that plane under the cursor (Q0m), so the search reaches the visible surface
    // even when the cursor sits BEHIND it.
    const bool planeValid = m_gluePlaneValid;
    const QVector3D planeN = planeValid ? m_gluePlaneN : nView;
    const float planeD = planeValid ? m_gluePlaneD : cameraPlaneD;
    const QVector3D Q0m = P0m + planeN * (planeD - QVector3D::dotProduct(P0m, planeN));
    const float q0f[3] = { float(Q0m.x()), float(Q0m.y()), float(Q0m.z()) };
    // Same split as the glue commit: contacts from the effective-hit union,
    // PCA/AO from the active layer only.
    std::vector<Splat> activeNear;
    std::vector<Splat> hitNear;
    if (m_glueStroke)
        activeNear = m_layers.activeVolume().gatherInRadius(q0f, brushWorldR, m_glueBase);
    else
        activeNear = m_layers.activeVolume().gatherInRadius(q0f, brushWorldR);
    if (m_glueStroke)
        hitNear = m_layers.gatherHitInRadius(q0f, brushWorldR, m_glueHitBase);
    else {
        const std::unordered_map<size_t, std::unordered_map<int64_t, size_t>> noBases;
        hitNear = m_layers.gatherHitInRadius(q0f, brushWorldR, noBases);
    }

    struct Contact { float sx, sy, depth; }; // screen px + absolute model depth
    std::vector<Contact> contacts;
    contacts.reserve(hitNear.size() + 64);

    // (a) SDF surface: sphere-trace a coarse grid over the footprint disk.
    {
        const int r = int(radPx);
        const int G = 9;
        for (int j = 0; j < G; ++j) {
            for (int i = 0; i < G; ++i) {
                const float fx = (i + 0.5f) / G * 2.0f - 1.0f; // -1..1
                const float fy = (j + 0.5f) / G * 2.0f - 1.0f;
                if (fx * fx + fy * fy > 1.0f)
                    continue; // outside the disk
                const int ix = int(std::floor(centerPx.x() - float(r) + (fx * 0.5f + 0.5f) * 2.0f * r));
                const int iy = int(std::floor(centerPx.y() - float(r) + (fy * 0.5f + 0.5f) * 2.0f * r));
                if (ix < 0 || iy < 0 || ix >= rw || iy >= rh)
                    continue;
                if (edt[size_t(iy) * size_t(rw) + ix] > 0.0f)
                    continue;
                const QPointF sp(centerPx.x() + fx * radPx, centerPx.y() + fy * radPx);
                QVector3D ro, rd;
                cursorRay(sz, modelInv, camDist, sp, ro, rd);
                float t = 0.0f;
                const float rayLen = rd.length();
                if (!sphereTraceModel(ro, rd, t) || t * rayLen > camDist + 0.5f)
                    continue;
                // cursorRay returns model-space ro/rd; the hit is already model.
                const QVector3D qm = ro + rd * t;
                contacts.push_back(
                    { float(sp.x()), float(sp.y()), float(QVector3D::dotProduct(qm, nView)) });
            }
        }
    }

    // (b) Pre-stroke splats under the brush (projected to screen).
    {
        const int stride = hitNear.size() > 128 ? int(hitNear.size() / 128) + 1 : 1;
        for (size_t i = 0; i < hitNear.size(); i += size_t(stride)) {
            const QVector3D sp(hitNear[i].pos[0], hitNear[i].pos[1], hitNear[i].pos[2]);
            QPointF scr;
            if (!worldToScreen(model.map(sp), sz, camDist, scr))
                continue;
            contacts.push_back(
                { float(scr.x()), float(scr.y()), float(QVector3D::dotProduct(sp, nView)) });
        }
    }

    YS_LOG("glue/mass",
            "stroke=%d base=%zu near=%zu active=%zu contacts=%zu plane=%d planeD=%.4f "
            "cameraPlaneD=%.4f brushR=%.4f Q0m=(%.4f,%.4f,%.4f)",
            int(m_glueStroke), m_glueBase.size(), hitNear.size(), activeNear.size(),
            contacts.size(), int(planeValid),
            planeD, cameraPlaneD, brushWorldR, Q0m.x(), Q0m.y(), Q0m.z());

    // Shepard sheet over the footprint screen bbox with the camera plane as prior.
    constexpr int kG = 64;
    const float bx0 = centerPx.x() - radPx, bx1 = centerPx.x() + radPx;
    const float by0 = centerPx.y() - radPx, by1 = centerPx.y() + radPx;
    const float rGrid = std::max(2.0f, 0.5f * radPx);
    const float rGrid2 = rGrid * rGrid;
    const float diagPx = std::sqrt((bx1 - bx0) * (bx1 - bx0) + (by1 - by0) * (by1 - by0));
    const float priorDist = 0.2f * diagPx;
    const float w0 = 1.0f / (priorDist * priorDist + rGrid2);
    std::vector<float> zgrid(size_t(kG) * size_t(kG), 0.0f);
    if (!contacts.empty()) {
        for (int j = 0; j < kG; ++j) {
            const float sy = by0 + (by1 - by0) * float(j) / float(kG - 1);
            for (int i = 0; i < kG; ++i) {
                const float sx = bx0 + (bx1 - bx0) * float(i) / float(kG - 1);
                float wsum = w0, dsum = w0 * planeD;
                for (const Contact &c : contacts) {
                    const float dx = sx - c.sx, dy = sy - c.sy;
                    const float w = 1.0f / (dx * dx + dy * dy + rGrid2);
                    wsum += w;
                    dsum += w * c.depth;
                }
                zgrid[size_t(j) * size_t(kG) + size_t(i)] = dsum / wsum;
            }
        }
    }
    auto sheetAt = [&](float sx, float sy) -> float {
        if (contacts.empty())
            return planeD;
        float gx = (sx - bx0) / (bx1 - bx0) * float(kG - 1);
        float gy = (sy - by0) / (by1 - by0) * float(kG - 1);
        gx = std::max(0.0f, std::min(float(kG - 1), gx));
        gy = std::max(0.0f, std::min(float(kG - 1), gy));
        const int i0 = int(std::floor(gx)), j0 = int(std::floor(gy));
        const int i1 = std::min(i0 + 1, kG - 1), j1 = std::min(j0 + 1, kG - 1);
        const float fx = gx - float(i0), fy = gy - float(j0);
        const float a = zgrid[size_t(j0) * size_t(kG) + size_t(i0)];
        const float b = zgrid[size_t(j0) * size_t(kG) + size_t(i1)];
        const float c = zgrid[size_t(j1) * size_t(kG) + size_t(i0)];
        const float d = zgrid[size_t(j1) * size_t(kG) + size_t(i1)];
        return (a * (1.0f - fx) + b * fx) * (1.0f - fy) + (c * (1.0f - fx) + d * fx) * fy;
    };

    // Cola: ONE coherent surface normal per stamp, from the local cloud geometry
    // (PCA mean plane via splatLocalFrame, smallest-eigenvalue direction), oriented
    // toward the view plane. This is model-space and orbit-invariant, so the piece
    // shades its real form. Empty/degenerate cloud -> planeN (fallback inside).
    const float planeNf[3] = { float(planeN.x()), float(planeN.y()), float(planeN.z()) };
    // (1) Stable surface normal: PCA mean plane, SOFTLY blended with the view plane
    // by a continuous anisotropy confidence (no hard valid/!valid flip when the
    // cloud swells isotropic), then temporally blended with the previous stamp so
    // adjacent stamps stop popping between tones.
    const SplatFrame frame = splatLocalFrame(activeNear.data(), int(activeNear.size()), planeNf);
    float conf = 0.0f;
    if (frame.scale[2] > 1e-6f) {
        conf = std::max(0.0f,
                        std::min(1.0f, (0.5f * frame.scale[2] - frame.scale[0]) /
                                           (0.5f * frame.scale[2] + 1e-9f)));
    }
    float outN[3];
    for (int k = 0; k < 3; ++k)
        outN[k] = planeNf[k] + (frame.normal[k] - planeNf[k]) * conf;
    const float onl = std::sqrt(outN[0] * outN[0] + outN[1] * outN[1] + outN[2] * outN[2]);
    if (onl > 1e-6f) { outN[0] /= onl; outN[1] /= onl; outN[2] /= onl; }
    // (2) Cheap AO from the local neighbour count (crevice / thick mass darkens).
    const float aoT = float(activeNear.size()) / splatcfg::kAoRefCount;
    float ao = std::max(splatcfg::kAoMin, 1.0f / (1.0f + aoT));
    ao = 1.0f + (ao - 1.0f) * splatcfg::kAoStrength;

    // Stamp this stroke's footprint slab into the (non-rendered) SDF oracle, so the
    // per-splat oracle below reads the real box surface (front/back/side normals)
    // instead of the view/PCA fallback. 1:1 footprint, extruded ±halfThick.
    {
        ViewFrame vf;
        std::copy(model.constData(), model.constData() + 16, vf.model);
        vf.camDist = camDist;
        vf.tanHalfFov = std::tan(kFovDeg * 0.5f * kDeg2Rad);
        vf.aspect = sz.height() > 0 ? float(sz.width()) / float(sz.height()) : 1.0f;
        vf.fbW = sz.width();
        vf.fbH = sz.height();
        m_layers.activeOracle().stampRegion(edt.data(), rw, rh, vf,
                               sdf::Vec{float(planeN.x()), float(planeN.y()), float(planeN.z())},
                               planeD, halfThick, 0xFFFFFFFFu, 1.0f);
    }

    std::vector<SplatSeed> seeds;
    seeds.reserve(size_t(N));
    for (int s = 0; s < N; ++s) {
        const float u = sprayHash01(nonce + s * 131 + 1, s * 57 + 3);
        const float v = sprayHash01(nonce + s * 131 + 2, s * 57 + 5);
        const float rr = sampleRadPx * std::sqrt(u); // WYSIWYG-compensated disk radius
        const float th = float(2.0 * kPi) * v;
        const float px = rr * std::cos(th);
        const float py = rr * std::sin(th);
        const QPointF scr(centerPx.x() + px, centerPx.y() + py);
        // In-plane footprint position on the camera plane (model space).
        const QVector3D mb = modelInv.map(P0 + QVector3D(px * wpp, -py * wpp, 0.0f));
        // Snap depth to the sheet (absolute model depth along nView).
        const float sheet = sheetAt(float(scr.x()), float(scr.y()));
        // Espessura -> the cloud's own depth spread around the snapped sheet.
        const float wz = (sprayHash01(nonce + s * 131 + 3, s * 57 + 7) - 0.5f) *
                         2.0f * halfThick;
        const QVector3D pos = mb + planeN * (sheet - QVector3D::dotProduct(mb, planeN) + wz);

        SplatSeed sd;
        sd.pos[0] = pos.x();
        sd.pos[1] = pos.y();
        sd.pos[2] = pos.z();
        sd.radius = rEff; // WYSIWYG-compensated scale (thin stamps shrink)
        sd.rgb[0] = cr;
        sd.rgb[1] = cg;
        sd.rgb[2] = cb;
        sd.opacity = opacity;
        sd.flat = flat;
        sd.falloff = falloff;
        sd.relief = intent.relief;
        // Surface normal + AO: the PCA/view fallback, overridden by the SDF oracle
        // wherever there is mass near the splat (gradient normal + SDF AO).
        float finalN[3] = { outN[0], outN[1], outN[2] };
        float finalAO = ao;
        {
            sdf::Vec on; float oao = 0.0f;
            if (splatoracle::sample(m_layers.activeOracle(), sdf::Vec{sd.pos[0], sd.pos[1], sd.pos[2]}, on, oao)) {
                finalN[0] = on.x; finalN[1] = on.y; finalN[2] = on.z;
                finalAO = oao;
            }
        }
        sd.normal[0] = finalN[0];
        sd.normal[1] = finalN[1];
        sd.normal[2] = finalN[2];
        sd.ao = finalAO;
        quatFromZTo(finalN, sd.quat);
        seeds.push_back(sd);
    }
    if (seeds.empty())
        return;

    const auto stampT0 = std::chrono::steady_clock::now();
    // Emit into the active layer; the visible emission appends to the composite
    // tail (SplatLayers clamps to the global remaining capacity).
    m_layers.emitSeedsActive(seeds.data(), int(seeds.size()));
    m_dbg.stampMs = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - stampT0).count();
}

void PlaneRenderer::startNextFrame()
{
    VkCommandBuffer cb = m_window->currentCommandBuffer();
    const QSize sz = m_window->swapChainImageSize();
    if (sz.isEmpty())
        return;

    // Keep the active-stroke canvas/image sized to the framebuffer (device px).
    ensureCanvasSize(sz);
    // Keep the splat per-tile buffers sized to the framebuffer.
    ensureSplatSize(sz);

    const float camDist = m_window->camDist();
    const QMatrix4x4 model = m_window->modelMatrix();

    // Commit a finished stroke: the whole 2D region (rasterised during the
    // drag) becomes one deferred splat cloud (Glue) or one modifier
    // application (Flatten/Smooth/Erase). SplatPaint emits live during the
    // drag (no canvas/commit). Dispatch uses the orbit at frame time.
    if (m_pendingCommit) {
        m_pendingCommit = false;
        const Stroke &s = m_pending;
        if (m_pendingKind == PendingKind::Glue) {
            const QMatrix4x4 modelInv = model.inverted();
            commitSplatGlueStroke(s, sz, camDist, modelInv, nextSplatSeed());
        } else if (m_pendingKind == PendingKind::Modifier) {
            const QMatrix4x4 modelInv = model.inverted();
            commitModifierStroke(s, sz, camDist, modelInv, nextSplatSeed());
        }
        m_pendingKind = PendingKind::None;
        m_pending = Stroke{};
        m_anchor = Nearest{};
    }

    // Upload the active stroke texture when it changed (stroke 2D preview).
    // Capture the dirty flag BEFORE the upload clears it: the modifier
    // outline below recomputes only when the canvas changed since last frame.
    const bool strokeCanvasChanged = m_canvas.isDirty();
    if (m_canvas.isDirty() && m_canvas.hasContent())
        uploadCanvas(0);

    // Upload newly emitted splats, then bin + sort them (compute, before the pass).
    uploadSplatDirty(cb);
    splatCompute(cb);

    VkClearColorValue clearColor =
        m_bgWhite ? VkClearColorValue{ 1.0f, 1.0f, 1.0f, 1.0f }
                  : VkClearColorValue{ 0.0f, 0.0f, 0.0f, 1.0f };
    VkClearDepthStencilValue clearDS = { 1.0f, 0 };
    VkClearValue clearValues[2]{};
    clearValues[0].color = clearColor;
    clearValues[1].depthStencil = clearDS;

    VkRenderPassBeginInfo rpBeginInfo{};
    rpBeginInfo.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
    rpBeginInfo.renderPass = m_window->defaultRenderPass();
    rpBeginInfo.framebuffer = m_window->currentFramebuffer();
    rpBeginInfo.renderArea.extent.width = sz.width();
    rpBeginInfo.renderArea.extent.height = sz.height();
    rpBeginInfo.clearValueCount = 2;
    rpBeginInfo.pClearValues = clearValues;

    m_devFuncs->vkCmdBeginRenderPass(cb, &rpBeginInfo, VK_SUBPASS_CONTENTS_INLINE);

    VkViewport viewport{};
    viewport.x = 0;
    viewport.y = 0;
    viewport.width = static_cast<float>(sz.width());
    viewport.height = static_cast<float>(sz.height());
    viewport.minDepth = 0;
    viewport.maxDepth = 1;
    m_devFuncs->vkCmdSetViewport(cb, 0, 1, &viewport);

    VkRect2D scissor{};
    scissor.offset.x = 0;
    scissor.offset.y = 0;
    scissor.extent.width = sz.width();
    scissor.extent.height = sz.height();
    m_devFuncs->vkCmdSetScissor(cb, 0, 1, &scissor);

    const QMatrix4x4 projView = m_window->clipCorrectionMatrix() *
                                makeProjection(sz, camDist, sceneRadius(),
                                               m_window->frameOffsetLen()) * makeView(camDist);

    // Persistent splats (3DGS): forward per-pixel shading, alpha-blended over the
    // scene (depth off). The sorted instances are drawn directly into the pass.
    if (!m_layers.composite().empty())
        drawSplats(cb);

    // Navigation sphere: translucent ball at the orbit pivot. Drawn after the
    // splats so the scene depth (read-only) occludes its far side. When the cursor
    // hovers the silhouette, mark the grabbed point in bright cyan.
    if (m_window->sphereVisible()) {
        drawSphere(cb, projView, sz);
        if (m_window->hasCursor()) {
            QVector3D u;
            if (m_window->spherePick(m_window->lastCursorPx(), u)) {
                const QVector3D P = m_window->cursorWorld() + u * sphereRadius();
                QPointF hp;
                if (worldToScreen(P, sz, camDist, hp)) {
                    struct MarkerPush {
                        float color[4];
                        float centerPx[2];
                        float halfSizePx[2];
                        float viewportPx[2];
                    } pc;
                    pc.color[0] = 0.2f;
                    pc.color[1] = 1.0f;
                    pc.color[2] = 1.0f;
                    pc.color[3] = 1.0f;
                    pc.centerPx[0] = float(hp.x());
                    pc.centerPx[1] = float(hp.y());
                    pc.halfSizePx[0] = 6.0f;
                    pc.halfSizePx[1] = 6.0f;
                    pc.viewportPx[0] = float(sz.width());
                    pc.viewportPx[1] = float(sz.height());
                    m_devFuncs->vkCmdBindPipeline(cb, VK_PIPELINE_BIND_POINT_GRAPHICS,
                                                  m_markerPipeline);
                    m_devFuncs->vkCmdPushConstants(cb, m_markerLayout,
                                                   VK_SHADER_STAGE_VERTEX_BIT |
                                                       VK_SHADER_STAGE_FRAGMENT_BIT,
                                                   0, sizeof(pc), &pc);
                    m_devFuncs->vkCmdDraw(cb, 4, 1, 0, 0);
                }
            }
        }
    }

    // Contrast overlay: fullscreen tinted quad over the scene, under the stroke.
    if (m_overlayOn && m_overlayAlpha > 0.0f) {
        const QMatrix4x4 mvp = projView * makeFillScale(sz, camDist);
        struct OverlayPush {
            float mvp[16];
            float tint[4];
        } pc;
        std::memcpy(pc.mvp, mvp.constData(), sizeof(pc.mvp));
        pc.tint[0] = m_overlayColor.x();
        pc.tint[1] = m_overlayColor.y();
        pc.tint[2] = m_overlayColor.z();
        pc.tint[3] = m_overlayAlpha;
        m_devFuncs->vkCmdBindPipeline(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, m_overlayPipeline);
        VkDeviceSize vbOffset = 0;
        m_devFuncs->vkCmdBindVertexBuffers(cb, 0, 1, &m_quadBuf, &vbOffset);
        m_devFuncs->vkCmdPushConstants(cb, m_overlayLayout,
                                       VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                       0, sizeof(pc), &pc);
        m_devFuncs->vkCmdDraw(cb, 6, 1, 0, 0);
    }

    // Active stroke (SplatGlue): screen-space textured quad on top (alpha blended,
    // depth off), at the real camera scale so the live preview fills the viewport.
    if (m_canvas.hasContent() && m_activeLayout == VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL) {
        const QMatrix4x4 mvp = projView * makeFillScale(sz, camDist);
        m_devFuncs->vkCmdBindPipeline(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, m_texPipeline);
        VkDeviceSize vbOffset = 0;
        m_devFuncs->vkCmdBindVertexBuffers(cb, 0, 1, &m_quadBuf, &vbOffset);
        m_devFuncs->vkCmdPushConstants(cb, m_texLayout, VK_SHADER_STAGE_VERTEX_BIT, 0, 64, mvp.constData());
        m_devFuncs->vkCmdBindDescriptorSets(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, m_texLayout,
                                            0, 1, &m_activeSet, 0, nullptr);
        m_devFuncs->vkCmdDraw(cb, 6, 1, 0, 0);
    }

    // Modifier outline: solid dark-blue closed contour of the painted region
    // over the translucent blue fill. Recomputed only when the canvas changed
    // since the last frame; partial outline past kLineVertsMax is dropped by
    // lineSeg's existing guard. Own begin/flush so neither the brush preview
    // nor the Glue guide below is affected.
    if (m_modifierActive && m_canvas.hasContent()) {
        if (strokeCanvasChanged || !m_outlineValid) {
            m_modifierOutline.clear();
            const QImage &img = m_canvas.image();
            const uint8_t *bits = reinterpret_cast<const uint8_t *>(img.constBits());
            int bx0 = 0, by0 = 0, bx1 = 0, by1 = 0;
            if (bits && mask::alphaBounds(bits, img.width(), img.height(), bx0, by0, bx1, by1, 0)) {
                const int cw = bx1 - bx0 + 1;
                const int ch = by1 - by0 + 1;
                std::vector<uint8_t> cropped(size_t(cw) * size_t(ch) * 4);
                const int stride = img.bytesPerLine();
                for (int y = 0; y < ch; ++y) {
                    const uint8_t *row = bits + size_t(by0 + y) * size_t(stride) + size_t(bx0) * 4;
                    std::memcpy(&cropped[size_t(y) * size_t(cw) * 4], row, size_t(cw) * 4);
                }
                m_modifierOutline = mask::extractContours(cropped.data(), cw, ch, 0);
                for (auto &loop : m_modifierOutline)
                    for (mask::Pt2 &pt : loop) {
                        pt.x += float(bx0);
                        pt.y += float(by0);
                    }
            }
            m_outlineValid = true;
        }
        if (!m_modifierOutline.empty()) {
            const QVector3D col(0.04f, 0.12f, 0.55f); // solid dark blue
            lineBegin();
            for (const auto &loop : m_modifierOutline) {
                if (loop.size() < 2)
                    continue;
                const size_t nl = loop.size();
                for (size_t i = 0; i < nl; ++i) {
                    const mask::Pt2 &a = loop[i];
                    const mask::Pt2 &b = loop[(i + 1) % nl]; // close the loop
                    lineSeg(QPointF(a.x, a.y), QPointF(b.x, b.y), col);
                }
            }
            lineFlush(cb, sz);
        }
    }

    // Single 3D cursor guide (splat tools): a 2D handle disk at the cursor
    // projection plus a subtle camera-facing quad marking the paint plane.
    if (m_window->isSplatLikeTool()) {
        const QVector3D cursorWorld = model.map(m_window->cursorModel());

        // Handle disk (highlighted while dragging).
        QPointF sp;
        if (worldToScreen(cursorWorld, sz, camDist, sp)) {
            struct MarkerPush {
                float color[4];
                float centerPx[2];
                float halfSizePx[2];
                float viewportPx[2];
            } pc;
            const bool active = m_window->draggingCursor();
            // Contrast on white: darker tints (light blue / amber) so the handle
            // stays visible; on black keep the brighter palette.
            if (m_bgWhite) {
                pc.color[0] = active ? 0.9f : 0.1f;
                pc.color[1] = active ? 0.5f : 0.35f;
                pc.color[2] = active ? 0.1f : 0.9f;
            } else {
                pc.color[0] = active ? 1.0f : 0.35f;
                pc.color[1] = active ? 0.9f : 0.65f;
                pc.color[2] = active ? 0.2f : 1.0f;
            }
            pc.color[3] = 1.0f;
            pc.centerPx[0] = float(sp.x());
            pc.centerPx[1] = float(sp.y());
            const float r = active ? 8.0f : 6.0f;
            pc.halfSizePx[0] = r;
            pc.halfSizePx[1] = r;
            pc.viewportPx[0] = float(sz.width());
            pc.viewportPx[1] = float(sz.height());
            m_devFuncs->vkCmdBindPipeline(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, m_markerPipeline);
            m_devFuncs->vkCmdPushConstants(cb, m_markerLayout,
                                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                           0, sizeof(pc), &pc);
            m_devFuncs->vkCmdDraw(cb, 4, 1, 0, 0);
        }

        // Subtle camera-facing plane quad centered on the cursor, sized to the brush.
        const QVector3D nModel = model.inverted().mapVector(QVector3D(0.0f, 0.0f, 1.0f));
        QVector3D n = nModel;
        if (n.lengthSquared() > 1e-8f)
            n.normalize();
        const QVector3D u(1.0f, 0.0f, 0.0f);
        QVector3D v = QVector3D::crossProduct(n, u);
        if (v.lengthSquared() > 1e-8f)
            v.normalize();
        const float half =
            std::max(0.02f, worldPerPx(m_window->cursorDepth(), sz.height()) * m_brushWidthPx * 0.5f);
        QMatrix4x4 planeModel;
        for (int c = 0; c < 3; ++c) {
            planeModel(c, 0) = u[c] * half; // local +x -> u
            planeModel(c, 1) = v[c] * half; // local +y -> v
            planeModel(c, 2) = n[c];        // local +z -> normal
            planeModel(c, 3) = cursorWorld[c];
        }
        const QMatrix4x4 mvp = projView * model * planeModel;
        struct OverlayPush {
            float mvp[16];
            float tint[4];
        } opc;
        std::memcpy(opc.mvp, mvp.constData(), sizeof(opc.mvp));
        // Contrast on white: darker, slightly stronger tint for the plane quad.
        if (m_bgWhite) {
            opc.tint[0] = 0.1f;
            opc.tint[1] = 0.35f;
            opc.tint[2] = 0.9f;
            opc.tint[3] = 0.12f;
        } else {
            opc.tint[0] = 0.35f;
            opc.tint[1] = 0.65f;
            opc.tint[2] = 1.0f;
            opc.tint[3] = 0.08f;
        }
        m_devFuncs->vkCmdBindPipeline(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, m_overlayPipeline);
        VkDeviceSize vbOffset = 0;
        m_devFuncs->vkCmdBindVertexBuffers(cb, 0, 1, &m_quadBuf, &vbOffset);
        m_devFuncs->vkCmdPushConstants(cb, m_overlayLayout,
                                       VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                       0, sizeof(opc), &opc);
        m_devFuncs->vkCmdDraw(cb, 6, 1, 0, 0);
    }
    if (m_hover.valid) {
        struct MarkerPush {
            float color[4];
            float centerPx[2];
            float halfSizePx[2];
            float viewportPx[2];
        } pc;
        pc.color[0] = 1.0f;
        pc.color[1] = 1.0f;
        pc.color[2] = 0.0f;
        pc.color[3] = 1.0f;
        pc.centerPx[0] = static_cast<float>(m_hover.screenPx.x());
        pc.centerPx[1] = static_cast<float>(m_hover.screenPx.y());
        pc.halfSizePx[0] = 6.0f;
        pc.halfSizePx[1] = 6.0f;
        pc.viewportPx[0] = static_cast<float>(sz.width());
        pc.viewportPx[1] = static_cast<float>(sz.height());

        m_devFuncs->vkCmdBindPipeline(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, m_markerPipeline);
        m_devFuncs->vkCmdPushConstants(cb, m_markerLayout,
                                       VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                       0, sizeof(pc), &pc);
        m_devFuncs->vkCmdDraw(cb, 4, 1, 0, 0);
    }

    // Orientation gizmo: 3 colored axes with tip handles + center, top-right.
    if (m_gizmoPipeline) {
        const float gx = static_cast<float>(sz.width()) - kGizmoOff;
        const float gy = kGizmoOff;
        const QQuaternion grot = m_window->viewRotation();
        const QVector3D axisDir[3] = {
            QVector3D(1.0f, 0.0f, 0.0f),
            QVector3D(0.0f, 1.0f, 0.0f),
            QVector3D(0.0f, 0.0f, 1.0f),
        };
        const QVector3D axisCol[3] = {
            QVector3D(220.0f / 255.0f, 60.0f / 255.0f, 60.0f / 255.0f),
            QVector3D(60.0f / 255.0f, 200.0f / 255.0f, 60.0f / 255.0f),
            QVector3D(60.0f / 255.0f, 120.0f / 255.0f, 220.0f / 255.0f),
        };

        struct GizmoPush {
            float center[4];
            float viewport[4];
            float tip[3][4];
            float color[3][4];
        } gp;
        std::memset(&gp, 0, sizeof(gp));
        gp.center[0] = gx;
        gp.center[1] = gy;
        gp.center[3] = static_cast<float>(m_window->gizmoHover()); // hover id in .w
        gp.viewport[0] = static_cast<float>(sz.width());
        gp.viewport[1] = static_cast<float>(sz.height());
        for (int i = 0; i < 3; ++i) {
            const QVector3D v = grot.rotatedVector(axisDir[i]);
            gp.tip[i][0] = gx + v.x() * kGizmoLen;
            gp.tip[i][1] = gy - v.y() * kGizmoLen; // screen Y is down
            gp.color[i][0] = axisCol[i].x();
            gp.color[i][1] = axisCol[i].y();
            gp.color[i][2] = axisCol[i].z();
            gp.color[i][3] = 1.0f;
        }

        m_devFuncs->vkCmdBindPipeline(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, m_gizmoPipeline);
        m_devFuncs->vkCmdPushConstants(cb, m_gizmoLayout,
                                       VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                       0, sizeof(gp), &gp);
        m_devFuncs->vkCmdDraw(cb, 42, 1, 0, 0); // 7 primitives * 6 verts
    }

    // SplatPaint brush preview: a size outline (square) + centre cross that
    // follows the mouse, so the brush footprint is visible before/while painting.
    // Flatten uses a circle (matches its gather ring) instead of the square.
    if (m_window->isSplatLikeTool() && m_window->hasCursor()) {
        const float half = std::max(2.0f, m_brushWidthPx * 0.5f);
        const QPointF c = m_window->lastCursorPx();
        const QVector3D col = m_bgWhite ? QVector3D(0.15f, 0.15f, 0.15f)
                                        : QVector3D(0.95f, 0.95f, 0.95f);
        lineBegin();
        if (m_window->tool() == TriangleWindow::Tool::Flatten ||
            m_window->tool() == TriangleWindow::Tool::Smooth ||
            m_window->tool() == TriangleWindow::Tool::Erase) {
            const int segs = 48;
            const float twoPi = 2.0f * 3.14159265358979323846f;
            QPointF prev(c.x() + half, c.y());
            for (int i = 1; i <= segs; ++i) {
                const float a = twoPi * float(i) / float(segs);
                const QPointF p(c.x() + half * std::cos(a), c.y() + half * std::sin(a));
                lineSeg(prev, p, col);
                prev = p;
            }
        } else {
            const QPointF tl(c.x() - half, c.y() - half);
            const QPointF br(c.x() + half, c.y() + half);
            lineSeg(tl, QPointF(br.x(), tl.y()), col);
            lineSeg(QPointF(br.x(), tl.y()), br, col);
            lineSeg(br, QPointF(tl.x(), br.y()), col);
            lineSeg(QPointF(tl.x(), br.y()), tl, col);
        }
        const float t = std::max(3.0f, half * 0.15f);
        lineSeg(QPointF(c.x() - t, c.y()), QPointF(c.x() + t, c.y()), col);
        lineSeg(QPointF(c.x(), c.y() - t), QPointF(c.x(), c.y() + t), col);
        lineFlush(cb, sz);
    }

    // SplatGlue hover: show the potential paint plane (front surface) as a quad.
    if (m_window->isSplatTool() && m_window->glueMode() && m_window->hasCursor() &&
        m_glueHoverValid) {
        const QVector3D N = m_glueHoverN;
        const float curDepth = m_window->cursorDepth();
        // Centre the guide exactly on the cursor: intersect the cursor ray with
        // the hover plane (maskPointOnPlane) instead of sliding P0m along N, so
        // the quad (and the splats it previews) stays under the mouse.
        ViewFrame vf;
        std::copy(model.constData(), model.constData() + 16, vf.model);
        vf.camDist = camDist;
        vf.tanHalfFov = std::tan(kFovDeg * 0.5f * kDeg2Rad);
        vf.aspect = sz.height() > 0 ? float(sz.width()) / float(sz.height()) : 1.0f;
        vf.fbW = sz.width();
        vf.fbH = sz.height();
        const QPointF curPx = m_window->lastCursorPx();
        const sdf::Vec nrm{float(N.x()), float(N.y()), float(N.z())};
        sdf::Vec Pm;
        const QVector3D C =
            maskPointOnPlane(vf, model.inverted().constData(), nrm, m_glueHoverD, float(curPx.x()),
                             float(curPx.y()), Pm)
                ? QVector3D(Pm.x, Pm.y, Pm.z)
                : model.inverted().map(screenToWorld(curPx, curDepth, sz, camDist));
        QVector3D A = std::fabs(N.x()) < 0.9f ? QVector3D(1, 0, 0) : QVector3D(0, 1, 0);
        A = (A - N * QVector3D::dotProduct(A, N)).normalized();
        const QVector3D B = QVector3D::crossProduct(N, A);
        const float h = std::max(0.02f, m_brushWidthPx * worldPerPx(curDepth, sz.height()) * 0.5f);
        const QVector3D cs[4] = { C + A * h + B * h, C + A * h - B * h, C - A * h - B * h,
                                  C - A * h + B * h };
        QPointF q[4];
        bool ok = true;
        for (int i = 0; i < 4; ++i)
            ok = worldToScreen(model.map(cs[i]), sz, camDist, q[i]) && ok;
        if (ok) {
            const QVector3D col = m_bgWhite ? QVector3D(0.85f, 0.45f, 0.1f)
                                            : QVector3D(1.0f, 0.6f, 0.2f);
            lineBegin();
            for (int i = 0; i < 4; ++i)
                lineSeg(q[i], q[(i + 1) % 4], col);
            lineFlush(cb, sz);
        }
    }

    m_devFuncs->vkCmdEndRenderPass(cb);

    m_window->frameReady();
}
// ---------------------------------------------------------------------------
// TriangleWindow
// ---------------------------------------------------------------------------

QVulkanWindowRenderer *TriangleWindow::createRenderer()
{
    m_renderer = new PlaneRenderer(this);
    m_renderer->setObjectColor(m_brushColor);
    m_renderer->setBrushWidth(2.0f * m_brushRadius * float(devicePixelRatio()));
    m_renderer->setBrushHardness(m_brushHardness);
    m_renderer->setBrushDepth(m_brushDepth);
    m_renderer->setBrushTip(m_brushTip);
    m_renderer->setSplatDensity(m_splatDensity);
    m_renderer->setSplatFill(m_splatFill);
    m_renderer->setSplatFlow(m_splatFlow);
    m_renderer->setSplatRelief(m_splatRelief);
    m_renderer->setGlueFilm(m_glueKind == GlueKind::Film);
    m_renderer->setBackgroundWhite(m_bgWhite);
    return m_renderer;
}

void TriangleWindow::markProjectDirty()
{
    if (m_applyingProject || m_projectDirty)
        return;
    m_projectDirty = true;
    emit projectStateChanged(m_projectPath, m_projectDirty);
}

void TriangleWindow::clearProjectDirty()
{
    if (!m_projectDirty)
        return;
    m_projectDirty = false;
    emit projectStateChanged(m_projectPath, m_projectDirty);
}

void TriangleWindow::setProjectPath(const QString &path)
{
    m_projectPath = path;
    m_projectDirty = false;
    emit projectStateChanged(m_projectPath, m_projectDirty);
}

ProjectData TriangleWindow::collectProjectData() const
{
    if (m_renderer)
        return m_renderer->collectProjectData();
    ProjectData data;
    ProjectLayerData layer;
    layer.name = "Camada 1";
    layer.visible = true;
    data.layers.push_back(std::move(layer));
    data.layerCount = 1;
    data.activeLayer = 0;
    data.nextLayerId = 2;
    data.splatSeed = 0x9E3779B9u;
    return data;
}

bool TriangleWindow::applyProjectData(const ProjectData &data, const ProjectSettings &settings)
{
    if (!m_renderer)
        return false;
    // Defensive range checks (main.cpp validates the JSON thoroughly; the
    // codec already validated layers/active/splat finiteness).
    if (settings.tool < 0 || settings.tool > int(Tool::Erase) || settings.renderMode < 0 ||
        settings.renderMode > int(RenderMode::Unlit) || settings.tip < 0 ||
        settings.tip > int(sdf::BrushTip::Sphere) || settings.glueKind < 0 ||
        settings.glueKind > int(GlueKind::Film))
        return false;

    m_applyingProject = true;
    // Swap layers first (renderer cancels its own transient stroke state and
    // validates into a temporary, so a failure leaves the scene untouched).
    const bool ok = m_renderer->applyProjectData(data);
    if (ok) {
        // Cancel window-side transient stroke/drag state before the swap is
        // rendered, so no stale stroke can emit into the new active layer.
        m_drawing = false;
        m_modifierStroke = false;
        m_draggingCursor = false;
        m_panning = false;
        m_trackball = false;
        m_trackMoved = false;
        m_gizmoElem = 0;
        m_gizmoMoved = false;
        m_haveLast = false;

        // Camera: quat is (scalar, x, y, z); setRotation normalizes, but guard
        // the degenerate zero quaternion here as well.
        QQuaternion q(settings.quat[0], settings.quat[1], settings.quat[2], settings.quat[3]);
        if (q.lengthSquared() > 1e-12f)
            setRotation(q.normalized());
        setCamDist(settings.camDist);
        setPan(QVector3D(settings.pan[0], settings.pan[1], settings.pan[2]));
        setCursorModel(QVector3D(settings.cursor[0], settings.cursor[1], settings.cursor[2]));
        setSphereVisible(settings.sphereVisible);

        setTool(Tool(settings.tool));
        setGlueKind(GlueKind(settings.glueKind));

        // Brush: alpha first (setBrushColor combines with m_brushAlpha).
        setBrushAlpha(settings.colorA);
        setBrushColor(QColor(settings.colorR, settings.colorG, settings.colorB));
        setBrushRadius(settings.brushRadius);
        setBrushHardness(settings.hardness);
        setBrushDepth(settings.brushDepth);
        setBrushTip(sdf::BrushTip(settings.tip));

        setSplatDensity(settings.density);
        setSplatFill(settings.fill);
        setSplatFlow(settings.flow);
        setSplatRelief(settings.relief);
        setSplatGlueStrength(settings.glueStrength);
        setSplatDilution(settings.dilution);

        setFlattenStrength(settings.flattenStrength);
        setSmoothStrength(settings.smoothStrength);
        setSmoothFill(settings.smoothFill);
        setEraseStrength(settings.eraseStrength);
        setEraseDepth(settings.eraseDepth);

        setRenderMode(RenderMode(settings.renderMode));
        setOverlay(settings.overlayOn);
        setOverlayColor(QColor::fromRgbF(settings.overlayColor[0], settings.overlayColor[1],
                                         settings.overlayColor[2]));
        setOverlayAlpha(settings.overlayAlpha);
        setBackgroundWhite(settings.bgWhite);

        emit layersChanged();
    }
    m_applyingProject = false;
    requestRepaint();
    return ok;
}

void TriangleWindow::setBrushColor(const QColor &c)
{
    // Palette buttons provide RGB; combine with the current alpha slider value.
    m_brushColor = QColor(c.red(), c.green(), c.blue(), m_brushAlpha);
    if (m_renderer)
        m_renderer->setObjectColor(m_brushColor);
    emit brushColorChanged(m_brushColor);
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setBrushAlpha(int a)
{
    m_brushAlpha = qBound(0, a, 255);
    m_brushColor.setAlpha(m_brushAlpha);
    if (m_renderer)
        m_renderer->setObjectColor(m_brushColor);
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setBrushHardness(float h)
{
    m_brushHardness = qBound(0.0f, h, 1.0f);
    if (m_renderer)
        m_renderer->setBrushHardness(m_brushHardness);
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setBrushRadius(int r)
{
    m_brushRadius = r;
    if (m_renderer)
        m_renderer->setBrushWidth(2.0f * r * float(devicePixelRatio()));
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setBrushDepth(int d)
{
    m_brushDepth = qBound(0, d, 100);
    if (m_renderer)
        m_renderer->setBrushDepth(m_brushDepth);
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setBrushTip(sdf::BrushTip t)
{
    m_brushTip = t;
    if (m_renderer)
        m_renderer->setBrushTip(m_brushTip);
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setSplatDensity(float d)
{
    m_splatDensity = std::max(0.0f, std::min(1.0f, d));
    if (m_renderer)
        m_renderer->setSplatDensity(m_splatDensity);
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setSplatFill(float f)
{
    m_splatFill = std::max(splatcfg::kFillMin, std::min(splatcfg::kFillMax, f));
    if (m_renderer)
        m_renderer->setSplatFill(m_splatFill);
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setSplatFlow(float f)
{
    m_splatFlow = std::max(0.0f, std::min(1.0f, f));
    if (m_renderer)
        m_renderer->setSplatFlow(m_splatFlow);
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setSplatRelief(float r)
{
    m_splatRelief = std::max(0.0f, std::min(splatcfg::kReliefMax, r));
    if (m_renderer)
        m_renderer->setSplatRelief(m_splatRelief);
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setSplatGlueStrength(float s)
{
    m_splatGlueStrength = std::max(0.1f, s);
    if (m_renderer)
        m_renderer->setSplatGlueStrength(m_splatGlueStrength);
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setSplatDilution(float d)
{
    m_splatDilution = std::max(0.0f, d);
    if (m_renderer)
        m_renderer->setSplatDilution(m_splatDilution);
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::clearCanvas()
{
    if (m_renderer)
        m_renderer->clearAll();
    emit layersChanged();
    markProjectDirty();
    requestRepaint();
}

int TriangleWindow::layerCount() const
{
    return m_renderer ? int(m_renderer->layerCount()) : 1;
}

QString TriangleWindow::layerName(int index) const
{
    if (m_renderer && index >= 0 && size_t(index) < m_renderer->layerCount())
        return QString::fromStdString(m_renderer->layerName(size_t(index)));
    return QStringLiteral("Camada 1");
}

bool TriangleWindow::layerVisible(int index) const
{
    if (m_renderer && index >= 0 && size_t(index) < m_renderer->layerCount())
        return m_renderer->layerVisible(size_t(index));
    return true;
}

bool TriangleWindow::layerHit(int index) const
{
    if (m_renderer && index >= 0 && size_t(index) < m_renderer->layerCount())
        return m_renderer->layerHit(size_t(index));
    return true;
}

int TriangleWindow::activeLayerIndex() const
{
    return m_renderer ? int(m_renderer->activeLayerIndex()) : 0;
}

void TriangleWindow::addLayer()
{
    if (!m_renderer)
        return;
    m_renderer->addLayer();
    emit layersChanged();
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::removeLayer(int index)
{
    if (!m_renderer || index < 0)
        return;
    if (m_renderer->removeLayer(size_t(index))) {
        emit layersChanged();
        markProjectDirty();
        requestRepaint();
    }
}

void TriangleWindow::moveLayer(int from, int to)
{
    if (!m_renderer || from < 0 || to < 0)
        return;
    if (m_renderer->moveLayer(size_t(from), size_t(to))) {
        emit layersChanged();
        markProjectDirty();
        requestRepaint();
    }
}

void TriangleWindow::renameLayer(int index, const QString &name)
{
    if (!m_renderer || index < 0)
        return;
    if (m_renderer->renameLayer(size_t(index), name.toStdString())) {
        emit layersChanged();
        markProjectDirty();
        requestRepaint();
    }
}

void TriangleWindow::setLayerVisible(int index, bool visible)
{
    if (!m_renderer || index < 0)
        return;
    if (m_renderer->setLayerVisible(size_t(index), visible)) {
        emit layersChanged();
        markProjectDirty();
        requestRepaint();
    }
}

void TriangleWindow::setLayerHit(int index, bool hit)
{
    if (!m_renderer || index < 0)
        return;
    if (m_renderer->setLayerHit(size_t(index), hit)) {
        emit layersChanged();
        markProjectDirty();
        requestRepaint();
    }
}

void TriangleWindow::setActiveLayer(int index)
{
    if (!m_renderer || index < 0)
        return;
    if (m_renderer->setActiveLayer(size_t(index))) {
        emit layersChanged();
        markProjectDirty();
        requestRepaint();
    }
}

void TriangleWindow::setTool(Tool t)
{
    m_tool = t;
    // A mid-drag switch aborts the modifier stroke (and its painted region)
    // instead of leaving canvas content the release could mis-commit.
    if (m_modifierStroke && m_renderer)
        m_renderer->cancelModifierStroke();
    m_modifierStroke = false;
    // A tool switch mid-drag must never leave a transient drag stuck; clear the
    // flags so rotating/panning/cursor-drag do not continue.
    m_trackball = false;
    m_trackMoved = false;
    m_panning = false;
    m_draggingCursor = false;
    m_gizmoElem = 0;
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setFlattenStrength(float s)
{
    m_flattenStrength = std::max(0.0f, std::min(1.0f, s));
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setSmoothStrength(float s)
{
    m_smoothStrength = std::max(0.0f, std::min(1.0f, s));
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setSmoothFill(float f)
{
    m_smoothFill = std::max(0.0f, std::min(1.0f, f));
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setEraseStrength(float s)
{
    m_eraseStrength = std::max(0.0f, std::min(1.0f, s));
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setEraseDepth(float d)
{
    m_eraseDepth = std::max(0.0f, std::min(1.0f, d));
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setGlueKind(GlueKind kind)
{
    m_glueKind = kind;
    m_glueMode = kind != GlueKind::NoGlue;
    if (m_renderer)
        m_renderer->setGlueFilm(kind == GlueKind::Film);
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setGlueMode(bool on)
{
    setGlueKind(on ? GlueKind::Classic : GlueKind::NoGlue);
}

QVector3D TriangleWindow::cursorWorld() const
{
    return modelMatrix().map(m_cursorModel);
}

float TriangleWindow::cursorDepth() const
{
    return m_camDist - cursorWorld().z();
}

bool TriangleWindow::cursorPress(const QPointF &devicePx)
{
    const QSize sz = swapChainImageSize();
    if (sz.isEmpty())
        return false;

    // Pick the cursor handle (within ~10 px): start dragging it.
    const QVector3D w = cursorWorld();
    QPointF sp;
    if (worldToScreen(w, sz, m_camDist, sp)) {
        const float dx = float(sp.x() - devicePx.x());
        const float dy = float(sp.y() - devicePx.y());
        if (dx * dx + dy * dy <= 10.0f * 10.0f) {
            m_draggingCursor = true;
            m_dragCursorDepth = m_camDist - w.z();
            return true;
        }
    }
    return false;
}

void TriangleWindow::placeCursorWorld(const QVector3D &world)
{
    // With model = T(pan)·rot·T(-cursor) the cursor maps to world `pan`, so:
    // set pan = world and pick the model-space cursor that keeps the current
    // geometry fixed (model_new·p == model_old·p for every p).
    const QVector3D c = modelMatrix().inverted().map(world);
    m_cursorModel = c;
    m_pan = world;
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::cursorMove(const QPointF &devicePx)
{
    const QSize sz = swapChainImageSize();
    if (sz.isEmpty())
        return;
    // Move within the screen-parallel plane at the cursor's current depth.
    const QVector3D w = screenToWorld(devicePx, m_dragCursorDepth, sz, m_camDist);
    placeCursorWorld(w);
}

void TriangleWindow::resetCursorToPivot()
{
    // Put the cursor (orbit center) at the world image of the model origin,
    // keeping the current scene in place.
    placeCursorWorld(modelMatrix().map(QVector3D()));
}

void TriangleWindow::setRenderMode(RenderMode m)
{
    if (m_renderer)
        m_renderer->setRenderMode(m);
    markProjectDirty();
    requestRepaint();
}

RenderMode TriangleWindow::renderMode() const
{
    return m_renderer ? m_renderer->renderMode() : RenderMode::Splat;
}

void TriangleWindow::setOverlay(bool on)
{
    if (m_renderer)
        m_renderer->setOverlay(on);
    markProjectDirty();
    requestRepaint();
}

bool TriangleWindow::overlayOn() const
{
    return m_renderer ? m_renderer->overlayOn() : false;
}

void TriangleWindow::setOverlayColor(const QColor &c)
{
    if (m_renderer)
        m_renderer->setOverlayColor(c);
    markProjectDirty();
    requestRepaint();
}

QVector3D TriangleWindow::overlayColor() const
{
    return m_renderer ? m_renderer->overlayColor() : QVector3D(1.0f, 1.0f, 1.0f);
}

void TriangleWindow::setOverlayAlpha(float a)
{
    if (m_renderer)
        m_renderer->setOverlayAlpha(a);
    markProjectDirty();
    requestRepaint();
}

float TriangleWindow::overlayAlpha() const
{
    return m_renderer ? m_renderer->overlayAlpha() : 0.5f;
}

void TriangleWindow::setBackgroundWhite(bool w)
{
    m_bgWhite = w;
    if (m_renderer)
        m_renderer->setBackgroundWhite(m_bgWhite);
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setCamDist(float d)
{
    if (!(d > 0.0f) || !std::isfinite(d))
        return;
    m_camDist = d;
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setPan(const QVector3D &p)
{
    m_pan = p;
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setCursorModel(const QVector3D &c)
{
    m_cursorModel = c;
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setSphereVisible(bool v)
{
    m_sphereVisible = v;
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::setRotation(const QQuaternion &q)
{
    m_rotation = q;
    m_rotation.normalize();
    emit rotationChanged();
    markProjectDirty();
    requestRepaint();
}

QMatrix4x4 TriangleWindow::modelMatrix() const
{
    // Orbit about the 3D cursor: the view rotates around the cursor point.
    return makeModelMatrix(m_rotation, m_cursorModel, m_pan);
}

QQuaternion TriangleWindow::viewRotation() const
{
    return m_rotation;
}

float TriangleWindow::frameOffsetLen() const
{
    return m_pan.length();
}

toolintent::PaintIntent TriangleWindow::snapshotPaintIntent() const
{
    toolintent::PaintIntent in;
    in.sizePx = m_brushRadius;
    in.depthPx = m_brushDepth;
    in.rgba = toolintent::packRGBA(m_brushColor.red(), m_brushColor.green(), m_brushColor.blue(),
                                   m_brushColor.alpha());
    in.hardness = m_brushHardness;
    in.coverage = m_splatDensity;
    in.grain = m_splatFill;
    in.dabOpacity = m_splatFlow;
    in.relief = m_splatRelief;
    in.glueMode = !m_glueMode        ? toolintent::kGlueLive
                  : m_glueKind == GlueKind::Film ? toolintent::kGlueFilm
                                                 : toolintent::kGlueClassic;
    in.glueReach = m_splatGlueStrength;
    in.dilution = m_splatDilution;
    return in;
}

void TriangleWindow::paintTo(const QPointF &pos)
{
    if (!m_renderer)
        return;

    const QSize sz = swapChainImageSize();
    if (sz.isEmpty())
        return;

    // Screen-space painting: the active quad fills the viewport facing the camera,
    // Screen-space painting: the active quad fills the viewport facing the camera,
    // so device pixels map linearly to canvas pixels (origin top-left).
    Canvas &canvas = m_renderer->canvas();
    const int cw = canvas.width();
    const int ch = canvas.height();
    if (cw <= 0 || ch <= 0)
        return;

    const float dpr = static_cast<float>(devicePixelRatio());
    const float px = static_cast<float>(pos.x()) * dpr;
    const float py = static_cast<float>(pos.y()) * dpr;

    // Brush radius in device pixels (canvas is sized in device pixels). For the
    // splat path the stroke plane is armed at the cursor depth, so paintDepth ==
    // cursorDepth and (paintDepth / m_camDist) ~= 1: the 2D preview stays a constant
    // screen size while the emitted splats' WORLD size scales as 1/zoom.
    // Modifier strokes bypass the Glue paintDepth ratio entirely: screen-constant
    // radius frozen at press (brushRadius * dpr), hard translucent-blue disks in
    // flat/max compositing so the fill stays uniform under overlap.
    const bool modifier = m_modifierStroke;
    const float paintDepth = m_renderer->paintDepth();
    // During a glue stroke the preview stamps at the PRESS-FROZEN Size (and
    // color/hardness), matching the intent the commit will execute; mid-drag
    // slider changes apply from the next stroke.
    const int frozenSizePx = m_paintFrozen ? m_paintIntent.sizePx : m_brushRadius;
    const int radiusPx =
        modifier ? qMax(1, m_modBrushRadiusPx)
                 : qMax(1, static_cast<int>(static_cast<float>(frozenSizePx) * dpr *
                                                (paintDepth / m_camDist) +
                                            0.5f));
    const QColor stampColor =
        modifier ? QColor(35, 95, 255, 128)
                 : (m_paintFrozen ? QColor::fromRgba(m_paintIntent.rgba) : m_brushColor);
    const float stampHardness = modifier ? 1.0f
                                         : (m_paintFrozen ? m_paintIntent.hardness
                                                          : m_brushHardness);
    const sdf::BrushTip stampTip = modifier ? sdf::BrushTip::Circle : m_brushTip;

    int ix = static_cast<int>(px / static_cast<float>(sz.width()) * cw);
    int iy = static_cast<int>(py / static_cast<float>(sz.height()) * ch);
    ix = qBound(0, ix, cw - 1);
    iy = qBound(0, iy, ch - 1);
    const QPointF cur(static_cast<qreal>(ix), static_cast<qreal>(iy));

    if (!m_haveLast) {
        canvas.stamp(ix, iy, radiusPx, stampColor, stampHardness, stampTip, modifier);
        m_lastPixel = cur;
        m_haveLast = true;
        return;
    }

    const float step = qMax(1.0f, static_cast<float>(radiusPx) * 0.25f);
    const QPointF d = cur - m_lastPixel;
    const float dist = std::sqrt(static_cast<float>(d.x() * d.x() + d.y() * d.y()));
    const int steps = static_cast<int>(dist / step);
    if (steps <= 0) {
        canvas.stamp(ix, iy, radiusPx, stampColor, stampHardness, stampTip, modifier);
    } else {
        for (int i = 1; i <= steps; ++i) {
            const float f = static_cast<float>(i) / static_cast<float>(steps);
            const QPointF p = m_lastPixel + d * f;
            canvas.stamp(static_cast<int>(p.x()), static_cast<int>(p.y()), radiusPx, stampColor,
                         stampHardness, stampTip, modifier);
        }
    }
    m_lastPixel = cur;
}

void TriangleWindow::splatStamp(const QPointF &devicePx)
{
    if (!m_renderer)
        return;
    const QSize sz = swapChainImageSize();
    if (sz.isEmpty())
        return;

    // Synthetic square footprint (device px): a filled disk of radius r, signed
    // distance <= 0 inside. The radius follows the manual brush size, scaled by
    // the cursor depth so the splat size tracks the brush at arm's length.
    // The stamp executes the press-frozen intent (mid-drag slider changes
    // apply from the next stroke).
    const toolintent::PaintIntent intent =
        m_paintFrozen ? m_paintIntent : snapshotPaintIntent();
    const float dpr = static_cast<float>(devicePixelRatio());
    const float centerDepth = std::max(0.05f, cursorDepth());
    const int r = qMax(
        1, static_cast<int>(static_cast<float>(intent.sizePx) * dpr *
                                (centerDepth / m_camDist) +
                            0.5f));
    const int rw = 2 * r + 1;
    const int rh = 2 * r + 1;
    std::vector<float> edt(size_t(rw) * size_t(rh));
    const float cx = float(r), cy = float(r);
    for (int y = 0; y < rh; ++y) {
        for (int x = 0; x < rw; ++x) {
            const float dx = float(x) - cx;
            const float dy = float(y) - cy;
            edt[size_t(y) * size_t(rw) + x] = std::sqrt(dx * dx + dy * dy) - float(r);
        }
    }

    if (m_glueMode) {
        m_renderer->emitAddMassCloud(edt, rw, rh, centerDepth, sz, m_camDist, devicePx,
                                     intent, m_renderer->nextSplatSeed());
    } else {
        m_renderer->emitSplatCloud(edt, rw, rh, centerDepth, sz, m_camDist, devicePx,
                                   intent, m_renderer->nextSplatSeed());
    }
    // Coarse dirty marking: a stamp may emit zero splats at the cap, but
    // flagging dirty here keeps every emission path covered.
    markProjectDirty();
}

void TriangleWindow::rotateBy(const QPointF &delta)
{
    // Incremental arcball: yaw about world Y, then pitch about the camera's
    // current local right axis. No clamp, so the view can go over the poles.
    const float k = 0.5f; // degrees per pixel
    const float dx = static_cast<float>(delta.x()) * k;
    const float dy = static_cast<float>(delta.y()) * k;

    m_rotation = QQuaternion::fromAxisAndAngle(QVector3D(0.0f, 1.0f, 0.0f), dx) * m_rotation;
    const QVector3D right = m_rotation.rotatedVector(QVector3D(1.0f, 0.0f, 0.0f));
    m_rotation = QQuaternion::fromAxisAndAngle(right, dy) * m_rotation;
    m_rotation.normalize();

    emit rotationChanged();
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::panBy(const QPointF &deltaDevicePx)
{
    const float wpp = worldPerPx(m_camDist, swapChainImageSize().height());
    m_pan.setX(m_pan.x() + static_cast<float>(deltaDevicePx.x()) * wpp);
    m_pan.setY(m_pan.y() - static_cast<float>(deltaDevicePx.y()) * wpp); // Y-down -> invert
    markProjectDirty();
    requestRepaint();
}

// Shortest-arc world-space quaternion rotating unit vector `a` onto unit vector `b`.

bool TriangleWindow::spherePick(const QPointF &devicePx, QVector3D &u) const
{
    const QSize sz = swapChainImageSize();
    if (sz.isEmpty())
        return false;
    // The picked radius is sphereRadius() itself (already camDist-scaled and
    // safety-clamped); the no-renderer fallback uses the same formula with the
    // pivot assumed at the origin (camera-to-pivot distance == camDist).
    const float R = m_renderer ? m_renderer->sphereRadius()
                               : trackballRadiusWorld(m_camDist, std::fabs(m_camDist));
    const QVector3D C = cursorWorld();
    const QVector3D camWorld(0.0f, 0.0f, m_camDist);

    // Ray from the fixed camera through the cursor pixel.
    const QVector3D pw = screenToWorld(devicePx, m_camDist, sz, m_camDist);
    QVector3D rd = pw - camWorld;
    if (rd.lengthSquared() < 1e-12f)
        return false;
    rd.normalize();

    // Intersect the fixed sphere; front hit, else closest point on the ray.
    const QVector3D oc = camWorld - C;
    const float b = QVector3D::dotProduct(oc, rd);
    const float c = QVector3D::dotProduct(oc, oc) - R * R;
    const float disc = b * b - c;
    QVector3D P;
    if (disc >= 0.0f) {
        const float sq = std::sqrt(disc);
        float t = -b - sq;
        if (t < 0.0f)
            t = -b + sq;
        if (t < 0.0f)
            return false;
        P = camWorld + rd * t;
    } else {
        // Outside the silhouette: closest point on the ray to the center.
        const float tca = QVector3D::dotProduct(C - camWorld, rd);
        P = camWorld + rd * tca;
    }

    u = P - C;
    if (u.lengthSquared() < 1e-12f)
        return false;
    u.normalize();
    return true;
}

void TriangleWindow::trackballTo(const QPointF &devicePx)
{
    QVector3D u;
    if (!spherePick(devicePx, u))
        return;
    // Incremental trackball: shortest-arc rotation from the previous grab (m_trackU)
    // to the current cursor direction, pre-multiplied (same convention as rotateBy).
    QVector3D axis = QVector3D::crossProduct(m_trackU, u);
    float d = QVector3D::dotProduct(m_trackU, u);
    float ang = std::atan2(axis.length(), d); // [0, pi] shortest-arc angle
    // Clamp the per-step angle so a single move can never flip/invert the world
    // (e.g. a grazing pick that lands on the opposite shell). Normal drags are
    // far below this, so the grabbed point still tracks the cursor smoothly.
    const float kMaxStep = 30.0f * kDeg2Rad;
    if (ang > kMaxStep) {
        if (axis.lengthSquared() < 1e-12f) {
            // Opposite with no usable axis: pick any perpendicular.
            axis = std::fabs(m_trackU.x()) < 0.9f ? QVector3D(1.0f, 0.0f, 0.0f)
                                                  : QVector3D(0.0f, 1.0f, 0.0f);
            axis = QVector3D::crossProduct(m_trackU, axis);
        }
        axis.normalize();
        m_rotation = QQuaternion::fromAxisAndAngle(axis, kMaxStep / kDeg2Rad) * m_rotation;
    } else if (ang > 1e-5f) {
        axis.normalize();
        m_rotation = QQuaternion::fromAxisAndAngle(axis, ang / kDeg2Rad) * m_rotation;
    } else {
        m_trackU = u;
        return;
    }
    m_rotation.normalize();
    m_trackU = u;
    emit rotationChanged();
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::toggleSphere()
{
    m_sphereVisible = !m_sphereVisible;
    markProjectDirty();
    requestRepaint();
}

int TriangleWindow::gizmoPick(const QPointF &dpx) const
{
    const QSize sz = swapChainImageSize();
    if (sz.isEmpty())
        return 0;
    const float gx = static_cast<float>(sz.width()) - kGizmoOff;
    const float gy = kGizmoOff;
    const QVector3D dirs[3] = {
        QVector3D(1.0f, 0.0f, 0.0f),
        QVector3D(0.0f, 1.0f, 0.0f),
        QVector3D(0.0f, 0.0f, 1.0f),
    };
    QPointF tip[3];
    for (int i = 0; i < 3; ++i) {
        const QVector3D v = viewRotation().rotatedVector(dirs[i]);
        tip[i] = QPointF(gx + v.x() * kGizmoLen, gy - v.y() * kGizmoLen);
    }

    // Handles (tips) first, then the center, then the axis lines.
    for (int i = 0; i < 3; ++i) {
        const float dx = static_cast<float>(dpx.x() - tip[i].x());
        const float dy = static_cast<float>(dpx.y() - tip[i].y());
        if (dx * dx + dy * dy <= (kGizmoHandleR + 4.0f) * (kGizmoHandleR + 4.0f))
            return 2 + i;
    }
    {
        const float dx = static_cast<float>(dpx.x() - gx);
        const float dy = static_cast<float>(dpx.y() - gy);
        if (dx * dx + dy * dy <= (kGizmoCenterR + 4.0f) * (kGizmoCenterR + 4.0f))
            return 1;
    }
    for (int i = 0; i < 3; ++i) {
        const QPointF a(gx, gy);
        const QPointF b = tip[i];
        const QPointF ab = b - a;
        const float len2 = static_cast<float>(ab.x() * ab.x() + ab.y() * ab.y());
        float t = 0.0f;
        if (len2 > 1e-6f) {
            const QPointF da = dpx - a;
            t = static_cast<float>(da.x() * ab.x() + da.y() * ab.y()) / len2;
        }
        t = qBound(0.0f, t, 1.0f);
        const QPointF proj = a + ab * t;
        const float dx = static_cast<float>(dpx.x() - proj.x());
        const float dy = static_cast<float>(dpx.y() - proj.y());
        if (dx * dx + dy * dy <= (kGizmoLineHalf + 3.0f) * (kGizmoLineHalf + 3.0f))
            return 2 + i;
    }
    return 0;
}

void TriangleWindow::rotateAxis(int axis, float angleDeg)
{
    const QVector3D ax = axis == 0 ? QVector3D(1.0f, 0.0f, 0.0f)
                        : axis == 1 ? QVector3D(0.0f, 1.0f, 0.0f)
                                    : QVector3D(0.0f, 0.0f, 1.0f);
    m_rotation = QQuaternion::fromAxisAndAngle(ax, angleDeg) * m_rotation;
    m_rotation.normalize();
    emit rotationChanged();
    markProjectDirty();
    requestRepaint();
}

void TriangleWindow::snapToAxis(int axis)
{
    QQuaternion q;
    if (axis == 0)
        q = QQuaternion::fromAxisAndAngle(QVector3D(0.0f, 1.0f, 0.0f), 90.0f);
    else if (axis == 1)
        q = QQuaternion::fromAxisAndAngle(QVector3D(1.0f, 0.0f, 0.0f), -90.0f);
    else
        q = QQuaternion(); // identity: front view (camera on +Z)
    setRotation(q);
}

bool TriangleWindow::event(QEvent *event)
{
    // Zoom / dolly: the wheel moves the camera along +Z (m_camDist). Splats keep a
    // fixed WORLD size, so approaching makes them project larger (perspective) — the
    // brush stays a constant screen size while its real (world) size scales as 1/zoom.
    if (event->type() == QEvent::Wheel) {
        // Do not change the scale mid-gesture (painting, trackball, pan, cursor drag).
        if (m_drawing || m_trackball || m_panning || m_draggingCursor)
            return true;

        auto *we = static_cast<QWheelEvent *>(event);
        int dy = we->angleDelta().y();
        if (dy == 0)
            dy = we->pixelDelta().y(); // fallback for trackpads without angle deltas
        if (dy == 0)
            return true;

        // Scene-relative clamp: never enter the mass, never fly arbitrarily far.
        const float R = m_renderer ? m_renderer->sceneRadius() : 0.0f;
        const float Rsafe = std::max(R, 0.5f);
        const float camMin = std::max(0.2f, Rsafe * 1.1f + 0.2f);
        const float camMax = Rsafe * 8.0f + 2.0f;

        // Multiplicative step (~1.1x per 120-unit notch). dy > 0 (wheel up) zooms IN.
        const float f = std::pow(1.1f, float(dy) / 120.0f);
        m_camDist = std::max(camMin, std::min(camMax, m_camDist / f));
        markProjectDirty();

        requestRepaint();
        return true;
    }

    return QVulkanWindow::event(event);
}

void TriangleWindow::mousePressEvent(QMouseEvent *event)
{
    m_lastCursorPx = event->position() * static_cast<qreal>(devicePixelRatio());
    m_haveCursor = true;
    if (event->button() == Qt::LeftButton) {
        // Gizmo interaction (top-right corner): drag center = free orbit,
        // drag an axis/handle = rotate about that axis, click handle = snap.
        const int elem = gizmoPick(event->position() * static_cast<qreal>(devicePixelRatio()));
        if (elem != 0) {
            m_gizmoElem = elem;
            m_gizmoMoved = false;
            m_gizmoStart = event->position();
            m_lastPos = event->position();
            m_gizmoHover = elem;
            if (m_renderer)
                m_renderer->clearHover();
            requestRepaint();
            return;
        }
        const QPointF devicePx = event->position() * static_cast<qreal>(devicePixelRatio());
        // Near the cursor handle: drag it. Otherwise start a stroke on the
        // camera-facing plane through the cursor.
        if (cursorPress(devicePx))
            return;
        // Splat-like stroke starting: auto-show the active layer so a hidden layer
        // becomes visible as it is painted (before the first stamp / beginSplatGlue).
        if (isSplatLikeTool() && m_renderer && m_renderer->ensureActiveVisible()) {
            emit layersChanged();
            markProjectDirty();
            requestRepaint();
        }
        if ((m_tool == Tool::Flatten || m_tool == Tool::Smooth || m_tool == Tool::Erase) &&
            m_renderer) {
            // Two-phase modifier stroke (same shape as Glue): freeze the tool
            // parameters + screen-constant brush radius at press, then paint
            // the region on the Canvas (translucent blue, flat/max fill) during
            // the drag. NOTHING is mutated until the deferred commit on release.
            m_modifierStroke = true;
            m_modTool = m_tool;
            m_paintFrozen = false;
            // Freeze the modifier intent at press (executor derives the
            // device-px feather from the logical Size itself).
            m_modIntent.kind = m_tool == Tool::Flatten  ? toolintent::Kind::Flatten
                               : m_tool == Tool::Smooth ? toolintent::Kind::Smooth
                                                        : toolintent::Kind::Erase;
            m_modIntent.sizePx = m_brushRadius;
            m_modIntent.strength = m_tool == Tool::Flatten  ? m_flattenStrength
                                   : m_tool == Tool::Smooth ? m_smoothStrength
                                                            : m_eraseStrength;
            m_modIntent.depth = m_eraseDepth; // Erase carve band (not brush Depth)
            m_modIntent.fill = m_smoothFill;
            const float dpr = static_cast<float>(devicePixelRatio());
            m_modBrushRadiusPx =
                qMax(1, static_cast<int>(static_cast<float>(m_brushRadius) * dpr + 0.5f));
            m_renderer->clearStrokePlane();
            m_renderer->beginModifierStroke(m_modIntent);
            m_haveLast = false;
            m_lastPos = event->position();
            m_lastSplatPx = devicePx;
            paintTo(event->position());
            requestRepaint();
            return;
        }
        m_drawing = true;
        // Freeze the paint intent at press: the whole stroke (preview stamps,
        // live stamps, deferred glue commit) executes exactly this snapshot.
        m_paintIntent = snapshotPaintIntent();
        m_paintFrozen = true;
        m_haveLast = false;
        m_lastPos = event->position();
        if (m_renderer) {
            if (m_glueMode) {
                // Glue mode: defers to ONE commit on release; sets the stroke plane at
                // cursor depth so the 2D preview (paintDepth) matches the size of emitted
                // splats (cursorDepth).
                const QVector3D n = modelMatrix().inverted().mapVector(QVector3D(0.0f, 0.0f, 1.0f));
                const QVector3D p0 = cursorWorld();
                m_renderer->setStrokePlane(p0, p0, p0, n, QVector3D::dotProduct(p0, n), cursorDepth());
                m_renderer->setPlaneUser(false);
                m_renderer->captureAnchor();
                m_renderer->clearHover();
                // Freezes the pre-stroke set + hover plane, then paints the 2D preview
                // on the canvas (committed on release).
                m_renderer->updateGlueHover(devicePx); // refresh plane ao pressionar
                m_renderer->beginSplatGlue(m_paintIntent);
                m_lastSplatPx = devicePx;
                paintTo(event->position());
            } else {
                // No glue: live emission in 3D, no stroke plane nor canvas.
                m_renderer->clearStrokePlane();
                m_renderer->captureAnchor();
                m_renderer->clearHover();
                m_lastSplatPx = devicePx;
                splatStamp(devicePx);
            }
        }
        requestRepaint();
        return;
    }
    if (event->button() == Qt::RightButton) {
        // Pan (shift+right-drag) or trackball (plain right-drag). The trackball
        // grabs the sphere point under the cursor and spins the world about the
        // pivot; it works with or without the sphere visible.
        if (event->modifiers() & Qt::ShiftModifier) {
            m_panning = true;
        } else {
            // Arm the trackball: grab the sphere point under the cursor, but do NOT
            // rotate yet. Rotation starts only once the cursor moves past the drag
            // threshold (see mouseMoveEvent), so a bare click leaves the world as-is.
            const QPointF dpx = event->position() * static_cast<qreal>(devicePixelRatio());
            m_trackMoved = false;
            m_trackStartPx = dpx;
            if (spherePick(dpx, m_trackU))
                m_trackball = true;
        }
        m_lastPos = event->position();
        if (m_renderer)
            m_renderer->clearHover();
    }
    requestRepaint();
}

void TriangleWindow::mouseMoveEvent(QMouseEvent *event)
{
    m_lastCursorPx = event->position() * static_cast<qreal>(devicePixelRatio());
    m_haveCursor = true;
    if (m_gizmoElem != 0) {
        const QPointF delta = event->position() - m_lastPos;
        if ((event->position() - m_gizmoStart).manhattanLength() > 4)
            m_gizmoMoved = true;
        if (m_gizmoElem == 1)
            rotateBy(delta); // free orbit from the center
        else
            rotateAxis(m_gizmoElem - 2, static_cast<float>(delta.x()) * 0.5f);
        m_lastPos = event->position();
    } else if (m_modifierStroke && m_renderer) {
        // Two-phase modifier drag: only paint the region on the Canvas
        // (blue fill + outline). The single application happens on release.
        paintTo(event->position());
        requestRepaint();
    } else if (m_drawing) {
        if (m_glueMode) {
            // Deferred: rasterizes the 2D preview on the canvas (committed on release).
            paintTo(event->position());
        } else {
            // No glue: live emission in 3D. Interpolates between the last stamp and
            // the cursor (step ~ quarter of the brush radius) and stamps a cloud at each.
            const float dpr = static_cast<float>(devicePixelRatio());
            const QPointF devicePx = event->position() * static_cast<qreal>(dpr);
            const float centerDepth = std::max(0.05f, cursorDepth());
            const int frozenSizePx = m_paintFrozen ? m_paintIntent.sizePx : m_brushRadius;
            const int r = qMax(
                1, static_cast<int>(static_cast<float>(frozenSizePx) * dpr *
                                        (centerDepth / m_camDist) +
                                    0.5f));
            const float step = qMax(1.0f, static_cast<float>(r) * 0.25f);
            const QPointF d = devicePx - m_lastSplatPx;
            const float dist = std::sqrt(static_cast<float>(d.x() * d.x() + d.y() * d.y()));
            const int steps = static_cast<int>(dist / step);
            if (steps <= 0) {
                splatStamp(devicePx);
            } else {
                for (int i = 1; i <= steps; ++i) {
                    const float f = static_cast<float>(i) / static_cast<float>(steps);
                    splatStamp(m_lastSplatPx + d * f);
                }
            }
            m_lastSplatPx = devicePx;
        }
        requestRepaint();
    } else if (m_draggingCursor) {
        cursorMove(event->position() * static_cast<qreal>(devicePixelRatio()));
    } else if (m_panning) {
        panBy((event->position() - m_lastPos) * static_cast<qreal>(devicePixelRatio()));
        m_lastPos = event->position();
    } else if (m_trackball) {
        // Only start rotating once the cursor has moved past a small threshold, so a
        // click that doesn't drag leaves the world exactly as it was.
        const QPointF dpx = event->position() * static_cast<qreal>(devicePixelRatio());
        if (!m_trackMoved) {
            const QPointF d = dpx - m_trackStartPx;
            if (d.x() * d.x() + d.y() * d.y() < 16.0f) // < 4 px: still a click
                return;
            m_trackMoved = true;
        }
        trackballTo(dpx);
        m_lastPos = event->position();
    } else {
        // Only the orientation gizmo highlights; keep the brush preview following
        // the mouse and, for SplatGlue, recompute the snap plane under the cursor.
        const int h = gizmoPick(event->position() * static_cast<qreal>(devicePixelRatio()));
        if (h != m_gizmoHover) {
            m_gizmoHover = h;
            requestRepaint();
        }
        if (isSplatLikeTool())
            requestRepaint();
        if (m_glueMode && m_renderer && isSplatTool()) {
            m_renderer->updateGlueHover(event->position() * static_cast<qreal>(devicePixelRatio()));
            requestRepaint();
        }
    }
}

void TriangleWindow::mouseReleaseEvent(QMouseEvent *event)
{
    if (event->button() == Qt::LeftButton) {
        if (m_gizmoElem != 0) {
            // A click (no drag) on an axis handle snaps to that view.
            if (!m_gizmoMoved && m_gizmoElem >= 2)
                snapToAxis(m_gizmoElem - 2);
            m_gizmoElem = 0;
            requestRepaint();
            return;
        }
        if (m_modifierStroke) {
            // Two-phase modifier release: queue the painted region for ONE
            // deferred commit on the next frame (same dispatch as Glue). The
            // commit marks the project dirty itself when anything was affected;
            // Erase compaction (eraseFinish) runs inside that commit.
            m_modifierStroke = false;
            m_paintFrozen = false;
            m_haveLast = false;
            if (m_renderer)
                m_renderer->commitModifierStrokeRequest();
            requestRepaint();
            m_draggingCursor = false;
            return;
        }
        m_drawing = false;
        m_paintFrozen = false; // the commit already holds its frozen intent copy
        m_haveLast = false;
        // No glue: splats were already emitted live during the drag; only glue mode
        // needs the deferred commit on the next frame.
        if (m_renderer && m_glueMode) {
            // Defers the whole stroke to a single commit on the next frame. Do not
            // call endSplatGlue() here: it would clear m_glueBase before the commit
            // reads it (the commit clears the base on finish).
            m_renderer->commitStroke(m_glueMode);
            markProjectDirty();
        }
        requestRepaint();
        m_draggingCursor = false;
    } else if (event->button() == Qt::RightButton) {
        m_trackball = false;
        m_trackMoved = false;
        m_panning = false;
    }
    requestRepaint();
}