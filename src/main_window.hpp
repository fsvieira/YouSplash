#pragma once

#include "canvas.hpp"
#include "mask.hpp"
#include "project_io.hpp"
#include "splat_layers.hpp"
#include "tool_intent.hpp"

#include <QColor>
#include <QImage>
#include <QMatrix4x4>
#include <QPointF>
#include <QQuaternion>
#include <QVector>
#include <QVector3D>
#include <QVulkanWindow>
#include <QVulkanWindowRenderer>

#include <array>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <vector>

class TriangleWindow;

// Shading mode pushed to the shaders (params.w): 0 = diffuse with splat color,
// 1 = matcap tinted by the splat color, 2 = matcap without color, 3 = unlit
// (raw albedo, no lighting), 4 = neutral (fixed mid/solar reference shade for
// judging final colour; Light slider has no effect). Values 0..3 are persisted
// as-is in existing projects; Neutral is appended so old files load unchanged
// (a project saved in Neutral is rejected by older builds, strict validation).
enum class RenderMode { Splat, MatCapColor, MatCapNoColor, Unlit, Neutral };

// Legacy transform-gizmo mode (unused after the Select tool was removed; kept so
// the screen-space gizmo geometry helpers stay well-formed).
enum class GizmoMode { Move, Rotate, Scale };

// Glue algorithm selection (Splats tool): NoGlue = live emission per stamp;
// Classic = deferred commit with the variational DepthField (default).
// Film = 2 is DEPRECATED: the film algorithm was removed, and the value is
// retained only so projects persisted with glueKind=2 still load (they are
// normalised to Classic in TriangleWindow::setGlueKind / main.cpp).
enum class GlueKind { NoGlue = 0, Classic = 1, Film = 2 };
Q_DECLARE_METATYPE(GlueKind)

// App-owned project settings serialized as the metadata JSON in a `.yousplash`
// file (see src/project_io.hpp). Plain values so the JSON (de)serialization in
// main.cpp, TriangleWindow::applyProjectData and ContextPanel::applySettings
// share one definition. `quat` is (scalar, x, y, z) matching QQuaternion
// component order; `tool`/`renderMode`/`tip` are the underlying enum values.
struct ProjectSettings {
    float quat[4] = {1.0f, 0.0f, 0.0f, 0.0f}; // (scalar, x, y, z), unit
    float camDist = 3.0f;
    float pan[3] = {0.0f, 0.0f, 0.0f};
    float cursor[3] = {0.0f, 0.0f, 0.0f};
    bool sphereVisible = false;
    int tool = 0; // TriangleWindow::Tool
    int glueKind = int(GlueKind::Classic); // GlueKind; legacy bool glueMode migrates in main.cpp
    int colorR = 255, colorG = 0, colorB = 0, colorA = 255;
    int brushRadius = 8;
    float hardness = 0.7f;
    int brushDepth = splatcfg::kDepthDefault; // Depth 0..100 in Size units (legacy thickness migrates in main.cpp)
    int tip = 0; // sdf::BrushTip
    float density = 0.5f;
    float fill = splatcfg::kFillDefault;
    float flow = splatcfg::kFlowDefault;
    float relief = splatcfg::kReliefDefault;
    float glueStrength = 1.0f;
    float dilution = splatcfg::kDilutionDefault;
    float flattenStrength = 0.5f;
    float smoothStrength = 0.5f;
    float smoothFill = 0.0f;
    float eraseStrength = splatcfg::kEraseStrengthDefault;
    float eraseDepth = splatcfg::kEraseDepthDefault;
    int renderMode = 0; // RenderMode
    float lightStrength = splatcfg::kLightStrengthDefault; // Light slider 0..1 (view setting)
    bool overlayOn = false;
    float overlayColor[3] = {1.0f, 1.0f, 1.0f};
    float overlayAlpha = 0.5f;
    bool bgWhite = true;
};

// Per-frame diagnostics (stamp timing) surfaced by the debug overlay.
struct DebugCounters
{
    float stampMs = 0.0f; // wall-clock ms spent in the SplatGlue commit call
};

// Which deferred commit a pending stroke dispatches to in startNextFrame.
enum class PendingKind { None, Glue, Modifier };

// What a stroke paints: Glue = add splats (Tool::Splat with glue on);
// Flatten/Smooth/Erase = the two-phase modifier tools (paint a screen region
// during the drag, apply once on release; see commitModifierStroke).
enum class StrokeKind { Glue, Flatten, Smooth, Erase };

// One in-progress or committed stroke: a raster snapshot (RGBA8, device pixels,
// Y-down) of the painted mask plus the press-frozen tool intent (see
// src/tool_intent.hpp). The SplatGlue tool rasterises the stroke to this 2D
// mask during the drag, then turns the whole region into one deferred splat
// cloud on release. The modifier tools rasterise the same way and likewise
// commit once on release. `kind` routes the deferred dispatch; `paint` /
// `modifier` carry the frozen intent inside each class (execution values
// such as device-px widths are derived by the executor from the intent).
struct Stroke
{
    QImage raster;
    toolintent::PaintIntent paint;       // Glue strokes
    toolintent::ModifierIntent modifier; // Flatten/Smooth/Erase strokes
    StrokeKind kind = StrokeKind::Glue;
};

class PlaneRenderer : public QVulkanWindowRenderer
{
public:
    explicit PlaneRenderer(TriangleWindow *w);

    void initResources() override;
    void initSwapChainResources() override;
    void releaseSwapChainResources() override;
    void releaseResources() override;
    void startNextFrame() override;

    // The live 2D raster surface for the stroke in progress (SplatGlue preview).
    Canvas &canvas() { return m_canvas; }

    // Freeze the active stroke and, on the next frame, turn the whole 2D region
    // into one deferred SplatGlue splat cloud.
    void commitStroke(bool splatGlue = false);
    // SplatPaint live emission: a synthetic footprint (`edt`, device px, <=0
    // inside) is sprayed into a persistent splat cloud on the camera plane
    // through the mouse (`centerPx`, device px, Y-down). Independent of any SDF
    // render path. Called per brush stamp during the drag (no canvas/commit).
    // Live dab emission (no-glue mode): resolves the press-frozen intent through
    // the shared brush executor (src/brush_executor.hpp) and places centres on
    // the camera plane through the mouse. `screenTangent`/`tangentStrength`
    // carry the smoothed stamp-to-stamp direction (device px, Y-down) for
    // tangential elongation; zero strength = click/isotropic dab. (The former
    // live-glue emitter emitAddMassCloud was unreachable — splatStamp is only
    // called from the !m_glueMode branches — and was deleted; With-glue goes
    // through the deferred DepthField commit only.)
    void emitSplatCloud(const std::vector<float> &edt, int rw, int rh, float centerDepth,
                        const QSize &sz, float camDist, const QPointF &centerPx,
                        const toolintent::PaintIntent &intent, uint32_t seed,
                        const float screenTangent[2], float tangentStrength);
    // SplatGlue stroke lifecycle: begin captures the pre-stroke splat set (the only
    // valid snap contacts for the whole stroke, used both by the sheet and by the
    // per-pixel front query in commitSplatGlueStroke) and freezes the paint
    // intent the deferred commit will execute; end clears it.
    void beginSplatGlue(const toolintent::PaintIntent &intent);
    void endSplatGlue();
    // SplatGlue hover: find the frontmost surface (splats) under the cursor and
    // store its plane (normal + depth) so the stroke can snap to it.
    void updateGlueHover(const QPointF &cursorDevicePx);
    void clearGlueHover();
    bool glueHoverValid() const { return m_glueHoverValid; }
    const QVector3D &glueHoverN() const { return m_glueHoverN; }
    float glueHoverD() const { return m_glueHoverD; }
    // Remove every splat and clear the active stroke.
    void clearAll();
    // Rotation-invariant radius of the drawn scene's bounding box, or 0 when empty.
    float sceneRadius() const;
    // Navigation-sphere / trackball radius in world units: the constant
    // reference radius scaled by camDist (scene-independent, safety-clamped to
    // 0.8x the camera-to-pivot distance; see trackballRadiusWorld).
    float sphereRadius() const;

    // Sphere-trace the cursor against the splat cloud to update the hover marker.
    void updateHover(const QPointF &cursorDevicePx);
    // Hide the hover marker.
    void clearHover();
    // Capture the current hover hit as the weld anchor (called before clearHover).
    void captureAnchor();

    void setObjectColor(const QColor &c) { m_objectColor = c; }
    void setBrushWidth(float w) { m_brushWidthPx = w; }
    void setBrushHardness(float h) { m_brushHardness = h; }
    // Brush Depth (0..100 half-thickness in Size units, Size-independent).
    void setBrushDepth(int d) { m_brushDepth = d < 0 ? 0 : (d > 100 ? 100 : d); }
    // In-plane profile of an extruded stroke (kept for the canvas stamp).
    void setBrushTip(sdf::BrushTip t) { m_brushTip = t; }

    // --- Splat (3DGS) paint ---------------------------------------------------
    // Spray density (Density slider): 0 = distinct splats, 1 = fuse/solidify.
    void setSplatDensity(float d) { m_splatDensity = d; }
    // Splat fill (Preenchimento slider 0.05..0.70): splat radius = fill * refHalfWidth.
    void setSplatFill(float f) { m_splatFill = f; }
    // Splat flow (Fluxo slider 0..1): per-dab opacity (opacity = alpha * flow).
    void setSplatFlow(float f) { m_splatFlow = f; }
    // Splat relief (Relevo slider 0..1): per-dab dome amount, baked per splat at emission.
    void setSplatRelief(float r) { m_splatRelief = r; }
    // SplatGlue glue reach ("Cola em profundidade"): 1/mu scale;
    // 1.0 = neutral.
    void setSplatGlueStrength(float s) { m_splatGlueStrength = s > 0.1f ? s : 0.1f; }
    // SplatGlue dilution: sink depth (0 = stack on top, 1 = densify).
    void setSplatDilution(float d) { m_splatDilution = d > 0.0f ? d : 0.0f; }
    // Advancing emission seed: each stamp/stroke takes the next value so repeated
    // passes over the same pixels reshuffle (fill in) instead of coinciding.
    uint32_t nextSplatSeed() { return m_splatSeed += splatcfg::kSeedStep; }
    uint32_t splatSeed() const { return m_splatSeed; }
    void setSplatSeed(uint32_t s) { m_splatSeed = s; }

    // --- Project snapshot/restore (.yousplash) ----------------------------------
    const SplatLayers &layers() const { return m_layers; }
    // Collect layers/splats/oracles into ProjectData (splatSeed included;
    // metadata JSON stays the app layer's job in main.cpp).
    ProjectData collectProjectData() const;
    // Swap in loaded layers (via a validated temporary), cancelling every
    // transient stroke/pending commit first so no queued work can emit into
    // the new active layer. Returns false (scene untouched) on invalid data.
    bool applyProjectData(const ProjectData &data);
    // Drop pending stroke/canvas/hover/glue state (shared by clear/load).
    void cancelTransientStroke();

    // Splat parameter getters (save snapshot; mirror the setters above).
    float splatDensity() const { return m_splatDensity; }
    float splatFill() const { return m_splatFill; }
    float splatFlow() const { return m_splatFlow; }
    float splatRelief() const { return m_splatRelief; }
    float splatGlueStrength() const { return m_splatGlueStrength; }
    float splatDilution() const { return m_splatDilution; }

    // Two-phase modifier stroke start (Flatten/Smooth/Erase press): freeze the
    // modifier intent the deferred commit will use. The window then paints the
    // region on the Canvas (translucent blue, max compositing); nothing is
    // mutated until commitModifierStrokeRequest() on release.
    void beginModifierStroke(const toolintent::ModifierIntent &intent);
    // Queue the painted modifier region for ONE commit on the next frame
    // (same deferred dispatch as the Glue stroke). Snapshot + canvas clear
    // happen in requestCommit(); the actual application is commitModifierStroke.
    void commitModifierStrokeRequest();
    // Abort an active modifier stroke without committing (mid-drag tool
    // switch): drops the painted region so it can never be mis-committed as
    // a Glue stroke by the release fallthrough. No-op when none is active.
    void cancelModifierStroke();
    // Eraser commit end: physically compact the ACTIVE layer's splats at/below
    // kEraseCullEps and rebuild the composite (via SplatLayers::removeCulledActive,
    // indexed by the EMISSION bucket key, not the current `pos`, to preserve the
    // bucket[i] <-> localIndex[key][i] pairing). Forces a full re-upload next frame.
    void eraseFinish();
    // Source-of-truth splat store of the ACTIVE layer (needed by the Flatten tool
    // for plane estimation).
    SplatVolume &activeSplatVolume() { return m_layers.activeVolume(); }

    // --- Layer management (layer list is UI order; render is depth-sorted) -----
    size_t layerCount() const { return m_layers.count(); }
    const std::string &layerName(size_t i) const { return m_layers.layer(i).name; }
    bool layerVisible(size_t i) const { return m_layers.layer(i).visible; }
    bool layerHit(size_t i) const { return m_layers.layer(i).hit; }
    size_t activeLayerIndex() const { return m_layers.activeIndex(); }
    // Add a new (auto-named) visible layer, make it active. Returns true.
    bool addLayer();
    // Remove layer `i` (never drops the last); picks a new active when needed.
    bool removeLayer(size_t i);
    // Move layer `from` to list position `to`.
    bool moveLayer(size_t from, size_t to);
    bool renameLayer(size_t i, const std::string &name);
    bool setLayerVisible(size_t i, bool visible);
    bool setLayerHit(size_t i, bool hit);
    bool setActiveLayer(size_t i);
    // Auto-show the active layer: called before a splat stroke so a hidden layer
    // becomes visible as it is painted. Returns true when visibility changed.
    bool ensureActiveVisible() { return m_layers.ensureActiveVisible(); }
    // Union AABB radius of the VISIBLE layers (0 when empty).
    float sceneRadiusVisible() const { return m_layers.sceneRadiusVisible(); }
    // Arm the stroke plane (model space) for the next commit. Used by SplatGlue to
    // pin the 2D preview (paintDepth) to the cursor depth so preview and emitted
    // splat size match.
    void setStrokePlane(const QVector3D &p0, const QVector3D &p1, const QVector3D &p2,
                        const QVector3D &n, float d, float depth);
    // Disarm the stroke plane.
    void clearStrokePlane() { m_usePlane = false; m_planeUser = false; }
    bool planeUser() const { return m_planeUser; }
    void setPlaneUser(bool u) { m_planeUser = u; }
    // Camera distance used for unprojection / brush compensation while painting;
    // the arm's-length reference (kRefCamDist) otherwise.
    float paintDepth() const;

    // Select the shading mode: splat, tinted matcap or uncolored matcap.
    void setRenderMode(RenderMode m) { m_renderMode = m; }
    RenderMode renderMode() const { return m_renderMode; }
    // Light strength (0..1): diffuse/MatCap-color preview contrast only.
    void setLightStrength(float s) { m_lightStrength = s < 0.0f ? 0.0f : (s > 1.0f ? 1.0f : s); }
    float lightStrength() const { return m_lightStrength; }

    // Fullscreen contrast overlay (drawn over the scene).
    void setOverlay(bool on) { m_overlayOn = on; }
    bool overlayOn() const { return m_overlayOn; }
    QVector3D overlayColor() const { return m_overlayColor; }
    float overlayAlpha() const { return m_overlayAlpha; }
    void setOverlayColor(const QColor &c)
    {
        m_overlayColor = QVector3D(c.redF(), c.greenF(), c.blueF());
    }
    void setOverlayAlpha(float a) { m_overlayAlpha = a; }

    // Background clear color: true = white (translucency visible), false = black.
    void setBackgroundWhite(bool w) { m_bgWhite = w; }
    bool bgWhite() const { return m_bgWhite; }

    // Hover pick result: the ray hit point (for the marker).
    struct Nearest
    {
        bool valid = false;
        QPointF screenPx;      // cursor position (device pixels, Y-down)
        float depth = 0.0f;    // camera-to-hit distance (model space = world)
        QVector3D modelPoint;  // ray-cast intersection point in model space
    };

private:
    VkShaderModule createShader(const QString &name);
    void uploadCanvas(VkDeviceSize stagingOffset);
    // (Re)create the active-stroke GPU image/view/staging to match the framebuffer.
    void ensureCanvasSize(const QSize &sz);
    // Sphere-trace the splat cloud in model space; returns true and sets t on hit.
    bool sphereTraceModel(const QVector3D &ro, const QVector3D &rd, float &t) const;
    // Queue the active stroke to be committed on the next frame.
    void requestCommit();
    // SplatGlue commit: the whole stroke (rasterised to a 2D mask during the drag)
    // becomes ONE cloud of splats on release. A depth FIELD D(x,y) is solved over
    // the stroke bbox from the projected contacts (pre-stroke splats), relaxing to
    // the camera plane in the void and never sitting behind the front (unilateral
    // constraint). Each sample then takes sh = max(D(x,y), dFront_i), where dFront_i
    // is the front of its OWN camera ray (pre-stroke splats), so a ray that finds
    // no cloud of its own still cannot sink. The thickness then jitters along the
    // ray, capped so a stuck splat cannot sink behind the front.
    bool commitSplatGlueStroke(const Stroke &s, const QSize &sz, float camDist,
                               const QMatrix4x4 &modelInv, uint32_t seed);
    // Modifier commit (Flatten/Smooth/Erase): the painted 2D region becomes ONE
    // application over its screen-space candidates — EDT feather weight,
    // per-pixel front from the pre-stroke splats, behind-front band selection
    // (Erase carves, Flatten/Smooth move the front layer only), single
    // strength-scaled step. Returns true when anything was affected (and marks
    // the project dirty in that case).
    bool commitModifierStroke(const Stroke &s, const QSize &sz, float camDist,
                              const QMatrix4x4 &modelInv, uint32_t seed);

    // --- Splat (3DGS) renderer ------------------------------------------------
    // Create the persistent splat buffer, global sort scratch buffers, the compute
    // (init + sort) and graphics pipelines and their descriptor set (once).
    void initSplatResources();
    // (Legacy no-op) the global sort needs no per-framebuffer buffers.
    void ensureSplatSize(const QSize &sz);
    // Copy newly emitted splats (composite tail) + dirty composite indices into
    // the device-local buffer through the staging ring. No-op when nothing new.
    void uploadSplatDirty(VkCommandBuffer cb);
    // Compute pass (before the render pass): compute per-splat view depth, then
    // sort all splats back-to-front (global bitonic). No-op when there are no splats.
    void splatCompute(VkCommandBuffer cb);
    // Forward splat render inside the main render pass, alpha-blended over the
    // scene (depth off). Shades per pixel from the splat's surface normal and a
    // radial per-dab dome (mode 0/1/2/3).
    void drawSplats(VkCommandBuffer cb);
    // Forget the GPU splat state is no longer needed: clearing is done through
    // SplatLayers (resetToSingleLayer in clearAll).
    // Copy the pos/opacity of the ACTIVE layer's dirty cells into the composite
    // and flag those indices for upload. Shared by the Flatten/Smooth/Erase
    // brushes; clears the active volume's dirty set afterwards.
    void syncMirrorDirtyCells();
    // Destroy the splat GPU resources.
    void destroySplatResources();
    // Translucent navigation sphere at the orbit pivot (depth test ON, write OFF).
    void drawSphere(VkCommandBuffer cb, const QMatrix4x4 &projView, const QSize &sz);

    // --- Screen-space line overlay (brush preview + SplatGlue hover guide) ----
    void lineBegin();
    void lineSeg(const QPointF &aPx, const QPointF &bPx, const QVector3D &color);
    void lineFlush(VkCommandBuffer cb, const QSize &sz);

    TriangleWindow *m_window = nullptr;
    QVulkanDeviceFunctions *m_devFuncs = nullptr;
    PFN_vkUpdateDescriptorSets m_updateDesc = nullptr;

    // Geometry state.
    Stroke m_pending;          // stroke waiting to be committed (raster snapshot)
    Canvas m_canvas;           // 2D raster preview of the active SplatGlue stroke
    QColor m_objectColor = Qt::red;
    float m_brushWidthPx = 8.0f;
    float m_brushHardness = 0.7f;
    int m_brushDepth = splatcfg::kDepthDefault; // Depth 0..100 in Size units (Size-independent)
    sdf::BrushTip m_brushTip = sdf::BrushTip::Circle;

    // --- Splat (3DGS) state ---------------------------------------------------
    struct StagingSlot; // defined below
    // Independent splat layers + the composite mirror (visible layers, active
    // forced last) the device buffer is uploaded from. Owns each layer's
    // SplatVolume (source of truth) and its CPU-only SdfVolume oracle (per-splat
    // normals/AO; never uploaded/rendered). Qt-free (src/splat_layers.hpp).
    SplatLayers m_layers;
    float m_splatDensity = 0.5f; // Density slider: spray spacing / fuse
    float m_splatFill = splatcfg::kFillDefault; // Preenchimento: r = fill * refHalfWidth
    float m_splatFlow = splatcfg::kFlowDefault; // Fluxo: per-dab opacity
    float m_splatRelief = splatcfg::kReliefDefault; // Relevo: brush value baked per splat at emission
    float m_splatGlueStrength = 1.0f; // SplatGlue glue reach (1/mu scale); 1 = neutral
    float m_splatDilution = splatcfg::kDilutionDefault; // SplatGlue dilution (sink depth)
    uint32_t m_splatSeed = 0x9E3779B9u; // advancing emission seed (reshuffles passes)
    bool m_bgWhite = true;         // background clear color (white default)
    // SplatGlue (add-mass "cola") per-stroke state: while a stroke is in progress
    // the snap plane is built ONLY from the splats that existed at stroke start
    // (m_glueBase), so the mass created mid-stroke never feeds back.
    bool m_glueStroke = false;
    std::unordered_map<int64_t, size_t> m_glueBase;
    // Per-layer pre-stroke base sizes for every effective-hit layer, frozen at
    // press alongside m_glueBase (layer index -> captureBaseSizes()).
    std::unordered_map<size_t, std::unordered_map<int64_t, size_t>> m_glueHitBase;
    // Hover-computed front-surface plane (model space): the plane the stroke snaps
    // to. Computed on hover (before painting) from the frontmost surface under the
    // cursor, then frozen at stroke start (m_gluePlane*).
    bool m_glueHoverValid = false;
    QVector3D m_glueHoverN{0.0f, 0.0f, 1.0f};
    float m_glueHoverD = 0.0f;
    bool m_gluePlaneValid = false;
    QVector3D m_gluePlaneN{0.0f, 0.0f, 1.0f};
    float m_gluePlaneD = 0.0f;

    VkBuffer m_splatBuf = VK_NULL_HANDLE;        // device-local splat SSBO
    VkDeviceMemory m_splatMem = VK_NULL_HANDLE;
    std::vector<StagingSlot> m_splatStaging;     // host-visible ring (per frame-in-flight)
    uint32_t m_splatStagingIdx = 0;

    // Global back-to-front sort scratch (no per-tile cap): index[slot] = splat
    // index, depth[slot] = view-space distance, sorted with a bitonic network.
    VkBuffer m_splatIndexBuf = VK_NULL_HANDLE;   // uint[kMaxSplats]
    VkDeviceMemory m_splatIndexMem = VK_NULL_HANDLE;
    VkBuffer m_splatDepthBuf = VK_NULL_HANDLE;   // float[kMaxSplats]
    VkDeviceMemory m_splatDepthMem = VK_NULL_HANDLE;

    VkDescriptorSetLayout m_splatDescLayout = VK_NULL_HANDLE;
    VkDescriptorPool m_splatDescPool = VK_NULL_HANDLE;
    VkDescriptorSet m_splatDescSet = VK_NULL_HANDLE;
    VkPipelineLayout m_splatComputeLayout = VK_NULL_HANDLE; // init + sort
    VkPipeline m_splatInitPipeline = VK_NULL_HANDLE;
    VkPipeline m_splatSortPipeline = VK_NULL_HANDLE;
    VkPipelineLayout m_splatLayout = VK_NULL_HANDLE;        // graphics
    VkPipeline m_splatPipeline = VK_NULL_HANDLE;

    VkPipelineCache m_pipelineCache = VK_NULL_HANDLE;

    // Active-stroke textured quad (screen-space overlay, alpha blended, depth off).
    VkPipeline m_texPipeline = VK_NULL_HANDLE;
    VkPipelineLayout m_texLayout = VK_NULL_HANDLE;
    // Fullscreen contrast overlay quad (solid tint, alpha blended, depth off).
    VkPipeline m_overlayPipeline = VK_NULL_HANDLE;
    VkPipelineLayout m_overlayLayout = VK_NULL_HANDLE;
    VkDescriptorSetLayout m_descLayout = VK_NULL_HANDLE;
    VkDescriptorPool m_descPool = VK_NULL_HANDLE;
    VkSampler m_sampler = VK_NULL_HANDLE;
    VkImage m_activeImage = VK_NULL_HANDLE;
    VkDeviceMemory m_activeMem = VK_NULL_HANDLE;
    VkImageView m_activeView = VK_NULL_HANDLE;
    VkDescriptorSet m_activeSet = VK_NULL_HANDLE;
    VkImageLayout m_activeLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    uint32_t m_activeW = 0;
    uint32_t m_activeH = 0;
    VkBuffer m_stagingBuf = VK_NULL_HANDLE;
    VkDeviceMemory m_stagingMem = VK_NULL_HANDLE;
    void *m_stagingPtr = nullptr;

    VkBuffer m_quadBuf = VK_NULL_HANDLE;
    VkDeviceMemory m_quadBufMem = VK_NULL_HANDLE;

    // 2D hover marker pipeline (push constants only, no descriptors).
    VkPipeline m_markerPipeline = VK_NULL_HANDLE;
    VkPipelineLayout m_markerLayout = VK_NULL_HANDLE;

    // Orientation gizmo pipeline (3 colored axes, push constants only).
    VkPipeline m_gizmoPipeline = VK_NULL_HANDLE;
    VkPipelineLayout m_gizmoLayout = VK_NULL_HANDLE;

    // Navigation sphere pipeline (translucent 3D ball at the pivot, push only).
    VkPipeline m_spherePipeline = VK_NULL_HANDLE;
    VkPipelineLayout m_sphereLayout = VK_NULL_HANDLE;

    // Screen-space LINE_LIST pipeline for the brush preview and SplatGlue guide.
    VkPipeline m_linePipeline = VK_NULL_HANDLE;
    VkPipelineLayout m_lineLayout = VK_NULL_HANDLE;
    VkBuffer m_lineBuf = VK_NULL_HANDLE;
    VkDeviceMemory m_lineBufMem = VK_NULL_HANDLE;
    void *m_lineBufPtr = nullptr;
    VkDeviceSize m_lineBufCap = 0;   // bytes
    std::vector<float> m_lineData;   // CPU staging (6 floats per vertex)

    Nearest m_hover;
    Nearest m_anchor;  // weld anchor captured at left-press (model space)

    bool m_pendingCommit = false;
    PendingKind m_pendingKind = PendingKind::None; // deferred commit routing
    // Active two-phase modifier stroke (press -> release): the press-frozen
    // intent, snapshotted into m_pending by requestCommit() on release.
    bool m_modifierActive = false;
    StrokeKind m_modifierKind = StrokeKind::Flatten;
    toolintent::ModifierIntent m_modIntent;
    // Press-frozen paint intent of the active glue stroke (set by
    // beginSplatGlue, copied into m_pending by requestCommit()).
    toolintent::PaintIntent m_gluePaint;
    // Cached modifier outline (device px contours of the painted region),
    // recomputed only when the canvas changed since the last frame.
    bool m_outlineValid = false;
    std::vector<std::vector<mask::Pt2>> m_modifierOutline;

    // Stroke plane (model space), armed by setStrokePlane() before a SplatGlue
    // stroke so the 2D preview and the emitted splat size share the same depth.
    bool m_usePlane = false;
    bool m_planeUser = false;
    QVector3D m_planeN{0.0f, 0.0f, 1.0f};
    QVector3D m_planePts[3];
    float m_planeD = 0.0f;
    float m_paintDepth = 3.0f;

    // Shading mode (0 splat, 1 tinted matcap, 2 uncolored matcap).
    RenderMode m_renderMode = RenderMode::Splat;
    float m_lightStrength = splatcfg::kLightStrengthDefault;

    // Contrast overlay state.
    bool m_overlayOn = false;
    QVector3D m_overlayColor{1.0f, 1.0f, 1.0f};
    float m_overlayAlpha = 0.5f;

    DebugCounters m_dbg;

    // Host staging for dirty uploads: a ring of buffers, one per swapchain image
    // (frames in flight). One buffer per in-flight frame avoids a torn copy.
    struct StagingSlot
    {
        VkBuffer buf = VK_NULL_HANDLE;
        VkDeviceMemory mem = VK_NULL_HANDLE;
        void *ptr = nullptr;
        VkDeviceSize cap = 0;
    };
};

class TriangleWindow : public QVulkanWindow
{
    Q_OBJECT
public:
    enum class Tool { Splat, Flatten, Smooth, Erase };

    QVulkanWindowRenderer *createRenderer() override;

    void setBrushColor(const QColor &c);
    void setBrushRadius(int r);
    void setBrushAlpha(int a);
    void setBrushHardness(float h);
    void setFlattenStrength(float s);
    float flattenStrength() const { return m_flattenStrength; }
    // Smooth page: strength (fraction of the step toward the neighbour average).
    void setSmoothStrength(float s);
    float smoothStrength() const { return m_smoothStrength; }
    // Smooth page: fill (Preenchimento, 0 = off, >0 densifies sparse areas).
    void setSmoothFill(float f);
    float smoothFill() const { return m_smoothFill; }
    // Eraser page: strength (per-pass opacity cut) and depth (band = depth*R).
    void setEraseStrength(float s);
    float eraseStrength() const { return m_eraseStrength; }
    void setEraseDepth(float d);
    float eraseDepth() const { return m_eraseDepth; }
    // Brush Depth (0..100 half-thickness in Size units; Splats "Profundidade").
    void setBrushDepth(int d);
    // SplatPaint: spray density (Densidade). Size/depth follow Tamanho/Profundidade.
    void setSplatDensity(float d);
    // SplatPaint: fill (Preenchimento, r = fill*refHalfWidth) and flow (Fluxo).
    void setSplatFill(float f);
    void setSplatFlow(float f);
    // SplatPaint: relief (Relevo, 0..1 per-dab dome, baked per splat at emission).
    void setSplatRelief(float r);
    // SplatGlue: glue reach ("Cola em profundidade", 1/mu); 1.0 = neutral.
    void setSplatGlueStrength(float s);
    // SplatGlue: dilution (sink depth; 0 = stack, 1 = densify).
    void setSplatDilution(float d);
    void clearCanvas();

    // --- Layers (delegated to the renderer; emit layersChanged on any change) --
    int layerCount() const;
    QString layerName(int index) const;
    bool layerVisible(int index) const;
    bool layerHit(int index) const;
    int activeLayerIndex() const;
    void addLayer();
    void removeLayer(int index);
    void moveLayer(int from, int to);
    void renameLayer(int index, const QString &name);
    void setLayerVisible(int index, bool visible);
    void setLayerHit(int index, bool hit);
    void setActiveLayer(int index);

    void setTool(Tool t);
    void setGlueKind(GlueKind kind);
    // Legacy bool form: true = deferred classic glue, false = no glue.
    void setGlueMode(bool on);
    GlueKind glueKind() const { return m_glueKind; }
    // True in classic glue mode: drives the press/move/release/hover stroke
    // lifecycle.
    bool glueMode() const { return m_glueMode; }

    // --- Value accessors (project snapshot; symmetric with the setters)------
    QColor brushColor() const { return m_brushColor; }
    int brushRadius() const { return m_brushRadius; }
    int brushAlpha() const { return m_brushAlpha; }
    float brushHardness() const { return m_brushHardness; }
    int brushDepth() const { return m_brushDepth; }
    sdf::BrushTip brushTip() const { return m_brushTip; }
    void setBrushTip(sdf::BrushTip t);
    float splatDensity() const { return m_splatDensity; }
    float splatFill() const { return m_splatFill; }
    float splatFlow() const { return m_splatFlow; }
    float splatRelief() const { return m_splatRelief; }
    float splatGlueStrength() const { return m_splatGlueStrength; }
    float splatDilution() const { return m_splatDilution; }
    RenderMode renderMode() const;
    float lightStrength() const;
    bool overlayOn() const;
    QVector3D overlayColor() const;
    float overlayAlpha() const;
    bool backgroundWhite() const { return m_bgWhite; }
    void setCamDist(float d);
    void setPan(const QVector3D &p);
    void setCursorModel(const QVector3D &c);
    void setSphereVisible(bool v);

    // --- Project file state (.yousplash dirty/path tracking) -------------------
    bool projectDirty() const { return m_projectDirty; }
    QString projectPath() const { return m_projectPath; }
    // Mark unsaved changes (coarse: also when a value is unchanged). No-op
    // while a project is being applied.
    void markProjectDirty();
    void clearProjectDirty();
    // Set the backing file path (empty = untitled) and clear the dirty flag.
    void setProjectPath(const QString &path);
    // Snapshot the full project (layers + splat seed from the renderer);
    // metadata JSON is filled in by main.cpp.
    ProjectData collectProjectData() const;
    // Read-only access to the renderer's layers (for PLY export; an empty
    // fallback before the renderer is attached). PlaneRenderer::layers()
    // is the underlying accessor this forwards to.
    const SplatLayers &layers() const {
        static const SplatLayers kEmptyLayers;
        return m_renderer ? m_renderer->layers() : kEmptyLayers;
    }
    // Transactionally swap in loaded layers and apply all settings (camera,
    // cursor, tool, brush, splat/render/overlay params). Dirty tracking is
    // suppressed during the apply; the caller resets path/dirty afterwards.
    bool applyProjectData(const ProjectData &data, const ProjectSettings &settings);

    // Read-only access for the renderer's guide drawing.
    Tool tool() const { return m_tool; }
    // True for the persistent-splat tool (free paint + add-mass "cola"). The
    // live-emission vs deferred-commit split is now driven by m_glueMode.
    bool isSplatTool() const { return m_tool == Tool::Splat; }
    // True for any tool that paints/moves splats and shares the 3D cursor + brush
    // ring preview (free paint, add-mass "cola", Flatten and Smooth).
    bool isSplatLikeTool() const { return m_tool == Tool::Splat || m_tool == Tool::Flatten ||
                                          m_tool == Tool::Smooth || m_tool == Tool::Erase; }

    // Single 3D cursor (model space). It is the camera's orbit center (the view
    // rotates about it) and, in SplatGlue, the anchor of the camera-facing plane.
    QVector3D cursorModel() const { return m_cursorModel; }
    QVector3D cursorWorld() const;
    float cursorDepth() const;
    bool draggingCursor() const { return m_draggingCursor; }
    // Handle a left press near the cursor handle (drag) or start a stroke.
    bool cursorPress(const QPointF &devicePx);
    void cursorMove(const QPointF &devicePx);
    void resetCursorToPivot();

    // Render shading mode.
    void setRenderMode(RenderMode m);
    // Light strength (0..1) for Diffuse / MatCap color preview.
    void setLightStrength(float s);

    // Contrast overlay controls (delegated to the renderer).
    void setOverlay(bool on);
    void setOverlayColor(const QColor &c);
    void setOverlayAlpha(float a);
    // Background color (true = white, false = black); forwarded to the renderer.
    void setBackgroundWhite(bool w);

    QQuaternion rotation() const { return m_rotation; }
    void setRotation(const QQuaternion &q);
    float camDist() const { return m_camDist; }
    QVector3D pan() const { return m_pan; }

    // Model matrix (model -> fixed-camera world). The camera stays fixed at
    // (0,0,camDist); the scene is orbited/translated by this matrix. The orbit
    // center is the 3D cursor (m_cursorModel).
    QMatrix4x4 modelMatrix() const;
    // Orientation shown by the gizmo (the orbit rotation).
    QQuaternion viewRotation() const;
    // Lateral offset length feeding the projection far plane (pan).
    float frameOffsetLen() const;

    // Last cursor position in device pixels (Y-down), or an invalid point when the
    // cursor has never been seen.
    QPointF lastCursorPx() const { return m_lastCursorPx; }
    bool hasCursor() const { return m_haveCursor; }

    // Incremental arcball rotation from a drag delta (device-independent pixels).
    void rotateBy(const QPointF &delta);
    // Toggle the navigation sphere (Q). Global, independent of the active tool.
    void toggleSphere();
    bool sphereVisible() const { return m_sphereVisible; }
    // Map a device-pixel cursor to a unit world-space direction from the pivot.
    bool spherePick(const QPointF &devicePx, QVector3D &u) const;
    // Rotate about a fixed world axis (0=X, 1=Y, 2=Z) by angle degrees.
    void rotateAxis(int axis, float angleDeg);
    // Snap to a canonical view along a world axis (0=X, 1=Y, 2=Z).
    void snapToAxis(int axis);

    // Hovered gizmo element (0 none, 1 center, 2..4 axis) for highlight.
    int gizmoHover() const { return m_gizmoHover; }

signals:
    void rotationChanged();
    // Emitted whenever the brush color changes (palette sync for the UI).
    void brushColorChanged(const QColor &);
    // Emitted whenever the layer list / visibility / active layer changes; the
    // LayersPanel re-reads the state through the getters above.
    void layersChanged();
    // Emitted when the project path or dirty flag changes (window title).
    void projectStateChanged(const QString &path, bool dirty);

protected:
    bool event(QEvent *event) override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;

private:
    // Snapshot the live tool settings into a press-frozen paint intent.
    toolintent::PaintIntent snapshotPaintIntent() const;
    void paintTo(const QPointF &pos);
    // SplatPaint: emit one live splat stamp (synthetic disk footprint) at the
    // given device-pixel position on the camera plane through the 3D cursor.
    void splatStamp(const QPointF &devicePx);
    void panBy(const QPointF &deltaDevicePx);
    // Apply one incremental trackball step: rotate the world from m_trackU to the
    // sphere point under the cursor (pre-multiplied, like rotateBy).
    void trackballTo(const QPointF &devicePx);
    // Move the 3D cursor (the orbit center) to a world-space point while keeping
    // the current geometry fixed.
    void placeCursorWorld(const QVector3D &world);
    // Ask for a single repaint (on-demand rendering: only when state changes).
    void requestRepaint() { requestUpdate(); }
    // Gizmo pick: 0 none, 1 center, 2..4 axis (X/Y/Z). Uses device pixels.
    int gizmoPick(const QPointF &devicePx) const;

    // Single-cursor state.
    bool m_draggingCursor = false;
    float m_dragCursorDepth = 0.0f; // camera distance of the cursor's plane

    PlaneRenderer *m_renderer = nullptr;

    // Project file state: unsaved-changes flag + backing path (empty =
    // untitled). m_applyingProject suppresses dirty-marking during load-apply.
    bool m_projectDirty = false;
    QString m_projectPath;
    bool m_applyingProject = false;

    QColor m_brushColor = Qt::red;
    int m_brushRadius = 8;
    int m_brushAlpha = 255;
    float m_brushHardness = 0.7f;
    float m_flattenStrength = 0.5f; // Flatten: fraction of the distance to the plane per stroke
    float m_smoothStrength = 0.5f;  // Smooth: fraction of the step toward the neighbour average
    float m_smoothFill = 0.0f;      // Smooth: Preenchimento (0 = off, densify sparse)
    float m_eraseStrength = splatcfg::kEraseStrengthDefault; // Eraser: per-stroke opacity cut
    float m_eraseDepth = splatcfg::kEraseDepthDefault;       // Eraser: band = depth * R
    int m_brushDepth = splatcfg::kDepthDefault; // Depth 0..100 in Size units (Size-independent)
    sdf::BrushTip m_brushTip = sdf::BrushTip::Circle;

    // SplatPaint parameters (mirror to the renderer).
    float m_splatDensity = 0.5f;   // spray density (Densidade)
    float m_splatFill = splatcfg::kFillDefault; // splat fill (Preenchimento)
    float m_splatFlow = splatcfg::kFlowDefault; // per-dab opacity (Fluxo)
    float m_splatRelief = splatcfg::kReliefDefault; // brush value baked per splat at emission (Relevo)
    float m_splatGlueStrength = 1.0f; // SplatGlue glue reach (1/mu scale); 1 = neutral
    float m_splatDilution = splatcfg::kDilutionDefault; // SplatGlue dilution (sink depth)
    bool m_bgWhite = true;         // background clear color (white default)
    GlueKind m_glueKind = GlueKind::Classic; // selected glue algorithm (mirrors m_glueMode)

    QQuaternion m_rotation;

    // Camera distance from the origin along +Z (zoom), and world-space pan offset.
    float m_camDist = 3.0f;
    QVector3D m_pan;

    Tool m_tool = Tool::Splat;
    // Glue mode: true = deferred 2D stroke with commit on release (classic
    // glue, selected by m_glueKind); false = live emission per stamp (Splat).
    // Default = true (classic glue on). Kept as the lifecycle flag so the
    // press/move/release/hover checks stay untouched.
    bool m_glueMode = true;

    // Single-cursor state (model space). Persists across tool changes and is not
    // cleared by clearAll(); the paint plane is camera-facing through it.
    QVector3D m_cursorModel;

    bool m_drawing = false;
    bool m_panning = false;
    // Two-phase modifier stroke state (Flatten/Smooth/Erase): while active the
    // drag only paints the blue region on the Canvas; parameters are frozen at
    // press and the single application happens on release (deferred commit).
    bool m_modifierStroke = false;
    Tool m_modTool = Tool::Flatten;
    toolintent::ModifierIntent m_modIntent; // frozen at press
    int m_modBrushRadiusPx = 1; // frozen screen-constant radius (device px, preview stamp)
    // Press-frozen paint intent of the splat stroke in progress; live stamps
    // and the glue preview read this (not the live sliders) during a drag.
    toolintent::PaintIntent m_paintIntent;
    bool m_paintFrozen = false;
    // Navigation sphere + trackball state.
    bool m_sphereVisible = false;
    bool m_trackball = false;   // a grab is armed (right button held)
    bool m_trackMoved = false;  // the drag threshold was crossed -> rotate
    QVector3D m_trackU;
    QPointF m_trackStartPx;     // press position (device px) for the drag threshold
    int m_gizmoElem = 0;      // 0 none, 1 center, 2..4 axis being dragged
    bool m_gizmoMoved = false;
    QPointF m_gizmoStart;
    int m_gizmoHover = 0;     // hovered element for highlight
    bool m_haveLast = false;
    QPointF m_lastPos;
    QPointF m_lastPixel;
    QPointF m_lastSplatPx; // SplatPaint: last stamp position (device px, Y-down)
    // Live tangential elongation state: previous stamp position and the EMA
    // screen-space stamp direction (device px, Y-down) + confidence. Reset at
    // stroke press so a click starts isotropic and a drag ramps elongation in.
    QPointF m_prevStampPx;
    bool m_havePrevStamp = false;
    float m_stampTangent[2] = { 0.0f, 0.0f };
    float m_stampTangentStrength = 0.0f;

    // Last cursor position (device px, Y-down) and whether it was ever seen.
    QPointF m_lastCursorPx;
    bool m_haveCursor = false;
};