#pragma once

#include "projection.hpp"
#include "sdf.hpp"
#include "sdf_config.hpp"

#include <cstdint>
#include <unordered_map>
#include <unordered_set>

// region-extrude 1:1. The 2D->3D "Add" consumer no longer sweeps a ribbon
// around the mask contour (which doubled the drawn footprint); it fills the
// whole drawn region and extrudes it. `stampRegion` needs the screen<->model
// projection to sample the mask EDT per voxel, but must stay Qt-free, so the
// camera/model data is passed as plain floats (column-major 4x4 model matrix,
// matching QMatrix4x4::constData()). The projection itself lives in
// projection.hpp (shared with the splat "cola" commit/hover and the gates); the
// name RegionXform is kept as an alias so existing call sites are unchanged.
using RegionXform = ViewFrame;

// Sparse uniform-voxel SDF grid. Bricks of kBrick^3 voxels are allocated lazily
// only where a stroke writes; unallocated voxels implicitly hold the bounded
// empty-space sentinel kEmpty (not an unbounded kMaxTrace) so trilinear samples
// and the normal stencil never mix a true distance with a far sentinel. The grid
// IS the source of truth: there is no mesh. Shape edits union into the grid (min
// between distinct solids); the color of the winning (closest) solid is kept. The
// world domain is unbounded; a dynamic AABB (world min/max) grows as bricks are
// allocated and bounds the sphere trace.
struct SdfVolume {
    struct Brick {
        float    dist[sdfcfg::kBrick * sdfcfg::kBrick * sdfcfg::kBrick];  // default = kEmpty (empty space)
        uint32_t color[sdfcfg::kBrick * sdfcfg::kBrick * sdfcfg::kBrick]; // default = 0x00FFFFFF (transparent white)
    };

    SdfVolume();

    void clear();

    // World <-> grid helpers.
    float    voxelSize() const { return sdfcfg::kVoxelSize; }
    sdf::Vec voxelCenter(int x, int y, int z) const;
    // Continuous signed grid coords (voxel units): p / voxelSize. Origin at world 0.
    sdf::Vec worldToGrid(const sdf::Vec &p) const;

    // Trilinear sample of the distance field at a model-space point (CPU hover).
    // Unallocated voxels read as kEmpty, matching the dense empty-space default.
    float sampleDist(const sdf::Vec &p) const;
    // Normalized central-difference gradient of sampleDist (outward normal). +Z
    // when the field is locally flat (degenerate stencil).
    sdf::Vec sampleGrad(const sdf::Vec &p, float h) const;
    // Distance at a signed voxel coord; absent -> kEmpty.
    float distAt(int x, int y, int z) const;
    // Packed RGBA (R | G<<8 | B<<16 | A<<24) at a signed voxel coord;
    // absent brick -> 0x00FFFFFF (transparent white).
    uint32_t colorAt(int x, int y, int z) const;

    // Allocate the brick covering (x,y,z) if missing; grows the AABB. Returns ref.
    Brick &ensureBrick(int x, int y, int z);

    // Write one signed voxel (allocating its brick). Distance is clamped to the
    // bounded sentinel; the brick is marked dirty for the GPU upload.
    void setVoxel(int x, int y, int z, float d, uint32_t color);
    // Reset one signed voxel to empty space (kEmpty / transparent white) and mark
    // its brick dirty. No-op when the brick is absent.
    void eraseVoxel(int x, int y, int z);
    // Packed RGBA of the voxel nearest the model-space point (for warp resampling).
    uint32_t colorNearest(const sdf::Vec &p) const;

    // Union a flattened-capsule stroke into the grid. For each voxel the new
    // distance d is min'd with the stored distance (shape union). A distance halo
    // of kHalo voxels is written so the field is continuous into empty space.
    // Color: opaque strokes keep "closest wins"; translucent strokes source-over
    // blend with a per-voxel alpha derived from the same hardness falloff as the
    // 2D brush. `halfWidths` (optional, one per point) tapers the in-plane radius
    // along the stroke; null keeps the constant `halfWidth`.
    void stampStroke(const sdf::Vec *pts, int n, const sdf::Vec &nrm, float planeD, float halfWidth,
                     float halfThick, uint32_t rgba, float hardness,
                     sdf::BrushTip tip = sdf::BrushTip::Circle,
                     const float *halfWidths = nullptr);

    // Region-extrude "Add": fill the whole drawn mask region and extrude it by
    // `halfThick` along `nrm` (symmetric slab), instead of sweeping a ribbon of
    // `halfWidth` around the contour. The footprint is exactly the drawn region
    // (1:1), so the 3D size matches the gesture. `edt` is the signed distance
    // field of the mask in PIXELS (mask::signedDistanceField; negative inside),
    // `mw x mh` its size. Per voxel: world = model*voxelCenter; project to mask
    // px; bilinear EDT -> in-plane world distance `d2D = edtPx * worldPerPx(depth)`;
    // `along = dot(p,nrm) - planeD`; `dPrism = max(d2D, |along| - halfThick)`.
    // Same per-voxel color/union rules as stampStroke (writeStrokeVoxel). Bricks
    // are selected by the mask bbox unprojected onto the plane (AABB), grown by
    // the halo; no segment lists. Voxels whose projection is behind the camera
    // (depth <= 0) or outside the mask are left untouched (treated as outside).
    void stampRegion(const float *edt, int mw, int mh, const RegionXform &xf,
                     const sdf::Vec &nrm, float planeD, float halfThick, uint32_t rgba,
                     float hardness);

    // Union a 3D round tube (capsule chain, per-point radius) into the grid. Same
    // per-voxel color/union rules as stampStroke (closest-wins opaque / source-over
    // translucent), but the shape is `sdStrokeTubeSegments` (no plane/normal/slab)
    // and the coverage width is the widest radius. `radii` has one entry per point.
    void stampStrokeTube(const sdf::Vec *pts, int n, const float *radii, uint32_t rgba,
                         float hardness);

    // Same tube but with an elliptical cross-section flattened along `nrm`
    // (sdStrokeTubeFlatSegments): `radiiWide` is the in-plane radius per point and
    // the normal (height) radius is radiiWide*flat. flat=1 == stampStrokeTube.
    void stampStrokeTubeFlat(const sdf::Vec *pts, int n, const sdf::Vec &nrm, const float *radiiWide,
                             float flat, uint32_t rgba, float hardness);

    // One contact of the new piece's contour that sphere-traced onto the existing
    // piece: screen position (device px, Y-down) + depth along the view normal
    // `nrm` in model space (depth = dot(point, nrm)). The flexible sheet is a
    // Shepard height field that interpolates these depths over the screen bbox.
    struct SheetContact { float sx = 0.0f, sy = 0.0f, depth = 0.0f; };

    // One 2D metaball seed (device px, Y-down) + its local radius in PIXELS (the
    // region half-thickness from the EDT). The commit projects it onto the Shepard
    // sheet (so it is glued to the piece) and converts the radius to world units at
    // that depth. `along` offsets the seed along the view normal (world units) AFTER
    // the sheet projection, so a stack of seeds at one (sx,sy) spreads through the
    // thickness (Spray); default 0 keeps the classic single-layer behaviour. See
    // stampRegionMetaball.
    struct MetaSeed2D { float sx = 0.0f, sy = 0.0f, rPx = 0.0f, along = 0.0f; };

    // Metaball body parameters (see stampRegionMetaball).
    struct MetaParams {
        float kernelScale = 2.5f;   // kernel support R = kernelScale * seed radius
        float threshold   = 0.5f;   // iso level F = threshold (0..1)
        float radiusScale = 1.0f;   // extra scale on the projected seed radius
        float precision   = 1.0f;   // 1 -> continuous 1:1 region prism, 0 -> free metaball field
        float edge        = 0.001f; // fillet radius for the silhouette intersection (world)
        float falloff     = 0.004f; // smin fillet / Shepard falloff radius (world)
        float height      = 0.01f;  // top clip height above the sheet (used by stampRegionMetaball)
        [[maybe_unused]] sdf::BrushTip tip = sdf::BrushTip::Sphere; // reserved for future use
    };

    // Metaball tube (Colar variant). The tube polyline/radii are the PRECISE SDF
    // (`sdStrokeTubeFlatSegments`); a compact-kernel metaball field is summed from
    // seeds resampled along the tube (support R = kernelScale*localRadius) and
    // UNIONed with the tube (`smin(dMeta, dTube, edge)`) when `precision >= 0.5`,
    // so the result is always ONE tube (an intersection would cut it where the
    // field is weaker). Otherwise the field is used alone (organic bulge). The
    // body is unioned additively with `smoothUnion` (m_mergeRadius), so it never
    // removes material. Same per-voxel color/union rules as stampStrokeTubeFlat.
    // `mp.height`/`mp.tip` are unused (the tube's `flat` sets the height).
    void stampStrokeTubeMetaball(const sdf::Vec *pts, int n, const sdf::Vec &nrm,
                                 const float *radiiWide, float flat,
                                 const MetaParams &mp, uint32_t rgba, float hardness);

    // Transition mode ("flexible sheet"). The 2D stroke raster is the footprint
    // (1:1, like stampRegion): only the region actually drawn is touched. The base
    // is the camera plane, but its depth varies smoothly (Shepard) to fit the
    // contour contacts of the new piece that land on the existing piece, so the
    // plate (region extruded +-halfThick) is placed ON that sheet (straddling it,
    // no burial) and UNIONed (fuses) with the piece. `edt` is the mask EDT in
    // PIXELS (negative inside), `mw x mh` its size; `xf` the screen<->model
    // projection (as stampRegion); `nrm` the view normal in model space; `contacts`
    // the contour contacts (screen px + depth along nrm), `nContacts` their count.
    // Per voxel: `sheet = bilinear(Shepard grid, sx,sy)`, `along = dot(p,nrm) -
    // sheet` (exact signed distance to the height field), `lat = edtPx *
    // worldPerPx` (lateral distance, negative inside), `cover = -lat` (1:1 EDT
    // footprint, >0 only inside the mask). `carveFront = smin(along, cover,
    // falloff)` folds the front back to the sheet, `dPiece = (oldD<kEmpty) ?
    // max(oldD, carveFront) : kEmpty` (only where there is piece), `dBody =
    // smax(max(-ht-along, along), -cover, falloff)` (one-sided slab [−ht,0] stradd-
    // ling the sheet, 1:1), `dNew = clEmpty(smin(dPiece, dBody, falloff))`. Color:
    // the new mass and the exposed sheet get the stroke color (opaque) / source-over
    // (translucent); the piece keeps its color where it was already solid. Bricks
    // come from the mask bbox AABB (as stampRegion); depth<=0 or a projection
    // outside the mask is skipped. `halfThick` is the plate half-thickness;
    // `falloff` is the Shepard falloff radius (0 = rigid sheet). No contacts ->
    // the sheet stays on the cursor plane (the caller guarantees >=1 contact).
    void stampRegionTransition(const float *edt, int mw, int mh, const RegionXform &xf,
                               const sdf::Vec &nrm, const SheetContact *contacts, int nContacts,
                               float halfThick, float falloff, uint32_t rgba, float hardness);

    // Metaball mode ("metaball paste"). Like stampRegionTransition the 2D stroke
    // raster is the footprint (1:1) and a Shepard height field (with the camera
    // plane as a fixed prior, so it ALWAYS sticks) places the seeds, but the body
    // is the iso-surface of a sum of compact polynomial kernels (Wyvill) instead
    // of a height-field slab. Each 2D seed is projected onto the sheet (glued to
    // the piece) and half-buried; the summed potential F(p) = sum_i (1 - r_i^2/R_i^2)^3
    // is converted to a pseudo-distance d = (threshold - F)/|grad F| (clamped to
    // the halo). The body is purely ADDITIVE: dNew = smin(oldD, dBody, falloff), so
    // it never removes material or bores holes. `precision >= 0.5` intersects the
    // body with the exact region silhouette (`smax(dBody, dPrecise, edge)`, where
    // dPrecise = lateral EDT + base at/under the sheet + optional flat top), so the
    // footprint is 1:1 with a small edge fillet; otherwise the metaball is free to
    // bulge organically. `tip != Sphere` clips the top at `height` above the sheet
    // (flat top). `edt` is the mask EDT in PIXELS
    // (negative inside), `mw x mh` its size; `xf` the screen<->model projection;
    // `nrm` the view normal in model space; `contacts` the contour contacts (screen
    // px + depth along nrm); `seeds` the 2D seeds (screen px + radius px).
    // Bricks come from the mask bbox AABB grown by the seed support + halo; a
    // per-brick seed list (CSR) keeps the kernel sum local. Never returns early on
    // the contact count (0 contacts is valid) or the seed count (empty -> no-op).
    void stampRegionMetaball(const float *edt, int mw, int mh, const RegionXform &xf,
                             const sdf::Vec &nrm, const SheetContact *contacts, int nContacts,
                             float cursorPlaneD, const MetaSeed2D *seeds, int nSeeds,
                             const MetaParams &mp, uint32_t rgba, float hardness);

    // Smooth (metaball-like) union radius for the stroke/tube/region stamps.
    // 0 keeps the exact hard union (min); >0 blends the new shape into the
    // existing surface with a C1 fillet of that radius (world units). It does
    // not change the stroke/tube path or footprint, only the union.
    void setMergeRadius(float r) { m_mergeRadius = std::max(0.0f, r); }
    float mergeRadius() const { return m_mergeRadius; }

    // Color-only stroke: source-over blend onto voxels whose |dist| is within the
    // surface band. Does not write distance (no shape union / mass). Skips empty
    // space and interior voxels; only allocates a brick when a surface voxel is
    // actually recolored.
    void paintStroke(const sdf::Vec *pts, int n, const sdf::Vec &nrm, float planeD, float halfWidth,
                     float halfThick, uint32_t rgba, float hardness);

    // Bulk restore (project load): insert/replace one brick by its packed key
    // WITHOUT marking it dirty, growing the AABB from the brick coordinates
    // with the same formula as ensureBrick(). The caller is responsible for
    // key uniqueness and for clearDirty() afterwards if needed.
    void restoreBrick(int64_t key, const Brick &brick);

    const std::unordered_map<int64_t, Brick> &bricks() const { return m_bricks; }
    const sdf::Vec &boundsMin() const { return m_bmin; }
    const sdf::Vec &boundsMax() const { return m_bmax; }

    // Bricks modified since the last clearDirty() (distance or color). The GPU
    // upload consumes only these, so a stroke never triggers a full re-upload.
    const std::unordered_set<int64_t> &dirtyBricks() const { return m_dirty; }
    void clearDirty() { m_dirty.clear(); }

    // Conservative minimum distance over one brick (for the coarse skip image).
    static float brickMinDist(const Brick &b);

    // Test instrumentation: number of segment-voxel SDF evaluations performed by
    // the last stroke(s) since resetSegEvals(). One unit == one capsule segment
    // evaluated at one voxel; used by tests/sdf_stroke_commit_gate.cpp to assert
    // the commit cost stays local (no O(n) blowup on self-approaching strokes).
    void     resetSegEvals() { m_segEvals = 0; m_maxBrickSeg = 0; m_visitedBricks = 0; }
    uint64_t segEvals() const { return m_segEvals; }
    // Largest number of segments attributed to a single brick during the last
    // stroke(s); the old contiguous-range scheme made this ~n on self-approaching
    // strokes, the per-brick lists keep it local.
    uint32_t maxBrickSeg() const { return m_maxBrickSeg; }
    // Number of bricks visited (512 voxels processed each) by the last stroke(s).
    uint64_t visitedBricks() const { return m_visitedBricks; }

    // Brick key packing (21 signed bits per axis, two's complement) used by both
    // the sparse map and the GPU indirection so addressing matches the CPU.
    static int64_t packBrickKey(int bx, int by, int bz);
    static void    unpackBrickKey(int64_t key, int &bx, int &by, int &bz);

private:
    std::unordered_map<int64_t, Brick> m_bricks;
    std::unordered_set<int64_t> m_dirty;
    uint64_t m_segEvals = 0; // test instrumentation (see segEvals())
    uint32_t m_maxBrickSeg = 0; // test instrumentation (see maxBrickSeg())
    uint64_t m_visitedBricks = 0; // test instrumentation (see visitedBricks())
    sdf::Vec m_bmin{0.0f, 0.0f, 0.0f};
    sdf::Vec m_bmax{0.0f, 0.0f, 0.0f};
    bool m_boundsValid = false;
    float m_mergeRadius = 0.0f; // smooth-union fillet radius (0 = hard min)
};
