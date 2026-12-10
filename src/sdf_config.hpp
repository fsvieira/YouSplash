#pragma once

// Single source of truth for the SDF grid constants shared between C++ and GLSL.
// The GLSL side receives these via a uniform buffer (see shaders/raymarch.frag);
// the fixed sizes below are compiled into C++ only, so C++ and GLSL cannot desync
// on them (the shader derives everything from the UBO).
namespace sdfcfg {

// --- Voxel grid -------------------------------------------------------------
// Target resolution: a minimal stroke (kThickness = 0.02 world) spans ~8 voxels
// across (0.02 / 0.0025 = 8), the floor below which the field starts to alias
// (validated by tests/sdf_volume_gate.cpp). The grid is deliberately kept as
// coarse as that bound allows: the brick count for a full-screen gesture grows as
// 1 / voxelSize^2, and it is the atlas brick budget (maxImageDimension3D / kBrick)
// that caps how large a drawing can be. At the old 0.0015 a full-screen thick
// stroke overshot the 65536-brick atlas cap and exhausted memory.
inline constexpr float kVoxelSize = 0.0025f;           // world units per voxel
inline constexpr int   kBrick     = 8;                 // brick side (allocation granularity)

// Bounded empty-space sentinel + halo. Stored distances are clamped to
// [-kEmpty, +kEmpty]; every stroke writes a distance halo of kHalo voxels around
// the surface so the normal stencil / sphere tracing never mixes a true distance
// with a far sentinel. Unallocated space beyond the halo reads kEmpty, which
// equals the true distance at the halo edge -> the field is continuous.
inline constexpr int   kHalo      = 4;                 // halo depth in voxels
inline constexpr float kEmpty     = kHalo * kVoxelSize; // bounded empty-space distance

// CPU sphere-trace / picking constants, rescaled to the new voxel size.
inline constexpr int   kMaxSteps  = 2048;              // max CPU sphere-trace iterations
inline constexpr float kEps       = 0.5f * kVoxelSize;  // surface hit threshold
inline constexpr float kSurfBand  = 1.75f * kVoxelSize; // |dist| band treated as "surface" for picking

// --- GPU sparse structures --------------------------------------------------
// There is no fixed virtual grid any more. The brick coord -> atlas slot mapping
// is a CPU-built open-addressing hash table uploaded as an SSBO. The GPU atlas is
// a fixed-capacity *cache of the resident set* (bricks visible in the frustum plus
// a neighborhood around the work cursor); the CPU SdfVolume stays the complete
// source of truth and never evicts. See the streaming block below.
inline constexpr int   kAtlasTile   = kBrick;          // one kBrick^3 tile per atlas slot

// Brick/coarse hash table: power-of-two capacity, grown by doubling when the
// load factor exceeds kHashLoadFactor (i.e. when occupied * 2 > cap). The shader
// probes with linear probing up to kMaxProbe slots; a longer chain would be a
// silent miss, so the gate test verifies the observed max probe stays well under.
inline constexpr int   kInitialHashCap = 1024;         // initial entries (power of two)
inline constexpr float kHashLoadFactor = 0.5f;         // grow when occupied / cap > this
inline constexpr int   kMaxProbe       = 64;           // max linear-probe slots in GLSL

// Growing atlas: initial tile grid T -> atlasW = T * kBrick. Grown (T *= 2) when
// the next slot would exceed T^2, up to maxImageDimension3D / kBrick.
inline constexpr int   kInitialAtlasTileGrid = 64;     // tiles per atlas axis

// --- Working-set streaming (atlas as a cache) -------------------------------
// The GPU atlas has a FIXED capacity of resident brick slots (a T x T tile grid
// with T = ceil(sqrt(kResidentBrickBudget))). Each frame the resident set is
// recomputed as the bricks whose world AABB intersects the camera frustum (grown
// by kResidencyMargin) OR whose center lies within kWorkRadius of the work cursor.
// When the resident set exceeds the budget, the bricks farthest from the cursor
// are evicted first (never the ones being painted); freed slots are reused through
// a free-list, so the atlas never grows nor re-uploads globally.
inline constexpr int   kResidentBrickBudget = 64 * 1024; // resident brick slots (soft cap)
inline constexpr float kWorkRadius        = 0.25f;       // world radius kept resident around the cursor
inline constexpr float kResidencyMargin   = 0.10f;       // world frustum expansion (avoids edge popping)

// --- Per-pixel LOD ----------------------------------------------------------
// Three quality bands by world ray distance t (the model matrix has no scale, so t
// is a world-distance proxy):
//   t <  kLodStart          -> near: full (Newton x2 + gradient + trilinear + fresnel)
//   kLodStart <= t < kLodEnd -> mid : gradient + trilinear, no Newton, no fresnel
//   t >= kLodEnd            -> far : view normal + nearest color + cheap diffuse
// The mid band removes the hard quality pop the old binary switch had at kLodStart.
// Both thresholds are passed to the shader via the UBO (lodParams.x/.y).
inline constexpr float kLodStart          = 4.0f;
inline constexpr float kLodEnd            = 10.0f;

// --- Glue mode v3 (multi-plane segmentation + representation margin) --------
// The glue commit (commitGlueStroke) segments the contact set into dominant
// planes instead of a single mean plane. A contact belongs to a plane when its
// projection along the plane normal is within `kGluePlaneMargin` of the plane
// (the inlier/representation threshold) AND its normal is within `kGluePlaneAngleCos`
// of the seed normal. Patches smaller than `kGlueMinPlaneContacts` contacts are
// treated as outliers and never seed a plane. The margin (~3 voxels at kVoxelSize)
// also acts as the smoothPositions dead-zone so free points already within the
// margin of their target are not perturbed.
inline constexpr float kGluePlaneMargin      = 0.0075f; // ~3 voxels; inlier threshold
inline constexpr float kGluePlaneAngleCos    = 0.966f;  // cos(15 deg); max normal spread
inline constexpr int   kGlueMinPlaneContacts = 3;       // min contacts for a plane to count

// Max depth the free tail may stretch away from the nearest existing contact.
// A free point whose target plane sits farther than this in depth is clamped back
// to the contact's depth: the mass only extends sideways at the depth of material
// that already exists, so it never bridges a void to a far (back) surface. Also the
// "minimum planes" filter: planes farther than this from the dominant plane are
// treated as a separate object and never targeted. ~8 voxels.
inline constexpr float kGlueMaxDepthStretch  = 0.02f;

// --- Coarse empty-space skip / LOD -----------------------------------------
// One coarse cell aggregates kCoarseAgg^3 brick cells and stores a conservative
// minimum distance over them; rays step by it while it is positive. The coarse
// index is a second sparse hash table keyed by the coarse coord.
inline constexpr int   kCoarseAgg = 16;                // bricks per coarse cell edge

} // namespace sdfcfg
