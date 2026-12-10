#pragma once

#include "sdf_volume.hpp"
#include "splat_layers.hpp"

#include <cstdint>
#include <span>
#include <string>
#include <vector>

// Project persistence codec for `.yousplash` files (format v3). Qt-free and
// Vulkan-free so tests/project_gate.cpp can validate the round-trip without
// the app. All integers/floats are written little-endian field by field
// (never struct dumps) for Linux/Windows portability.
//
// Layout (see ARCH.md "Project files"):
//   header: magic "YOUPROJ\0", formatVersion u32, flags u32, headerSize u32,
//           sectionCount u32, headerCrc32 u32 (over the preceding 24 bytes)
//   sections, each: id u32, payloadLen u64, crc32 u32, payload bytes
//     1 = metadata: layerCount u32, activeLayer u32, nextLayerId u32,
//                   splatSeed u32, then opaque metadata bytes (JSON owned by
//                   the app layer; the codec treats them as opaque)
//     2 = layer (repeated in layer-list order): nameLen u32 + UTF-8 name,
//                   visible u8, hit u8, splatCount u32, splatCount x 20 float32 LE,
//                   mergeRadius f32, brickCount u32, per brick: key i64 LE,
//                   dist[kBrick^3] f32 LE, color[kBrick^3] u32 LE
//     3 = end: zero-length terminator (trailing bytes are an error)
//
// Writing is deterministic for a given ProjectData: splats are written in
// vector order (the app collects them bucket-by-bucket with cell keys sorted
// ascending), bricks are sorted by key ascending here. Re-serializing
// deserialized data is byte-identical.

inline constexpr uint32_t kProjectFormatVersion = 3;

enum class ProjectError {
    None,
    BadMagic,
    BadHeaderCrc,
    UnsupportedVersion,
    Truncated,
    BadSectionCrc,
    InvalidData,
};

// Human-readable (English, codec-level) message for an error code. The app
// layer maps codes to localized strings with tr().
const char *projectErrorMessage(ProjectError error);

// Error result carrying both the code and a message (convenience overload).
struct ProjectErrorInfo {
    ProjectError code = ProjectError::None;
    std::string message;
    bool ok() const { return code == ProjectError::None; }
};

struct ProjectOracleBrick {
    int64_t key = 0;
    SdfVolume::Brick brick{};
};

struct ProjectLayerData {
    std::string name;
    bool visible = true;
    bool hit = true;
    std::vector<Splat> splats;
    std::vector<ProjectOracleBrick> oracleBricks;
    float mergeRadius = 0.0f;
};

struct ProjectData {
    std::vector<ProjectLayerData> layers;
    uint32_t layerCount = 0; // == layers.size() (kept in sync by the codec)
    uint32_t activeLayer = 0;
    uint32_t nextLayerId = 1;
    uint32_t splatSeed = 0;
    // Opaque app-owned bytes (JSON settings in the app layer). Stored after
    // the fixed metadata prefix (layerCount/active/nextLayerId/splatSeed).
    std::vector<uint8_t> metadataBytes;
};

// CRC32 (IEEE, reflected polynomial 0xEDB88320), exposed for tests/tools.
uint32_t projectCrc32(const uint8_t *data, size_t len);

// Serialize (deterministic; bricks sorted by key). Does not validate the
// finite/cap invariants of the payload data itself - those are enforced on
// load - so tests can craft invalid files through this writer.
std::vector<uint8_t> serializeProject(const ProjectData &data);

// Strict transactional deserialize: on any error returns false, sets the
// error (and message via the ProjectErrorInfo overload) and leaves `out`
// untouched (no partial ProjectData).
bool deserializeProject(std::span<const uint8_t> data, ProjectData &out,
                        ProjectError &error);
bool deserializeProject(std::span<const uint8_t> data, ProjectData &out,
                        ProjectErrorInfo &error);

// Snapshot a SplatLayers into ProjectData: layers in list order, splats per
// layer bucket-by-bucket with cell keys sorted ascending (within-bucket
// order preserved), oracle bricks sorted by key. activeLayer/nextLayerId
// come from the layers; splatSeed/metadataBytes are left for the caller.
ProjectData collectProjectData(const SplatLayers &layers);

// Build a SplatLayers from ProjectData (restore by current splat position,
// oracle bricks restored without dirty state, then relayout()). Returns
// false without touching `layers` when the data is invalid (no layers,
// active index out of range, total splats over cap, non-finite floats,
// duplicate brick keys, negative merge radius).
bool restoreProjectLayers(SplatLayers &layers, const ProjectData &data);
