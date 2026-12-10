#include "project_io.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <unordered_set>

namespace {

constexpr char kMagic[8] = {'Y', 'O', 'U', 'P', 'R', 'O', 'J', '\0'};
constexpr uint32_t kHeaderSize = 28; // magic + 5 x u32
constexpr uint32_t kSectionMetadata = 1;
constexpr uint32_t kSectionLayer = 2;
constexpr uint32_t kSectionEnd = 3;
constexpr size_t kBrickVoxels = size_t(sdfcfg::kBrick) * sdfcfg::kBrick * sdfcfg::kBrick;
constexpr size_t kSplatBytes = 20 * sizeof(float);
constexpr size_t kBrickBytes = sizeof(int64_t) + kBrickVoxels * sizeof(float) +
                               kBrickVoxels * sizeof(uint32_t);

// --- CRC32 (IEEE) ------------------------------------------------------------
struct CrcTable {
    std::array<uint32_t, 256> t{};
    CrcTable() {
        for (uint32_t i = 0; i < 256; ++i) {
            uint32_t c = i;
            for (int k = 0; k < 8; ++k)
                c = (c & 1) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
            t[i] = c;
        }
    }
};
const CrcTable &crcTable() {
    static const CrcTable table;
    return table;
}

// --- Little-endian writers ---------------------------------------------------
void putU32(std::vector<uint8_t> &out, uint32_t v) {
    out.push_back(uint8_t(v & 0xFF));
    out.push_back(uint8_t((v >> 8) & 0xFF));
    out.push_back(uint8_t((v >> 16) & 0xFF));
    out.push_back(uint8_t((v >> 24) & 0xFF));
}
void putU64(std::vector<uint8_t> &out, uint64_t v) {
    for (int i = 0; i < 8; ++i)
        out.push_back(uint8_t((v >> (8 * i)) & 0xFF));
}
void putI64(std::vector<uint8_t> &out, int64_t v) {
    putU64(out, static_cast<uint64_t>(v));
}
void putF32(std::vector<uint8_t> &out, float v) {
    uint32_t bits = 0;
    std::memcpy(&bits, &v, sizeof(bits));
    putU32(out, bits);
}
void putBytes(std::vector<uint8_t> &out, const uint8_t *p, size_t n) {
    if (n > 0)
        out.insert(out.end(), p, p + n);
}

// --- Bounds-checked reader over one payload ----------------------------------
struct Reader {
    const uint8_t *p = nullptr;
    size_t len = 0;
    size_t pos = 0;

    size_t remaining() const { return len - pos; }
    bool getU8(uint8_t &v) {
        if (remaining() < 1)
            return false;
        v = p[pos++];
        return true;
    }
    bool getU32(uint32_t &v) {
        if (remaining() < 4)
            return false;
        v = uint32_t(p[pos]) | (uint32_t(p[pos + 1]) << 8) | (uint32_t(p[pos + 2]) << 16) |
            (uint32_t(p[pos + 3]) << 24);
        pos += 4;
        return true;
    }
    bool getU64(uint64_t &v) {
        if (remaining() < 8)
            return false;
        v = 0;
        for (int i = 0; i < 8; ++i)
            v |= uint64_t(p[pos + size_t(i)]) << (8 * i);
        pos += 8;
        return true;
    }
    bool getI64(int64_t &v) {
        uint64_t u = 0;
        if (!getU64(u))
            return false;
        std::memcpy(&v, &u, sizeof(v));
        return true;
    }
    bool getF32(float &v) {
        uint32_t bits = 0;
        if (!getU32(bits))
            return false;
        std::memcpy(&v, &bits, sizeof(v));
        return true;
    }
    bool getBytes(const uint8_t *&ptr, size_t n) {
        if (remaining() < n)
            return false;
        ptr = p + pos;
        pos += n;
        return true;
    }
};

uint32_t readU32At(const uint8_t *p) {
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) |
           (uint32_t(p[3]) << 24);
}
uint64_t readU64At(const uint8_t *p) {
    uint64_t v = 0;
    for (int i = 0; i < 8; ++i)
        v |= uint64_t(p[i]) << (8 * i);
    return v;
}
void writeU32At(uint8_t *p, uint32_t v) {
    p[0] = uint8_t(v & 0xFF);
    p[1] = uint8_t((v >> 8) & 0xFF);
    p[2] = uint8_t((v >> 16) & 0xFF);
    p[3] = uint8_t((v >> 24) & 0xFF);
}

void appendSection(std::vector<uint8_t> &out, uint32_t id, const std::vector<uint8_t> &payload) {
    putU32(out, id);
    putU64(out, uint64_t(payload.size()));
    putU32(out, projectCrc32(payload.data(), payload.size()));
    putBytes(out, payload.data(), payload.size());
}

bool splatFinite(const Splat &sp) {
    const float *f = reinterpret_cast<const float *>(&sp);
    // Splat is 20 packed floats in declaration order; validate via the named
    // fields instead of relying on layout beyond the documented order.
    (void)f;
    const float all[20] = {sp.pos[0], sp.pos[1], sp.pos[2], sp.scale[0], sp.scale[1], sp.scale[2],
                           sp.quat[0], sp.quat[1], sp.quat[2], sp.quat[3], sp.rgb[0], sp.rgb[1],
                           sp.rgb[2], sp.opacity, sp.falloff, sp.normal[0], sp.normal[1],
                           sp.normal[2], sp.ao, sp.relief};
    for (float v : all)
        if (!std::isfinite(v))
            return false;
    return true;
}

} // namespace

const char *projectErrorMessage(ProjectError error) {
    switch (error) {
    case ProjectError::None:               return "no error";
    case ProjectError::BadMagic:           return "not a YouSplash project file (bad magic)";
    case ProjectError::BadHeaderCrc:       return "corrupt project file (header checksum mismatch)";
    case ProjectError::UnsupportedVersion: return "unsupported project file version";
    case ProjectError::Truncated:          return "project file is truncated";
    case ProjectError::BadSectionCrc:      return "corrupt project file (section checksum mismatch)";
    case ProjectError::InvalidData:        return "project file contains invalid data";
    }
    return "unknown project file error";
}

uint32_t projectCrc32(const uint8_t *data, size_t len) {
    uint32_t c = 0xFFFFFFFFu;
    const auto &t = crcTable().t;
    for (size_t i = 0; i < len; ++i)
        c = t[(c ^ data[i]) & 0xFF] ^ (c >> 8);
    return c ^ 0xFFFFFFFFu;
}

std::vector<uint8_t> serializeProject(const ProjectData &data) {
    std::vector<uint8_t> out;
    size_t estimate = kHeaderSize + 16 + 16; // header + metadata prefix + end
    for (const ProjectLayerData &L : data.layers)
        estimate += 16 + 4 + L.name.size() + 1 + 1 + 4 + L.splats.size() * kSplatBytes + 4 + 4 +
                    L.oracleBricks.size() * kBrickBytes;
    out.reserve(estimate);

    // Header (CRC patched at the end over the first 24 bytes).
    out.insert(out.end(), kMagic, kMagic + 8);
    putU32(out, kProjectFormatVersion);
    putU32(out, 0); // flags
    putU32(out, kHeaderSize);
    const uint32_t sectionCount = uint32_t(1 + data.layers.size() + 1);
    putU32(out, sectionCount);
    putU32(out, 0); // header CRC placeholder
    writeU32At(out.data() + 24, projectCrc32(out.data(), 24));

    // Metadata section.
    {
        std::vector<uint8_t> payload;
        payload.reserve(16 + data.metadataBytes.size());
        putU32(payload, uint32_t(data.layers.size()));
        putU32(payload, data.activeLayer);
        putU32(payload, data.nextLayerId);
        putU32(payload, data.splatSeed);
        putBytes(payload, data.metadataBytes.data(), data.metadataBytes.size());
        appendSection(out, kSectionMetadata, payload);
    }

    // Layer sections.
    for (const ProjectLayerData &L : data.layers) {
        std::vector<uint8_t> payload;
        payload.reserve(4 + L.name.size() + 1 + 1 + 4 + L.splats.size() * kSplatBytes + 4 + 4 +
                        L.oracleBricks.size() * kBrickBytes);
        putU32(payload, uint32_t(L.name.size()));
        putBytes(payload, reinterpret_cast<const uint8_t *>(L.name.data()), L.name.size());
        payload.push_back(L.visible ? uint8_t(1) : uint8_t(0));
        payload.push_back(L.hit ? uint8_t(1) : uint8_t(0));
        putU32(payload, uint32_t(L.splats.size()));
        for (const Splat &sp : L.splats) {
            const float fields[20] = {sp.pos[0], sp.pos[1], sp.pos[2], sp.scale[0], sp.scale[1],
                                      sp.scale[2], sp.quat[0], sp.quat[1], sp.quat[2], sp.quat[3],
                                      sp.rgb[0], sp.rgb[1], sp.rgb[2], sp.opacity, sp.falloff,
                                      sp.normal[0], sp.normal[1], sp.normal[2], sp.ao, sp.relief};
            for (float v : fields)
                putF32(payload, v);
        }
        putF32(payload, L.mergeRadius);
        // Deterministic: bricks sorted by key ascending (stable for crafted
        // duplicates, which the reader then rejects).
        std::vector<ProjectOracleBrick> bricks = L.oracleBricks;
        std::stable_sort(bricks.begin(), bricks.end(),
                         [](const ProjectOracleBrick &a, const ProjectOracleBrick &b) {
                             return a.key < b.key;
                         });
        putU32(payload, uint32_t(bricks.size()));
        for (const ProjectOracleBrick &b : bricks) {
            putI64(payload, b.key);
            for (size_t i = 0; i < kBrickVoxels; ++i)
                putF32(payload, b.brick.dist[i]);
            for (size_t i = 0; i < kBrickVoxels; ++i)
                putU32(payload, b.brick.color[i]);
        }
        appendSection(out, kSectionLayer, payload);
    }

    // End section.
    appendSection(out, kSectionEnd, {});
    return out;
}

bool deserializeProject(std::span<const uint8_t> data, ProjectData &out, ProjectError &error) {
    ProjectErrorInfo info;
    const bool ok = deserializeProject(data, out, info);
    error = info.code;
    return ok;
}

bool deserializeProject(std::span<const uint8_t> data, ProjectData &out, ProjectErrorInfo &error) {
    auto fail = [&error](ProjectError code, const char *message) {
        error.code = code;
        error.message = message;
        return false;
    };

    if (data.size() < 8)
        return fail(ProjectError::Truncated, "file is too small to be a project");
    if (std::memcmp(data.data(), kMagic, 8) != 0)
        return fail(ProjectError::BadMagic, projectErrorMessage(ProjectError::BadMagic));
    if (data.size() < kHeaderSize)
        return fail(ProjectError::Truncated, "file header is truncated");

    const uint32_t storedHeaderCrc = readU32At(data.data() + 24);
    if (projectCrc32(data.data(), 24) != storedHeaderCrc)
        return fail(ProjectError::BadHeaderCrc, projectErrorMessage(ProjectError::BadHeaderCrc));

    const uint32_t version = readU32At(data.data() + 8);
    const uint32_t flags = readU32At(data.data() + 12);
    const uint32_t headerSize = readU32At(data.data() + 16);
    const uint32_t sectionCount = readU32At(data.data() + 20);
    if (version != kProjectFormatVersion)
        return fail(ProjectError::UnsupportedVersion,
                    projectErrorMessage(ProjectError::UnsupportedVersion));
    if (flags != 0)
        return fail(ProjectError::InvalidData, "project file uses unsupported feature flags");
    if (headerSize != kHeaderSize)
        return fail(ProjectError::InvalidData, "project file has an unsupported header size");
    if (sectionCount == 0)
        return fail(ProjectError::InvalidData, "project file has no sections");

    ProjectData tmp;
    uint32_t metaLayerCount = 0;
    bool haveMetadata = false;
    bool haveEnd = false;
    uint32_t sectionsSeen = 0;
    uint64_t totalSplats = 0;
    size_t offset = kHeaderSize;

    while (!haveEnd) {
        if (offset >= data.size())
            return fail(ProjectError::Truncated, "project file ends before its end section");
        if (data.size() - offset < 16)
            return fail(ProjectError::Truncated, "project file section header is truncated");
        const uint32_t id = readU32At(data.data() + offset);
        const uint64_t payloadLen = readU64At(data.data() + offset + 4);
        const uint32_t crc = readU32At(data.data() + offset + 12);
        const size_t payloadStart = offset + 16;
        if (payloadLen > uint64_t(data.size() - payloadStart))
            return fail(ProjectError::Truncated, "project file section payload is truncated");
        const uint8_t *payload = data.data() + payloadStart;
        const size_t plen = size_t(payloadLen);
        if (projectCrc32(payload, plen) != crc)
            return fail(ProjectError::BadSectionCrc,
                        projectErrorMessage(ProjectError::BadSectionCrc));
        ++sectionsSeen;

        if (id == kSectionMetadata) {
            if (haveMetadata)
                return fail(ProjectError::InvalidData, "duplicate metadata section");
            if (sectionsSeen != 1)
                return fail(ProjectError::InvalidData, "metadata section is not first");
            Reader r{payload, plen, 0};
            uint32_t active = 0, nextId = 0, seed = 0;
            if (!r.getU32(metaLayerCount) || !r.getU32(active) || !r.getU32(nextId) ||
                !r.getU32(seed))
                return fail(ProjectError::InvalidData, "metadata section is too short");
            if (metaLayerCount < 1)
                return fail(ProjectError::InvalidData, "project has no layers");
            if (nextId < 1 || nextId > uint32_t(std::numeric_limits<int>::max()))
                return fail(ProjectError::InvalidData, "project has an invalid next layer id");
            tmp.activeLayer = active;
            tmp.nextLayerId = nextId;
            tmp.splatSeed = seed;
            const uint8_t *json = nullptr;
            const size_t jsonLen = r.remaining();
            if (jsonLen > 0 && !r.getBytes(json, jsonLen))
                return fail(ProjectError::InvalidData, "metadata section is truncated");
            tmp.metadataBytes.assign(json, json + jsonLen);
            haveMetadata = true;
        } else if (id == kSectionLayer) {
            if (!haveMetadata)
                return fail(ProjectError::InvalidData, "layer section before metadata");
            Reader r{payload, plen, 0};
            ProjectLayerData layer;
            uint32_t nameLen = 0;
            if (!r.getU32(nameLen))
                return fail(ProjectError::InvalidData, "layer section is too short");
            const uint8_t *namePtr = nullptr;
            if (!r.getBytes(namePtr, nameLen))
                return fail(ProjectError::InvalidData, "layer name overruns its section");
            layer.name.assign(reinterpret_cast<const char *>(namePtr), nameLen);
            uint8_t vis = 0;
            if (!r.getU8(vis))
                return fail(ProjectError::InvalidData, "layer section is truncated");
            if (vis > 1)
                return fail(ProjectError::InvalidData, "layer visibility byte is invalid");
            layer.visible = vis != 0;
            uint8_t hitByte = 0;
            if (!r.getU8(hitByte))
                return fail(ProjectError::InvalidData, "layer section is truncated");
            if (hitByte > 1)
                return fail(ProjectError::InvalidData, "layer hit byte is invalid");
            layer.hit = hitByte != 0;
            uint32_t splatCount = 0;
            if (!r.getU32(splatCount))
                return fail(ProjectError::InvalidData, "layer section is truncated");
            // Overflow-safe fit check before allocating anything (uint64
            // multiplication cannot overflow: splatCount is a u32).
            if (uint64_t(splatCount) * kSplatBytes > uint64_t(r.remaining()))
                return fail(ProjectError::InvalidData, "splat data overruns its section");
            totalSplats += splatCount;
            if (totalSplats > uint64_t(splatcfg::kMaxSplats))
                return fail(ProjectError::InvalidData, "project exceeds the splat cap");
            layer.splats.reserve(splatCount);
            for (uint32_t i = 0; i < splatCount; ++i) {
                float f[20];
                for (float &v : f) {
                    if (!r.getF32(v))
                        return fail(ProjectError::InvalidData, "splat data is truncated");
                    if (!std::isfinite(v))
                        return fail(ProjectError::InvalidData, "splat contains a non-finite value");
                }
                Splat sp{};
                sp.pos[0] = f[0]; sp.pos[1] = f[1]; sp.pos[2] = f[2];
                sp.scale[0] = f[3]; sp.scale[1] = f[4]; sp.scale[2] = f[5];
                sp.quat[0] = f[6]; sp.quat[1] = f[7]; sp.quat[2] = f[8]; sp.quat[3] = f[9];
                sp.rgb[0] = f[10]; sp.rgb[1] = f[11]; sp.rgb[2] = f[12];
                sp.opacity = f[13];
                sp.falloff = f[14];
                sp.normal[0] = f[15]; sp.normal[1] = f[16]; sp.normal[2] = f[17];
                sp.ao = f[18];
                sp.relief = f[19];
                layer.splats.push_back(sp);
            }
            float mergeRadius = 0.0f;
            if (!r.getF32(mergeRadius))
                return fail(ProjectError::InvalidData, "layer section is truncated");
            if (!std::isfinite(mergeRadius) || mergeRadius < 0.0f)
                return fail(ProjectError::InvalidData, "layer merge radius is invalid");
            layer.mergeRadius = mergeRadius;
            uint32_t brickCount = 0;
            if (!r.getU32(brickCount))
                return fail(ProjectError::InvalidData, "layer section is truncated");
            if (uint64_t(brickCount) * kBrickBytes > uint64_t(r.remaining()))
                return fail(ProjectError::InvalidData, "oracle brick data overruns its section");
            layer.oracleBricks.reserve(brickCount);
            std::unordered_set<int64_t> seenKeys;
            seenKeys.reserve(brickCount * 2 + 1);
            for (uint32_t i = 0; i < brickCount; ++i) {
                ProjectOracleBrick brick;
                if (!r.getI64(brick.key))
                    return fail(ProjectError::InvalidData, "oracle brick data is truncated");
                if (!seenKeys.insert(brick.key).second)
                    return fail(ProjectError::InvalidData, "duplicate oracle brick key in a layer");
                for (size_t k = 0; k < kBrickVoxels; ++k) {
                    if (!r.getF32(brick.brick.dist[k]) || !std::isfinite(brick.brick.dist[k]))
                        return fail(ProjectError::InvalidData,
                                    "oracle brick contains a non-finite distance");
                }
                for (size_t k = 0; k < kBrickVoxels; ++k) {
                    if (!r.getU32(brick.brick.color[k]))
                        return fail(ProjectError::InvalidData, "oracle brick data is truncated");
                }
                layer.oracleBricks.push_back(brick);
            }
            if (r.remaining() != 0)
                return fail(ProjectError::InvalidData, "trailing bytes inside a layer section");
            std::stable_sort(layer.oracleBricks.begin(), layer.oracleBricks.end(),
                             [](const ProjectOracleBrick &a, const ProjectOracleBrick &b) {
                                 return a.key < b.key;
                             });
            tmp.layers.push_back(std::move(layer));
        } else if (id == kSectionEnd) {
            if (plen != 0)
                return fail(ProjectError::InvalidData, "end section is not empty");
            haveEnd = true;
        } else {
            return fail(ProjectError::InvalidData, "unknown section in project file");
        }
        offset = payloadStart + plen;
    }

    if (offset != data.size())
        return fail(ProjectError::InvalidData, "trailing bytes after the end section");
    if (!haveMetadata)
        return fail(ProjectError::InvalidData, "project file has no metadata section");
    if (sectionsSeen != sectionCount)
        return fail(ProjectError::InvalidData, "project file section count does not match header");
    if (tmp.layers.size() != metaLayerCount)
        return fail(ProjectError::InvalidData, "project layer count does not match metadata");
    if (tmp.layers.empty())
        return fail(ProjectError::InvalidData, "project has no layers");
    if (tmp.activeLayer >= tmp.layers.size())
        return fail(ProjectError::InvalidData, "active layer index is out of range");

    tmp.layerCount = uint32_t(tmp.layers.size());
    out = std::move(tmp);
    error.code = ProjectError::None;
    error.message.clear();
    return true;
}

ProjectData collectProjectData(const SplatLayers &layers) {
    ProjectData data;
    data.activeLayer = uint32_t(layers.activeIndex());
    data.nextLayerId = uint32_t(layers.nextLayerId());
    data.layers.reserve(layers.count());
    for (size_t i = 0; i < layers.count(); ++i) {
        const SplatLayer &L = layers.layer(i);
        ProjectLayerData layer;
        layer.name = L.name;
        layer.visible = L.visible;
        layer.hit = L.hit;
        layer.mergeRadius = L.oracle.mergeRadius();
        // Splats: bucket-by-bucket with cell keys sorted ascending.
        std::vector<int64_t> keys;
        keys.reserve(L.volume.buckets().size());
        for (const auto &kv : L.volume.buckets())
            keys.push_back(kv.first);
        std::sort(keys.begin(), keys.end());
        size_t total = 0;
        for (int64_t k : keys)
            total += L.volume.buckets().at(k).size();
        layer.splats.reserve(total);
        for (int64_t k : keys) {
            const std::vector<Splat> &bucket = L.volume.buckets().at(k);
            layer.splats.insert(layer.splats.end(), bucket.begin(), bucket.end());
        }
        // Oracle bricks sorted by key ascending.
        std::vector<int64_t> brickKeys;
        brickKeys.reserve(L.oracle.bricks().size());
        for (const auto &kv : L.oracle.bricks())
            brickKeys.push_back(kv.first);
        std::sort(brickKeys.begin(), brickKeys.end());
        layer.oracleBricks.reserve(brickKeys.size());
        for (int64_t k : brickKeys)
            layer.oracleBricks.push_back(ProjectOracleBrick{k, L.oracle.bricks().at(k)});
        data.layers.push_back(std::move(layer));
    }
    data.layerCount = uint32_t(data.layers.size());
    return data;
}

bool restoreProjectLayers(SplatLayers &layers, const ProjectData &data) {
    if (data.layers.empty() || data.activeLayer >= data.layers.size())
        return false;
    uint64_t totalSplats = 0;
    std::vector<SplatLayer> restored;
    restored.reserve(data.layers.size());
    for (const ProjectLayerData &ld : data.layers) {
        totalSplats += ld.splats.size();
        if (totalSplats > uint64_t(splatcfg::kMaxSplats))
            return false;
        if (!std::isfinite(ld.mergeRadius) || ld.mergeRadius < 0.0f)
            return false;
        SplatLayer L;
        L.name = ld.name;
        L.visible = ld.visible;
        L.hit = ld.hit;
        for (const Splat &sp : ld.splats)
            if (!splatFinite(sp))
                return false;
        L.volume.restoreFromSplats(ld.splats);
        L.oracle.setMergeRadius(ld.mergeRadius);
        std::unordered_set<int64_t> seen;
        seen.reserve(ld.oracleBricks.size() * 2 + 1);
        for (const ProjectOracleBrick &b : ld.oracleBricks) {
            if (!seen.insert(b.key).second)
                return false;
            for (size_t k = 0; k < kBrickVoxels; ++k)
                if (!std::isfinite(b.brick.dist[k]))
                    return false;
            L.oracle.restoreBrick(b.key, b.brick);
        }
        L.oracle.clearDirty();
        restored.push_back(std::move(L));
    }
    const int nextId = data.nextLayerId >= 1 &&
                               data.nextLayerId <= uint32_t(std::numeric_limits<int>::max())
                           ? int(data.nextLayerId)
                           : 2;
    layers.replaceAll(std::move(restored), data.activeLayer, nextId);
    return true;
}
