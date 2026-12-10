// Project gate (plan "Save / Load project"). Standalone: no Qt, no Vulkan.
// Validates the Qt-free `.yousplash` codec (src/project_io) and the raw restore
// APIs it builds on:
//   * round-trip: 3 layers (one hidden, one empty, renamed non-ASCII name,
//     active = middle), anisotropic + cell-crossing moved splats, oracle
//     bricks via setVoxel + non-zero merge radius;
//   * byte-identical re-serialization of the loaded data;
//   * restore into SplatLayers preserves counts/radii/oracle sampling;
//   * rejections (CRC flip, truncated, bad magic, version 99, version 1, splat count
//     over cap, NaN splat, duplicate brick key) fail transactionally with
//     no partial ProjectData;
//   * an empty project round-trips.
//
// Pass criteria (exit 0).

#include "project_io.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <vector>

static int g_fail = 0;
#define CHECK(cond, msg)                                                                           \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            std::printf("FAIL: %s\n", msg);                                                        \
            ++g_fail;                                                                              \
        }                                                                                            \
    } while (0)

static bool sameSplat(const Splat &a, const Splat &b) {
    for (int k = 0; k < 3; ++k) {
        if (a.pos[k] != b.pos[k] || a.scale[k] != b.scale[k] || a.rgb[k] != b.rgb[k] ||
            a.normal[k] != b.normal[k])
            return false;
    }
    for (int k = 0; k < 4; ++k)
        if (a.quat[k] != b.quat[k])
            return false;
    return a.opacity == b.opacity && a.falloff == b.falloff && a.ao == b.ao && a.relief == b.relief;
}

static std::vector<Splat> sortedCopy(std::vector<Splat> v) {
    std::sort(v.begin(), v.end(), [](const Splat &a, const Splat &b) {
        if (a.pos[0] != b.pos[0]) return a.pos[0] < b.pos[0];
        if (a.pos[1] != b.pos[1]) return a.pos[1] < b.pos[1];
        if (a.pos[2] != b.pos[2]) return a.pos[2] < b.pos[2];
        if (a.scale[0] != b.scale[0]) return a.scale[0] < b.scale[0];
        return a.opacity < b.opacity;
    });
    return v;
}

static bool multisetEqual(const std::vector<Splat> &a, const std::vector<Splat> &b) {
    if (a.size() != b.size())
        return false;
    const std::vector<Splat> sa = sortedCopy(a), sb = sortedCopy(b);
    for (size_t i = 0; i < sa.size(); ++i)
        if (!sameSplat(sa[i], sb[i]))
            return false;
    return true;
}

static Splat mkSplat(float x, float y, float z, float sx, float sy, float sz, float op) {
    Splat sp{};
    sp.pos[0] = x; sp.pos[1] = y; sp.pos[2] = z;
    sp.scale[0] = sx; sp.scale[1] = sy; sp.scale[2] = sz;
    sp.quat[0] = 0.1f; sp.quat[1] = 0.2f; sp.quat[2] = 0.3f; sp.quat[3] = 0.9f;
    const float n = std::sqrt(0.01f + 0.04f + 0.09f + 0.81f);
    for (float &q : sp.quat)
        q /= n;
    sp.rgb[0] = 1.0f; sp.rgb[1] = 0.5f; sp.rgb[2] = 0.25f;
    sp.opacity = op;
    sp.falloff = 0.3f;
    sp.normal[0] = 0.0f; sp.normal[1] = 0.0f; sp.normal[2] = 1.0f;
    sp.ao = 0.8f;
    sp.relief = 0.73f; // distinctive non-zero: proves the 20th float round-trips
    return sp;
}

static void putU32At(std::vector<uint8_t> &b, size_t off, uint32_t v) {
    b[off + 0] = uint8_t(v & 0xFF);
    b[off + 1] = uint8_t((v >> 8) & 0xFF);
    b[off + 2] = uint8_t((v >> 16) & 0xFF);
    b[off + 3] = uint8_t((v >> 24) & 0xFF);
}
static uint32_t getU32At(const std::vector<uint8_t> &b, size_t off) {
    return uint32_t(b[off]) | (uint32_t(b[off + 1]) << 8) | (uint32_t(b[off + 2]) << 16) |
           (uint32_t(b[off + 3]) << 24);
}
static uint64_t getU64At(const std::vector<uint8_t> &b, size_t off) {
    uint64_t v = 0;
    for (int i = 0; i < 8; ++i)
        v |= uint64_t(b[off + size_t(i)]) << (8 * i);
    return v;
}
static void fixHeaderCrc(std::vector<uint8_t> &b) {
    putU32At(b, 24, projectCrc32(b.data(), 24));
}
static void fixSectionCrc(std::vector<uint8_t> &b, size_t sectionStart) {
    const uint64_t len = getU64At(b, sectionStart + 4);
    putU32At(b, sectionStart + 12, projectCrc32(b.data() + sectionStart + 16, size_t(len)));
}

// Assert a rejection with the expected code and no partial output: `out` is
// pre-filled with a sentinel and must be untouched on failure.
static void expectReject(const std::vector<uint8_t> &bytes, ProjectError want, const char *msg) {
    ProjectData out;
    out.layers.push_back(ProjectLayerData{"SENTINEL", true, true, {}, {}, 0.0f});
    out.activeLayer = 0;
    ProjectErrorInfo err;
    const bool ok = deserializeProject(bytes, out, err);
    if (ok || err.code != want || out.layers.size() != 1 || out.layers[0].name != "SENTINEL") {
        std::printf("FAIL: %s (ok=%d code=%d want=%d)\n", msg, int(ok), int(err.code), int(want));
        ++g_fail;
    }
}

int main() {
    // --- Build a 3-layer source scene ---------------------------------------
    // Layer 0: visible, renamed non-ASCII, anisotropic + moved splats, oracle.
    // Layer 1 (active, middle): visible, splats + oracle + merge radius.
    // Layer 2: hidden and empty.
    SplatLayers src;
    src.addLayer(); // 2 layers, active 1
    src.addLayer(); // 3 layers, active 2

    // "Base çã€" in UTF-8 (non-ASCII rename must round-trip byte-exactly).
    const std::string fancyName = "Base \xC3\xA7\xC3\xA3\xE2\x82\xAC";

    src.setActive(0);
    src.renameLayer(0, fancyName);
    {
        std::vector<Splat> raw;
        // Far splats pin the AABB extremes so radius stays identical after
        // the cell-crossing move below (which does not update the AABB).
        raw.push_back(mkSplat(-0.5f, -0.5f, -0.5f, 0.01f, 0.01f, 0.01f, 1.0f));
        raw.push_back(mkSplat(0.5f, 0.5f, 0.5f, 0.02f, 0.02f, 0.02f, 0.9f));
        // Anisotropic scale + non-trivial quat.
        raw.push_back(mkSplat(0.0f, 0.0f, 0.0f, 0.03f, 0.005f, 0.012f, 0.7f));
        // Moves across a cell boundary (cell size 0.02): x 0.019 -> 0.021.
        raw.push_back(mkSplat(0.019f, 0.01f, 0.0f, 0.004f, 0.004f, 0.004f, 0.6f));
        src.activeVolume().restoreFromSplats(raw);
        const float center[3] = {0.019f, 0.01f, 0.0f};
        src.modifyActiveInRadius(center, 0.005f, [](Splat &sp) -> bool {
            sp.pos[0] += 0.002f; // cross into the neighbouring cell
            return true;
        });
        SdfVolume &oracle = src.activeLayer().oracle;
        oracle.setVoxel(0, 0, 0, -0.001f, 0xFF0000FFu);
        oracle.setVoxel(3, -2, 5, 0.002f, 0x00FF00FFu);
        oracle.setVoxel(-9, 7, -4, 0.0f, 0x0000FFFFu); // different bricks, negatives
        src.activeLayer().oracle.setMergeRadius(0.0015f);
    }

    src.setActive(1);
    {
        std::vector<Splat> raw;
        raw.push_back(mkSplat(0.1f, 0.0f, 0.0f, 0.008f, 0.008f, 0.003f, 1.0f));
        raw.push_back(mkSplat(0.1f, 0.03f, 0.0f, 0.008f, 0.006f, 0.006f, 0.5f));
        src.activeVolume().restoreFromSplats(raw);
        SdfVolume &oracle = src.activeLayer().oracle;
        oracle.setVoxel(10, 10, 10, -0.003f, 0x11223344u);
        oracle.setVoxel(11, 9, 12, 0.001f, 0x55667788u);
        src.activeLayer().oracle.setMergeRadius(0.0037f);
    }

    src.setHit(1, false); // mixed hit flags: OFF on the active (middle) layer
    src.setActive(2);
    src.setVisible(2, false); // hidden + empty
    src.setActive(1);         // active = middle

    CHECK(src.count() == 3, "source: 3 layers");
    CHECK(src.activeIndex() == 1, "source: active is the middle layer");
    const size_t srcResident = src.residentSplats();
    const size_t srcVisible = src.visibleSplats();
    const float srcRadius = src.sceneRadiusVisible();
    CHECK(srcResident == 6, "source: 6 resident splats");
    CHECK(srcVisible == 6, "source: empty hidden layer contributes 0 visible");

    // --- Collect + serialize + deserialize ----------------------------------
    ProjectData data = collectProjectData(src);
    data.splatSeed = 0x12345678u;
    const std::string meta = "{\"activeLayer\":1,\"note\":\"gate\"}";
    data.metadataBytes.assign(meta.begin(), meta.end());

    const std::vector<uint8_t> bytes = serializeProject(data);
    CHECK(!bytes.empty(), "serialize: non-empty output");

    ProjectData loaded;
    ProjectErrorInfo err;
    CHECK(deserializeProject(bytes, loaded, err), "deserialize: valid file accepted");
    CHECK(loaded.layers.size() == 3, "loaded: 3 layers");
    CHECK(loaded.activeLayer == 1, "loaded: active layer is the middle");
    CHECK(loaded.nextLayerId == data.nextLayerId && loaded.nextLayerId == 4,
          "loaded: nextLayerId preserved");
    CHECK(loaded.splatSeed == 0x12345678u, "loaded: splatSeed preserved");
    CHECK(loaded.metadataBytes == data.metadataBytes, "loaded: metadata bytes preserved");
    if (loaded.layers.size() == 3) {
        CHECK(loaded.layers[0].name == fancyName, "loaded: non-ASCII name round-trips");
        CHECK(loaded.layers[0].visible && loaded.layers[1].visible && !loaded.layers[2].visible,
              "loaded: visibility flags round-trip");
        CHECK(loaded.layers[0].hit && !loaded.layers[1].hit && loaded.layers[2].hit,
              "loaded: hit flags round-trip (mixed)");
        for (size_t i = 0; i < 3; ++i) {
            CHECK(multisetEqual(loaded.layers[i].splats, data.layers[i].splats),
                  "loaded: per-layer splat multiset identical");
            CHECK(loaded.layers[i].mergeRadius == data.layers[i].mergeRadius,
                  "loaded: merge radius identical");
            CHECK(loaded.layers[i].oracleBricks.size() == data.layers[i].oracleBricks.size(),
                  "loaded: oracle brick count identical");
        }
        CHECK(loaded.layers[1].mergeRadius == 0.0037f, "loaded: non-zero merge radius");
        CHECK(loaded.layers[2].splats.empty() && loaded.layers[2].oracleBricks.empty(),
              "loaded: empty layer stays empty");
    }

    // --- Byte-identical re-serialization ------------------------------------
    const std::vector<uint8_t> bytes2 = serializeProject(loaded);
    CHECK(bytes2 == bytes, "re-serialize: byte-identical");

    // --- Restore into SplatLayers -------------------------------------------
    SplatLayers restored;
    CHECK(restoreProjectLayers(restored, loaded), "restore: accepted");
    CHECK(restored.count() == 3, "restore: 3 layers");
    CHECK(restored.activeIndex() == 1, "restore: active is the middle");
    CHECK(restored.nextLayerId() == 4, "restore: nextLayerId preserved");
    CHECK(restored.residentSplats() == srcResident, "restore: resident count identical");
    CHECK(restored.visibleSplats() == srcVisible, "restore: visible count identical");
    CHECK(restored.sceneRadiusVisible() == srcRadius, "restore: scene radius identical");
    if (restored.count() == 3) {
        CHECK(restored.layer(0).name == fancyName, "restore: non-ASCII name");
        CHECK(!restored.layer(2).visible, "restore: hidden layer stays hidden");
        CHECK(restored.layer(0).hit && !restored.layer(1).hit && restored.layer(2).hit,
              "restore: hit flags round-trip (mixed)");
        // Oracle sampling equality over the brick extents used above. The
        // source oracle of a non-active layer is only readable via layer().
        const int probes[3][3] = {{0, 0, 0}, {3, -2, 5}, {-9, 7, -4}};
        for (const auto &p : probes) {
            CHECK(restored.layer(0).oracle.distAt(p[0], p[1], p[2]) ==
                      src.layer(0).oracle.distAt(p[0], p[1], p[2]),
                  "restore: oracle distAt identical (layer 0)");
            CHECK(restored.layer(0).oracle.colorAt(p[0], p[1], p[2]) ==
                      src.layer(0).oracle.colorAt(p[0], p[1], p[2]),
                  "restore: oracle colorAt identical (layer 0)");
        }
        CHECK(restored.layer(1).oracle.distAt(10, 10, 10) == src.layer(1).oracle.distAt(10, 10, 10),
              "restore: oracle distAt identical (layer 1)");
        CHECK(restored.layer(1).oracle.mergeRadius() == 0.0037f, "restore: merge radius");
        CHECK(restored.layer(0).oracle.bricks().size() == src.layer(0).oracle.bricks().size(),
              "restore: brick count identical");
        CHECK(restored.layer(0).oracle.boundsMin().x == src.layer(0).oracle.boundsMin().x &&
                  restored.layer(0).oracle.boundsMax().z == src.layer(0).oracle.boundsMax().z,
              "restore: oracle bounds identical");
        CHECK(restored.layer(0).oracle.dirtyBricks().empty(), "restore: oracle not dirty");
    }

    // --- Rejections -----------------------------------------------------------
    {
        std::vector<uint8_t> bad = bytes;
        bad[28 + 16 + 2] ^= 0xFF; // first payload byte of metadata section
        expectReject(bad, ProjectError::BadSectionCrc, "reject: flipped payload byte (CRC)");
    }
    {
        std::vector<uint8_t> bad = bytes;
        bad.resize(bad.size() - 10);
        expectReject(bad, ProjectError::Truncated, "reject: truncated file (tail)");
        std::vector<uint8_t> bad2 = bytes;
        bad2.resize(bytes.size() / 2);
        expectReject(bad2, ProjectError::Truncated, "reject: truncated file (half)");
    }
    {
        std::vector<uint8_t> bad = bytes;
        bad[0] = 'X';
        expectReject(bad, ProjectError::BadMagic, "reject: bad magic");
    }
    {
        std::vector<uint8_t> bad = bytes;
        putU32At(bad, 8, 99); // formatVersion
        fixHeaderCrc(bad);
        expectReject(bad, ProjectError::UnsupportedVersion, "reject: version 99");
    }
    {
        std::vector<uint8_t> bad = bytes;
        putU32At(bad, 8, 1); // formatVersion v1: rejected, no migration
        fixHeaderCrc(bad);
        expectReject(bad, ProjectError::UnsupportedVersion, "reject: version 1 (no migration)");
    }
    {
        std::vector<uint8_t> bad = bytes;
        putU32At(bad, 8, 2); // formatVersion v2: rejected by the v3 bump, no migration
        fixHeaderCrc(bad);
        expectReject(bad, ProjectError::UnsupportedVersion, "reject: version 2 (no migration)");
    }
    {
        // Splat count over the global cap: tamper the (single-layer) count
        // and fix the section CRC. The reader must reject the file whole.
        ProjectData one;
        one.layers.push_back(ProjectLayerData{"L", true, true, {mkSplat(0, 0, 0, 0.01f, 0.01f, 0.01f, 1.0f)}, {}, 0.0f});
        one.activeLayer = 0;
        one.nextLayerId = 2;
        one.metadataBytes = {'{', '}'};
        std::vector<uint8_t> bad = serializeProject(one);
        // Layout: header(28) + metadata section(16 + 16 + 2) + layer header(16)
        // + nameLen(4) + name(1) + visible(1) + hit(1) -> splatCount offset.
        const size_t splatCountOff = 28 + 16 + (16 + 2) + 16 + 4 + 1 + 1 + 1;
        const size_t layerSectionStart = 28 + 16 + (16 + 2);
        putU32At(bad, splatCountOff, uint32_t(splatcfg::kMaxSplats) + 1);
        fixSectionCrc(bad, layerSectionStart);
        expectReject(bad, ProjectError::InvalidData, "reject: splat count over cap");
    }
    {
        // Hit byte > 1: tamper the (single-layer) hit byte and fix the CRC.
        ProjectData one;
        one.layers.push_back(ProjectLayerData{"L", true, true, {mkSplat(0, 0, 0, 0.01f, 0.01f, 0.01f, 1.0f)}, {}, 0.0f});
        one.activeLayer = 0;
        one.nextLayerId = 2;
        one.metadataBytes = {'{', '}'};
        std::vector<uint8_t> bad = serializeProject(one);
        // Layout: header(28) + metadata section(16 + 16 + 2) + layer header(16)
        // + nameLen(4) + name(1) + visible(1) -> hit byte offset.
        const size_t hitOff = 28 + 16 + (16 + 2) + 16 + 4 + 1 + 1;
        const size_t layerSectionStart = 28 + 16 + (16 + 2);
        bad[hitOff] = 2;
        fixSectionCrc(bad, layerSectionStart);
        expectReject(bad, ProjectError::InvalidData, "reject: hit byte > 1");
    }
    {
        ProjectData nanData;
        Splat sp = mkSplat(0, 0, 0, 0.01f, 0.01f, 0.01f, 1.0f);
        sp.pos[0] = std::numeric_limits<float>::quiet_NaN();
        nanData.layers.push_back(ProjectLayerData{"L", true, true, {sp}, {}, 0.0f});
        nanData.activeLayer = 0;
        nanData.nextLayerId = 2;
        expectReject(serializeProject(nanData), ProjectError::InvalidData, "reject: NaN splat float");
    }
    {
        ProjectData dup;
        ProjectOracleBrick b1{SdfVolume::packBrickKey(1, 2, 3), SdfVolume::Brick{}};
        ProjectOracleBrick b2 = b1;
        b2.brick.dist[0] = 0.5f;
        dup.layers.push_back(ProjectLayerData{"L", true, true, {}, {b1, b2}, 0.0f});
        dup.activeLayer = 0;
        dup.nextLayerId = 2;
        expectReject(serializeProject(dup), ProjectError::InvalidData, "reject: duplicate brick key");
    }
    {
        // Header CRC tamper (flipped version byte, CRC not fixed).
        std::vector<uint8_t> bad = bytes;
        bad[8] ^= 0x01;
        expectReject(bad, ProjectError::BadHeaderCrc, "reject: header CRC mismatch");
    }

    // --- Empty project round-trip -------------------------------------------
    {
        SplatLayers empty;
        ProjectData d = collectProjectData(empty);
        d.metadataBytes = {'{', '}'};
        const std::vector<uint8_t> b = serializeProject(d);
        ProjectData out;
        ProjectErrorInfo e;
        CHECK(deserializeProject(b, out, e), "empty: deserialize accepted");
        CHECK(out.layers.size() == 1 && out.layers[0].splats.empty(), "empty: single empty layer");
        CHECK(out.layers[0].hit, "empty: hit defaults ON");
        SplatLayers back;
        CHECK(restoreProjectLayers(back, out), "empty: restore accepted");
        CHECK(back.count() == 1 && back.residentSplats() == 0, "empty: restored empty");
        CHECK(serializeProject(out) == b, "empty: byte-identical re-serialization");
    }

    if (g_fail == 0) {
        std::printf("project_gate: PASS\n");
        return 0;
    }
    std::printf("project_gate: %d FAILURE(S)\n", g_fail);
    return 1;
}
