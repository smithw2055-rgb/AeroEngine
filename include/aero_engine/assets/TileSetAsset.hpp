#pragma once

#include "realscript/text/AssetGuid.h"

#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace aero_engine {

enum class TileSetCollisionKind : std::uint8_t {
    Inherit = 0,
    None = 1,
    FullRect = 2,
    CustomRect = 3,
    SlopeLeft = 4,
    SlopeRight = 5,
    Polygon = 6,
};

enum class TileSetTerrainMode : std::uint8_t {
    Blob47 = 0,
    WangCorner = 1,
    WangEdge = 2,
    ElevationCliff = 3,
    RuleList = 4,
};

struct TileSetSource {
    int id = 0;
    std::string path;
    int cols = 4;
    int rows = 4;
    int tileW = 64;
    int tileH = 64;
    int margin = 0;
    int spacing = 0;
    bool nearestFilter = false;
};

struct TileSetTerrainEntry {
    int id = 0;
    std::string name = "Terrain";
    std::string colorHex = "#6CA0FFFF";
    int baseTileId = 1;
    int elevation = 0;
    int cliffTileId = 0;
    int rampTileId = 0;
};

struct TileSetTerrainSet {
    int id = 1;
    std::string name = "DefaultTerrainSet";
    TileSetTerrainMode mode = TileSetTerrainMode::Blob47;
    std::vector<TileSetTerrainEntry> terrains;

    [[nodiscard]] const TileSetTerrainEntry* FindTerrain(int terrainId) const noexcept;
};

// RuleTile-style neighbor matching condition (3x3 neighborhood around center cell):
// 0 = DontCare, 1 = SameTerrain/Present, -1 = NotSame/Empty
struct TileSetRuleEntry {
    int id = 0;
    int terrainSetId = 1;
    int terrainId = 0;
    int priority = 0;
    int outputTileId = 1;
    float weight = 1.0f;
    bool allowFlipH = false;
    bool allowFlipV = false;
    bool allowRotate90 = false;
    int minElevation = -128;
    int maxElevation = 127;
    // Order: NW, N, NE, W, C, E, SW, S, SE
    std::array<std::int8_t, 9> match3x3{0, 0, 0, 0, 1, 0, 0, 0, 0};
};

struct TileSetTileDef {
    int id = 1;
    int sourceId = 0;
    int atlasCol = 0;
    int atlasRow = 0;
    std::string name;
    TileSetCollisionKind collisionKind = TileSetCollisionKind::Inherit;
    float colBox[4]{0.0f, 0.0f, 1.0f, 1.0f}; // normalized [x, y, w, h] bottom-left origin
    std::vector<float> colPolygon;            // normalized [x0, y0, x1, y1, ...]
    bool oneWay = false;
    std::uint32_t collisionLayer = 0u;        // 0 = inherit from layer
    bool walkable = true;
    bool buildable = true;
    bool blocksVision = false;
    bool hazard = false;
    bool liquid = false;
    bool ramp = false;
    float moveCost = 1.0f;
    int elevation = 0;
    float yOffset = 0.0f;
    float weight = 1.0f;
    std::string terrainTag;
    int terrainSetId = 0;
    int terrainId = -1;
    std::uint16_t bitmask = 0u;
    // Peering bits for 3x3 (NW, N, NE, W, C, E, SW, S, SE): -1=unset/ignore, >=0=terrainId
    std::array<int, 9> peering{-1, -1, -1, -1, -1, -1, -1, -1, -1};
    std::vector<std::pair<std::string, std::string>> customData;
};

struct TileSetAnimDef {
    int tileId = 1;
    int sourceId = 0;
    float fps = 6.0f;
    std::vector<int> frames;
};

struct TileSetDoodadDef {
    int id = 1000;
    std::string name = "Doodad";
    std::string prefabPath;
    int iconSourceId = 0;
    int iconTileId = 1;
    int footprintW = 1;
    int footprintH = 1;
    float yOffset = 0.0f;
    float weight = 1.0f;
    bool requiresWalkable = true;
    bool blocksBuild = true;
};

struct TileSetAsset {
    realscript::text::AssetGuid guid{};
    std::string name = "DefaultTileSet";
    int tilePxW = 64;
    int tilePxH = 64;
    std::vector<TileSetSource> sources;
    std::vector<TileSetTerrainSet> terrainSets;
    std::vector<TileSetRuleEntry> rules;
    std::vector<TileSetTileDef> tiles;
    std::vector<TileSetAnimDef> animations;
    std::vector<TileSetDoodadDef> doodads;

    TileSetAsset();

    [[nodiscard]] const TileSetSource* FindSource(int sourceId) const noexcept;
    [[nodiscard]] TileSetSource* FindSourceMutable(int sourceId) noexcept;
    [[nodiscard]] const TileSetTileDef* FindTile(int tileId) const noexcept;
    [[nodiscard]] TileSetTileDef* FindTileMutable(int tileId) noexcept;
    [[nodiscard]] TileSetTileDef& EnsureTile(int tileId);
    [[nodiscard]] const TileSetTerrainSet* FindTerrainSet(int terrainSetId) const noexcept;
    [[nodiscard]] const TileSetAnimDef* FindAnimation(int tileId) const noexcept;
    [[nodiscard]] const TileSetDoodadDef* FindDoodad(int doodadId) const noexcept;

    // Resolves visual tile frame index at given elapsed time (seconds) for animated tiles
    [[nodiscard]] int ResolveAnimatedTileId(int tileId, double elapsedSeconds) const noexcept;

    // Resolves sourceId + normalized UV rect [u0, v0, u1, v1] for a tileId
    [[nodiscard]] bool ResolveTileUv(
        int tileId,
        int sourceOverride,
        int texW,
        int texH,
        int& outSourceId,
        float outUv[4]) const noexcept;

    // Solves best matching tileId + transform flags for a cell given 3x3 neighbor terrain IDs & elevations
    struct TerrainSolveResult {
        int tileId = 0;
        bool flipH = false;
        bool flipV = false;
        std::uint8_t rot90 = 0u;
    };
    [[nodiscard]] TerrainSolveResult SolveTerrainCell(
        int terrainSetId,
        int centerTerrainId,
        const std::array<int, 9>& neighborTerrains,
        const std::array<int, 9>& neighborElevations,
        std::uint32_t seedHash = 0u) const noexcept;

    [[nodiscard]] std::string SerializeToText() const;
    [[nodiscard]] bool ParseFromText(std::string_view text, std::string* outError = nullptr);
    [[nodiscard]] bool SaveToFile(const std::filesystem::path& path, std::string* outError = nullptr) const;
    [[nodiscard]] bool LoadFromFile(const std::filesystem::path& path, std::string* outError = nullptr);

private:
    mutable std::unordered_map<int, std::size_t> tileIndexCache_;
    mutable bool tileIndexDirty_ = true;
    void RebuildIndexIfNeeded() const;
};

} // namespace aero_engine
