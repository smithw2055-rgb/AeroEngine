#pragma once

#include "realscript/game/DeterministicMath.h"
#include "realscript/text/AssetGuid.h"

#include <array>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <unordered_map>
#include <variant>
#include <vector>

#include "aero_engine/physics/IPhysicsBackend.hpp"
#include "aero_engine/rhi/LightRhi.hpp"

namespace aero_engine {

struct TextureImportMetadata;
struct TileSetAsset;

struct FloatVec2 {
    float x = 0.0f;
    float y = 0.0f;
    constexpr bool operator==(const FloatVec2& o) const noexcept { return x == o.x && y == o.y; }
};

struct FloatVec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    constexpr bool operator==(const FloatVec3& o) const noexcept { return x == o.x && y == o.y && z == o.z; }
};

struct FloatVec4 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 0.0f;
    constexpr bool operator==(const FloatVec4& o) const noexcept {
        return x == o.x && y == o.y && z == o.z && w == o.w;
    }
};

struct FloatColor {
    float r = 1.0f;
    float g = 1.0f;
    float b = 1.0f;
    float a = 1.0f;
    constexpr bool operator==(const FloatColor& o) const noexcept {
        return r == o.r && g == o.g && b == o.b && a == o.a;
    }
};

struct FloatTransform3D {
    FloatVec3 position{0.0f, 0.0f, 0.0f};
    FloatVec3 rotationEulerDeg{0.0f, 0.0f, 0.0f};
    FloatVec3 scale{1.0f, 1.0f, 1.0f};

    void ToQuaternion(float& qx, float& qy, float& qz, float& qw) const noexcept;
    [[nodiscard]] FloatMat4 ToMatrix() const noexcept;
    [[nodiscard]] realscript::game::Transform3D ToDeterministic() const noexcept;
    static FloatTransform3D FromDeterministic(const realscript::game::Transform3D& det) noexcept;
};

using ScenePropertyVariant = std::variant<
    std::monostate,
    bool,
    std::int64_t,
    double,
    std::string,
    FloatVec2,
    FloatVec3,
    FloatColor,
    realscript::text::AssetGuid,
    std::uint64_t>;

struct ScenePropertyValue {
    ScenePropertyVariant data{};

    ScenePropertyValue() = default;
    explicit ScenePropertyValue(bool b) : data(b) {}
    explicit ScenePropertyValue(std::int64_t i) : data(i) {}
    explicit ScenePropertyValue(double d) : data(d) {}
    explicit ScenePropertyValue(std::string s) : data(std::move(s)) {}
    explicit ScenePropertyValue(FloatVec2 v) : data(v) {}
    explicit ScenePropertyValue(FloatVec3 v) : data(v) {}
    explicit ScenePropertyValue(FloatColor c) : data(c) {}
    explicit ScenePropertyValue(realscript::text::AssetGuid g) : data(g) {}

    [[nodiscard]] static ScenePropertyValue EntityRef(std::uint64_t id) {
        ScenePropertyValue v;
        v.data = id;
        return v;
    }

    [[nodiscard]] std::string SerializeInline() const;
    [[nodiscard]] static bool ParseInline(std::string_view text, ScenePropertyValue& outValue);
    [[nodiscard]] bool operator==(const ScenePropertyValue& o) const noexcept { return data == o.data; }
    [[nodiscard]] bool operator!=(const ScenePropertyValue& o) const noexcept { return !(data == o.data); }
};

enum class CameraProjectionKind : std::uint8_t {
    Perspective3D = 0,
    Orthographic2D = 1,
};

struct CameraComponent {
    CameraProjectionKind projection = CameraProjectionKind::Perspective3D;
    float fovDegrees = 60.0f;
    float orthoHalfHeight = 6.0f;
    float nearPlane = 0.1f;
    float farPlane = 500.0f;
    bool isPrimary = true;
    // Camera2D smoothing, deadzone, world bounds, and trauma shake
    float positionSmoothingSpeed = 0.0f;
    FloatVec2 deadzoneHalfExtents{0.0f, 0.0f};
    bool useWorldLimits = false;
    FloatVec2 limitMin{-100.0f, -100.0f};
    FloatVec2 limitMax{100.0f, 100.0f};
    float trauma = 0.0f;
    // 3D SpringArm follow target, arm length, socket offset & wall pull-in collision
    std::uint64_t followTargetId = 0;
    float armLength = 5.5f;
    FloatVec3 socketOffset{0.0f, 1.6f, 0.0f};
    bool springCollision = true;
};

struct Sprite2DData {
    realscript::text::AssetGuid textureGuid{};
    std::string texturePath;
    std::string normalMapPath;
    std::string emissiveMapPath;
    std::string sliceName;
    FloatColor color{1.0f, 1.0f, 1.0f, 1.0f};
    FloatColor maskTint{0.0f, 0.0f, 0.0f, 0.0f}; // rgb = mask tint color, a = mask blend weight [0..1]
    FloatVec2 size{1.0f, 1.0f};
    int sortingOrder = 0;
    // 2D & HD-2D Production Extensions
    FloatVec4 uvRect{0.0f, 0.0f, 1.0f, 1.0f};
    FloatVec2 pivot{0.5f, 0.5f};
    FloatVec4 nineSliceBorders{0.0f, 0.0f, 0.0f, 0.0f};
    bool flipX = false;
    bool flipY = false;
    bool ySortEnabled = false;
    bool pixelSnap = false;
    int billboardMode = 0; // 0=None, 1=YAxisBillboard (HD-2D), 2=CameraBillboard
};
using SpriteRenderer2D = Sprite2DData;

struct AnimatedSprite2DFrameItem {
    std::string sliceName;
    float durationScale = 1.0f;
    bool flipX = false;
    bool flipY = false;
    std::string atlasPathOverride;
};

struct AnimatedSprite2DSequence {
    std::string name = "default";
    float fps = 12.0f;
    int loopMode = 1; // 0=OneShot, 1=Loop, 2=PingPong
    int dirMode = 0;  // 0=Single, 1=FlipX2Way, 2=Way4, 3=Way8
    std::vector<AnimatedSprite2DFrameItem> frames;
};

struct AnimatedSprite2DData {
    std::string atlasPath;
    std::string spriteFramesSpec; // Serialized sequences + frames
    std::string animation = "default";
    int frame = 0;
    bool playing = true;
    float speedScale = 1.0f;
    FloatColor color{1.0f, 1.0f, 1.0f, 1.0f};
    FloatVec2 size{1.0f, 1.0f};
    FloatVec2 pivot{0.5f, 0.5f};
    FloatVec2 offset{0.0f, 0.0f};
    bool flipH = false;
    bool flipV = false;
    bool ySortEnabled = false;
    bool pixelSnap = false;
    int sortingOrder = 0;

    [[nodiscard]] std::vector<AnimatedSprite2DSequence> ParseSequences() const;
    void SetSequences(const std::vector<AnimatedSprite2DSequence>& seqs);
};

struct AnimationPlayerTrackKey {
    float timeSec = 0.0f;
    std::string value;
};

struct AnimationPlayerTrack {
    std::string nodePath; // e.g. "Body", "SwordHitbox", "@method", "@audio"
    std::string propPath; // e.g. "animation", "frame", "disabled", "visible", "position", or method/clip name
    std::vector<AnimationPlayerTrackKey> keys;
};

struct AnimationPlayerClip {
    std::string name = "Idle";
    float durationSec = 1.0f;
    int loopMode = 1; // 0=OneShot, 1=Loop, 2=PingPong
    std::vector<AnimationPlayerTrack> tracks;
};

struct AnimationPlayerData {
    std::string assignedAnimation;
    std::string autoplay;
    bool playing = false;
    float speedScale = 1.0f;
    float currentTimeSec = 0.0f;
    std::string rootNodePath = "..";
    std::string animationsSpec; // Serialized clips + multi-node tracks

    [[nodiscard]] std::vector<AnimationPlayerClip> ParseClips() const;
    void SetClips(const std::vector<AnimationPlayerClip>& clips);
};

struct AnimationTreeData {
    std::string animPlayerPath = "../AnimationPlayer";
    bool active = true;
    int advanceMode = 0; // 0=Idle, 1=Physics, 2=Manual
    std::string initialState = "Idle";
    std::string treeSpec; // Serialized parameters, layers, states, BlendSpace2D & transitions
};

struct TilemapLayer {
    std::string name = "Layer 0";
    bool visible = true;
    int sortingOrder = 0;
    std::vector<int> cells;
};

struct Tilemap2D {
    int width = 8;
    int height = 4;
    float tileSize = 1.0f;
    FloatColor tileColor{0.22f, 0.65f, 0.45f, 1.0f};
    std::vector<int> cells; // 0 = empty, >0 = solid tile (layer 0 alias)
    realscript::text::AssetGuid tilesetGuid{};
    std::string tilesetPath;
    int tilesetCols = 4;
    int tilesetRows = 4;
    int activeLayerIndex = 0;
    bool autoTileEnabled = false;
    bool collisionEnabled = true;
    bool oneWayPlatform = false;
    std::uint32_t collisionLayer = 1u;
    std::vector<TilemapLayer> layers;

    void EnsureLayerCount(int minCount) {
        const std::size_t cellCount =
            (width > 0 && height > 0) ? static_cast<std::size_t>(width) * static_cast<std::size_t>(height) : 0u;
        if (cells.size() < cellCount) {
            cells.resize(cellCount, 0);
        }
        if (minCount <= 0) minCount = 1;
        if (layers.empty()) {
            TilemapLayer l0;
            l0.name = "Layer 0";
            l0.visible = true;
            l0.sortingOrder = 0;
            l0.cells = cells;
            layers.push_back(std::move(l0));
        }
        while (static_cast<int>(layers.size()) < minCount) {
            const int idx = static_cast<int>(layers.size());
            TilemapLayer ln;
            ln.name = "Layer " + std::to_string(idx);
            ln.visible = true;
            ln.sortingOrder = idx;
            ln.cells.assign(cellCount, 0);
            layers.push_back(std::move(ln));
        }
        for (auto& l : layers) {
            if (l.cells.size() < cellCount) {
                l.cells.resize(cellCount, 0);
            }
        }
    }

    [[nodiscard]] std::vector<int>& EffectiveLayerCells(int layerIdx) {
        if (layers.empty() && layerIdx <= 0) {
            const std::size_t cellCount =
                (width > 0 && height > 0) ? static_cast<std::size_t>(width) * static_cast<std::size_t>(height) : 0u;
            if (cells.size() < cellCount) cells.resize(cellCount, 0);
            return cells;
        }
        const int clamped = layerIdx < 0 ? 0 : layerIdx;
        EnsureLayerCount(clamped + 1);
        return layers[static_cast<std::size_t>(clamped)].cells;
    }

    [[nodiscard]] const std::vector<int>& EffectiveLayerCells(int layerIdx) const noexcept {
        if (!layers.empty()) {
            const int clamped = std::clamp(layerIdx, 0, static_cast<int>(layers.size()) - 1);
            return layers[static_cast<std::size_t>(clamped)].cells;
        }
        return cells;
    }

    void SyncLegacyCellsFromLayer0() {
        if (!layers.empty()) {
            cells = layers[0].cells;
        }
    }

    // 4-bit (N=1, E=2, S=4, W=8) & 8-bit Wang/Blob AutoTile rules, 16x16 chunk patch, and greedy merged collider strips
    [[nodiscard]] int Compute4BitNeighborMask(int layerIdx, int tx, int ty) const noexcept;
    [[nodiscard]] int Compute8BitWangMask(int layerIdx, int tx, int ty) const noexcept;
    void PaintAutoTile(int layerIdx, int tx, int ty, int terrainBaseTileId = 1);
    void RecomputeAutoTilesInRect(int layerIdx, int x0, int y0, int x1, int y1, int terrainBaseTileId = 1);
    bool ApplyChunkPatch(int layerIdx, int chunkX, int chunkY, int chunkSize, const int* chunkCells, std::size_t count);
    void BakeMergedColliderStrips(
        std::uint64_t ownerEntityId,
        const FloatTransform3D& worldTr,
        std::vector<TileColliderStrip2D>& outStrips,
        const TextureImportMetadata* tilesetMeta = nullptr) const;
};

enum class TilemapLayerKind : int {
    Visual = 0,
    Collision = 1,
    OneWayPlatform = 2,
    Navigation = 3,
    FogOfWar = 4,
    BuildGrid = 5,
};

enum class TileGridShape : int {
    Rectangle = 0,
    IsometricDiamond = 1,
    IsometricStaggered = 2,
    HexPointy = 3,
    HexFlat = 4,
};

enum class TileLayerMode : int {
    Manual = 0,
    Derived = 1,
    Override = 2,
};

enum class TileNavShape : std::uint8_t {
    Full = 0,
    Tri = 1,
    Half = 2,
    Chamfer = 3,
    Diamond = 4,
    CustomPolygon = 5,
};

struct TileNavCellPolygon {
    bool invert = false; // false = inside polygon is walkable; true = outside polygon is walkable (carved block)
    std::vector<float> normVerts; // normalized [0..1] x0,y0, x1,y1, ...
};

namespace TileCellFlagBits {
inline constexpr std::uint32_t kFlipH = 1u << 0;
inline constexpr std::uint32_t kFlipV = 1u << 1;
inline constexpr std::uint32_t kRot90Mask = 3u << 2;
inline constexpr std::uint32_t kRot90Shift = 2u;
inline constexpr std::uint32_t kElevationMask = 0xFFu << 4; // bias +128 -> [-128..127]
inline constexpr std::uint32_t kElevationShift = 4u;
inline constexpr std::uint32_t kSourceMask = 0xFFFu << 12;
inline constexpr std::uint32_t kSourceShift = 12u;
inline constexpr std::uint32_t kNavShapeMask = 0xFu << 24;
inline constexpr std::uint32_t kNavShapeShift = 24u;
inline constexpr std::uint32_t kNavInvert = 1u << 28;

[[nodiscard]] inline constexpr std::uint32_t Pack(
    bool flipH,
    bool flipV,
    std::uint8_t rot90,
    int elevation = 0,
    int sourceId = 0) noexcept {
    const std::uint32_t e = static_cast<std::uint32_t>(std::clamp(elevation, -128, 127) + 128) & 0xFFu;
    const std::uint32_t s = static_cast<std::uint32_t>(std::clamp(sourceId, 0, 4095)) & 0xFFFu;
    return (flipH ? kFlipH : 0u) |
           (flipV ? kFlipV : 0u) |
           ((static_cast<std::uint32_t>(rot90) & 3u) << kRot90Shift) |
           (e << kElevationShift) |
           (s << kSourceShift);
}

[[nodiscard]] inline constexpr std::uint32_t PackWithNav(
    bool flipH,
    bool flipV,
    std::uint8_t rot90,
    int elevation,
    int sourceId,
    int navShape,
    bool navInvert = false) noexcept {
    const std::uint32_t ns = static_cast<std::uint32_t>(std::clamp(navShape, 0, 15)) & 0xFu;
    return Pack(flipH, flipV, rot90, elevation, sourceId) |
           (ns << kNavShapeShift) |
           (navInvert ? kNavInvert : 0u);
}

[[nodiscard]] inline constexpr bool FlipH(std::uint32_t f) noexcept { return (f & kFlipH) != 0u; }
[[nodiscard]] inline constexpr bool FlipV(std::uint32_t f) noexcept { return (f & kFlipV) != 0u; }
[[nodiscard]] inline constexpr std::uint8_t Rot90(std::uint32_t f) noexcept { return static_cast<std::uint8_t>((f & kRot90Mask) >> kRot90Shift); }
[[nodiscard]] inline constexpr int Elevation(std::uint32_t f) noexcept {
    return (f == 0u) ? 0 : (static_cast<int>((f & kElevationMask) >> kElevationShift) - 128);
}
[[nodiscard]] inline constexpr int SourceId(std::uint32_t f) noexcept {
    return static_cast<int>((f & kSourceMask) >> kSourceShift);
}
[[nodiscard]] inline constexpr TileNavShape NavShape(std::uint32_t f) noexcept {
    return static_cast<TileNavShape>((f & kNavShapeMask) >> kNavShapeShift);
}
[[nodiscard]] inline constexpr bool NavInvert(std::uint32_t f) noexcept {
    return (f & kNavInvert) != 0u;
}
} // namespace TileCellFlagBits

struct TileChunk16 {
    static constexpr int kDim = 16;
    static constexpr int kCellCount = kDim * kDim;
    int cx = 0;
    int cy = 0;
    std::array<int, kCellCount> tileIds{};
    std::array<std::uint32_t, kCellCount> flags{};

    [[nodiscard]] bool IsEmpty() const noexcept {
        for (int i = 0; i < kCellCount; ++i) {
            if (tileIds[static_cast<std::size_t>(i)] != 0 || flags[static_cast<std::size_t>(i)] != 0u) {
                return false;
            }
        }
        return true;
    }
};

struct TilemapGrid {
    int width = 8;
    int height = 4;
    float tileSize = 1.0f;
    float cellSizeX = 0.0f; // <=0 inherits tileSize
    float cellSizeY = 0.0f; // <=0 inherits tileSize
    int gridShape = 0;      // TileGridShape
    bool ySortEnabled = false;
    realscript::text::AssetGuid tilesetGuid{};
    std::string tilesetPath;
    std::string tileSetPath; // .atileset first-class TileSet asset path
    int tilesetCols = 4;
    int tilesetRows = 4;

    [[nodiscard]] float EffectiveCellW() const noexcept { return cellSizeX > 1e-4f ? cellSizeX : std::max(0.05f, tileSize); }
    [[nodiscard]] float EffectiveCellH() const noexcept { return cellSizeY > 1e-4f ? cellSizeY : std::max(0.05f, tileSize); }
    void CellToLocalXY(int tx, int ty, float& outX, float& outY) const noexcept;
    void LocalXYToCell(float lx, float ly, int& outTx, int& outTy) const noexcept;
};

struct TilemapLayerComponent {
    int layerKind = 0; // TilemapLayerKind
    int layerMode = 0; // TileLayerMode (0=Manual, 1=Derived, 2=Override)
    int sortingOrder = 0;
    FloatColor tileColor{1.0f, 1.0f, 1.0f, 1.0f};
    realscript::text::AssetGuid tilesetGuid{};
    std::string tilesetPath; // empty = inherit from ancestor TilemapGrid
    std::string tileSetPath; // .atileset override; empty = inherit from ancestor TilemapGrid
    int tilesetCols = 0;     // <=0 = inherit from ancestor TilemapGrid
    int tilesetRows = 0;     // <=0 = inherit from ancestor TilemapGrid
    int width = 0;           // <=0 = inherit from ancestor TilemapGrid
    int height = 0;          // <=0 = inherit from ancestor TilemapGrid
    float tileSize = 0.0f;   // <=0 = inherit from ancestor TilemapGrid
    float elevationStepY = 0.35f;
    bool ySortEnabled = false;
    int terrainSetId = 1;
    bool autoTileEnabled = false;
    bool collisionEnabled = true;
    bool oneWayPlatform = false;
    std::uint32_t collisionLayer = 1u;
    std::vector<int> cells;
    std::unordered_map<std::uint64_t, TileChunk16> chunks;
    std::unordered_map<std::uint64_t, TileNavCellPolygon> cellPolygons;

    [[nodiscard]] static std::uint64_t PackChunkKey(int cx, int cy) noexcept {
        return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(cx)) << 32u) |
               static_cast<std::uint64_t>(static_cast<std::uint32_t>(cy));
    }
    [[nodiscard]] static int FloorDiv16(int v) noexcept {
        return (v >= 0) ? (v / 16) : ((v - 15) / 16);
    }
    [[nodiscard]] static int FloorMod16(int v) noexcept {
        const int r = v % 16;
        return (r < 0) ? (r + 16) : r;
    }

    [[nodiscard]] int GetCell(int tx, int ty, int effWidth, int effHeight) const noexcept;
    [[nodiscard]] std::uint32_t GetCellFlags(int tx, int ty) const noexcept;
    [[nodiscard]] int GetCellElevation(int tx, int ty) const noexcept;
    void SetCell(int tx, int ty, int tileId, std::uint32_t cellFlags, int effWidth, int effHeight);
    void SetCellElevation(int tx, int ty, int elevation, int effWidth, int effHeight);
    void SetCellNavPolygon(int tx, int ty, bool invert, std::vector<float> normVerts);
    void ClearCellNavPolygon(int tx, int ty);
    [[nodiscard]] bool GetCellNavPolygon(
        int tx,
        int ty,
        int effWidth,
        int effHeight,
        std::vector<FloatVec2>& outNormPoly,
        bool& outInvert) const;
    [[nodiscard]] bool IsCellLocalPointWalkable(
        int tx, int ty, int effWidth, int effHeight, float u, float v) const noexcept;
    [[nodiscard]] bool IsCellEdgePassable(
        int tx, int ty, int effWidth, int effHeight, int dx, int dy) const noexcept;
    [[nodiscard]] FloatVec2 GetCellWalkableCentroid(
        int tx, int ty, int effWidth, int effHeight) const noexcept;
    void SyncChunksFromDenseCells(int effWidth, int effHeight);
    bool ComputeChunkBounds(int effWidth, int effHeight, int& outMinTx, int& outMinTy, int& outMaxTx, int& outMaxTy) const noexcept;

    [[nodiscard]] int Compute4BitNeighborMask(int effWidth, int effHeight, int tx, int ty) const noexcept;
    [[nodiscard]] int Compute8BitWangMask(int effWidth, int effHeight, int tx, int ty) const noexcept;
    void PaintAutoTile(int effWidth, int effHeight, int tx, int ty, int terrainBaseTileId = 1);
    void RecomputeAutoTilesInRect(int effWidth, int effHeight, int x0, int y0, int x1, int y1, int terrainBaseTileId = 1);
    void RecomputeTerrainInRect(
        int effWidth,
        int effHeight,
        int x0,
        int y0,
        int x1,
        int y1,
        int tsetId,
        int centerTerrainId,
        const TileSetAsset* tileSet);
    void DeriveFromVisualLayers(
        int effWidth,
        int effHeight,
        const std::vector<const TilemapLayerComponent*>& visualLayers,
        const TileSetAsset* tileSet,
        const TextureImportMetadata* legacyMeta = nullptr);
    void ApplyOverrideLayer(int effWidth, int effHeight, const TilemapLayerComponent& overrideLayer);
    bool ApplyChunkPatch(int effWidth, int effHeight, int chunkX, int chunkY, int chunkSize, const int* chunkCells, std::size_t count);
    void BakeMergedColliderStrips(
        std::uint64_t ownerEntityId,
        int effWidth,
        int effHeight,
        float effTileSize,
        const FloatTransform3D& worldTr,
        std::vector<TileColliderStrip2D>& outStrips,
        const TextureImportMetadata* tilesetMeta = nullptr,
        const TileSetAsset* tileSetAsset = nullptr,
        const TilemapGrid* parentGrid = nullptr) const;
};

enum class MeshPrimitiveKind : std::uint8_t {
    Cube = 0,
    Sphere = 1,
    Plane = 2,
    ExternalGltf = 3,
};

struct MeshRenderer3D {
    MeshPrimitiveKind primitive = MeshPrimitiveKind::Cube;
    realscript::text::AssetGuid meshGuid{};
    std::string meshPath;
    FloatColor albedo{0.82f, 0.86f, 0.92f, 1.0f};
    float metallic = 0.15f;
    float roughness = 0.50f;
    bool unlit = false;
    bool stylizedToon = false;
    float toonSteps = 3.0f;
    float rimStrength = 0.30f;
    std::string materialPath;
};

struct DirectionalLight3D {
    FloatColor color{1.0f, 0.98f, 0.92f, 1.0f};
    float intensity = 1.2f;
    bool castShadows = true;
    int csmCascades = 2;
    float csmSplitRatio = 0.36f;
    float shadowOrthoExtent = 18.0f;
};

struct PointLight3D {
    FloatColor color{1.0f, 0.95f, 0.85f, 1.0f};
    float intensity = 2.0f;
    float range = 12.0f;
    bool castShadows = false;
};

struct SpotLight3D {
    FloatColor color{1.0f, 0.98f, 0.92f, 1.0f};
    float intensity = 3.0f;
    float range = 16.0f;
    float innerConeDeg = 20.0f;
    float outerConeDeg = 35.0f;
};

struct WorldEnvironment {
    FloatColor skyTop{0.08f, 0.14f, 0.26f, 1.0f};
    FloatColor skyHorizon{0.22f, 0.30f, 0.42f, 1.0f};
    FloatColor groundColor{0.10f, 0.11f, 0.13f, 1.0f};
    float fogDensity = 0.0f;
    FloatColor fogColor{0.20f, 0.27f, 0.38f, 1.0f};
    float exposure = 1.0f;
    float iblIntensity = 1.0f;
    bool enableBloom = true;
    float bloomThreshold = 1.05f;
    float bloomIntensity = 0.28f;
    bool enableSsao = true;
    float ssaoIntensity = 0.45f;
    bool enableFxaa = true;
};

struct Collision2DData {
    int shapeKind = 0; // 0=Box, 1=Circle, 2=Capsule
    int role = 0;      // 0=Body, 1=Hitbox, 2=Hurtbox, 3=Trigger
    FloatVec2 halfExtents{0.5f, 0.5f};
    float radius = 0.5f;
    FloatVec2 offset{0.0f, 0.0f};
    bool isTrigger = false;
    bool disabled = false;
    bool oneWayCollision = false;
    std::uint32_t layerMask = 1u;
};
using Collider2DData = Collision2DData;

struct Collider3DData {
    int shapeKind = 0; // 0=Box, 1=Sphere, 2=Capsule
    FloatVec3 halfExtents{0.5f, 0.5f, 0.5f};
    FloatVec3 offset{0.0f, 0.0f, 0.0f};
    bool isTrigger = false;
    std::uint32_t layerMask = 1u;
};

struct RigidBody2DData {
    int bodyType = 1; // 0=Static, 1=Dynamic, 2=Kinematic
    float mass = 1.0f;
    float gravityScale = 1.0f;
    float linearDamping = 0.05f;
    float restitution = 0.2f;
    float friction = 0.5f;
    bool fixedRotation = false;
};

struct RigidBody3DData {
    int bodyType = 1; // 0=Static, 1=Dynamic, 2=Kinematic
    float mass = 1.0f;
    float gravityScale = 1.0f;
    float linearDamping = 0.05f;
    float restitution = 0.2f;
    float friction = 0.5f;
    bool freezeRotation = false;
};

struct AudioSourceData {
    std::string clipPath;
    float volume = 1.0f;
    float pitch = 1.0f;
    bool loop = false;
    bool playOnStart = false;
    bool spatial3D = true;
    float maxDistance = 25.0f;
};

struct AudioListenerData {
    bool primary = true;
    float masterVolume = 1.0f;
};

struct SignalConnectionData {
    std::string sourceComponent;
    std::string signalName;
    std::uint64_t targetEntityId = 0;
    std::string targetComponent;
    std::string targetMethod;
};

struct SequencerPlayerData {
    std::string clipPath;
    bool playOnStart = false;
    bool loop = true;
    float speed = 1.0f;
};

struct UiDocumentMountData {
    std::string xamlPath = "ui/MainHud.xaml";
    std::string controllerClass;
    bool worldSpace = false; // false = ScreenOverlay, true = WorldSpace3DQuad
    FloatVec2 worldSize{2.0f, 1.125f};
    float pixelsPerUnit = 400.0f;
    bool depthOcclude = true;
    bool interactable = true;
};

struct MotionSceneData {
    std::string sourcePath;
    std::string stateMachine;
    bool autoPlay = true;
    float speed = 1.0f;
    bool worldSpace3D = false;
    bool billboard3D = true;
    float pixelsPerUnit = 200.0f;
    bool syncHitboxesToPhysics = true;
};

struct Animator2DData {
    std::string controllerPath;     // @aero-anim2d (.anim2d) asset path
    std::string initialState;       // Optional state override
    bool autoPlay = true;
    float speed = 1.0f;
    int directionIndex = 16;        // 0..31 (0=N, 8=E, 16=S, 24=W)
    bool syncSpriteRenderer = true;
    bool syncHitboxesToPhysics = true;
    float pixelsPerUnit = 100.0f;
};

struct Socket2DData {
    std::string socketName;
    int sortingOrderOffset = 0;
    bool syncRotation = true;
    bool syncFlip = true;
    bool inheritVisibility = true;
    bool inheritMaskTint = false;
    std::string triggerEvent;
};
using SocketMountData = Socket2DData;

struct CharacterBody2DData {
    float maxSlopeAngleDeg = 46.0f;
    float floorSnapLength = 0.15f;
    float coyoteTimeSec = 0.10f;
    bool oneWayCollision = true;
};

struct PointLight2DData {
    FloatColor color{1.0f, 0.92f, 0.75f, 1.0f};
    float intensity = 1.5f;
    float radius = 6.0f;
    float heightZ = 1.2f;
};

struct ParticleEmitter2DData {
    FloatColor startColor{1.0f, 0.85f, 0.35f, 1.0f};
    FloatColor endColor{1.0f, 0.25f, 0.10f, 0.0f};
    float emissionRate = 24.0f;
    float lifetime = 1.0f;
    float speed = 3.0f;
    float spreadDeg = 45.0f;
    float startSize = 0.22f;
    float endSize = 0.04f;
    float gravityY = -2.0f;
    bool emitting = true;
    std::string texturePath;
    std::string sliceNamesCsv;
    float frameFps = 12.0f;
    int blendMode = 0;          // 0=Alpha, 1=Additive
    int sortingOrder = 20;
    float intervalJitter = 0.0f;
    int burstCount = 0;
};

struct ParticleEmitter3DData {
    FloatColor startColor{1.0f, 0.85f, 0.35f, 1.0f};
    FloatColor endColor{1.0f, 0.25f, 0.10f, 0.0f};
    float emissionRate = 32.0f;
    float lifetime = 0.8f;
    float speed = 4.0f;
    float spreadDeg = 35.0f;
    float startSize = 0.20f;
    float endSize = 0.03f;
    float gravityY = -2.0f;
    bool worldSpace = true;
    bool emitting = true;
};

struct Animator3DData {
    std::string clipName;
    float speed = 1.0f;
    bool playing = true;
    bool loop = true;
    float blendDuration = 0.20f;
    std::string attachBoneName;
    std::uint64_t attachChildEntityId = 0u;
};

struct CharacterBody3DData {
    float radius = 0.40f;
    float height = 1.80f;
    float maxSlopeAngleDeg = 46.0f;
    float stepHeight = 0.35f;
    float floorSnapLength = 0.20f;
    float coyoteTimeSec = 0.10f;
};

struct NavAgent3DData {
    FloatVec3 targetPosition{0.0f, 0.0f, 0.0f};
    float moveSpeed = 4.5f;
    float acceleration = 16.0f;
    float stoppingDistance = 0.25f;
    float avoidanceRadius = 0.50f;
    bool autoRepath = true;
    bool enabled = true;
};

struct ScriptComponentData {
    std::string canonicalTypeName;
    bool enabled = true;
    std::map<std::string, ScenePropertyValue> properties;
};

struct PrefabInstanceData {
    realscript::text::AssetGuid prefabGuid{};
    std::string prefabPath;
    // Key format: "<prefabEntityLocalId>/<Component>/<Property>" (e.g., "1/Transform/Position.X" or "1/Coin/Value")
    std::map<std::string, ScenePropertyValue> overrides;
};

struct EntityRecord {
    std::uint64_t id = 0;
    std::string name = "Entity";
    std::string uniqueName; // Optional Godot-style %UniqueName
    std::uint64_t parentId = 0;
    bool active = true;
    bool locked = false;
    FloatTransform3D localTransform{};

    std::optional<CameraComponent> camera;
    std::optional<Sprite2DData> sprite2D;
    std::optional<AnimatedSprite2DData> animatedSprite2D;
    std::optional<AnimationPlayerData> animationPlayer;
    std::optional<AnimationTreeData> animationTree;
    std::optional<Tilemap2D> tilemap2D;
    std::optional<TilemapGrid> tilemapGrid;
    std::optional<TilemapLayerComponent> tilemapLayer;
    std::optional<MeshRenderer3D> mesh3D;
    std::optional<DirectionalLight3D> dirLight3D;
    std::optional<PointLight3D> pointLight3D;
    std::optional<SpotLight3D> spotLight3D;
    std::optional<WorldEnvironment> worldEnvironment;
    std::optional<Collision2DData> collision2D;
    std::optional<Collider3DData> collider3D;
    std::optional<RigidBody2DData> rigidBody2D;
    std::optional<RigidBody3DData> rigidBody3D;
    std::optional<AudioSourceData> audioSource;
    std::optional<AudioListenerData> audioListener;
    std::optional<SequencerPlayerData> sequencerPlayer;
    std::optional<UiDocumentMountData> uiDocumentMount;
    std::optional<MotionSceneData> motionScene;
    std::optional<Animator2DData> animator2D;
    std::optional<Socket2DData> socket2D;
    std::optional<CharacterBody2DData> characterBody2D;
    std::optional<PointLight2DData> pointLight2D;
    std::optional<ParticleEmitter2DData> particleEmitter2D;
    std::optional<ParticleEmitter3DData> particleEmitter3D;
    std::optional<Animator3DData> animator3D;
    std::optional<CharacterBody3DData> characterBody3D;
    std::optional<NavAgent3DData> navAgent3D;
    std::vector<SignalConnectionData> signals;
    std::vector<ScriptComponentData> scripts;
    std::optional<PrefabInstanceData> prefabInstance;
};

struct FlattenedEntity {
    EntityRecord resolved;
    std::uint64_t documentEntityId = 0;    // Click picking maps back to owning entity in active SceneDocument
    std::uint64_t prefabSubEntityId = 0;   // Non-zero when expanded from a nested .ascene prefab
    std::set<std::string> overriddenPaths; // "<Component>/<Property>" paths overridden on this instance
};

class SceneDocument;

struct PrefabResolver {
    using CallbackFn = const SceneDocument* (*)(void* userData, const realscript::text::AssetGuid& guid, std::string_view fallbackPath);
    CallbackFn fn = nullptr;
    void* userData = nullptr;

    constexpr PrefabResolver() noexcept = default;
    constexpr PrefabResolver(std::nullptr_t) noexcept : fn(nullptr), userData(nullptr) {}
    constexpr PrefabResolver(CallbackFn f, void* ud) noexcept : fn(f), userData(ud) {}

    [[nodiscard]] explicit constexpr operator bool() const noexcept { return fn != nullptr; }
    [[nodiscard]] const SceneDocument* operator()(
        const realscript::text::AssetGuid& guid,
        std::string_view fallbackPath) const {
        return fn ? fn(userData, guid, fallbackPath) : nullptr;
    }
};
using PrefabResolverFn = PrefabResolver;

class SceneDocument {
public:
    SceneDocument();

    [[nodiscard]] realscript::text::AssetGuid Guid() const noexcept { return guid_; }
    void SetGuid(realscript::text::AssetGuid g) noexcept { guid_ = g; }

    [[nodiscard]] const std::string& SceneName() const noexcept { return sceneName_; }
    void SetSceneName(std::string name) { sceneName_ = std::move(name); }

    EntityRecord& CreateEntity(std::string name, std::uint64_t parentId = 0, std::uint64_t explicitId = 0);
    bool DestroyEntitySubtree(std::uint64_t entityId);
    bool ReparentEntity(std::uint64_t entityId, std::uint64_t newParentId);

    [[nodiscard]] EntityRecord* FindEntity(std::uint64_t entityId) noexcept;
    [[nodiscard]] const EntityRecord* FindEntity(std::uint64_t entityId) const noexcept;
    [[nodiscard]] const EntityRecord* FindByUniqueName(std::string_view uniqueName) const noexcept;

    [[nodiscard]] const std::vector<EntityRecord>& Entities() const noexcept { return entities_; }
    [[nodiscard]] std::vector<EntityRecord>& EntitiesMutable() noexcept { return entities_; }

    // Unified "<Component>/<Property>" path reflection for Undo/Redo, Inspector, Prefab Overrides & PlayPatchLog
    [[nodiscard]] static bool GetEntityProperty(
        const EntityRecord& entity,
        std::string_view componentPropPath,
        ScenePropertyValue& outVal);
    static bool SetEntityProperty(
        EntityRecord& entity,
        std::string_view componentPropPath,
        const ScenePropertyValue& val);

    // Built-in component management for Editor Inspector (+Add / -Remove Component)
    // Returns true if component was added/removed; false if unknown or already present/absent.
    static bool AddComponentByName(EntityRecord& entity, std::string_view componentName);
    static bool RemoveComponentByName(EntityRecord& entity, std::string_view componentName);
    static bool ResetComponentByName(EntityRecord& entity, std::string_view componentName);
    [[nodiscard]] static bool HasComponentByName(const EntityRecord& entity, std::string_view componentName) noexcept;
    [[nodiscard]] static std::vector<std::string_view> BuiltInComponentNames();

    // Nested .ascene Prefab Instancing & Override Management
    EntityRecord& InstantiatePrefab(
        realscript::text::AssetGuid prefabGuid,
        std::string prefabPath,
        std::string instanceName,
        std::uint64_t parentId = 0);
    bool SetPrefabOverride(
        std::uint64_t instanceEntityId,
        std::uint64_t targetPrefabLocalId,
        std::string_view componentPropPath,
        const ScenePropertyValue& val);
    bool RevertPrefabOverride(
        std::uint64_t instanceEntityId,
        std::uint64_t targetPrefabLocalId,
        std::string_view componentPropPath);
    bool ApplyOverridesToPrefab(
        std::uint64_t instanceEntityId,
        SceneDocument& targetPrefabDoc);

    // Extracts an entity subtree from this scene into a standalone reusable .ascene Prefab document
    // and replaces the subtree in-place with a PrefabInstance pointing to the new Prefab!
    bool ExtractSubtreeToPrefab(
        std::uint64_t subtreeRootId,
        std::string_view prefabRelativePath,
        SceneDocument& outPrefabDoc);

    [[nodiscard]] std::vector<FlattenedEntity> Flatten(const PrefabResolverFn& resolver = nullptr) const;
    [[nodiscard]] FloatMat4 ComputeWorldMatrix(std::uint64_t entityId) const noexcept;

    // Deterministic 1-property-per-line .ascene format (<15ms for 10,000 entities)
    [[nodiscard]] std::string SerializeToText() const;
    [[nodiscard]] std::string SerializeToTextV2() const;
    [[nodiscard]] bool ParseFromText(std::string_view text, std::string* outError = nullptr);

    [[nodiscard]] bool SaveToFile(const std::filesystem::path& path, std::string* outError = nullptr) const;
    [[nodiscard]] bool LoadFromFile(const std::filesystem::path& path, std::string* outError = nullptr);

    // Text-OFPA sharded directory mode (manifest scene.ascene + entities/<id>.aent)
    [[nodiscard]] bool SaveShardedDirectory(const std::filesystem::path& dirPath, std::string* outError = nullptr) const;
    [[nodiscard]] bool LoadShardedDirectory(const std::filesystem::path& dirPath, std::string* outError = nullptr);

private:
    void RebuildIndex() noexcept;
    [[nodiscard]] bool IsAncestorOf(std::uint64_t candidateAncestor, std::uint64_t node) const noexcept;

    realscript::text::AssetGuid guid_{};
    std::string sceneName_ = "UntitledScene";
    std::uint64_t nextEntityId_ = 1;
    std::vector<EntityRecord> entities_;
    std::unordered_map<std::uint64_t, std::size_t> idToIndex_;
};

} // namespace aero_engine
