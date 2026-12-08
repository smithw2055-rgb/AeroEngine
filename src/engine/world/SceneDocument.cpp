#include "aero_engine/world/SceneDocument.hpp"
#include "aero_engine/anim2d/SceneAnimationSpecs.hpp"
#include "aero_engine/assets/TextureLoader.hpp"
#include "aero_engine/assets/TileSetAsset.hpp"
#include "aero_engine/ecs/ComponentRegistry.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>

namespace aero_engine {

namespace {

constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;
constexpr float kRadToDeg = 180.0f / 3.14159265358979323846f;

[[nodiscard]] std::string_view Trim(std::string_view s) noexcept {
    while (!s.empty() && (s.front() == ' ' || s.front() == '\t' || s.front() == '\r' || s.front() == '\n')) {
        s.remove_prefix(1);
    }
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r' || s.back() == '\n')) {
        s.remove_suffix(1);
    }
    return s;
}

[[nodiscard]] std::string EscapeString(std::string_view s) {
    std::string out;
    out.reserve(s.size() + 2u);
    out.push_back('"');
    for (char c : s) {
        if (c == '"') out += "\\\"";
        else if (c == '\\') out += "\\\\";
        else if (c == '\n') out += "\\n";
        else if (c == '\r') out += "\\r";
        else out.push_back(c);
    }
    out.push_back('"');
    return out;
}

[[nodiscard]] bool UnescapeString(std::string_view s, std::string& out) {
    s = Trim(s);
    if (s.size() < 2u || s.front() != '"' || s.back() != '"') return false;
    out.clear();
    out.reserve(s.size() - 2u);
    for (std::size_t i = 1; i + 1 < s.size(); ++i) {
        const char c = s[i];
        if (c == '\\' && i + 2 < s.size()) {
            const char n = s[++i];
            if (n == 'n') out.push_back('\n');
            else if (n == 'r') out.push_back('\r');
            else out.push_back(n);
        } else {
            out.push_back(c);
        }
    }
    return true;
}

[[nodiscard]] std::string FormatFloat4(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.4f", v);
    return std::string(buf);
}

[[nodiscard]] bool ParseDoubleSv(std::string_view sv, double& out) noexcept {
    sv = Trim(sv);
    if (sv.empty()) return false;
    char buf[96];
    const std::size_t n = std::min<std::size_t>(sv.size(), sizeof(buf) - 1u);
    std::memcpy(buf, sv.data(), n);
    buf[n] = '\0';
    char* endp = nullptr;
    out = std::strtod(buf, &endp);
    return endp != buf;
}

[[nodiscard]] bool ParseU64Sv(std::string_view sv, std::uint64_t& out) noexcept {
    sv = Trim(sv);
    if (sv.empty()) return false;
    const auto res = std::from_chars(sv.data(), sv.data() + sv.size(), out);
    return res.ec == std::errc{};
}

[[nodiscard]] bool ParseI64Sv(std::string_view sv, std::int64_t& out) noexcept {
    sv = Trim(sv);
    if (sv.empty()) return false;
    const auto res = std::from_chars(sv.data(), sv.data() + sv.size(), out);
    return res.ec == std::errc{};
}

[[nodiscard]] std::vector<std::string_view> SplitCsv(std::string_view inner) {
    std::vector<std::string_view> parts;
    std::size_t start = 0;
    while (start <= inner.size()) {
        const std::size_t comma = inner.find(',', start);
        if (comma == std::string_view::npos) {
            parts.push_back(Trim(inner.substr(start)));
            break;
        }
        parts.push_back(Trim(inner.substr(start, comma - start)));
        start = comma + 1u;
    }
    return parts;
}

[[nodiscard]] bool ParseColorCsv(std::string_view val, FloatColor& out) {
    const auto p = SplitCsv(val);
    double r = 1.0, g = 1.0, b = 1.0, a = 1.0;
    if (p.size() >= 4u && ParseDoubleSv(p[0], r) && ParseDoubleSv(p[1], g) && ParseDoubleSv(p[2], b) && ParseDoubleSv(p[3], a)) {
        out = {static_cast<float>(r), static_cast<float>(g), static_cast<float>(b), static_cast<float>(a)};
        return true;
    }
    if (p.size() >= 3u && ParseDoubleSv(p[0], r) && ParseDoubleSv(p[1], g) && ParseDoubleSv(p[2], b)) {
        out = {static_cast<float>(r), static_cast<float>(g), static_cast<float>(b), 1.0f};
        return true;
    }
    return false;
}

void AppendEntityRecordLines(const EntityRecord& e, std::string& out) {
    out += "[entity id=" + std::to_string(e.id) + "]\n";
    out += "name=" + EscapeString(e.name) + "\n";
    if (!e.uniqueName.empty()) {
        out += "unique_name=" + EscapeString(e.uniqueName) + "\n";
    }
    out += "parent=" + std::to_string(e.parentId) + "\n";
    out += std::string("active=") + (e.active ? "true" : "false") + "\n";
    if (e.locked) {
        out += "locked=true\n";
    }
    out += "pos=" + FormatFloat4(e.localTransform.position.x) + "," +
           FormatFloat4(e.localTransform.position.y) + "," +
           FormatFloat4(e.localTransform.position.z) + "\n";
    out += "rot=" + FormatFloat4(e.localTransform.rotationEulerDeg.x) + "," +
           FormatFloat4(e.localTransform.rotationEulerDeg.y) + "," +
           FormatFloat4(e.localTransform.rotationEulerDeg.z) + "\n";
    out += "scale=" + FormatFloat4(e.localTransform.scale.x) + "," +
           FormatFloat4(e.localTransform.scale.y) + "," +
           FormatFloat4(e.localTransform.scale.z) + "\n";

    if (e.camera.has_value()) {
        const auto& c = *e.camera;
        out += "camera.projection=" + std::to_string(static_cast<int>(c.projection)) + "\n";
        out += "camera.fov=" + FormatFloat4(c.fovDegrees) + "\n";
        out += "camera.ortho_half_h=" + FormatFloat4(c.orthoHalfHeight) + "\n";
        out += "camera.near=" + FormatFloat4(c.nearPlane) + "\n";
        out += "camera.far=" + FormatFloat4(c.farPlane) + "\n";
        out += std::string("camera.primary=") + (c.isPrimary ? "true" : "false") + "\n";
        if (std::fabs(c.positionSmoothingSpeed) > 1e-6f) {
            out += "prop.CameraComponent.PositionSmoothing=\"" + FormatFloat4(c.positionSmoothingSpeed) + "\"\n";
        }
        if (std::fabs(c.deadzoneHalfExtents.x) > 1e-6f || std::fabs(c.deadzoneHalfExtents.y) > 1e-6f) {
            out += "prop.CameraComponent.DeadzoneExtents=\"" + FormatFloat4(c.deadzoneHalfExtents.x) + "," +
                   FormatFloat4(c.deadzoneHalfExtents.y) + "\"\n";
        }
        if (c.useWorldLimits) {
            out += "prop.CameraComponent.UseWorldLimits=\"true\"\n";
            out += "prop.CameraComponent.LimitMin=\"" + FormatFloat4(c.limitMin.x) + "," + FormatFloat4(c.limitMin.y) + "\"\n";
            out += "prop.CameraComponent.LimitMax=\"" + FormatFloat4(c.limitMax.x) + "," + FormatFloat4(c.limitMax.y) + "\"\n";
        }
        if (std::fabs(c.trauma) > 1e-6f) {
            out += "prop.CameraComponent.Trauma=\"" + FormatFloat4(c.trauma) + "\"\n";
        }
        if (c.followTargetId != 0u) {
            out += "prop.CameraComponent.FollowTargetId=\"" + std::to_string(c.followTargetId) + "\"\n";
        }
        if (std::fabs(c.armLength - 5.5f) > 1e-6f) {
            out += "prop.CameraComponent.ArmLength=\"" + FormatFloat4(c.armLength) + "\"\n";
        }
        if (std::fabs(c.socketOffset.x) > 1e-6f || std::fabs(c.socketOffset.y - 1.6f) > 1e-6f || std::fabs(c.socketOffset.z) > 1e-6f) {
            out += "prop.CameraComponent.SocketOffset=\"" + FormatFloat4(c.socketOffset.x) + "," +
                   FormatFloat4(c.socketOffset.y) + "," + FormatFloat4(c.socketOffset.z) + "\"\n";
        }
        if (!c.springCollision) {
            out += "prop.CameraComponent.SpringCollision=\"false\"\n";
        }
    }
    if (e.sprite2D.has_value()) {
        const auto& s = *e.sprite2D;
        out += "card.add=\"Sprite2D\"\n";
        out += "prop.Sprite2D.TexturePath=" + EscapeString(s.texturePath) + "\n";
        if (!s.normalMapPath.empty()) {
            out += "prop.Sprite2D.NormalMapPath=" + EscapeString(s.normalMapPath) + "\n";
        }
        if (!s.emissiveMapPath.empty()) {
            out += "prop.Sprite2D.EmissiveMapPath=" + EscapeString(s.emissiveMapPath) + "\n";
        }
        if (!s.sliceName.empty()) {
            out += "prop.Sprite2D.SliceName=" + EscapeString(s.sliceName) + "\n";
        }
        out += "prop.Sprite2D.Color=\"" + FormatFloat4(s.color.r) + "," + FormatFloat4(s.color.g) + "," +
               FormatFloat4(s.color.b) + "," + FormatFloat4(s.color.a) + "\"\n";
        if (s.maskTint.a > 1e-6f || s.maskTint.r > 1e-6f || s.maskTint.g > 1e-6f || s.maskTint.b > 1e-6f) {
            out += "prop.Sprite2D.MaskTint=\"" + FormatFloat4(s.maskTint.r) + "," + FormatFloat4(s.maskTint.g) + "," +
                   FormatFloat4(s.maskTint.b) + "," + FormatFloat4(s.maskTint.a) + "\"\n";
        }
        out += "prop.Sprite2D.Size=\"" + FormatFloat4(s.size.x) + "," + FormatFloat4(s.size.y) + "\"\n";
        out += "prop.Sprite2D.SortingOrder=\"" + std::to_string(s.sortingOrder) + "\"\n";
        if (std::fabs(s.pivot.x - 0.5f) > 1e-6f || std::fabs(s.pivot.y - 0.5f) > 1e-6f) {
            out += "prop.Sprite2D.Pivot=\"" + FormatFloat4(s.pivot.x) + "," + FormatFloat4(s.pivot.y) + "\"\n";
        }
        if (std::fabs(s.uvRect.x) > 1e-6f || std::fabs(s.uvRect.y) > 1e-6f ||
            std::fabs(s.uvRect.z - 1.0f) > 1e-6f || std::fabs(s.uvRect.w - 1.0f) > 1e-6f) {
            out += "prop.Sprite2D.UvRect=\"" + FormatFloat4(s.uvRect.x) + "," + FormatFloat4(s.uvRect.y) + "," +
                   FormatFloat4(s.uvRect.z) + "," + FormatFloat4(s.uvRect.w) + "\"\n";
        }
        if (std::fabs(s.nineSliceBorders.x) > 1e-6f || std::fabs(s.nineSliceBorders.y) > 1e-6f ||
            std::fabs(s.nineSliceBorders.z) > 1e-6f || std::fabs(s.nineSliceBorders.w) > 1e-6f) {
            out += "prop.Sprite2D.NineSliceBorders=\"" + FormatFloat4(s.nineSliceBorders.x) + "," +
                   FormatFloat4(s.nineSliceBorders.y) + "," + FormatFloat4(s.nineSliceBorders.z) + "," +
                   FormatFloat4(s.nineSliceBorders.w) + "\"\n";
        }
        if (s.flipX) out += "prop.Sprite2D.FlipX=\"true\"\n";
        if (s.flipY) out += "prop.Sprite2D.FlipY=\"true\"\n";
        if (s.ySortEnabled) out += "prop.Sprite2D.YSort=\"true\"\n";
        if (s.pixelSnap) out += "prop.Sprite2D.PixelSnap=\"true\"\n";
        if (s.billboardMode != 0) {
            out += "prop.Sprite2D.BillboardMode=\"" + std::to_string(s.billboardMode) + "\"\n";
        }
    }
    if (e.animatedSprite2D.has_value()) {
        const auto& as = *e.animatedSprite2D;
        out += "card.add=\"AnimatedSprite2D\"\n";
        if (!as.atlasPath.empty()) out += "prop.AnimatedSprite2D.AtlasPath=" + EscapeString(as.atlasPath) + "\n";
        out += "prop.AnimatedSprite2D.Animation=" + EscapeString(as.animation) + "\n";
        out += "prop.AnimatedSprite2D.Frame=\"" + std::to_string(as.frame) + "\"\n";
        out += std::string("prop.AnimatedSprite2D.Playing=") + (as.playing ? "\"true\"" : "\"false\"") + "\n";
        out += "prop.AnimatedSprite2D.SpeedScale=\"" + FormatFloat4(as.speedScale) + "\"\n";
        out += "prop.AnimatedSprite2D.Size=\"" + FormatFloat4(as.size.x) + "," + FormatFloat4(as.size.y) + "\"\n";
        out += "prop.AnimatedSprite2D.Pivot=\"" + FormatFloat4(as.pivot.x) + "," + FormatFloat4(as.pivot.y) + "\"\n";
        if (std::fabs(as.offset.x) > 1e-6f || std::fabs(as.offset.y) > 1e-6f) {
            out += "prop.AnimatedSprite2D.Offset=\"" + FormatFloat4(as.offset.x) + "," + FormatFloat4(as.offset.y) + "\"\n";
        }
        if (as.flipH) out += "prop.AnimatedSprite2D.FlipH=\"true\"\n";
        if (as.flipV) out += "prop.AnimatedSprite2D.FlipV=\"true\"\n";
        if (as.ySortEnabled) out += "prop.AnimatedSprite2D.YSort=\"true\"\n";
        if (as.pixelSnap) out += "prop.AnimatedSprite2D.PixelSnap=\"true\"\n";
        out += "prop.AnimatedSprite2D.SortingOrder=\"" + std::to_string(as.sortingOrder) + "\"\n";
        if (!as.spriteFramesSpec.empty()) out += "prop.AnimatedSprite2D.SpriteFramesSpec=" + EscapeString(as.spriteFramesSpec) + "\n";
    }
    if (e.animationPlayer.has_value()) {
        const auto& ap = *e.animationPlayer;
        out += "card.add=\"AnimationPlayer\"\n";
        if (!ap.assignedAnimation.empty()) out += "prop.AnimationPlayer.AssignedAnimation=" + EscapeString(ap.assignedAnimation) + "\n";
        if (!ap.autoplay.empty()) out += "prop.AnimationPlayer.Autoplay=" + EscapeString(ap.autoplay) + "\n";
        out += std::string("prop.AnimationPlayer.Playing=") + (ap.playing ? "\"true\"" : "\"false\"") + "\n";
        out += "prop.AnimationPlayer.SpeedScale=\"" + FormatFloat4(ap.speedScale) + "\"\n";
        out += "prop.AnimationPlayer.RootNodePath=" + EscapeString(ap.rootNodePath) + "\n";
        if (!ap.animationsSpec.empty()) out += "prop.AnimationPlayer.AnimationsSpec=" + EscapeString(ap.animationsSpec) + "\n";
    }
    if (e.animationTree.has_value()) {
        const auto& at = *e.animationTree;
        out += "card.add=\"AnimationTree\"\n";
        out += "prop.AnimationTree.AnimPlayerPath=" + EscapeString(at.animPlayerPath) + "\n";
        out += std::string("prop.AnimationTree.Active=") + (at.active ? "\"true\"" : "\"false\"") + "\n";
        out += "prop.AnimationTree.AdvanceMode=\"" + std::to_string(at.advanceMode) + "\"\n";
        if (!at.initialState.empty()) out += "prop.AnimationTree.InitialState=" + EscapeString(at.initialState) + "\n";
        if (!at.treeSpec.empty()) out += "prop.AnimationTree.TreeSpec=" + EscapeString(at.treeSpec) + "\n";
    }
    if (e.tilemap2D.has_value()) {
        const auto& tm = *e.tilemap2D;
        out += "tilemap2d.dims=" + std::to_string(tm.width) + "," + std::to_string(tm.height) + "," + FormatFloat4(tm.tileSize) + "\n";
        out += "tilemap2d.color=" + FormatFloat4(tm.tileColor.r) + "," + FormatFloat4(tm.tileColor.g) + "," +
               FormatFloat4(tm.tileColor.b) + "," + FormatFloat4(tm.tileColor.a) + "\n";
        if (!tm.tilesetPath.empty() || tm.tilesetGuid.high != 0 || tm.tilesetGuid.low != 0) {
            out += "tilemap2d.tileset_guid=" + tm.tilesetGuid.toString() + "\n";
            out += "tilemap2d.tileset_path=" + EscapeString(tm.tilesetPath) + "\n";
        }
        if (tm.tilesetCols != 4 || tm.tilesetRows != 4) {
            out += "tilemap2d.tileset_grid=" + std::to_string(tm.tilesetCols) + "," + std::to_string(tm.tilesetRows) + "\n";
        }
        if (tm.autoTileEnabled) out += "prop.Tilemap2D.AutoTile=\"true\"\n";
        if (!tm.collisionEnabled) out += "prop.Tilemap2D.CollisionEnabled=\"false\"\n";
        if (tm.oneWayPlatform) out += "prop.Tilemap2D.OneWayPlatform=\"true\"\n";
        if (tm.collisionLayer != 1u) out += "prop.Tilemap2D.CollisionLayer=\"" + std::to_string(tm.collisionLayer) + "\"\n";
        if (tm.activeLayerIndex != 0) {
            out += "tilemap2d.active_layer=" + std::to_string(tm.activeLayerIndex) + "\n";
        }
        const auto& l0Cells = tm.layers.empty() ? tm.cells : tm.layers[0].cells;
        out += "tilemap2d.cells=";
        for (std::size_t i = 0; i < l0Cells.size(); ++i) {
            if (i > 0) out.push_back(',');
            out += std::to_string(l0Cells[i]);
        }
        out.push_back('\n');
        for (std::size_t li = 0; li < tm.layers.size(); ++li) {
            const auto& layer = tm.layers[li];
            out += "tilemap2d.layer=" + std::to_string(li) + "," +
                   std::string(layer.visible ? "1" : "0") + "," +
                   std::to_string(layer.sortingOrder) + "," +
                   EscapeString(layer.name) + "|";
            for (std::size_t i = 0; i < layer.cells.size(); ++i) {
                if (i > 0) out.push_back(',');
                out += std::to_string(layer.cells[i]);
            }
            out.push_back('\n');
        }
    }
    if (e.tilemapGrid.has_value()) {
        const auto& g = *e.tilemapGrid;
        out += "card.add=\"TilemapGrid\"\n";
        out += "prop.TilemapGrid.Width=\"" + std::to_string(g.width) + "\"\n";
        out += "prop.TilemapGrid.Height=\"" + std::to_string(g.height) + "\"\n";
        out += "prop.TilemapGrid.TileSize=\"" + FormatFloat4(g.tileSize) + "\"\n";
        if (g.cellSizeX > 0.0f) out += "prop.TilemapGrid.CellSizeX=\"" + FormatFloat4(g.cellSizeX) + "\"\n";
        if (g.cellSizeY > 0.0f) out += "prop.TilemapGrid.CellSizeY=\"" + FormatFloat4(g.cellSizeY) + "\"\n";
        if (g.gridShape != 0) out += "prop.TilemapGrid.GridShape=\"" + std::to_string(g.gridShape) + "\"\n";
        if (g.ySortEnabled) out += "prop.TilemapGrid.YSort=\"true\"\n";
        if (!g.tileSetPath.empty()) {
            out += "prop.TilemapGrid.TileSetPath=" + EscapeString(g.tileSetPath) + "\n";
        }
        if (!g.tilesetPath.empty()) {
            out += "prop.TilemapGrid.TilesetPath=" + EscapeString(g.tilesetPath) + "\n";
        }
        out += "prop.TilemapGrid.TilesetCols=\"" + std::to_string(g.tilesetCols) + "\"\n";
        out += "prop.TilemapGrid.TilesetRows=\"" + std::to_string(g.tilesetRows) + "\"\n";
    }
    if (e.tilemapLayer.has_value()) {
        const auto& l = *e.tilemapLayer;
        out += "card.add=\"TilemapLayer\"\n";
        out += "prop.TilemapLayer.LayerKind=\"" + std::to_string(l.layerKind) + "\"\n";
        if (l.layerMode != 0) out += "prop.TilemapLayer.LayerMode=\"" + std::to_string(l.layerMode) + "\"\n";
        out += "prop.TilemapLayer.SortingOrder=\"" + std::to_string(l.sortingOrder) + "\"\n";
        if (!l.tileSetPath.empty()) {
            out += "prop.TilemapLayer.TileSetPath=" + EscapeString(l.tileSetPath) + "\n";
        }
        if (!l.tilesetPath.empty()) {
            out += "prop.TilemapLayer.TilesetPath=" + EscapeString(l.tilesetPath) + "\n";
        }
        if (l.tilesetCols > 0) out += "prop.TilemapLayer.TilesetCols=\"" + std::to_string(l.tilesetCols) + "\"\n";
        if (l.tilesetRows > 0) out += "prop.TilemapLayer.TilesetRows=\"" + std::to_string(l.tilesetRows) + "\"\n";
        if (l.width > 0) out += "prop.TilemapLayer.Width=\"" + std::to_string(l.width) + "\"\n";
        if (l.height > 0) out += "prop.TilemapLayer.Height=\"" + std::to_string(l.height) + "\"\n";
        if (l.tileSize > 0.0f) out += "prop.TilemapLayer.TileSize=\"" + FormatFloat4(l.tileSize) + "\"\n";
        if (std::fabs(l.elevationStepY - 0.35f) > 1e-4f) out += "prop.TilemapLayer.ElevationStepY=\"" + FormatFloat4(l.elevationStepY) + "\"\n";
        if (l.ySortEnabled) out += "prop.TilemapLayer.YSort=\"true\"\n";
        if (l.terrainSetId != 1) out += "prop.TilemapLayer.TerrainSetId=\"" + std::to_string(l.terrainSetId) + "\"\n";
        out += "prop.TilemapLayer.AutoTile=\"" + std::string(l.autoTileEnabled ? "true" : "false") + "\"\n";
        out += "prop.TilemapLayer.CollisionEnabled=\"" + std::string(l.collisionEnabled ? "true" : "false") + "\"\n";
        out += "prop.TilemapLayer.OneWayPlatform=\"" + std::string(l.oneWayPlatform ? "true" : "false") + "\"\n";
        out += "prop.TilemapLayer.CollisionLayer=\"" + std::to_string(l.collisionLayer) + "\"\n";
        out += "prop.TilemapLayer.Color=\"" + FormatFloat4(l.tileColor.r) + "," + FormatFloat4(l.tileColor.g) + "," +
               FormatFloat4(l.tileColor.b) + "," + FormatFloat4(l.tileColor.a) + "\"\n";
        if (!l.chunks.empty()) {
            std::vector<const TileChunk16*> sorted;
            sorted.reserve(l.chunks.size());
            for (const auto& [_, ch] : l.chunks) {
                if (!ch.IsEmpty()) sorted.push_back(&ch);
            }
            std::sort(sorted.begin(), sorted.end(), [](const TileChunk16* a, const TileChunk16* b) {
                return (a->cy != b->cy) ? (a->cy < b->cy) : (a->cx < b->cx);
            });
            for (const TileChunk16* ch : sorted) {
                std::vector<int> ids(ch->tileIds.begin(), ch->tileIds.end());
                std::vector<int> flgs(TileChunk16::kCellCount, 0);
                bool anyFlags = false;
                for (int ci = 0; ci < TileChunk16::kCellCount; ++ci) {
                    const std::uint32_t fv = ch->flags[static_cast<std::size_t>(ci)];
                    if (fv != 0u) anyFlags = true;
                    flgs[static_cast<std::size_t>(ci)] = static_cast<int>(fv);
                }
                out += "chunk.TilemapLayer=\"" + std::to_string(ch->cx) + "," + std::to_string(ch->cy) + "|" +
                       ecs::BlobChunkCodec::EncodeIntGridRleBase64(ids);
                if (anyFlags) {
                    out += "|" + ecs::BlobChunkCodec::EncodeIntGridRleBase64(flgs);
                }
                out += "\"\n";
            }
        }
        if (l.chunks.empty() && !l.cells.empty()) {
            out += "blob.TilemapLayer.Cells=\"" + ecs::BlobChunkCodec::EncodeIntGridRleBase64(l.cells) + "\"\n";
        }
        if (!l.cellPolygons.empty()) {
            std::vector<std::pair<std::uint64_t, const TileNavCellPolygon*>> sortedPolys;
            sortedPolys.reserve(l.cellPolygons.size());
            for (const auto& [pk, pv] : l.cellPolygons) {
                if (pv.normVerts.size() >= 6u) sortedPolys.emplace_back(pk, &pv);
            }
            std::sort(sortedPolys.begin(), sortedPolys.end(), [](const auto& a, const auto& b) {
                return a.first < b.first;
            });
            for (const auto& [pk, pv] : sortedPolys) {
                const int ptx = static_cast<int>(static_cast<std::int32_t>(pk >> 32u));
                const int pty = static_cast<int>(static_cast<std::int32_t>(pk & 0xFFFFFFFFu));
                out += "navpoly.TilemapLayer=\"" + std::to_string(ptx) + "," + std::to_string(pty) + "|" +
                       (pv->invert ? "block|" : "walk|");
                for (std::size_t vi = 0u; vi < pv->normVerts.size(); ++vi) {
                    if (vi > 0u) out.push_back(',');
                    out += FormatFloat4(pv->normVerts[vi]);
                }
                out += "\"\n";
            }
        }
    }
    if (e.mesh3D.has_value()) {
        const auto& m = *e.mesh3D;
        out += "mesh3d.primitive=" + std::to_string(static_cast<int>(m.primitive)) + "\n";
        out += "mesh3d.guid=" + m.meshGuid.toString() + "\n";
        out += "mesh3d.path=" + EscapeString(m.meshPath) + "\n";
        if (!m.materialPath.empty()) {
            out += "mesh3d.material=" + EscapeString(m.materialPath) + "\n";
        }
        out += "mesh3d.albedo=" + FormatFloat4(m.albedo.r) + "," + FormatFloat4(m.albedo.g) + "," +
               FormatFloat4(m.albedo.b) + "," + FormatFloat4(m.albedo.a) + "\n";
        out += "mesh3d.metallic=" + FormatFloat4(m.metallic) + "\n";
        out += "mesh3d.roughness=" + FormatFloat4(m.roughness) + "\n";
        out += std::string("mesh3d.unlit=") + (m.unlit ? "true" : "false") + "\n";
        if (m.stylizedToon) {
            out += "prop.MeshRenderer3D.StylizedToon=\"true\"\n";
            out += "prop.MeshRenderer3D.ToonSteps=\"" + FormatFloat4(m.toonSteps) + "\"\n";
            out += "prop.MeshRenderer3D.RimStrength=\"" + FormatFloat4(m.rimStrength) + "\"\n";
        }
    }
    if (e.dirLight3D.has_value()) {
        const auto& l = *e.dirLight3D;
        out += "light3d.color=" + FormatFloat4(l.color.r) + "," + FormatFloat4(l.color.g) + "," +
               FormatFloat4(l.color.b) + "," + FormatFloat4(l.color.a) + "\n";
        out += "light3d.intensity=" + FormatFloat4(l.intensity) + "\n";
        out += std::string("light3d.shadows=") + (l.castShadows ? "true" : "false") + "\n";
        out += "prop.DirectionalLight3D.CsmCascades=\"" + std::to_string(l.csmCascades) + "\"\n";
        out += "prop.DirectionalLight3D.ShadowOrthoExtent=\"" + FormatFloat4(l.shadowOrthoExtent) + "\"\n";
    }
    if (e.pointLight3D.has_value()) {
        const auto& pl = *e.pointLight3D;
        out += "pointlight3d.color=" + FormatFloat4(pl.color.r) + "," + FormatFloat4(pl.color.g) + "," +
               FormatFloat4(pl.color.b) + "," + FormatFloat4(pl.color.a) + "\n";
        out += "pointlight3d.intensity=" + FormatFloat4(pl.intensity) + "\n";
        out += "pointlight3d.range=" + FormatFloat4(pl.range) + "\n";
        out += std::string("pointlight3d.shadows=") + (pl.castShadows ? "true" : "false") + "\n";
    }
    if (e.spotLight3D.has_value()) {
        const auto& sl = *e.spotLight3D;
        out += "spotlight3d.color=" + FormatFloat4(sl.color.r) + "," + FormatFloat4(sl.color.g) + "," +
               FormatFloat4(sl.color.b) + "," + FormatFloat4(sl.color.a) + "\n";
        out += "spotlight3d.intensity=" + FormatFloat4(sl.intensity) + "\n";
        out += "spotlight3d.range=" + FormatFloat4(sl.range) + "\n";
        out += "spotlight3d.inner_cone=" + FormatFloat4(sl.innerConeDeg) + "\n";
        out += "spotlight3d.outer_cone=" + FormatFloat4(sl.outerConeDeg) + "\n";
    }
    if (e.worldEnvironment.has_value()) {
        const auto& env = *e.worldEnvironment;
        out += "worldenv.sky_top=" + FormatFloat4(env.skyTop.r) + "," + FormatFloat4(env.skyTop.g) + "," +
               FormatFloat4(env.skyTop.b) + "," + FormatFloat4(env.skyTop.a) + "\n";
        out += "worldenv.sky_horizon=" + FormatFloat4(env.skyHorizon.r) + "," + FormatFloat4(env.skyHorizon.g) + "," +
               FormatFloat4(env.skyHorizon.b) + "," + FormatFloat4(env.skyHorizon.a) + "\n";
        out += "worldenv.ground=" + FormatFloat4(env.groundColor.r) + "," + FormatFloat4(env.groundColor.g) + "," +
               FormatFloat4(env.groundColor.b) + "," + FormatFloat4(env.groundColor.a) + "\n";
        out += "worldenv.fog_density=" + FormatFloat4(env.fogDensity) + "\n";
        out += "worldenv.fog_color=" + FormatFloat4(env.fogColor.r) + "," + FormatFloat4(env.fogColor.g) + "," +
               FormatFloat4(env.fogColor.b) + "," + FormatFloat4(env.fogColor.a) + "\n";
        out += "worldenv.exposure=" + FormatFloat4(env.exposure) + "\n";
        out += "prop.WorldEnvironment.IblIntensity=\"" + FormatFloat4(env.iblIntensity) + "\"\n";
        out += std::string("prop.WorldEnvironment.EnableBloom=") + (env.enableBloom ? "\"true\"" : "\"false\"") + "\n";
        out += "prop.WorldEnvironment.BloomThreshold=\"" + FormatFloat4(env.bloomThreshold) + "\"\n";
        out += "prop.WorldEnvironment.BloomIntensity=\"" + FormatFloat4(env.bloomIntensity) + "\"\n";
        out += std::string("prop.WorldEnvironment.EnableSsao=") + (env.enableSsao ? "\"true\"" : "\"false\"") + "\n";
        out += "prop.WorldEnvironment.SsaoIntensity=\"" + FormatFloat4(env.ssaoIntensity) + "\"\n";
        out += std::string("prop.WorldEnvironment.EnableFxaa=") + (env.enableFxaa ? "\"true\"" : "\"false\"") + "\n";
    }
    if (e.collision2D.has_value()) {
        const auto& c = *e.collision2D;
        out += "card.add=\"Collision2D\"\n";
        if (c.shapeKind != 0) out += "prop.Collision2D.Shape=\"" + std::to_string(c.shapeKind) + "\"\n";
        if (c.role != 0) out += "prop.Collision2D.Role=\"" + std::to_string(c.role) + "\"\n";
        out += "prop.Collision2D.HalfExtents=\"" + FormatFloat4(c.halfExtents.x) + "," + FormatFloat4(c.halfExtents.y) + "\"\n";
        if (c.shapeKind != 0) out += "prop.Collision2D.Radius=\"" + FormatFloat4(c.radius) + "\"\n";
        out += "prop.Collision2D.Offset=\"" + FormatFloat4(c.offset.x) + "," + FormatFloat4(c.offset.y) + "\"\n";
        out += std::string("prop.Collision2D.IsTrigger=") + (c.isTrigger ? "\"true\"" : "\"false\"") + "\n";
        if (c.disabled) out += "prop.Collision2D.Disabled=\"true\"\n";
        if (c.oneWayCollision) out += "prop.Collision2D.OneWayCollision=\"true\"\n";
        out += "prop.Collision2D.LayerMask=\"" + std::to_string(c.layerMask) + "\"\n";
    }
    if (e.collider3D.has_value()) {
        const auto& c = *e.collider3D;
        if (c.shapeKind != 0) {
            out += "collider3d.shape=" + std::to_string(c.shapeKind) + "\n";
        }
        out += "collider3d.extents=" + FormatFloat4(c.halfExtents.x) + "," + FormatFloat4(c.halfExtents.y) + "," + FormatFloat4(c.halfExtents.z) + "\n";
        out += "collider3d.offset=" + FormatFloat4(c.offset.x) + "," + FormatFloat4(c.offset.y) + "," + FormatFloat4(c.offset.z) + "\n";
        out += std::string("collider3d.trigger=") + (c.isTrigger ? "true" : "false") + "\n";
        out += "collider3d.layer=" + std::to_string(c.layerMask) + "\n";
    }
    if (e.rigidBody2D.has_value()) {
        const auto& rb = *e.rigidBody2D;
        out += "rb2d.type=" + std::to_string(rb.bodyType) + "\n";
        out += "rb2d.mass=" + FormatFloat4(rb.mass) + "\n";
        out += "rb2d.gravity_scale=" + FormatFloat4(rb.gravityScale) + "\n";
        out += "rb2d.linear_damping=" + FormatFloat4(rb.linearDamping) + "\n";
        out += "rb2d.restitution=" + FormatFloat4(rb.restitution) + "\n";
        out += "rb2d.friction=" + FormatFloat4(rb.friction) + "\n";
        out += std::string("rb2d.fixed_rotation=") + (rb.fixedRotation ? "true" : "false") + "\n";
    }
    if (e.rigidBody3D.has_value()) {
        const auto& rb = *e.rigidBody3D;
        out += "rb3d.type=" + std::to_string(rb.bodyType) + "\n";
        out += "rb3d.mass=" + FormatFloat4(rb.mass) + "\n";
        out += "rb3d.gravity_scale=" + FormatFloat4(rb.gravityScale) + "\n";
        out += "rb3d.linear_damping=" + FormatFloat4(rb.linearDamping) + "\n";
        out += "rb3d.restitution=" + FormatFloat4(rb.restitution) + "\n";
        out += "rb3d.friction=" + FormatFloat4(rb.friction) + "\n";
        out += std::string("rb3d.freeze_rotation=") + (rb.freezeRotation ? "true" : "false") + "\n";
    }
    if (e.audioSource.has_value()) {
        const auto& as = *e.audioSource;
        out += "audio_src.clip=" + EscapeString(as.clipPath) + "\n";
        out += "audio_src.volume=" + FormatFloat4(as.volume) + "\n";
        out += "audio_src.pitch=" + FormatFloat4(as.pitch) + "\n";
        out += std::string("audio_src.loop=") + (as.loop ? "true" : "false") + "\n";
        out += std::string("audio_src.play_on_start=") + (as.playOnStart ? "true" : "false") + "\n";
        out += std::string("audio_src.spatial3d=") + (as.spatial3D ? "true" : "false") + "\n";
        out += "audio_src.max_dist=" + FormatFloat4(as.maxDistance) + "\n";
    }
    if (e.audioListener.has_value()) {
        const auto& al = *e.audioListener;
        out += std::string("audio_listener.primary=") + (al.primary ? "true" : "false") + "\n";
        out += "audio_listener.master_volume=" + FormatFloat4(al.masterVolume) + "\n";
    }
    if (e.sequencerPlayer.has_value()) {
        const auto& sp = *e.sequencerPlayer;
        out += "sequencer.clip=" + EscapeString(sp.clipPath) + "\n";
        out += std::string("sequencer.play_on_start=") + (sp.playOnStart ? "true" : "false") + "\n";
        out += std::string("sequencer.loop=") + (sp.loop ? "true" : "false") + "\n";
        out += "sequencer.speed=" + FormatFloat4(sp.speed) + "\n";
    }
    if (e.uiDocumentMount.has_value()) {
        const auto& ui = *e.uiDocumentMount;
        out += "card.add=\"UiDocumentMount\"\n";
        out += "prop.UiDocumentMount.XamlPath=" + EscapeString(ui.xamlPath) + "\n";
        if (!ui.controllerClass.empty()) {
            out += "prop.UiDocumentMount.ControllerClass=" + EscapeString(ui.controllerClass) + "\n";
        }
        out += std::string("prop.UiDocumentMount.WorldSpace=") + (ui.worldSpace ? "\"true\"" : "\"false\"") + "\n";
        out += "prop.UiDocumentMount.WorldSize=\"" + FormatFloat4(ui.worldSize.x) + "," + FormatFloat4(ui.worldSize.y) + "\"\n";
        out += "prop.UiDocumentMount.PixelsPerUnit=\"" + FormatFloat4(ui.pixelsPerUnit) + "\"\n";
        out += std::string("prop.UiDocumentMount.DepthOcclude=") + (ui.depthOcclude ? "\"true\"" : "\"false\"") + "\n";
        out += std::string("prop.UiDocumentMount.Interactable=") + (ui.interactable ? "\"true\"" : "\"false\"") + "\n";
    }
    if (e.motionScene.has_value()) {
        const auto& ms = *e.motionScene;
        out += "card.add=\"MotionScene\"\n";
        out += "prop.MotionScene.Source=" + EscapeString(ms.sourcePath) + "\n";
        if (!ms.stateMachine.empty()) {
            out += "prop.MotionScene.StateMachine=" + EscapeString(ms.stateMachine) + "\n";
        }
        out += std::string("prop.MotionScene.AutoPlay=") + (ms.autoPlay ? "\"true\"" : "\"false\"") + "\n";
        out += "prop.MotionScene.Speed=\"" + FormatFloat4(ms.speed) + "\"\n";
        out += "prop.MotionScene.PixelsPerUnit=\"" + FormatFloat4(ms.pixelsPerUnit) + "\"\n";
        if (ms.worldSpace3D) out += "prop.MotionScene.WorldSpace3D=\"true\"\n";
        if (!ms.syncHitboxesToPhysics) out += "prop.MotionScene.SyncHitboxes=\"false\"\n";
    }
    if (e.animator2D.has_value()) {
        const auto& a2 = *e.animator2D;
        out += "card.add=\"Animator2D\"\n";
        out += "prop.Animator2D.ControllerPath=" + EscapeString(a2.controllerPath) + "\n";
        if (!a2.initialState.empty()) out += "prop.Animator2D.InitialState=" + EscapeString(a2.initialState) + "\n";
        out += std::string("prop.Animator2D.AutoPlay=") + (a2.autoPlay ? "\"true\"" : "\"false\"") + "\n";
        out += "prop.Animator2D.Speed=\"" + FormatFloat4(a2.speed) + "\"\n";
        out += "prop.Animator2D.DirectionIndex=\"" + std::to_string(a2.directionIndex) + "\"\n";
        if (!a2.syncSpriteRenderer) out += "prop.Animator2D.SyncSpriteRenderer=\"false\"\n";
        if (!a2.syncHitboxesToPhysics) out += "prop.Animator2D.SyncHitboxes=\"false\"\n";
        out += "prop.Animator2D.PixelsPerUnit=\"" + FormatFloat4(a2.pixelsPerUnit) + "\"\n";
    }
    if (e.socket2D.has_value()) {
        const auto& sm = *e.socket2D;
        out += "card.add=\"Socket2D\"\n";
        if (!sm.socketName.empty()) {
            out += "prop.Socket2D.SocketName=" + EscapeString(sm.socketName) + "\n";
        }
        out += "prop.Socket2D.SortingOrderOffset=\"" + std::to_string(sm.sortingOrderOffset) + "\"\n";
        out += std::string("prop.Socket2D.SyncRotation=") + (sm.syncRotation ? "\"true\"" : "\"false\"") + "\n";
        out += std::string("prop.Socket2D.SyncFlip=") + (sm.syncFlip ? "\"true\"" : "\"false\"") + "\n";
        out += std::string("prop.Socket2D.InheritVisibility=") + (sm.inheritVisibility ? "\"true\"" : "\"false\"") + "\n";
        if (sm.inheritMaskTint) out += "prop.Socket2D.InheritMaskTint=\"true\"\n";
        if (!sm.triggerEvent.empty()) out += "prop.Socket2D.TriggerEvent=" + EscapeString(sm.triggerEvent) + "\n";
    }
    if (e.characterBody2D.has_value()) {
        const auto& cb = *e.characterBody2D;
        out += "card.add=\"CharacterBody2D\"\n";
        out += "prop.CharacterBody2D.MaxSlopeAngle=\"" + FormatFloat4(cb.maxSlopeAngleDeg) + "\"\n";
        out += "prop.CharacterBody2D.FloorSnapLength=\"" + FormatFloat4(cb.floorSnapLength) + "\"\n";
        out += "prop.CharacterBody2D.CoyoteTime=\"" + FormatFloat4(cb.coyoteTimeSec) + "\"\n";
        out += std::string("prop.CharacterBody2D.OneWayCollision=") + (cb.oneWayCollision ? "\"true\"" : "\"false\"") + "\n";
    }
    if (e.pointLight2D.has_value()) {
        const auto& pl = *e.pointLight2D;
        out += "card.add=\"PointLight2D\"\n";
        out += "prop.PointLight2D.Color=\"" + FormatFloat4(pl.color.r) + "," + FormatFloat4(pl.color.g) + "," +
               FormatFloat4(pl.color.b) + "," + FormatFloat4(pl.color.a) + "\"\n";
        out += "prop.PointLight2D.Intensity=\"" + FormatFloat4(pl.intensity) + "\"\n";
        out += "prop.PointLight2D.Radius=\"" + FormatFloat4(pl.radius) + "\"\n";
        out += "prop.PointLight2D.HeightZ=\"" + FormatFloat4(pl.heightZ) + "\"\n";
    }
    if (e.particleEmitter2D.has_value()) {
        const auto& pe = *e.particleEmitter2D;
        out += "card.add=\"ParticleEmitter2D\"\n";
        out += "prop.ParticleEmitter2D.StartColor=\"" + FormatFloat4(pe.startColor.r) + "," + FormatFloat4(pe.startColor.g) + "," +
               FormatFloat4(pe.startColor.b) + "," + FormatFloat4(pe.startColor.a) + "\"\n";
        out += "prop.ParticleEmitter2D.EndColor=\"" + FormatFloat4(pe.endColor.r) + "," + FormatFloat4(pe.endColor.g) + "," +
               FormatFloat4(pe.endColor.b) + "," + FormatFloat4(pe.endColor.a) + "\"\n";
        out += "prop.ParticleEmitter2D.EmissionRate=\"" + FormatFloat4(pe.emissionRate) + "\"\n";
        out += "prop.ParticleEmitter2D.Lifetime=\"" + FormatFloat4(pe.lifetime) + "\"\n";
        out += "prop.ParticleEmitter2D.Speed=\"" + FormatFloat4(pe.speed) + "\"\n";
        out += "prop.ParticleEmitter2D.SpreadDeg=\"" + FormatFloat4(pe.spreadDeg) + "\"\n";
        out += "prop.ParticleEmitter2D.StartSize=\"" + FormatFloat4(pe.startSize) + "\"\n";
        out += "prop.ParticleEmitter2D.EndSize=\"" + FormatFloat4(pe.endSize) + "\"\n";
        out += "prop.ParticleEmitter2D.GravityY=\"" + FormatFloat4(pe.gravityY) + "\"\n";
        out += std::string("prop.ParticleEmitter2D.Emitting=") + (pe.emitting ? "\"true\"" : "\"false\"") + "\n";
        if (!pe.texturePath.empty()) out += "prop.ParticleEmitter2D.TexturePath=" + EscapeString(pe.texturePath) + "\n";
        if (!pe.sliceNamesCsv.empty()) out += "prop.ParticleEmitter2D.SliceNamesCsv=" + EscapeString(pe.sliceNamesCsv) + "\n";
        if (std::fabs(pe.frameFps - 12.0f) > 1e-4f) out += "prop.ParticleEmitter2D.FrameFps=\"" + FormatFloat4(pe.frameFps) + "\"\n";
        if (pe.blendMode != 0) out += "prop.ParticleEmitter2D.BlendMode=\"" + std::to_string(pe.blendMode) + "\"\n";
        if (pe.sortingOrder != 20) out += "prop.ParticleEmitter2D.SortingOrder=\"" + std::to_string(pe.sortingOrder) + "\"\n";
        if (pe.intervalJitter > 1e-4f) out += "prop.ParticleEmitter2D.IntervalJitter=\"" + FormatFloat4(pe.intervalJitter) + "\"\n";
        if (pe.burstCount != 0) out += "prop.ParticleEmitter2D.BurstCount=\"" + std::to_string(pe.burstCount) + "\"\n";
    }
    if (e.particleEmitter3D.has_value()) {
        const auto& pe = *e.particleEmitter3D;
        out += "card.add=\"ParticleEmitter3D\"\n";
        out += "prop.ParticleEmitter3D.StartColor=\"" + FormatFloat4(pe.startColor.r) + "," + FormatFloat4(pe.startColor.g) + "," +
               FormatFloat4(pe.startColor.b) + "," + FormatFloat4(pe.startColor.a) + "\"\n";
        out += "prop.ParticleEmitter3D.EndColor=\"" + FormatFloat4(pe.endColor.r) + "," + FormatFloat4(pe.endColor.g) + "," +
               FormatFloat4(pe.endColor.b) + "," + FormatFloat4(pe.endColor.a) + "\"\n";
        out += "prop.ParticleEmitter3D.EmissionRate=\"" + FormatFloat4(pe.emissionRate) + "\"\n";
        out += "prop.ParticleEmitter3D.Lifetime=\"" + FormatFloat4(pe.lifetime) + "\"\n";
        out += "prop.ParticleEmitter3D.Speed=\"" + FormatFloat4(pe.speed) + "\"\n";
        out += "prop.ParticleEmitter3D.SpreadDeg=\"" + FormatFloat4(pe.spreadDeg) + "\"\n";
        out += "prop.ParticleEmitter3D.StartSize=\"" + FormatFloat4(pe.startSize) + "\"\n";
        out += "prop.ParticleEmitter3D.EndSize=\"" + FormatFloat4(pe.endSize) + "\"\n";
        out += "prop.ParticleEmitter3D.GravityY=\"" + FormatFloat4(pe.gravityY) + "\"\n";
        out += std::string("prop.ParticleEmitter3D.WorldSpace=") + (pe.worldSpace ? "\"true\"" : "\"false\"") + "\n";
        out += std::string("prop.ParticleEmitter3D.Emitting=") + (pe.emitting ? "\"true\"" : "\"false\"") + "\n";
    }
    if (e.animator3D.has_value()) {
        const auto& an = *e.animator3D;
        out += "card.add=\"Animator3D\"\n";
        if (!an.clipName.empty()) out += "prop.Animator3D.ClipName=" + EscapeString(an.clipName) + "\n";
        out += "prop.Animator3D.Speed=\"" + FormatFloat4(an.speed) + "\"\n";
        out += std::string("prop.Animator3D.Playing=") + (an.playing ? "\"true\"" : "\"false\"") + "\n";
        out += std::string("prop.Animator3D.Loop=") + (an.loop ? "\"true\"" : "\"false\"") + "\n";
        out += "prop.Animator3D.BlendDuration=\"" + FormatFloat4(an.blendDuration) + "\"\n";
        if (!an.attachBoneName.empty()) out += "prop.Animator3D.AttachBoneName=" + EscapeString(an.attachBoneName) + "\n";
        if (an.attachChildEntityId != 0u) out += "prop.Animator3D.AttachChildEntityId=\"" + std::to_string(an.attachChildEntityId) + "\"\n";
    }
    if (e.characterBody3D.has_value()) {
        const auto& cb = *e.characterBody3D;
        out += "card.add=\"CharacterBody3D\"\n";
        out += "prop.CharacterBody3D.Radius=\"" + FormatFloat4(cb.radius) + "\"\n";
        out += "prop.CharacterBody3D.Height=\"" + FormatFloat4(cb.height) + "\"\n";
        out += "prop.CharacterBody3D.MaxSlopeAngle=\"" + FormatFloat4(cb.maxSlopeAngleDeg) + "\"\n";
        out += "prop.CharacterBody3D.StepHeight=\"" + FormatFloat4(cb.stepHeight) + "\"\n";
        out += "prop.CharacterBody3D.FloorSnapLength=\"" + FormatFloat4(cb.floorSnapLength) + "\"\n";
        out += "prop.CharacterBody3D.CoyoteTime=\"" + FormatFloat4(cb.coyoteTimeSec) + "\"\n";
    }
    if (e.navAgent3D.has_value()) {
        const auto& na = *e.navAgent3D;
        out += "card.add=\"NavAgent3D\"\n";
        out += "prop.NavAgent3D.TargetPosition=\"" + FormatFloat4(na.targetPosition.x) + "," +
               FormatFloat4(na.targetPosition.y) + "," + FormatFloat4(na.targetPosition.z) + "\"\n";
        out += "prop.NavAgent3D.MoveSpeed=\"" + FormatFloat4(na.moveSpeed) + "\"\n";
        out += "prop.NavAgent3D.Acceleration=\"" + FormatFloat4(na.acceleration) + "\"\n";
        out += "prop.NavAgent3D.StoppingDistance=\"" + FormatFloat4(na.stoppingDistance) + "\"\n";
        out += "prop.NavAgent3D.AvoidanceRadius=\"" + FormatFloat4(na.avoidanceRadius) + "\"\n";
        out += std::string("prop.NavAgent3D.AutoRepath=") + (na.autoRepath ? "\"true\"" : "\"false\"") + "\n";
        out += std::string("prop.NavAgent3D.Enabled=") + (na.enabled ? "\"true\"" : "\"false\"") + "\n";
    }
    for (const auto& sig : e.signals) {
        out += "signal.begin=1\n";
        out += "signal.src_comp=" + EscapeString(sig.sourceComponent) + "\n";
        out += "signal.name=" + EscapeString(sig.signalName) + "\n";
        out += "signal.target_id=" + std::to_string(sig.targetEntityId) + "\n";
        out += "signal.target_comp=" + EscapeString(sig.targetComponent) + "\n";
        out += "signal.target_method=" + EscapeString(sig.targetMethod) + "\n";
    }
    for (const auto& sc : e.scripts) {
        out += "script.begin=" + EscapeString(sc.canonicalTypeName) + "," + (sc.enabled ? "true" : "false") + "\n";
        for (const auto& [k, v] : sc.properties) {
            out += "script.prop." + k + "=" + v.SerializeInline() + "\n";
        }
    }
    if (e.prefabInstance.has_value()) {
        const auto& pf = *e.prefabInstance;
        out += "prefab.guid=" + pf.prefabGuid.toString() + "\n";
        out += "prefab.path=" + EscapeString(pf.prefabPath) + "\n";
        for (const auto& [ovKey, ovVal] : pf.overrides) {
            out += "prefab.override." + ovKey + "=" + ovVal.SerializeInline() + "\n";
        }
    }
}

} // namespace

std::vector<AnimatedSprite2DSequence> AnimatedSprite2DData::ParseSequences() const {
    return scene_animation::ParseSequences(spriteFramesSpec);
}

void AnimatedSprite2DData::SetSequences(const std::vector<AnimatedSprite2DSequence>& sequences) {
    spriteFramesSpec = scene_animation::SerializeSequences(sequences);
}

std::vector<AnimationPlayerClip> AnimationPlayerData::ParseClips() const {
    return scene_animation::ParseClips(animationsSpec);
}

void AnimationPlayerData::SetClips(const std::vector<AnimationPlayerClip>& clips) {
    animationsSpec = scene_animation::SerializeClips(clips);
}

namespace {

[[nodiscard]] const char* TileGridShapeToStr(int shape) noexcept {
    switch (shape) {
        case 1: return "IsometricDiamond";
        case 2: return "IsometricStaggered";
        case 3: return "HexPointy";
        case 4: return "HexFlat";
        default: return "Rectangle";
    }
}

[[nodiscard]] int ParseTileGridShapeStr(std::string_view sv) noexcept {
    if (sv == "IsometricDiamond" || sv == "1") return 1;
    if (sv == "IsometricStaggered" || sv == "2") return 2;
    if (sv == "HexPointy" || sv == "3") return 3;
    if (sv == "HexFlat" || sv == "4") return 4;
    return 0;
}

[[nodiscard]] const char* TileLayerModeToStr(int mode) noexcept {
    switch (mode) {
        case 1: return "Derived";
        case 2: return "Override";
        default: return "Manual";
    }
}

[[nodiscard]] int ParseTileLayerModeStr(std::string_view sv) noexcept {
    if (sv == "Derived" || sv == "1") return 1;
    if (sv == "Override" || sv == "2") return 2;
    return 0;
}

[[nodiscard]] const char* TilemapLayerKindToStr(int kind) noexcept {
    switch (kind) {
        case 1: return "Collision";
        case 2: return "OneWayPlatform";
        case 3: return "Navigation";
        case 4: return "FogOfWar";
        case 5: return "BuildGrid";
        default: return "Visual";
    }
}

[[nodiscard]] int ParseTilemapLayerKindStr(std::string_view sv) noexcept {
    if (sv == "Collision" || sv == "1") return 1;
    if (sv == "OneWayPlatform" || sv == "2") return 2;
    if (sv == "Navigation" || sv == "3") return 3;
    if (sv == "FogOfWar" || sv == "4") return 4;
    if (sv == "BuildGrid" || sv == "5") return 5;
    return 0;
}

[[nodiscard]] int Compute4BitNeighborMaskGrid(const std::vector<int>& grid, int width, int height, int tx, int ty) noexcept {
    if (width <= 0 || height <= 0 || tx < 0 || tx >= width || ty < 0 || ty >= height) return 0;
    auto solidAt = [&](int x, int y) noexcept -> bool {
        if (x < 0 || x >= width || y < 0 || y >= height) return false;
        const std::size_t idx = static_cast<std::size_t>(y * width + x);
        return idx < grid.size() && grid[idx] > 0;
    };
    int mask = 0;
    if (solidAt(tx, ty + 1)) mask |= 1;
    if (solidAt(tx + 1, ty)) mask |= 2;
    if (solidAt(tx, ty - 1)) mask |= 4;
    if (solidAt(tx - 1, ty)) mask |= 8;
    return mask;
}

[[nodiscard]] int Compute8BitWangMaskGrid(const std::vector<int>& grid, int width, int height, int tx, int ty) noexcept {
    if (width <= 0 || height <= 0 || tx < 0 || tx >= width || ty < 0 || ty >= height) return 0;
    auto solidAt = [&](int x, int y) noexcept -> bool {
        if (x < 0 || x >= width || y < 0 || y >= height) return false;
        const std::size_t idx = static_cast<std::size_t>(y * width + x);
        return idx < grid.size() && grid[idx] > 0;
    };
    const bool n = solidAt(tx, ty + 1);
    const bool e = solidAt(tx + 1, ty);
    const bool s = solidAt(tx, ty - 1);
    const bool w = solidAt(tx - 1, ty);
    int mask = 0;
    if (n) mask |= 1;
    if (n && e && solidAt(tx + 1, ty + 1)) mask |= 2;
    if (e) mask |= 4;
    if (s && e && solidAt(tx + 1, ty - 1)) mask |= 8;
    if (s) mask |= 16;
    if (s && w && solidAt(tx - 1, ty - 1)) mask |= 32;
    if (w) mask |= 64;
    if (n && w && solidAt(tx - 1, ty + 1)) mask |= 128;
    return mask;
}

void RecomputeAutoTilesInRectGrid(
    std::vector<int>& grid,
    int width,
    int height,
    int x0,
    int y0,
    int x1,
    int y1,
    int terrainBaseTileId) {
    if (width <= 0 || height <= 0) return;
    const int baseId = std::max(1, terrainBaseTileId);
    const int cx0 = std::clamp(std::min(x0, x1), 0, width - 1);
    const int cx1 = std::clamp(std::max(x0, x1), 0, width - 1);
    const int cy0 = std::clamp(std::min(y0, y1), 0, height - 1);
    const int cy1 = std::clamp(std::max(y0, y1), 0, height - 1);
    for (int y = cy0; y <= cy1; ++y) {
        for (int x = cx0; x <= cx1; ++x) {
            const std::size_t idx = static_cast<std::size_t>(y * width + x);
            if (idx >= grid.size() || grid[idx] <= 0) continue;
            grid[idx] = baseId + Compute4BitNeighborMaskGrid(grid, width, height, x, y);
        }
    }
}

bool ApplyChunkPatchGrid(
    std::vector<int>& grid,
    int width,
    int height,
    bool autoTileEnabled,
    int chunkX,
    int chunkY,
    int chunkSize,
    const int* chunkCells,
    std::size_t count) {
    if (!chunkCells || chunkSize <= 0 || width <= 0 || height <= 0) return false;
    if (count < static_cast<std::size_t>(chunkSize * chunkSize)) return false;
    const std::size_t need = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    if (grid.size() < need) grid.resize(need, 0);
    const int baseX = chunkX * chunkSize;
    const int baseY = chunkY * chunkSize;
    bool touched = false;
    for (int ly = 0; ly < chunkSize; ++ly) {
        const int gy = baseY + ly;
        if (gy < 0 || gy >= height) continue;
        for (int lx = 0; lx < chunkSize; ++lx) {
            const int gx = baseX + lx;
            if (gx < 0 || gx >= width) continue;
            grid[static_cast<std::size_t>(gy * width + gx)] =
                chunkCells[static_cast<std::size_t>(ly * chunkSize + lx)];
            touched = true;
        }
    }
    if (touched && autoTileEnabled) {
        RecomputeAutoTilesInRectGrid(grid, width, height, baseX - 1, baseY - 1, baseX + chunkSize, baseY + chunkSize, 1);
    }
    return touched;
}

void BakeMergedColliderStripsGrid(
    const std::vector<int>& grid,
    int width,
    int height,
    float tileSize,
    bool collisionEnabled,
    bool oneWayPlatform,
    std::uint32_t collisionLayer,
    std::uint64_t ownerEntityId,
    const FloatTransform3D& worldTr,
    std::vector<TileColliderStrip2D>& outStrips,
    const TextureImportMetadata* tilesetMeta = nullptr) {
    outStrips.clear();
    if (!collisionEnabled || width <= 0 || height <= 0 || tileSize <= 0.0f || grid.empty()) return;

    const std::size_t total = static_cast<std::size_t>(width * height);
    std::vector<std::uint8_t> visited(total, 0u);
    const double tsX = static_cast<double>(tileSize) * std::max(0.01, static_cast<double>(std::fabs(worldTr.scale.x)));
    const double tsY = static_cast<double>(tileSize) * std::max(0.01, static_cast<double>(std::fabs(worldTr.scale.y)));
    const double ox = static_cast<double>(worldTr.position.x);
    const double oy = static_cast<double>(worldTr.position.y);
    const std::uint32_t layerDefault = collisionLayer == 0u ? 1u : collisionLayer;

    // Emit custom/non-mergeable per-tile collider shapes from tileset .import metadata first
    if (tilesetMeta != nullptr && !tilesetMeta->tiles.empty()) {
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) {
                const std::size_t idx = static_cast<std::size_t>(y * width + x);
                if (idx >= grid.size() || grid[idx] <= 0) continue;
                const TileImportMetadata* tm = tilesetMeta->FindTile(grid[idx]);
                if (!tm) continue;
                if (tm->collisionKind == TileCollisionKind::None) {
                    visited[idx] = 1u;
                    continue;
                }
                const bool effOneWay = tm->oneWay || oneWayPlatform;
                const std::uint32_t effLayer = tm->collisionLayer != 0u ? tm->collisionLayer : layerDefault;
                const bool customBox = (tm->collisionKind == TileCollisionKind::CustomRect);
                const bool customSlope = (tm->collisionKind == TileCollisionKind::SlopeLeft ||
                                          tm->collisionKind == TileCollisionKind::SlopeRight ||
                                          tm->collisionKind == TileCollisionKind::Polygon);
                if (customBox || customSlope || effOneWay != oneWayPlatform || effLayer != layerDefault) {
                    visited[idx] = 1u;
                    double bx = 0.0, by = 0.0, bw = 1.0, bh = 1.0;
                    if (customBox) {
                        bx = std::clamp(static_cast<double>(tm->colBox[0]), 0.0, 1.0);
                        by = std::clamp(static_cast<double>(tm->colBox[1]), 0.0, 1.0);
                        bw = std::clamp(static_cast<double>(tm->colBox[2]), 0.05, 1.0 - bx);
                        bh = std::clamp(static_cast<double>(tm->colBox[3]), 0.05, 1.0 - by);
                    }
                    TileColliderStrip2D st{};
                    st.ownerEntityId = ownerEntityId;
                    st.minX = ox + (static_cast<double>(x) + bx) * tsX;
                    st.maxX = ox + (static_cast<double>(x) + bx + bw) * tsX;
                    st.minY = oy + (static_cast<double>(y) + by) * tsY;
                    st.maxY = oy + (static_cast<double>(y) + by + bh) * tsY;
                    st.layer = effLayer;
                    st.mask = 0xFFFFFFFFu;
                    st.oneWay = effOneWay;
                    if (tm->collisionKind == TileCollisionKind::SlopeLeft) st.shapeKind = 1u;
                    else if (tm->collisionKind == TileCollisionKind::SlopeRight) st.shapeKind = 2u;
                    else if (tm->collisionKind == TileCollisionKind::Polygon) st.shapeKind = 3u;
                    outStrips.push_back(st);
                }
            }
        }
    }

    auto isSolid = [&](int x, int y) noexcept -> bool {
        const std::size_t idx = static_cast<std::size_t>(y * width + x);
        return idx < grid.size() && grid[idx] > 0 && visited[idx] == 0u;
    };

    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            if (!isSolid(x, y)) continue;
            int runW = 1;
            while (x + runW < width && isSolid(x + runW, y)) {
                ++runW;
            }
            int runH = 1;
            if (!oneWayPlatform) {
                while (y + runH < height) {
                    bool fullRow = true;
                    for (int kx = 0; kx < runW; ++kx) {
                        if (!isSolid(x + kx, y + runH)) {
                            fullRow = false;
                            break;
                        }
                    }
                    if (!fullRow) break;
                    ++runH;
                }
            }
            for (int dy = 0; dy < runH; ++dy) {
                for (int dx = 0; dx < runW; ++dx) {
                    visited[static_cast<std::size_t>((y + dy) * width + (x + dx))] = 1u;
                }
            }
            TileColliderStrip2D st{};
            st.ownerEntityId = ownerEntityId;
            st.minX = ox + static_cast<double>(x) * tsX;
            st.maxX = ox + static_cast<double>(x + runW) * tsX;
            st.minY = oy + static_cast<double>(y) * tsY;
            st.maxY = oy + static_cast<double>(y + runH) * tsY;
            st.layer = layerDefault;
            st.mask = 0xFFFFFFFFu;
            st.oneWay = oneWayPlatform;
            st.shapeKind = 0u;
            outStrips.push_back(st);
        }
    }
}

} // namespace

int Tilemap2D::Compute4BitNeighborMask(int layerIdx, int tx, int ty) const noexcept {
    return Compute4BitNeighborMaskGrid(EffectiveLayerCells(layerIdx), width, height, tx, ty);
}

int Tilemap2D::Compute8BitWangMask(int layerIdx, int tx, int ty) const noexcept {
    return Compute8BitWangMaskGrid(EffectiveLayerCells(layerIdx), width, height, tx, ty);
}

void Tilemap2D::RecomputeAutoTilesInRect(int layerIdx, int x0, int y0, int x1, int y1, int terrainBaseTileId) {
    RecomputeAutoTilesInRectGrid(EffectiveLayerCells(layerIdx), width, height, x0, y0, x1, y1, terrainBaseTileId);
    if (layerIdx <= 0) {
        SyncLegacyCellsFromLayer0();
    }
}

void Tilemap2D::PaintAutoTile(int layerIdx, int tx, int ty, int terrainBaseTileId) {
    if (width <= 0 || height <= 0 || tx < 0 || tx >= width || ty < 0 || ty >= height) return;
    auto& grid = EffectiveLayerCells(layerIdx);
    const std::size_t idx = static_cast<std::size_t>(ty * width + tx);
    if (idx >= grid.size()) return;
    grid[idx] = terrainBaseTileId <= 0 ? 0 : terrainBaseTileId;
    RecomputeAutoTilesInRect(layerIdx, tx - 1, ty - 1, tx + 1, ty + 1, std::max(1, terrainBaseTileId));
}

bool Tilemap2D::ApplyChunkPatch(
    int layerIdx,
    int chunkX,
    int chunkY,
    int chunkSize,
    const int* chunkCells,
    std::size_t count) {
    const bool touched = ApplyChunkPatchGrid(
        EffectiveLayerCells(layerIdx), width, height, autoTileEnabled, chunkX, chunkY, chunkSize, chunkCells, count);
    if (touched && layerIdx <= 0) {
        SyncLegacyCellsFromLayer0();
    }
    return touched;
}

void Tilemap2D::BakeMergedColliderStrips(
    std::uint64_t ownerEntityId,
    const FloatTransform3D& worldTr,
    std::vector<TileColliderStrip2D>& outStrips,
    const TextureImportMetadata* tilesetMeta) const {
    BakeMergedColliderStripsGrid(
        EffectiveLayerCells(0), width, height, tileSize, collisionEnabled, oneWayPlatform, collisionLayer,
        ownerEntityId, worldTr, outStrips, tilesetMeta);
}

void TilemapGrid::CellToLocalXY(int tx, int ty, float& outX, float& outY) const noexcept {
    const float cw = EffectiveCellW();
    const float ch = EffectiveCellH();
    switch (static_cast<TileGridShape>(gridShape)) {
    case TileGridShape::IsometricDiamond:
        outX = static_cast<float>(tx - ty) * (cw * 0.5f);
        outY = static_cast<float>(tx + ty) * (ch * 0.5f);
        break;
    case TileGridShape::IsometricStaggered:
        outX = (static_cast<float>(tx) + ((ty & 1) ? 0.5f : 0.0f) + 0.5f) * cw;
        outY = (static_cast<float>(ty) + 0.5f) * (ch * 0.5f);
        break;
    case TileGridShape::HexPointy:
        outX = (static_cast<float>(tx) + ((ty & 1) ? 0.5f : 0.0f) + 0.5f) * cw;
        outY = (static_cast<float>(ty) + 0.5f) * (ch * 0.75f);
        break;
    case TileGridShape::HexFlat:
        outX = (static_cast<float>(tx) + 0.5f) * (cw * 0.75f);
        outY = (static_cast<float>(ty) + ((tx & 1) ? 0.5f : 0.0f) + 0.5f) * ch;
        break;
    case TileGridShape::Rectangle:
    default:
        outX = (static_cast<float>(tx) + 0.5f) * cw;
        outY = (static_cast<float>(ty) + 0.5f) * ch;
        break;
    }
}

void TilemapGrid::LocalXYToCell(float lx, float ly, int& outTx, int& outTy) const noexcept {
    const float cw = EffectiveCellW();
    const float ch = EffectiveCellH();
    switch (static_cast<TileGridShape>(gridShape)) {
    case TileGridShape::IsometricDiamond: {
        const float halfW = std::max(1e-4f, cw * 0.5f);
        const float halfH = std::max(1e-4f, ch * 0.5f);
        const float fx = 0.5f * (lx / halfW + ly / halfH);
        const float fy = 0.5f * (ly / halfH - lx / halfW);
        outTx = static_cast<int>(std::lround(fx));
        outTy = static_cast<int>(std::lround(fy));
        break;
    }
    case TileGridShape::IsometricStaggered: {
        const int row = static_cast<int>(std::floor(ly / std::max(1e-4f, ch * 0.5f)));
        const float offX = (row & 1) ? (0.5f * cw) : 0.0f;
        outTx = static_cast<int>(std::floor((lx - offX) / cw));
        outTy = row;
        break;
    }
    case TileGridShape::HexPointy: {
        const int row = static_cast<int>(std::floor(ly / std::max(1e-4f, ch * 0.75f)));
        const float offX = (row & 1) ? (0.5f * cw) : 0.0f;
        outTx = static_cast<int>(std::floor((lx - offX) / cw));
        outTy = row;
        break;
    }
    case TileGridShape::HexFlat: {
        const int col = static_cast<int>(std::floor(lx / std::max(1e-4f, cw * 0.75f)));
        const float offY = (col & 1) ? (0.5f * ch) : 0.0f;
        outTx = col;
        outTy = static_cast<int>(std::floor((ly - offY) / ch));
        break;
    }
    case TileGridShape::Rectangle:
    default:
        outTx = static_cast<int>(std::floor(lx / cw));
        outTy = static_cast<int>(std::floor(ly / ch));
        break;
    }
}

int TilemapLayerComponent::GetCell(int tx, int ty, int effWidth, int effHeight) const noexcept {
    if (!chunks.empty()) {
        const int cx = FloorDiv16(tx);
        const int cy = FloorDiv16(ty);
        const auto it = chunks.find(PackChunkKey(cx, cy));
        if (it != chunks.end()) {
            const int lx = FloorMod16(tx);
            const int ly = FloorMod16(ty);
            return it->second.tileIds[static_cast<std::size_t>(ly * TileChunk16::kDim + lx)];
        }
        if (chunks.size() > 0u && cells.empty()) return 0;
    }
    if (effWidth > 0 && effHeight > 0 && tx >= 0 && tx < effWidth && ty >= 0 && ty < effHeight) {
        const std::size_t idx = static_cast<std::size_t>(ty * effWidth + tx);
        return idx < cells.size() ? cells[idx] : 0;
    }
    return 0;
}

std::uint32_t TilemapLayerComponent::GetCellFlags(int tx, int ty) const noexcept {
    if (chunks.empty()) return 0u;
    const auto it = chunks.find(PackChunkKey(FloorDiv16(tx), FloorDiv16(ty)));
    if (it == chunks.end()) return 0u;
    const int lx = FloorMod16(tx);
    const int ly = FloorMod16(ty);
    return it->second.flags[static_cast<std::size_t>(ly * TileChunk16::kDim + lx)];
}

int TilemapLayerComponent::GetCellElevation(int tx, int ty) const noexcept {
    return TileCellFlagBits::Elevation(GetCellFlags(tx, ty));
}

void TilemapLayerComponent::SetCell(int tx, int ty, int tileId, std::uint32_t cellFlags, int effWidth, int effHeight) {
    if (chunks.empty() && !cells.empty() && effWidth > 0 && effHeight > 0) {
        SyncChunksFromDenseCells(effWidth, effHeight);
    }
    const int cx = FloorDiv16(tx);
    const int cy = FloorDiv16(ty);
    const std::uint64_t key = PackChunkKey(cx, cy);
    const int lx = FloorMod16(tx);
    const int ly = FloorMod16(ty);
    const std::size_t slot = static_cast<std::size_t>(ly * TileChunk16::kDim + lx);
    if (tileId == 0 && cellFlags == 0u) {
        auto it = chunks.find(key);
        if (it != chunks.end()) {
            it->second.tileIds[slot] = 0;
            it->second.flags[slot] = 0u;
            if (it->second.IsEmpty()) chunks.erase(it);
        }
    } else {
        TileChunk16& ch = chunks[key];
        ch.cx = cx;
        ch.cy = cy;
        ch.tileIds[slot] = tileId;
        ch.flags[slot] = cellFlags;
    }
    if (effWidth > 0 && effHeight > 0 && tx >= 0 && tx < effWidth && ty >= 0 && ty < effHeight) {
        const std::size_t need = static_cast<std::size_t>(effWidth) * static_cast<std::size_t>(effHeight);
        if (cells.size() < need) cells.resize(need, 0);
        cells[static_cast<std::size_t>(ty * effWidth + tx)] = tileId;
    }
}

void TilemapLayerComponent::SetCellElevation(int tx, int ty, int elevation, int effWidth, int effHeight) {
    const int curId = GetCell(tx, ty, effWidth, effHeight);
    const std::uint32_t curFlags = GetCellFlags(tx, ty);
    const std::uint32_t nextFlags = TileCellFlagBits::PackWithNav(
        TileCellFlagBits::FlipH(curFlags),
        TileCellFlagBits::FlipV(curFlags),
        TileCellFlagBits::Rot90(curFlags),
        elevation,
        TileCellFlagBits::SourceId(curFlags),
        static_cast<int>(TileCellFlagBits::NavShape(curFlags)),
        TileCellFlagBits::NavInvert(curFlags));
    SetCell(tx, ty, curId, nextFlags, effWidth, effHeight);
}

void TilemapLayerComponent::SetCellNavPolygon(int tx, int ty, bool invert, std::vector<float> normVerts) {
    if (normVerts.size() < 6u) {
        ClearCellNavPolygon(tx, ty);
        return;
    }
    for (float& v : normVerts) v = std::clamp(v, 0.0f, 1.0f);
    TileNavCellPolygon p{};
    p.invert = invert;
    p.normVerts = std::move(normVerts);
    cellPolygons[PackChunkKey(tx, ty)] = std::move(p);
}

void TilemapLayerComponent::ClearCellNavPolygon(int tx, int ty) {
    cellPolygons.erase(PackChunkKey(tx, ty));
}

bool TilemapLayerComponent::GetCellNavPolygon(
    int tx,
    int ty,
    int effWidth,
    int effHeight,
    std::vector<FloatVec2>& outNormPoly,
    bool& outInvert) const {
    outNormPoly.clear();
    outInvert = false;
    const int tid = GetCell(tx, ty, effWidth, effHeight);
    if (tid <= 0) return false;

    const std::uint32_t fl = GetCellFlags(tx, ty);
    const TileNavShape shape = TileCellFlagBits::NavShape(fl);
    outInvert = TileCellFlagBits::NavInvert(fl);

    if (const auto pit = cellPolygons.find(PackChunkKey(tx, ty));
        pit != cellPolygons.end() && pit->second.normVerts.size() >= 6u) {
        outInvert = pit->second.invert || outInvert;
        const auto& nv = pit->second.normVerts;
        outNormPoly.reserve(nv.size() / 2u);
        for (std::size_t i = 0u; i + 1u < nv.size(); i += 2u) {
            outNormPoly.push_back(FloatVec2{std::clamp(nv[i], 0.0f, 1.0f), std::clamp(nv[i + 1u], 0.0f, 1.0f)});
        }
        return true;
    }

    switch (shape) {
    case TileNavShape::Tri:
        outNormPoly = {{0.0f, 0.0f}, {1.0f, 0.0f}, {0.0f, 1.0f}};
        break;
    case TileNavShape::Half:
        outNormPoly = {{0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 0.5f}, {0.0f, 0.5f}};
        break;
    case TileNavShape::Chamfer:
        outNormPoly = {{0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 0.5f}, {0.5f, 1.0f}, {0.0f, 1.0f}};
        break;
    case TileNavShape::Diamond:
        outNormPoly = {{0.5f, 0.0f}, {1.0f, 0.5f}, {0.5f, 1.0f}, {0.0f, 0.5f}};
        break;
    case TileNavShape::Full:
    case TileNavShape::CustomPolygon:
    default:
        outNormPoly = {{0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f}};
        break;
    }

    const bool fh = TileCellFlagBits::FlipH(fl);
    const bool fv = TileCellFlagBits::FlipV(fl);
    const int r90 = static_cast<int>(TileCellFlagBits::Rot90(fl) & 3u);
    for (FloatVec2& p : outNormPoly) {
        if (fh) p.x = 1.0f - p.x;
        if (fv) p.y = 1.0f - p.y;
        for (int r = 0; r < r90; ++r) {
            const float ox = p.x;
            const float oy = p.y;
            p.x = oy;
            p.y = 1.0f - ox;
        }
    }
    return true;
}

bool TilemapLayerComponent::IsCellLocalPointWalkable(
    int tx, int ty, int effWidth, int effHeight, float u, float v) const noexcept {
    if (u < -1e-4f || u > 1.0001f || v < -1e-4f || v > 1.0001f) return false;
    const int tid = GetCell(tx, ty, effWidth, effHeight);
    if (tid <= 0) return false;
    const std::uint32_t fl = GetCellFlags(tx, ty);
    if (TileCellFlagBits::NavShape(fl) == TileNavShape::Full &&
        !TileCellFlagBits::NavInvert(fl) &&
        cellPolygons.find(PackChunkKey(tx, ty)) == cellPolygons.end()) {
        return true;
    }
    std::vector<FloatVec2> poly;
    bool invert = false;
    if (!GetCellNavPolygon(tx, ty, effWidth, effHeight, poly, invert) || poly.size() < 3u) {
        return false;
    }
    bool inside = false;
    const std::size_t n = poly.size();
    for (std::size_t i = 0u, j = n - 1u; i < n; j = i++) {
        const float xi = poly[i].x, yi = poly[i].y;
        const float xj = poly[j].x, yj = poly[j].y;
        const float dx = xj - xi, dy = yj - yi;
        const float len2 = dx * dx + dy * dy;
        if (len2 > 1e-8f) {
            const float t = std::clamp(((u - xi) * dx + (v - yi) * dy) / len2, 0.0f, 1.0f);
            const float px = xi + t * dx - u;
            const float py = yi + t * dy - v;
            if (px * px + py * py <= 1e-5f) {
                inside = true;
                break;
            }
        }
        const bool intersect = ((yi > v) != (yj > v)) &&
            (u < (xj - xi) * (v - yi) / ((yj - yi) + 1e-9f) + xi);
        if (intersect) inside = !inside;
    }
    return invert ? !inside : inside;
}

bool TilemapLayerComponent::IsCellEdgePassable(
    int tx, int ty, int effWidth, int effHeight, int dx, int dy) const noexcept {
    const int tid = GetCell(tx, ty, effWidth, effHeight);
    if (tid <= 0) return false;
    const std::uint32_t fl = GetCellFlags(tx, ty);
    if (TileCellFlagBits::NavShape(fl) == TileNavShape::Full &&
        !TileCellFlagBits::NavInvert(fl) &&
        cellPolygons.find(PackChunkKey(tx, ty)) == cellPolygons.end()) {
        return true;
    }
    if (dx != 0 && dy != 0) {
        const float cu = (dx > 0) ? 0.90f : 0.10f;
        const float cv = (dy > 0) ? 0.90f : 0.10f;
        return IsCellLocalPointWalkable(tx, ty, effWidth, effHeight, cu, cv) ||
               IsCellLocalPointWalkable(tx, ty, effWidth, effHeight, 0.5f, 0.5f);
    }
    static constexpr float kSamples[3] = {0.22f, 0.50f, 0.78f};
    if (dx != 0) {
        const float eu = (dx > 0) ? 0.96f : 0.04f;
        for (float sv : kSamples) {
            if (IsCellLocalPointWalkable(tx, ty, effWidth, effHeight, eu, sv)) return true;
        }
        return false;
    }
    if (dy != 0) {
        const float ev = (dy > 0) ? 0.96f : 0.04f;
        for (float su : kSamples) {
            if (IsCellLocalPointWalkable(tx, ty, effWidth, effHeight, su, ev)) return true;
        }
        return false;
    }
    return true;
}

FloatVec2 TilemapLayerComponent::GetCellWalkableCentroid(
    int tx, int ty, int effWidth, int effHeight) const noexcept {
    const int tid = GetCell(tx, ty, effWidth, effHeight);
    if (tid <= 0) return FloatVec2{0.5f, 0.5f};
    const std::uint32_t fl = GetCellFlags(tx, ty);
    if (TileCellFlagBits::NavShape(fl) == TileNavShape::Full &&
        !TileCellFlagBits::NavInvert(fl) &&
        cellPolygons.find(PackChunkKey(tx, ty)) == cellPolygons.end()) {
        return FloatVec2{0.5f, 0.5f};
    }
    float sx = 0.0f, sy = 0.0f;
    int cnt = 0;
    for (int iy = 0; iy < 5; ++iy) {
        for (int ix = 0; ix < 5; ++ix) {
            const float u = 0.1f + 0.2f * static_cast<float>(ix);
            const float v = 0.1f + 0.2f * static_cast<float>(iy);
            if (IsCellLocalPointWalkable(tx, ty, effWidth, effHeight, u, v)) {
                sx += u;
                sy += v;
                ++cnt;
            }
        }
    }
    if (cnt > 0) {
        return FloatVec2{sx / static_cast<float>(cnt), sy / static_cast<float>(cnt)};
    }
    return FloatVec2{0.5f, 0.5f};
}

void TilemapLayerComponent::SyncChunksFromDenseCells(int effWidth, int effHeight) {
    if (effWidth <= 0 || effHeight <= 0 || cells.empty()) return;
    for (int ty = 0; ty < effHeight; ++ty) {
        for (int tx = 0; tx < effWidth; ++tx) {
            const std::size_t idx = static_cast<std::size_t>(ty * effWidth + tx);
            if (idx >= cells.size()) break;
            const int tid = cells[idx];
            if (tid == 0) continue;
            const int cx = FloorDiv16(tx);
            const int cy = FloorDiv16(ty);
            TileChunk16& ch = chunks[PackChunkKey(cx, cy)];
            ch.cx = cx;
            ch.cy = cy;
            ch.tileIds[static_cast<std::size_t>(FloorMod16(ty) * TileChunk16::kDim + FloorMod16(tx))] = tid;
        }
    }
}

bool TilemapLayerComponent::ComputeChunkBounds(int effWidth, int effHeight, int& outMinTx, int& outMinTy, int& outMaxTx, int& outMaxTy) const noexcept {
    if (!chunks.empty()) {
        bool any = false;
        int minX = 0, minY = 0, maxX = 0, maxY = 0;
        for (const auto& [_, ch] : chunks) {
            if (ch.IsEmpty()) continue;
            const int bx = ch.cx * TileChunk16::kDim;
            const int by = ch.cy * TileChunk16::kDim;
            for (int ly = 0; ly < TileChunk16::kDim; ++ly) {
                for (int lx = 0; lx < TileChunk16::kDim; ++lx) {
                    if (ch.tileIds[static_cast<std::size_t>(ly * TileChunk16::kDim + lx)] <= 0) continue;
                    const int gx = bx + lx;
                    const int gy = by + ly;
                    if (!any) {
                        minX = maxX = gx;
                        minY = maxY = gy;
                        any = true;
                    } else {
                        minX = std::min(minX, gx);
                        maxX = std::max(maxX, gx);
                        minY = std::min(minY, gy);
                        maxY = std::max(maxY, gy);
                    }
                }
            }
        }
        if (any) {
            outMinTx = minX;
            outMinTy = minY;
            outMaxTx = maxX;
            outMaxTy = maxY;
            return true;
        }
    }
    if (effWidth > 0 && effHeight > 0 && !cells.empty()) {
        outMinTx = 0;
        outMinTy = 0;
        outMaxTx = effWidth - 1;
        outMaxTy = effHeight - 1;
        return true;
    }
    return false;
}

void TilemapLayerComponent::RecomputeTerrainInRect(
    int effWidth,
    int effHeight,
    int x0,
    int y0,
    int x1,
    int y1,
    int tsetId,
    int centerTerrainId,
    const TileSetAsset* tileSet) {
    if (!tileSet) {
        RecomputeAutoTilesInRect(effWidth, effHeight, x0, y0, x1, y1, std::max(1, centerTerrainId + 1));
        return;
    }
    const int minX = std::min(x0, x1);
    const int maxX = std::max(x0, x1);
    const int minY = std::min(y0, y1);
    const int maxY = std::max(y0, y1);
    auto terrainOfCell = [&](int gx, int gy) -> int {
        const int cid = GetCell(gx, gy, effWidth, effHeight);
        if (cid <= 0) return -1;
        if (const auto* td = tileSet->FindTile(cid)) {
            if (td->terrainSetId == tsetId && td->terrainId >= 0) return td->terrainId;
        }
        return centerTerrainId;
    };
    auto elevOfCell = [&](int gx, int gy) -> int {
        const int flElev = GetCellElevation(gx, gy);
        if (flElev != 0) return flElev;
        const int cid = GetCell(gx, gy, effWidth, effHeight);
        if (cid > 0) {
            if (const auto* td = tileSet->FindTile(cid)) return td->elevation;
        }
        return 0;
    };

    for (int gy = minY; gy <= maxY; ++gy) {
        for (int gx = minX; gx <= maxX; ++gx) {
            const int curId = GetCell(gx, gy, effWidth, effHeight);
            if (curId <= 0) continue;
            const int cTerr = terrainOfCell(gx, gy);
            if (cTerr < 0) continue;
            // Order: NW, N, NE, W, C, E, SW, S, SE (y-up)
            static constexpr int kDx[9] = {-1, 0, 1, -1, 0, 1, -1, 0, 1};
            static constexpr int kDy[9] = {1, 1, 1, 0, 0, 0, -1, -1, -1};
            std::array<int, 9> nt{};
            std::array<int, 9> ne{};
            for (int k = 0; k < 9; ++k) {
                nt[static_cast<std::size_t>(k)] = terrainOfCell(gx + kDx[k], gy + kDy[k]);
                ne[static_cast<std::size_t>(k)] = elevOfCell(gx + kDx[k], gy + kDy[k]);
            }
            const std::uint32_t seedHash =
                static_cast<std::uint32_t>(gx * 73856093) ^ static_cast<std::uint32_t>(gy * 19349663);
            const auto solved = tileSet->SolveTerrainCell(tsetId, cTerr, nt, ne, seedHash);
            if (solved.tileId > 0) {
                const std::uint32_t oldFlags = GetCellFlags(gx, gy);
                const int curElev = TileCellFlagBits::Elevation(oldFlags);
                const std::uint32_t nextFlags = TileCellFlagBits::Pack(
                    solved.flipH, solved.flipV, solved.rot90, curElev, TileCellFlagBits::SourceId(oldFlags));
                SetCell(gx, gy, solved.tileId, nextFlags, effWidth, effHeight);
            }
        }
    }
}

void TilemapLayerComponent::DeriveFromVisualLayers(
    int effWidth,
    int effHeight,
    const std::vector<const TilemapLayerComponent*>& visualLayers,
    const TileSetAsset* tileSet,
    const TextureImportMetadata* legacyMeta) {
    cells.clear();
    chunks.clear();
    cellPolygons.clear();
    if (effWidth > 0 && effHeight > 0) {
        const std::size_t total = static_cast<std::size_t>(effWidth) * static_cast<std::size_t>(effHeight);
        cells.assign(total, 0);
    }

    // Collect union of all active chunk keys across visual layers (plus dense bounds if any layer uses dense cells)
    std::vector<std::pair<int, int>> targetChunks;
    auto pushChunkKey = [&](int cx, int cy) {
        for (const auto& existing : targetChunks) {
            if (existing.first == cx && existing.second == cy) return;
        }
        targetChunks.emplace_back(cx, cy);
    };
    for (const auto* vl : visualLayers) {
        if (!vl) continue;
        if (!vl->chunks.empty()) {
            for (const auto& [k, ch] : vl->chunks) {
                (void)k;
                if (!ch.IsEmpty()) pushChunkKey(ch.cx, ch.cy);
            }
        } else if (!vl->cells.empty() && effWidth > 0 && effHeight > 0) {
            const int maxCx = FloorDiv16(effWidth - 1);
            const int maxCy = FloorDiv16(effHeight - 1);
            for (int cy = 0; cy <= maxCy; ++cy) {
                for (int cx = 0; cx <= maxCx; ++cx) {
                    pushChunkKey(cx, cy);
                }
            }
        }
    }

    const TilemapLayerKind kind = static_cast<TilemapLayerKind>(layerKind);
    for (const auto& [cx, cy] : targetChunks) {
        const int bx = cx * TileChunk16::kDim;
        const int by = cy * TileChunk16::kDim;
        for (int ly = 0; ly < TileChunk16::kDim; ++ly) {
            for (int lx = 0; lx < TileChunk16::kDim; ++lx) {
                const int tx = bx + lx;
                const int ty = by + ly;
                int outVal = 0;
                bool decided = false;
                for (auto it = visualLayers.rbegin(); it != visualLayers.rend(); ++it) {
                    const TilemapLayerComponent* vl = *it;
                    if (!vl) continue;
                    const int tid = vl->GetCell(tx, ty, effWidth, effHeight);
                    if (tid <= 0) continue;
                    int cellElev = vl->GetCellElevation(tx, ty);
                    bool walkable = true;
                    bool buildable = true;
                    bool solidCol = false;
                    bool oneWay = vl->oneWayPlatform;
                    bool isRamp = false;
                    if (tileSet) {
                        if (const auto* td = tileSet->FindTile(tid)) {
                            walkable = td->walkable;
                            buildable = td->buildable;
                            oneWay = td->oneWay || oneWay;
                            isRamp = td->ramp;
                            if (cellElev == 0) cellElev = td->elevation;
                            solidCol = (td->collisionKind == TileSetCollisionKind::FullRect ||
                                        td->collisionKind == TileSetCollisionKind::CustomRect ||
                                        td->collisionKind == TileSetCollisionKind::SlopeLeft ||
                                        td->collisionKind == TileSetCollisionKind::SlopeRight ||
                                        td->collisionKind == TileSetCollisionKind::Polygon ||
                                        (!td->walkable && td->collisionKind == TileSetCollisionKind::Inherit));
                        }
                    } else if (legacyMeta) {
                        if (const auto* tm = legacyMeta->FindTile(tid)) {
                            walkable = tm->walkable;
                            buildable = tm->buildable;
                            oneWay = tm->oneWay || oneWay;
                            solidCol = (tm->collisionKind != TileCollisionKind::None &&
                                        (tm->collisionKind != TileCollisionKind::Inherit || !tm->walkable));
                        }
                    } else {
                        solidCol = true;
                    }
                    // Cliff height drop check against adjacent painted neighbors on Visual layer
                    if (!isRamp && (kind == TilemapLayerKind::Collision || kind == TilemapLayerKind::Navigation)) {
                        static constexpr int kNb[4][2] = {{0, 1}, {0, -1}, {1, 0}, {-1, 0}};
                        for (const auto& nb : kNb) {
                            const int nTid = vl->GetCell(tx + nb[0], ty + nb[1], effWidth, effHeight);
                            if (nTid <= 0) continue;
                            int nElev = vl->GetCellElevation(tx + nb[0], ty + nb[1]);
                            bool nIsRamp = false;
                            if (tileSet) {
                                if (const auto* ntd = tileSet->FindTile(nTid)) {
                                    if (nElev == 0) nElev = ntd->elevation;
                                    nIsRamp = ntd->ramp;
                                }
                            }
                            if (!nIsRamp && std::abs(cellElev - nElev) > 0) {
                                walkable = false;
                                solidCol = true;
                                break;
                            }
                        }
                    }
                    if (kind == TilemapLayerKind::Collision) {
                        outVal = solidCol ? 1 : 0;
                    } else if (kind == TilemapLayerKind::OneWayPlatform) {
                        outVal = oneWay ? 1 : 0;
                    } else if (kind == TilemapLayerKind::Navigation) {
                        outVal = walkable ? 1 : 0;
                    } else if (kind == TilemapLayerKind::BuildGrid) {
                        outVal = buildable ? 1 : 0;
                    }
                    decided = true;
                    break;
                }
                if (decided && outVal != 0) {
                    SetCell(tx, ty, outVal, 0u, effWidth, effHeight);
                }
            }
        }
    }
}

void TilemapLayerComponent::ApplyOverrideLayer(int effWidth, int effHeight, const TilemapLayerComponent& overrideLayer) {
    auto applyOvCell = [&](int gx, int gy, int ov, std::uint32_t ovFlags) {
        if (ov == 0) return;
        const std::uint64_t ckey = PackChunkKey(gx, gy);
        const TileNavShape ovShape = TileCellFlagBits::NavShape(ovFlags);
        if (ov == 1) {
            SetCell(gx, gy, 1, ovFlags, effWidth, effHeight);
            if (const auto pit = overrideLayer.cellPolygons.find(ckey); pit != overrideLayer.cellPolygons.end()) {
                cellPolygons[ckey] = pit->second;
            } else {
                cellPolygons.erase(ckey);
            }
            return;
        }
        const bool hasCustomPoly = (overrideLayer.cellPolygons.find(ckey) != overrideLayer.cellPolygons.end());
        if (ovShape == TileNavShape::Full && !hasCustomPoly) {
            SetCell(gx, gy, 0, 0u, effWidth, effHeight);
            cellPolygons.erase(ckey);
        } else {
            const std::uint32_t invFlags = ovFlags | TileCellFlagBits::kNavInvert;
            SetCell(gx, gy, 1, invFlags, effWidth, effHeight);
            if (const auto pit = overrideLayer.cellPolygons.find(ckey); pit != overrideLayer.cellPolygons.end()) {
                TileNavCellPolygon cp = pit->second;
                cp.invert = true;
                cellPolygons[ckey] = std::move(cp);
            } else {
                cellPolygons.erase(ckey);
            }
        }
    };
    if (!overrideLayer.chunks.empty()) {
        for (const auto& [k, ch] : overrideLayer.chunks) {
            (void)k;
            const int bx = ch.cx * TileChunk16::kDim;
            const int by = ch.cy * TileChunk16::kDim;
            for (int ly = 0; ly < TileChunk16::kDim; ++ly) {
                for (int lx = 0; lx < TileChunk16::kDim; ++lx) {
                    const std::size_t ci = static_cast<std::size_t>(ly * TileChunk16::kDim + lx);
                    const int ov = ch.tileIds[ci];
                    if (ov == 0) continue;
                    applyOvCell(bx + lx, by + ly, ov, ch.flags[ci]);
                }
            }
        }
    } else if (effWidth > 0 && effHeight > 0) {
        for (int ty = 0; ty < effHeight; ++ty) {
            for (int tx = 0; tx < effWidth; ++tx) {
                const int ov = overrideLayer.GetCell(tx, ty, effWidth, effHeight);
                if (ov == 0) continue;
                applyOvCell(tx, ty, ov, overrideLayer.GetCellFlags(tx, ty));
            }
        }
    }
    for (const auto& [ckey, poly] : overrideLayer.cellPolygons) {
        const int gx = static_cast<int>(static_cast<std::int32_t>(ckey >> 32u));
        const int gy = static_cast<int>(static_cast<std::int32_t>(ckey & 0xFFFFFFFFu));
        if (overrideLayer.GetCell(gx, gy, effWidth, effHeight) == 0 && poly.normVerts.size() >= 6u) {
            const std::uint32_t f = TileCellFlagBits::PackWithNav(
                false, false, 0u, 0, 0,
                static_cast<int>(TileNavShape::CustomPolygon), poly.invert);
            SetCell(gx, gy, 1, f, effWidth, effHeight);
            cellPolygons[ckey] = poly;
        }
    }
}

int TilemapLayerComponent::Compute4BitNeighborMask(int effWidth, int effHeight, int tx, int ty) const noexcept {
    return Compute4BitNeighborMaskGrid(cells, effWidth, effHeight, tx, ty);
}

int TilemapLayerComponent::Compute8BitWangMask(int effWidth, int effHeight, int tx, int ty) const noexcept {
    return Compute8BitWangMaskGrid(cells, effWidth, effHeight, tx, ty);
}

void TilemapLayerComponent::RecomputeAutoTilesInRect(int effWidth, int effHeight, int x0, int y0, int x1, int y1, int terrainBaseTileId) {
    const std::size_t need = (effWidth > 0 && effHeight > 0)
        ? static_cast<std::size_t>(effWidth) * static_cast<std::size_t>(effHeight)
        : 0u;
    if (cells.size() < need) cells.resize(need, 0);
    RecomputeAutoTilesInRectGrid(cells, effWidth, effHeight, x0, y0, x1, y1, terrainBaseTileId);
}

void TilemapLayerComponent::PaintAutoTile(int effWidth, int effHeight, int tx, int ty, int terrainBaseTileId) {
    if (effWidth <= 0 || effHeight <= 0 || tx < 0 || tx >= effWidth || ty < 0 || ty >= effHeight) return;
    const std::size_t need = static_cast<std::size_t>(effWidth) * static_cast<std::size_t>(effHeight);
    if (cells.size() < need) cells.resize(need, 0);
    const std::size_t idx = static_cast<std::size_t>(ty * effWidth + tx);
    if (idx >= cells.size()) return;
    cells[idx] = terrainBaseTileId <= 0 ? 0 : terrainBaseTileId;
    RecomputeAutoTilesInRect(effWidth, effHeight, tx - 1, ty - 1, tx + 1, ty + 1, std::max(1, terrainBaseTileId));
}

bool TilemapLayerComponent::ApplyChunkPatch(
    int effWidth,
    int effHeight,
    int chunkX,
    int chunkY,
    int chunkSize,
    const int* chunkCells,
    std::size_t count) {
    return ApplyChunkPatchGrid(cells, effWidth, effHeight, autoTileEnabled, chunkX, chunkY, chunkSize, chunkCells, count);
}

void TilemapLayerComponent::BakeMergedColliderStrips(
    std::uint64_t ownerEntityId,
    int effWidth,
    int effHeight,
    float effTileSize,
    const FloatTransform3D& worldTr,
    std::vector<TileColliderStrip2D>& outStrips,
    const TextureImportMetadata* tilesetMeta,
    const TileSetAsset* tileSetAsset,
    const TilemapGrid* parentGrid) const {
    if (tileSetAsset && !tileSetAsset->tiles.empty()) {
        outStrips.clear();
        if (!collisionEnabled || effTileSize <= 0.0f) return;
        int minTx = 0, minTy = 0, maxTx = effWidth - 1, maxTy = effHeight - 1;
        if (!chunks.empty()) {
            if (!ComputeChunkBounds(effWidth, effHeight, minTx, minTy, maxTx, maxTy)) return;
        } else if (effWidth <= 0 || effHeight <= 0 || cells.empty()) {
            return;
        }
        const int spanW = std::max(1, maxTx - minTx + 1);
        const int spanH = std::max(1, maxTy - minTy + 1);
        const float cellW = parentGrid ? parentGrid->EffectiveCellW() : effTileSize;
        const float cellH = parentGrid ? parentGrid->EffectiveCellH() : effTileSize;
        const double tsX = static_cast<double>(cellW) * std::max(0.01, static_cast<double>(std::fabs(worldTr.scale.x)));
        const double tsY = static_cast<double>(cellH) * std::max(0.01, static_cast<double>(std::fabs(worldTr.scale.y)));
        const double ox = static_cast<double>(worldTr.position.x);
        const double oy = static_cast<double>(worldTr.position.y);
        const std::uint32_t layerDefault = collisionLayer == 0u ? 1u : collisionLayer;
        std::vector<std::uint8_t> visited(static_cast<std::size_t>(spanW) * static_cast<std::size_t>(spanH), 0u);

        for (int ty = minTy; ty <= maxTy; ++ty) {
            for (int tx = minTx; tx <= maxTx; ++tx) {
                const int tid = GetCell(tx, ty, effWidth, effHeight);
                if (tid <= 0) continue;
                const TileSetTileDef* td = tileSetAsset->FindTile(tid);
                if (!td) continue;
                const std::size_t vIdx = static_cast<std::size_t>((ty - minTy) * spanW + (tx - minTx));
                if (td->collisionKind == TileSetCollisionKind::None) {
                    visited[vIdx] = 1u;
                    continue;
                }
                const bool effOneWay = td->oneWay || oneWayPlatform;
                const std::uint32_t effLayer = td->collisionLayer != 0u ? td->collisionLayer : layerDefault;
                const bool customBox = (td->collisionKind == TileSetCollisionKind::CustomRect);
                const bool customSlope = (td->collisionKind == TileSetCollisionKind::SlopeLeft ||
                                          td->collisionKind == TileSetCollisionKind::SlopeRight ||
                                          td->collisionKind == TileSetCollisionKind::Polygon);
                if (customBox || customSlope || effOneWay != oneWayPlatform || effLayer != layerDefault ||
                    (parentGrid && parentGrid->gridShape != 0)) {
                    visited[vIdx] = 1u;
                    float lx = 0.0f, ly = 0.0f;
                    if (parentGrid && parentGrid->gridShape != 0) {
                        parentGrid->CellToLocalXY(tx, ty, lx, ly);
                    } else {
                        lx = (static_cast<float>(tx) + 0.5f) * cellW;
                        ly = (static_cast<float>(ty) + 0.5f) * cellH;
                    }
                    double bx = 0.0, by = 0.0, bw = 1.0, bh = 1.0;
                    if (customBox) {
                        bx = std::clamp(static_cast<double>(td->colBox[0]), 0.0, 1.0);
                        by = std::clamp(static_cast<double>(td->colBox[1]), 0.0, 1.0);
                        bw = std::clamp(static_cast<double>(td->colBox[2]), 0.05, 1.0 - bx);
                        bh = std::clamp(static_cast<double>(td->colBox[3]), 0.05, 1.0 - by);
                    }
                    TileColliderStrip2D st{};
                    st.ownerEntityId = ownerEntityId;
                    st.minX = ox + (static_cast<double>(lx) / cellW - 0.5 + bx) * tsX;
                    st.maxX = ox + (static_cast<double>(lx) / cellW - 0.5 + bx + bw) * tsX;
                    st.minY = oy + (static_cast<double>(ly) / cellH - 0.5 + by) * tsY;
                    st.maxY = oy + (static_cast<double>(ly) / cellH - 0.5 + by + bh) * tsY;
                    st.layer = effLayer;
                    st.mask = 0xFFFFFFFFu;
                    st.oneWay = effOneWay;
                    if (td->collisionKind == TileSetCollisionKind::SlopeLeft) st.shapeKind = 1u;
                    else if (td->collisionKind == TileSetCollisionKind::SlopeRight) st.shapeKind = 2u;
                    else if (td->collisionKind == TileSetCollisionKind::Polygon) st.shapeKind = 3u;
                    outStrips.push_back(st);
                }
            }
        }
        auto isSolid = [&](int x, int y) noexcept -> bool {
            const std::size_t vIdx = static_cast<std::size_t>((y - minTy) * spanW + (x - minTx));
            return vIdx < visited.size() && visited[vIdx] == 0u && GetCell(x, y, effWidth, effHeight) > 0;
        };
        for (int ty = minTy; ty <= maxTy; ++ty) {
            for (int tx = minTx; tx <= maxTx; ++tx) {
                if (!isSolid(tx, ty)) continue;
                int runW = 1;
                while (tx + runW <= maxTx && isSolid(tx + runW, ty)) ++runW;
                int runH = 1;
                if (!oneWayPlatform) {
                    while (ty + runH <= maxTy) {
                        bool fullRow = true;
                        for (int kx = 0; kx < runW; ++kx) {
                            if (!isSolid(tx + kx, ty + runH)) { fullRow = false; break; }
                        }
                        if (!fullRow) break;
                        ++runH;
                    }
                }
                for (int dy = 0; dy < runH; ++dy) {
                    for (int dx = 0; dx < runW; ++dx) {
                        visited[static_cast<std::size_t>((ty - minTy + dy) * spanW + (tx - minTx + dx))] = 1u;
                    }
                }
                TileColliderStrip2D st{};
                st.ownerEntityId = ownerEntityId;
                st.minX = ox + static_cast<double>(tx) * tsX;
                st.maxX = ox + static_cast<double>(tx + runW) * tsX;
                st.minY = oy + static_cast<double>(ty) * tsY;
                st.maxY = oy + static_cast<double>(ty + runH) * tsY;
                st.layer = layerDefault;
                st.mask = 0xFFFFFFFFu;
                st.oneWay = oneWayPlatform;
                st.shapeKind = 0u;
                outStrips.push_back(st);
            }
        }
        return;
    }
    BakeMergedColliderStripsGrid(
        cells, effWidth, effHeight, effTileSize, collisionEnabled, oneWayPlatform, collisionLayer,
        ownerEntityId, worldTr, outStrips, tilesetMeta);
}

void FloatTransform3D::ToQuaternion(float& qx, float& qy, float& qz, float& qw) const noexcept {
    // Intrinsic YXZ Euler order (R = R_y(yaw) * R_x(pitch) * R_z(roll)):
    // preserves full [-180, 180] 3D yaw and 2D Z-roll while pitching cleanly in [-90, 90].
    const float cx = std::cos(rotationEulerDeg.x * kDegToRad * 0.5f);
    const float sx = std::sin(rotationEulerDeg.x * kDegToRad * 0.5f);
    const float cy = std::cos(rotationEulerDeg.y * kDegToRad * 0.5f);
    const float sy = std::sin(rotationEulerDeg.y * kDegToRad * 0.5f);
    const float cz = std::cos(rotationEulerDeg.z * kDegToRad * 0.5f);
    const float sz = std::sin(rotationEulerDeg.z * kDegToRad * 0.5f);

    qw = cy * cx * cz + sy * sx * sz;
    qx = cy * sx * cz + sy * cx * sz;
    qy = sy * cx * cz - cy * sx * sz;
    qz = cy * cx * sz - sy * sx * cz;
}

FloatMat4 FloatTransform3D::ToMatrix() const noexcept {
    float qx = 0.0f, qy = 0.0f, qz = 0.0f, qw = 1.0f;
    ToQuaternion(qx, qy, qz, qw);
    return FloatMat4::Trs(
        position.x, position.y, position.z,
        qx, qy, qz, qw,
        scale.x, scale.y, scale.z);
}

realscript::game::Transform3D FloatTransform3D::ToDeterministic() const noexcept {
    using realscript::game::Fixed;
    using realscript::game::Quat;
    using realscript::game::Vec3;

    auto toFix = [](float f) noexcept {
        return Fixed::fromRaw(static_cast<std::int32_t>(std::lround(f * 256.0f)));
    };

    float qx = 0.0f, qy = 0.0f, qz = 0.0f, qw = 1.0f;
    ToQuaternion(qx, qy, qz, qw);

    return realscript::game::Transform3D{
        Vec3{toFix(position.x), toFix(position.y), toFix(position.z)},
        Quat{toFix(qx), toFix(qy), toFix(qz), toFix(qw)},
        Vec3{toFix(scale.x), toFix(scale.y), toFix(scale.z)}};
}

FloatTransform3D FloatTransform3D::FromDeterministic(const realscript::game::Transform3D& det) noexcept {
    FloatTransform3D out{};
    out.position.x = static_cast<float>(det.position.x.raw) / 256.0f;
    out.position.y = static_cast<float>(det.position.y.raw) / 256.0f;
    out.position.z = static_cast<float>(det.position.z.raw) / 256.0f;
    out.scale.x = static_cast<float>(det.scale.x.raw) / 256.0f;
    out.scale.y = static_cast<float>(det.scale.y.raw) / 256.0f;
    out.scale.z = static_cast<float>(det.scale.z.raw) / 256.0f;

    float qx = static_cast<float>(det.rotation.x.raw) / 256.0f;
    float qy = static_cast<float>(det.rotation.y.raw) / 256.0f;
    float qz = static_cast<float>(det.rotation.z.raw) / 256.0f;
    float qw = static_cast<float>(det.rotation.w.raw) / 256.0f;
    const float qLen = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
    if (qLen > 1e-6f) {
        const float invLen = 1.0f / qLen;
        qx *= invLen;
        qy *= invLen;
        qz *= invLen;
        qw *= invLen;
    }

    const float sinPitch = std::clamp(2.0f * (qw * qx - qy * qz), -1.0f, 1.0f);
    out.rotationEulerDeg.x = std::asin(sinPitch) * kRadToDeg;
    if (std::fabs(sinPitch) < 0.9999f) {
        out.rotationEulerDeg.y =
            std::atan2(2.0f * (qx * qz + qw * qy), 1.0f - 2.0f * (qx * qx + qy * qy)) * kRadToDeg;
        out.rotationEulerDeg.z =
            std::atan2(2.0f * (qx * qy + qw * qz), 1.0f - 2.0f * (qx * qx + qz * qz)) * kRadToDeg;
    } else {
        out.rotationEulerDeg.y =
            std::atan2(-2.0f * (qx * qz - qw * qy), 1.0f - 2.0f * (qy * qy + qz * qz)) * kRadToDeg;
        out.rotationEulerDeg.z = 0.0f;
    }
    return out;
}

std::string ScenePropertyValue::SerializeInline() const {
    if (const auto* b = std::get_if<bool>(&data)) {
        return *b ? "bool(true)" : "bool(false)";
    }
    if (const auto* i = std::get_if<std::int64_t>(&data)) {
        return "int(" + std::to_string(*i) + ")";
    }
    if (const auto* d = std::get_if<double>(&data)) {
        return "float(" + FormatFloat4(*d) + ")";
    }
    if (const auto* s = std::get_if<std::string>(&data)) {
        return EscapeString(*s);
    }
    if (const auto* v2 = std::get_if<FloatVec2>(&data)) {
        return "vec2(" + FormatFloat4(v2->x) + "," + FormatFloat4(v2->y) + ")";
    }
    if (const auto* v3 = std::get_if<FloatVec3>(&data)) {
        return "vec3(" + FormatFloat4(v3->x) + "," + FormatFloat4(v3->y) + "," + FormatFloat4(v3->z) + ")";
    }
    if (const auto* col = std::get_if<FloatColor>(&data)) {
        return "color(" + FormatFloat4(col->r) + "," + FormatFloat4(col->g) + "," +
               FormatFloat4(col->b) + "," + FormatFloat4(col->a) + ")";
    }
    if (const auto* g = std::get_if<realscript::text::AssetGuid>(&data)) {
        return "guid(" + g->toString() + ")";
    }
    if (const auto* er = std::get_if<std::uint64_t>(&data)) {
        return "eref(" + std::to_string(*er) + ")";
    }
    return "null";
}

bool ScenePropertyValue::ParseInline(std::string_view text, ScenePropertyValue& outValue) {
    text = Trim(text);
    if (text == "null") {
        outValue.data = std::monostate{};
        return true;
    }
    if (!text.empty() && text.front() == '"') {
        std::string s;
        if (!UnescapeString(text, s)) return false;
        outValue.data = std::move(s);
        return true;
    }
    const std::size_t lp = text.find('(');
    if (lp != std::string_view::npos && text.back() == ')') {
        const std::string_view tag = text.substr(0, lp);
        const std::string_view inner = text.substr(lp + 1u, text.size() - lp - 2u);
        if (tag == "bool") {
            outValue.data = (Trim(inner) == "true" || Trim(inner) == "1");
            return true;
        }
        if (tag == "int") {
            std::int64_t iv = 0;
            if (!ParseI64Sv(inner, iv)) return false;
            outValue.data = iv;
            return true;
        }
        if (tag == "float") {
            double dv = 0.0;
            if (!ParseDoubleSv(inner, dv)) return false;
            outValue.data = dv;
            return true;
        }
        if (tag == "vec2") {
            const auto p = SplitCsv(inner);
            double x = 0.0, y = 0.0;
            if (p.size() < 2u || !ParseDoubleSv(p[0], x) || !ParseDoubleSv(p[1], y)) return false;
            outValue.data = FloatVec2{static_cast<float>(x), static_cast<float>(y)};
            return true;
        }
        if (tag == "vec3") {
            const auto p = SplitCsv(inner);
            double x = 0.0, y = 0.0, z = 0.0;
            if (p.size() < 3u || !ParseDoubleSv(p[0], x) || !ParseDoubleSv(p[1], y) || !ParseDoubleSv(p[2], z)) return false;
            outValue.data = FloatVec3{static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};
            return true;
        }
        if (tag == "color") {
            FloatColor col{};
            if (!ParseColorCsv(inner, col)) return false;
            outValue.data = col;
            return true;
        }
        if (tag == "guid") {
            auto g = realscript::text::AssetGuid::parse(Trim(inner));
            if (!g.has_value()) return false;
            outValue.data = *g;
            return true;
        }
        if (tag == "eref") {
            std::uint64_t id = 0;
            if (!ParseU64Sv(inner, id)) return false;
            outValue.data = id;
            return true;
        }
    }
    return false;
}

SceneDocument::SceneDocument() {
    guid_ = realscript::text::AssetGuid::fromCanonicalName("scene", "UntitledScene");
}

void SceneDocument::RebuildIndex() noexcept {
    idToIndex_.clear();
    idToIndex_.reserve(entities_.size());
    for (std::size_t i = 0; i < entities_.size(); ++i) {
        idToIndex_[entities_[i].id] = i;
        if (entities_[i].id >= nextEntityId_) {
            nextEntityId_ = entities_[i].id + 1u;
        }
    }
}

EntityRecord& SceneDocument::CreateEntity(std::string name, std::uint64_t parentId, std::uint64_t explicitId) {
    EntityRecord rec;
    rec.id = explicitId != 0 ? explicitId : nextEntityId_++;
    if (rec.id >= nextEntityId_) {
        nextEntityId_ = rec.id + 1u;
    }
    rec.name = std::move(name);
    rec.parentId = parentId;
    const std::size_t idx = entities_.size();
    entities_.push_back(std::move(rec));
    idToIndex_[entities_[idx].id] = idx;
    return entities_[idx];
}

bool SceneDocument::IsAncestorOf(std::uint64_t candidateAncestor, std::uint64_t node) const noexcept {
    std::uint64_t cur = node;
    int guard = 0;
    while (cur != 0 && guard++ < 4096) {
        if (cur == candidateAncestor) return true;
        const EntityRecord* e = FindEntity(cur);
        if (!e) break;
        cur = e->parentId;
    }
    return false;
}

bool SceneDocument::DestroyEntitySubtree(std::uint64_t entityId) {
    if (FindEntity(entityId) == nullptr) return false;
    std::set<std::uint64_t> toRemove;
    toRemove.insert(entityId);
    bool added = true;
    while (added) {
        added = false;
        for (const auto& e : entities_) {
            if (e.parentId != 0 && toRemove.count(e.parentId) > 0 && toRemove.count(e.id) == 0) {
                toRemove.insert(e.id);
                added = true;
            }
        }
    }
    entities_.erase(
        std::remove_if(entities_.begin(), entities_.end(), [&](const EntityRecord& e) {
            return toRemove.count(e.id) > 0;
        }),
        entities_.end());
    RebuildIndex();
    return true;
}

bool SceneDocument::ReparentEntity(std::uint64_t entityId, std::uint64_t newParentId) {
    if (entityId == newParentId) return false;
    if (newParentId != 0 && (FindEntity(newParentId) == nullptr || IsAncestorOf(entityId, newParentId))) {
        return false;
    }
    EntityRecord* e = FindEntity(entityId);
    if (!e) return false;
    e->parentId = newParentId;
    return true;
}

EntityRecord* SceneDocument::FindEntity(std::uint64_t entityId) noexcept {
    const auto it = idToIndex_.find(entityId);
    return it != idToIndex_.end() ? &entities_[it->second] : nullptr;
}

const EntityRecord* SceneDocument::FindEntity(std::uint64_t entityId) const noexcept {
    const auto it = idToIndex_.find(entityId);
    return it != idToIndex_.end() ? &entities_[it->second] : nullptr;
}

const EntityRecord* SceneDocument::FindByUniqueName(std::string_view uniqueName) const noexcept {
    if (!uniqueName.empty() && uniqueName.front() == '%') {
        uniqueName.remove_prefix(1);
    }
    for (const auto& e : entities_) {
        if (e.uniqueName == uniqueName) return &e;
    }
    return nullptr;
}

bool SceneDocument::AddComponentByName(EntityRecord& entity, std::string_view componentName) {
    if (componentName == "Camera" || componentName == "CameraComponent") {
        if (entity.camera.has_value()) return false;
        entity.camera.emplace();
        return true;
    }
    if (componentName == "SpriteRenderer2D" || componentName == "Sprite2D") {
        if (entity.sprite2D.has_value()) return false;
        entity.sprite2D.emplace();
        return true;
    }
    if (componentName == "AnimatedSprite2D" || componentName == "AnimationSprite2D") {
        if (entity.animatedSprite2D.has_value()) return false;
        entity.animatedSprite2D.emplace();
        return true;
    }
    if (componentName == "AnimationPlayer") {
        if (entity.animationPlayer.has_value()) return false;
        entity.animationPlayer.emplace();
        return true;
    }
    if (componentName == "AnimationTree") {
        if (entity.animationTree.has_value()) return false;
        entity.animationTree.emplace();
        return true;
    }
    if (componentName == "Tilemap2D") {
        if (entity.tilemap2D.has_value()) return false;
        entity.tilemap2D.emplace();
        return true;
    }
    if (componentName == "TilemapGrid") {
        if (entity.tilemapGrid.has_value()) return false;
        entity.tilemapGrid.emplace();
        return true;
    }
    if (componentName == "TilemapLayer") {
        if (entity.tilemapLayer.has_value()) return false;
        entity.tilemapLayer.emplace();
        return true;
    }
    if (componentName == "MeshRenderer3D" || componentName == "Mesh3D") {
        if (entity.mesh3D.has_value()) return false;
        entity.mesh3D.emplace();
        return true;
    }
    if (componentName == "DirectionalLight3D") {
        if (entity.dirLight3D.has_value()) return false;
        entity.dirLight3D.emplace();
        return true;
    }
    if (componentName == "PointLight3D") {
        if (entity.pointLight3D.has_value()) return false;
        entity.pointLight3D.emplace();
        return true;
    }
    if (componentName == "SpotLight3D") {
        if (entity.spotLight3D.has_value()) return false;
        entity.spotLight3D.emplace();
        return true;
    }
    if (componentName == "WorldEnvironment") {
        if (entity.worldEnvironment.has_value()) return false;
        entity.worldEnvironment.emplace();
        return true;
    }
    if (componentName == "Collision2D" || componentName == "Collider2D" || componentName == "Collider2DData") {
        if (entity.collision2D.has_value()) return false;
        entity.collision2D.emplace();
        return true;
    }
    if (componentName == "Collider3D" || componentName == "Collider3DData") {
        if (entity.collider3D.has_value()) return false;
        entity.collider3D.emplace();
        return true;
    }
    if (componentName == "RigidBody2D" || componentName == "RigidBody2DData") {
        if (entity.rigidBody2D.has_value()) return false;
        entity.rigidBody2D.emplace();
        return true;
    }
    if (componentName == "RigidBody3D" || componentName == "RigidBody3DData") {
        if (entity.rigidBody3D.has_value()) return false;
        entity.rigidBody3D.emplace();
        return true;
    }
    if (componentName == "AudioSource" || componentName == "AudioSourceData") {
        if (entity.audioSource.has_value()) return false;
        entity.audioSource.emplace();
        return true;
    }
    if (componentName == "AudioListener" || componentName == "AudioListenerData") {
        if (entity.audioListener.has_value()) return false;
        entity.audioListener.emplace();
        return true;
    }
    if (componentName == "SequencerPlayer" || componentName == "SequencerPlayerData") {
        if (entity.sequencerPlayer.has_value()) return false;
        entity.sequencerPlayer.emplace();
        return true;
    }
    if (componentName == "UiDocumentMount" || componentName == "WorldSpaceUI") {
        if (entity.uiDocumentMount.has_value()) return false;
        entity.uiDocumentMount.emplace();
        return true;
    }
    if (componentName == "MotionScene" || componentName == "MotionActor2D") {
        if (entity.motionScene.has_value()) return false;
        entity.motionScene.emplace();
        return true;
    }
    if (componentName == "Animator2D" || componentName == "Animator2DData") {
        if (entity.animator2D.has_value()) return false;
        entity.animator2D.emplace();
        return true;
    }
    if (componentName == "Socket2D" || componentName == "SocketMount" || componentName == "SocketAttachment") {
        if (entity.socket2D.has_value()) return false;
        entity.socket2D.emplace();
        return true;
    }
    if (componentName == "CharacterBody2D" || componentName == "CharacterBody2DData") {
        if (entity.characterBody2D.has_value()) return false;
        entity.characterBody2D.emplace();
        return true;
    }
    if (componentName == "PointLight2D" || componentName == "PointLight2DData") {
        if (entity.pointLight2D.has_value()) return false;
        entity.pointLight2D.emplace();
        return true;
    }
    if (componentName == "ParticleEmitter2D" || componentName == "ParticleEmitter2DData") {
        if (entity.particleEmitter2D.has_value()) return false;
        entity.particleEmitter2D.emplace();
        return true;
    }
    if (componentName == "ParticleEmitter3D" || componentName == "ParticleEmitter3DData") {
        if (entity.particleEmitter3D.has_value()) return false;
        entity.particleEmitter3D.emplace();
        return true;
    }
    if (componentName == "Animator3D" || componentName == "Animator3DData") {
        if (entity.animator3D.has_value()) return false;
        entity.animator3D.emplace();
        return true;
    }
    if (componentName == "CharacterBody3D" || componentName == "CharacterBody3DData") {
        if (entity.characterBody3D.has_value()) return false;
        entity.characterBody3D.emplace();
        return true;
    }
    if (componentName == "NavAgent3D" || componentName == "NavAgent3DData") {
        if (entity.navAgent3D.has_value()) return false;
        entity.navAgent3D.emplace();
        return true;
    }
    return false;
}

bool SceneDocument::RemoveComponentByName(EntityRecord& entity, std::string_view componentName) {
    if (componentName == "Camera" || componentName == "CameraComponent") {
        if (!entity.camera.has_value()) return false;
        entity.camera.reset();
        return true;
    }
    if (componentName == "SpriteRenderer2D" || componentName == "Sprite2D") {
        if (!entity.sprite2D.has_value()) return false;
        entity.sprite2D.reset();
        return true;
    }
    if (componentName == "AnimatedSprite2D" || componentName == "AnimationSprite2D") {
        if (!entity.animatedSprite2D.has_value()) return false;
        entity.animatedSprite2D.reset();
        return true;
    }
    if (componentName == "AnimationPlayer") {
        if (!entity.animationPlayer.has_value()) return false;
        entity.animationPlayer.reset();
        return true;
    }
    if (componentName == "AnimationTree") {
        if (!entity.animationTree.has_value()) return false;
        entity.animationTree.reset();
        return true;
    }
    if (componentName == "Tilemap2D") {
        if (!entity.tilemap2D.has_value()) return false;
        entity.tilemap2D.reset();
        return true;
    }
    if (componentName == "TilemapGrid") {
        if (!entity.tilemapGrid.has_value()) return false;
        entity.tilemapGrid.reset();
        return true;
    }
    if (componentName == "TilemapLayer") {
        if (!entity.tilemapLayer.has_value()) return false;
        entity.tilemapLayer.reset();
        return true;
    }
    if (componentName == "MeshRenderer3D" || componentName == "Mesh3D") {
        if (!entity.mesh3D.has_value()) return false;
        entity.mesh3D.reset();
        return true;
    }
    if (componentName == "DirectionalLight3D") {
        if (!entity.dirLight3D.has_value()) return false;
        entity.dirLight3D.reset();
        return true;
    }
    if (componentName == "PointLight3D") {
        if (!entity.pointLight3D.has_value()) return false;
        entity.pointLight3D.reset();
        return true;
    }
    if (componentName == "SpotLight3D") {
        if (!entity.spotLight3D.has_value()) return false;
        entity.spotLight3D.reset();
        return true;
    }
    if (componentName == "WorldEnvironment") {
        if (!entity.worldEnvironment.has_value()) return false;
        entity.worldEnvironment.reset();
        return true;
    }
    if (componentName == "Collision2D" || componentName == "Collider2D" || componentName == "Collider2DData") {
        if (!entity.collision2D.has_value()) return false;
        entity.collision2D.reset();
        return true;
    }
    if (componentName == "Collider3D" || componentName == "Collider3DData") {
        if (!entity.collider3D.has_value()) return false;
        entity.collider3D.reset();
        return true;
    }
    if (componentName == "RigidBody2D" || componentName == "RigidBody2DData") {
        if (!entity.rigidBody2D.has_value()) return false;
        entity.rigidBody2D.reset();
        return true;
    }
    if (componentName == "RigidBody3D" || componentName == "RigidBody3DData") {
        if (!entity.rigidBody3D.has_value()) return false;
        entity.rigidBody3D.reset();
        return true;
    }
    if (componentName == "AudioSource" || componentName == "AudioSourceData") {
        if (!entity.audioSource.has_value()) return false;
        entity.audioSource.reset();
        return true;
    }
    if (componentName == "AudioListener" || componentName == "AudioListenerData") {
        if (!entity.audioListener.has_value()) return false;
        entity.audioListener.reset();
        return true;
    }
    if (componentName == "SequencerPlayer" || componentName == "SequencerPlayerData") {
        if (!entity.sequencerPlayer.has_value()) return false;
        entity.sequencerPlayer.reset();
        return true;
    }
    if (componentName == "UiDocumentMount" || componentName == "WorldSpaceUI") {
        if (!entity.uiDocumentMount.has_value()) return false;
        entity.uiDocumentMount.reset();
        return true;
    }
    if (componentName == "MotionScene" || componentName == "MotionActor2D") {
        if (!entity.motionScene.has_value()) return false;
        entity.motionScene.reset();
        return true;
    }
    if (componentName == "Animator2D" || componentName == "Animator2DData") {
        if (!entity.animator2D.has_value()) return false;
        entity.animator2D.reset();
        return true;
    }
    if (componentName == "Socket2D" || componentName == "SocketMount" || componentName == "SocketAttachment") {
        if (!entity.socket2D.has_value()) return false;
        entity.socket2D.reset();
        return true;
    }
    if (componentName == "CharacterBody2D" || componentName == "CharacterBody2DData") {
        if (!entity.characterBody2D.has_value()) return false;
        entity.characterBody2D.reset();
        return true;
    }
    if (componentName == "PointLight2D" || componentName == "PointLight2DData") {
        if (!entity.pointLight2D.has_value()) return false;
        entity.pointLight2D.reset();
        return true;
    }
    if (componentName == "ParticleEmitter2D" || componentName == "ParticleEmitter2DData") {
        if (!entity.particleEmitter2D.has_value()) return false;
        entity.particleEmitter2D.reset();
        return true;
    }
    if (componentName == "ParticleEmitter3D" || componentName == "ParticleEmitter3DData") {
        if (!entity.particleEmitter3D.has_value()) return false;
        entity.particleEmitter3D.reset();
        return true;
    }
    if (componentName == "Animator3D" || componentName == "Animator3DData") {
        if (!entity.animator3D.has_value()) return false;
        entity.animator3D.reset();
        return true;
    }
    if (componentName == "CharacterBody3D" || componentName == "CharacterBody3DData") {
        if (!entity.characterBody3D.has_value()) return false;
        entity.characterBody3D.reset();
        return true;
    }
    if (componentName == "NavAgent3D" || componentName == "NavAgent3DData") {
        if (!entity.navAgent3D.has_value()) return false;
        entity.navAgent3D.reset();
        return true;
    }
    return false;
}

bool SceneDocument::ResetComponentByName(EntityRecord& entity, std::string_view componentName) {
    if (componentName == "Transform") {
        entity.localTransform = FloatTransform3D{};
        return true;
    }
    if (componentName == "Camera" || componentName == "CameraComponent") {
        if (!entity.camera.has_value()) return false;
        *entity.camera = CameraComponent{};
        return true;
    }
    if (componentName == "SpriteRenderer2D" || componentName == "Sprite2D") {
        if (!entity.sprite2D.has_value()) return false;
        *entity.sprite2D = Sprite2DData{};
        return true;
    }
    if (componentName == "AnimatedSprite2D" || componentName == "AnimationSprite2D") {
        if (!entity.animatedSprite2D.has_value()) return false;
        *entity.animatedSprite2D = AnimatedSprite2DData{};
        return true;
    }
    if (componentName == "AnimationPlayer") {
        if (!entity.animationPlayer.has_value()) return false;
        *entity.animationPlayer = AnimationPlayerData{};
        return true;
    }
    if (componentName == "AnimationTree") {
        if (!entity.animationTree.has_value()) return false;
        *entity.animationTree = AnimationTreeData{};
        return true;
    }
    if (componentName == "Tilemap2D") {
        if (!entity.tilemap2D.has_value()) return false;
        Tilemap2D def{};
        def.cells.resize(static_cast<std::size_t>(def.width * def.height), 0);
        *entity.tilemap2D = std::move(def);
        return true;
    }
    if (componentName == "TilemapGrid") {
        if (!entity.tilemapGrid.has_value()) return false;
        *entity.tilemapGrid = TilemapGrid{};
        return true;
    }
    if (componentName == "TilemapLayer") {
        if (!entity.tilemapLayer.has_value()) return false;
        *entity.tilemapLayer = TilemapLayerComponent{};
        return true;
    }
    if (componentName == "MeshRenderer3D" || componentName == "Mesh3D") {
        if (!entity.mesh3D.has_value()) return false;
        *entity.mesh3D = MeshRenderer3D{};
        return true;
    }
    if (componentName == "DirectionalLight3D") {
        if (!entity.dirLight3D.has_value()) return false;
        *entity.dirLight3D = DirectionalLight3D{};
        return true;
    }
    if (componentName == "PointLight3D") {
        if (!entity.pointLight3D.has_value()) return false;
        *entity.pointLight3D = PointLight3D{};
        return true;
    }
    if (componentName == "SpotLight3D") {
        if (!entity.spotLight3D.has_value()) return false;
        *entity.spotLight3D = SpotLight3D{};
        return true;
    }
    if (componentName == "WorldEnvironment") {
        if (!entity.worldEnvironment.has_value()) return false;
        *entity.worldEnvironment = WorldEnvironment{};
        return true;
    }
    if (componentName == "Collision2D" || componentName == "Collider2D" || componentName == "Collider2DData") {
        if (!entity.collision2D.has_value()) return false;
        *entity.collision2D = Collision2DData{};
        return true;
    }
    if (componentName == "Collider3D" || componentName == "Collider3DData") {
        if (!entity.collider3D.has_value()) return false;
        *entity.collider3D = Collider3DData{};
        return true;
    }
    if (componentName == "RigidBody2D" || componentName == "RigidBody2DData") {
        if (!entity.rigidBody2D.has_value()) return false;
        *entity.rigidBody2D = RigidBody2DData{};
        return true;
    }
    if (componentName == "RigidBody3D" || componentName == "RigidBody3DData") {
        if (!entity.rigidBody3D.has_value()) return false;
        *entity.rigidBody3D = RigidBody3DData{};
        return true;
    }
    if (componentName == "AudioSource" || componentName == "AudioSourceData") {
        if (!entity.audioSource.has_value()) return false;
        *entity.audioSource = AudioSourceData{};
        return true;
    }
    if (componentName == "AudioListener" || componentName == "AudioListenerData") {
        if (!entity.audioListener.has_value()) return false;
        *entity.audioListener = AudioListenerData{};
        return true;
    }
    if (componentName == "SequencerPlayer" || componentName == "SequencerPlayerData") {
        if (!entity.sequencerPlayer.has_value()) return false;
        *entity.sequencerPlayer = SequencerPlayerData{};
        return true;
    }
    if (componentName == "UiDocumentMount" || componentName == "WorldSpaceUI") {
        if (!entity.uiDocumentMount.has_value()) return false;
        *entity.uiDocumentMount = UiDocumentMountData{};
        return true;
    }
    if (componentName == "MotionScene" || componentName == "MotionActor2D") {
        if (!entity.motionScene.has_value()) return false;
        *entity.motionScene = MotionSceneData{};
        return true;
    }
    if (componentName == "Animator2D" || componentName == "Animator2DData") {
        if (!entity.animator2D.has_value()) return false;
        *entity.animator2D = Animator2DData{};
        return true;
    }
    if (componentName == "Socket2D" || componentName == "SocketMount" || componentName == "SocketAttachment") {
        if (!entity.socket2D.has_value()) return false;
        *entity.socket2D = Socket2DData{};
        return true;
    }
    if (componentName == "CharacterBody2D" || componentName == "CharacterBody2DData") {
        if (!entity.characterBody2D.has_value()) return false;
        *entity.characterBody2D = CharacterBody2DData{};
        return true;
    }
    if (componentName == "PointLight2D" || componentName == "PointLight2DData") {
        if (!entity.pointLight2D.has_value()) return false;
        *entity.pointLight2D = PointLight2DData{};
        return true;
    }
    if (componentName == "ParticleEmitter2D" || componentName == "ParticleEmitter2DData") {
        if (!entity.particleEmitter2D.has_value()) return false;
        *entity.particleEmitter2D = ParticleEmitter2DData{};
        return true;
    }
    if (componentName == "ParticleEmitter3D" || componentName == "ParticleEmitter3DData") {
        if (!entity.particleEmitter3D.has_value()) return false;
        *entity.particleEmitter3D = ParticleEmitter3DData{};
        return true;
    }
    if (componentName == "Animator3D" || componentName == "Animator3DData") {
        if (!entity.animator3D.has_value()) return false;
        *entity.animator3D = Animator3DData{};
        return true;
    }
    if (componentName == "CharacterBody3D" || componentName == "CharacterBody3DData") {
        if (!entity.characterBody3D.has_value()) return false;
        *entity.characterBody3D = CharacterBody3DData{};
        return true;
    }
    if (componentName == "NavAgent3D" || componentName == "NavAgent3DData") {
        if (!entity.navAgent3D.has_value()) return false;
        *entity.navAgent3D = NavAgent3DData{};
        return true;
    }
    return false;
}

bool SceneDocument::HasComponentByName(const EntityRecord& entity, std::string_view componentName) noexcept {
    if (componentName == "Camera" || componentName == "CameraComponent") return entity.camera.has_value();
    if (componentName == "SpriteRenderer2D" || componentName == "Sprite2D") return entity.sprite2D.has_value();
    if (componentName == "AnimatedSprite2D" || componentName == "AnimationSprite2D") return entity.animatedSprite2D.has_value();
    if (componentName == "AnimationPlayer") return entity.animationPlayer.has_value();
    if (componentName == "AnimationTree") return entity.animationTree.has_value();
    if (componentName == "Tilemap2D") return entity.tilemap2D.has_value();
    if (componentName == "TilemapGrid") return entity.tilemapGrid.has_value();
    if (componentName == "TilemapLayer") return entity.tilemapLayer.has_value();
    if (componentName == "MeshRenderer3D" || componentName == "Mesh3D") return entity.mesh3D.has_value();
    if (componentName == "DirectionalLight3D") return entity.dirLight3D.has_value();
    if (componentName == "PointLight3D") return entity.pointLight3D.has_value();
    if (componentName == "SpotLight3D") return entity.spotLight3D.has_value();
    if (componentName == "WorldEnvironment") return entity.worldEnvironment.has_value();
    if (componentName == "Collision2D" || componentName == "Collider2D" || componentName == "Collider2DData") return entity.collision2D.has_value();
    if (componentName == "Collider3D" || componentName == "Collider3DData") return entity.collider3D.has_value();
    if (componentName == "RigidBody2D" || componentName == "RigidBody2DData") return entity.rigidBody2D.has_value();
    if (componentName == "RigidBody3D" || componentName == "RigidBody3DData") return entity.rigidBody3D.has_value();
    if (componentName == "AudioSource" || componentName == "AudioSourceData") return entity.audioSource.has_value();
    if (componentName == "AudioListener" || componentName == "AudioListenerData") return entity.audioListener.has_value();
    if (componentName == "SequencerPlayer" || componentName == "SequencerPlayerData") return entity.sequencerPlayer.has_value();
    if (componentName == "UiDocumentMount" || componentName == "WorldSpaceUI") return entity.uiDocumentMount.has_value();
    if (componentName == "MotionScene" || componentName == "MotionActor2D") return entity.motionScene.has_value();
    if (componentName == "Animator2D" || componentName == "Animator2DData") return entity.animator2D.has_value();
    if (componentName == "Socket2D" || componentName == "SocketMount" || componentName == "SocketAttachment") return entity.socket2D.has_value();
    if (componentName == "CharacterBody2D" || componentName == "CharacterBody2DData") return entity.characterBody2D.has_value();
    if (componentName == "PointLight2D" || componentName == "PointLight2DData") return entity.pointLight2D.has_value();
    if (componentName == "ParticleEmitter2D" || componentName == "ParticleEmitter2DData") return entity.particleEmitter2D.has_value();
    if (componentName == "ParticleEmitter3D" || componentName == "ParticleEmitter3DData") return entity.particleEmitter3D.has_value();
    if (componentName == "Animator3D" || componentName == "Animator3DData") return entity.animator3D.has_value();
    if (componentName == "CharacterBody3D" || componentName == "CharacterBody3DData") return entity.characterBody3D.has_value();
    if (componentName == "NavAgent3D" || componentName == "NavAgent3DData") return entity.navAgent3D.has_value();
    return false;
}

std::vector<std::string_view> SceneDocument::BuiltInComponentNames() {
    return {
        "Camera",
        "Sprite2D",
        "AnimatedSprite2D",
        "AnimationPlayer",
        "AnimationTree",
        "Tilemap2D",
        "TilemapGrid",
        "TilemapLayer",
        "MeshRenderer3D",
        "DirectionalLight3D",
        "PointLight3D",
        "SpotLight3D",
        "WorldEnvironment",
        "Collision2D",
        "Collider3D",
        "RigidBody2D",
        "RigidBody3D",
        "AudioSource",
        "AudioListener",
        "SequencerPlayer",
        "UiDocumentMount",
        "MotionScene",
        "Animator2D",
        "Socket2D",
        "CharacterBody2D",
        "PointLight2D",
        "ParticleEmitter2D",
        "ParticleEmitter3D",
        "Animator3D",
        "CharacterBody3D",
        "NavAgent3D",
    };
}

bool SceneDocument::GetEntityProperty(
    const EntityRecord& entity,
    std::string_view componentPropPath,
    ScenePropertyValue& outVal) {
    const std::size_t slash = componentPropPath.find('/');
    if (slash == std::string_view::npos) return false;
    const std::string_view comp = componentPropPath.substr(0, slash);
    const std::string_view prop = componentPropPath.substr(slash + 1u);

    if (comp == "Entity") {
        if (prop == "Name") { outVal = ScenePropertyValue(entity.name); return true; }
        if (prop == "UniqueName") { outVal = ScenePropertyValue(entity.uniqueName); return true; }
        if (prop == "Active") { outVal = ScenePropertyValue(entity.active); return true; }
        if (prop == "Locked") { outVal = ScenePropertyValue(entity.locked); return true; }
        return false;
    }
    if (comp == "Transform") {
        if (prop == "Position") { outVal = ScenePropertyValue(entity.localTransform.position); return true; }
        if (prop == "Position.X") { outVal = ScenePropertyValue(static_cast<double>(entity.localTransform.position.x)); return true; }
        if (prop == "Position.Y") { outVal = ScenePropertyValue(static_cast<double>(entity.localTransform.position.y)); return true; }
        if (prop == "Position.Z") { outVal = ScenePropertyValue(static_cast<double>(entity.localTransform.position.z)); return true; }
        if (prop == "Rotation") { outVal = ScenePropertyValue(entity.localTransform.rotationEulerDeg); return true; }
        if (prop == "Rotation.X") { outVal = ScenePropertyValue(static_cast<double>(entity.localTransform.rotationEulerDeg.x)); return true; }
        if (prop == "Rotation.Y") { outVal = ScenePropertyValue(static_cast<double>(entity.localTransform.rotationEulerDeg.y)); return true; }
        if (prop == "Rotation.Z") { outVal = ScenePropertyValue(static_cast<double>(entity.localTransform.rotationEulerDeg.z)); return true; }
        if (prop == "Scale") { outVal = ScenePropertyValue(entity.localTransform.scale); return true; }
        if (prop == "Scale.X") { outVal = ScenePropertyValue(static_cast<double>(entity.localTransform.scale.x)); return true; }
        if (prop == "Scale.Y") { outVal = ScenePropertyValue(static_cast<double>(entity.localTransform.scale.y)); return true; }
        if (prop == "Scale.Z") { outVal = ScenePropertyValue(static_cast<double>(entity.localTransform.scale.z)); return true; }
        return false;
    }
    if ((comp == "Camera" || comp == "CameraComponent") && entity.camera.has_value()) {
        if (prop == "Projection") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.camera->projection)); return true; }
        if (prop == "FovDegrees" || prop == "Fov" || prop == "FOV") { outVal = ScenePropertyValue(static_cast<double>(entity.camera->fovDegrees)); return true; }
        if (prop == "OrthoHalfHeight") { outVal = ScenePropertyValue(static_cast<double>(entity.camera->orthoHalfHeight)); return true; }
        if (prop == "NearPlane" || prop == "Near") { outVal = ScenePropertyValue(static_cast<double>(entity.camera->nearPlane)); return true; }
        if (prop == "FarPlane" || prop == "Far") { outVal = ScenePropertyValue(static_cast<double>(entity.camera->farPlane)); return true; }
        if (prop == "IsPrimary" || prop == "Primary") { outVal = ScenePropertyValue(entity.camera->isPrimary); return true; }
        if (prop == "PositionSmoothing") { outVal = ScenePropertyValue(static_cast<double>(entity.camera->positionSmoothingSpeed)); return true; }
        if (prop == "DeadzoneExtents") { outVal = ScenePropertyValue(entity.camera->deadzoneHalfExtents); return true; }
        if (prop == "DeadzoneExtents.X") { outVal = ScenePropertyValue(static_cast<double>(entity.camera->deadzoneHalfExtents.x)); return true; }
        if (prop == "DeadzoneExtents.Y") { outVal = ScenePropertyValue(static_cast<double>(entity.camera->deadzoneHalfExtents.y)); return true; }
        if (prop == "UseWorldLimits") { outVal = ScenePropertyValue(entity.camera->useWorldLimits); return true; }
        if (prop == "LimitMin") { outVal = ScenePropertyValue(entity.camera->limitMin); return true; }
        if (prop == "LimitMin.X") { outVal = ScenePropertyValue(static_cast<double>(entity.camera->limitMin.x)); return true; }
        if (prop == "LimitMin.Y") { outVal = ScenePropertyValue(static_cast<double>(entity.camera->limitMin.y)); return true; }
        if (prop == "LimitMax") { outVal = ScenePropertyValue(entity.camera->limitMax); return true; }
        if (prop == "LimitMax.X") { outVal = ScenePropertyValue(static_cast<double>(entity.camera->limitMax.x)); return true; }
        if (prop == "LimitMax.Y") { outVal = ScenePropertyValue(static_cast<double>(entity.camera->limitMax.y)); return true; }
        if (prop == "Trauma") { outVal = ScenePropertyValue(static_cast<double>(entity.camera->trauma)); return true; }
        if (prop == "FollowTargetId") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.camera->followTargetId)); return true; }
        if (prop == "ArmLength") { outVal = ScenePropertyValue(static_cast<double>(entity.camera->armLength)); return true; }
        if (prop == "SocketOffset") { outVal = ScenePropertyValue(entity.camera->socketOffset); return true; }
        if (prop == "SocketOffset.X") { outVal = ScenePropertyValue(static_cast<double>(entity.camera->socketOffset.x)); return true; }
        if (prop == "SocketOffset.Y") { outVal = ScenePropertyValue(static_cast<double>(entity.camera->socketOffset.y)); return true; }
        if (prop == "SocketOffset.Z") { outVal = ScenePropertyValue(static_cast<double>(entity.camera->socketOffset.z)); return true; }
        if (prop == "SpringCollision") { outVal = ScenePropertyValue(entity.camera->springCollision); return true; }
        return false;
    }
    if (comp == "MeshRenderer3D" && entity.mesh3D.has_value()) {
        if (prop == "Primitive") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.mesh3D->primitive)); return true; }
        if (prop == "MeshPath") { outVal = ScenePropertyValue(entity.mesh3D->meshPath); return true; }
        if (prop == "MaterialPath") { outVal = ScenePropertyValue(entity.mesh3D->materialPath); return true; }
        if (prop == "Metallic") { outVal = ScenePropertyValue(static_cast<double>(entity.mesh3D->metallic)); return true; }
        if (prop == "Roughness") { outVal = ScenePropertyValue(static_cast<double>(entity.mesh3D->roughness)); return true; }
        if (prop == "Albedo") { outVal = ScenePropertyValue(entity.mesh3D->albedo); return true; }
        if (prop == "ColorR") { outVal = ScenePropertyValue(static_cast<double>(entity.mesh3D->albedo.r)); return true; }
        if (prop == "ColorG") { outVal = ScenePropertyValue(static_cast<double>(entity.mesh3D->albedo.g)); return true; }
        if (prop == "ColorB") { outVal = ScenePropertyValue(static_cast<double>(entity.mesh3D->albedo.b)); return true; }
        if (prop == "ColorA") { outVal = ScenePropertyValue(static_cast<double>(entity.mesh3D->albedo.a)); return true; }
        if (prop == "Unlit") { outVal = ScenePropertyValue(entity.mesh3D->unlit); return true; }
        if (prop == "StylizedToon") { outVal = ScenePropertyValue(entity.mesh3D->stylizedToon); return true; }
        if (prop == "ToonSteps") { outVal = ScenePropertyValue(static_cast<double>(entity.mesh3D->toonSteps)); return true; }
        if (prop == "RimStrength") { outVal = ScenePropertyValue(static_cast<double>(entity.mesh3D->rimStrength)); return true; }
        return false;
    }
    if ((comp == "Sprite2D" || comp == "SpriteRenderer2D") && entity.sprite2D.has_value()) {
        if (prop == "TexturePath") { outVal = ScenePropertyValue(entity.sprite2D->texturePath); return true; }
        if (prop == "NormalMapPath") { outVal = ScenePropertyValue(entity.sprite2D->normalMapPath); return true; }
        if (prop == "EmissiveMapPath") { outVal = ScenePropertyValue(entity.sprite2D->emissiveMapPath); return true; }
        if (prop == "SliceName") { outVal = ScenePropertyValue(entity.sprite2D->sliceName); return true; }
        if (prop == "Size") { outVal = ScenePropertyValue(entity.sprite2D->size); return true; }
        if (prop == "SizeX" || prop == "Size.X") { outVal = ScenePropertyValue(static_cast<double>(entity.sprite2D->size.x)); return true; }
        if (prop == "SizeY" || prop == "Size.Y") { outVal = ScenePropertyValue(static_cast<double>(entity.sprite2D->size.y)); return true; }
        if (prop == "Pivot") { outVal = ScenePropertyValue(entity.sprite2D->pivot); return true; }
        if (prop == "Pivot.X") { outVal = ScenePropertyValue(static_cast<double>(entity.sprite2D->pivot.x)); return true; }
        if (prop == "Pivot.Y") { outVal = ScenePropertyValue(static_cast<double>(entity.sprite2D->pivot.y)); return true; }
        if (prop == "UvRect") {
            const auto& u = entity.sprite2D->uvRect;
            outVal = ScenePropertyValue(FormatFloat4(u.x) + "," + FormatFloat4(u.y) + "," + FormatFloat4(u.z) + "," + FormatFloat4(u.w));
            return true;
        }
        if (prop == "NineSliceBorders") {
            const auto& b = entity.sprite2D->nineSliceBorders;
            outVal = ScenePropertyValue(FormatFloat4(b.x) + "," + FormatFloat4(b.y) + "," + FormatFloat4(b.z) + "," + FormatFloat4(b.w));
            return true;
        }
        if (prop == "FlipX") { outVal = ScenePropertyValue(entity.sprite2D->flipX); return true; }
        if (prop == "FlipY") { outVal = ScenePropertyValue(entity.sprite2D->flipY); return true; }
        if (prop == "YSort") { outVal = ScenePropertyValue(entity.sprite2D->ySortEnabled); return true; }
        if (prop == "PixelSnap") { outVal = ScenePropertyValue(entity.sprite2D->pixelSnap); return true; }
        if (prop == "BillboardMode") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.sprite2D->billboardMode)); return true; }
        if (prop == "SortingOrder") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.sprite2D->sortingOrder)); return true; }
        if (prop == "Color") { outVal = ScenePropertyValue(entity.sprite2D->color); return true; }
        if (prop == "ColorR") { outVal = ScenePropertyValue(static_cast<double>(entity.sprite2D->color.r)); return true; }
        if (prop == "ColorG") { outVal = ScenePropertyValue(static_cast<double>(entity.sprite2D->color.g)); return true; }
        if (prop == "ColorB") { outVal = ScenePropertyValue(static_cast<double>(entity.sprite2D->color.b)); return true; }
        if (prop == "ColorA") { outVal = ScenePropertyValue(static_cast<double>(entity.sprite2D->color.a)); return true; }
        if (prop == "MaskTint") { outVal = ScenePropertyValue(entity.sprite2D->maskTint); return true; }
        if (prop == "MaskTintR") { outVal = ScenePropertyValue(static_cast<double>(entity.sprite2D->maskTint.r)); return true; }
        if (prop == "MaskTintG") { outVal = ScenePropertyValue(static_cast<double>(entity.sprite2D->maskTint.g)); return true; }
        if (prop == "MaskTintB") { outVal = ScenePropertyValue(static_cast<double>(entity.sprite2D->maskTint.b)); return true; }
        if (prop == "MaskTintA") { outVal = ScenePropertyValue(static_cast<double>(entity.sprite2D->maskTint.a)); return true; }
        return false;
    }
    if ((comp == "AnimatedSprite2D" || comp == "AnimationSprite2D") && entity.animatedSprite2D.has_value()) {
        const auto& as = *entity.animatedSprite2D;
        if (prop == "AtlasPath") { outVal = ScenePropertyValue(as.atlasPath); return true; }
        if (prop == "Animation") { outVal = ScenePropertyValue(as.animation); return true; }
        if (prop == "Frame") { outVal = ScenePropertyValue(static_cast<std::int64_t>(as.frame)); return true; }
        if (prop == "Playing") { outVal = ScenePropertyValue(as.playing); return true; }
        if (prop == "SpeedScale") { outVal = ScenePropertyValue(static_cast<double>(as.speedScale)); return true; }
        if (prop == "Color") { outVal = ScenePropertyValue(as.color); return true; }
        if (prop == "Size") { outVal = ScenePropertyValue(as.size); return true; }
        if (prop == "Pivot") { outVal = ScenePropertyValue(as.pivot); return true; }
        if (prop == "Offset") { outVal = ScenePropertyValue(as.offset); return true; }
        if (prop == "FlipH" || prop == "FlipX") { outVal = ScenePropertyValue(as.flipH); return true; }
        if (prop == "FlipV" || prop == "FlipY") { outVal = ScenePropertyValue(as.flipV); return true; }
        if (prop == "YSort") { outVal = ScenePropertyValue(as.ySortEnabled); return true; }
        if (prop == "PixelSnap") { outVal = ScenePropertyValue(as.pixelSnap); return true; }
        if (prop == "SortingOrder") { outVal = ScenePropertyValue(static_cast<std::int64_t>(as.sortingOrder)); return true; }
        if (prop == "SpriteFramesSpec") { outVal = ScenePropertyValue(as.spriteFramesSpec); return true; }
        return false;
    }
    if (comp == "AnimationPlayer" && entity.animationPlayer.has_value()) {
        const auto& ap = *entity.animationPlayer;
        if (prop == "AssignedAnimation") { outVal = ScenePropertyValue(ap.assignedAnimation); return true; }
        if (prop == "Autoplay") { outVal = ScenePropertyValue(ap.autoplay); return true; }
        if (prop == "Playing") { outVal = ScenePropertyValue(ap.playing); return true; }
        if (prop == "SpeedScale") { outVal = ScenePropertyValue(static_cast<double>(ap.speedScale)); return true; }
        if (prop == "CurrentTime") { outVal = ScenePropertyValue(static_cast<double>(ap.currentTimeSec)); return true; }
        if (prop == "RootNodePath") { outVal = ScenePropertyValue(ap.rootNodePath); return true; }
        if (prop == "AnimationsSpec") { outVal = ScenePropertyValue(ap.animationsSpec); return true; }
        return false;
    }
    if (comp == "AnimationTree" && entity.animationTree.has_value()) {
        const auto& at = *entity.animationTree;
        if (prop == "AnimPlayerPath") { outVal = ScenePropertyValue(at.animPlayerPath); return true; }
        if (prop == "Active") { outVal = ScenePropertyValue(at.active); return true; }
        if (prop == "AdvanceMode") { outVal = ScenePropertyValue(static_cast<std::int64_t>(at.advanceMode)); return true; }
        if (prop == "InitialState") { outVal = ScenePropertyValue(at.initialState); return true; }
        if (prop == "TreeSpec") { outVal = ScenePropertyValue(at.treeSpec); return true; }
        return false;
    }
    if (comp == "Tilemap2D" && entity.tilemap2D.has_value()) {
        if (prop == "Width" || prop == "Columns") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.tilemap2D->width)); return true; }
        if (prop == "Height" || prop == "Rows") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.tilemap2D->height)); return true; }
        if (prop == "TileSize" || prop == "CellSize") { outVal = ScenePropertyValue(static_cast<double>(entity.tilemap2D->tileSize)); return true; }
        if (prop == "TilesetPath") { outVal = ScenePropertyValue(entity.tilemap2D->tilesetPath); return true; }
        if (prop == "TilesetCols") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.tilemap2D->tilesetCols)); return true; }
        if (prop == "TilesetRows") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.tilemap2D->tilesetRows)); return true; }
        if (prop == "ActiveLayer") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.tilemap2D->activeLayerIndex)); return true; }
        if (prop == "AutoTile") { outVal = ScenePropertyValue(entity.tilemap2D->autoTileEnabled); return true; }
        if (prop == "CollisionEnabled") { outVal = ScenePropertyValue(entity.tilemap2D->collisionEnabled); return true; }
        if (prop == "OneWayPlatform") { outVal = ScenePropertyValue(entity.tilemap2D->oneWayPlatform); return true; }
        if (prop == "CollisionLayer") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.tilemap2D->collisionLayer)); return true; }
        if (prop == "Cells" || prop == "cells") {
            const auto& c = entity.tilemap2D->layers.empty() ? entity.tilemap2D->cells : entity.tilemap2D->layers[0].cells;
            outVal = ScenePropertyValue(ecs::BlobChunkCodec::EncodeIntGridRleBase64(c));
            return true;
        }
        if (prop == "Color") { outVal = ScenePropertyValue(entity.tilemap2D->tileColor); return true; }
        if (prop == "ColorR") { outVal = ScenePropertyValue(static_cast<double>(entity.tilemap2D->tileColor.r)); return true; }
        if (prop == "ColorG") { outVal = ScenePropertyValue(static_cast<double>(entity.tilemap2D->tileColor.g)); return true; }
        if (prop == "ColorB") { outVal = ScenePropertyValue(static_cast<double>(entity.tilemap2D->tileColor.b)); return true; }
        if (prop == "ColorA") { outVal = ScenePropertyValue(static_cast<double>(entity.tilemap2D->tileColor.a)); return true; }
        return false;
    }
    if (comp == "TilemapGrid" && entity.tilemapGrid.has_value()) {
        if (prop == "Width" || prop == "Columns") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.tilemapGrid->width)); return true; }
        if (prop == "Height" || prop == "Rows") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.tilemapGrid->height)); return true; }
        if (prop == "TileSize" || prop == "CellSize") { outVal = ScenePropertyValue(static_cast<double>(entity.tilemapGrid->tileSize)); return true; }
        if (prop == "CellSizeX") { outVal = ScenePropertyValue(static_cast<double>(entity.tilemapGrid->cellSizeX)); return true; }
        if (prop == "CellSizeY") { outVal = ScenePropertyValue(static_cast<double>(entity.tilemapGrid->cellSizeY)); return true; }
        if (prop == "GridShape") { outVal = ScenePropertyValue(std::string(TileGridShapeToStr(entity.tilemapGrid->gridShape))); return true; }
        if (prop == "YSort") { outVal = ScenePropertyValue(entity.tilemapGrid->ySortEnabled); return true; }
        if (prop == "TileSetPath") { outVal = ScenePropertyValue(entity.tilemapGrid->tileSetPath); return true; }
        if (prop == "TilesetPath") { outVal = ScenePropertyValue(entity.tilemapGrid->tilesetPath); return true; }
        if (prop == "TilesetCols") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.tilemapGrid->tilesetCols)); return true; }
        if (prop == "TilesetRows") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.tilemapGrid->tilesetRows)); return true; }
        return false;
    }
    if (comp == "TilemapLayer" && entity.tilemapLayer.has_value()) {
        if (prop == "LayerKind") { outVal = ScenePropertyValue(std::string(TilemapLayerKindToStr(entity.tilemapLayer->layerKind))); return true; }
        if (prop == "LayerMode") { outVal = ScenePropertyValue(std::string(TileLayerModeToStr(entity.tilemapLayer->layerMode))); return true; }
        if (prop == "SortingOrder") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.tilemapLayer->sortingOrder)); return true; }
        if (prop == "TileSetPath") { outVal = ScenePropertyValue(entity.tilemapLayer->tileSetPath); return true; }
        if (prop == "TilesetPath") { outVal = ScenePropertyValue(entity.tilemapLayer->tilesetPath); return true; }
        if (prop == "TilesetCols") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.tilemapLayer->tilesetCols)); return true; }
        if (prop == "TilesetRows") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.tilemapLayer->tilesetRows)); return true; }
        if (prop == "Width" || prop == "Columns") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.tilemapLayer->width)); return true; }
        if (prop == "Height" || prop == "Rows") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.tilemapLayer->height)); return true; }
        if (prop == "TileSize" || prop == "CellSize") { outVal = ScenePropertyValue(static_cast<double>(entity.tilemapLayer->tileSize)); return true; }
        if (prop == "ElevationStepY") { outVal = ScenePropertyValue(static_cast<double>(entity.tilemapLayer->elevationStepY)); return true; }
        if (prop == "YSort") { outVal = ScenePropertyValue(entity.tilemapLayer->ySortEnabled); return true; }
        if (prop == "TerrainSetId") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.tilemapLayer->terrainSetId)); return true; }
        if (prop == "AutoTile") { outVal = ScenePropertyValue(entity.tilemapLayer->autoTileEnabled); return true; }
        if (prop == "CollisionEnabled") { outVal = ScenePropertyValue(entity.tilemapLayer->collisionEnabled); return true; }
        if (prop == "OneWayPlatform") { outVal = ScenePropertyValue(entity.tilemapLayer->oneWayPlatform); return true; }
        if (prop == "CollisionLayer") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.tilemapLayer->collisionLayer)); return true; }
        if (prop == "Cells" || prop == "cells") {
            outVal = ScenePropertyValue(ecs::BlobChunkCodec::EncodeIntGridRleBase64(entity.tilemapLayer->cells));
            return true;
        }
        if (prop == "Color") { outVal = ScenePropertyValue(entity.tilemapLayer->tileColor); return true; }
        if (prop == "ColorR") { outVal = ScenePropertyValue(static_cast<double>(entity.tilemapLayer->tileColor.r)); return true; }
        if (prop == "ColorG") { outVal = ScenePropertyValue(static_cast<double>(entity.tilemapLayer->tileColor.g)); return true; }
        if (prop == "ColorB") { outVal = ScenePropertyValue(static_cast<double>(entity.tilemapLayer->tileColor.b)); return true; }
        if (prop == "ColorA") { outVal = ScenePropertyValue(static_cast<double>(entity.tilemapLayer->tileColor.a)); return true; }
        return false;
    }
    if (comp == "DirectionalLight3D" && entity.dirLight3D.has_value()) {
        if (prop == "Color") { outVal = ScenePropertyValue(entity.dirLight3D->color); return true; }
        if (prop == "ColorR") { outVal = ScenePropertyValue(static_cast<double>(entity.dirLight3D->color.r)); return true; }
        if (prop == "ColorG") { outVal = ScenePropertyValue(static_cast<double>(entity.dirLight3D->color.g)); return true; }
        if (prop == "ColorB") { outVal = ScenePropertyValue(static_cast<double>(entity.dirLight3D->color.b)); return true; }
        if (prop == "ColorA") { outVal = ScenePropertyValue(static_cast<double>(entity.dirLight3D->color.a)); return true; }
        if (prop == "Intensity") { outVal = ScenePropertyValue(static_cast<double>(entity.dirLight3D->intensity)); return true; }
        if (prop == "CastShadows") { outVal = ScenePropertyValue(entity.dirLight3D->castShadows); return true; }
        if (prop == "CsmCascades") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.dirLight3D->csmCascades)); return true; }
        if (prop == "ShadowOrthoExtent") { outVal = ScenePropertyValue(static_cast<double>(entity.dirLight3D->shadowOrthoExtent)); return true; }
        return false;
    }
    if (comp == "PointLight3D" && entity.pointLight3D.has_value()) {
        if (prop == "Color") { outVal = ScenePropertyValue(entity.pointLight3D->color); return true; }
        if (prop == "ColorR") { outVal = ScenePropertyValue(static_cast<double>(entity.pointLight3D->color.r)); return true; }
        if (prop == "ColorG") { outVal = ScenePropertyValue(static_cast<double>(entity.pointLight3D->color.g)); return true; }
        if (prop == "ColorB") { outVal = ScenePropertyValue(static_cast<double>(entity.pointLight3D->color.b)); return true; }
        if (prop == "ColorA") { outVal = ScenePropertyValue(static_cast<double>(entity.pointLight3D->color.a)); return true; }
        if (prop == "Intensity") { outVal = ScenePropertyValue(static_cast<double>(entity.pointLight3D->intensity)); return true; }
        if (prop == "Range") { outVal = ScenePropertyValue(static_cast<double>(entity.pointLight3D->range)); return true; }
        if (prop == "CastShadows") { outVal = ScenePropertyValue(entity.pointLight3D->castShadows); return true; }
        return false;
    }
    if (comp == "SpotLight3D" && entity.spotLight3D.has_value()) {
        if (prop == "Color") { outVal = ScenePropertyValue(entity.spotLight3D->color); return true; }
        if (prop == "ColorR") { outVal = ScenePropertyValue(static_cast<double>(entity.spotLight3D->color.r)); return true; }
        if (prop == "ColorG") { outVal = ScenePropertyValue(static_cast<double>(entity.spotLight3D->color.g)); return true; }
        if (prop == "ColorB") { outVal = ScenePropertyValue(static_cast<double>(entity.spotLight3D->color.b)); return true; }
        if (prop == "ColorA") { outVal = ScenePropertyValue(static_cast<double>(entity.spotLight3D->color.a)); return true; }
        if (prop == "Intensity") { outVal = ScenePropertyValue(static_cast<double>(entity.spotLight3D->intensity)); return true; }
        if (prop == "Range") { outVal = ScenePropertyValue(static_cast<double>(entity.spotLight3D->range)); return true; }
        if (prop == "InnerConeDeg") { outVal = ScenePropertyValue(static_cast<double>(entity.spotLight3D->innerConeDeg)); return true; }
        if (prop == "OuterConeDeg") { outVal = ScenePropertyValue(static_cast<double>(entity.spotLight3D->outerConeDeg)); return true; }
        return false;
    }
    if (comp == "WorldEnvironment" && entity.worldEnvironment.has_value()) {
        if (prop == "SkyTop") { outVal = ScenePropertyValue(entity.worldEnvironment->skyTop); return true; }
        if (prop == "SkyTopR") { outVal = ScenePropertyValue(static_cast<double>(entity.worldEnvironment->skyTop.r)); return true; }
        if (prop == "SkyTopG") { outVal = ScenePropertyValue(static_cast<double>(entity.worldEnvironment->skyTop.g)); return true; }
        if (prop == "SkyTopB") { outVal = ScenePropertyValue(static_cast<double>(entity.worldEnvironment->skyTop.b)); return true; }
        if (prop == "SkyHorizon") { outVal = ScenePropertyValue(entity.worldEnvironment->skyHorizon); return true; }
        if (prop == "SkyHorizonR") { outVal = ScenePropertyValue(static_cast<double>(entity.worldEnvironment->skyHorizon.r)); return true; }
        if (prop == "SkyHorizonG") { outVal = ScenePropertyValue(static_cast<double>(entity.worldEnvironment->skyHorizon.g)); return true; }
        if (prop == "SkyHorizonB") { outVal = ScenePropertyValue(static_cast<double>(entity.worldEnvironment->skyHorizon.b)); return true; }
        if (prop == "GroundColor") { outVal = ScenePropertyValue(entity.worldEnvironment->groundColor); return true; }
        if (prop == "GroundColorR") { outVal = ScenePropertyValue(static_cast<double>(entity.worldEnvironment->groundColor.r)); return true; }
        if (prop == "GroundColorG") { outVal = ScenePropertyValue(static_cast<double>(entity.worldEnvironment->groundColor.g)); return true; }
        if (prop == "GroundColorB") { outVal = ScenePropertyValue(static_cast<double>(entity.worldEnvironment->groundColor.b)); return true; }
        if (prop == "FogDensity") { outVal = ScenePropertyValue(static_cast<double>(entity.worldEnvironment->fogDensity)); return true; }
        if (prop == "FogColor") { outVal = ScenePropertyValue(entity.worldEnvironment->fogColor); return true; }
        if (prop == "FogColorR") { outVal = ScenePropertyValue(static_cast<double>(entity.worldEnvironment->fogColor.r)); return true; }
        if (prop == "FogColorG") { outVal = ScenePropertyValue(static_cast<double>(entity.worldEnvironment->fogColor.g)); return true; }
        if (prop == "FogColorB") { outVal = ScenePropertyValue(static_cast<double>(entity.worldEnvironment->fogColor.b)); return true; }
        if (prop == "Exposure") { outVal = ScenePropertyValue(static_cast<double>(entity.worldEnvironment->exposure)); return true; }
        if (prop == "IblIntensity") { outVal = ScenePropertyValue(static_cast<double>(entity.worldEnvironment->iblIntensity)); return true; }
        if (prop == "EnableBloom") { outVal = ScenePropertyValue(entity.worldEnvironment->enableBloom); return true; }
        if (prop == "BloomThreshold") { outVal = ScenePropertyValue(static_cast<double>(entity.worldEnvironment->bloomThreshold)); return true; }
        if (prop == "BloomIntensity") { outVal = ScenePropertyValue(static_cast<double>(entity.worldEnvironment->bloomIntensity)); return true; }
        if (prop == "EnableSsao") { outVal = ScenePropertyValue(entity.worldEnvironment->enableSsao); return true; }
        if (prop == "SsaoIntensity") { outVal = ScenePropertyValue(static_cast<double>(entity.worldEnvironment->ssaoIntensity)); return true; }
        if (prop == "EnableFxaa") { outVal = ScenePropertyValue(entity.worldEnvironment->enableFxaa); return true; }
        return false;
    }
    if ((comp == "Collision2D" || comp == "Collider2D") && entity.collision2D.has_value()) {
        if (prop == "Shape") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.collision2D->shapeKind)); return true; }
        if (prop == "Role") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.collision2D->role)); return true; }
        if (prop == "HalfExtents") { outVal = ScenePropertyValue(entity.collision2D->halfExtents); return true; }
        if (prop == "ExtentsX" || prop == "HalfExtents.X") { outVal = ScenePropertyValue(static_cast<double>(entity.collision2D->halfExtents.x)); return true; }
        if (prop == "ExtentsY" || prop == "HalfExtents.Y") { outVal = ScenePropertyValue(static_cast<double>(entity.collision2D->halfExtents.y)); return true; }
        if (prop == "Radius") { outVal = ScenePropertyValue(static_cast<double>(entity.collision2D->radius)); return true; }
        if (prop == "Offset") { outVal = ScenePropertyValue(entity.collision2D->offset); return true; }
        if (prop == "OffsetX" || prop == "Offset.X") { outVal = ScenePropertyValue(static_cast<double>(entity.collision2D->offset.x)); return true; }
        if (prop == "OffsetY" || prop == "Offset.Y") { outVal = ScenePropertyValue(static_cast<double>(entity.collision2D->offset.y)); return true; }
        if (prop == "IsTrigger" || prop == "Trigger") { outVal = ScenePropertyValue(entity.collision2D->isTrigger); return true; }
        if (prop == "Disabled") { outVal = ScenePropertyValue(entity.collision2D->disabled); return true; }
        if (prop == "OneWayCollision") { outVal = ScenePropertyValue(entity.collision2D->oneWayCollision); return true; }
        if (prop == "LayerMask" || prop == "Layer") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.collision2D->layerMask)); return true; }
        return false;
    }
    if (comp == "Collider3D" && entity.collider3D.has_value()) {
        if (prop == "Shape") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.collider3D->shapeKind)); return true; }
        if (prop == "HalfExtents") { outVal = ScenePropertyValue(entity.collider3D->halfExtents); return true; }
        if (prop == "ExtentsX" || prop == "HalfExtents.X") { outVal = ScenePropertyValue(static_cast<double>(entity.collider3D->halfExtents.x)); return true; }
        if (prop == "ExtentsY" || prop == "HalfExtents.Y") { outVal = ScenePropertyValue(static_cast<double>(entity.collider3D->halfExtents.y)); return true; }
        if (prop == "ExtentsZ" || prop == "HalfExtents.Z") { outVal = ScenePropertyValue(static_cast<double>(entity.collider3D->halfExtents.z)); return true; }
        if (prop == "Offset") { outVal = ScenePropertyValue(entity.collider3D->offset); return true; }
        if (prop == "OffsetX" || prop == "Offset.X") { outVal = ScenePropertyValue(static_cast<double>(entity.collider3D->offset.x)); return true; }
        if (prop == "OffsetY" || prop == "Offset.Y") { outVal = ScenePropertyValue(static_cast<double>(entity.collider3D->offset.y)); return true; }
        if (prop == "OffsetZ" || prop == "Offset.Z") { outVal = ScenePropertyValue(static_cast<double>(entity.collider3D->offset.z)); return true; }
        if (prop == "IsTrigger" || prop == "Trigger") { outVal = ScenePropertyValue(entity.collider3D->isTrigger); return true; }
        if (prop == "LayerMask" || prop == "Layer") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.collider3D->layerMask)); return true; }
        return false;
    }
    if (comp == "RigidBody2D" && entity.rigidBody2D.has_value()) {
        if (prop == "BodyType") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.rigidBody2D->bodyType)); return true; }
        if (prop == "Mass") { outVal = ScenePropertyValue(static_cast<double>(entity.rigidBody2D->mass)); return true; }
        if (prop == "GravityScale") { outVal = ScenePropertyValue(static_cast<double>(entity.rigidBody2D->gravityScale)); return true; }
        if (prop == "LinearDamping") { outVal = ScenePropertyValue(static_cast<double>(entity.rigidBody2D->linearDamping)); return true; }
        if (prop == "Restitution") { outVal = ScenePropertyValue(static_cast<double>(entity.rigidBody2D->restitution)); return true; }
        if (prop == "Friction") { outVal = ScenePropertyValue(static_cast<double>(entity.rigidBody2D->friction)); return true; }
        if (prop == "FixedRotation") { outVal = ScenePropertyValue(entity.rigidBody2D->fixedRotation); return true; }
        return false;
    }
    if (comp == "RigidBody3D" && entity.rigidBody3D.has_value()) {
        if (prop == "BodyType") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.rigidBody3D->bodyType)); return true; }
        if (prop == "Mass") { outVal = ScenePropertyValue(static_cast<double>(entity.rigidBody3D->mass)); return true; }
        if (prop == "GravityScale") { outVal = ScenePropertyValue(static_cast<double>(entity.rigidBody3D->gravityScale)); return true; }
        if (prop == "LinearDamping") { outVal = ScenePropertyValue(static_cast<double>(entity.rigidBody3D->linearDamping)); return true; }
        if (prop == "Restitution") { outVal = ScenePropertyValue(static_cast<double>(entity.rigidBody3D->restitution)); return true; }
        if (prop == "Friction") { outVal = ScenePropertyValue(static_cast<double>(entity.rigidBody3D->friction)); return true; }
        if (prop == "FreezeRotation") { outVal = ScenePropertyValue(entity.rigidBody3D->freezeRotation); return true; }
        return false;
    }
    if (comp == "AudioSource" && entity.audioSource.has_value()) {
        if (prop == "ClipPath") { outVal = ScenePropertyValue(entity.audioSource->clipPath); return true; }
        if (prop == "Volume") { outVal = ScenePropertyValue(static_cast<double>(entity.audioSource->volume)); return true; }
        if (prop == "Pitch") { outVal = ScenePropertyValue(static_cast<double>(entity.audioSource->pitch)); return true; }
        if (prop == "Loop") { outVal = ScenePropertyValue(entity.audioSource->loop); return true; }
        if (prop == "PlayOnStart") { outVal = ScenePropertyValue(entity.audioSource->playOnStart); return true; }
        if (prop == "Spatial3D") { outVal = ScenePropertyValue(entity.audioSource->spatial3D); return true; }
        if (prop == "MaxDistance") { outVal = ScenePropertyValue(static_cast<double>(entity.audioSource->maxDistance)); return true; }
        return false;
    }
    if (comp == "AudioListener" && entity.audioListener.has_value()) {
        if (prop == "Primary") { outVal = ScenePropertyValue(entity.audioListener->primary); return true; }
        if (prop == "MasterVolume") { outVal = ScenePropertyValue(static_cast<double>(entity.audioListener->masterVolume)); return true; }
        return false;
    }
    if (comp == "SequencerPlayer" && entity.sequencerPlayer.has_value()) {
        if (prop == "ClipPath") { outVal = ScenePropertyValue(entity.sequencerPlayer->clipPath); return true; }
        if (prop == "PlayOnStart" || prop == "Playing") { outVal = ScenePropertyValue(entity.sequencerPlayer->playOnStart); return true; }
        if (prop == "Loop") { outVal = ScenePropertyValue(entity.sequencerPlayer->loop); return true; }
        if (prop == "Speed") { outVal = ScenePropertyValue(static_cast<double>(entity.sequencerPlayer->speed)); return true; }
        return false;
    }
    if (comp == "UiDocumentMount" && entity.uiDocumentMount.has_value()) {
        if (prop == "XamlPath") { outVal = ScenePropertyValue(entity.uiDocumentMount->xamlPath); return true; }
        if (prop == "ControllerClass") { outVal = ScenePropertyValue(entity.uiDocumentMount->controllerClass); return true; }
        if (prop == "WorldSpace") { outVal = ScenePropertyValue(entity.uiDocumentMount->worldSpace); return true; }
        if (prop == "Mode") { outVal = ScenePropertyValue(std::string(entity.uiDocumentMount->worldSpace ? "WorldSpace3DQuad" : "ScreenOverlay")); return true; }
        if (prop == "WorldSize") { outVal = ScenePropertyValue(entity.uiDocumentMount->worldSize); return true; }
        if (prop == "PixelsPerUnit") { outVal = ScenePropertyValue(static_cast<double>(entity.uiDocumentMount->pixelsPerUnit)); return true; }
        if (prop == "DepthOcclude") { outVal = ScenePropertyValue(entity.uiDocumentMount->depthOcclude); return true; }
        if (prop == "Interactable") { outVal = ScenePropertyValue(entity.uiDocumentMount->interactable); return true; }
        return false;
    }
    if (comp == "MotionScene" && entity.motionScene.has_value()) {
        if (prop == "Source" || prop == "AssetPath") { outVal = ScenePropertyValue(entity.motionScene->sourcePath); return true; }
        if (prop == "StateMachine") { outVal = ScenePropertyValue(entity.motionScene->stateMachine); return true; }
        if (prop == "AutoPlay") { outVal = ScenePropertyValue(entity.motionScene->autoPlay); return true; }
        if (prop == "Speed") { outVal = ScenePropertyValue(static_cast<double>(entity.motionScene->speed)); return true; }
        if (prop == "PixelsPerUnit") { outVal = ScenePropertyValue(static_cast<double>(entity.motionScene->pixelsPerUnit)); return true; }
        if (prop == "WorldSpace3D") { outVal = ScenePropertyValue(entity.motionScene->worldSpace3D); return true; }
        if (prop == "SyncHitboxes") { outVal = ScenePropertyValue(entity.motionScene->syncHitboxesToPhysics); return true; }
        return false;
    }
    if (comp == "Animator2D" && entity.animator2D.has_value()) {
        if (prop == "ControllerPath") { outVal = ScenePropertyValue(entity.animator2D->controllerPath); return true; }
        if (prop == "InitialState") { outVal = ScenePropertyValue(entity.animator2D->initialState); return true; }
        if (prop == "AutoPlay") { outVal = ScenePropertyValue(entity.animator2D->autoPlay); return true; }
        if (prop == "Speed") { outVal = ScenePropertyValue(static_cast<double>(entity.animator2D->speed)); return true; }
        if (prop == "DirectionIndex") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.animator2D->directionIndex)); return true; }
        if (prop == "SyncSpriteRenderer") { outVal = ScenePropertyValue(entity.animator2D->syncSpriteRenderer); return true; }
        if (prop == "SyncHitboxes") { outVal = ScenePropertyValue(entity.animator2D->syncHitboxesToPhysics); return true; }
        if (prop == "PixelsPerUnit") { outVal = ScenePropertyValue(static_cast<double>(entity.animator2D->pixelsPerUnit)); return true; }
        return false;
    }
    if ((comp == "Socket2D" || comp == "SocketMount") && entity.socket2D.has_value()) {
        if (prop == "SocketName") { outVal = ScenePropertyValue(entity.socket2D->socketName); return true; }
        if (prop == "SortingOrderOffset") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.socket2D->sortingOrderOffset)); return true; }
        if (prop == "SyncRotation") { outVal = ScenePropertyValue(entity.socket2D->syncRotation); return true; }
        if (prop == "SyncFlip") { outVal = ScenePropertyValue(entity.socket2D->syncFlip); return true; }
        if (prop == "InheritVisibility") { outVal = ScenePropertyValue(entity.socket2D->inheritVisibility); return true; }
        if (prop == "InheritMaskTint") { outVal = ScenePropertyValue(entity.socket2D->inheritMaskTint); return true; }
        if (prop == "TriggerEvent") { outVal = ScenePropertyValue(entity.socket2D->triggerEvent); return true; }
        return false;
    }
    if (comp == "CharacterBody2D" && entity.characterBody2D.has_value()) {
        if (prop == "MaxSlopeAngle") { outVal = ScenePropertyValue(static_cast<double>(entity.characterBody2D->maxSlopeAngleDeg)); return true; }
        if (prop == "FloorSnapLength") { outVal = ScenePropertyValue(static_cast<double>(entity.characterBody2D->floorSnapLength)); return true; }
        if (prop == "CoyoteTime") { outVal = ScenePropertyValue(static_cast<double>(entity.characterBody2D->coyoteTimeSec)); return true; }
        if (prop == "OneWayCollision") { outVal = ScenePropertyValue(entity.characterBody2D->oneWayCollision); return true; }
        return false;
    }
    if (comp == "PointLight2D" && entity.pointLight2D.has_value()) {
        if (prop == "Color") { outVal = ScenePropertyValue(entity.pointLight2D->color); return true; }
        if (prop == "Intensity") { outVal = ScenePropertyValue(static_cast<double>(entity.pointLight2D->intensity)); return true; }
        if (prop == "Radius") { outVal = ScenePropertyValue(static_cast<double>(entity.pointLight2D->radius)); return true; }
        if (prop == "HeightZ") { outVal = ScenePropertyValue(static_cast<double>(entity.pointLight2D->heightZ)); return true; }
        return false;
    }
    if (comp == "ParticleEmitter2D" && entity.particleEmitter2D.has_value()) {
        if (prop == "StartColor") { outVal = ScenePropertyValue(entity.particleEmitter2D->startColor); return true; }
        if (prop == "EndColor") { outVal = ScenePropertyValue(entity.particleEmitter2D->endColor); return true; }
        if (prop == "EmissionRate") { outVal = ScenePropertyValue(static_cast<double>(entity.particleEmitter2D->emissionRate)); return true; }
        if (prop == "Lifetime") { outVal = ScenePropertyValue(static_cast<double>(entity.particleEmitter2D->lifetime)); return true; }
        if (prop == "Speed") { outVal = ScenePropertyValue(static_cast<double>(entity.particleEmitter2D->speed)); return true; }
        if (prop == "SpreadDeg") { outVal = ScenePropertyValue(static_cast<double>(entity.particleEmitter2D->spreadDeg)); return true; }
        if (prop == "StartSize") { outVal = ScenePropertyValue(static_cast<double>(entity.particleEmitter2D->startSize)); return true; }
        if (prop == "EndSize") { outVal = ScenePropertyValue(static_cast<double>(entity.particleEmitter2D->endSize)); return true; }
        if (prop == "GravityY") { outVal = ScenePropertyValue(static_cast<double>(entity.particleEmitter2D->gravityY)); return true; }
        if (prop == "Emitting") { outVal = ScenePropertyValue(entity.particleEmitter2D->emitting); return true; }
        if (prop == "TexturePath") { outVal = ScenePropertyValue(entity.particleEmitter2D->texturePath); return true; }
        if (prop == "SliceNamesCsv") { outVal = ScenePropertyValue(entity.particleEmitter2D->sliceNamesCsv); return true; }
        if (prop == "FrameFps") { outVal = ScenePropertyValue(static_cast<double>(entity.particleEmitter2D->frameFps)); return true; }
        if (prop == "BlendMode") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.particleEmitter2D->blendMode)); return true; }
        if (prop == "SortingOrder") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.particleEmitter2D->sortingOrder)); return true; }
        if (prop == "IntervalJitter") { outVal = ScenePropertyValue(static_cast<double>(entity.particleEmitter2D->intervalJitter)); return true; }
        if (prop == "BurstCount") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.particleEmitter2D->burstCount)); return true; }
        return false;
    }
    if (comp == "ParticleEmitter3D" && entity.particleEmitter3D.has_value()) {
        if (prop == "StartColor") { outVal = ScenePropertyValue(entity.particleEmitter3D->startColor); return true; }
        if (prop == "EndColor") { outVal = ScenePropertyValue(entity.particleEmitter3D->endColor); return true; }
        if (prop == "EmissionRate") { outVal = ScenePropertyValue(static_cast<double>(entity.particleEmitter3D->emissionRate)); return true; }
        if (prop == "Lifetime") { outVal = ScenePropertyValue(static_cast<double>(entity.particleEmitter3D->lifetime)); return true; }
        if (prop == "Speed") { outVal = ScenePropertyValue(static_cast<double>(entity.particleEmitter3D->speed)); return true; }
        if (prop == "SpreadDeg") { outVal = ScenePropertyValue(static_cast<double>(entity.particleEmitter3D->spreadDeg)); return true; }
        if (prop == "StartSize") { outVal = ScenePropertyValue(static_cast<double>(entity.particleEmitter3D->startSize)); return true; }
        if (prop == "EndSize") { outVal = ScenePropertyValue(static_cast<double>(entity.particleEmitter3D->endSize)); return true; }
        if (prop == "GravityY") { outVal = ScenePropertyValue(static_cast<double>(entity.particleEmitter3D->gravityY)); return true; }
        if (prop == "WorldSpace") { outVal = ScenePropertyValue(entity.particleEmitter3D->worldSpace); return true; }
        if (prop == "Emitting") { outVal = ScenePropertyValue(entity.particleEmitter3D->emitting); return true; }
        return false;
    }
    if (comp == "Animator3D" && entity.animator3D.has_value()) {
        if (prop == "ClipName") { outVal = ScenePropertyValue(entity.animator3D->clipName); return true; }
        if (prop == "Speed") { outVal = ScenePropertyValue(static_cast<double>(entity.animator3D->speed)); return true; }
        if (prop == "Playing") { outVal = ScenePropertyValue(entity.animator3D->playing); return true; }
        if (prop == "Loop") { outVal = ScenePropertyValue(entity.animator3D->loop); return true; }
        if (prop == "BlendDuration") { outVal = ScenePropertyValue(static_cast<double>(entity.animator3D->blendDuration)); return true; }
        if (prop == "AttachBoneName") { outVal = ScenePropertyValue(entity.animator3D->attachBoneName); return true; }
        if (prop == "AttachChildEntityId") { outVal = ScenePropertyValue(static_cast<std::int64_t>(entity.animator3D->attachChildEntityId)); return true; }
        return false;
    }
    if (comp == "CharacterBody3D" && entity.characterBody3D.has_value()) {
        if (prop == "Radius") { outVal = ScenePropertyValue(static_cast<double>(entity.characterBody3D->radius)); return true; }
        if (prop == "Height") { outVal = ScenePropertyValue(static_cast<double>(entity.characterBody3D->height)); return true; }
        if (prop == "MaxSlopeAngle") { outVal = ScenePropertyValue(static_cast<double>(entity.characterBody3D->maxSlopeAngleDeg)); return true; }
        if (prop == "StepHeight") { outVal = ScenePropertyValue(static_cast<double>(entity.characterBody3D->stepHeight)); return true; }
        if (prop == "FloorSnapLength") { outVal = ScenePropertyValue(static_cast<double>(entity.characterBody3D->floorSnapLength)); return true; }
        if (prop == "CoyoteTime") { outVal = ScenePropertyValue(static_cast<double>(entity.characterBody3D->coyoteTimeSec)); return true; }
        return false;
    }
    if (comp == "NavAgent3D" && entity.navAgent3D.has_value()) {
        if (prop == "TargetPosition") { outVal = ScenePropertyValue(entity.navAgent3D->targetPosition); return true; }
        if (prop == "TargetPosition.X") { outVal = ScenePropertyValue(static_cast<double>(entity.navAgent3D->targetPosition.x)); return true; }
        if (prop == "TargetPosition.Y") { outVal = ScenePropertyValue(static_cast<double>(entity.navAgent3D->targetPosition.y)); return true; }
        if (prop == "TargetPosition.Z") { outVal = ScenePropertyValue(static_cast<double>(entity.navAgent3D->targetPosition.z)); return true; }
        if (prop == "MoveSpeed") { outVal = ScenePropertyValue(static_cast<double>(entity.navAgent3D->moveSpeed)); return true; }
        if (prop == "Acceleration") { outVal = ScenePropertyValue(static_cast<double>(entity.navAgent3D->acceleration)); return true; }
        if (prop == "StoppingDistance") { outVal = ScenePropertyValue(static_cast<double>(entity.navAgent3D->stoppingDistance)); return true; }
        if (prop == "AvoidanceRadius") { outVal = ScenePropertyValue(static_cast<double>(entity.navAgent3D->avoidanceRadius)); return true; }
        if (prop == "AutoRepath") { outVal = ScenePropertyValue(entity.navAgent3D->autoRepath); return true; }
        if (prop == "Enabled") { outVal = ScenePropertyValue(entity.navAgent3D->enabled); return true; }
        return false;
    }
    for (const auto& sc : entity.scripts) {
        if (sc.canonicalTypeName == comp) {
            const auto it = sc.properties.find(std::string(prop));
            if (it != sc.properties.end()) {
                outVal = it->second;
                return true;
            }
        }
    }
    return false;
}

bool SceneDocument::SetEntityProperty(
    EntityRecord& entity,
    std::string_view componentPropPath,
    const ScenePropertyValue& val) {
    const std::size_t slash = componentPropPath.find('/');
    if (slash == std::string_view::npos) return false;
    const std::string_view comp = componentPropPath.substr(0, slash);
    const std::string_view prop = componentPropPath.substr(slash + 1u);

    auto asFloat = [](const ScenePropertyValue& v, float& out) -> bool {
        if (const auto* d = std::get_if<double>(&v.data)) { out = static_cast<float>(*d); return true; }
        if (const auto* i = std::get_if<std::int64_t>(&v.data)) { out = static_cast<float>(*i); return true; }
        return false;
    };
    auto asInt = [](const ScenePropertyValue& v, int& out) -> bool {
        if (const auto* i = std::get_if<std::int64_t>(&v.data)) { out = static_cast<int>(*i); return true; }
        if (const auto* d = std::get_if<double>(&v.data)) { out = static_cast<int>(*d); return true; }
        return false;
    };

    if (comp == "Entity") {
        if (prop == "Name") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.name = *s; return true; }
        }
        if (prop == "UniqueName") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.uniqueName = *s; return true; }
        }
        if (prop == "Active") {
            if (const auto* b = std::get_if<bool>(&val.data)) { entity.active = *b; return true; }
        }
        if (prop == "Locked") {
            if (const auto* b = std::get_if<bool>(&val.data)) { entity.locked = *b; return true; }
        }
        return false;
    }
    auto asVec3 = [](const ScenePropertyValue& v, FloatVec3& out) -> bool {
        if (const auto* v3 = std::get_if<FloatVec3>(&v.data)) { out = *v3; return true; }
        if (const auto* s = std::get_if<std::string>(&v.data)) {
            const auto p = SplitCsv(*s);
            double x = 0.0, y = 0.0, z = 0.0;
            if (p.size() >= 3u && ParseDoubleSv(p[0], x) && ParseDoubleSv(p[1], y) && ParseDoubleSv(p[2], z)) {
                out = {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};
                return true;
            }
        }
        return false;
    };
    auto asEntityId = [](const ScenePropertyValue& v, std::uint64_t& out) -> bool {
        if (const auto* u64 = std::get_if<std::uint64_t>(&v.data)) { out = *u64; return true; }
        if (const auto* i64 = std::get_if<std::int64_t>(&v.data)) {
            out = static_cast<std::uint64_t>(std::max<std::int64_t>(0, *i64));
            return true;
        }
        if (const auto* d = std::get_if<double>(&v.data)) {
            out = static_cast<std::uint64_t>(std::max<std::int64_t>(0, static_cast<std::int64_t>(*d)));
            return true;
        }
        if (const auto* s = std::get_if<std::string>(&v.data)) {
            std::uint64_t parsed = 0u;
            if (ParseU64Sv(Trim(*s), parsed)) { out = parsed; return true; }
        }
        return false;
    };

    if (comp == "Transform") {
        float fv = 0.0f;
        FloatVec3 v3Out{};
        if (prop == "Position" && asVec3(val, v3Out)) { entity.localTransform.position = v3Out; return true; }
        if (prop == "Position.X" && asFloat(val, fv)) { entity.localTransform.position.x = fv; return true; }
        if (prop == "Position.Y" && asFloat(val, fv)) { entity.localTransform.position.y = fv; return true; }
        if (prop == "Position.Z" && asFloat(val, fv)) { entity.localTransform.position.z = fv; return true; }
        if (prop == "Rotation" && asVec3(val, v3Out)) { entity.localTransform.rotationEulerDeg = v3Out; return true; }
        if (prop == "Rotation.X" && asFloat(val, fv)) { entity.localTransform.rotationEulerDeg.x = fv; return true; }
        if (prop == "Rotation.Y" && asFloat(val, fv)) { entity.localTransform.rotationEulerDeg.y = fv; return true; }
        if (prop == "Rotation.Z" && asFloat(val, fv)) { entity.localTransform.rotationEulerDeg.z = fv; return true; }
        if (prop == "Scale" && asVec3(val, v3Out)) { entity.localTransform.scale = v3Out; return true; }
        if (prop == "Scale.X" && asFloat(val, fv)) { entity.localTransform.scale.x = fv; return true; }
        if (prop == "Scale.Y" && asFloat(val, fv)) { entity.localTransform.scale.y = fv; return true; }
        if (prop == "Scale.Z" && asFloat(val, fv)) { entity.localTransform.scale.z = fv; return true; }
        return false;
    }
    auto asVec2 = [](const ScenePropertyValue& v, FloatVec2& out) -> bool {
        if (const auto* v2 = std::get_if<FloatVec2>(&v.data)) { out = *v2; return true; }
        if (const auto* s = std::get_if<std::string>(&v.data)) {
            const auto p = SplitCsv(*s);
            double x = 0.0, y = 0.0;
            if (p.size() >= 2u && ParseDoubleSv(p[0], x) && ParseDoubleSv(p[1], y)) {
                out = {static_cast<float>(x), static_cast<float>(y)};
                return true;
            }
        }
        return false;
    };
    auto asVec4 = [](const ScenePropertyValue& v, FloatVec4& out) -> bool {
        if (const auto* s = std::get_if<std::string>(&v.data)) {
            const auto p = SplitCsv(*s);
            double x = 0.0, y = 0.0, z = 0.0, w = 0.0;
            if (p.size() >= 4u && ParseDoubleSv(p[0], x) && ParseDoubleSv(p[1], y) &&
                ParseDoubleSv(p[2], z) && ParseDoubleSv(p[3], w)) {
                out = {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z), static_cast<float>(w)};
                return true;
            }
        }
        return false;
    };
    auto asBool = [](const ScenePropertyValue& v, bool& out) -> bool {
        if (const auto* b = std::get_if<bool>(&v.data)) { out = *b; return true; }
        if (const auto* s = std::get_if<std::string>(&v.data)) {
            const std::string_view sv = Trim(*s);
            if (sv == "true" || sv == "1") { out = true; return true; }
            if (sv == "false" || sv == "0") { out = false; return true; }
        }
        return false;
    };

    if ((comp == "Camera" || comp == "CameraComponent") && entity.camera.has_value()) {
        float fv = 0.0f;
        int iv = 0;
        bool bv = false;
        FloatVec2 v2{};
        if (prop == "Projection") {
            if (asInt(val, iv)) { entity.camera->projection = static_cast<CameraProjectionKind>(iv); return true; }
            if (const auto* s = std::get_if<std::string>(&val.data)) {
                entity.camera->projection = (*s == "Orthographic2D" || *s == "1")
                    ? CameraProjectionKind::Orthographic2D
                    : CameraProjectionKind::Perspective3D;
                return true;
            }
        }
        if ((prop == "FovDegrees" || prop == "Fov" || prop == "FOV") && asFloat(val, fv)) { entity.camera->fovDegrees = std::clamp(fv, 10.0f, 150.0f); return true; }
        if (prop == "OrthoHalfHeight" && asFloat(val, fv)) { entity.camera->orthoHalfHeight = std::max(0.1f, fv); return true; }
        if ((prop == "NearPlane" || prop == "Near") && asFloat(val, fv)) { entity.camera->nearPlane = std::max(0.001f, fv); return true; }
        if ((prop == "FarPlane" || prop == "Far") && asFloat(val, fv)) { entity.camera->farPlane = std::max(1.0f, fv); return true; }
        if ((prop == "IsPrimary" || prop == "Primary") && asBool(val, bv)) { entity.camera->isPrimary = bv; return true; }
        if (prop == "PositionSmoothing" && asFloat(val, fv)) { entity.camera->positionSmoothingSpeed = std::max(0.0f, fv); return true; }
        if (prop == "DeadzoneExtents" && asVec2(val, v2)) { entity.camera->deadzoneHalfExtents = {std::max(0.0f, v2.x), std::max(0.0f, v2.y)}; return true; }
        if (prop == "DeadzoneExtents.X" && asFloat(val, fv)) { entity.camera->deadzoneHalfExtents.x = std::max(0.0f, fv); return true; }
        if (prop == "DeadzoneExtents.Y" && asFloat(val, fv)) { entity.camera->deadzoneHalfExtents.y = std::max(0.0f, fv); return true; }
        if (prop == "UseWorldLimits" && asBool(val, bv)) { entity.camera->useWorldLimits = bv; return true; }
        if (prop == "LimitMin" && asVec2(val, v2)) { entity.camera->limitMin = v2; return true; }
        if (prop == "LimitMin.X" && asFloat(val, fv)) { entity.camera->limitMin.x = fv; return true; }
        if (prop == "LimitMin.Y" && asFloat(val, fv)) { entity.camera->limitMin.y = fv; return true; }
        if (prop == "LimitMax" && asVec2(val, v2)) { entity.camera->limitMax = v2; return true; }
        if (prop == "LimitMax.X" && asFloat(val, fv)) { entity.camera->limitMax.x = fv; return true; }
        if (prop == "LimitMax.Y" && asFloat(val, fv)) { entity.camera->limitMax.y = fv; return true; }
        if (prop == "Trauma" && asFloat(val, fv)) { entity.camera->trauma = std::clamp(fv, 0.0f, 1.0f); return true; }
        std::uint64_t refId = 0u;
        FloatVec3 v3{};
        if (prop == "FollowTargetId" && asEntityId(val, refId)) { entity.camera->followTargetId = refId; return true; }
        if (prop == "ArmLength" && asFloat(val, fv)) { entity.camera->armLength = std::clamp(fv, 0.0f, 500.0f); return true; }
        if (prop == "SocketOffset" && asVec3(val, v3)) { entity.camera->socketOffset = v3; return true; }
        if (prop == "SocketOffset.X" && asFloat(val, fv)) { entity.camera->socketOffset.x = fv; return true; }
        if (prop == "SocketOffset.Y" && asFloat(val, fv)) { entity.camera->socketOffset.y = fv; return true; }
        if (prop == "SocketOffset.Z" && asFloat(val, fv)) { entity.camera->socketOffset.z = fv; return true; }
        if (prop == "SpringCollision" && asBool(val, bv)) { entity.camera->springCollision = bv; return true; }
        return false;
    }
    auto asColor = [](const ScenePropertyValue& v, FloatColor& out) -> bool {
        if (const auto* c = std::get_if<FloatColor>(&v.data)) { out = *c; return true; }
        if (const auto* s = std::get_if<std::string>(&v.data)) {
            std::string_view sv = Trim(*s);
            if (!sv.empty() && sv.front() == '#' && (sv.size() == 7u || sv.size() == 9u)) {
                auto hexByte = [](std::string_view two, float& ch) -> bool {
                    unsigned int byteVal = 0;
                    const auto res = std::from_chars(two.data(), two.data() + 2u, byteVal, 16);
                    if (res.ec != std::errc{}) return false;
                    ch = static_cast<float>(byteVal) / 255.0f;
                    return true;
                };
                if (sv.size() == 7u) {
                    float r = 1.0f, g = 1.0f, b = 1.0f;
                    if (hexByte(sv.substr(1, 2), r) && hexByte(sv.substr(3, 2), g) && hexByte(sv.substr(5, 2), b)) {
                        out = {r, g, b, 1.0f};
                        return true;
                    }
                } else {
                    float a = 1.0f, r = 1.0f, g = 1.0f, b = 1.0f;
                    if (hexByte(sv.substr(1, 2), a) && hexByte(sv.substr(3, 2), r) &&
                        hexByte(sv.substr(5, 2), g) && hexByte(sv.substr(7, 2), b)) {
                        out = {r, g, b, a};
                        return true;
                    }
                }
            }
            return ParseColorCsv(sv, out);
        }
        return false;
    };
    auto asMask32 = [](const ScenePropertyValue& v, std::uint32_t& out) -> bool {
        if (const auto* i = std::get_if<std::int64_t>(&v.data)) {
            out = static_cast<std::uint32_t>(static_cast<std::int32_t>(*i));
            return true;
        }
        if (const auto* d = std::get_if<double>(&v.data)) {
            out = static_cast<std::uint32_t>(static_cast<std::int64_t>(*d));
            return true;
        }
        if (const auto* s = std::get_if<std::string>(&v.data)) {
            std::uint64_t u = 0u;
            if (ParseU64Sv(Trim(*s), u)) {
                out = static_cast<std::uint32_t>(u);
                return true;
            }
        }
        return false;
    };

    if (comp == "MeshRenderer3D" && entity.mesh3D.has_value()) {
        float fv = 0.0f;
        int iv = 0;
        FloatColor cv{};
        if (prop == "Primitive" && asInt(val, iv)) { entity.mesh3D->primitive = static_cast<MeshPrimitiveKind>(iv); return true; }
        if (prop == "MeshPath") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.mesh3D->meshPath = *s; return true; }
        }
        if (prop == "MaterialPath") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.mesh3D->materialPath = *s; return true; }
        }
        if (prop == "Metallic" && asFloat(val, fv)) { entity.mesh3D->metallic = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "Roughness" && asFloat(val, fv)) { entity.mesh3D->roughness = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "Albedo" && asColor(val, cv)) {
            entity.mesh3D->albedo = {
                std::clamp(cv.r, 0.0f, 1.0f), std::clamp(cv.g, 0.0f, 1.0f),
                std::clamp(cv.b, 0.0f, 1.0f), std::clamp(cv.a, 0.0f, 1.0f)};
            return true;
        }
        if (prop == "ColorR" && asFloat(val, fv)) { entity.mesh3D->albedo.r = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "ColorG" && asFloat(val, fv)) { entity.mesh3D->albedo.g = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "ColorB" && asFloat(val, fv)) { entity.mesh3D->albedo.b = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "ColorA" && asFloat(val, fv)) { entity.mesh3D->albedo.a = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "Unlit") {
            if (const auto* b = std::get_if<bool>(&val.data)) { entity.mesh3D->unlit = *b; return true; }
        }
        if (prop == "StylizedToon") {
            if (const auto* b = std::get_if<bool>(&val.data)) { entity.mesh3D->stylizedToon = *b; return true; }
        }
        if (prop == "ToonSteps" && asFloat(val, fv)) { entity.mesh3D->toonSteps = std::clamp(fv, 2.0f, 8.0f); return true; }
        if (prop == "RimStrength" && asFloat(val, fv)) { entity.mesh3D->rimStrength = std::clamp(fv, 0.0f, 4.0f); return true; }
        return false;
    }
    if ((comp == "Sprite2D" || comp == "SpriteRenderer2D") && entity.sprite2D.has_value()) {
        float fv = 0.0f;
        bool bv = false;
        FloatVec2 v2{};
        FloatVec4 v4{};
        FloatColor cv{};
        if (prop == "TexturePath") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.sprite2D->texturePath = *s; return true; }
        }
        if (prop == "NormalMapPath") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.sprite2D->normalMapPath = *s; return true; }
        }
        if (prop == "EmissiveMapPath") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.sprite2D->emissiveMapPath = *s; return true; }
        }
        if (prop == "SliceName") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.sprite2D->sliceName = *s; return true; }
        }
        if (prop == "Size" && asVec2(val, v2)) {
            entity.sprite2D->size = {std::max(0.05f, v2.x), std::max(0.05f, v2.y)};
            return true;
        }
        if ((prop == "SizeX" || prop == "Size.X") && asFloat(val, fv)) { entity.sprite2D->size.x = std::max(0.05f, fv); return true; }
        if ((prop == "SizeY" || prop == "Size.Y") && asFloat(val, fv)) { entity.sprite2D->size.y = std::max(0.05f, fv); return true; }
        if (prop == "SortingOrder") {
            if (const auto* iv = std::get_if<std::int64_t>(&val.data)) { entity.sprite2D->sortingOrder = static_cast<int>(*iv); return true; }
            int tmpI = 0;
            if (asInt(val, tmpI)) { entity.sprite2D->sortingOrder = tmpI; return true; }
        }
        if (prop == "Pivot" && asVec2(val, v2)) { entity.sprite2D->pivot = v2; return true; }
        if (prop == "Pivot.X" && asFloat(val, fv)) { entity.sprite2D->pivot.x = fv; return true; }
        if (prop == "Pivot.Y" && asFloat(val, fv)) { entity.sprite2D->pivot.y = fv; return true; }
        if (prop == "UvRect" && asVec4(val, v4)) { entity.sprite2D->uvRect = v4; return true; }
        if (prop == "NineSliceBorders" && asVec4(val, v4)) {
            entity.sprite2D->nineSliceBorders = {
                std::max(0.0f, v4.x), std::max(0.0f, v4.y), std::max(0.0f, v4.z), std::max(0.0f, v4.w)};
            return true;
        }
        if (prop == "FlipX" && asBool(val, bv)) { entity.sprite2D->flipX = bv; return true; }
        if (prop == "FlipY" && asBool(val, bv)) { entity.sprite2D->flipY = bv; return true; }
        if (prop == "YSort" && asBool(val, bv)) { entity.sprite2D->ySortEnabled = bv; return true; }
        if (prop == "PixelSnap" && asBool(val, bv)) { entity.sprite2D->pixelSnap = bv; return true; }
        if (prop == "BillboardMode") {
            int bm = 0;
            if (asInt(val, bm)) { entity.sprite2D->billboardMode = std::clamp(bm, 0, 2); return true; }
            if (const auto* s = std::get_if<std::string>(&val.data)) {
                if (*s == "YAxisBillboard") entity.sprite2D->billboardMode = 1;
                else if (*s == "CameraBillboard") entity.sprite2D->billboardMode = 2;
                else entity.sprite2D->billboardMode = 0;
                return true;
            }
        }
        if (prop == "Color" && asColor(val, cv)) {
            entity.sprite2D->color = {
                std::clamp(cv.r, 0.0f, 1.0f), std::clamp(cv.g, 0.0f, 1.0f),
                std::clamp(cv.b, 0.0f, 1.0f), std::clamp(cv.a, 0.0f, 1.0f)};
            return true;
        }
        if (prop == "ColorR" && asFloat(val, fv)) { entity.sprite2D->color.r = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "ColorG" && asFloat(val, fv)) { entity.sprite2D->color.g = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "ColorB" && asFloat(val, fv)) { entity.sprite2D->color.b = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "ColorA" && asFloat(val, fv)) { entity.sprite2D->color.a = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "MaskTint" && asColor(val, cv)) {
            entity.sprite2D->maskTint = {
                std::clamp(cv.r, 0.0f, 2.0f), std::clamp(cv.g, 0.0f, 2.0f),
                std::clamp(cv.b, 0.0f, 2.0f), std::clamp(cv.a, 0.0f, 1.0f)};
            return true;
        }
        if (prop == "MaskTintR" && asFloat(val, fv)) { entity.sprite2D->maskTint.r = std::clamp(fv, 0.0f, 2.0f); return true; }
        if (prop == "MaskTintG" && asFloat(val, fv)) { entity.sprite2D->maskTint.g = std::clamp(fv, 0.0f, 2.0f); return true; }
        if (prop == "MaskTintB" && asFloat(val, fv)) { entity.sprite2D->maskTint.b = std::clamp(fv, 0.0f, 2.0f); return true; }
        if (prop == "MaskTintA" && asFloat(val, fv)) { entity.sprite2D->maskTint.a = std::clamp(fv, 0.0f, 1.0f); return true; }
        return false;
    }
    if ((comp == "AnimatedSprite2D" || comp == "AnimationSprite2D") && entity.animatedSprite2D.has_value()) {
        float fv = 0.0f;
        int iv = 0;
        bool bv = false;
        FloatVec2 v2{};
        FloatColor cv{};
        auto& as = *entity.animatedSprite2D;
        if (prop == "AtlasPath") { if (const auto* s = std::get_if<std::string>(&val.data)) { as.atlasPath = *s; return true; } }
        if (prop == "Animation") { if (const auto* s = std::get_if<std::string>(&val.data)) { as.animation = *s; return true; } }
        if (prop == "Frame" && asInt(val, iv)) { as.frame = std::max(0, iv); return true; }
        if (prop == "Playing" && asBool(val, bv)) { as.playing = bv; return true; }
        if (prop == "SpeedScale" && asFloat(val, fv)) { as.speedScale = std::clamp(fv, 0.0f, 16.0f); return true; }
        if (prop == "Color" && asColor(val, cv)) { as.color = cv; return true; }
        if (prop == "Size" && asVec2(val, v2)) { as.size = {std::max(0.05f, v2.x), std::max(0.05f, v2.y)}; return true; }
        if (prop == "Pivot" && asVec2(val, v2)) { as.pivot = v2; return true; }
        if (prop == "Offset" && asVec2(val, v2)) { as.offset = v2; return true; }
        if ((prop == "FlipH" || prop == "FlipX") && asBool(val, bv)) { as.flipH = bv; return true; }
        if ((prop == "FlipV" || prop == "FlipY") && asBool(val, bv)) { as.flipV = bv; return true; }
        if (prop == "YSort" && asBool(val, bv)) { as.ySortEnabled = bv; return true; }
        if (prop == "PixelSnap" && asBool(val, bv)) { as.pixelSnap = bv; return true; }
        if (prop == "SortingOrder" && asInt(val, iv)) { as.sortingOrder = iv; return true; }
        if (prop == "SpriteFramesSpec") { if (const auto* s = std::get_if<std::string>(&val.data)) { as.spriteFramesSpec = *s; return true; } }
        return false;
    }
    if (comp == "AnimationPlayer" && entity.animationPlayer.has_value()) {
        float fv = 0.0f;
        bool bv = false;
        auto& ap = *entity.animationPlayer;
        if (prop == "AssignedAnimation") { if (const auto* s = std::get_if<std::string>(&val.data)) { ap.assignedAnimation = *s; return true; } }
        if (prop == "Autoplay") { if (const auto* s = std::get_if<std::string>(&val.data)) { ap.autoplay = *s; return true; } }
        if (prop == "Playing" && asBool(val, bv)) { ap.playing = bv; return true; }
        if (prop == "SpeedScale" && asFloat(val, fv)) { ap.speedScale = std::clamp(fv, 0.0f, 16.0f); return true; }
        if (prop == "CurrentTime" && asFloat(val, fv)) { ap.currentTimeSec = std::max(0.0f, fv); return true; }
        if (prop == "RootNodePath") { if (const auto* s = std::get_if<std::string>(&val.data)) { ap.rootNodePath = *s; return true; } }
        if (prop == "AnimationsSpec") { if (const auto* s = std::get_if<std::string>(&val.data)) { ap.animationsSpec = *s; return true; } }
        return false;
    }
    if (comp == "AnimationTree" && entity.animationTree.has_value()) {
        int iv = 0;
        bool bv = false;
        auto& at = *entity.animationTree;
        if (prop == "AnimPlayerPath") { if (const auto* s = std::get_if<std::string>(&val.data)) { at.animPlayerPath = *s; return true; } }
        if (prop == "Active" && asBool(val, bv)) { at.active = bv; return true; }
        if (prop == "AdvanceMode") {
            if (asInt(val, iv)) { at.advanceMode = std::clamp(iv, 0, 2); return true; }
            if (const auto* s = std::get_if<std::string>(&val.data)) {
                if (*s == "Physics") at.advanceMode = 1;
                else if (*s == "Manual") at.advanceMode = 2;
                else at.advanceMode = 0;
                return true;
            }
        }
        if (prop == "InitialState") { if (const auto* s = std::get_if<std::string>(&val.data)) { at.initialState = *s; return true; } }
        if (prop == "TreeSpec") { if (const auto* s = std::get_if<std::string>(&val.data)) { at.treeSpec = *s; return true; } }
        return false;
    }
    if (comp == "Tilemap2D" && entity.tilemap2D.has_value()) {
        float fv = 0.0f;
        int iv = 0;
        bool bv = false;
        std::uint32_t mask = 0u;
        FloatColor cv{};
        if ((prop == "Width" || prop == "Columns") && asInt(val, iv)) {
            entity.tilemap2D->width = std::clamp(iv, 1, 256);
            const std::size_t nCells = static_cast<std::size_t>(entity.tilemap2D->width * entity.tilemap2D->height);
            entity.tilemap2D->cells.resize(nCells, 0);
            for (auto& l : entity.tilemap2D->layers) l.cells.resize(nCells, 0);
            return true;
        }
        if ((prop == "Height" || prop == "Rows") && asInt(val, iv)) {
            entity.tilemap2D->height = std::clamp(iv, 1, 256);
            const std::size_t nCells = static_cast<std::size_t>(entity.tilemap2D->width * entity.tilemap2D->height);
            entity.tilemap2D->cells.resize(nCells, 0);
            for (auto& l : entity.tilemap2D->layers) l.cells.resize(nCells, 0);
            return true;
        }
        if ((prop == "TileSize" || prop == "CellSize") && asFloat(val, fv)) { entity.tilemap2D->tileSize = std::clamp(fv, 0.1f, 32.0f); return true; }
        if (prop == "TilesetPath") {
            if (const auto* s = std::get_if<std::string>(&val.data)) {
                entity.tilemap2D->tilesetPath = *s;
                return true;
            }
            return false;
        }
        if (prop == "TilesetCols" && asInt(val, iv)) { entity.tilemap2D->tilesetCols = std::clamp(iv, 1, 64); return true; }
        if (prop == "TilesetRows" && asInt(val, iv)) { entity.tilemap2D->tilesetRows = std::clamp(iv, 1, 64); return true; }
        if (prop == "ActiveLayer" && asInt(val, iv)) {
            const int clamped = std::clamp(iv, 0, 15);
            entity.tilemap2D->EnsureLayerCount(clamped + 1);
            entity.tilemap2D->activeLayerIndex = clamped;
            return true;
        }
        if (prop == "Color" && asColor(val, cv)) {
            entity.tilemap2D->tileColor = {
                std::clamp(cv.r, 0.0f, 1.0f), std::clamp(cv.g, 0.0f, 1.0f),
                std::clamp(cv.b, 0.0f, 1.0f), std::clamp(cv.a, 0.0f, 1.0f)};
            return true;
        }
        if (prop == "ColorR" && asFloat(val, fv)) { entity.tilemap2D->tileColor.r = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "ColorG" && asFloat(val, fv)) { entity.tilemap2D->tileColor.g = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "ColorB" && asFloat(val, fv)) { entity.tilemap2D->tileColor.b = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "ColorA" && asFloat(val, fv)) { entity.tilemap2D->tileColor.a = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "AutoTile" && asBool(val, bv)) { entity.tilemap2D->autoTileEnabled = bv; return true; }
        if (prop == "CollisionEnabled" && asBool(val, bv)) { entity.tilemap2D->collisionEnabled = bv; return true; }
        if (prop == "OneWayPlatform" && asBool(val, bv)) { entity.tilemap2D->oneWayPlatform = bv; return true; }
        if (prop == "CollisionLayer" && asMask32(val, mask)) { entity.tilemap2D->collisionLayer = mask; return true; }
        if (prop == "Cells" || prop == "cells") {
            if (const auto* s = std::get_if<std::string>(&val.data)) {
                std::vector<int> decoded;
                if (s->rfind("rle64:", 0) == 0) {
                    if (ecs::BlobChunkCodec::DecodeIntGridRleBase64(*s, decoded)) {
                        entity.tilemap2D->cells = decoded;
                        if (!entity.tilemap2D->layers.empty()) entity.tilemap2D->layers[0].cells = decoded;
                        return true;
                    }
                } else {
                    for (std::string_view cellSv : SplitCsv(*s)) {
                        std::int64_t cInt = 0;
                        if (ParseI64Sv(cellSv, cInt)) decoded.push_back(static_cast<int>(cInt));
                    }
                    entity.tilemap2D->cells = decoded;
                    if (!entity.tilemap2D->layers.empty()) entity.tilemap2D->layers[0].cells = decoded;
                    return true;
                }
            }
        }
        return false;
    }
    if (comp == "TilemapGrid" && entity.tilemapGrid.has_value()) {
        float fv = 0.0f;
        int iv = 0;
        bool bv = false;
        if ((prop == "Width" || prop == "Columns") && asInt(val, iv)) { entity.tilemapGrid->width = std::clamp(iv, 0, 4096); return true; }
        if ((prop == "Height" || prop == "Rows") && asInt(val, iv)) { entity.tilemapGrid->height = std::clamp(iv, 0, 4096); return true; }
        if ((prop == "TileSize" || prop == "CellSize") && asFloat(val, fv)) { entity.tilemapGrid->tileSize = std::clamp(fv, 0.05f, 64.0f); return true; }
        if (prop == "CellSizeX" && asFloat(val, fv)) { entity.tilemapGrid->cellSizeX = std::clamp(fv, 0.0f, 64.0f); return true; }
        if (prop == "CellSizeY" && asFloat(val, fv)) { entity.tilemapGrid->cellSizeY = std::clamp(fv, 0.0f, 64.0f); return true; }
        if (prop == "GridShape") {
            if (const auto* s = std::get_if<std::string>(&val.data)) {
                entity.tilemapGrid->gridShape = ParseTileGridShapeStr(*s);
                return true;
            }
            if (asInt(val, iv)) {
                entity.tilemapGrid->gridShape = std::clamp(iv, 0, 4);
                return true;
            }
            return false;
        }
        if (prop == "YSort" && asBool(val, bv)) { entity.tilemapGrid->ySortEnabled = bv; return true; }
        if (prop == "TileSetPath") {
            if (const auto* s = std::get_if<std::string>(&val.data)) {
                entity.tilemapGrid->tileSetPath = *s;
                return true;
            }
            return false;
        }
        if (prop == "TilesetPath") {
            if (const auto* s = std::get_if<std::string>(&val.data)) {
                entity.tilemapGrid->tilesetPath = *s;
                return true;
            }
            return false;
        }
        if (prop == "TilesetCols" && asInt(val, iv)) { entity.tilemapGrid->tilesetCols = std::clamp(iv, 1, 128); return true; }
        if (prop == "TilesetRows" && asInt(val, iv)) { entity.tilemapGrid->tilesetRows = std::clamp(iv, 1, 128); return true; }
        return false;
    }
    if (comp == "TilemapLayer" && entity.tilemapLayer.has_value()) {
        float fv = 0.0f;
        int iv = 0;
        bool bv = false;
        std::uint32_t mask = 0u;
        FloatColor cv{};
        if (prop == "LayerKind") {
            if (const auto* s = std::get_if<std::string>(&val.data)) {
                entity.tilemapLayer->layerKind = ParseTilemapLayerKindStr(*s);
                return true;
            }
            if (asInt(val, iv)) {
                entity.tilemapLayer->layerKind = std::clamp(iv, 0, 5);
                return true;
            }
            return false;
        }
        if (prop == "LayerMode") {
            if (const auto* s = std::get_if<std::string>(&val.data)) {
                entity.tilemapLayer->layerMode = ParseTileLayerModeStr(*s);
                return true;
            }
            if (asInt(val, iv)) {
                entity.tilemapLayer->layerMode = std::clamp(iv, 0, 2);
                return true;
            }
            return false;
        }
        if (prop == "SortingOrder" && asInt(val, iv)) { entity.tilemapLayer->sortingOrder = std::clamp(iv, -1000, 1000); return true; }
        if (prop == "TileSetPath") {
            if (const auto* s = std::get_if<std::string>(&val.data)) {
                entity.tilemapLayer->tileSetPath = *s;
                return true;
            }
            return false;
        }
        if (prop == "TilesetPath") {
            if (const auto* s = std::get_if<std::string>(&val.data)) {
                entity.tilemapLayer->tilesetPath = *s;
                return true;
            }
            return false;
        }
        if (prop == "TilesetCols" && asInt(val, iv)) { entity.tilemapLayer->tilesetCols = std::clamp(iv, 0, 128); return true; }
        if (prop == "TilesetRows" && asInt(val, iv)) { entity.tilemapLayer->tilesetRows = std::clamp(iv, 0, 128); return true; }
        if ((prop == "Width" || prop == "Columns") && asInt(val, iv)) { entity.tilemapLayer->width = std::clamp(iv, 0, 4096); return true; }
        if ((prop == "Height" || prop == "Rows") && asInt(val, iv)) { entity.tilemapLayer->height = std::clamp(iv, 0, 4096); return true; }
        if ((prop == "TileSize" || prop == "CellSize") && asFloat(val, fv)) { entity.tilemapLayer->tileSize = std::clamp(fv, 0.0f, 64.0f); return true; }
        if (prop == "ElevationStepY" && asFloat(val, fv)) { entity.tilemapLayer->elevationStepY = std::clamp(fv, 0.0f, 16.0f); return true; }
        if (prop == "YSort" && asBool(val, bv)) { entity.tilemapLayer->ySortEnabled = bv; return true; }
        if (prop == "TerrainSetId" && asInt(val, iv)) { entity.tilemapLayer->terrainSetId = std::clamp(iv, 0, 256); return true; }
        if (prop == "Color" && asColor(val, cv)) {
            entity.tilemapLayer->tileColor = {
                std::clamp(cv.r, 0.0f, 1.0f), std::clamp(cv.g, 0.0f, 1.0f),
                std::clamp(cv.b, 0.0f, 1.0f), std::clamp(cv.a, 0.0f, 1.0f)};
            return true;
        }
        if (prop == "ColorR" && asFloat(val, fv)) { entity.tilemapLayer->tileColor.r = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "ColorG" && asFloat(val, fv)) { entity.tilemapLayer->tileColor.g = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "ColorB" && asFloat(val, fv)) { entity.tilemapLayer->tileColor.b = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "ColorA" && asFloat(val, fv)) { entity.tilemapLayer->tileColor.a = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "AutoTile" && asBool(val, bv)) { entity.tilemapLayer->autoTileEnabled = bv; return true; }
        if (prop == "CollisionEnabled" && asBool(val, bv)) { entity.tilemapLayer->collisionEnabled = bv; return true; }
        if (prop == "OneWayPlatform" && asBool(val, bv)) { entity.tilemapLayer->oneWayPlatform = bv; return true; }
        if (prop == "CollisionLayer" && asMask32(val, mask)) { entity.tilemapLayer->collisionLayer = mask; return true; }
        if (prop.rfind("Chunk.", 0) == 0) {
            if (const auto* s = std::get_if<std::string>(&val.data)) {
                const std::string_view sv = *s;
                const std::size_t p1 = sv.find('|');
                if (p1 != std::string_view::npos) {
                    const std::string_view coordSv = sv.substr(0u, p1);
                    const std::size_t cm = coordSv.find(',');
                    if (cm != std::string_view::npos) {
                        std::int64_t cx64 = 0, cy64 = 0;
                        if (ParseI64Sv(coordSv.substr(0u, cm), cx64) && ParseI64Sv(coordSv.substr(cm + 1u), cy64)) {
                            const int cx = static_cast<int>(cx64);
                            const int cy = static_cast<int>(cy64);
                            const std::size_t p2 = sv.find('|', p1 + 1u);
                            const std::string_view idsBlob = (p2 == std::string_view::npos) ? sv.substr(p1 + 1u) : sv.substr(p1 + 1u, p2 - (p1 + 1u));
                            const std::string_view flgBlob = (p2 == std::string_view::npos) ? std::string_view{} : sv.substr(p2 + 1u);
                            std::vector<int> ids;
                            if (ecs::BlobChunkCodec::DecodeIntGridRleBase64(idsBlob, ids)) {
                                TileChunk16 ch{};
                                ch.cx = cx;
                                ch.cy = cy;
                                for (std::size_t i = 0u; i < ids.size() && i < TileChunk16::kCellCount; ++i) ch.tileIds[i] = ids[i];
                                if (!flgBlob.empty()) {
                                    std::vector<int> flgs;
                                    if (ecs::BlobChunkCodec::DecodeIntGridRleBase64(flgBlob, flgs)) {
                                        for (std::size_t i = 0u; i < flgs.size() && i < TileChunk16::kCellCount; ++i) ch.flags[i] = static_cast<std::uint32_t>(flgs[i]);
                                    }
                                }
                                if (ch.IsEmpty()) entity.tilemapLayer->chunks.erase(TilemapLayerComponent::PackChunkKey(cx, cy));
                                else entity.tilemapLayer->chunks[TilemapLayerComponent::PackChunkKey(cx, cy)] = std::move(ch);
                                return true;
                            }
                        }
                    }
                }
            }
            return false;
        }
        if (prop.rfind("NavPoly.", 0) == 0) {
            const std::string_view keyRest = prop.substr(8u);
            const std::size_t dotPos = keyRest.find('.');
            int ptx = 0, pty = 0;
            bool parsedKeyCoords = false;
            if (dotPos != std::string_view::npos) {
                std::int64_t x64 = 0, y64 = 0;
                if (ParseI64Sv(keyRest.substr(0u, dotPos), x64) && ParseI64Sv(keyRest.substr(dotPos + 1u), y64)) {
                    ptx = static_cast<int>(x64);
                    pty = static_cast<int>(y64);
                    parsedKeyCoords = true;
                }
            }
            if (const auto* s = std::get_if<std::string>(&val.data)) {
                const std::string_view sv = Trim(*s);
                if (sv.empty()) {
                    if (parsedKeyCoords) {
                        entity.tilemapLayer->ClearCellNavPolygon(ptx, pty);
                        return true;
                    }
                    return false;
                }
                const std::size_t p1 = sv.find('|');
                const std::size_t p2 = (p1 != std::string_view::npos) ? sv.find('|', p1 + 1u) : std::string_view::npos;
                if (p1 != std::string_view::npos && p2 != std::string_view::npos) {
                    const std::string_view coordSv = sv.substr(0u, p1);
                    const std::size_t cm = coordSv.find(',');
                    if (cm != std::string_view::npos) {
                        std::int64_t x64 = 0, y64 = 0;
                        if (ParseI64Sv(coordSv.substr(0u, cm), x64) && ParseI64Sv(coordSv.substr(cm + 1u), y64)) {
                            ptx = static_cast<int>(x64);
                            pty = static_cast<int>(y64);
                            parsedKeyCoords = true;
                        }
                    }
                    if (parsedKeyCoords) {
                        const std::string_view modeSv = Trim(sv.substr(p1 + 1u, p2 - (p1 + 1u)));
                        const bool invert = (modeSv == "block" || modeSv == "1");
                        const auto ptsTok = SplitCsv(sv.substr(p2 + 1u));
                        std::vector<float> verts;
                        verts.reserve(ptsTok.size());
                        for (std::string_view t : ptsTok) {
                            double dv = 0.0;
                            if (ParseDoubleSv(t, dv)) verts.push_back(std::clamp(static_cast<float>(dv), 0.0f, 1.0f));
                        }
                        if (verts.size() >= 6u && (verts.size() % 2u) == 0u) {
                            entity.tilemapLayer->SetCellNavPolygon(ptx, pty, invert, std::move(verts));
                            return true;
                        }
                    }
                }
            }
            return false;
        }
        if (prop == "Cells" || prop == "cells") {
            if (const auto* s = std::get_if<std::string>(&val.data)) {
                std::vector<int> decoded;
                if (s->rfind("rle64:", 0) == 0) {
                    if (ecs::BlobChunkCodec::DecodeIntGridRleBase64(*s, decoded)) {
                        entity.tilemapLayer->cells = std::move(decoded);
                        return true;
                    }
                } else {
                    for (std::string_view cellSv : SplitCsv(*s)) {
                        std::int64_t cInt = 0;
                        if (ParseI64Sv(cellSv, cInt)) decoded.push_back(static_cast<int>(cInt));
                    }
                    entity.tilemapLayer->cells = std::move(decoded);
                    return true;
                }
            }
        }
        return false;
    }
    if (comp == "DirectionalLight3D" && entity.dirLight3D.has_value()) {
        float fv = 0.0f;
        FloatColor cv{};
        if (prop == "Color" && asColor(val, cv)) {
            entity.dirLight3D->color = {
                std::clamp(cv.r, 0.0f, 1.0f), std::clamp(cv.g, 0.0f, 1.0f),
                std::clamp(cv.b, 0.0f, 1.0f), std::clamp(cv.a, 0.0f, 1.0f)};
            return true;
        }
        if (prop == "ColorR" && asFloat(val, fv)) { entity.dirLight3D->color.r = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "ColorG" && asFloat(val, fv)) { entity.dirLight3D->color.g = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "ColorB" && asFloat(val, fv)) { entity.dirLight3D->color.b = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "ColorA" && asFloat(val, fv)) { entity.dirLight3D->color.a = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "Intensity" && asFloat(val, fv)) { entity.dirLight3D->intensity = std::max(0.0f, fv); return true; }
        if (prop == "CastShadows") {
            if (const auto* b = std::get_if<bool>(&val.data)) { entity.dirLight3D->castShadows = *b; return true; }
        }
        int iv = 0;
        if (prop == "CsmCascades" && asInt(val, iv)) { entity.dirLight3D->csmCascades = std::clamp(iv, 1, 2); return true; }
        if (prop == "ShadowOrthoExtent" && asFloat(val, fv)) { entity.dirLight3D->shadowOrthoExtent = std::clamp(fv, 2.0f, 500.0f); return true; }
        return false;
    }
    if (comp == "PointLight3D" && entity.pointLight3D.has_value()) {
        float fv = 0.0f;
        FloatColor cv{};
        if (prop == "Color" && asColor(val, cv)) {
            entity.pointLight3D->color = {
                std::clamp(cv.r, 0.0f, 1.0f), std::clamp(cv.g, 0.0f, 1.0f),
                std::clamp(cv.b, 0.0f, 1.0f), std::clamp(cv.a, 0.0f, 1.0f)};
            return true;
        }
        if (prop == "ColorR" && asFloat(val, fv)) { entity.pointLight3D->color.r = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "ColorG" && asFloat(val, fv)) { entity.pointLight3D->color.g = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "ColorB" && asFloat(val, fv)) { entity.pointLight3D->color.b = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "ColorA" && asFloat(val, fv)) { entity.pointLight3D->color.a = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "Intensity" && asFloat(val, fv)) { entity.pointLight3D->intensity = std::max(0.0f, fv); return true; }
        if (prop == "Range" && asFloat(val, fv)) { entity.pointLight3D->range = std::max(0.1f, fv); return true; }
        bool bv = false;
        if (prop == "CastShadows" && asBool(val, bv)) { entity.pointLight3D->castShadows = bv; return true; }
        return false;
    }
    if (comp == "SpotLight3D" && entity.spotLight3D.has_value()) {
        float fv = 0.0f;
        FloatColor cv{};
        if (prop == "Color" && asColor(val, cv)) {
            entity.spotLight3D->color = {
                std::clamp(cv.r, 0.0f, 1.0f), std::clamp(cv.g, 0.0f, 1.0f),
                std::clamp(cv.b, 0.0f, 1.0f), std::clamp(cv.a, 0.0f, 1.0f)};
            return true;
        }
        if (prop == "ColorR" && asFloat(val, fv)) { entity.spotLight3D->color.r = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "ColorG" && asFloat(val, fv)) { entity.spotLight3D->color.g = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "ColorB" && asFloat(val, fv)) { entity.spotLight3D->color.b = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "ColorA" && asFloat(val, fv)) { entity.spotLight3D->color.a = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "Intensity" && asFloat(val, fv)) { entity.spotLight3D->intensity = std::max(0.0f, fv); return true; }
        if (prop == "Range" && asFloat(val, fv)) { entity.spotLight3D->range = std::max(0.1f, fv); return true; }
        if (prop == "InnerConeDeg" && asFloat(val, fv)) { entity.spotLight3D->innerConeDeg = std::clamp(fv, 1.0f, 89.0f); return true; }
        if (prop == "OuterConeDeg" && asFloat(val, fv)) { entity.spotLight3D->outerConeDeg = std::clamp(fv, 1.0f, 89.5f); return true; }
        return false;
    }
    if (comp == "WorldEnvironment" && entity.worldEnvironment.has_value()) {
        float fv = 0.0f;
        FloatColor cv{};
        if (prop == "SkyTop" && asColor(val, cv)) {
            entity.worldEnvironment->skyTop = {std::clamp(cv.r, 0.0f, 1.0f), std::clamp(cv.g, 0.0f, 1.0f), std::clamp(cv.b, 0.0f, 1.0f), std::clamp(cv.a, 0.0f, 1.0f)};
            return true;
        }
        if (prop == "SkyTopR" && asFloat(val, fv)) { entity.worldEnvironment->skyTop.r = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "SkyTopG" && asFloat(val, fv)) { entity.worldEnvironment->skyTop.g = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "SkyTopB" && asFloat(val, fv)) { entity.worldEnvironment->skyTop.b = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "SkyHorizon" && asColor(val, cv)) {
            entity.worldEnvironment->skyHorizon = {std::clamp(cv.r, 0.0f, 1.0f), std::clamp(cv.g, 0.0f, 1.0f), std::clamp(cv.b, 0.0f, 1.0f), std::clamp(cv.a, 0.0f, 1.0f)};
            return true;
        }
        if (prop == "SkyHorizonR" && asFloat(val, fv)) { entity.worldEnvironment->skyHorizon.r = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "SkyHorizonG" && asFloat(val, fv)) { entity.worldEnvironment->skyHorizon.g = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "SkyHorizonB" && asFloat(val, fv)) { entity.worldEnvironment->skyHorizon.b = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "GroundColor" && asColor(val, cv)) {
            entity.worldEnvironment->groundColor = {std::clamp(cv.r, 0.0f, 1.0f), std::clamp(cv.g, 0.0f, 1.0f), std::clamp(cv.b, 0.0f, 1.0f), std::clamp(cv.a, 0.0f, 1.0f)};
            return true;
        }
        if (prop == "GroundColorR" && asFloat(val, fv)) { entity.worldEnvironment->groundColor.r = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "GroundColorG" && asFloat(val, fv)) { entity.worldEnvironment->groundColor.g = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "GroundColorB" && asFloat(val, fv)) { entity.worldEnvironment->groundColor.b = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "FogDensity" && asFloat(val, fv)) { entity.worldEnvironment->fogDensity = std::max(0.0f, fv); return true; }
        if (prop == "FogColor" && asColor(val, cv)) {
            entity.worldEnvironment->fogColor = {std::clamp(cv.r, 0.0f, 1.0f), std::clamp(cv.g, 0.0f, 1.0f), std::clamp(cv.b, 0.0f, 1.0f), std::clamp(cv.a, 0.0f, 1.0f)};
            return true;
        }
        if (prop == "FogColorR" && asFloat(val, fv)) { entity.worldEnvironment->fogColor.r = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "FogColorG" && asFloat(val, fv)) { entity.worldEnvironment->fogColor.g = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "FogColorB" && asFloat(val, fv)) { entity.worldEnvironment->fogColor.b = std::clamp(fv, 0.0f, 1.0f); return true; }
        bool bv = false;
        if (prop == "Exposure" && asFloat(val, fv)) { entity.worldEnvironment->exposure = std::clamp(fv, 0.05f, 16.0f); return true; }
        if (prop == "IblIntensity" && asFloat(val, fv)) { entity.worldEnvironment->iblIntensity = std::clamp(fv, 0.0f, 8.0f); return true; }
        if (prop == "EnableBloom" && asBool(val, bv)) { entity.worldEnvironment->enableBloom = bv; return true; }
        if (prop == "BloomThreshold" && asFloat(val, fv)) { entity.worldEnvironment->bloomThreshold = std::clamp(fv, 0.05f, 20.0f); return true; }
        if (prop == "BloomIntensity" && asFloat(val, fv)) { entity.worldEnvironment->bloomIntensity = std::clamp(fv, 0.0f, 8.0f); return true; }
        if (prop == "EnableSsao" && asBool(val, bv)) { entity.worldEnvironment->enableSsao = bv; return true; }
        if (prop == "SsaoIntensity" && asFloat(val, fv)) { entity.worldEnvironment->ssaoIntensity = std::clamp(fv, 0.0f, 4.0f); return true; }
        if (prop == "EnableFxaa" && asBool(val, bv)) { entity.worldEnvironment->enableFxaa = bv; return true; }
        return false;
    }
    if ((comp == "Collision2D" || comp == "Collider2D") && entity.collision2D.has_value()) {
        float fv = 0.0f;
        int iv = 0;
        bool bv = false;
        FloatVec2 v2{};
        std::uint32_t mask = 0u;
        if (prop == "Shape") {
            if (asInt(val, iv)) { entity.collision2D->shapeKind = std::clamp(iv, 0, 2); return true; }
            if (const auto* s = std::get_if<std::string>(&val.data)) {
                if (*s == "Circle") entity.collision2D->shapeKind = 1;
                else if (*s == "Capsule") entity.collision2D->shapeKind = 2;
                else entity.collision2D->shapeKind = 0;
                return true;
            }
        }
        if (prop == "Role") {
            if (asInt(val, iv)) { entity.collision2D->role = std::clamp(iv, 0, 3); return true; }
            if (const auto* s = std::get_if<std::string>(&val.data)) {
                if (*s == "Hitbox") entity.collision2D->role = 1;
                else if (*s == "Hurtbox") entity.collision2D->role = 2;
                else if (*s == "Trigger") entity.collision2D->role = 3;
                else entity.collision2D->role = 0;
                return true;
            }
        }
        if (prop == "HalfExtents" && asVec2(val, v2)) {
            entity.collision2D->halfExtents = {std::max(0.05f, v2.x), std::max(0.05f, v2.y)};
            return true;
        }
        if ((prop == "ExtentsX" || prop == "HalfExtents.X") && asFloat(val, fv)) { entity.collision2D->halfExtents.x = std::max(0.05f, fv); return true; }
        if ((prop == "ExtentsY" || prop == "HalfExtents.Y") && asFloat(val, fv)) { entity.collision2D->halfExtents.y = std::max(0.05f, fv); return true; }
        if (prop == "Radius" && asFloat(val, fv)) { entity.collision2D->radius = std::max(0.05f, fv); return true; }
        if (prop == "Offset" && asVec2(val, v2)) { entity.collision2D->offset = v2; return true; }
        if ((prop == "OffsetX" || prop == "Offset.X") && asFloat(val, fv)) { entity.collision2D->offset.x = fv; return true; }
        if ((prop == "OffsetY" || prop == "Offset.Y") && asFloat(val, fv)) { entity.collision2D->offset.y = fv; return true; }
        if ((prop == "IsTrigger" || prop == "Trigger") && asBool(val, bv)) { entity.collision2D->isTrigger = bv; return true; }
        if (prop == "Disabled" && asBool(val, bv)) { entity.collision2D->disabled = bv; return true; }
        if (prop == "OneWayCollision" && asBool(val, bv)) { entity.collision2D->oneWayCollision = bv; return true; }
        if ((prop == "LayerMask" || prop == "Layer") && asMask32(val, mask)) { entity.collision2D->layerMask = mask; return true; }
        return false;
    }
    if (comp == "Collider3D" && entity.collider3D.has_value()) {
        float fv = 0.0f;
        int iv = 0;
        bool bv = false;
        FloatVec3 v3{};
        std::uint32_t mask = 0u;
        if (prop == "Shape") {
            if (asInt(val, iv)) { entity.collider3D->shapeKind = std::clamp(iv, 0, 2); return true; }
            if (const auto* s = std::get_if<std::string>(&val.data)) {
                const std::string_view sv = Trim(*s);
                if (sv == "Sphere" || sv == "1") entity.collider3D->shapeKind = 1;
                else if (sv == "Capsule" || sv == "2") entity.collider3D->shapeKind = 2;
                else entity.collider3D->shapeKind = 0;
                return true;
            }
        }
        if (prop == "HalfExtents" && asVec3(val, v3)) {
            entity.collider3D->halfExtents = {std::max(0.05f, v3.x), std::max(0.05f, v3.y), std::max(0.05f, v3.z)};
            return true;
        }
        if ((prop == "ExtentsX" || prop == "HalfExtents.X") && asFloat(val, fv)) { entity.collider3D->halfExtents.x = std::max(0.05f, fv); return true; }
        if ((prop == "ExtentsY" || prop == "HalfExtents.Y") && asFloat(val, fv)) { entity.collider3D->halfExtents.y = std::max(0.05f, fv); return true; }
        if ((prop == "ExtentsZ" || prop == "HalfExtents.Z") && asFloat(val, fv)) { entity.collider3D->halfExtents.z = std::max(0.05f, fv); return true; }
        if (prop == "Offset" && asVec3(val, v3)) { entity.collider3D->offset = v3; return true; }
        if ((prop == "OffsetX" || prop == "Offset.X") && asFloat(val, fv)) { entity.collider3D->offset.x = fv; return true; }
        if ((prop == "OffsetY" || prop == "Offset.Y") && asFloat(val, fv)) { entity.collider3D->offset.y = fv; return true; }
        if ((prop == "OffsetZ" || prop == "Offset.Z") && asFloat(val, fv)) { entity.collider3D->offset.z = fv; return true; }
        if ((prop == "IsTrigger" || prop == "Trigger") && asBool(val, bv)) { entity.collider3D->isTrigger = bv; return true; }
        if ((prop == "LayerMask" || prop == "Layer") && asMask32(val, mask)) { entity.collider3D->layerMask = mask; return true; }
        return false;
    }
    if (comp == "RigidBody2D" && entity.rigidBody2D.has_value()) {
        float fv = 0.0f;
        int iv = 0;
        bool bv = false;
        if (prop == "BodyType") {
            if (asInt(val, iv)) { entity.rigidBody2D->bodyType = std::clamp(iv, 0, 2); return true; }
            if (const auto* s = std::get_if<std::string>(&val.data)) {
                if (*s == "Static" || *s == "0") entity.rigidBody2D->bodyType = 0;
                else if (*s == "Kinematic" || *s == "2") entity.rigidBody2D->bodyType = 2;
                else entity.rigidBody2D->bodyType = 1;
                return true;
            }
        }
        if (prop == "Mass" && asFloat(val, fv)) { entity.rigidBody2D->mass = std::max(0.001f, fv); return true; }
        if (prop == "GravityScale" && asFloat(val, fv)) { entity.rigidBody2D->gravityScale = fv; return true; }
        if (prop == "LinearDamping" && asFloat(val, fv)) { entity.rigidBody2D->linearDamping = std::max(0.0f, fv); return true; }
        if (prop == "Restitution" && asFloat(val, fv)) { entity.rigidBody2D->restitution = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "Friction" && asFloat(val, fv)) { entity.rigidBody2D->friction = std::max(0.0f, fv); return true; }
        if (prop == "FixedRotation" && asBool(val, bv)) { entity.rigidBody2D->fixedRotation = bv; return true; }
        return false;
    }
    if (comp == "RigidBody3D" && entity.rigidBody3D.has_value()) {
        float fv = 0.0f;
        int iv = 0;
        bool bv = false;
        if (prop == "BodyType") {
            if (asInt(val, iv)) { entity.rigidBody3D->bodyType = std::clamp(iv, 0, 2); return true; }
            if (const auto* s = std::get_if<std::string>(&val.data)) {
                if (*s == "Static" || *s == "0") entity.rigidBody3D->bodyType = 0;
                else if (*s == "Kinematic" || *s == "2") entity.rigidBody3D->bodyType = 2;
                else entity.rigidBody3D->bodyType = 1;
                return true;
            }
        }
        if (prop == "Mass" && asFloat(val, fv)) { entity.rigidBody3D->mass = std::max(0.001f, fv); return true; }
        if (prop == "GravityScale" && asFloat(val, fv)) { entity.rigidBody3D->gravityScale = fv; return true; }
        if (prop == "LinearDamping" && asFloat(val, fv)) { entity.rigidBody3D->linearDamping = std::max(0.0f, fv); return true; }
        if (prop == "Restitution" && asFloat(val, fv)) { entity.rigidBody3D->restitution = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "Friction" && asFloat(val, fv)) { entity.rigidBody3D->friction = std::max(0.0f, fv); return true; }
        if (prop == "FreezeRotation" && asBool(val, bv)) { entity.rigidBody3D->freezeRotation = bv; return true; }
        return false;
    }
    if (comp == "AudioSource" && entity.audioSource.has_value()) {
        float fv = 0.0f;
        bool bv = false;
        if (prop == "ClipPath") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.audioSource->clipPath = *s; return true; }
        }
        if (prop == "Volume" && asFloat(val, fv)) { entity.audioSource->volume = std::clamp(fv, 0.0f, 4.0f); return true; }
        if (prop == "Pitch" && asFloat(val, fv)) { entity.audioSource->pitch = std::clamp(fv, 0.1f, 4.0f); return true; }
        if (prop == "Loop" && asBool(val, bv)) { entity.audioSource->loop = bv; return true; }
        if (prop == "PlayOnStart" && asBool(val, bv)) { entity.audioSource->playOnStart = bv; return true; }
        if (prop == "Spatial3D" && asBool(val, bv)) { entity.audioSource->spatial3D = bv; return true; }
        if (prop == "MaxDistance" && asFloat(val, fv)) { entity.audioSource->maxDistance = std::max(0.5f, fv); return true; }
        return false;
    }
    if (comp == "AudioListener" && entity.audioListener.has_value()) {
        float fv = 0.0f;
        bool bv = false;
        if (prop == "Primary" && asBool(val, bv)) { entity.audioListener->primary = bv; return true; }
        if (prop == "MasterVolume" && asFloat(val, fv)) { entity.audioListener->masterVolume = std::clamp(fv, 0.0f, 4.0f); return true; }
        return false;
    }
    if (comp == "SequencerPlayer") {
        if (!entity.sequencerPlayer.has_value()) entity.sequencerPlayer.emplace();
        float fv = 0.0f;
        bool bv = false;
        if (prop == "ClipPath") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.sequencerPlayer->clipPath = *s; return true; }
        }
        if ((prop == "PlayOnStart" || prop == "Playing") && asBool(val, bv)) { entity.sequencerPlayer->playOnStart = bv; return true; }
        if (prop == "Loop" && asBool(val, bv)) { entity.sequencerPlayer->loop = bv; return true; }
        if (prop == "Speed" && asFloat(val, fv)) { entity.sequencerPlayer->speed = std::clamp(fv, 0.0f, 16.0f); return true; }
        return false;
    }
    if (comp == "UiDocumentMount") {
        if (!entity.uiDocumentMount.has_value()) entity.uiDocumentMount.emplace();
        float fv = 0.0f;
        bool bv = false;
        if (prop == "XamlPath") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.uiDocumentMount->xamlPath = *s; return true; }
        }
        if (prop == "ControllerClass") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.uiDocumentMount->controllerClass = *s; return true; }
        }
        if (prop == "WorldSpace" && asBool(val, bv)) { entity.uiDocumentMount->worldSpace = bv; return true; }
        if (prop == "Mode") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.uiDocumentMount->worldSpace = (*s == "WorldSpace3DQuad"); return true; }
        }
        if (prop == "WorldSize") {
            if (const auto* v2 = std::get_if<FloatVec2>(&val.data)) { entity.uiDocumentMount->worldSize = *v2; return true; }
            if (const auto* s = std::get_if<std::string>(&val.data)) {
                const auto p = SplitCsv(*s);
                double wx = 2.0, wy = 1.125;
                if (p.size() >= 2u && ParseDoubleSv(p[0], wx) && ParseDoubleSv(p[1], wy)) {
                    entity.uiDocumentMount->worldSize = {static_cast<float>(wx), static_cast<float>(wy)};
                    return true;
                }
            }
        }
        if (prop == "PixelsPerUnit" && asFloat(val, fv)) { entity.uiDocumentMount->pixelsPerUnit = std::clamp(fv, 10.0f, 4096.0f); return true; }
        if (prop == "DepthOcclude" && asBool(val, bv)) { entity.uiDocumentMount->depthOcclude = bv; return true; }
        if (prop == "Interactable" && asBool(val, bv)) { entity.uiDocumentMount->interactable = bv; return true; }
        return false;
    }
    if (comp == "MotionScene") {
        if (!entity.motionScene.has_value()) entity.motionScene.emplace();
        float fv = 0.0f;
        if (prop == "Source" || prop == "AssetPath") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.motionScene->sourcePath = *s; return true; }
        }
        if (prop == "StateMachine") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.motionScene->stateMachine = *s; return true; }
        }
        if (prop == "AutoPlay") {
            if (const auto* b = std::get_if<bool>(&val.data)) { entity.motionScene->autoPlay = *b; return true; }
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.motionScene->autoPlay = (*s == "true" || *s == "1"); return true; }
        }
        if (prop == "Speed" && asFloat(val, fv)) { entity.motionScene->speed = std::clamp(fv, 0.0f, 16.0f); return true; }
        if (prop == "PixelsPerUnit" && asFloat(val, fv)) { entity.motionScene->pixelsPerUnit = std::clamp(fv, 1.0f, 4096.0f); return true; }
        if (prop == "WorldSpace3D") {
            if (const auto* b = std::get_if<bool>(&val.data)) { entity.motionScene->worldSpace3D = *b; return true; }
        }
        if (prop == "SyncHitboxes") {
            if (const auto* b = std::get_if<bool>(&val.data)) { entity.motionScene->syncHitboxesToPhysics = *b; return true; }
        }
        return false;
    }
    if (comp == "Animator2D") {
        if (!entity.animator2D.has_value()) entity.animator2D.emplace();
        float fv = 0.0f;
        bool bv = false;
        int iv = 0;
        if (prop == "ControllerPath") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.animator2D->controllerPath = *s; return true; }
        }
        if (prop == "InitialState") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.animator2D->initialState = *s; return true; }
        }
        if (prop == "AutoPlay" && asBool(val, bv)) { entity.animator2D->autoPlay = bv; return true; }
        if (prop == "Speed" && asFloat(val, fv)) { entity.animator2D->speed = std::clamp(fv, 0.0f, 16.0f); return true; }
        if (prop == "DirectionIndex" && asInt(val, iv)) { entity.animator2D->directionIndex = ((iv % 32) + 32) % 32; return true; }
        if (prop == "SyncSpriteRenderer" && asBool(val, bv)) { entity.animator2D->syncSpriteRenderer = bv; return true; }
        if (prop == "SyncHitboxes" && asBool(val, bv)) { entity.animator2D->syncHitboxesToPhysics = bv; return true; }
        if (prop == "PixelsPerUnit" && asFloat(val, fv)) { entity.animator2D->pixelsPerUnit = std::clamp(fv, 1.0f, 4096.0f); return true; }
        return false;
    }
    if (comp == "Socket2D" || comp == "SocketMount") {
        if (!entity.socket2D.has_value()) entity.socket2D.emplace();
        int iv = 0;
        if (prop == "SocketName") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.socket2D->socketName = *s; return true; }
        }
        if (prop == "SortingOrderOffset" && asInt(val, iv)) {
            entity.socket2D->sortingOrderOffset = iv;
            return true;
        }
        if (prop == "SyncRotation") {
            if (const auto* b = std::get_if<bool>(&val.data)) { entity.socket2D->syncRotation = *b; return true; }
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.socket2D->syncRotation = (*s == "true" || *s == "1"); return true; }
        }
        if (prop == "SyncFlip") {
            if (const auto* b = std::get_if<bool>(&val.data)) { entity.socket2D->syncFlip = *b; return true; }
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.socket2D->syncFlip = (*s == "true" || *s == "1"); return true; }
        }
        if (prop == "InheritVisibility") {
            if (const auto* b = std::get_if<bool>(&val.data)) { entity.socket2D->inheritVisibility = *b; return true; }
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.socket2D->inheritVisibility = (*s == "true" || *s == "1"); return true; }
        }
        if (prop == "InheritMaskTint") {
            if (const auto* b = std::get_if<bool>(&val.data)) { entity.socket2D->inheritMaskTint = *b; return true; }
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.socket2D->inheritMaskTint = (*s == "true" || *s == "1"); return true; }
        }
        if (prop == "TriggerEvent") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.socket2D->triggerEvent = *s; return true; }
        }
        return false;
    }
    if (comp == "CharacterBody2D") {
        if (!entity.characterBody2D.has_value()) entity.characterBody2D.emplace();
        float fv = 0.0f;
        if (prop == "MaxSlopeAngle" && asFloat(val, fv)) { entity.characterBody2D->maxSlopeAngleDeg = std::clamp(fv, 5.0f, 85.0f); return true; }
        if (prop == "FloorSnapLength" && asFloat(val, fv)) { entity.characterBody2D->floorSnapLength = std::clamp(fv, 0.0f, 4.0f); return true; }
        if (prop == "CoyoteTime" && asFloat(val, fv)) { entity.characterBody2D->coyoteTimeSec = std::clamp(fv, 0.0f, 2.0f); return true; }
        if (prop == "OneWayCollision") {
            if (const auto* b = std::get_if<bool>(&val.data)) { entity.characterBody2D->oneWayCollision = *b; return true; }
        }
        return false;
    }
    if (comp == "PointLight2D") {
        if (!entity.pointLight2D.has_value()) entity.pointLight2D.emplace();
        float fv = 0.0f;
        FloatColor cv{};
        if (prop == "Color" && asColor(val, cv)) { entity.pointLight2D->color = cv; return true; }
        if (prop == "Intensity" && asFloat(val, fv)) { entity.pointLight2D->intensity = std::max(0.0f, fv); return true; }
        if (prop == "Radius" && asFloat(val, fv)) { entity.pointLight2D->radius = std::max(0.05f, fv); return true; }
        if (prop == "HeightZ" && asFloat(val, fv)) { entity.pointLight2D->heightZ = std::max(0.01f, fv); return true; }
        return false;
    }
    if (comp == "ParticleEmitter2D") {
        if (!entity.particleEmitter2D.has_value()) entity.particleEmitter2D.emplace();
        float fv = 0.0f;
        bool bv = false;
        FloatColor cv{};
        if (prop == "StartColor" && asColor(val, cv)) { entity.particleEmitter2D->startColor = cv; return true; }
        if (prop == "EndColor" && asColor(val, cv)) { entity.particleEmitter2D->endColor = cv; return true; }
        if (prop == "EmissionRate" && asFloat(val, fv)) { entity.particleEmitter2D->emissionRate = std::clamp(fv, 0.0f, 5000.0f); return true; }
        if (prop == "Lifetime" && asFloat(val, fv)) { entity.particleEmitter2D->lifetime = std::clamp(fv, 0.02f, 60.0f); return true; }
        if (prop == "Speed" && asFloat(val, fv)) { entity.particleEmitter2D->speed = std::max(0.0f, fv); return true; }
        if (prop == "SpreadDeg" && asFloat(val, fv)) { entity.particleEmitter2D->spreadDeg = std::clamp(fv, 0.0f, 360.0f); return true; }
        if (prop == "StartSize" && asFloat(val, fv)) { entity.particleEmitter2D->startSize = std::max(0.005f, fv); return true; }
        if (prop == "EndSize" && asFloat(val, fv)) { entity.particleEmitter2D->endSize = std::max(0.0f, fv); return true; }
        if (prop == "GravityY" && asFloat(val, fv)) { entity.particleEmitter2D->gravityY = fv; return true; }
        if (prop == "Emitting" && asBool(val, bv)) { entity.particleEmitter2D->emitting = bv; return true; }
        if (prop == "TexturePath") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.particleEmitter2D->texturePath = *s; return true; }
        }
        if (prop == "SliceNamesCsv") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.particleEmitter2D->sliceNamesCsv = *s; return true; }
        }
        if (prop == "FrameFps" && asFloat(val, fv)) { entity.particleEmitter2D->frameFps = std::clamp(fv, 0.0f, 120.0f); return true; }
        int iv = 0;
        if (prop == "BlendMode" && asInt(val, iv)) { entity.particleEmitter2D->blendMode = std::clamp(iv, 0, 1); return true; }
        if (prop == "SortingOrder" && asInt(val, iv)) { entity.particleEmitter2D->sortingOrder = iv; return true; }
        if (prop == "IntervalJitter" && asFloat(val, fv)) { entity.particleEmitter2D->intervalJitter = std::clamp(fv, 0.0f, 1.0f); return true; }
        if (prop == "BurstCount" && asInt(val, iv)) { entity.particleEmitter2D->burstCount = std::clamp(iv, 0, 128); return true; }
        return false;
    }
    if (comp == "ParticleEmitter3D") {
        if (!entity.particleEmitter3D.has_value()) entity.particleEmitter3D.emplace();
        float fv = 0.0f;
        bool bv = false;
        FloatColor cv{};
        if (prop == "StartColor" && asColor(val, cv)) { entity.particleEmitter3D->startColor = cv; return true; }
        if (prop == "EndColor" && asColor(val, cv)) { entity.particleEmitter3D->endColor = cv; return true; }
        if (prop == "EmissionRate" && asFloat(val, fv)) { entity.particleEmitter3D->emissionRate = std::clamp(fv, 0.0f, 5000.0f); return true; }
        if (prop == "Lifetime" && asFloat(val, fv)) { entity.particleEmitter3D->lifetime = std::clamp(fv, 0.02f, 60.0f); return true; }
        if (prop == "Speed" && asFloat(val, fv)) { entity.particleEmitter3D->speed = std::max(0.0f, fv); return true; }
        if (prop == "SpreadDeg" && asFloat(val, fv)) { entity.particleEmitter3D->spreadDeg = std::clamp(fv, 0.0f, 360.0f); return true; }
        if (prop == "StartSize" && asFloat(val, fv)) { entity.particleEmitter3D->startSize = std::max(0.005f, fv); return true; }
        if (prop == "EndSize" && asFloat(val, fv)) { entity.particleEmitter3D->endSize = std::max(0.0f, fv); return true; }
        if (prop == "GravityY" && asFloat(val, fv)) { entity.particleEmitter3D->gravityY = fv; return true; }
        if (prop == "WorldSpace" && asBool(val, bv)) { entity.particleEmitter3D->worldSpace = bv; return true; }
        if (prop == "Emitting" && asBool(val, bv)) { entity.particleEmitter3D->emitting = bv; return true; }
        return false;
    }
    if (comp == "Animator3D") {
        if (!entity.animator3D.has_value()) entity.animator3D.emplace();
        float fv = 0.0f;
        bool bv = false;
        std::uint64_t refId = 0u;
        if (prop == "ClipName") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.animator3D->clipName = *s; return true; }
        }
        if (prop == "Speed" && asFloat(val, fv)) { entity.animator3D->speed = std::clamp(fv, 0.0f, 10.0f); return true; }
        if (prop == "Playing" && asBool(val, bv)) { entity.animator3D->playing = bv; return true; }
        if (prop == "Loop" && asBool(val, bv)) { entity.animator3D->loop = bv; return true; }
        if (prop == "BlendDuration" && asFloat(val, fv)) { entity.animator3D->blendDuration = std::clamp(fv, 0.0f, 10.0f); return true; }
        if (prop == "AttachBoneName") {
            if (const auto* s = std::get_if<std::string>(&val.data)) { entity.animator3D->attachBoneName = *s; return true; }
        }
        if (prop == "AttachChildEntityId" && asEntityId(val, refId)) {
            entity.animator3D->attachChildEntityId = refId;
            return true;
        }
        return false;
    }
    if (comp == "CharacterBody3D") {
        if (!entity.characterBody3D.has_value()) entity.characterBody3D.emplace();
        float fv = 0.0f;
        if (prop == "Radius" && asFloat(val, fv)) { entity.characterBody3D->radius = std::clamp(fv, 0.05f, 10.0f); return true; }
        if (prop == "Height" && asFloat(val, fv)) { entity.characterBody3D->height = std::clamp(fv, 0.20f, 20.0f); return true; }
        if (prop == "MaxSlopeAngle" && asFloat(val, fv)) { entity.characterBody3D->maxSlopeAngleDeg = std::clamp(fv, 5.0f, 85.0f); return true; }
        if (prop == "StepHeight" && asFloat(val, fv)) { entity.characterBody3D->stepHeight = std::clamp(fv, 0.0f, 4.0f); return true; }
        if (prop == "FloorSnapLength" && asFloat(val, fv)) { entity.characterBody3D->floorSnapLength = std::clamp(fv, 0.0f, 4.0f); return true; }
        if (prop == "CoyoteTime" && asFloat(val, fv)) { entity.characterBody3D->coyoteTimeSec = std::clamp(fv, 0.0f, 2.0f); return true; }
        return false;
    }
    if (comp == "NavAgent3D") {
        if (!entity.navAgent3D.has_value()) entity.navAgent3D.emplace();
        float fv = 0.0f;
        bool bv = false;
        FloatVec3 v3{};
        if (prop == "TargetPosition" && asVec3(val, v3)) { entity.navAgent3D->targetPosition = v3; return true; }
        if (prop == "TargetPosition.X" && asFloat(val, fv)) { entity.navAgent3D->targetPosition.x = fv; return true; }
        if (prop == "TargetPosition.Y" && asFloat(val, fv)) { entity.navAgent3D->targetPosition.y = fv; return true; }
        if (prop == "TargetPosition.Z" && asFloat(val, fv)) { entity.navAgent3D->targetPosition.z = fv; return true; }
        if (prop == "MoveSpeed" && asFloat(val, fv)) { entity.navAgent3D->moveSpeed = std::max(0.0f, fv); return true; }
        if (prop == "Acceleration" && asFloat(val, fv)) { entity.navAgent3D->acceleration = std::max(0.1f, fv); return true; }
        if (prop == "StoppingDistance" && asFloat(val, fv)) { entity.navAgent3D->stoppingDistance = std::max(0.01f, fv); return true; }
        if (prop == "AvoidanceRadius" && asFloat(val, fv)) { entity.navAgent3D->avoidanceRadius = std::max(0.05f, fv); return true; }
        if (prop == "AutoRepath" && asBool(val, bv)) { entity.navAgent3D->autoRepath = bv; return true; }
        if (prop == "Enabled" && asBool(val, bv)) { entity.navAgent3D->enabled = bv; return true; }
        return false;
    }
    for (auto& sc : entity.scripts) {
        if (sc.canonicalTypeName == comp) {
            sc.properties[std::string(prop)] = val;
            return true;
        }
    }
    return false;
}

EntityRecord& SceneDocument::InstantiatePrefab(
    realscript::text::AssetGuid prefabGuid,
    std::string prefabPath,
    std::string instanceName,
    std::uint64_t parentId) {
    EntityRecord& inst = CreateEntity(std::move(instanceName), parentId);
    PrefabInstanceData pf{};
    pf.prefabGuid = prefabGuid;
    pf.prefabPath = std::move(prefabPath);
    inst.prefabInstance = std::move(pf);
    return inst;
}

bool SceneDocument::SetPrefabOverride(
    std::uint64_t instanceEntityId,
    std::uint64_t targetPrefabLocalId,
    std::string_view componentPropPath,
    const ScenePropertyValue& val) {
    EntityRecord* inst = FindEntity(instanceEntityId);
    if (!inst || !inst->prefabInstance.has_value()) return false;
    const std::string key = std::to_string(targetPrefabLocalId) + "/" + std::string(componentPropPath);
    inst->prefabInstance->overrides[key] = val;
    return true;
}

bool SceneDocument::RevertPrefabOverride(
    std::uint64_t instanceEntityId,
    std::uint64_t targetPrefabLocalId,
    std::string_view componentPropPath) {
    EntityRecord* inst = FindEntity(instanceEntityId);
    if (!inst || !inst->prefabInstance.has_value()) return false;
    const std::string key = std::to_string(targetPrefabLocalId) + "/" + std::string(componentPropPath);
    return inst->prefabInstance->overrides.erase(key) > 0u;
}

bool SceneDocument::ApplyOverridesToPrefab(
    std::uint64_t instanceEntityId,
    SceneDocument& targetPrefabDoc) {
    EntityRecord* inst = FindEntity(instanceEntityId);
    if (!inst || !inst->prefabInstance.has_value()) return false;
    bool allApplied = true;
    for (const auto& [fullKey, val] : inst->prefabInstance->overrides) {
        const std::size_t slash = fullKey.find('/');
        if (slash == std::string::npos) continue;
        std::uint64_t targetLocalId = 0;
        if (!ParseU64Sv(std::string_view(fullKey).substr(0, slash), targetLocalId)) continue;
        EntityRecord* pfEntity = targetPrefabDoc.FindEntity(targetLocalId);
        if (!pfEntity || !SetEntityProperty(*pfEntity, std::string_view(fullKey).substr(slash + 1u), val)) {
            allApplied = false;
        }
    }
    inst->prefabInstance->overrides.clear();
    return allApplied;
}

bool SceneDocument::ExtractSubtreeToPrefab(
    std::uint64_t subtreeRootId,
    std::string_view prefabRelativePath,
    SceneDocument& outPrefabDoc) {
    const EntityRecord* rootRec = FindEntity(subtreeRootId);
    if (!rootRec) return false;

    const FloatTransform3D savedWorldSlot = rootRec->localTransform;
    const std::uint64_t savedParentId = rootRec->parentId;
    const std::string savedName = rootRec->name;

    std::vector<EntityRecord> extracted;
    extracted.push_back(*rootRec);
    for (const auto& cand : entities_) {
        if (cand.id != subtreeRootId && IsAncestorOf(subtreeRootId, cand.id)) {
            extracted.push_back(cand);
        }
    }

    outPrefabDoc = SceneDocument{};
    outPrefabDoc.SetSceneName(savedName + "Prefab");
    outPrefabDoc.SetGuid(realscript::text::AssetGuid::fromAssetPath(prefabRelativePath));

    std::unordered_map<std::uint64_t, std::uint64_t> oldToPrefabLocalId;
    std::uint64_t nextLocal = 1;
    for (const auto& src : extracted) {
        oldToPrefabLocalId[src.id] = nextLocal++;
    }

    for (const auto& src : extracted) {
        const std::uint64_t localId = oldToPrefabLocalId[src.id];
        const std::uint64_t localParent = (src.id == subtreeRootId)
            ? 0u
            : (oldToPrefabLocalId.count(src.parentId) ? oldToPrefabLocalId[src.parentId] : 0u);
        EntityRecord& dst = outPrefabDoc.CreateEntity(src.name, localParent, localId);
        dst = src;
        dst.id = localId;
        dst.parentId = localParent;
        if (src.id == subtreeRootId) {
            dst.localTransform.position = {0.0f, 0.0f, 0.0f};
        }
    }

    DestroyEntitySubtree(subtreeRootId);
    EntityRecord& inst = CreateEntity(savedName, savedParentId, subtreeRootId);
    inst.localTransform = savedWorldSlot;
    PrefabInstanceData pf{};
    pf.prefabGuid = outPrefabDoc.Guid();
    pf.prefabPath = std::string(prefabRelativePath);
    inst.prefabInstance = std::move(pf);
    return true;
}

std::vector<FlattenedEntity> SceneDocument::Flatten(const PrefabResolverFn& resolver) const {
    std::vector<FlattenedEntity> result;
    result.reserve(entities_.size() * 2u);
    std::uint64_t synthIdCounter = nextEntityId_ + 100000u;

    std::function<void(const SceneDocument&, std::uint64_t, std::uint64_t, const std::map<std::string, ScenePropertyValue>*, int)> expandDoc;
    expandDoc = [&](const SceneDocument& doc,
                    std::uint64_t hostParentRuntimeId,
                    std::uint64_t rootDocEntityOwner,
                    const std::map<std::string, ScenePropertyValue>* activeOverrides,
                    int depth) {
        if (depth > 8) return;
        std::unordered_map<std::uint64_t, std::uint64_t> localToRuntimeId;
        for (const auto& srcEnt : doc.Entities()) {
            const bool isTopScene = (depth == 0);
            const std::uint64_t runtimeId = isTopScene ? srcEnt.id : synthIdCounter++;
            localToRuntimeId[srcEnt.id] = runtimeId;

            if (srcEnt.prefabInstance.has_value() && resolver) {
                const SceneDocument* childPrefab = resolver(
                    srcEnt.prefabInstance->prefabGuid,
                    srcEnt.prefabInstance->prefabPath);
                if (childPrefab && !childPrefab->Entities().empty()) {
                    FlattenedEntity anchor;
                    anchor.resolved = srcEnt;
                    anchor.resolved.id = runtimeId;
                    anchor.resolved.parentId = srcEnt.parentId == 0
                        ? hostParentRuntimeId
                        : (localToRuntimeId.count(srcEnt.parentId) ? localToRuntimeId[srcEnt.parentId] : hostParentRuntimeId);
                    anchor.documentEntityId = isTopScene ? srcEnt.id : rootDocEntityOwner;
                    anchor.prefabSubEntityId = isTopScene ? 0 : srcEnt.id;
                    result.push_back(anchor);

                    expandDoc(
                        *childPrefab,
                        runtimeId,
                        anchor.documentEntityId,
                        &srcEnt.prefabInstance->overrides,
                        depth + 1);
                    continue;
                }
            }

            FlattenedEntity flat;
            flat.resolved = srcEnt;
            flat.resolved.id = runtimeId;
            if (srcEnt.parentId == 0) {
                flat.resolved.parentId = hostParentRuntimeId;
            } else {
                const auto pIt = localToRuntimeId.find(srcEnt.parentId);
                flat.resolved.parentId = pIt != localToRuntimeId.end() ? pIt->second : hostParentRuntimeId;
            }
            flat.documentEntityId = isTopScene ? srcEnt.id : rootDocEntityOwner;
            flat.prefabSubEntityId = isTopScene ? 0 : srcEnt.id;

            if (activeOverrides != nullptr) {
                const std::string prefix = std::to_string(srcEnt.id) + "/";
                for (const auto& [ovKey, ovVal] : *activeOverrides) {
                    if (ovKey.rfind(prefix, 0) == 0) {
                        const std::string subPath = ovKey.substr(prefix.size());
                        if (SetEntityProperty(flat.resolved, subPath, ovVal)) {
                            flat.overriddenPaths.insert(subPath);
                            if (subPath.rfind("MeshRenderer3D/Color", 0) == 0) {
                                flat.overriddenPaths.insert("MeshRenderer3D/Albedo");
                            } else if (subPath.rfind("SpriteRenderer2D/Color", 0) == 0) {
                                flat.overriddenPaths.insert("SpriteRenderer2D/Color");
                            } else if (subPath.rfind("Tilemap2D/Color", 0) == 0) {
                                flat.overriddenPaths.insert("Tilemap2D/Color");
                            } else if (subPath.rfind("TilemapLayer/Color", 0) == 0) {
                                flat.overriddenPaths.insert("TilemapLayer/Color");
                            } else if (subPath.rfind("DirectionalLight3D/Color", 0) == 0) {
                                flat.overriddenPaths.insert("DirectionalLight3D/Color");
                            } else if (subPath.rfind("PointLight3D/Color", 0) == 0) {
                                flat.overriddenPaths.insert("PointLight3D/Color");
                            } else if (subPath.rfind("SpotLight3D/Color", 0) == 0) {
                                flat.overriddenPaths.insert("SpotLight3D/Color");
                            }
                        }
                    }
                }
            }
            result.push_back(std::move(flat));
        }
    };

    expandDoc(*this, 0, 0, nullptr, 0);
    return result;
}

FloatMat4 SceneDocument::ComputeWorldMatrix(std::uint64_t entityId) const noexcept {
    const EntityRecord* e = FindEntity(entityId);
    if (!e) return FloatMat4::Identity();
    FloatMat4 mat = e->localTransform.ToMatrix();
    std::uint64_t curParent = e->parentId;
    int guard = 0;
    while (curParent != 0 && guard++ < 256) {
        const EntityRecord* p = FindEntity(curParent);
        if (!p) break;
        mat = p->localTransform.ToMatrix().Multiply(mat);
        curParent = p->parentId;
    }
    return mat;
}

std::string SceneDocument::SerializeToText() const {
    std::string out;
    out.reserve(128u + entities_.size() * 240u);
    out += "@aero-scene guid=" + guid_.toString() + " version=1 name=" + EscapeString(sceneName_) + "\n";
    for (const auto& e : entities_) {
        out.push_back('\n');
        AppendEntityRecordLines(e, out);
    }
    return out;
}

std::string SceneDocument::SerializeToTextV2() const {
    std::ostringstream out;
    out << "@aero-scene guid=" << guid_.toString() << " version=2 name=" << EscapeString(sceneName_) << "\n";
    for (const auto& e : entities_) {
        out << "\n[entity id=" << e.id << "]\n"
            << "name=" << EscapeString(e.name) << "\n";
        if (!e.uniqueName.empty()) {
            out << "unique_name=" << EscapeString(e.uniqueName) << "\n";
        }
        out << "parent=" << e.parentId << "\n"
            << "active=" << (e.active ? "true" : "false") << "\n"
            << "locked=" << (e.locked ? "true" : "false") << "\n"
            << "card.add=\"Transform\"\n"
            << "prop.Transform.Position=\"" << FormatFloat4(e.localTransform.position.x) << "," << FormatFloat4(e.localTransform.position.y) << "," << FormatFloat4(e.localTransform.position.z) << "\"\n"
            << "prop.Transform.Rotation=\"" << FormatFloat4(e.localTransform.rotationEulerDeg.x) << "," << FormatFloat4(e.localTransform.rotationEulerDeg.y) << "," << FormatFloat4(e.localTransform.rotationEulerDeg.z) << "\"\n"
            << "prop.Transform.Scale=\"" << FormatFloat4(e.localTransform.scale.x) << "," << FormatFloat4(e.localTransform.scale.y) << "," << FormatFloat4(e.localTransform.scale.z) << "\"\n";

        if (e.camera.has_value()) {
            const auto& c = *e.camera;
            out << "card.add=\"CameraComponent\"\n"
                << "prop.CameraComponent.Projection=\"" << (c.projection == CameraProjectionKind::Orthographic2D ? "Orthographic2D" : "Perspective3D") << "\"\n"
                << "prop.CameraComponent.FovDegrees=\"" << FormatFloat4(c.fovDegrees) << "\"\n"
                << "prop.CameraComponent.OrthoHalfHeight=\"" << FormatFloat4(c.orthoHalfHeight) << "\"\n"
                << "prop.CameraComponent.NearPlane=\"" << FormatFloat4(c.nearPlane) << "\"\n"
                << "prop.CameraComponent.FarPlane=\"" << FormatFloat4(c.farPlane) << "\"\n"
                << "prop.CameraComponent.IsPrimary=\"" << (c.isPrimary ? "true" : "false") << "\"\n"
                << "prop.CameraComponent.FollowTargetId=\"" << c.followTargetId << "\"\n"
                << "prop.CameraComponent.ArmLength=\"" << FormatFloat4(c.armLength) << "\"\n"
                << "prop.CameraComponent.SocketOffset=\"" << FormatFloat4(c.socketOffset.x) << "," << FormatFloat4(c.socketOffset.y) << "," << FormatFloat4(c.socketOffset.z) << "\"\n"
                << "prop.CameraComponent.SpringCollision=\"" << (c.springCollision ? "true" : "false") << "\"\n"
                << "prop.CameraComponent.PositionSmoothing=\"" << FormatFloat4(c.positionSmoothingSpeed) << "\"\n"
                << "prop.CameraComponent.DeadzoneExtents=\"" << FormatFloat4(c.deadzoneHalfExtents.x) << "," << FormatFloat4(c.deadzoneHalfExtents.y) << "\"\n"
                << "prop.CameraComponent.UseWorldLimits=\"" << (c.useWorldLimits ? "true" : "false") << "\"\n"
                << "prop.CameraComponent.LimitMin=\"" << FormatFloat4(c.limitMin.x) << "," << FormatFloat4(c.limitMin.y) << "\"\n"
                << "prop.CameraComponent.LimitMax=\"" << FormatFloat4(c.limitMax.x) << "," << FormatFloat4(c.limitMax.y) << "\"\n"
                << "prop.CameraComponent.Trauma=\"" << FormatFloat4(c.trauma) << "\"\n";
        }
        if (e.mesh3D.has_value()) {
            const auto& m = *e.mesh3D;
            const char* primStr = "Cube";
            if (m.primitive == MeshPrimitiveKind::Sphere) primStr = "Sphere";
            else if (m.primitive == MeshPrimitiveKind::Plane) primStr = "Plane";
            else if (m.primitive == MeshPrimitiveKind::ExternalGltf) primStr = "ExternalGltf";
            out << "card.add=\"MeshRenderer3D\"\n"
                << "prop.MeshRenderer3D.Primitive=\"" << primStr << "\"\n"
                << "prop.MeshRenderer3D.MeshPath=" << EscapeString(m.meshPath) << "\n"
                << "prop.MeshRenderer3D.MaterialPath=" << EscapeString(m.materialPath) << "\n"
                << "prop.MeshRenderer3D.Albedo=\"" << FormatFloat4(m.albedo.r) << "," << FormatFloat4(m.albedo.g) << "," << FormatFloat4(m.albedo.b) << "," << FormatFloat4(m.albedo.a) << "\"\n"
                << "prop.MeshRenderer3D.Metallic=\"" << FormatFloat4(m.metallic) << "\"\n"
                << "prop.MeshRenderer3D.Roughness=\"" << FormatFloat4(m.roughness) << "\"\n"
                << "prop.MeshRenderer3D.Unlit=\"" << (m.unlit ? "true" : "false") << "\"\n"
                << "prop.MeshRenderer3D.StylizedToon=\"" << (m.stylizedToon ? "true" : "false") << "\"\n"
                << "prop.MeshRenderer3D.ToonSteps=\"" << FormatFloat4(m.toonSteps) << "\"\n"
                << "prop.MeshRenderer3D.RimStrength=\"" << FormatFloat4(m.rimStrength) << "\"\n";
        }
        if (e.sprite2D.has_value()) {
            const auto& s = *e.sprite2D;
            const char* bbStr = "None";
            if (s.billboardMode == 1) bbStr = "YAxisBillboard";
            else if (s.billboardMode == 2) bbStr = "CameraBillboard";
            out << "card.add=\"Sprite2D\"\n"
                << "prop.Sprite2D.TexturePath=" << EscapeString(s.texturePath) << "\n";
            if (!s.normalMapPath.empty()) {
                out << "prop.Sprite2D.NormalMapPath=" << EscapeString(s.normalMapPath) << "\n";
            }
            if (!s.emissiveMapPath.empty()) {
                out << "prop.Sprite2D.EmissiveMapPath=" << EscapeString(s.emissiveMapPath) << "\n";
            }
            out << "prop.Sprite2D.SliceName=" << EscapeString(s.sliceName) << "\n"
                << "prop.Sprite2D.Color=\"" << FormatFloat4(s.color.r) << "," << FormatFloat4(s.color.g) << "," << FormatFloat4(s.color.b) << "," << FormatFloat4(s.color.a) << "\"\n";
            if (s.maskTint.a > 1e-6f || s.maskTint.r > 1e-6f || s.maskTint.g > 1e-6f || s.maskTint.b > 1e-6f) {
                out << "prop.Sprite2D.MaskTint=\"" << FormatFloat4(s.maskTint.r) << "," << FormatFloat4(s.maskTint.g) << "," << FormatFloat4(s.maskTint.b) << "," << FormatFloat4(s.maskTint.a) << "\"\n";
            }
            out << "prop.Sprite2D.Size=\"" << FormatFloat4(s.size.x) << "," << FormatFloat4(s.size.y) << "\"\n"
                << "prop.Sprite2D.Pivot=\"" << FormatFloat4(s.pivot.x) << "," << FormatFloat4(s.pivot.y) << "\"\n"
                << "prop.Sprite2D.UvRect=\"" << FormatFloat4(s.uvRect.x) << "," << FormatFloat4(s.uvRect.y) << "," << FormatFloat4(s.uvRect.z) << "," << FormatFloat4(s.uvRect.w) << "\"\n"
                << "prop.Sprite2D.NineSliceBorders=\"" << FormatFloat4(s.nineSliceBorders.x) << "," << FormatFloat4(s.nineSliceBorders.y) << "," << FormatFloat4(s.nineSliceBorders.z) << "," << FormatFloat4(s.nineSliceBorders.w) << "\"\n"
                << "prop.Sprite2D.FlipX=\"" << (s.flipX ? "true" : "false") << "\"\n"
                << "prop.Sprite2D.FlipY=\"" << (s.flipY ? "true" : "false") << "\"\n"
                << "prop.Sprite2D.YSort=\"" << (s.ySortEnabled ? "true" : "false") << "\"\n"
                << "prop.Sprite2D.PixelSnap=\"" << (s.pixelSnap ? "true" : "false") << "\"\n"
                << "prop.Sprite2D.BillboardMode=\"" << bbStr << "\"\n"
                << "prop.Sprite2D.SortingOrder=\"" << s.sortingOrder << "\"\n";
        }
        if (e.animatedSprite2D.has_value()) {
            const auto& as = *e.animatedSprite2D;
            out << "card.add=\"AnimatedSprite2D\"\n"
                << "prop.AnimatedSprite2D.AtlasPath=" << EscapeString(as.atlasPath) << "\n"
                << "prop.AnimatedSprite2D.Animation=" << EscapeString(as.animation) << "\n"
                << "prop.AnimatedSprite2D.Frame=\"" << as.frame << "\"\n"
                << "prop.AnimatedSprite2D.Playing=\"" << (as.playing ? "true" : "false") << "\"\n"
                << "prop.AnimatedSprite2D.SpeedScale=\"" << FormatFloat4(as.speedScale) << "\"\n"
                << "prop.AnimatedSprite2D.Color=\"" << FormatFloat4(as.color.r) << "," << FormatFloat4(as.color.g) << "," << FormatFloat4(as.color.b) << "," << FormatFloat4(as.color.a) << "\"\n"
                << "prop.AnimatedSprite2D.Size=\"" << FormatFloat4(as.size.x) << "," << FormatFloat4(as.size.y) << "\"\n"
                << "prop.AnimatedSprite2D.Pivot=\"" << FormatFloat4(as.pivot.x) << "," << FormatFloat4(as.pivot.y) << "\"\n"
                << "prop.AnimatedSprite2D.Offset=\"" << FormatFloat4(as.offset.x) << "," << FormatFloat4(as.offset.y) << "\"\n"
                << "prop.AnimatedSprite2D.FlipH=\"" << (as.flipH ? "true" : "false") << "\"\n"
                << "prop.AnimatedSprite2D.FlipV=\"" << (as.flipV ? "true" : "false") << "\"\n"
                << "prop.AnimatedSprite2D.YSort=\"" << (as.ySortEnabled ? "true" : "false") << "\"\n"
                << "prop.AnimatedSprite2D.PixelSnap=\"" << (as.pixelSnap ? "true" : "false") << "\"\n"
                << "prop.AnimatedSprite2D.SortingOrder=\"" << as.sortingOrder << "\"\n"
                << "prop.AnimatedSprite2D.SpriteFramesSpec=" << EscapeString(as.spriteFramesSpec) << "\n";
        }
        if (e.animationPlayer.has_value()) {
            const auto& ap = *e.animationPlayer;
            out << "card.add=\"AnimationPlayer\"\n"
                << "prop.AnimationPlayer.AssignedAnimation=" << EscapeString(ap.assignedAnimation) << "\n"
                << "prop.AnimationPlayer.Autoplay=" << EscapeString(ap.autoplay) << "\n"
                << "prop.AnimationPlayer.Playing=\"" << (ap.playing ? "true" : "false") << "\"\n"
                << "prop.AnimationPlayer.SpeedScale=\"" << FormatFloat4(ap.speedScale) << "\"\n"
                << "prop.AnimationPlayer.CurrentTime=\"" << FormatFloat4(ap.currentTimeSec) << "\"\n"
                << "prop.AnimationPlayer.RootNodePath=" << EscapeString(ap.rootNodePath) << "\n"
                << "prop.AnimationPlayer.AnimationsSpec=" << EscapeString(ap.animationsSpec) << "\n";
        }
        if (e.animationTree.has_value()) {
            const auto& at = *e.animationTree;
            const char* amStr = (at.advanceMode == 1) ? "Physics" : (at.advanceMode == 2 ? "Manual" : "Idle");
            out << "card.add=\"AnimationTree\"\n"
                << "prop.AnimationTree.AnimPlayerPath=" << EscapeString(at.animPlayerPath) << "\n"
                << "prop.AnimationTree.Active=\"" << (at.active ? "true" : "false") << "\"\n"
                << "prop.AnimationTree.AdvanceMode=\"" << amStr << "\"\n"
                << "prop.AnimationTree.InitialState=" << EscapeString(at.initialState) << "\n"
                << "prop.AnimationTree.TreeSpec=" << EscapeString(at.treeSpec) << "\n";
        }
        if (e.tilemap2D.has_value()) {
            const auto& tm = *e.tilemap2D;
            const auto& l0Cells = tm.layers.empty() ? tm.cells : tm.layers[0].cells;
            out << "card.add=\"Tilemap2D\"\n"
                << "prop.Tilemap2D.TilesetPath=" << EscapeString(tm.tilesetPath) << "\n"
                << "prop.Tilemap2D.Width=\"" << tm.width << "\"\n"
                << "prop.Tilemap2D.Height=\"" << tm.height << "\"\n"
                << "prop.Tilemap2D.TileSize=\"" << FormatFloat4(tm.tileSize) << "\"\n"
                << "prop.Tilemap2D.TilesetCols=\"" << tm.tilesetCols << "\"\n"
                << "prop.Tilemap2D.TilesetRows=\"" << tm.tilesetRows << "\"\n"
                << "prop.Tilemap2D.AutoTile=\"" << (tm.autoTileEnabled ? "true" : "false") << "\"\n"
                << "prop.Tilemap2D.CollisionEnabled=\"" << (tm.collisionEnabled ? "true" : "false") << "\"\n"
                << "prop.Tilemap2D.OneWayPlatform=\"" << (tm.oneWayPlatform ? "true" : "false") << "\"\n"
                << "prop.Tilemap2D.CollisionLayer=\"" << tm.collisionLayer << "\"\n"
                << "prop.Tilemap2D.Color=\"" << FormatFloat4(tm.tileColor.r) << "," << FormatFloat4(tm.tileColor.g) << "," << FormatFloat4(tm.tileColor.b) << "," << FormatFloat4(tm.tileColor.a) << "\"\n"
                << "blob.Tilemap2D.Cells=\"" << ecs::BlobChunkCodec::EncodeIntGridRleBase64(l0Cells) << "\"\n";
            for (std::size_t li = 0; li < tm.layers.size(); ++li) {
                const auto& layer = tm.layers[li];
                out << "tilemap2d.layer=" << li << "," << (layer.visible ? "1" : "0") << ","
                    << layer.sortingOrder << "," << EscapeString(layer.name) << "|";
                for (std::size_t ci = 0; ci < layer.cells.size(); ++ci) {
                    if (ci > 0) out << ',';
                    out << layer.cells[ci];
                }
                out << "\n";
            }
        }
        if (e.tilemapGrid.has_value()) {
            const auto& g = *e.tilemapGrid;
            out << "card.add=\"TilemapGrid\"\n"
                << "prop.TilemapGrid.Width=\"" << g.width << "\"\n"
                << "prop.TilemapGrid.Height=\"" << g.height << "\"\n"
                << "prop.TilemapGrid.TileSize=\"" << FormatFloat4(g.tileSize) << "\"\n";
            if (g.cellSizeX > 0.0f) out << "prop.TilemapGrid.CellSizeX=\"" << FormatFloat4(g.cellSizeX) << "\"\n";
            if (g.cellSizeY > 0.0f) out << "prop.TilemapGrid.CellSizeY=\"" << FormatFloat4(g.cellSizeY) << "\"\n";
            if (g.gridShape != 0) out << "prop.TilemapGrid.GridShape=\"" << TileGridShapeToStr(g.gridShape) << "\"\n";
            if (g.ySortEnabled) out << "prop.TilemapGrid.YSort=\"true\"\n";
            if (!g.tileSetPath.empty()) out << "prop.TilemapGrid.TileSetPath=" << EscapeString(g.tileSetPath) << "\n";
            out << "prop.TilemapGrid.TilesetPath=" << EscapeString(g.tilesetPath) << "\n"
                << "prop.TilemapGrid.TilesetCols=\"" << g.tilesetCols << "\"\n"
                << "prop.TilemapGrid.TilesetRows=\"" << g.tilesetRows << "\"\n";
        }
        if (e.tilemapLayer.has_value()) {
            const auto& l = *e.tilemapLayer;
            out << "card.add=\"TilemapLayer\"\n"
                << "prop.TilemapLayer.LayerKind=\"" << TilemapLayerKindToStr(l.layerKind) << "\"\n";
            if (l.layerMode != 0) out << "prop.TilemapLayer.LayerMode=\"" << TileLayerModeToStr(l.layerMode) << "\"\n";
            out << "prop.TilemapLayer.SortingOrder=\"" << l.sortingOrder << "\"\n";
            if (!l.tileSetPath.empty()) out << "prop.TilemapLayer.TileSetPath=" << EscapeString(l.tileSetPath) << "\n";
            out << "prop.TilemapLayer.TilesetPath=" << EscapeString(l.tilesetPath) << "\n"
                << "prop.TilemapLayer.TilesetCols=\"" << l.tilesetCols << "\"\n"
                << "prop.TilemapLayer.TilesetRows=\"" << l.tilesetRows << "\"\n"
                << "prop.TilemapLayer.Width=\"" << l.width << "\"\n"
                << "prop.TilemapLayer.Height=\"" << l.height << "\"\n"
                << "prop.TilemapLayer.TileSize=\"" << FormatFloat4(l.tileSize) << "\"\n";
            if (std::fabs(l.elevationStepY - 0.35f) > 1e-4f) out << "prop.TilemapLayer.ElevationStepY=\"" << FormatFloat4(l.elevationStepY) << "\"\n";
            if (l.ySortEnabled) out << "prop.TilemapLayer.YSort=\"true\"\n";
            if (l.terrainSetId != 1) out << "prop.TilemapLayer.TerrainSetId=\"" << l.terrainSetId << "\"\n";
            out << "prop.TilemapLayer.AutoTile=\"" << (l.autoTileEnabled ? "true" : "false") << "\"\n"
                << "prop.TilemapLayer.CollisionEnabled=\"" << (l.collisionEnabled ? "true" : "false") << "\"\n"
                << "prop.TilemapLayer.OneWayPlatform=\"" << (l.oneWayPlatform ? "true" : "false") << "\"\n"
                << "prop.TilemapLayer.CollisionLayer=\"" << l.collisionLayer << "\"\n"
                << "prop.TilemapLayer.Color=\"" << FormatFloat4(l.tileColor.r) << "," << FormatFloat4(l.tileColor.g) << "," << FormatFloat4(l.tileColor.b) << "," << FormatFloat4(l.tileColor.a) << "\"\n";
            if (!l.chunks.empty()) {
                std::vector<const TileChunk16*> sorted;
                sorted.reserve(l.chunks.size());
                for (const auto& [_, ch] : l.chunks) {
                    if (!ch.IsEmpty()) sorted.push_back(&ch);
                }
                std::sort(sorted.begin(), sorted.end(), [](const TileChunk16* a, const TileChunk16* b) {
                    return (a->cy != b->cy) ? (a->cy < b->cy) : (a->cx < b->cx);
                });
                for (const TileChunk16* ch : sorted) {
                    std::vector<int> ids(ch->tileIds.begin(), ch->tileIds.end());
                    std::vector<int> flgs(TileChunk16::kCellCount, 0);
                    bool anyFlags = false;
                    for (int ci = 0; ci < TileChunk16::kCellCount; ++ci) {
                        const std::uint32_t fv = ch->flags[static_cast<std::size_t>(ci)];
                        if (fv != 0u) anyFlags = true;
                        flgs[static_cast<std::size_t>(ci)] = static_cast<int>(fv);
                    }
                    out << "chunk.TilemapLayer=\"" << ch->cx << "," << ch->cy << "|"
                        << ecs::BlobChunkCodec::EncodeIntGridRleBase64(ids);
                    if (anyFlags) {
                        out << "|" << ecs::BlobChunkCodec::EncodeIntGridRleBase64(flgs);
                    }
                    out << "\"\n";
                }
            }
            if (l.chunks.empty() && !l.cells.empty()) {
                out << "blob.TilemapLayer.Cells=\"" << ecs::BlobChunkCodec::EncodeIntGridRleBase64(l.cells) << "\"\n";
            }
            if (!l.cellPolygons.empty()) {
                std::vector<std::pair<std::uint64_t, const TileNavCellPolygon*>> sortedPolys;
                sortedPolys.reserve(l.cellPolygons.size());
                for (const auto& [pk, pv] : l.cellPolygons) {
                    if (pv.normVerts.size() >= 6u) sortedPolys.emplace_back(pk, &pv);
                }
                std::sort(sortedPolys.begin(), sortedPolys.end(), [](const auto& a, const auto& b) {
                    return a.first < b.first;
                });
                for (const auto& [pk, pv] : sortedPolys) {
                    const int ptx = static_cast<int>(static_cast<std::int32_t>(pk >> 32u));
                    const int pty = static_cast<int>(static_cast<std::int32_t>(pk & 0xFFFFFFFFu));
                    out << "navpoly.TilemapLayer=\"" << ptx << "," << pty << "|"
                        << (pv->invert ? "block|" : "walk|");
                    for (std::size_t vi = 0u; vi < pv->normVerts.size(); ++vi) {
                        if (vi > 0u) out << ',';
                        out << FormatFloat4(pv->normVerts[vi]);
                    }
                    out << "\"\n";
                }
            }
        }
        if (e.dirLight3D.has_value()) {
            const auto& dl = *e.dirLight3D;
            out << "card.add=\"DirectionalLight3D\"\n"
                << "prop.DirectionalLight3D.Color=\"" << FormatFloat4(dl.color.r) << "," << FormatFloat4(dl.color.g) << "," << FormatFloat4(dl.color.b) << "," << FormatFloat4(dl.color.a) << "\"\n"
                << "prop.DirectionalLight3D.Intensity=\"" << FormatFloat4(dl.intensity) << "\"\n"
                << "prop.DirectionalLight3D.CastShadows=\"" << (dl.castShadows ? "true" : "false") << "\"\n"
                << "prop.DirectionalLight3D.CsmCascades=\"" << dl.csmCascades << "\"\n"
                << "prop.DirectionalLight3D.ShadowOrthoExtent=\"" << FormatFloat4(dl.shadowOrthoExtent) << "\"\n";
        }
        if (e.pointLight3D.has_value()) {
            const auto& pl = *e.pointLight3D;
            out << "card.add=\"PointLight3D\"\n"
                << "prop.PointLight3D.Color=\"" << FormatFloat4(pl.color.r) << "," << FormatFloat4(pl.color.g) << "," << FormatFloat4(pl.color.b) << "," << FormatFloat4(pl.color.a) << "\"\n"
                << "prop.PointLight3D.Intensity=\"" << FormatFloat4(pl.intensity) << "\"\n"
                << "prop.PointLight3D.Range=\"" << FormatFloat4(pl.range) << "\"\n"
                << "prop.PointLight3D.CastShadows=\"" << (pl.castShadows ? "true" : "false") << "\"\n";
        }
        if (e.spotLight3D.has_value()) {
            const auto& sl = *e.spotLight3D;
            out << "card.add=\"SpotLight3D\"\n"
                << "prop.SpotLight3D.Color=\"" << FormatFloat4(sl.color.r) << "," << FormatFloat4(sl.color.g) << "," << FormatFloat4(sl.color.b) << "," << FormatFloat4(sl.color.a) << "\"\n"
                << "prop.SpotLight3D.Intensity=\"" << FormatFloat4(sl.intensity) << "\"\n"
                << "prop.SpotLight3D.Range=\"" << FormatFloat4(sl.range) << "\"\n"
                << "prop.SpotLight3D.InnerConeDeg=\"" << FormatFloat4(sl.innerConeDeg) << "\"\n"
                << "prop.SpotLight3D.OuterConeDeg=\"" << FormatFloat4(sl.outerConeDeg) << "\"\n";
        }
        if (e.worldEnvironment.has_value()) {
            const auto& env = *e.worldEnvironment;
            out << "card.add=\"WorldEnvironment\"\n"
                << "prop.WorldEnvironment.SkyTop=\"" << FormatFloat4(env.skyTop.r) << "," << FormatFloat4(env.skyTop.g) << "," << FormatFloat4(env.skyTop.b) << "," << FormatFloat4(env.skyTop.a) << "\"\n"
                << "prop.WorldEnvironment.SkyHorizon=\"" << FormatFloat4(env.skyHorizon.r) << "," << FormatFloat4(env.skyHorizon.g) << "," << FormatFloat4(env.skyHorizon.b) << "," << FormatFloat4(env.skyHorizon.a) << "\"\n"
                << "prop.WorldEnvironment.GroundColor=\"" << FormatFloat4(env.groundColor.r) << "," << FormatFloat4(env.groundColor.g) << "," << FormatFloat4(env.groundColor.b) << "," << FormatFloat4(env.groundColor.a) << "\"\n"
                << "prop.WorldEnvironment.Exposure=\"" << FormatFloat4(env.exposure) << "\"\n"
                << "prop.WorldEnvironment.IblIntensity=\"" << FormatFloat4(env.iblIntensity) << "\"\n"
                << "prop.WorldEnvironment.EnableBloom=\"" << (env.enableBloom ? "true" : "false") << "\"\n"
                << "prop.WorldEnvironment.BloomThreshold=\"" << FormatFloat4(env.bloomThreshold) << "\"\n"
                << "prop.WorldEnvironment.BloomIntensity=\"" << FormatFloat4(env.bloomIntensity) << "\"\n"
                << "prop.WorldEnvironment.EnableSsao=\"" << (env.enableSsao ? "true" : "false") << "\"\n"
                << "prop.WorldEnvironment.SsaoIntensity=\"" << FormatFloat4(env.ssaoIntensity) << "\"\n"
                << "prop.WorldEnvironment.EnableFxaa=\"" << (env.enableFxaa ? "true" : "false") << "\"\n"
                << "prop.WorldEnvironment.FogDensity=\"" << FormatFloat4(env.fogDensity) << "\"\n"
                << "prop.WorldEnvironment.FogColor=\"" << FormatFloat4(env.fogColor.r) << "," << FormatFloat4(env.fogColor.g) << "," << FormatFloat4(env.fogColor.b) << "," << FormatFloat4(env.fogColor.a) << "\"\n";
        }
        if (e.collision2D.has_value()) {
            const auto& c = *e.collision2D;
            const char* shStr = (c.shapeKind == 1) ? "Circle" : (c.shapeKind == 2 ? "Capsule" : "Box");
            const char* rlStr = (c.role == 1) ? "Hitbox" : (c.role == 2 ? "Hurtbox" : (c.role == 3 ? "Trigger" : "Body"));
            out << "card.add=\"Collision2D\"\n"
                << "prop.Collision2D.Shape=\"" << shStr << "\"\n"
                << "prop.Collision2D.Role=\"" << rlStr << "\"\n"
                << "prop.Collision2D.HalfExtents=\"" << FormatFloat4(c.halfExtents.x) << "," << FormatFloat4(c.halfExtents.y) << "\"\n"
                << "prop.Collision2D.Radius=\"" << FormatFloat4(c.radius) << "\"\n"
                << "prop.Collision2D.Offset=\"" << FormatFloat4(c.offset.x) << "," << FormatFloat4(c.offset.y) << "\"\n"
                << "prop.Collision2D.IsTrigger=\"" << (c.isTrigger ? "true" : "false") << "\"\n"
                << "prop.Collision2D.Disabled=\"" << (c.disabled ? "true" : "false") << "\"\n"
                << "prop.Collision2D.OneWayCollision=\"" << (c.oneWayCollision ? "true" : "false") << "\"\n"
                << "prop.Collision2D.LayerMask=\"" << c.layerMask << "\"\n";
        }
        if (e.collider3D.has_value()) {
            const auto& c = *e.collider3D;
            const char* shapeStr = "Box";
            if (c.shapeKind == 1) shapeStr = "Sphere";
            else if (c.shapeKind == 2) shapeStr = "Capsule";
            out << "card.add=\"Collider3D\"\n"
                << "prop.Collider3D.Shape=\"" << shapeStr << "\"\n"
                << "prop.Collider3D.HalfExtents=\"" << FormatFloat4(c.halfExtents.x) << "," << FormatFloat4(c.halfExtents.y) << "," << FormatFloat4(c.halfExtents.z) << "\"\n"
                << "prop.Collider3D.Offset=\"" << FormatFloat4(c.offset.x) << "," << FormatFloat4(c.offset.y) << "," << FormatFloat4(c.offset.z) << "\"\n"
                << "prop.Collider3D.IsTrigger=\"" << (c.isTrigger ? "true" : "false") << "\"\n"
                << "prop.Collider3D.LayerMask=\"" << c.layerMask << "\"\n";
        }
        if (e.rigidBody2D.has_value()) {
            const auto& rb = *e.rigidBody2D;
            out << "card.add=\"RigidBody2D\"\n"
                << "prop.RigidBody2D.BodyType=\"" << (rb.bodyType == 0 ? "Static" : (rb.bodyType == 2 ? "Kinematic" : "Dynamic")) << "\"\n"
                << "prop.RigidBody2D.Mass=\"" << FormatFloat4(rb.mass) << "\"\n"
                << "prop.RigidBody2D.GravityScale=\"" << FormatFloat4(rb.gravityScale) << "\"\n"
                << "prop.RigidBody2D.LinearDamping=\"" << FormatFloat4(rb.linearDamping) << "\"\n"
                << "prop.RigidBody2D.Restitution=\"" << FormatFloat4(rb.restitution) << "\"\n"
                << "prop.RigidBody2D.Friction=\"" << FormatFloat4(rb.friction) << "\"\n"
                << "prop.RigidBody2D.FixedRotation=\"" << (rb.fixedRotation ? "true" : "false") << "\"\n";
        }
        if (e.rigidBody3D.has_value()) {
            const auto& rb = *e.rigidBody3D;
            out << "card.add=\"RigidBody3D\"\n"
                << "prop.RigidBody3D.BodyType=\"" << (rb.bodyType == 0 ? "Static" : (rb.bodyType == 2 ? "Kinematic" : "Dynamic")) << "\"\n"
                << "prop.RigidBody3D.Mass=\"" << FormatFloat4(rb.mass) << "\"\n"
                << "prop.RigidBody3D.GravityScale=\"" << FormatFloat4(rb.gravityScale) << "\"\n"
                << "prop.RigidBody3D.LinearDamping=\"" << FormatFloat4(rb.linearDamping) << "\"\n"
                << "prop.RigidBody3D.Restitution=\"" << FormatFloat4(rb.restitution) << "\"\n"
                << "prop.RigidBody3D.Friction=\"" << FormatFloat4(rb.friction) << "\"\n"
                << "prop.RigidBody3D.FreezeRotation=\"" << (rb.freezeRotation ? "true" : "false") << "\"\n";
        }
        if (e.audioSource.has_value()) {
            const auto& as = *e.audioSource;
            out << "card.add=\"AudioSource\"\n"
                << "prop.AudioSource.ClipPath=" << EscapeString(as.clipPath) << "\n"
                << "prop.AudioSource.Volume=\"" << FormatFloat4(as.volume) << "\"\n"
                << "prop.AudioSource.Pitch=\"" << FormatFloat4(as.pitch) << "\"\n"
                << "prop.AudioSource.Loop=\"" << (as.loop ? "true" : "false") << "\"\n"
                << "prop.AudioSource.PlayOnStart=\"" << (as.playOnStart ? "true" : "false") << "\"\n"
                << "prop.AudioSource.Spatial3D=\"" << (as.spatial3D ? "true" : "false") << "\"\n"
                << "prop.AudioSource.MaxDistance=\"" << FormatFloat4(as.maxDistance) << "\"\n";
        }
        if (e.audioListener.has_value()) {
            const auto& al = *e.audioListener;
            out << "card.add=\"AudioListener\"\n"
                << "prop.AudioListener.Primary=\"" << (al.primary ? "true" : "false") << "\"\n"
                << "prop.AudioListener.MasterVolume=\"" << FormatFloat4(al.masterVolume) << "\"\n";
        }
        if (e.sequencerPlayer.has_value()) {
            const auto& sp = *e.sequencerPlayer;
            out << "card.add=\"SequencerPlayer\"\n"
                << "prop.SequencerPlayer.ClipPath=" << EscapeString(sp.clipPath) << "\n"
                << "prop.SequencerPlayer.PlayOnStart=\"" << (sp.playOnStart ? "true" : "false") << "\"\n"
                << "prop.SequencerPlayer.Loop=\"" << (sp.loop ? "true" : "false") << "\"\n"
                << "prop.SequencerPlayer.Speed=\"" << FormatFloat4(sp.speed) << "\"\n";
        }
        if (e.uiDocumentMount.has_value()) {
            const auto& ui = *e.uiDocumentMount;
            out << "card.add=\"UiDocumentMount\"\n"
                << "prop.UiDocumentMount.XamlPath=" << EscapeString(ui.xamlPath) << "\n";
            if (!ui.controllerClass.empty()) {
                out << "prop.UiDocumentMount.ControllerClass=" << EscapeString(ui.controllerClass) << "\n";
            }
            out << "prop.UiDocumentMount.WorldSpace=\"" << (ui.worldSpace ? "true" : "false") << "\"\n"
                << "prop.UiDocumentMount.WorldSize=\"" << FormatFloat4(ui.worldSize.x) << "," << FormatFloat4(ui.worldSize.y) << "\"\n"
                << "prop.UiDocumentMount.PixelsPerUnit=\"" << FormatFloat4(ui.pixelsPerUnit) << "\"\n"
                << "prop.UiDocumentMount.DepthOcclude=\"" << (ui.depthOcclude ? "true" : "false") << "\"\n"
                << "prop.UiDocumentMount.Interactable=\"" << (ui.interactable ? "true" : "false") << "\"\n";
        }
        if (e.motionScene.has_value()) {
            const auto& ms = *e.motionScene;
            out << "card.add=\"MotionScene\"\n"
                << "prop.MotionScene.Source=" << EscapeString(ms.sourcePath) << "\n"
                << "prop.MotionScene.StateMachine=" << EscapeString(ms.stateMachine) << "\n"
                << "prop.MotionScene.AutoPlay=\"" << (ms.autoPlay ? "true" : "false") << "\"\n"
                << "prop.MotionScene.Speed=\"" << FormatFloat4(ms.speed) << "\"\n"
                << "prop.MotionScene.PixelsPerUnit=\"" << FormatFloat4(ms.pixelsPerUnit) << "\"\n"
                << "prop.MotionScene.WorldSpace3D=\"" << (ms.worldSpace3D ? "true" : "false") << "\"\n"
                << "prop.MotionScene.SyncHitboxes=\"" << (ms.syncHitboxesToPhysics ? "true" : "false") << "\"\n";
        }
        if (e.animator2D.has_value()) {
            const auto& a2 = *e.animator2D;
            out << "card.add=\"Animator2D\"\n"
                << "prop.Animator2D.ControllerPath=" << EscapeString(a2.controllerPath) << "\n"
                << "prop.Animator2D.InitialState=" << EscapeString(a2.initialState) << "\n"
                << "prop.Animator2D.AutoPlay=\"" << (a2.autoPlay ? "true" : "false") << "\"\n"
                << "prop.Animator2D.Speed=\"" << FormatFloat4(a2.speed) << "\"\n"
                << "prop.Animator2D.DirectionIndex=\"" << a2.directionIndex << "\"\n"
                << "prop.Animator2D.SyncSpriteRenderer=\"" << (a2.syncSpriteRenderer ? "true" : "false") << "\"\n"
                << "prop.Animator2D.SyncHitboxes=\"" << (a2.syncHitboxesToPhysics ? "true" : "false") << "\"\n"
                << "prop.Animator2D.PixelsPerUnit=\"" << FormatFloat4(a2.pixelsPerUnit) << "\"\n";
        }
        if (e.socket2D.has_value()) {
            const auto& sm = *e.socket2D;
            out << "card.add=\"Socket2D\"\n"
                << "prop.Socket2D.SocketName=" << EscapeString(sm.socketName) << "\n"
                << "prop.Socket2D.SortingOrderOffset=\"" << sm.sortingOrderOffset << "\"\n"
                << "prop.Socket2D.SyncRotation=\"" << (sm.syncRotation ? "true" : "false") << "\"\n"
                << "prop.Socket2D.SyncFlip=\"" << (sm.syncFlip ? "true" : "false") << "\"\n"
                << "prop.Socket2D.InheritVisibility=\"" << (sm.inheritVisibility ? "true" : "false") << "\"\n"
                << "prop.Socket2D.InheritMaskTint=\"" << (sm.inheritMaskTint ? "true" : "false") << "\"\n"
                << "prop.Socket2D.TriggerEvent=" << EscapeString(sm.triggerEvent) << "\n";
        }
        if (e.characterBody2D.has_value()) {
            const auto& cb = *e.characterBody2D;
            out << "card.add=\"CharacterBody2D\"\n"
                << "prop.CharacterBody2D.MaxSlopeAngle=\"" << FormatFloat4(cb.maxSlopeAngleDeg) << "\"\n"
                << "prop.CharacterBody2D.FloorSnapLength=\"" << FormatFloat4(cb.floorSnapLength) << "\"\n"
                << "prop.CharacterBody2D.CoyoteTime=\"" << FormatFloat4(cb.coyoteTimeSec) << "\"\n"
                << "prop.CharacterBody2D.OneWayCollision=\"" << (cb.oneWayCollision ? "true" : "false") << "\"\n";
        }
        if (e.pointLight2D.has_value()) {
            const auto& pl = *e.pointLight2D;
            out << "card.add=\"PointLight2D\"\n"
                << "prop.PointLight2D.Color=\"" << FormatFloat4(pl.color.r) << "," << FormatFloat4(pl.color.g) << ","
                << FormatFloat4(pl.color.b) << "," << FormatFloat4(pl.color.a) << "\"\n"
                << "prop.PointLight2D.Intensity=\"" << FormatFloat4(pl.intensity) << "\"\n"
                << "prop.PointLight2D.Radius=\"" << FormatFloat4(pl.radius) << "\"\n"
                << "prop.PointLight2D.HeightZ=\"" << FormatFloat4(pl.heightZ) << "\"\n";
        }
        if (e.particleEmitter2D.has_value()) {
            const auto& pe = *e.particleEmitter2D;
            out << "card.add=\"ParticleEmitter2D\"\n"
                << "prop.ParticleEmitter2D.StartColor=\"" << FormatFloat4(pe.startColor.r) << "," << FormatFloat4(pe.startColor.g) << "," << FormatFloat4(pe.startColor.b) << "," << FormatFloat4(pe.startColor.a) << "\"\n"
                << "prop.ParticleEmitter2D.EndColor=\"" << FormatFloat4(pe.endColor.r) << "," << FormatFloat4(pe.endColor.g) << "," << FormatFloat4(pe.endColor.b) << "," << FormatFloat4(pe.endColor.a) << "\"\n"
                << "prop.ParticleEmitter2D.EmissionRate=\"" << FormatFloat4(pe.emissionRate) << "\"\n"
                << "prop.ParticleEmitter2D.Lifetime=\"" << FormatFloat4(pe.lifetime) << "\"\n"
                << "prop.ParticleEmitter2D.Speed=\"" << FormatFloat4(pe.speed) << "\"\n"
                << "prop.ParticleEmitter2D.SpreadDeg=\"" << FormatFloat4(pe.spreadDeg) << "\"\n"
                << "prop.ParticleEmitter2D.StartSize=\"" << FormatFloat4(pe.startSize) << "\"\n"
                << "prop.ParticleEmitter2D.EndSize=\"" << FormatFloat4(pe.endSize) << "\"\n"
                << "prop.ParticleEmitter2D.GravityY=\"" << FormatFloat4(pe.gravityY) << "\"\n"
                << "prop.ParticleEmitter2D.Emitting=\"" << (pe.emitting ? "true" : "false") << "\"\n"
                << "prop.ParticleEmitter2D.TexturePath=" << EscapeString(pe.texturePath) << "\n"
                << "prop.ParticleEmitter2D.SliceNamesCsv=" << EscapeString(pe.sliceNamesCsv) << "\n"
                << "prop.ParticleEmitter2D.FrameFps=\"" << FormatFloat4(pe.frameFps) << "\"\n"
                << "prop.ParticleEmitter2D.BlendMode=\"" << pe.blendMode << "\"\n"
                << "prop.ParticleEmitter2D.SortingOrder=\"" << pe.sortingOrder << "\"\n"
                << "prop.ParticleEmitter2D.IntervalJitter=\"" << FormatFloat4(pe.intervalJitter) << "\"\n"
                << "prop.ParticleEmitter2D.BurstCount=\"" << pe.burstCount << "\"\n";
        }
        if (e.particleEmitter3D.has_value()) {
            const auto& pe = *e.particleEmitter3D;
            out << "card.add=\"ParticleEmitter3D\"\n"
                << "prop.ParticleEmitter3D.StartColor=\"" << FormatFloat4(pe.startColor.r) << "," << FormatFloat4(pe.startColor.g) << "," << FormatFloat4(pe.startColor.b) << "," << FormatFloat4(pe.startColor.a) << "\"\n"
                << "prop.ParticleEmitter3D.EndColor=\"" << FormatFloat4(pe.endColor.r) << "," << FormatFloat4(pe.endColor.g) << "," << FormatFloat4(pe.endColor.b) << "," << FormatFloat4(pe.endColor.a) << "\"\n"
                << "prop.ParticleEmitter3D.EmissionRate=\"" << FormatFloat4(pe.emissionRate) << "\"\n"
                << "prop.ParticleEmitter3D.Lifetime=\"" << FormatFloat4(pe.lifetime) << "\"\n"
                << "prop.ParticleEmitter3D.Speed=\"" << FormatFloat4(pe.speed) << "\"\n"
                << "prop.ParticleEmitter3D.SpreadDeg=\"" << FormatFloat4(pe.spreadDeg) << "\"\n"
                << "prop.ParticleEmitter3D.StartSize=\"" << FormatFloat4(pe.startSize) << "\"\n"
                << "prop.ParticleEmitter3D.EndSize=\"" << FormatFloat4(pe.endSize) << "\"\n"
                << "prop.ParticleEmitter3D.GravityY=\"" << FormatFloat4(pe.gravityY) << "\"\n"
                << "prop.ParticleEmitter3D.WorldSpace=\"" << (pe.worldSpace ? "true" : "false") << "\"\n"
                << "prop.ParticleEmitter3D.Emitting=\"" << (pe.emitting ? "true" : "false") << "\"\n";
        }
        if (e.animator3D.has_value()) {
            const auto& an = *e.animator3D;
            out << "card.add=\"Animator3D\"\n"
                << "prop.Animator3D.ClipName=" << EscapeString(an.clipName) << "\n"
                << "prop.Animator3D.Speed=\"" << FormatFloat4(an.speed) << "\"\n"
                << "prop.Animator3D.Playing=\"" << (an.playing ? "true" : "false") << "\n"
                << "prop.Animator3D.Loop=\"" << (an.loop ? "true" : "false") << "\n"
                << "prop.Animator3D.BlendDuration=\"" << FormatFloat4(an.blendDuration) << "\"\n";
            if (!an.attachBoneName.empty()) out << "prop.Animator3D.AttachBoneName=" << EscapeString(an.attachBoneName) << "\n";
            if (an.attachChildEntityId != 0u) out << "prop.Animator3D.AttachChildEntityId=\"" << an.attachChildEntityId << "\"\n";
        }
        if (e.characterBody3D.has_value()) {
            const auto& cb = *e.characterBody3D;
            out << "card.add=\"CharacterBody3D\"\n"
                << "prop.CharacterBody3D.Radius=\"" << FormatFloat4(cb.radius) << "\"\n"
                << "prop.CharacterBody3D.Height=\"" << FormatFloat4(cb.height) << "\"\n"
                << "prop.CharacterBody3D.MaxSlopeAngle=\"" << FormatFloat4(cb.maxSlopeAngleDeg) << "\"\n"
                << "prop.CharacterBody3D.StepHeight=\"" << FormatFloat4(cb.stepHeight) << "\"\n"
                << "prop.CharacterBody3D.FloorSnapLength=\"" << FormatFloat4(cb.floorSnapLength) << "\"\n"
                << "prop.CharacterBody3D.CoyoteTime=\"" << FormatFloat4(cb.coyoteTimeSec) << "\"\n";
        }
        if (e.navAgent3D.has_value()) {
            const auto& na = *e.navAgent3D;
            out << "card.add=\"NavAgent3D\"\n"
                << "prop.NavAgent3D.TargetPosition=\"" << FormatFloat4(na.targetPosition.x) << ","
                << FormatFloat4(na.targetPosition.y) << "," << FormatFloat4(na.targetPosition.z) << "\"\n"
                << "prop.NavAgent3D.MoveSpeed=\"" << FormatFloat4(na.moveSpeed) << "\"\n"
                << "prop.NavAgent3D.Acceleration=\"" << FormatFloat4(na.acceleration) << "\"\n"
                << "prop.NavAgent3D.StoppingDistance=\"" << FormatFloat4(na.stoppingDistance) << "\"\n"
                << "prop.NavAgent3D.AvoidanceRadius=\"" << FormatFloat4(na.avoidanceRadius) << "\"\n"
                << "prop.NavAgent3D.AutoRepath=\"" << (na.autoRepath ? "true" : "false") << "\"\n"
                << "prop.NavAgent3D.Enabled=\"" << (na.enabled ? "true" : "false") << "\"\n";
        }
        for (const auto& sig : e.signals) {
            out << "signal.begin=1\n"
                << "signal.src_comp=" << EscapeString(sig.sourceComponent) << "\n"
                << "signal.name=" << EscapeString(sig.signalName) << "\n"
                << "signal.target_id=" << sig.targetEntityId << "\n"
                << "signal.target_comp=" << EscapeString(sig.targetComponent) << "\n"
                << "signal.target_method=" << EscapeString(sig.targetMethod) << "\n";
        }
        for (const auto& sc : e.scripts) {
            out << "script.begin=" << EscapeString(sc.canonicalTypeName) << "," << (sc.enabled ? "true" : "false") << "\n";
            for (const auto& [k, v] : sc.properties) {
                out << "script.prop." << k << "=" << v.SerializeInline() << "\n";
            }
        }
        if (e.prefabInstance.has_value()) {
            const auto& pf = *e.prefabInstance;
            out << "prefab.guid=" << pf.prefabGuid.toString() << "\n"
                << "prefab.path=" << EscapeString(pf.prefabPath) << "\n";
            for (const auto& [ovKey, ovVal] : pf.overrides) {
                out << "prefab.override." << ovKey << "=" << ovVal.SerializeInline() << "\n";
            }
        }
    }
    return out.str();
}

bool SceneDocument::ParseFromText(std::string_view text, std::string* outError) {
    entities_.clear();
    idToIndex_.clear();
    nextEntityId_ = 1;

    EntityRecord* cur = nullptr;
    bool sawHeader = false;

    std::size_t lineStart = 0;
    int lineNum = 0;
    while (lineStart <= text.size()) {
        const std::size_t nl = text.find('\n', lineStart);
        std::string_view line = nl == std::string_view::npos
            ? text.substr(lineStart)
            : text.substr(lineStart, nl - lineStart);
        lineStart = nl == std::string_view::npos ? text.size() + 1u : nl + 1u;
        ++lineNum;

        line = Trim(line);
        if (line.empty() || line.front() == '#') continue;

        if (line.rfind("@aero-scene", 0) == 0) {
            sawHeader = true;
            const std::size_t guidPos = line.find("guid=");
            if (guidPos != std::string_view::npos) {
                std::string_view rest = line.substr(guidPos + 5u);
                const std::size_t sp = rest.find(' ');
                const std::string_view gStr = sp == std::string_view::npos ? rest : rest.substr(0, sp);
                if (auto parsedGuid = realscript::text::AssetGuid::parse(gStr)) {
                    guid_ = *parsedGuid;
                }
            }
            const std::size_t namePos = line.find("name=");
            if (namePos != std::string_view::npos) {
                std::string parsedName;
                if (UnescapeString(line.substr(namePos + 5u), parsedName)) {
                    sceneName_ = std::move(parsedName);
                }
            }
            continue;
        }

        if (line.front() == '[' && line.back() == ']') {
            const std::size_t idPos = line.find("id=");
            if (idPos == std::string_view::npos) {
                if (outError) *outError = "Line " + std::to_string(lineNum) + ": malformed [entity] header";
                return false;
            }
            std::uint64_t eid = 0;
            std::string_view idRest = line.substr(idPos + 3u, line.size() - idPos - 4u);
            const std::size_t spAfterId = idRest.find_first_of(" \t");
            const std::string_view idSv = (spAfterId == std::string_view::npos) ? idRest : idRest.substr(0, spAfterId);
            if (!ParseU64Sv(idSv, eid) || eid == 0) {
                if (outError) *outError = "Line " + std::to_string(lineNum) + ": invalid entity id";
                return false;
            }
            cur = &CreateEntity("Entity", 0, eid);
            const std::string_view hdrInner = line.substr(1u, line.size() - 2u);
            auto parseHdrBool = [&](std::string_view attrKey, bool& dst) {
                const std::size_t p = hdrInner.find(attrKey);
                if (p == std::string_view::npos) return;
                std::string_view r = hdrInner.substr(p + attrKey.size());
                const std::size_t sp = r.find_first_of(" \t");
                if (sp != std::string_view::npos) r = r.substr(0, sp);
                dst = (r == "true" || r == "1");
            };
            parseHdrBool("active=", cur->active);
            parseHdrBool("locked=", cur->locked);
            if (const std::size_t np = hdrInner.find("name=\""); np != std::string_view::npos) {
                const std::size_t endQ = hdrInner.find('"', np + 6u);
                if (endQ != std::string_view::npos) {
                    (void)UnescapeString(hdrInner.substr(np + 5u, endQ - (np + 5u) + 1u), cur->name);
                }
            }
            if (const std::size_t up = hdrInner.find("unique_name=\""); up != std::string_view::npos) {
                const std::size_t endQ = hdrInner.find('"', up + 13u);
                if (endQ != std::string_view::npos) {
                    (void)UnescapeString(hdrInner.substr(up + 12u, endQ - (up + 12u) + 1u), cur->uniqueName);
                }
            }
            if (const std::size_t pp = hdrInner.find("parent="); pp != std::string_view::npos) {
                std::string_view pr = hdrInner.substr(pp + 7u);
                const std::size_t sp = pr.find_first_of(" \t");
                if (sp != std::string_view::npos) pr = pr.substr(0, sp);
                (void)ParseU64Sv(pr, cur->parentId);
            }
            continue;
        }

        if (!cur) continue;
        const std::size_t eq = line.find('=');
        if (eq == std::string_view::npos) continue;
        const std::string_view key = Trim(line.substr(0, eq));
        const std::string_view val = Trim(line.substr(eq + 1u));

        if (key == "name") { (void)UnescapeString(val, cur->name); }
        else if (key == "unique_name") { (void)UnescapeString(val, cur->uniqueName); }
        else if (key == "parent") { (void)ParseU64Sv(val, cur->parentId); }
        else if (key == "active") { cur->active = (val == "true" || val == "1"); }
        else if (key == "locked") { cur->locked = (val == "true" || val == "1"); }
        else if (key == "pos") {
            const auto p = SplitCsv(val);
            double x = 0, y = 0, z = 0;
            if (p.size() >= 3u && ParseDoubleSv(p[0], x) && ParseDoubleSv(p[1], y) && ParseDoubleSv(p[2], z)) {
                cur->localTransform.position = {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};
            }
        } else if (key == "rot") {
            const auto p = SplitCsv(val);
            double x = 0, y = 0, z = 0;
            if (p.size() >= 3u && ParseDoubleSv(p[0], x) && ParseDoubleSv(p[1], y) && ParseDoubleSv(p[2], z)) {
                cur->localTransform.rotationEulerDeg = {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};
            }
        } else if (key == "scale") {
            const auto p = SplitCsv(val);
            double x = 1, y = 1, z = 1;
            if (p.size() >= 3u && ParseDoubleSv(p[0], x) && ParseDoubleSv(p[1], y) && ParseDoubleSv(p[2], z)) {
                cur->localTransform.scale = {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};
            }
        } else if (key.rfind("camera.", 0) == 0) {
            if (!cur->camera.has_value()) cur->camera.emplace();
            double dv = 0;
            std::int64_t iv = 0;
            if (key == "camera.projection" && ParseI64Sv(val, iv)) cur->camera->projection = static_cast<CameraProjectionKind>(iv);
            else if (key == "camera.fov" && ParseDoubleSv(val, dv)) cur->camera->fovDegrees = static_cast<float>(dv);
            else if (key == "camera.ortho_half_h" && ParseDoubleSv(val, dv)) cur->camera->orthoHalfHeight = static_cast<float>(dv);
            else if (key == "camera.near" && ParseDoubleSv(val, dv)) cur->camera->nearPlane = static_cast<float>(dv);
            else if (key == "camera.far" && ParseDoubleSv(val, dv)) cur->camera->farPlane = static_cast<float>(dv);
            else if (key == "camera.primary") cur->camera->isPrimary = (val == "true");
        } else if (key.rfind("sprite2d.", 0) == 0) {
            if (!cur->sprite2D.has_value()) cur->sprite2D.emplace();
            if (key == "sprite2d.tex_guid") { if (auto g = realscript::text::AssetGuid::parse(val)) cur->sprite2D->textureGuid = *g; }
            else if (key == "sprite2d.tex_path") { (void)UnescapeString(val, cur->sprite2D->texturePath); }
            else if (key == "sprite2d.normal_path") { (void)UnescapeString(val, cur->sprite2D->normalMapPath); }
            else if (key == "sprite2d.emissive_path") { (void)UnescapeString(val, cur->sprite2D->emissiveMapPath); }
            else if (key == "sprite2d.color") { (void)ParseColorCsv(val, cur->sprite2D->color); }
            else if (key == "sprite2d.mask_tint") { (void)ParseColorCsv(val, cur->sprite2D->maskTint); }
            else if (key == "sprite2d.size") {
                const auto p = SplitCsv(val);
                double w = 1, h = 1;
                if (p.size() >= 2u && ParseDoubleSv(p[0], w) && ParseDoubleSv(p[1], h)) {
                    cur->sprite2D->size = {static_cast<float>(w), static_cast<float>(h)};
                }
            } else if (key == "sprite2d.order") {
                std::int64_t iv = 0;
                if (ParseI64Sv(val, iv)) cur->sprite2D->sortingOrder = static_cast<int>(iv);
            }
        } else if (key.rfind("tilemap2d.", 0) == 0) {
            if (!cur->tilemap2D.has_value()) cur->tilemap2D.emplace();
            if (key == "tilemap2d.dims") {
                const auto p = SplitCsv(val);
                std::int64_t w = 8, h = 4;
                double ts = 1.0;
                if (p.size() >= 3u && ParseI64Sv(p[0], w) && ParseI64Sv(p[1], h) && ParseDoubleSv(p[2], ts)) {
                    cur->tilemap2D->width = static_cast<int>(w);
                    cur->tilemap2D->height = static_cast<int>(h);
                    cur->tilemap2D->tileSize = static_cast<float>(ts);
                }
            } else if (key == "tilemap2d.color") { (void)ParseColorCsv(val, cur->tilemap2D->tileColor); }
            else if (key == "tilemap2d.tileset_guid") {
                if (auto g = realscript::text::AssetGuid::parse(val)) cur->tilemap2D->tilesetGuid = *g;
            } else if (key == "tilemap2d.tileset_path") {
                (void)UnescapeString(val, cur->tilemap2D->tilesetPath);
            } else if (key == "tilemap2d.tileset_grid") {
                const auto p = SplitCsv(val);
                std::int64_t cols = 4, rows = 4;
                if (p.size() >= 2u && ParseI64Sv(p[0], cols) && ParseI64Sv(p[1], rows)) {
                    cur->tilemap2D->tilesetCols = std::clamp(static_cast<int>(cols), 1, 64);
                    cur->tilemap2D->tilesetRows = std::clamp(static_cast<int>(rows), 1, 64);
                }
            } else if (key == "tilemap2d.active_layer") {
                std::int64_t lv = 0;
                if (ParseI64Sv(val, lv)) cur->tilemap2D->activeLayerIndex = std::max(0, static_cast<int>(lv));
            } else if (key == "tilemap2d.cells") {
                cur->tilemap2D->cells.clear();
                if (!val.empty()) {
                    for (std::string_view cellSv : SplitCsv(val)) {
                        std::int64_t cv = 0;
                        if (ParseI64Sv(cellSv, cv)) cur->tilemap2D->cells.push_back(static_cast<int>(cv));
                    }
                }
            } else if (key == "tilemap2d.layer") {
                const std::size_t bar = val.rfind('|');
                if (bar != std::string_view::npos) {
                    const std::string_view meta = val.substr(0u, bar);
                    const std::string_view cellsSv = val.substr(bar + 1u);
                    const std::size_t c1 = meta.find(',');
                    const std::size_t c2 = (c1 == std::string_view::npos) ? std::string_view::npos : meta.find(',', c1 + 1u);
                    const std::size_t c3 = (c2 == std::string_view::npos) ? std::string_view::npos : meta.find(',', c2 + 1u);
                    if (c1 != std::string_view::npos && c2 != std::string_view::npos && c3 != std::string_view::npos) {
                        std::int64_t idx = 0, vis = 1, order = 0;
                        if (ParseI64Sv(meta.substr(0u, c1), idx) &&
                            ParseI64Sv(meta.substr(c1 + 1u, c2 - c1 - 1u), vis) &&
                            ParseI64Sv(meta.substr(c2 + 1u, c3 - c2 - 1u), order)) {
                            const int layerIdx = std::clamp(static_cast<int>(idx), 0, 15);
                            cur->tilemap2D->EnsureLayerCount(layerIdx + 1);
                            auto& layer = cur->tilemap2D->layers[static_cast<std::size_t>(layerIdx)];
                            layer.visible = (vis != 0);
                            layer.sortingOrder = static_cast<int>(order);
                            (void)UnescapeString(meta.substr(c3 + 1u), layer.name);
                            layer.cells.clear();
                            if (!cellsSv.empty()) {
                                for (std::string_view cellSv : SplitCsv(cellsSv)) {
                                    std::int64_t cv = 0;
                                    if (ParseI64Sv(cellSv, cv)) layer.cells.push_back(static_cast<int>(cv));
                                }
                            }
                            if (layerIdx == 0) {
                                cur->tilemap2D->cells = layer.cells;
                            }
                        }
                    }
                }
            }
        } else if (key.rfind("mesh3d.", 0) == 0) {
            if (!cur->mesh3D.has_value()) cur->mesh3D.emplace();
            double dv = 0;
            std::int64_t iv = 0;
            if (key == "mesh3d.primitive" && ParseI64Sv(val, iv)) cur->mesh3D->primitive = static_cast<MeshPrimitiveKind>(iv);
            else if (key == "mesh3d.guid") { if (auto g = realscript::text::AssetGuid::parse(val)) cur->mesh3D->meshGuid = *g; }
            else if (key == "mesh3d.path") { (void)UnescapeString(val, cur->mesh3D->meshPath); }
            else if (key == "mesh3d.material") { (void)UnescapeString(val, cur->mesh3D->materialPath); }
            else if (key == "mesh3d.albedo") { (void)ParseColorCsv(val, cur->mesh3D->albedo); }
            else if (key == "mesh3d.metallic" && ParseDoubleSv(val, dv)) cur->mesh3D->metallic = static_cast<float>(dv);
            else if (key == "mesh3d.roughness" && ParseDoubleSv(val, dv)) cur->mesh3D->roughness = static_cast<float>(dv);
            else if (key == "mesh3d.unlit") cur->mesh3D->unlit = (val == "true");
        } else if (key.rfind("light3d.", 0) == 0) {
            if (!cur->dirLight3D.has_value()) cur->dirLight3D.emplace();
            double dv = 0;
            if (key == "light3d.color") { (void)ParseColorCsv(val, cur->dirLight3D->color); }
            else if (key == "light3d.intensity" && ParseDoubleSv(val, dv)) cur->dirLight3D->intensity = static_cast<float>(dv);
            else if (key == "light3d.shadows") cur->dirLight3D->castShadows = (val == "true");
        } else if (key.rfind("pointlight3d.", 0) == 0) {
            if (!cur->pointLight3D.has_value()) cur->pointLight3D.emplace();
            double dv = 0;
            if (key == "pointlight3d.color") { (void)ParseColorCsv(val, cur->pointLight3D->color); }
            else if (key == "pointlight3d.intensity" && ParseDoubleSv(val, dv)) cur->pointLight3D->intensity = static_cast<float>(dv);
            else if (key == "pointlight3d.range" && ParseDoubleSv(val, dv)) cur->pointLight3D->range = static_cast<float>(dv);
            else if (key == "pointlight3d.shadows") cur->pointLight3D->castShadows = (val == "true");
        } else if (key.rfind("spotlight3d.", 0) == 0) {
            if (!cur->spotLight3D.has_value()) cur->spotLight3D.emplace();
            double dv = 0;
            if (key == "spotlight3d.color") { (void)ParseColorCsv(val, cur->spotLight3D->color); }
            else if (key == "spotlight3d.intensity" && ParseDoubleSv(val, dv)) cur->spotLight3D->intensity = static_cast<float>(dv);
            else if (key == "spotlight3d.range" && ParseDoubleSv(val, dv)) cur->spotLight3D->range = static_cast<float>(dv);
            else if (key == "spotlight3d.inner_cone" && ParseDoubleSv(val, dv)) cur->spotLight3D->innerConeDeg = static_cast<float>(dv);
            else if (key == "spotlight3d.outer_cone" && ParseDoubleSv(val, dv)) cur->spotLight3D->outerConeDeg = static_cast<float>(dv);
        } else if (key.rfind("worldenv.", 0) == 0) {
            if (!cur->worldEnvironment.has_value()) cur->worldEnvironment.emplace();
            double dv = 0;
            if (key == "worldenv.sky_top") { (void)ParseColorCsv(val, cur->worldEnvironment->skyTop); }
            else if (key == "worldenv.sky_horizon") { (void)ParseColorCsv(val, cur->worldEnvironment->skyHorizon); }
            else if (key == "worldenv.ground") { (void)ParseColorCsv(val, cur->worldEnvironment->groundColor); }
            else if (key == "worldenv.fog_density" && ParseDoubleSv(val, dv)) cur->worldEnvironment->fogDensity = static_cast<float>(dv);
            else if (key == "worldenv.fog_color") { (void)ParseColorCsv(val, cur->worldEnvironment->fogColor); }
            else if (key == "worldenv.exposure" && ParseDoubleSv(val, dv)) cur->worldEnvironment->exposure = static_cast<float>(dv);
        } else if (key.rfind("collider2d.", 0) == 0) {
            if (!cur->collision2D.has_value()) cur->collision2D.emplace();
            if (key == "collider2d.extents") {
                const auto p = SplitCsv(val);
                double x = 0.5, y = 0.5;
                if (p.size() >= 2u && ParseDoubleSv(p[0], x) && ParseDoubleSv(p[1], y)) {
                    cur->collision2D->halfExtents = {static_cast<float>(x), static_cast<float>(y)};
                }
            } else if (key == "collider2d.offset") {
                const auto p = SplitCsv(val);
                double x = 0, y = 0;
                if (p.size() >= 2u && ParseDoubleSv(p[0], x) && ParseDoubleSv(p[1], y)) {
                    cur->collision2D->offset = {static_cast<float>(x), static_cast<float>(y)};
                }
            } else if (key == "collider2d.trigger") cur->collision2D->isTrigger = (val == "true");
            else if (key == "collider2d.layer") { std::uint64_t u = 1; if (ParseU64Sv(val, u)) cur->collision2D->layerMask = static_cast<std::uint32_t>(u); }
        } else if (key.rfind("collider3d.", 0) == 0) {
            if (!cur->collider3D.has_value()) cur->collider3D.emplace();
            std::int64_t iv = 0;
            if (key == "collider3d.shape" && ParseI64Sv(val, iv)) {
                cur->collider3D->shapeKind = std::clamp(static_cast<int>(iv), 0, 2);
            } else if (key == "collider3d.extents") {
                const auto p = SplitCsv(val);
                double x = 0.5, y = 0.5, z = 0.5;
                if (p.size() >= 3u && ParseDoubleSv(p[0], x) && ParseDoubleSv(p[1], y) && ParseDoubleSv(p[2], z)) {
                    cur->collider3D->halfExtents = {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};
                }
            } else if (key == "collider3d.offset") {
                const auto p = SplitCsv(val);
                double x = 0, y = 0, z = 0;
                if (p.size() >= 3u && ParseDoubleSv(p[0], x) && ParseDoubleSv(p[1], y) && ParseDoubleSv(p[2], z)) {
                    cur->collider3D->offset = {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};
                }
            } else if (key == "collider3d.trigger") cur->collider3D->isTrigger = (val == "true");
            else if (key == "collider3d.layer") { std::uint64_t u = 1; if (ParseU64Sv(val, u)) cur->collider3D->layerMask = static_cast<std::uint32_t>(u); }
        } else if (key.rfind("rb2d.", 0) == 0) {
            if (!cur->rigidBody2D.has_value()) cur->rigidBody2D.emplace();
            double dv = 0;
            std::int64_t iv = 0;
            if (key == "rb2d.type" && ParseI64Sv(val, iv)) cur->rigidBody2D->bodyType = static_cast<int>(iv);
            else if (key == "rb2d.mass" && ParseDoubleSv(val, dv)) cur->rigidBody2D->mass = static_cast<float>(dv);
            else if (key == "rb2d.gravity_scale" && ParseDoubleSv(val, dv)) cur->rigidBody2D->gravityScale = static_cast<float>(dv);
            else if (key == "rb2d.linear_damping" && ParseDoubleSv(val, dv)) cur->rigidBody2D->linearDamping = static_cast<float>(dv);
            else if (key == "rb2d.restitution" && ParseDoubleSv(val, dv)) cur->rigidBody2D->restitution = static_cast<float>(dv);
            else if (key == "rb2d.friction" && ParseDoubleSv(val, dv)) cur->rigidBody2D->friction = static_cast<float>(dv);
            else if (key == "rb2d.fixed_rotation") cur->rigidBody2D->fixedRotation = (val == "true");
        } else if (key.rfind("rb3d.", 0) == 0) {
            if (!cur->rigidBody3D.has_value()) cur->rigidBody3D.emplace();
            double dv = 0;
            std::int64_t iv = 0;
            if (key == "rb3d.type" && ParseI64Sv(val, iv)) cur->rigidBody3D->bodyType = static_cast<int>(iv);
            else if (key == "rb3d.mass" && ParseDoubleSv(val, dv)) cur->rigidBody3D->mass = static_cast<float>(dv);
            else if (key == "rb3d.gravity_scale" && ParseDoubleSv(val, dv)) cur->rigidBody3D->gravityScale = static_cast<float>(dv);
            else if (key == "rb3d.linear_damping" && ParseDoubleSv(val, dv)) cur->rigidBody3D->linearDamping = static_cast<float>(dv);
            else if (key == "rb3d.restitution" && ParseDoubleSv(val, dv)) cur->rigidBody3D->restitution = static_cast<float>(dv);
            else if (key == "rb3d.friction" && ParseDoubleSv(val, dv)) cur->rigidBody3D->friction = static_cast<float>(dv);
            else if (key == "rb3d.freeze_rotation") cur->rigidBody3D->freezeRotation = (val == "true");
        } else if (key.rfind("audio_src.", 0) == 0) {
            if (!cur->audioSource.has_value()) cur->audioSource.emplace();
            double dv = 0;
            if (key == "audio_src.clip") { (void)UnescapeString(val, cur->audioSource->clipPath); }
            else if (key == "audio_src.volume" && ParseDoubleSv(val, dv)) cur->audioSource->volume = static_cast<float>(dv);
            else if (key == "audio_src.pitch" && ParseDoubleSv(val, dv)) cur->audioSource->pitch = static_cast<float>(dv);
            else if (key == "audio_src.loop") cur->audioSource->loop = (val == "true");
            else if (key == "audio_src.play_on_start") cur->audioSource->playOnStart = (val == "true");
            else if (key == "audio_src.spatial3d") cur->audioSource->spatial3D = (val == "true");
            else if (key == "audio_src.max_dist" && ParseDoubleSv(val, dv)) cur->audioSource->maxDistance = static_cast<float>(dv);
        } else if (key.rfind("audio_listener.", 0) == 0) {
            if (!cur->audioListener.has_value()) cur->audioListener.emplace();
            double dv = 0;
            if (key == "audio_listener.primary") cur->audioListener->primary = (val == "true");
            else if (key == "audio_listener.master_volume" && ParseDoubleSv(val, dv)) cur->audioListener->masterVolume = static_cast<float>(dv);
        } else if (key.rfind("sequencer.", 0) == 0) {
            if (!cur->sequencerPlayer.has_value()) cur->sequencerPlayer.emplace();
            double dv = 0;
            if (key == "sequencer.clip") { (void)UnescapeString(val, cur->sequencerPlayer->clipPath); }
            else if (key == "sequencer.play_on_start" || key == "sequencer.playing") cur->sequencerPlayer->playOnStart = (val == "true" || val == "1");
            else if (key == "sequencer.loop") cur->sequencerPlayer->loop = (val == "true" || val == "1");
            else if (key == "sequencer.speed" && ParseDoubleSv(val, dv)) cur->sequencerPlayer->speed = static_cast<float>(dv);
        } else if (key == "signal.begin") {
            cur->signals.emplace_back();
        } else if (key.rfind("signal.", 0) == 0 && !cur->signals.empty()) {
            auto& sig = cur->signals.back();
            if (key == "signal.src_comp") { (void)UnescapeString(val, sig.sourceComponent); }
            else if (key == "signal.name") { (void)UnescapeString(val, sig.signalName); }
            else if (key == "signal.target_id") { (void)ParseU64Sv(val, sig.targetEntityId); }
            else if (key == "signal.target_comp") { (void)UnescapeString(val, sig.targetComponent); }
            else if (key == "signal.target_method") { (void)UnescapeString(val, sig.targetMethod); }
        } else if (key == "script.begin") {
            ScriptComponentData sc;
            std::size_t commaOutQuotes = std::string_view::npos;
            bool inQuotes = false;
            for (std::size_t ci = 0; ci < val.size(); ++ci) {
                if (val[ci] == '"' && (ci == 0 || val[ci - 1] != '\\')) inQuotes = !inQuotes;
                else if (val[ci] == ',' && !inQuotes) commaOutQuotes = ci;
            }
            if (commaOutQuotes != std::string_view::npos) {
                if (!UnescapeString(val.substr(0, commaOutQuotes), sc.canonicalTypeName)) {
                    sc.canonicalTypeName = std::string(Trim(val.substr(0, commaOutQuotes)));
                }
                sc.enabled = (Trim(val.substr(commaOutQuotes + 1u)) == "true");
            } else {
                if (!UnescapeString(val, sc.canonicalTypeName)) {
                    sc.canonicalTypeName = std::string(Trim(val));
                }
                sc.enabled = true;
            }
            if (!sc.canonicalTypeName.empty()) {
                cur->scripts.push_back(std::move(sc));
            }
        } else if (key.rfind("script.prop.", 0) == 0 && !cur->scripts.empty()) {
            ScenePropertyValue pv;
            if (ScenePropertyValue::ParseInline(val, pv)) {
                cur->scripts.back().properties[std::string(key.substr(12u))] = std::move(pv);
            }
        } else if (key.rfind("prefab.", 0) == 0) {
            if (!cur->prefabInstance.has_value()) cur->prefabInstance.emplace();
            if (key == "prefab.guid") { if (auto g = realscript::text::AssetGuid::parse(val)) cur->prefabInstance->prefabGuid = *g; }
            else if (key == "prefab.path") { (void)UnescapeString(val, cur->prefabInstance->prefabPath); }
            else if (key.rfind("prefab.override.", 0) == 0) {
                ScenePropertyValue pv;
                if (ScenePropertyValue::ParseInline(val, pv)) {
                    cur->prefabInstance->overrides[std::string(key.substr(16u))] = std::move(pv);
                }
            }
        } else if (key == "card.add") {
            std::string cid;
            if (!UnescapeString(val, cid)) cid = std::string(val);
            if (cid == "SpriteRenderer2D") cid = "Sprite2D";
            else if (cid == "BoxCollider2D" || cid == "Collider2D") cid = "Collision2D";
            else if (cid == "SocketMount" || cid == "SocketAttachment") cid = "Socket2D";
            else if (cid == "BoxCollider3D") cid = "Collider3D";
            if (cid != "Transform" && !HasComponentByName(*cur, cid)) {
                if (!AddComponentByName(*cur, cid)) {
                    // Treat non-built-in card as a RealScript component if not already attached
                    bool hasSc = false;
                    for (const auto& sc : cur->scripts) {
                        if (sc.canonicalTypeName == cid) { hasSc = true; break; }
                    }
                    if (!hasSc && cid.find("::") != std::string::npos) {
                        ScriptComponentData sc{};
                        sc.canonicalTypeName = cid;
                        sc.enabled = true;
                        cur->scripts.push_back(std::move(sc));
                    }
                }
            }
        } else if (key == "chunk.TilemapLayer") {
            std::string rawStr;
            if (!UnescapeString(val, rawStr)) rawStr = std::string(val);
            if (!cur->tilemapLayer.has_value()) cur->tilemapLayer.emplace();
            const std::size_t p1 = rawStr.find('|');
            if (p1 != std::string::npos) {
                const std::string coordStr = rawStr.substr(0u, p1);
                const std::size_t cm = coordStr.find(',');
                if (cm != std::string::npos) {
                    int cx = 0, cy = 0;
                    std::int64_t t64 = 0;
                    if (ParseI64Sv(coordStr.substr(0u, cm), t64)) cx = static_cast<int>(t64);
                    if (ParseI64Sv(coordStr.substr(cm + 1u), t64)) cy = static_cast<int>(t64);
                    const std::size_t p2 = rawStr.find('|', p1 + 1u);
                    const std::string idsBlob = (p2 == std::string::npos) ? rawStr.substr(p1 + 1u) : rawStr.substr(p1 + 1u, p2 - (p1 + 1u));
                    const std::string flagsBlob = (p2 == std::string::npos) ? std::string{} : rawStr.substr(p2 + 1u);
                    std::vector<int> ids;
                    if (ecs::BlobChunkCodec::DecodeIntGridRleBase64(idsBlob, ids)) {
                        TileChunk16 ch{};
                        ch.cx = cx;
                        ch.cy = cy;
                        for (std::size_t i = 0u; i < ids.size() && i < TileChunk16::kCellCount; ++i) {
                            ch.tileIds[i] = ids[i];
                        }
                        if (!flagsBlob.empty()) {
                            std::vector<int> flgs;
                            if (ecs::BlobChunkCodec::DecodeIntGridRleBase64(flagsBlob, flgs)) {
                                for (std::size_t i = 0u; i < flgs.size() && i < TileChunk16::kCellCount; ++i) {
                                    ch.flags[i] = static_cast<std::uint32_t>(flgs[i]);
                                }
                            }
                        }
                        if (!ch.IsEmpty()) {
                            cur->tilemapLayer->chunks[TilemapLayerComponent::PackChunkKey(cx, cy)] = std::move(ch);
                        }
                    }
                }
            }
        } else if (key == "navpoly.TilemapLayer") {
            std::string rawStr;
            if (!UnescapeString(val, rawStr)) rawStr = std::string(val);
            if (!cur->tilemapLayer.has_value()) cur->tilemapLayer.emplace();
            const std::size_t p1 = rawStr.find('|');
            const std::size_t p2 = (p1 != std::string::npos) ? rawStr.find('|', p1 + 1u) : std::string::npos;
            if (p1 != std::string::npos && p2 != std::string::npos) {
                const std::string coordStr = rawStr.substr(0u, p1);
                const std::size_t cm = coordStr.find(',');
                if (cm != std::string::npos) {
                    std::int64_t tx64 = 0, ty64 = 0;
                    if (ParseI64Sv(coordStr.substr(0u, cm), tx64) && ParseI64Sv(coordStr.substr(cm + 1u), ty64)) {
                        const std::string modeStr = rawStr.substr(p1 + 1u, p2 - (p1 + 1u));
                        const bool invert = (modeStr == "block" || modeStr == "1");
                        const auto ptsTok = SplitCsv(std::string_view(rawStr).substr(p2 + 1u));
                        std::vector<float> verts;
                        verts.reserve(ptsTok.size());
                        for (std::string_view t : ptsTok) {
                            double dv = 0.0;
                            if (ParseDoubleSv(t, dv)) verts.push_back(std::clamp(static_cast<float>(dv), 0.0f, 1.0f));
                        }
                        if (verts.size() >= 6u && (verts.size() % 2u) == 0u) {
                            cur->tilemapLayer->SetCellNavPolygon(static_cast<int>(tx64), static_cast<int>(ty64), invert, std::move(verts));
                        }
                    }
                }
            }
        } else if (key.rfind("blob.", 0) == 0) {
            const std::string_view rest = key.substr(5u);
            const std::size_t dot = rest.find('.');
            if (dot != std::string_view::npos) {
                const std::string_view compSv = rest.substr(0, dot);
                const std::string_view propSv = rest.substr(dot + 1u);
                std::string rawStr;
                if (!UnescapeString(val, rawStr)) rawStr = std::string(val);
                if (compSv == "Tilemap2D" && (propSv == "Cells" || propSv == "cells")) {
                    if (!cur->tilemap2D.has_value()) cur->tilemap2D.emplace();
                    (void)ecs::BlobChunkCodec::DecodeIntGridRleBase64(rawStr, cur->tilemap2D->cells);
                } else if (compSv == "TilemapLayer" && (propSv == "Cells" || propSv == "cells")) {
                    if (!cur->tilemapLayer.has_value()) cur->tilemapLayer.emplace();
                    (void)ecs::BlobChunkCodec::DecodeIntGridRleBase64(rawStr, cur->tilemapLayer->cells);
                }
            }
        } else if (key.rfind("prop.", 0) == 0) {
            const std::string_view rest = key.substr(5u);
            const std::size_t dot = rest.find('.');
            if (dot != std::string_view::npos) {
                std::string compName(rest.substr(0, dot));
                std::string propName(rest.substr(dot + 1u));
                if (compName == "SpriteRenderer2D") compName = "Sprite2D";
                else if (compName == "BoxCollider2D" || compName == "Collider2D") compName = "Collision2D";
                else if (compName == "SocketMount" || compName == "SocketAttachment") compName = "Socket2D";
                else if (compName == "BoxCollider3D") compName = "Collider3D";
                if (compName != "Transform" && !HasComponentByName(*cur, compName)) {
                    (void)AddComponentByName(*cur, compName);
                }
                std::string unq;
                if (!UnescapeString(val, unq)) unq = std::string(val);

                // Normalize v2 string/enum/vector representations into ScenePropertyValue
                auto applyV2Prop = [&]() {
                    if (compName == "Transform" ||
                        (compName == "Collider3D" && (propName == "HalfExtents" || propName == "Offset"))) {
                        const auto p = SplitCsv(unq);
                        double x = 0, y = 0, z = 0;
                        if (p.size() >= 3u && ParseDoubleSv(p[0], x) && ParseDoubleSv(p[1], y) && ParseDoubleSv(p[2], z)) {
                            (void)SetEntityProperty(*cur, compName + "/" + propName,
                                ScenePropertyValue(FloatVec3{static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)}));
                            return;
                        }
                    }
                    if (((compName == "Sprite2D" || compName == "AnimatedSprite2D") && (propName == "Size" || propName == "Pivot" || propName == "Offset")) ||
                        (compName == "Collision2D" && (propName == "HalfExtents" || propName == "Offset")) ||
                        (compName == "UiDocumentMount" && propName == "WorldSize")) {
                        const auto p = SplitCsv(unq);
                        double x = 0, y = 0;
                        if (p.size() >= 2u && ParseDoubleSv(p[0], x) && ParseDoubleSv(p[1], y)) {
                            (void)SetEntityProperty(*cur, compName + "/" + propName,
                                ScenePropertyValue(FloatVec2{static_cast<float>(x), static_cast<float>(y)}));
                            return;
                        }
                    }
                    if (compName == "CameraComponent" && propName == "Projection") {
                        const std::int64_t pj = (unq == "Orthographic2D" || unq == "1") ? 1 : 0;
                        (void)SetEntityProperty(*cur, compName + "/Projection", ScenePropertyValue(pj));
                        return;
                    }
                    if (compName == "MeshRenderer3D" && propName == "Primitive") {
                        std::int64_t pm = 0;
                        if (unq == "Sphere" || unq == "1") pm = 1;
                        else if (unq == "Plane" || unq == "2") pm = 2;
                        else if (unq == "ExternalGltf" || unq == "3") pm = 3;
                        (void)SetEntityProperty(*cur, "MeshRenderer3D/Primitive", ScenePropertyValue(pm));
                        return;
                    }
                    if (compName == "Collider3D" && propName == "Shape") {
                        std::int64_t sk = 0;
                        if (unq == "Sphere" || unq == "1") sk = 1;
                        else if (unq == "Capsule" || unq == "2") sk = 2;
                        (void)SetEntityProperty(*cur, "Collider3D/Shape", ScenePropertyValue(sk));
                        return;
                    }
                    if (compName == "SequencerPlayer" && propName == "Playing") {
                        propName = "PlayOnStart";
                    }
                    if ((compName == "RigidBody2D" || compName == "RigidBody3D") && propName == "BodyType") {
                        std::int64_t bt = 1;
                        if (unq == "Static" || unq == "0") bt = 0;
                        else if (unq == "Kinematic" || unq == "2") bt = 2;
                        (void)SetEntityProperty(*cur, compName + "/BodyType", ScenePropertyValue(bt));
                        return;
                    }
                    if ((compName == "Tilemap2D" || compName == "TilemapGrid" || compName == "TilemapLayer") && propName == "Columns") { propName = "Width"; }
                    else if ((compName == "Tilemap2D" || compName == "TilemapGrid" || compName == "TilemapLayer") && propName == "Rows") { propName = "Height"; }
                    else if ((compName == "Tilemap2D" || compName == "TilemapGrid" || compName == "TilemapLayer") && propName == "CellSize") { propName = "TileSize"; }
                    if (compName == "TilemapGrid" && propName == "GridShape") {
                        (void)SetEntityProperty(*cur, "TilemapGrid/GridShape", ScenePropertyValue(unq));
                        return;
                    }
                    if (compName == "TilemapLayer" && propName == "LayerKind") {
                        (void)SetEntityProperty(*cur, "TilemapLayer/LayerKind", ScenePropertyValue(unq));
                        return;
                    }
                    if (compName == "TilemapLayer" && propName == "LayerMode") {
                        (void)SetEntityProperty(*cur, "TilemapLayer/LayerMode", ScenePropertyValue(unq));
                        return;
                    }

                    if (unq == "true" || unq == "false") {
                        if (SetEntityProperty(*cur, compName + "/" + propName, ScenePropertyValue(unq == "true"))) return;
                    }
                    if (unq.find(',') == std::string::npos) {
                        double numVal = 0.0;
                        char* endp = nullptr;
                        numVal = std::strtod(unq.c_str(), &endp);
                        if (endp != unq.c_str()) {
                            while (*endp == ' ' || *endp == '\t' || *endp == '\r' || *endp == '\n') ++endp;
                            if (*endp == '\0' && std::isfinite(numVal)) {
                                if (SetEntityProperty(*cur, compName + "/" + propName, ScenePropertyValue(numVal))) return;
                            }
                        }
                    }
                    ScenePropertyValue inlineVal;
                    if (ScenePropertyValue::ParseInline(unq, inlineVal)) {
                        if (SetEntityProperty(*cur, compName + "/" + propName, inlineVal)) return;
                    }
                    (void)SetEntityProperty(*cur, compName + "/" + propName, ScenePropertyValue(unq));
                };
                applyV2Prop();
            }
        }
    }

    if (!sawHeader) {
        if (outError) *outError = "Missing @aero-scene header";
        return false;
    }
    RebuildIndex();
    return true;
}

bool SceneDocument::SaveToFile(const std::filesystem::path& path, std::string* outError) const {
    std::error_code ec;
    if (path.has_parent_path()) {
        std::filesystem::create_directories(path.parent_path(), ec);
    }
    std::ofstream out(path, std::ios::binary);
    if (!out.is_open()) {
        if (outError) *outError = "Cannot open scene file for writing: " + path.string();
        return false;
    }
    const std::string text = SerializeToText();
    out.write(text.data(), static_cast<std::streamsize>(text.size()));
    return out.good();
}

bool SceneDocument::LoadFromFile(const std::filesystem::path& path, std::string* outError) {
    std::ifstream in(path, std::ios::binary);
    if (!in.is_open()) {
        if (outError) *outError = "Cannot open scene file: " + path.string();
        return false;
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    return ParseFromText(ss.str(), outError);
}

bool SceneDocument::SaveShardedDirectory(const std::filesystem::path& dirPath, std::string* outError) const {
    std::error_code ec;
    const std::filesystem::path entDir = dirPath / "entities";
    std::filesystem::create_directories(entDir, ec);
    for (const auto& entry : std::filesystem::directory_iterator(entDir, ec)) {
        if (entry.is_regular_file() && entry.path().extension() == ".aent") {
            std::filesystem::remove(entry.path(), ec);
        }
    }

    std::ofstream manifest(dirPath / "scene.ascene", std::ios::binary);
    if (!manifest.is_open()) {
        if (outError) *outError = "Cannot write sharded scene manifest";
        return false;
    }
    manifest << "@aero-scene guid=" << guid_.toString() << " version=1 sharded=true name=" << EscapeString(sceneName_) << "\n";

    for (const auto& root : entities_) {
        if (root.parentId != 0) continue;
        char fname[64];
        std::snprintf(fname, sizeof(fname), "%08llu.aent", static_cast<unsigned long long>(root.id));
        manifest << "shard=" << EscapeString(std::string("entities/") + fname) << "\n";

        std::string shardText = "@aero-scene guid=" + guid_.toString() + " version=1 name=" + EscapeString(sceneName_) + "\n\n";
        AppendEntityRecordLines(root, shardText);
        for (const auto& desc : entities_) {
            if (desc.id != root.id && IsAncestorOf(root.id, desc.id)) {
                shardText.push_back('\n');
                AppendEntityRecordLines(desc, shardText);
            }
        }
        std::ofstream shardOut(entDir / fname, std::ios::binary);
        if (!shardOut.is_open()) {
            if (outError) *outError = "Cannot write entity shard: " + std::string(fname);
            return false;
        }
        shardOut.write(shardText.data(), static_cast<std::streamsize>(shardText.size()));
    }
    return true;
}

bool SceneDocument::LoadShardedDirectory(const std::filesystem::path& dirPath, std::string* outError) {
    std::ifstream manifestIn(dirPath / "scene.ascene", std::ios::binary);
    if (!manifestIn.is_open()) {
        if (outError) *outError = "Missing sharded scene manifest: " + (dirPath / "scene.ascene").string();
        return false;
    }
    std::ostringstream ss;
    ss << manifestIn.rdbuf();
    const std::string manifestText = ss.str();

    entities_.clear();
    idToIndex_.clear();
    nextEntityId_ = 1;

    std::vector<std::string> shardRelPaths;
    std::size_t pos = 0;
    while (pos <= manifestText.size()) {
        const std::size_t nl = manifestText.find('\n', pos);
        std::string_view line = nl == std::string::npos
            ? std::string_view(manifestText).substr(pos)
            : std::string_view(manifestText).substr(pos, nl - pos);
        pos = nl == std::string::npos ? manifestText.size() + 1u : nl + 1u;
        line = Trim(line);
        if (line.rfind("@aero-scene", 0) == 0) {
            const std::size_t gp = line.find("guid=");
            if (gp != std::string_view::npos) {
                std::string_view r = line.substr(gp + 5u);
                const std::size_t sp = r.find(' ');
                if (auto g = realscript::text::AssetGuid::parse(sp == std::string_view::npos ? r : r.substr(0, sp))) {
                    guid_ = *g;
                }
            }
            const std::size_t np = line.find("name=");
            if (np != std::string_view::npos) {
                (void)UnescapeString(line.substr(np + 5u), sceneName_);
            }
        } else if (line.rfind("shard=", 0) == 0) {
            std::string rel;
            if (UnescapeString(line.substr(6u), rel)) {
                shardRelPaths.push_back(std::move(rel));
            }
        }
    }

    for (const auto& rel : shardRelPaths) {
        SceneDocument subDoc;
        if (!subDoc.LoadFromFile(dirPath / rel, outError)) {
            return false;
        }
        for (auto& e : subDoc.EntitiesMutable()) {
            entities_.push_back(std::move(e));
        }
    }
    RebuildIndex();
    return true;
}

} // namespace aero_engine
