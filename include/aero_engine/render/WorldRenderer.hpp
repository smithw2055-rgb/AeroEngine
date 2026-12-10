#pragma once

#include "aero_engine/assets/GltfLoader.hpp"
#include "aero_engine/assets/MaterialAsset.hpp"
#include "aero_engine/assets/TextureLoader.hpp"
#include "aero_engine/assets/TileSetAsset.hpp"
#include "aero_engine/navigation/NavMesh3D.hpp"
#include "aero_engine/render/SpriteBatch2D.hpp"
#include "aero_engine/rhi/LightRhi.hpp"
#include "aero_engine/world/SceneDocument.hpp"
#include "aero/visual/UnifiedMotionRuntime.hpp"
#include "aero_engine/anim2d/Anim2DAsset.hpp"
#include "aero_engine/anim2d/Anim2DRuntime.hpp"

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace aero_engine {

enum class TransformGizmoMode : std::uint8_t {
    Translate = 0,
    Rotate = 1,
    Scale = 2,
};

enum class GizmoAxis : std::uint8_t {
    None = 0,
    X = 1,
    Y = 2,
    Z = 3,
    XY = 4,
    XZ = 5,
    YZ = 6,
    Center = 7,
    CornerTL = 8,
    CornerTR = 9,
    CornerBL = 10,
    CornerBR = 11,
};

enum class OrientationCubeFace : std::uint8_t {
    None = 0,
    PosX = 1,
    NegX = 2,
    PosY = 3,
    NegY = 4,
    PosZ = 5,
    NegZ = 6,
};

struct ViewportCamera {
    CameraProjectionKind projection = CameraProjectionKind::Perspective3D;
    FloatVec3 position{0.0f, 4.5f, 10.5f};
    FloatVec3 target{0.0f, 0.8f, 0.0f};
    float fovDegrees = 55.0f;
    float orthoHalfHeight = 6.0f;
    float nearPlane = 0.1f;
    float farPlane = 400.0f;

    void Orbit(float deltaYawDeg, float deltaPitchDeg) noexcept;
    void Look(float deltaYawDeg, float deltaPitchDeg) noexcept;
    void Zoom(float deltaUnits) noexcept;
    void Pan(float dxUnits, float dyUnits) noexcept;
    void FocusOn(const FloatVec3& worldCenter, float radius = 2.0f) noexcept;
    void FlyMove(float forwardUnits, float rightUnits, float upUnits) noexcept;

    [[nodiscard]] FloatMat4 ViewMatrix() const noexcept;
    [[nodiscard]] FloatMat4 ProjMatrix(float aspect) const noexcept;
    [[nodiscard]] FloatMat4 ViewProjMatrix(float aspect) const noexcept;
};

enum class GizmoCommandKind : std::uint8_t {
    Line3D = 0,
    WireBox = 1,
    WireSphere = 2,
    WireCircle = 3,
    HandlePoint3D = 4,
    Line2D = 5, // p0/p1 in normalized [0..1] viewport coords (top-left origin)
};

struct GizmoDrawCommand {
    GizmoCommandKind kind = GizmoCommandKind::Line3D;
    FloatVec3 p0{};
    FloatVec3 p1{0.0f, 0.0f, 0.0f};
    FloatVec3 axisV{0.0f, 1.0f, 0.0f};
    FloatMat4 transform = FloatMat4::Identity();
    float radius = 0.5f;
    int segments = 16;
    FloatColor color{1.0f, 0.9f, 0.2f, 1.0f};
    bool depthTest = true;
    std::uint64_t pickId = 0;
};

struct GizmoDrawList {
    std::vector<GizmoDrawCommand> commands;

    void Clear() noexcept { commands.clear(); }
    [[nodiscard]] bool Empty() const noexcept { return commands.empty(); }

    void AddLine3D(
        const FloatVec3& a,
        const FloatVec3& b,
        const FloatColor& col,
        bool depthTest = true,
        std::uint64_t pickId = 0);
    void AddLine2D(
        float normX0,
        float normY0,
        float normX1,
        float normY1,
        const FloatColor& col,
        std::uint64_t pickId = 0);
    void AddWireBox(
        const FloatMat4& worldMat,
        const FloatVec3& center,
        const FloatVec3& halfExtents,
        const FloatColor& col,
        bool depthTest = true,
        std::uint64_t pickId = 0);
    void AddWireSphere(
        const FloatVec3& center,
        float radius,
        const FloatColor& col,
        int segments = 16,
        bool depthTest = true,
        std::uint64_t pickId = 0);
    void AddWireCircle(
        const FloatVec3& center,
        const FloatVec3& axisU,
        const FloatVec3& axisV,
        float radius,
        const FloatColor& col,
        int segments = 16,
        bool depthTest = true,
        std::uint64_t pickId = 0);
    void AddHandlePoint(
        const FloatVec3& center,
        float worldHalfSize,
        const FloatColor& col,
        bool depthTest = false,
        std::uint64_t pickId = 0);
};

enum class PreviewSubjectKind : std::uint8_t {
    MaterialSphere = 0,
    MaterialCube = 1,
    MaterialPlane = 2,
    GltfAsset = 3,
};

struct PreviewStageOptions {
    PreviewSubjectKind subject = PreviewSubjectKind::MaterialSphere;
    const MaterialAsset* material = nullptr; // optional unsaved in-memory override
    std::filesystem::path materialPath;
    std::filesystem::path gltfPath;
    std::filesystem::path assetRootDir;
    float yawDegrees = 25.0f;
    float pitchDegrees = 12.0f;
    float distanceScale = 1.0f;
    float elapsedTimeSec = 0.0f;
    RhiShadingMode shadingMode = RhiShadingMode::Lit;
};

struct Animator3DRenderOverride {
    std::string clipName;
    float currentTimeSec = 0.0f;
    bool loop = true;
    std::string prevClipName;
    float prevTimeSec = 0.0f;
    bool prevLoop = true;
    float blendAlpha = 1.0f;
};

struct OverlayQuad2D {
    FloatVec2 center{0.0f, 0.0f};
    FloatVec2 size{1.0f, 1.0f};
    float rotationRad = 0.0f;
    FloatColor color{1.0f, 1.0f, 1.0f, 1.0f};
    int sortingOrder = 500;
};

struct WorldRenderOptions {
    bool drawWorldGrid = true;
    bool drawSelectionOutline = true;
    bool cullOffscreenSprites = false;
    bool draw2DColliderGizmos = false;
    bool drawColliderGizmos = false;
    bool drawCameraGizmos = false;
    bool drawLightGizmos = false;
    bool drawNavMeshGizmos = false;
    bool gizmoLocalSpace = false;
    bool gizmoUseCustomOrigin = false;
    FloatVec3 gizmoCustomOrigin{};
    bool enableShadows = true;
    bool drawOrientationCube = false;
    bool skipLockedGizmos = true;
    bool enablePicking = true;
    bool dimInactiveTilemapLayers = false;
    int tilemapDebugOverlayMode = 0; // 0=None, 1=Walkable, 2=Buildable, 3=Elevation, 4=ChunkBounds
    RhiShadingMode shadingMode = RhiShadingMode::Lit;
    std::uint64_t selectedEntityId = 0;
    std::vector<std::uint64_t> selectedEntityIds;
    TransformGizmoMode gizmoMode = TransformGizmoMode::Translate;
    GizmoAxis activeGizmoAxis = GizmoAxis::None;
    GizmoAxis hoveredGizmoAxis = GizmoAxis::None;
    std::filesystem::path assetRootDir;
    float elapsedTimeSec = 0.0f;
    const GizmoDrawList* customGizmos = nullptr;
    const NavMesh3D* navMesh3D = nullptr;
    const aero::motion::UnifiedMotionRuntime* liveMotionRuntime = nullptr;
    const std::unordered_map<std::uint64_t, aero::motion::MotionInstanceHandle>* liveMotionInstances = nullptr;
    const anim2d::Anim2DRuntime* liveAnim2DRuntime = nullptr;
    const std::unordered_map<std::uint64_t, anim2d::Anim2DInstanceHandle>* liveAnim2DInstances = nullptr;
    const std::unordered_map<std::uint64_t, std::vector<float>>* liveParticleBursts2D = nullptr;
    const std::unordered_map<std::uint64_t, Animator3DRenderOverride>* liveAnimator3DOverrides = nullptr;
    const std::vector<OverlayQuad2D>* liveOverlayQuads2D = nullptr;
    const std::uint8_t* hudOverlayRgba = nullptr;
    std::uint32_t hudOverlayWidth = 0u;
    std::uint32_t hudOverlayHeight = 0u;
    std::uint64_t hudOverlayRevision = 0u;
};

class WorldRenderer {
public:
    WorldRenderer();

    void RenderFlattenedScene(
        LightRhiTarget& target,
        const std::vector<FlattenedEntity>& entities,
        const ViewportCamera& camera,
        const WorldRenderOptions& options = {});

    void RenderDocument(
        LightRhiTarget& target,
        const SceneDocument& document,
        const ViewportCamera& camera,
        const WorldRenderOptions& options = {},
        const PrefabResolverFn& resolver = nullptr);

    [[nodiscard]] static std::vector<std::uint64_t> PickEntitiesInRect(
        const LightRhiTarget& target,
        const SceneDocument& document,
        int x0,
        int y0,
        int x1,
        int y1,
        bool skipLocked = true);

    [[nodiscard]] static std::vector<std::uint64_t> PickEntitiesInRect(
        const LightRhiTarget& target,
        const std::vector<FlattenedEntity>& entities,
        int x0,
        int y0,
        int x1,
        int y1,
        bool skipLocked = true);

    void InvalidateMaterialCache(const std::string& assetPath = "");
    // Keep textures used in the current frame and trim older entries to the byte budget.
    void TrimTextureCache(LightRhiTarget& target, std::size_t budgetBytes);
    void SetLiveMaterialOverride(const std::filesystem::path& fullPath, const MaterialAsset& asset);
    void ClearLiveMaterialOverride(const std::filesystem::path& fullPath = {});
    [[nodiscard]] std::uint64_t MaterialCacheRevision() const noexcept { return materialCacheRevision_; }
    [[nodiscard]] std::uint32_t LastSpriteBatchDrawCalls() const noexcept { return spriteBatch2D_.LastBatchDrawCalls(); }
    [[nodiscard]] std::size_t LastSpriteBatchQuadCount() const noexcept { return lastSpriteBatchQuads_; }

    [[nodiscard]] static std::string NormalizeAssetCacheKey(const std::filesystem::path& path);
    [[nodiscard]] std::string CachedMaterialShaderKey(
        const LightRhiTarget& target,
        const std::filesystem::path& fullPath) const;

    bool RenderPreviewStage(
        LightRhiTarget& target,
        const PreviewStageOptions& options,
        std::string* outError = nullptr);

    [[nodiscard]] bool ProjectWorldToScreen(
        const FloatVec3& worldPos,
        const ViewportCamera& camera,
        std::uint32_t viewportWidth,
        std::uint32_t viewportHeight,
        float& outScreenX,
        float& outScreenY) const noexcept;

    [[nodiscard]] static float ComputeGizmoWorldLength(
        const FloatVec3& worldPos,
        const ViewportCamera& camera) noexcept;

    [[nodiscard]] GizmoAxis HitTestTransformGizmo(
        const FloatVec3& entityWorldPos,
        const ViewportCamera& camera,
        std::uint32_t viewportWidth,
        std::uint32_t viewportHeight,
        float normX,
        float normY,
        TransformGizmoMode mode = TransformGizmoMode::Translate,
        float hitRadiusPx = 14.0f,
        const FloatMat4* localBasisMatrix = nullptr,
        bool includePlaneAndCenterHandles = true) const noexcept;

    [[nodiscard]] GizmoAxis HitTestSpriteCornerHandles(
        const FloatMat4& entityWorldMatrix,
        const FloatVec2& spriteSize,
        const ViewportCamera& camera,
        std::uint32_t viewportWidth,
        std::uint32_t viewportHeight,
        float normX,
        float normY,
        float hitRadiusPx = 12.0f) const noexcept;

    [[nodiscard]] OrientationCubeFace HitTestOrientationCube(
        const ViewportCamera& camera,
        std::uint32_t viewportWidth,
        std::uint32_t viewportHeight,
        float normX,
        float normY,
        float widgetSizePx = 76.0f,
        float marginPx = 14.0f) const noexcept;

private:
    struct CachedMaterialEntry {
        bool valid = false;
        MaterialAsset asset{};
    };
    struct CachedTextureMeta {
        std::uint32_t width = 0u;
        std::uint32_t height = 0u;
        TextureImportMetadata importMeta{};
        std::int64_t importMtimeNs = 0;
    };
    struct CachedTileSetEntry {
        bool valid = false;
        std::int64_t mtimeNs = 0;
        TileSetAsset asset{};
    };

    const GltfSceneAsset* GetOrLoadGltf(const std::filesystem::path& fullPath);
    const MaterialAsset* GetOrLoadMaterial(const std::filesystem::path& fullPath);
    const CachedTextureMeta& GetOrLoadTextureMeta(const std::filesystem::path& fullPath);
    const TileSetAsset* GetOrLoadTileSet(const std::filesystem::path& fullPath);
    std::shared_ptr<const aero::motion::MotionDocumentOwner> GetOrLoadMotionDoc(const std::filesystem::path& fullPath);
    std::shared_ptr<const anim2d::Anim2DControllerAsset> GetOrLoadAnim2DAsset(const std::filesystem::path& fullPath);
    RhiTextureHandle GetOrUploadTextureFromFile(LightRhiTarget& target, const std::filesystem::path& fullPath);
    RhiTextureHandle GetOrUploadTextureImage(
        LightRhiTarget& target,
        const std::string& cacheKey,
        const TextureImageData& img);
    std::string GetOrCompileMaterialShader(
        LightRhiTarget& target,
        const std::filesystem::path& fullPath);

    MeshData cubeMesh_;
    MeshData sphereMesh_;
    MeshData planeMesh_;
    MeshData spriteQuadMesh_;
    SpriteBatch2D spriteBatch2D_;
    std::size_t lastSpriteBatchQuads_ = 0u;
    std::unordered_map<std::string, GltfSceneAsset> gltfCache_;
    std::unordered_map<std::string, CachedMaterialEntry> materialCache_;
    std::unordered_map<std::string, CachedMaterialEntry> liveMaterialOverrides_;
    std::unordered_map<std::string, std::shared_ptr<aero::motion::MotionDocumentOwner>> motionDocCache_;
    std::unordered_map<std::string, std::shared_ptr<anim2d::Anim2DControllerAsset>> anim2dAssetCache_;
    struct PreviewAnim2DEntry {
        std::string controllerPath;
        std::string initialState;
        std::int32_t directionIndex = 16;
        anim2d::Anim2DInstanceHandle handle{};
        float lastElapsedSec = 0.0f;
    };
    anim2d::Anim2DRuntime previewAnim2DRuntime_;
    std::unordered_map<std::uint64_t, PreviewAnim2DEntry> previewAnim2DInstances_;
    std::unordered_map<std::string, CachedTextureMeta> textureMetaCache_;
    std::unordered_map<std::string, CachedTileSetEntry> tileSetCache_;
    struct CachedTextureHandle {
        RhiTextureHandle handle = kInvalidRhiTexture;
        std::uint64_t lastFrame = 0u;
    };
    std::unordered_map<std::string, CachedTextureHandle> textureHandleCache_;
    struct FastAnim2DTexEntry {
        RhiTextureHandle tex = kInvalidRhiTexture;
        const CachedTextureMeta* meta = nullptr;
        std::uint64_t frameSeen = 0u;
    };
    std::unordered_map<std::uint64_t, FastAnim2DTexEntry> fastAnim2dTexCache_;
    anim2d::Anim2DEvaluatedPose scratchSubAnimPose_;
    std::uint64_t textureFrame_ = 0u;
    std::unordered_map<std::string, std::string> shaderKeyCache_;
    RhiTextureHandle hudOverlayTex_ = kInvalidRhiTexture;
    std::uint64_t hudOverlayTargetGen_ = 0u;
    std::uint64_t hudOverlayUploadedRev_ = 0u;
    std::uint32_t hudOverlayW_ = 0u;
    std::uint32_t hudOverlayH_ = 0u;
    std::uint64_t materialCacheRevision_ = 1u;
};

} // namespace aero_engine
