#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace aero_engine::anim2d {

inline constexpr std::uint32_t kInvalidIndex = 0xFFFFFFFFu;

[[nodiscard]] inline constexpr std::uint64_t HashName64(std::string_view text) noexcept {
    std::uint64_t h = 14695981039346656037ULL;
    for (const char ch : text) {
        h ^= static_cast<std::uint64_t>(static_cast<std::uint8_t>(ch));
        h *= 1099511628211ULL;
    }
    return h;
}

enum class Anim2DBlendMode : std::uint8_t {
    Alpha = 0u,
    Additive = 1u,
    Multiply = 2u,
};

enum class Anim2DDirectionMode : std::uint8_t {
    Single = 0u,     // 1 direction
    FlipX2Way = 1u,  // Base right/east facing mirrored across left/west
    Way4 = 2u,       // 4 cardinal directions
    Way8 = 3u,       // 8 directions
    Way17FlipX = 4u, // 32-step StarCraft angle mapped to 0..16 + FlipX for 17..31
    Way32 = 5u,      // 32 discrete directions
};

enum class Anim2DLoopMode : std::uint8_t {
    OneShot = 0u,
    Loop = 1u,
    PingPong = 2u,
};

enum class Anim2DParamKind : std::uint8_t {
    Float = 0u,
    Int = 1u,
    Bool = 2u,
    Trigger = 3u,
};

enum class Anim2DCondOp : std::uint8_t {
    Equal = 0u,
    NotEqual = 1u,
    LessOrEqual = 2u,
    GreaterOrEqual = 3u,
    Less = 4u,
    Greater = 5u,
    TriggerFired = 6u,
};

enum class Anim2DSmStateKind : std::uint8_t {
    Entry = 0u,
    AnyState = 1u,
    Exit = 2u,
    Clip = 3u,
    BlendSpace2D = 4u,
    Empty = 5u,
};

enum class Anim2DLayerBlendMode : std::uint8_t {
    Override = 0u,
    Additive = 1u,
};

enum class Anim2DColliderShape : std::uint8_t {
    Aabb = 0u,
    Obb = 1u,
    Circle = 2u,
};

enum class Anim2DColliderRole : std::uint8_t {
    Hitbox = 0u,
    Hurtbox = 1u,
    Trigger = 2u,
};

enum class Anim2DPartKind : std::uint8_t {
    Root = 0u,
    Sprite = 1u,
    AnimatedSprite = 2u,
    Socket = 3u,
    Hitbox = 4u,
    AnimationPlayer = 5u,
    AnimationTree = 6u,
};

struct Anim2DMaterialDef {
    std::string name = "default";
    std::string baseColorPath;
    std::string normalMapPath;
    std::string emissiveMapPath;
    std::string maskMapPath;
    bool packedSpriteMaps = true;
    bool lit2D = true;
    bool useMaskTint = true;
    Anim2DBlendMode blendMode = Anim2DBlendMode::Alpha;
};

struct Anim2DSpriteSample {
    std::string materialName; // Empty inherits clip / actor default material
    std::string sliceName;
    bool flipX = false;
    bool flipY = false;
    float pivotX = 0.5f;
    float pivotY = 0.5f;
    float worldWidth = 0.0f;  // 0 = derive from slice pixels / pixelsPerUnit
    float worldHeight = 0.0f; // 0 = derive from slice pixels / pixelsPerUnit
};

struct Anim2DSocketKey {
    std::string socketName;
    std::int32_t frameIndex = -1; // -1 = applies to all frames unless exact frame matches
    std::int32_t dirIndex = -1;   // -1 = applies to all directions unless exact dir matches
    float x = 0.0f;               // Local space units relative to owner entity origin
    float y = 0.0f;
    float rotationDeg = 0.0f;
    float scaleX = 1.0f;
    float scaleY = 1.0f;
    std::int32_t sortingOrderOffset = 0;
    bool visible = true;
    bool inheritFlipX = true;
    bool locked = false;
};

struct Anim2DEventKey {
    std::string name;
    float timeSec = 0.0f;
    std::int32_t intArg = 0;
    float floatArg = 0.0f;
    std::string stringArg;
};

struct Anim2DColliderDef {
    std::string name = "Body";
    std::string socketName; // Empty = anchored to entity origin
    Anim2DColliderShape shape = Anim2DColliderShape::Obb;
    Anim2DColliderRole role = Anim2DColliderRole::Hurtbox;
    std::uint16_t layerMask = 1u;
    float offsetX = 0.0f;
    float offsetY = 0.0f;
    float halfW = 0.35f;
    float halfH = 0.35f;
    float rotationDeg = 0.0f;
    float startTimeSec = 0.0f;
    float endTimeSec = -1.0f; // < 0 means active through end of clip
    bool visible = true;
    bool locked = false;
};

struct Anim2DOverlayDef {
    std::string name = "fx_overlay";
    std::string socketName;
    std::string texturePath;
    std::string sliceName;
    float startTimeSec = 0.0f;
    float endTimeSec = -1.0f; // < 0 means active through end of clip
    float offsetX = 0.0f;
    float offsetY = 0.0f;
    float rotationDeg = 0.0f;
    float width = 0.55f;
    float height = 0.55f;
    std::int32_t sortingOrderOffset = 2;
    Anim2DBlendMode blendMode = Anim2DBlendMode::Additive;
    bool inheritFlipX = true;
    bool visible = true;
    bool locked = false;
};

enum class Anim2DScriptActionKind : std::uint8_t {
    PlaySound = 0u,
    SpawnFX = 1u,
    SetVelocity = 2u,
    CallMethod = 3u,
};

struct Anim2DScriptActionDef {
    std::string name = "PlaySound";
    std::string eventName;
    float timeSec = 0.0f;
    Anim2DScriptActionKind kind = Anim2DScriptActionKind::PlaySound;
    std::string target;
    float argX = 1.0f;
    float argY = 0.0f;
    std::string argStr;
};

struct Anim2DFrameDef {
    float durationSec = 0.0f; // <= 0 uses 1.0f / clip.fps
    std::vector<Anim2DSpriteSample> dirs; // Size 1 (Single/FlipX2Way) .. 17 (Way17FlipX) .. 32 (Way32)
};

struct Anim2DSpriteFramesSeqDef {
    std::string name = "default";
    std::string materialName;
    Anim2DDirectionMode dirMode = Anim2DDirectionMode::Single;
    Anim2DLoopMode loopMode = Anim2DLoopMode::Loop;
    float fps = 12.0f;
    std::vector<Anim2DFrameDef> frames;

    // Compiled lookup
    float cachedDurationSec = 0.0f;
    std::vector<float> frameEndTimesSec;
};

struct Anim2DSocketDirAnchor {
    std::int32_t dir32 = 0; // 0..31 (or 0..16 when inheritFlipX mirrors 17..31)
    float x = 0.0f;
    float y = 0.0f;
    float rotationDeg = 0.0f;
    std::int32_t sortingOrderOffset = 0;
};

struct Anim2DPartDef {
    std::string name;
    std::string parentName; // Empty = root level
    Anim2DPartKind kind = Anim2DPartKind::Sprite;
    std::string materialName;     // Empty inherits actor default material
    std::string defaultSliceName; // For static SpritePart
    std::string defaultSeqName;   // For AnimatedSpritePart
    std::string dirSourceParam;   // Empty = actor dir32; e.g. "TurretDir"
    Anim2DDirectionMode dirMode = Anim2DDirectionMode::Single;
    float x = 0.0f;
    float y = 0.0f;
    float rotationDeg = 0.0f;
    float scaleX = 1.0f;
    float scaleY = 1.0f;
    float pivotX = 0.5f;
    float pivotY = 0.5f;
    float worldWidth = 0.0f;
    float worldHeight = 0.0f;
    std::int32_t sortingOrderOffset = 0;
    bool visible = true;
    bool inheritFlipX = true;
    bool locked = false;

    // Collision2D node properties (when kind == Hitbox / Collision2D)
    Anim2DColliderShape colliderShape = Anim2DColliderShape::Aabb;
    Anim2DColliderRole colliderRole = Anim2DColliderRole::Hitbox;
    float halfW = 0.4f;
    float halfH = 0.4f;
    bool disabled = false;
    bool isTrigger = false;
    std::uint16_t layerMask = 1u;

    // AnimationPlayer / AnimationTree node properties
    std::string assignedClip;
    std::string autoplayClip;
    float speedScale = 1.0f;
    std::string rootNodeName;
    std::string targetPlayerName;
    bool treeActive = true;
    std::string targetLayerName;

    std::vector<Anim2DSpriteFramesSeqDef> spriteFrames;
    std::vector<Anim2DSocketDirAnchor> dirAnchors;

    // Compiled indices
    std::uint32_t compiledParentIdx = kInvalidIndex;
    std::uint32_t compiledDirParamIdx = kInvalidIndex;
    std::uint32_t compiledDefaultSeqIdx = kInvalidIndex;
    std::unordered_map<std::uint64_t, std::uint32_t> seqIndexByHash;
};

struct Anim2DPartKeyframe {
    float timeSec = 0.0f;
    bool hasVisible = false;
    bool visible = true;
    bool hasPos = false;
    float x = 0.0f;
    float y = 0.0f;
    bool hasRot = false;
    float rotationDeg = 0.0f;
    std::string seqName;
};

struct Anim2DClipPartTrackDef {
    std::string partName;
    std::string spriteSeqName;
    float startTimeSec = 0.0f;
    float endTimeSec = -1.0f; // < 0 means active through end of clip
    bool hasVisible = false;
    bool visible = true;
    float offsetX = 0.0f;
    float offsetY = 0.0f;
    float rotationDeg = 0.0f;
    float scaleX = 1.0f;
    float scaleY = 1.0f;
    std::int32_t sortingOrderOffset = 0;
    std::vector<Anim2DPartKeyframe> keys;

    // Compiled indices
    std::uint32_t compiledPartIdx = kInvalidIndex;
    std::uint32_t compiledSeqIdx = kInvalidIndex;
};

struct Anim2DClipDef {
    std::string name = "Idle";
    std::string groupName; // Optional organizational group, e.g., "TankMode", "SiegeMode"
    std::string materialName;
    Anim2DDirectionMode dirMode = Anim2DDirectionMode::Single;
    Anim2DLoopMode loopMode = Anim2DLoopMode::Loop;
    float fps = 12.0f;
    std::vector<Anim2DFrameDef> frames;
    std::vector<Anim2DSocketKey> sockets;
    std::vector<Anim2DEventKey> events;
    std::vector<Anim2DColliderDef> colliders;
    std::vector<Anim2DOverlayDef> overlays;
    std::vector<Anim2DScriptActionDef> scriptActions;
    std::vector<Anim2DClipPartTrackDef> partTracks;

    // Compiled lookup (populated by RebuildLookup)
    float cachedDurationSec = 0.0f;
    std::vector<float> frameEndTimesSec;
};

struct Anim2DSmParamDef {
    std::string name;
    Anim2DParamKind kind = Anim2DParamKind::Float;
    float defaultValue = 0.0f;
};

struct Anim2DSmCondDef {
    std::string paramName;
    Anim2DCondOp op = Anim2DCondOp::Equal;
    float threshold = 0.0f;

    // Compiled index
    std::uint32_t compiledParamIdx = kInvalidIndex;
};

struct Anim2DSmTransitionDef {
    std::string fromState;
    std::string toState;
    float durationSec = 0.0f;
    float exitTimeNormalized = 1.0f;
    bool hasExitTime = false;
    bool canInterrupt = true;
    std::vector<Anim2DSmCondDef> conditions;

    // Compiled indices
    std::uint32_t compiledToStateIdx = kInvalidIndex;
};

struct Anim2DBlendPoint2D {
    std::string clipName;
    float x = 0.0f;
    float y = 0.0f;
    bool flipX = false;

    // Compiled index
    std::uint32_t compiledClipIdx = kInvalidIndex;
};

struct Anim2DSmStateDef {
    std::string name = "Idle";
    std::string groupName;
    Anim2DSmStateKind kind = Anim2DSmStateKind::Clip;
    std::string clipName;
    float editorX = 120.0f;
    float editorY = 120.0f;
    std::string blendParamX = "MoveX";
    std::string blendParamY = "MoveY";
    std::vector<Anim2DBlendPoint2D> blendPoints;

    // Compiled indices
    std::uint32_t compiledClipIdx = kInvalidIndex;
    std::uint32_t compiledBlendParamXIdx = kInvalidIndex;
    std::uint32_t compiledBlendParamYIdx = kInvalidIndex;
    std::vector<std::uint32_t> compiledOutgoingTransitions;
};

struct Anim2DSmLayerDef {
    std::string name = "Base";
    std::string entryState = "Idle";
    float defaultWeight = 1.0f;
    bool enabled = true;
    Anim2DLayerBlendMode blendMode = Anim2DLayerBlendMode::Override;
    std::vector<std::string> partMask; // Empty = all parts; non-empty = targeted parts only
    std::vector<Anim2DSmStateDef> states;
    std::vector<Anim2DSmTransitionDef> transitions;

    // Compiled indices
    std::uint32_t compiledEntryStateIdx = kInvalidIndex;
    std::uint32_t compiledAnyStateIdx = kInvalidIndex;
    std::vector<std::uint64_t> compiledPartMaskHashes;
};

class Anim2DControllerAsset final {
public:
    std::string guid;
    std::string name = "NewActor2D";
    std::string defaultState = "Idle";
    std::string defaultMaterial;
    std::string controllerScript;
    float pixelsPerUnit = 100.0f;
    float defaultFps = 12.0f;
    bool ySortDefault = false;

    std::vector<Anim2DMaterialDef> materials;
    std::vector<Anim2DPartDef> parts;
    std::vector<Anim2DSocketKey> defaultSockets;
    std::vector<Anim2DColliderDef> defaultColliders;
    std::vector<Anim2DClipDef> clips;
    std::vector<Anim2DSmParamDef> params;
    std::vector<Anim2DSmLayerDef> layers;

    // Compiled fast lookups
    std::unordered_map<std::uint64_t, std::uint32_t> materialIndexByHash;
    std::unordered_map<std::uint64_t, std::uint32_t> partIndexByHash;
    std::unordered_map<std::uint64_t, std::uint32_t> clipIndexByHash;
    std::unordered_map<std::uint64_t, std::uint32_t> paramIndexByHash;

    void RebuildLookup();

    [[nodiscard]] std::uint32_t FindMaterialIndex(std::string_view matName) const noexcept;
    [[nodiscard]] std::uint32_t FindPartIndex(std::string_view partName) const noexcept;
    [[nodiscard]] std::uint32_t FindClipIndex(std::string_view clipName) const noexcept;
    [[nodiscard]] std::uint32_t FindParamIndex(std::string_view paramName) const noexcept;
    [[nodiscard]] bool LayerAffectsPart(std::uint32_t layerIdx, std::string_view partName) const noexcept;
    [[nodiscard]] static std::uint32_t ExpectedDirSlotCount(Anim2DDirectionMode mode) noexcept;
    [[nodiscard]] static void MapDir32ToSlot(
        Anim2DDirectionMode mode,
        std::int32_t dir32,
        std::uint32_t availableSlots,
        std::uint32_t& outSlotIdx,
        bool& outMirrorX) noexcept;

    [[nodiscard]] static bool ParseFromText(
        std::string_view text,
        Anim2DControllerAsset& outAsset,
        std::string* outError = nullptr);
    [[nodiscard]] static bool LoadFromFile(
        const std::filesystem::path& filePath,
        Anim2DControllerAsset& outAsset,
        std::string* outError = nullptr);
    [[nodiscard]] std::string SerializeToText() const;
    [[nodiscard]] bool SaveToFile(
        const std::filesystem::path& filePath,
        std::string* outError = nullptr) const;
};

[[nodiscard]] const char* DirectionModeToString(Anim2DDirectionMode m) noexcept;
[[nodiscard]] Anim2DDirectionMode DirectionModeFromString(std::string_view s) noexcept;
[[nodiscard]] const char* LoopModeToString(Anim2DLoopMode m) noexcept;
[[nodiscard]] Anim2DLoopMode LoopModeFromString(std::string_view s) noexcept;
[[nodiscard]] const char* BlendModeToString(Anim2DBlendMode m) noexcept;
[[nodiscard]] Anim2DBlendMode BlendModeFromString(std::string_view s) noexcept;
[[nodiscard]] const char* ParamKindToString(Anim2DParamKind k) noexcept;
[[nodiscard]] Anim2DParamKind ParamKindFromString(std::string_view s) noexcept;
[[nodiscard]] const char* CondOpToString(Anim2DCondOp op) noexcept;
[[nodiscard]] Anim2DCondOp CondOpFromString(std::string_view s) noexcept;
[[nodiscard]] const char* ScriptActionKindToString(Anim2DScriptActionKind k) noexcept;
[[nodiscard]] Anim2DScriptActionKind ScriptActionKindFromString(std::string_view s) noexcept;
[[nodiscard]] const char* LayerBlendModeToString(Anim2DLayerBlendMode m) noexcept;
[[nodiscard]] Anim2DLayerBlendMode LayerBlendModeFromString(std::string_view s) noexcept;
[[nodiscard]] const char* PartKindToString(Anim2DPartKind k) noexcept;
[[nodiscard]] Anim2DPartKind PartKindFromString(std::string_view s) noexcept;

} // namespace aero_engine::anim2d
