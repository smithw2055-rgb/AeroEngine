#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace aero_engine::anim2d {

inline constexpr std::uint32_t kInvalidIndex = 0xFFFFFFFFu;
inline constexpr std::uint32_t kAnim2DFormatVersion = 5u;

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
    WindowActive = 7u,
};

enum class Anim2DInterruptSource : std::uint8_t {
    None = 0u,
    Source = 1u,
    Destination = 2u,
    Both = 3u,
};

enum class Anim2DSmStateKind : std::uint8_t {
    Entry = 0u,
    AnyState = 1u,
    Exit = 2u,
    Clip = 3u,
    BlendSpace2D = 4u,
    Empty = 5u,
    BlendSpace1D = 6u,
    SubStateMachine = 7u,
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

enum class Anim2DMountKind : std::uint8_t {
    Hitbox = 0u,
    Hurtbox = 1u,
    Trigger = 2u,
    AnchorPoint = 3u,
};

enum class Anim2DWindowKind : std::uint8_t {
    Cancel = 0u,
    Invuln = 1u,
    Armor = 2u,
    Counter = 3u,
    Custom = 4u,
};

enum class Anim2DKeyframeInterp : std::uint8_t {
    Linear = 0u,
    Step = 1u,
    EaseIn = 2u,
    EaseOut = 3u,
    EaseInOut = 4u,
    Bezier = 5u,
};

enum class Anim2DCurveChannel : std::uint8_t {
    PosX = 0u,
    PosY = 1u,
    RotationDeg = 2u,
    ScaleX = 3u,
    ScaleY = 4u,
    Opacity = 5u,
    TintR = 6u,
    TintG = 7u,
    TintB = 8u,
    EmissiveIntensity = 9u,
    Volume = 10u,
    Pitch = 11u,
    RootX = 12u,
    RootY = 13u,
};

struct Anim2DCurveKey {
    float timeSec = 0.0f;
    float value = 0.0f;
    Anim2DKeyframeInterp interp = Anim2DKeyframeInterp::Linear;
    // Normalized cubic Bezier control handles in [0..1] (out from k0, in to k1)
    float outTangentX = 0.33f;
    float outTangentY = 0.33f;
    float inTangentX = 0.67f;
    float inTangentY = 0.67f;
};

struct Anim2DCurveTrack {
    Anim2DCurveChannel channel = Anim2DCurveChannel::PosX;
    std::vector<Anim2DCurveKey> keys;
};

// ============================================================================
// Actor-level Appearance Slots, Skins, and Default Equipment
// ============================================================================

struct Anim2DSlotDef {
    std::string name = "body";
    std::string baseColorPath;
    std::string normalMapPath;
    std::string emissiveMapPath;
    std::string maskMapPath;
    bool packedSpriteMaps = false;
    bool lit2D = true;
    bool useMaskTint = false;
    Anim2DBlendMode blendMode = Anim2DBlendMode::Alpha;

    // Compiled hashes (populated by RebuildLookup)
    std::uint64_t nameHash64 = 0u;
    std::uint64_t compiledTexHash64 = 0u;
    std::uint64_t compiledNormHash64 = 0u;
    std::uint64_t compiledEmisHash64 = 0u;
};

struct Anim2DSkinOverride {
    std::string slotName;
    std::string baseColorPath;
    std::string normalMapPath;
    std::string emissiveMapPath;
    bool hasTint = false;
    float tintR = 1.0f;
    float tintG = 1.0f;
    float tintB = 1.0f;
    float tintA = 1.0f;

    std::uint64_t compiledSlotHash64 = 0u;
    std::uint64_t compiledTexHash64 = 0u;
    std::uint64_t compiledNormHash64 = 0u;
    std::uint64_t compiledEmisHash64 = 0u;
};

struct Anim2DSkinDef {
    std::string name = "Default";
    std::vector<Anim2DSkinOverride> overrides;
};

struct Anim2DEquipDef {
    std::string mountName;
    std::string assetPath; // Sub .anim2d asset or sprite texture path
    std::string sliceName; // Optional slice or sub-clip name
    float offsetX = 0.0f;
    float offsetY = 0.0f;
    float rotationDeg = 0.0f;
    std::int32_t sortingOrderOffset = 1;
    bool visible = true;

    std::uint64_t compiledMountHash64 = 0u;
    std::uint64_t compiledTexHash64 = 0u;
    std::uint64_t compiledSliceHash64 = 0u;
};

// ============================================================================
// Single-Cycle Animation Tracks (4 Semantic Groups)
// ============================================================================

struct Anim2DTrackKeyframe {
    float timeSec = 0.0f;
    Anim2DKeyframeInterp interp = Anim2DKeyframeInterp::Linear;
    float x = 0.0f;
    float y = 0.0f;
    float rotationDeg = 0.0f;
    float scaleX = 1.0f;
    float scaleY = 1.0f;
    float volume = 1.0f;
    std::string sliceName;
};

// Group 1: Visual Track (all visual tracks are equal, single-cycle frame strips)
struct Anim2DVisualFrameDef {
    float startTimeSec = 0.0f;
    float durationSec = 0.1f;
    std::string sliceName;
    std::string texturePath; // Optional per-frame texture override
    float x = 0.0f;
    float y = 0.0f;
    float rotationDeg = 0.0f;
    float pivotX = 0.5f;
    float pivotY = 0.5f;
    float worldWidth = 0.0f;  // 0 = auto-derive from .import slice / PPU
    float worldHeight = 0.0f; // 0 = auto-derive from .import slice / PPU
    bool flipX = false;
    bool flipY = false;

    std::uint64_t compiledSliceHash64 = 0u;
    std::uint64_t compiledTexHash64 = 0u;
};

struct Anim2DVisualDirOverride {
    std::int32_t dirIndex = 0;    // Direction slot index (0..16 or 0..31)
    std::int32_t frameIndex = -1; // -1 = all frames in this direction; >=0 = specific frame
    std::string sliceName;        // Non-empty overrides pattern/base slice
    bool hasOffset = false;
    float x = 0.0f;
    float y = 0.0f;
    bool hasRot = false;
    float rotationDeg = 0.0f;
    bool hasOrder = false;
    std::int32_t sortingOrderOffset = 0;
    bool hasVisible = false;
    bool visible = true;

    std::uint64_t compiledSliceHash64 = 0u;
};

struct Anim2DVisualTrackDef {
    std::string name = "Body";
    std::string slotName;        // Logical material/appearance slot (e.g., "body", "armor")
    std::string attachMountName; // Optional AnchorPoint mount name to follow (e.g., "hand_r", "muzzle")
    std::string slicePattern;    // Optional multi-dir template, e.g. "scv_s{frame}_d{dir:02}"
    std::int32_t sortingOrderOffset = 0;
    Anim2DBlendMode blendMode = Anim2DBlendMode::Alpha;
    float tintR = 1.0f;
    float tintG = 1.0f;
    float tintB = 1.0f;
    float opacity = 1.0f;
    float emissiveIntensity = 1.0f;
    bool visible = true;
    bool locked = false;
    bool inheritFlipX = true;
    std::vector<Anim2DVisualFrameDef> frames;
    std::vector<Anim2DVisualDirOverride> dirOverrides;
    std::vector<Anim2DTrackKeyframe> keyframes; // [Deprecated in v5: migrated to curves on Parse/Migrate]
    std::vector<Anim2DCurveTrack> curves;
    // Compiled zero-alloc lookups & pre-expanded pattern table
    std::uint64_t nameHash64 = 0u;
    std::uint64_t compiledAttachMountHash64 = 0u;
    std::uint32_t compiledDirSlotCount = 0u;
    std::vector<std::string> compiledPatternSlices;
    std::vector<std::uint64_t> compiledPatternHashes;
};

// Group 2: Mount Track (Hitbox / Hurtbox / Trigger / AnchorPoint)
struct Anim2DMountDirKey {
    std::int32_t dirIndex = 0; // Key direction slot (runtime auto-interpolates intermediate dirs)
    float x = 0.0f;
    float y = 0.0f;
    float rotationDeg = 0.0f;
    float halfW = 0.0f; // <= 0 inherits base halfW
    float halfH = 0.0f; // <= 0 inherits base halfH
    std::int32_t sortingOrderOffset = 0;
    bool hasOrder = false;
    bool visible = true;
};

struct Anim2DMountDef {
    std::string name = "Mount";
    Anim2DMountKind kind = Anim2DMountKind::Hitbox;
    Anim2DColliderShape shape = Anim2DColliderShape::Aabb;
    std::string attachMountName; // Optional parent AnchorPoint mount (e.g., hitbox attached to "hand_r")
    std::uint16_t layerMask = 1u;
    float x = 0.0f;
    float y = 0.0f;
    float halfW = 0.35f;
    float halfH = 0.35f;
    float rotationDeg = 0.0f;
    float startTimeSec = 0.0f;
    float endTimeSec = -1.0f; // < 0 means active through end of animation
    std::int32_t sortingOrderOffset = 0;
    bool visible = true;
    bool locked = false;
    bool inheritFlipX = true;
    bool byDir = false; // True = evaluate/auto-interpolate dirKeys per direction
    // Combat metadata (for Hitbox/Trigger)
    std::string damageTag;
    std::int32_t hitGroup = 0;
    std::int32_t hitstopTicks = 0;
    float knockbackX = 0.0f;
    float knockbackY = 0.0f;
    std::vector<Anim2DMountDirKey> dirKeys;
    std::vector<Anim2DTrackKeyframe> keyframes; // [Deprecated in v5: migrated to curves on Parse/Migrate]
    std::vector<Anim2DCurveTrack> curves;
    std::uint64_t nameHash64 = 0u;
    std::uint64_t compiledAttachMountHash64 = 0u;
};

// Group 3: Audio Track
struct Anim2DAudioDef {
    std::string name = "Audio";
    std::string audioPath;
    float timeSec = 0.0f;
    float durationSec = 0.25f;
    float volume = 1.0f;
    float pitch = 1.0f;
    bool visible = true;
    bool locked = false;
    std::vector<Anim2DTrackKeyframe> keyframes;
    std::vector<Anim2DCurveTrack> curves;
};

// Group 4: Event & Combat Window Tracks
struct Anim2DEventKey {
    std::string name;
    std::string callMethod; // Optional direct RealScript method callback
    float timeSec = 0.0f;
    std::int32_t intArg = 0;
    float floatArg = 0.0f;
    std::string stringArg;
    std::string spawnAsset; // Optional asset spawned when event fires
    std::string spawnMount; // Optional mount socket name for spawnAsset
    bool visible = true;
    bool locked = false;
};

struct Anim2DWindowDef {
    std::string name = "Window";
    Anim2DWindowKind kind = Anim2DWindowKind::Cancel;
    std::string tag; // Comma-separated tags, e.g. "Dash,Jump"
    float startTimeSec = 0.0f;
    float endTimeSec = -1.0f;
    bool visible = true;
    bool locked = false;
    std::uint64_t nameHash64 = 0u;
};

// Single-Cycle Animation Definition (v4)
struct Anim2DClipDef {
    std::string name = "Idle";
    std::string groupName;
    std::string defaultSlot;
    Anim2DDirectionMode dirMode = Anim2DDirectionMode::Single;
    Anim2DLoopMode loopMode = Anim2DLoopMode::Loop;
    float fps = 12.0f;
    float explicitDurationSec = 0.0f; // > 0 overrides auto-computed cycle duration
    bool hasRootMotion = false;
    std::vector<Anim2DCurveTrack> rootMotionCurves; // RootX, RootY

    std::vector<Anim2DVisualTrackDef> visualTracks;
    std::vector<Anim2DMountDef> mounts;
    std::vector<Anim2DAudioDef> audios;
    std::vector<Anim2DEventKey> events;
    std::vector<Anim2DWindowDef> windows;

    // Compiled single-cycle duration & idle eligibility (populated by RebuildLookup)
    float cachedDurationSec = 0.0f;
    bool compiledStaticSingleFrame = false;
};

// ============================================================================
// Multi-Layer State Machine
// ============================================================================

struct Anim2DSmParamDef {
    std::string name;
    Anim2DParamKind kind = Anim2DParamKind::Float;
    float defaultValue = 0.0f;
    float triggerBufferSec = 0.12f; // Input buffer TTL for Trigger params (0 = single-tick)
};

struct Anim2DSmCondDef {
    std::string paramName;
    Anim2DCondOp op = Anim2DCondOp::Equal;
    float threshold = 0.0f;
    std::string windowTag; // Used when op == WindowActive (paramName holds WindowKind name)

    std::uint32_t compiledParamIdx = kInvalidIndex;
    Anim2DWindowKind compiledWindowKind = Anim2DWindowKind::Cancel;
};

struct Anim2DSmTransitionDef {
    std::string fromState;
    std::string toState;
    float durationSec = 0.0f;
    float exitTimeNormalized = 1.0f;
    bool hasExitTime = false;
    bool canInterrupt = true;
    std::int32_t priority = 0;
    Anim2DInterruptSource interruptSource = Anim2DInterruptSource::None;
    std::vector<Anim2DSmCondDef> conditions;

    std::uint32_t compiledToStateIdx = kInvalidIndex;
    bool compiledToSubSmExit = false;
};

struct Anim2DBlendPoint2D {
    std::string clipName;
    float x = 0.0f;
    float y = 0.0f;
    bool flipX = false;

    std::uint32_t compiledClipIdx = kInvalidIndex;
};

struct Anim2DSmStateDef {
    std::string name = "Idle";
    std::string groupName;
    Anim2DSmStateKind kind = Anim2DSmStateKind::Clip;
    std::string clipName;
    float editorX = 120.0f;
    float editorY = 120.0f;
    float speedMultiplier = 1.0f;
    std::string speedParamName;
    std::string subSmEntryState;
    std::string parentSubSmName;
    std::string blendParamX = "MoveX";
    std::string blendParamY = "MoveY";
    std::vector<Anim2DBlendPoint2D> blendPoints;

    std::uint32_t compiledClipIdx = kInvalidIndex;
    std::uint32_t compiledSpeedParamIdx = kInvalidIndex;
    std::uint32_t compiledSubSmEntryIdx = kInvalidIndex;
    std::uint32_t compiledParentSubSmIdx = kInvalidIndex;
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
    std::vector<std::string> trackMask; // Empty = all tracks; non-empty = targeted visual/mount track names
    std::vector<Anim2DSmStateDef> states;
    std::vector<Anim2DSmTransitionDef> transitions;

    std::uint32_t compiledEntryStateIdx = kInvalidIndex;
    std::uint32_t compiledAnyStateIdx = kInvalidIndex;
    std::vector<std::uint32_t> compiledAnyStateTransitions;
    std::vector<std::uint64_t> compiledTrackMaskHashes;
};

// ============================================================================
// Root Actor2D Asset (.anim2d v3)
// ============================================================================

class Anim2DControllerAsset final {
public:
    std::uint32_t formatVersion = kAnim2DFormatVersion;
    std::string guid;
    std::string name = "NewActor2D";
    std::string defaultState = "Idle";
    std::string defaultSlot = "body";
    std::string defaultSkin;
    std::string controllerScript;
    float pixelsPerUnit = 32.0f;
    float defaultFps = 12.0f;
    bool ySortDefault = false;

    // Optional integrated ground-physics body box (auto-created when placed in scene)
    bool hasBodyBox = false;
    float bodyHalfW = 0.35f;
    float bodyHalfH = 0.55f;
    float bodyOffsetX = 0.0f;
    float bodyOffsetY = 0.0f;

    std::vector<Anim2DSlotDef> slots;
    std::vector<Anim2DSkinDef> skins;
    std::vector<Anim2DEquipDef> equips;
    std::vector<Anim2DClipDef> clips;
    std::vector<Anim2DSmParamDef> params;
    std::vector<Anim2DSmLayerDef> layers;

    // Compiled fast lookups
    std::unordered_map<std::uint64_t, std::uint32_t> slotIndexByHash;
    std::unordered_map<std::uint64_t, std::uint32_t> skinIndexByHash;
    std::unordered_map<std::uint64_t, std::uint32_t> clipIndexByHash;
    std::unordered_map<std::uint64_t, std::uint32_t> paramIndexByHash;

    // Migrates deprecated bundled track keyframes (vkey/mkey/akey) into unified per-channel F-Curves
    void MigrateLegacyKeyframesToCurves();
    void RebuildLookup();

    [[nodiscard]] std::uint32_t FindSlotIndex(std::string_view slotName) const noexcept;
    [[nodiscard]] std::uint32_t FindSkinIndex(std::string_view skinName) const noexcept;
    [[nodiscard]] std::uint32_t FindClipIndex(std::string_view clipName) const noexcept;
    [[nodiscard]] std::uint32_t FindParamIndex(std::string_view paramName) const noexcept;
    [[nodiscard]] bool LayerAffectsTrack(std::uint32_t layerIdx, std::string_view trackName) const noexcept;
    [[nodiscard]] bool LayerAffectsTrackHash(std::uint32_t layerIdx, std::uint64_t trackNameHash64) const noexcept;

    [[nodiscard]] static std::uint32_t ExpectedDirSlotCount(Anim2DDirectionMode mode) noexcept;
    static void MapDir32ToSlot(
        Anim2DDirectionMode mode,
        std::int32_t dir32,
        std::uint32_t availableSlots,
        std::uint32_t& outSlotIdx,
        bool& outMirrorX) noexcept;
    [[nodiscard]] static std::string ExpandSlicePattern(
        std::string_view pattern,
        std::uint32_t frameIdx,
        std::uint32_t dirSlotIdx);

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
[[nodiscard]] const char* LayerBlendModeToString(Anim2DLayerBlendMode m) noexcept;
[[nodiscard]] Anim2DLayerBlendMode LayerBlendModeFromString(std::string_view s) noexcept;
[[nodiscard]] const char* MountKindToString(Anim2DMountKind k) noexcept;
[[nodiscard]] Anim2DMountKind MountKindFromString(std::string_view s) noexcept;
[[nodiscard]] const char* WindowKindToString(Anim2DWindowKind k) noexcept;
[[nodiscard]] Anim2DWindowKind WindowKindFromString(std::string_view s) noexcept;
[[nodiscard]] const char* KeyframeInterpToString(Anim2DKeyframeInterp k) noexcept;
[[nodiscard]] Anim2DKeyframeInterp KeyframeInterpFromString(std::string_view s) noexcept;
[[nodiscard]] const char* CurveChannelToString(Anim2DCurveChannel ch) noexcept;
[[nodiscard]] Anim2DCurveChannel CurveChannelFromString(std::string_view s) noexcept;
[[nodiscard]] const char* InterruptSourceToString(Anim2DInterruptSource src) noexcept;
[[nodiscard]] Anim2DInterruptSource InterruptSourceFromString(std::string_view s) noexcept;
[[nodiscard]] float EvaluateCurveTrack(
    const Anim2DCurveTrack& track,
    float sampleTimeSec,
    float fallback) noexcept;
[[nodiscard]] Anim2DTrackKeyframe EvaluateTrackKeyframes(
    const std::vector<Anim2DTrackKeyframe>& keys,
    float sampleTimeSec,
    const Anim2DTrackKeyframe& fallback = {}) noexcept;

} // namespace aero_engine::anim2d
