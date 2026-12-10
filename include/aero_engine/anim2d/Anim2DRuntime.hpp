#pragma once

#include "aero_engine/anim2d/Anim2DAsset.hpp"

#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace aero_engine::anim2d {

struct Anim2DInstanceHandle {
    std::uint32_t index = kInvalidIndex;
    std::uint32_t generation = 0u;

    [[nodiscard]] constexpr bool IsValid() const noexcept {
        return index != kInvalidIndex && generation != 0u;
    }
    [[nodiscard]] constexpr bool operator==(const Anim2DInstanceHandle& o) const noexcept {
        return index == o.index && generation == o.generation;
    }
    [[nodiscard]] constexpr bool operator!=(const Anim2DInstanceHandle& o) const noexcept {
        return !(*this == o);
    }
};

enum class Anim2DIdleState : std::uint8_t {
    Sleeping = 0u, // Static single-frame clip with no active transitions/triggers -> 0 CPU step cost
    Active = 1u,
};

// Zero-allocation evaluated pose structs: all string_views borrow immutable asset
// or node-stable instance override storage valid for the lifetime of the pose.
struct Anim2DEvaluatedSocket {
    std::uint64_t nameHash64 = 0u;
    std::string_view name;
    float localX = 0.0f;
    float localY = 0.0f;
    float rotationDeg = 0.0f;
    float scaleX = 1.0f;
    float scaleY = 1.0f;
    std::int32_t sortingOrderOffset = 0;
    bool visible = true;
    bool flipX = false;
    bool isKeyDir = false; // True when current direction matches an authored dirKey
};

struct Anim2DEvaluatedVisual {
    std::uint64_t nameHash64 = 0u;
    std::string_view name;
    std::string_view slotName;
    std::string_view attachMountName;
    std::string_view baseColorPath;
    std::string_view normalMapPath;
    std::string_view emissiveMapPath;
    std::string_view maskMapPath;
    std::string_view sliceName;
    std::uint32_t frameIndex = 0u;
    std::uint32_t compiledSlotIdx = kInvalidIndex;
    std::uint64_t texturePathHash64 = 0u;
    std::uint64_t normalPathHash64 = 0u;
    std::uint64_t emissivePathHash64 = 0u;
    std::uint64_t sliceNameHash64 = 0u;
    float localX = 0.0f;
    float localY = 0.0f;
    float rotationDeg = 0.0f;
    float scaleX = 1.0f;
    float scaleY = 1.0f;
    float pivotX = 0.5f;
    float pivotY = 0.5f;
    float worldWidth = 0.0f;  // 0 = derive from .import slice / PPU
    float worldHeight = 0.0f; // 0 = derive from .import slice / PPU
    float tintR = 1.0f;
    float tintG = 1.0f;
    float tintB = 1.0f;
    float opacity = 1.0f;
    float emissiveIntensity = 1.0f;
    std::int32_t sortingOrderOffset = 0;
    Anim2DBlendMode blendMode = Anim2DBlendMode::Alpha;
    bool packedSpriteMaps = false;
    bool lit2D = true;
    bool useMaskTint = false;
    bool flipX = false;
    bool flipY = false;
    bool isEquip = false;
    bool hasDirOverride = false;
    float localTimeSec = 0.0f;
};

struct Anim2DEvaluatedAudio {
    std::string_view name;
    std::string_view audioPath;
    float startTimeSec = 0.0f;
    float durationSec = 0.25f;
    float volume = 1.0f;
    float pitch = 1.0f;
    float localTimeSec = 0.0f;
};

struct Anim2DEvaluatedWindow {
    std::uint64_t nameHash64 = 0u;
    std::string_view name;
    Anim2DWindowKind kind = Anim2DWindowKind::Cancel;
    std::string_view tag;
    float startTimeSec = 0.0f;
    float endTimeSec = 0.0f;
};

struct Anim2DEvaluatedPose {
    std::uint32_t clipIndex = kInvalidIndex;
    std::uint32_t frameIndex = 0u;
    std::uint32_t dirSlotIndex = 0u;
    std::int32_t dir32 = 0;
    bool mirrorX = false;
    float clipTimeSec = 0.0f;
    float clipDurationSec = 0.0f;
    std::string_view currentStateName;
    std::string_view clipName;
    std::string_view overlayStateName;
    std::string_view overlayClipName;
    bool overlayActive = false;
    float rootMotionDeltaX = 0.0f;
    float rootMotionDeltaY = 0.0f;

    std::vector<Anim2DEvaluatedVisual> visuals;
    std::vector<Anim2DEvaluatedSocket> sockets;
    std::vector<Anim2DEvaluatedAudio> activeAudios;
    std::vector<Anim2DEvaluatedWindow> activeWindows;
};

struct Anim2DFiredEvent {
    Anim2DInstanceHandle source{};
    std::string name;
    std::string callMethod;
    float timeSec = 0.0f;
    std::int32_t intArg = 0;
    float floatArg = 0.0f;
    std::string stringArg;
    std::string spawnAsset;
    std::string spawnMount;
};

struct Anim2DFiredAudio {
    Anim2DInstanceHandle source{};
    std::string name;
    std::string audioPath;
    float timeSec = 0.0f;
    float volume = 1.0f;
    float pitch = 1.0f;
};

struct Anim2DWorldCollider {
    std::string name;
    Anim2DColliderShape shape = Anim2DColliderShape::Obb;
    Anim2DColliderRole role = Anim2DColliderRole::Hitbox;
    std::uint16_t layerMask = 1u;
    float centerX = 0.0f;
    float centerY = 0.0f;
    float rotationRad = 0.0f;
    float halfW = 0.35f;
    float halfH = 0.35f;
    std::string damageTag;
    std::int32_t hitGroup = 0;
    std::int32_t hitstopTicks = 0;
    float knockbackX = 0.0f;
    float knockbackY = 0.0f;
};

struct Anim2DLayerRuntimeState {
    std::uint32_t layerIndex = 0u;
    std::uint32_t currentStateIndex = kInvalidIndex;
    std::string layerName;
    std::string currentStateName;
    std::string resolvedClipName;
    float stateTimeSec = 0.0f;
    float weight = 1.0f;
    bool enabled = true;
    bool stateFinished = false;
};

// Deterministic rollback/replay snapshot for an instance
struct Anim2DInstanceSnapshot {
    Anim2DInstanceHandle handle{};
    std::int32_t dir32 = 0;
    bool paused = false;
    float speed = 1.0f;
    std::int32_t hitstopTicks = 0;
    Anim2DIdleState idleState = Anim2DIdleState::Active;
    float rootMotionDeltaX = 0.0f;
    float rootMotionDeltaY = 0.0f;
    bool hasForcedFrame = false;
    std::uint32_t forcedClipIdx = kInvalidIndex;
    std::uint32_t forcedFrameIdx = 0u;
    std::string activeSkin;
    std::vector<float> paramValues;
    std::vector<std::uint8_t> triggerPending;
    std::vector<float> triggerTimerSec;
    struct LayerSnap {
        std::uint32_t currentStateIdx = kInvalidIndex;
        std::uint32_t previousStateIdx = kInvalidIndex;
        std::uint32_t activeTransitionIdx = kInvalidIndex;
        std::uint32_t directClipIdx = kInvalidIndex;
        std::uint32_t lastResolvedClipIdx = kInvalidIndex;
        bool lastResolvedFlipX = false;
        float stateTimeSec = 0.0f;
        float totalStateTimeSec = 0.0f;
        float previousStateTimeSec = 0.0f;
        float transitionElapsedSec = 0.0f;
        float transitionDurationSec = 0.0f;
        float weight = 1.0f;
        bool stateFinished = false;
        std::uint32_t stateEpoch = 0u;
        bool entryTriggersEmitted = false;
    };
    std::vector<LayerSnap> layers;
};

struct Anim2DRuntimeSnapshot {
    std::vector<Anim2DInstanceSnapshot> instances;
};

class Anim2DRuntime final {
public:
    Anim2DRuntime() = default;
    ~Anim2DRuntime() = default;

    [[nodiscard]] Anim2DInstanceHandle CreateInstance(
        std::shared_ptr<const Anim2DControllerAsset> asset,
        std::string_view initialStateOverride = {});

    void DestroyInstanceDeferred(Anim2DInstanceHandle handle);
    void FlushDeferredDestroys() noexcept;

    [[nodiscard]] bool IsAlive(Anim2DInstanceHandle handle) const noexcept;
    [[nodiscard]] Anim2DIdleState GetIdleState(Anim2DInstanceHandle handle) const noexcept;
    [[nodiscard]] bool IsPoseDirty(Anim2DInstanceHandle handle) const noexcept;
    [[nodiscard]] const Anim2DControllerAsset* GetAsset(Anim2DInstanceHandle handle) const noexcept;
    [[nodiscard]] const Anim2DEvaluatedPose* GetEvaluatedPose(Anim2DInstanceHandle handle) const;
    bool ConsumeRootMotionDelta(Anim2DInstanceHandle handle, float& outDx, float& outDy) noexcept;
    bool SetLayerWeight(Anim2DInstanceHandle handle, std::uint32_t layerIdx, float weight);
    [[nodiscard]] float GetLayerWeight(Anim2DInstanceHandle handle, std::uint32_t layerIdx) const noexcept;
    [[nodiscard]] bool FindEvaluatedSocket(
        Anim2DInstanceHandle handle,
        std::string_view socketName,
        Anim2DEvaluatedSocket& outSocket) const;

    bool SetPaused(Anim2DInstanceHandle handle, bool paused);
    bool SetSpeed(Anim2DInstanceHandle handle, float speed);
    bool SetHitstopTicks(Anim2DInstanceHandle handle, std::int32_t ticks);
    [[nodiscard]] std::int32_t GetHitstopTicks(Anim2DInstanceHandle handle) const noexcept;

    bool SetDirectionIndex(Anim2DInstanceHandle handle, std::int32_t dir32);
    bool SetDirectionAngleDeg(Anim2DInstanceHandle handle, float angleDeg);
    [[nodiscard]] std::int32_t GetDirectionIndex(Anim2DInstanceHandle handle) const noexcept;

    // Appearance, Skin, Track Visibility & Socket Equipment Overrides
    bool SetSkin(Anim2DInstanceHandle handle, std::string_view skinName);
    bool SetSlotTexture(Anim2DInstanceHandle handle, std::string_view slotName, std::string_view baseColorPath);
    bool SetTrackVisible(Anim2DInstanceHandle handle, std::string_view trackName, bool visible);
    bool SetEquip(
        Anim2DInstanceHandle handle,
        std::string_view mountName,
        std::string_view assetPath,
        std::string_view sliceName = {});
    bool ClearEquip(Anim2DInstanceHandle handle, std::string_view mountName);

    // State Machine Parameters
    bool SetFloat(Anim2DInstanceHandle handle, std::string_view name, float value);
    bool SetInt(Anim2DInstanceHandle handle, std::string_view name, std::int32_t value);
    bool SetBool(Anim2DInstanceHandle handle, std::string_view name, bool value);
    bool FireTrigger(Anim2DInstanceHandle handle, std::string_view name);
    bool ResetTrigger(Anim2DInstanceHandle handle, std::string_view name);
    [[nodiscard]] float GetParamValue(Anim2DInstanceHandle handle, std::string_view name, float fallback = 0.0f) const noexcept;
    [[nodiscard]] std::uint32_t GetStateEpoch(Anim2DInstanceHandle handle, std::uint32_t layerIdx = 0u) const noexcept;

    // Combat Window Query
    [[nodiscard]] bool IsInWindow(
        Anim2DInstanceHandle handle,
        Anim2DWindowKind kind,
        std::string_view tag = {}) const;
    [[nodiscard]] bool IsInWindowByName(Anim2DInstanceHandle handle, std::string_view windowName) const;

    bool PlayState(Anim2DInstanceHandle handle, std::string_view stateOrClipName, float startTimeSec = 0.0f);
    bool PlayLayerState(Anim2DInstanceHandle handle, std::uint32_t layerIdx, std::string_view stateOrClipName, float startTimeSec = 0.0f);
    bool ForceFrame(Anim2DInstanceHandle handle, std::string_view clipName, std::uint32_t frameIdx);
    [[nodiscard]] std::string_view GetCurrentStateName(Anim2DInstanceHandle handle) const noexcept;
    [[nodiscard]] bool EvaluateClipAt(Anim2DInstanceHandle handle, std::uint32_t clipIdx, float timeSec);
    bool SwapAsset(Anim2DInstanceHandle handle, std::shared_ptr<const Anim2DControllerAsset> newAsset);

    bool StepDeterministic(float fixedDtSec);

    [[nodiscard]] Anim2DRuntimeSnapshot CaptureSnapshot() const;
    bool RestoreSnapshot(const Anim2DRuntimeSnapshot& snap);

    [[nodiscard]] std::vector<Anim2DLayerRuntimeState> QueryLayerStates(Anim2DInstanceHandle handle) const;
    void CollectWorldColliders(
        Anim2DInstanceHandle handle,
        float entityWorldX,
        float entityWorldY,
        float entityRotRad,
        float entityScaleX,
        float entityScaleY,
        std::vector<Anim2DWorldCollider>& outColliders) const;

    [[nodiscard]] std::size_t EventCount() const noexcept { return firedEvents_.size(); }
    [[nodiscard]] const Anim2DFiredEvent* EventsData() const noexcept { return firedEvents_.data(); }
    void ClearEvents() noexcept { firedEvents_.clear(); }

    [[nodiscard]] std::size_t AudioCount() const noexcept { return firedAudios_.size(); }
    [[nodiscard]] const Anim2DFiredAudio* AudiosData() const noexcept { return firedAudios_.data(); }
    void ClearAudios() noexcept { firedAudios_.clear(); }

    // Stateless single-cycle evaluator (for editor / scrubber / preview)
    [[nodiscard]] static bool EvaluateClipPose(
        const Anim2DControllerAsset& asset,
        std::uint32_t clipIdx,
        float timeSec,
        std::int32_t dir32,
        std::string_view stateName,
        Anim2DEvaluatedPose& outPose,
        std::string_view activeSkin = {},
        const std::unordered_map<std::uint64_t, std::string>* slotTexOverrides = nullptr,
        const std::unordered_map<std::uint64_t, bool>* trackVisibleOverrides = nullptr,
        const std::unordered_map<std::uint64_t, Anim2DEquipDef>* equipOverrides = nullptr);

private:
    struct LayerRuntime {
        std::uint32_t currentStateIdx = kInvalidIndex;
        std::uint32_t previousStateIdx = kInvalidIndex;
        std::uint32_t activeTransitionIdx = kInvalidIndex;
        std::uint32_t directClipIdx = kInvalidIndex;
        std::uint32_t lastResolvedClipIdx = kInvalidIndex;
        bool lastResolvedFlipX = false;
        float stateTimeSec = 0.0f;
        float totalStateTimeSec = 0.0f;
        float previousStateTimeSec = 0.0f;
        float transitionElapsedSec = 0.0f;
        float transitionDurationSec = 0.0f;
        float weight = 1.0f;
        bool stateFinished = false;
        std::uint32_t stateEpoch = 1u;
        bool entryTriggersEmitted = false;
    };

    struct InstanceSlot {
        std::uint32_t generation = 1u;
        bool alive = false;
        bool pendingDestroy = false;
        mutable bool poseDirty = true;
        mutable std::uint64_t poseVersion = 0u;
        Anim2DIdleState idleState = Anim2DIdleState::Active;
        float rootMotionDeltaX = 0.0f;
        float rootMotionDeltaY = 0.0f;

        std::shared_ptr<const Anim2DControllerAsset> asset;
        std::int32_t dir32 = 0;
        bool paused = false;
        float speed = 1.0f;
        std::int32_t hitstopTicks = 0;
        bool hasForcedFrame = false;
        std::uint32_t forcedClipIdx = kInvalidIndex;
        std::uint32_t forcedFrameIdx = 0u;

        std::string activeSkin;
        std::unordered_map<std::uint64_t, std::string> slotTexOverrides;
        std::unordered_map<std::uint64_t, bool> trackVisibleOverrides;
        std::unordered_map<std::uint64_t, Anim2DEquipDef> equipOverrides;

        std::vector<float> paramValues;
        std::vector<std::uint8_t> triggerPending;
        std::vector<float> triggerTimerSec;
        std::vector<LayerRuntime> layers;
        mutable Anim2DEvaluatedPose evaluatedPose{};
        mutable Anim2DEvaluatedPose scratchBlendPose{};
        mutable Anim2DEvaluatedPose scratchLayerPose{};
        mutable Anim2DEvaluatedPose scratchBsPose{};
    };

    InstanceSlot* ResolveMutable(Anim2DInstanceHandle handle) noexcept;
    const InstanceSlot* ResolveConst(Anim2DInstanceHandle handle) const noexcept;
    static void EvaluateInstancePose(const InstanceSlot& inst);
    void EmitClipTriggersInRange(
        Anim2DInstanceHandle srcHandle,
        const Anim2DClipDef& clip,
        float prevTimeSec,
        float newTimeSec,
        bool wrapped,
        bool allowZeroEdge = true);
    void EmitClipZeroTimeTriggers(
        Anim2DInstanceHandle srcHandle,
        const Anim2DClipDef& clip);

    std::vector<InstanceSlot> instances_;
    std::vector<std::uint32_t> freeList_;
    std::vector<Anim2DInstanceHandle> pendingDestroyList_;
    std::vector<Anim2DFiredEvent> firedEvents_;
    std::vector<Anim2DFiredAudio> firedAudios_;
};

} // namespace aero_engine::anim2d
