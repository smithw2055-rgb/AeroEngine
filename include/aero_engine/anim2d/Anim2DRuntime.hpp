#pragma once

#include "aero_engine/anim2d/Anim2DAsset.hpp"

#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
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

struct Anim2DEvaluatedSocket {
    std::uint64_t nameHash64 = 0u;
    std::string name;
    float localX = 0.0f;
    float localY = 0.0f;
    float rotationDeg = 0.0f;
    float scaleX = 1.0f;
    float scaleY = 1.0f;
    std::int32_t sortingOrderOffset = 0;
    bool visible = true;
    bool flipX = false;
};

struct Anim2DEvaluatedOverlay {
    std::string name;
    std::string socketName;
    std::string texturePath;
    std::string sliceName;
    float localX = 0.0f;
    float localY = 0.0f;
    float rotationDeg = 0.0f;
    float width = 0.55f;
    float height = 0.55f;
    std::int32_t sortingOrderOffset = 2;
    Anim2DBlendMode blendMode = Anim2DBlendMode::Additive;
    bool flipX = false;
};

struct Anim2DEvaluatedPart {
    std::uint64_t nameHash64 = 0u;
    std::string name;
    std::string parentName;
    Anim2DPartKind kind = Anim2DPartKind::Sprite;
    std::uint32_t parentIndex = kInvalidIndex;
    std::int32_t dir32 = 0;
    std::uint32_t dirSlotIndex = 0u;
    bool mirrorX = false;
    bool flipX = false;
    bool flipY = false;
    bool visible = true;
    float localX = 0.0f;
    float localY = 0.0f;
    float rotationDeg = 0.0f;
    float scaleX = 1.0f;
    float scaleY = 1.0f;
    float worldX = 0.0f;
    float worldY = 0.0f;
    float worldRotationDeg = 0.0f;
    float worldScaleX = 1.0f;
    float worldScaleY = 1.0f;
    std::int32_t sortingOrderOffset = 0;
    std::string seqName;
    std::uint32_t frameIndex = 0u;
    std::string sliceName;
    float pivotX = 0.5f;
    float pivotY = 0.5f;
    float worldWidth = 0.0f;
    float worldHeight = 0.0f;
    std::string baseColorPath;
    std::string normalMapPath;
    std::string emissiveMapPath;
    std::string maskMapPath;
    bool packedSpriteMaps = true;
    bool lit2D = true;
    bool useMaskTint = true;
    Anim2DBlendMode blendMode = Anim2DBlendMode::Alpha;
};

struct Anim2DEvaluatedPose {
    std::uint32_t clipIndex = kInvalidIndex;
    std::uint32_t frameIndex = 0u;
    std::uint32_t dirSlotIndex = 0u;
    std::int32_t dir32 = 0;
    bool mirrorX = false;
    bool flipX = false;
    bool flipY = false;
    float clipTimeSec = 0.0f;
    float clipDurationSec = 0.0f;
    float pivotX = 0.5f;
    float pivotY = 0.5f;
    float worldWidth = 0.0f;
    float worldHeight = 0.0f;
    std::string currentStateName;
    std::string clipName;
    std::string overlayStateName;
    std::string overlayClipName;
    bool overlayActive = false;
    std::string sliceName;
    std::string baseColorPath;
    std::string normalMapPath;
    std::string emissiveMapPath;
    std::string maskMapPath;
    bool packedSpriteMaps = true;
    bool lit2D = true;
    bool useMaskTint = true;
    Anim2DBlendMode blendMode = Anim2DBlendMode::Alpha;
    std::vector<Anim2DEvaluatedSocket> sockets;
    std::vector<Anim2DEvaluatedOverlay> activeOverlays;
    std::vector<Anim2DEvaluatedPart> parts;
};

struct Anim2DFiredScriptAction {
    Anim2DInstanceHandle source{};
    Anim2DScriptActionDef action{};
};

struct Anim2DFiredEvent {
    Anim2DInstanceHandle source{};
    std::string name;
    float timeSec = 0.0f;
    std::int32_t intArg = 0;
    float floatArg = 0.0f;
    std::string stringArg;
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
    [[nodiscard]] const Anim2DControllerAsset* GetAsset(Anim2DInstanceHandle handle) const noexcept;
    [[nodiscard]] const Anim2DEvaluatedPose* GetEvaluatedPose(Anim2DInstanceHandle handle) const noexcept;
    [[nodiscard]] bool FindEvaluatedSocket(
        Anim2DInstanceHandle handle,
        std::string_view socketName,
        Anim2DEvaluatedSocket& outSocket) const noexcept;
    [[nodiscard]] bool FindEvaluatedPart(
        Anim2DInstanceHandle handle,
        std::string_view partName,
        Anim2DEvaluatedPart& outPart) const noexcept;

    bool SetPaused(Anim2DInstanceHandle handle, bool paused);
    bool SetSpeed(Anim2DInstanceHandle handle, float speed);
    bool SetDirectionIndex(Anim2DInstanceHandle handle, std::int32_t dir32);
    bool SetDirectionAngleDeg(Anim2DInstanceHandle handle, float angleDeg);
    [[nodiscard]] std::int32_t GetDirectionIndex(Anim2DInstanceHandle handle) const noexcept;

    bool SetFloat(Anim2DInstanceHandle handle, std::string_view name, float value);
    bool SetInt(Anim2DInstanceHandle handle, std::string_view name, std::int32_t value);
    bool SetBool(Anim2DInstanceHandle handle, std::string_view name, bool value);
    bool FireTrigger(Anim2DInstanceHandle handle, std::string_view name);
    [[nodiscard]] float GetParamValue(Anim2DInstanceHandle handle, std::string_view name, float fallback = 0.0f) const noexcept;

    bool PlayState(Anim2DInstanceHandle handle, std::string_view stateOrClipName, float startTimeSec = 0.0f);
    bool PlayLayerState(Anim2DInstanceHandle handle, std::uint32_t layerIdx, std::string_view stateOrClipName, float startTimeSec = 0.0f);
    bool ForceFrame(Anim2DInstanceHandle handle, std::string_view clipName, std::uint32_t frameIdx);
    [[nodiscard]] std::string_view GetCurrentStateName(Anim2DInstanceHandle handle) const noexcept;
    [[nodiscard]] bool EvaluateClipAt(Anim2DInstanceHandle handle, std::uint32_t clipIdx, float timeSec);
    bool SwapAsset(Anim2DInstanceHandle handle, std::shared_ptr<const Anim2DControllerAsset> newAsset);

    bool StepDeterministic(float fixedDtSec);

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

    [[nodiscard]] std::size_t ScriptActionCount() const noexcept { return firedScriptActions_.size(); }
    [[nodiscard]] const Anim2DFiredScriptAction* ScriptActionsData() const noexcept { return firedScriptActions_.data(); }
    void ClearScriptActions() noexcept { firedScriptActions_.clear(); }

    // Stateless evaluator helper (for editor / scrubber)
    [[nodiscard]] static bool EvaluateClipPose(
        const Anim2DControllerAsset& asset,
        std::uint32_t clipIdx,
        float timeSec,
        std::int32_t dir32,
        std::string_view stateName,
        Anim2DEvaluatedPose& outPose);

private:
    struct LayerRuntime {
        std::uint32_t currentStateIdx = kInvalidIndex;
        std::uint32_t directClipIdx = kInvalidIndex;
        std::uint32_t lastResolvedClipIdx = kInvalidIndex;
        bool lastResolvedFlipX = false;
        float stateTimeSec = 0.0f;
        bool stateFinished = false;
    };

    struct InstanceSlot {
        std::uint32_t generation = 1u;
        bool alive = false;
        bool pendingDestroy = false;

        std::shared_ptr<const Anim2DControllerAsset> asset;
        std::int32_t dir32 = 0;
        bool paused = false;
        float speed = 1.0f;
        bool hasForcedFrame = false;
        std::uint32_t forcedClipIdx = kInvalidIndex;
        std::uint32_t forcedFrameIdx = 0u;

        std::vector<float> paramValues;
        std::vector<std::uint8_t> triggerPending;
        std::vector<LayerRuntime> layers;
        Anim2DEvaluatedPose evaluatedPose{};
    };

    InstanceSlot* ResolveMutable(Anim2DInstanceHandle handle) noexcept;
    const InstanceSlot* ResolveConst(Anim2DInstanceHandle handle) const noexcept;
    void EvaluateInstancePose(InstanceSlot& inst);
    void EmitClipEventsInRange(
        Anim2DInstanceHandle srcHandle,
        const Anim2DClipDef& clip,
        float prevTimeSec,
        float newTimeSec,
        bool wrapped);

    std::vector<InstanceSlot> instances_;
    std::vector<std::uint32_t> freeList_;
    std::vector<Anim2DInstanceHandle> pendingDestroyList_;
    std::vector<Anim2DFiredEvent> firedEvents_;
    std::vector<Anim2DFiredScriptAction> firedScriptActions_;
};

} // namespace aero_engine::anim2d
