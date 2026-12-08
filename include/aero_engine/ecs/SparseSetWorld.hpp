#pragma once

#include "aero_engine/ecs/ComponentRegistry.hpp"
#include "aero_engine/world/SceneDocument.hpp"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>
#include <type_traits>
#include <unordered_map>
#include <vector>

namespace aero_engine::ecs {

struct EntityHandle {
    std::uint32_t index = 0u;
    std::uint32_t generation = 0u;

    [[nodiscard]] constexpr bool Valid() const noexcept { return generation != 0u; }
    [[nodiscard]] constexpr std::uint64_t Pack() const noexcept {
        return (static_cast<std::uint64_t>(generation) << 32u) | static_cast<std::uint64_t>(index);
    }
    [[nodiscard]] static constexpr EntityHandle Unpack(std::uint64_t packed) noexcept {
        return EntityHandle{
            static_cast<std::uint32_t>(packed & 0xFFFFFFFFULL),
            static_cast<std::uint32_t>((packed >> 32u) & 0xFFFFFFFFULL)};
    }
    constexpr bool operator==(const EntityHandle& o) const noexcept {
        return index == o.index && generation == o.generation;
    }
    constexpr bool operator!=(const EntityHandle& o) const noexcept { return !(*this == o); }
};

// Cache-friendly contiguous Sparse-Set Component Pool (/GR- zero-RTTI safe).
template <typename T>
class SparseSetPool {
public:
    static constexpr std::uint32_t kInvalidDense = 0xFFFFFFFFu;

    void Clear() noexcept {
        sparse_.clear();
        denseEntities_.clear();
        denseData_.clear();
    }

    [[nodiscard]] bool Contains(EntityHandle h) const noexcept {
        if (!h.Valid() || h.index >= sparse_.size()) return false;
        const std::uint32_t denseIdx = sparse_[h.index];
        return denseIdx != kInvalidDense &&
               denseIdx < denseEntities_.size() &&
               denseEntities_[denseIdx] == h;
    }

    T& EmplaceOrReplace(EntityHandle h, T value = T{}) {
        if (h.index >= sparse_.size()) {
            sparse_.resize(static_cast<std::size_t>(h.index) + 1u, kInvalidDense);
        }
        const std::uint32_t existing = sparse_[h.index];
        if (existing != kInvalidDense && existing < denseEntities_.size() && denseEntities_[existing] == h) {
            denseData_[existing] = std::move(value);
            return denseData_[existing];
        }
        const auto denseIdx = static_cast<std::uint32_t>(denseData_.size());
        sparse_[h.index] = denseIdx;
        denseEntities_.push_back(h);
        denseData_.push_back(std::move(value));
        return denseData_.back();
    }

    bool Remove(EntityHandle h) noexcept {
        if (!Contains(h)) return false;
        const std::uint32_t victimDense = sparse_[h.index];
        const std::uint32_t lastDense = static_cast<std::uint32_t>(denseData_.size() - 1u);
        if (victimDense != lastDense) {
            const EntityHandle movedEntity = denseEntities_[lastDense];
            denseEntities_[victimDense] = movedEntity;
            denseData_[victimDense] = std::move(denseData_[lastDense]);
            sparse_[movedEntity.index] = victimDense;
        }
        denseEntities_.pop_back();
        denseData_.pop_back();
        sparse_[h.index] = kInvalidDense;
        return true;
    }

    [[nodiscard]] T* TryGet(EntityHandle h) noexcept {
        if (!Contains(h)) return nullptr;
        return &denseData_[sparse_[h.index]];
    }

    [[nodiscard]] const T* TryGet(EntityHandle h) const noexcept {
        if (!Contains(h)) return nullptr;
        return &denseData_[sparse_[h.index]];
    }

    // O(1) direct binary field patch from Shared-Memory RingBuffer
    bool PatchPodField(EntityHandle h, std::uint16_t byteOffset, const void* srcBytes, std::uint16_t byteSize) noexcept {
        static_assert(std::is_standard_layout_v<T> || sizeof(T) > 0u, "Component type must be complete");
        T* comp = TryGet(h);
        if (!comp || !srcBytes || byteSize == 0u) return false;
        if (static_cast<std::size_t>(byteOffset) + static_cast<std::size_t>(byteSize) > sizeof(T)) {
            return false;
        }
        std::memcpy(reinterpret_cast<std::uint8_t*>(comp) + byteOffset, srcBytes, byteSize);
        return true;
    }

    [[nodiscard]] std::size_t Size() const noexcept { return denseData_.size(); }
    [[nodiscard]] bool Empty() const noexcept { return denseData_.empty(); }
    [[nodiscard]] const std::vector<EntityHandle>& Entities() const noexcept { return denseEntities_; }
    [[nodiscard]] const std::vector<T>& Data() const noexcept { return denseData_; }
    [[nodiscard]] std::vector<T>& DataMutable() noexcept { return denseData_; }

private:
    std::vector<std::uint32_t> sparse_;
    std::vector<EntityHandle> denseEntities_;
    std::vector<T> denseData_;
};

struct EntitySlotMeta {
    std::uint32_t generation = 1u;
    bool alive = false;
    bool active = true;
    bool locked = false;
    std::uint64_t documentEntityId = 0u;
    EntityHandle parent{};
    std::string name;
    std::string uniqueName;
};

// High-performance Sparse-Set ECS World with flat topologically-sorted Transform propagation
// and O(1) binary Shared-Memory patching.
class SparseSetWorld {
public:
    void Clear() noexcept;

    [[nodiscard]] EntityHandle CreateEntity(
        std::string name = "Entity",
        EntityHandle parent = {},
        std::uint64_t documentEntityId = 0u);
    bool DestroyEntity(EntityHandle h);
    [[nodiscard]] bool IsAlive(EntityHandle h) const noexcept;
    [[nodiscard]] EntityHandle FindByDocumentId(std::uint64_t docEntityId) const noexcept;
    [[nodiscard]] const EntitySlotMeta* GetMeta(EntityHandle h) const noexcept;
    [[nodiscard]] EntitySlotMeta* GetMetaMutable(EntityHandle h) noexcept;
    bool SetParent(EntityHandle child, EntityHandle newParent);

    // Single-pass non-recursive parent-before-child WorldMatrix propagation
    void UpdateWorldMatrices();
    [[nodiscard]] FloatMat4 GetWorldMatrix(EntityHandle h) const noexcept;

    // O(1) binary field patch routed by ComponentTypeId + FieldOffset
    bool ApplyBinaryFieldPatch(
        std::uint64_t docEntityId,
        ComponentTypeId componentTypeId,
        std::uint16_t fieldOffset,
        const void* rawBytes,
        std::uint16_t byteSize) noexcept;

    // Lossless synchronization with SceneDocument
    void BuildFromSceneDocument(const SceneDocument& doc, const PrefabResolverFn& resolver = nullptr);
    void ExportToSceneDocument(SceneDocument& outDoc) const;
    [[nodiscard]] std::vector<FlattenedEntity> BuildRenderableSnapshot() const;

    [[nodiscard]] std::size_t AliveCount() const noexcept { return aliveCount_; }

    // Contiguous Component Pools
    SparseSetPool<FloatTransform3D> transforms;
    SparseSetPool<CameraComponent> cameras;
    SparseSetPool<Sprite2DData> sprites2D;
    SparseSetPool<AnimatedSprite2DData> animatedSprites2D;
    SparseSetPool<AnimationPlayerData> animationPlayers;
    SparseSetPool<AnimationTreeData> animationTrees;
    SparseSetPool<Tilemap2D> tilemaps2D;
    SparseSetPool<TilemapGrid> tilemapGrids;
    SparseSetPool<TilemapLayerComponent> tilemapLayers;
    SparseSetPool<MeshRenderer3D> meshes3D;
    SparseSetPool<DirectionalLight3D> dirLights3D;
    SparseSetPool<PointLight3D> pointLights3D;
    SparseSetPool<SpotLight3D> spotLights3D;
    SparseSetPool<WorldEnvironment> environments;
    SparseSetPool<Collision2DData> collisions2D;
    SparseSetPool<Collider3DData> colliders3D;
    SparseSetPool<RigidBody2DData> rigidBodies2D;
    SparseSetPool<RigidBody3DData> rigidBodies3D;
    SparseSetPool<AudioSourceData> audioSources;
    SparseSetPool<AudioListenerData> audioListeners;
    SparseSetPool<SequencerPlayerData> sequencers;
    SparseSetPool<UiDocumentMountData> uiMounts;
    SparseSetPool<MotionSceneData> motionScenes;
    SparseSetPool<Animator2DData> animators2D;
    SparseSetPool<Socket2DData> sockets2D;
    SparseSetPool<CharacterBody2DData> characterBodies2D;
    SparseSetPool<PointLight2DData> pointLights2D;
    SparseSetPool<ParticleEmitter2DData> particleEmitters2D;
    SparseSetPool<ParticleEmitter3DData> particleEmitters3D;
    SparseSetPool<Animator3DData> animators3D;
    SparseSetPool<CharacterBody3DData> characterBodies3D;
    SparseSetPool<NavAgent3DData> navAgents3D;

private:
    void RebuildTopologicalOrder();

    std::vector<EntitySlotMeta> slots_;
    std::vector<std::uint32_t> freeIndices_;
    std::unordered_map<std::uint64_t, EntityHandle> docIdToHandle_;
    std::vector<EntityHandle> topoOrder_;
    SparseSetPool<FloatMat4> worldMatrices_;
    bool hierarchyDirty_ = true;
    std::size_t aliveCount_ = 0u;
};

} // namespace aero_engine::ecs
