#include "aero_engine/ecs/SparseSetWorld.hpp"

#include <unordered_set>

namespace aero_engine::ecs {

void SparseSetWorld::Clear() noexcept {
    slots_.clear();
    freeIndices_.clear();
    docIdToHandle_.clear();
    topoOrder_.clear();
    worldMatrices_.Clear();
    transforms.Clear();
    cameras.Clear();
    sprites2D.Clear();
    animatedSprites2D.Clear();
    animationPlayers.Clear();
    animationTrees.Clear();
    tilemaps2D.Clear();
    tilemapGrids.Clear();
    tilemapLayers.Clear();
    meshes3D.Clear();
    dirLights3D.Clear();
    pointLights3D.Clear();
    spotLights3D.Clear();
    environments.Clear();
    collisions2D.Clear();
    colliders3D.Clear();
    rigidBodies2D.Clear();
    rigidBodies3D.Clear();
    audioSources.Clear();
    audioListeners.Clear();
    sequencers.Clear();
    uiMounts.Clear();
    motionScenes.Clear();
    animators2D.Clear();
    sockets2D.Clear();
    characterBodies2D.Clear();
    pointLights2D.Clear();
    particleEmitters2D.Clear();
    particleEmitters3D.Clear();
    animators3D.Clear();
    characterBodies3D.Clear();
    navAgents3D.Clear();
    hierarchyDirty_ = true;
    aliveCount_ = 0u;
}

EntityHandle SparseSetWorld::CreateEntity(
    std::string name,
    EntityHandle parent,
    std::uint64_t documentEntityId) {
    std::uint32_t slotIdx = 0u;
    if (!freeIndices_.empty()) {
        slotIdx = freeIndices_.back();
        freeIndices_.pop_back();
    } else {
        slotIdx = static_cast<std::uint32_t>(slots_.size());
        slots_.emplace_back();
    }

    EntitySlotMeta& slot = slots_[slotIdx];
    slot.alive = true;
    slot.active = true;
    slot.locked = false;
    slot.documentEntityId = documentEntityId;
    slot.parent = IsAlive(parent) ? parent : EntityHandle{};
    slot.name = std::move(name);
    slot.uniqueName.clear();

    const EntityHandle h{slotIdx, slot.generation};
    if (documentEntityId != 0u) {
        docIdToHandle_[documentEntityId] = h;
    }
    transforms.EmplaceOrReplace(h, FloatTransform3D{});
    worldMatrices_.EmplaceOrReplace(h, FloatMat4::Identity());
    ++aliveCount_;
    hierarchyDirty_ = true;
    return h;
}

bool SparseSetWorld::DestroyEntity(EntityHandle h) {
    if (!IsAlive(h)) return false;

    // Collect subtree
    std::vector<EntityHandle> toDestroy{h};
    for (std::size_t k = 0; k < toDestroy.size(); ++k) {
        const EntityHandle cur = toDestroy[k];
        for (std::uint32_t i = 0; i < static_cast<std::uint32_t>(slots_.size()); ++i) {
            if (!slots_[i].alive) continue;
            if (slots_[i].parent == cur) {
                toDestroy.push_back(EntityHandle{i, slots_[i].generation});
            }
        }
    }

    for (const EntityHandle victim : toDestroy) {
        if (!IsAlive(victim)) continue;
        EntitySlotMeta& slot = slots_[victim.index];
        if (slot.documentEntityId != 0u) {
            docIdToHandle_.erase(slot.documentEntityId);
        }
        transforms.Remove(victim);
        worldMatrices_.Remove(victim);
        cameras.Remove(victim);
        sprites2D.Remove(victim);
        animatedSprites2D.Remove(victim);
        animationPlayers.Remove(victim);
        animationTrees.Remove(victim);
        tilemaps2D.Remove(victim);
        tilemapGrids.Remove(victim);
        tilemapLayers.Remove(victim);
        meshes3D.Remove(victim);
        dirLights3D.Remove(victim);
        pointLights3D.Remove(victim);
        spotLights3D.Remove(victim);
        environments.Remove(victim);
        collisions2D.Remove(victim);
        colliders3D.Remove(victim);
        rigidBodies2D.Remove(victim);
        rigidBodies3D.Remove(victim);
        audioSources.Remove(victim);
        audioListeners.Remove(victim);
        sequencers.Remove(victim);
        uiMounts.Remove(victim);
        motionScenes.Remove(victim);
        animators2D.Remove(victim);
        sockets2D.Remove(victim);
        characterBodies2D.Remove(victim);
        pointLights2D.Remove(victim);
        particleEmitters2D.Remove(victim);
        particleEmitters3D.Remove(victim);
        animators3D.Remove(victim);
        characterBodies3D.Remove(victim);
        navAgents3D.Remove(victim);

        slot.alive = false;
        slot.parent = {};
        ++slot.generation;
        if (slot.generation == 0u) slot.generation = 1u;
        freeIndices_.push_back(victim.index);
        if (aliveCount_ > 0u) --aliveCount_;
    }

    hierarchyDirty_ = true;
    return true;
}

bool SparseSetWorld::IsAlive(EntityHandle h) const noexcept {
    return h.Valid() && h.index < slots_.size() &&
           slots_[h.index].alive && slots_[h.index].generation == h.generation;
}

EntityHandle SparseSetWorld::FindByDocumentId(std::uint64_t docEntityId) const noexcept {
    const auto it = docIdToHandle_.find(docEntityId);
    return it != docIdToHandle_.end() ? it->second : EntityHandle{};
}

const EntitySlotMeta* SparseSetWorld::GetMeta(EntityHandle h) const noexcept {
    return IsAlive(h) ? &slots_[h.index] : nullptr;
}

EntitySlotMeta* SparseSetWorld::GetMetaMutable(EntityHandle h) noexcept {
    return IsAlive(h) ? &slots_[h.index] : nullptr;
}

bool SparseSetWorld::SetParent(EntityHandle child, EntityHandle newParent) {
    if (!IsAlive(child) || child == newParent) return false;
    if (newParent.Valid()) {
        if (!IsAlive(newParent)) return false;
        // Cycle guard
        EntityHandle cur = newParent;
        int guard = 0;
        while (cur.Valid() && guard++ < 1024) {
            if (cur == child) return false;
            const auto* m = GetMeta(cur);
            cur = m ? m->parent : EntityHandle{};
        }
    }
    slots_[child.index].parent = newParent;
    hierarchyDirty_ = true;
    return true;
}

void SparseSetWorld::RebuildTopologicalOrder() {
    topoOrder_.clear();
    topoOrder_.reserve(aliveCount_);
    std::vector<std::uint8_t> state(slots_.size(), 0u); // 0=unvisited, 1=visiting, 2=emitted

    auto emitChain = [&](auto& self, std::uint32_t idx) -> void {
        if (idx >= slots_.size() || !slots_[idx].alive || state[idx] == 2u) return;
        if (state[idx] == 1u) {
            // Break pathological cycle defensively
            slots_[idx].parent = {};
        } else {
            state[idx] = 1u;
            const EntityHandle p = slots_[idx].parent;
            if (IsAlive(p)) {
                self(self, p.index);
            }
        }
        state[idx] = 2u;
        topoOrder_.push_back(EntityHandle{idx, slots_[idx].generation});
    };

    for (std::uint32_t i = 0; i < static_cast<std::uint32_t>(slots_.size()); ++i) {
        if (slots_[i].alive && state[i] == 0u) {
            emitChain(emitChain, i);
        }
    }
    hierarchyDirty_ = false;
}

void SparseSetWorld::UpdateWorldMatrices() {
    if (hierarchyDirty_) {
        RebuildTopologicalOrder();
    }
    // Single flat linear pass: every parent is guaranteed to appear before its children!
    for (const EntityHandle h : topoOrder_) {
        const auto* local = transforms.TryGet(h);
        const FloatMat4 localMat = local ? local->ToMatrix() : FloatMat4::Identity();
        const EntityHandle p = slots_[h.index].parent;
        if (IsAlive(p)) {
            const auto* pWorld = worldMatrices_.TryGet(p);
            const FloatMat4 combined = pWorld ? pWorld->Multiply(localMat) : localMat;
            worldMatrices_.EmplaceOrReplace(h, combined);
        } else {
            worldMatrices_.EmplaceOrReplace(h, localMat);
        }
    }
}

FloatMat4 SparseSetWorld::GetWorldMatrix(EntityHandle h) const noexcept {
    if (const auto* m = worldMatrices_.TryGet(h)) {
        return *m;
    }
    return FloatMat4::Identity();
}

bool SparseSetWorld::ApplyBinaryFieldPatch(
    std::uint64_t docEntityId,
    ComponentTypeId componentTypeId,
    std::uint16_t fieldOffset,
    const void* rawBytes,
    std::uint16_t byteSize) noexcept {
    const EntityHandle h = FindByDocumentId(docEntityId);
    if (!IsAlive(h) || !rawBytes || byteSize == 0u) return false;

    if (componentTypeId == HashComponentType("Transform")) return transforms.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("CameraComponent")) return cameras.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("Sprite2D") || componentTypeId == HashComponentType("SpriteRenderer2D")) return sprites2D.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("AnimatedSprite2D")) return animatedSprites2D.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("AnimationPlayer")) return animationPlayers.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("AnimationTree")) return animationTrees.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("Tilemap2D")) return tilemaps2D.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("TilemapGrid")) return tilemapGrids.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("TilemapLayer")) return tilemapLayers.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("MeshRenderer3D")) return meshes3D.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("DirectionalLight3D")) return dirLights3D.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("PointLight3D")) return pointLights3D.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("SpotLight3D")) return spotLights3D.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("WorldEnvironment")) return environments.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("Collision2D") || componentTypeId == HashComponentType("Collider2D")) return collisions2D.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("Collider3D")) return colliders3D.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("RigidBody2D")) return rigidBodies2D.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("RigidBody3D")) return rigidBodies3D.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("AudioSource")) return audioSources.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("AudioListener")) return audioListeners.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("SequencerPlayer")) return sequencers.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("UiDocumentMount")) return uiMounts.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("MotionScene")) return motionScenes.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("Animator2D")) return animators2D.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("Socket2D") || componentTypeId == HashComponentType("SocketMount")) return sockets2D.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("CharacterBody2D")) return characterBodies2D.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("PointLight2D")) return pointLights2D.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("ParticleEmitter2D")) return particleEmitters2D.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("ParticleEmitter3D")) return particleEmitters3D.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("Animator3D")) return animators3D.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("CharacterBody3D")) return characterBodies3D.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    if (componentTypeId == HashComponentType("NavAgent3D")) return navAgents3D.PatchPodField(h, fieldOffset, rawBytes, byteSize);
    return false;
}

void SparseSetWorld::BuildFromSceneDocument(const SceneDocument& doc, const PrefabResolverFn& resolver) {
    Clear();
    const auto flattened = doc.Flatten(resolver);
    std::unordered_map<std::uint64_t, EntityHandle> flatIdMap;

    for (const auto& fe : flattened) {
        const EntityRecord& e = fe.resolved;
        const std::uint64_t regDocId = (fe.prefabSubEntityId == 0 && fe.documentEntityId != 0) ? fe.documentEntityId : e.id;
        const EntityHandle h = CreateEntity(e.name, {}, regDocId);
        flatIdMap[e.id] = h;
        if (auto* meta = GetMetaMutable(h)) {
            meta->active = e.active;
            meta->locked = e.locked;
            meta->uniqueName = e.uniqueName;
        }
        transforms.EmplaceOrReplace(h, e.localTransform);
        if (e.camera) cameras.EmplaceOrReplace(h, *e.camera);
        if (e.sprite2D) sprites2D.EmplaceOrReplace(h, *e.sprite2D);
        if (e.animatedSprite2D) animatedSprites2D.EmplaceOrReplace(h, *e.animatedSprite2D);
        if (e.animationPlayer) animationPlayers.EmplaceOrReplace(h, *e.animationPlayer);
        if (e.animationTree) animationTrees.EmplaceOrReplace(h, *e.animationTree);
        if (e.tilemap2D) tilemaps2D.EmplaceOrReplace(h, *e.tilemap2D);
        if (e.tilemapGrid) tilemapGrids.EmplaceOrReplace(h, *e.tilemapGrid);
        if (e.tilemapLayer) tilemapLayers.EmplaceOrReplace(h, *e.tilemapLayer);
        if (e.mesh3D) meshes3D.EmplaceOrReplace(h, *e.mesh3D);
        if (e.dirLight3D) dirLights3D.EmplaceOrReplace(h, *e.dirLight3D);
        if (e.pointLight3D) pointLights3D.EmplaceOrReplace(h, *e.pointLight3D);
        if (e.spotLight3D) spotLights3D.EmplaceOrReplace(h, *e.spotLight3D);
        if (e.worldEnvironment) environments.EmplaceOrReplace(h, *e.worldEnvironment);
        if (e.collision2D) collisions2D.EmplaceOrReplace(h, *e.collision2D);
        if (e.collider3D) colliders3D.EmplaceOrReplace(h, *e.collider3D);
        if (e.rigidBody2D) rigidBodies2D.EmplaceOrReplace(h, *e.rigidBody2D);
        if (e.rigidBody3D) rigidBodies3D.EmplaceOrReplace(h, *e.rigidBody3D);
        if (e.audioSource) audioSources.EmplaceOrReplace(h, *e.audioSource);
        if (e.audioListener) audioListeners.EmplaceOrReplace(h, *e.audioListener);
        if (e.sequencerPlayer) sequencers.EmplaceOrReplace(h, *e.sequencerPlayer);
        if (e.uiDocumentMount) uiMounts.EmplaceOrReplace(h, *e.uiDocumentMount);
        if (e.motionScene) motionScenes.EmplaceOrReplace(h, *e.motionScene);
        if (e.animator2D) animators2D.EmplaceOrReplace(h, *e.animator2D);
        if (e.socket2D) sockets2D.EmplaceOrReplace(h, *e.socket2D);
        if (e.characterBody2D) characterBodies2D.EmplaceOrReplace(h, *e.characterBody2D);
        if (e.pointLight2D) pointLights2D.EmplaceOrReplace(h, *e.pointLight2D);
        if (e.particleEmitter2D) particleEmitters2D.EmplaceOrReplace(h, *e.particleEmitter2D);
        if (e.particleEmitter3D) particleEmitters3D.EmplaceOrReplace(h, *e.particleEmitter3D);
        if (e.animator3D) animators3D.EmplaceOrReplace(h, *e.animator3D);
        if (e.characterBody3D) characterBodies3D.EmplaceOrReplace(h, *e.characterBody3D);
        if (e.navAgent3D) navAgents3D.EmplaceOrReplace(h, *e.navAgent3D);
    }

    for (const auto& fe : flattened) {
        const EntityRecord& e = fe.resolved;
        if (e.parentId != 0) {
            const auto cIt = flatIdMap.find(e.id);
            const auto pIt = flatIdMap.find(e.parentId);
            if (cIt != flatIdMap.end() && pIt != flatIdMap.end()) {
                (void)SetParent(cIt->second, pIt->second);
            }
        }
    }

    UpdateWorldMatrices();
}

void SparseSetWorld::ExportToSceneDocument(SceneDocument& outDoc) const {
    outDoc.EntitiesMutable().clear();
    for (std::uint32_t i = 0; i < static_cast<std::uint32_t>(slots_.size()); ++i) {
        const EntitySlotMeta& slot = slots_[i];
        if (!slot.alive) continue;
        const EntityHandle h{i, slot.generation};
        const std::uint64_t eid = slot.documentEntityId != 0u ? slot.documentEntityId : static_cast<std::uint64_t>(i + 1u);
        std::uint64_t pid = 0u;
        if (IsAlive(slot.parent)) {
            const auto& pm = slots_[slot.parent.index];
            pid = pm.documentEntityId != 0u ? pm.documentEntityId : static_cast<std::uint64_t>(slot.parent.index + 1u);
        }
        EntityRecord& rec = outDoc.CreateEntity(slot.name, pid, eid);
        rec.active = slot.active;
        rec.locked = slot.locked;
        rec.uniqueName = slot.uniqueName;
        if (const auto* tr = transforms.TryGet(h)) rec.localTransform = *tr;
        if (const auto* c = cameras.TryGet(h)) rec.camera = *c;
        if (const auto* c = sprites2D.TryGet(h)) rec.sprite2D = *c;
        if (const auto* c = animatedSprites2D.TryGet(h)) rec.animatedSprite2D = *c;
        if (const auto* c = animationPlayers.TryGet(h)) rec.animationPlayer = *c;
        if (const auto* c = animationTrees.TryGet(h)) rec.animationTree = *c;
        if (const auto* c = tilemaps2D.TryGet(h)) rec.tilemap2D = *c;
        if (const auto* c = tilemapGrids.TryGet(h)) rec.tilemapGrid = *c;
        if (const auto* c = tilemapLayers.TryGet(h)) rec.tilemapLayer = *c;
        if (const auto* c = meshes3D.TryGet(h)) rec.mesh3D = *c;
        if (const auto* c = dirLights3D.TryGet(h)) rec.dirLight3D = *c;
        if (const auto* c = pointLights3D.TryGet(h)) rec.pointLight3D = *c;
        if (const auto* c = spotLights3D.TryGet(h)) rec.spotLight3D = *c;
        if (const auto* c = environments.TryGet(h)) rec.worldEnvironment = *c;
        if (const auto* c = collisions2D.TryGet(h)) rec.collision2D = *c;
        if (const auto* c = colliders3D.TryGet(h)) rec.collider3D = *c;
        if (const auto* c = rigidBodies2D.TryGet(h)) rec.rigidBody2D = *c;
        if (const auto* c = rigidBodies3D.TryGet(h)) rec.rigidBody3D = *c;
        if (const auto* c = audioSources.TryGet(h)) rec.audioSource = *c;
        if (const auto* c = audioListeners.TryGet(h)) rec.audioListener = *c;
        if (const auto* c = sequencers.TryGet(h)) rec.sequencerPlayer = *c;
        if (const auto* c = uiMounts.TryGet(h)) rec.uiDocumentMount = *c;
        if (const auto* c = motionScenes.TryGet(h)) rec.motionScene = *c;
        if (const auto* c = animators2D.TryGet(h)) rec.animator2D = *c;
        if (const auto* c = sockets2D.TryGet(h)) rec.socket2D = *c;
        if (const auto* c = characterBodies2D.TryGet(h)) rec.characterBody2D = *c;
        if (const auto* c = pointLights2D.TryGet(h)) rec.pointLight2D = *c;
        if (const auto* c = particleEmitters2D.TryGet(h)) rec.particleEmitter2D = *c;
        if (const auto* c = particleEmitters3D.TryGet(h)) rec.particleEmitter3D = *c;
        if (const auto* c = animators3D.TryGet(h)) rec.animator3D = *c;
        if (const auto* c = characterBodies3D.TryGet(h)) rec.characterBody3D = *c;
        if (const auto* c = navAgents3D.TryGet(h)) rec.navAgent3D = *c;
    }
}

std::vector<FlattenedEntity> SparseSetWorld::BuildRenderableSnapshot() const {
    std::vector<FlattenedEntity> out;
    out.reserve(aliveCount_);
    for (const EntityHandle h : topoOrder_) {
        if (!IsAlive(h)) continue;
        const EntitySlotMeta& slot = slots_[h.index];
        FlattenedEntity fe{};
        const std::uint64_t eid = slot.documentEntityId != 0u ? slot.documentEntityId : static_cast<std::uint64_t>(h.index + 1u);
        fe.documentEntityId = eid;
        fe.resolved.id = eid;
        fe.resolved.name = slot.name;
        fe.resolved.uniqueName = slot.uniqueName;
        fe.resolved.active = slot.active;
        fe.resolved.locked = slot.locked;
        if (IsAlive(slot.parent)) {
            const auto& pm = slots_[slot.parent.index];
            fe.resolved.parentId = pm.documentEntityId != 0u ? pm.documentEntityId : static_cast<std::uint64_t>(slot.parent.index + 1u);
        }
        if (const auto* tr = transforms.TryGet(h)) fe.resolved.localTransform = *tr;
        if (const auto* c = cameras.TryGet(h)) fe.resolved.camera = *c;
        if (const auto* c = sprites2D.TryGet(h)) fe.resolved.sprite2D = *c;
        if (const auto* c = animatedSprites2D.TryGet(h)) fe.resolved.animatedSprite2D = *c;
        if (const auto* c = animationPlayers.TryGet(h)) fe.resolved.animationPlayer = *c;
        if (const auto* c = animationTrees.TryGet(h)) fe.resolved.animationTree = *c;
        if (const auto* c = tilemaps2D.TryGet(h)) fe.resolved.tilemap2D = *c;
        if (const auto* c = tilemapGrids.TryGet(h)) fe.resolved.tilemapGrid = *c;
        if (const auto* c = tilemapLayers.TryGet(h)) fe.resolved.tilemapLayer = *c;
        if (const auto* c = meshes3D.TryGet(h)) fe.resolved.mesh3D = *c;
        if (const auto* c = dirLights3D.TryGet(h)) fe.resolved.dirLight3D = *c;
        if (const auto* c = pointLights3D.TryGet(h)) fe.resolved.pointLight3D = *c;
        if (const auto* c = spotLights3D.TryGet(h)) fe.resolved.spotLight3D = *c;
        if (const auto* c = environments.TryGet(h)) fe.resolved.worldEnvironment = *c;
        if (const auto* c = collisions2D.TryGet(h)) fe.resolved.collision2D = *c;
        if (const auto* c = colliders3D.TryGet(h)) fe.resolved.collider3D = *c;
        if (const auto* c = rigidBodies2D.TryGet(h)) fe.resolved.rigidBody2D = *c;
        if (const auto* c = rigidBodies3D.TryGet(h)) fe.resolved.rigidBody3D = *c;
        if (const auto* c = audioSources.TryGet(h)) fe.resolved.audioSource = *c;
        if (const auto* c = audioListeners.TryGet(h)) fe.resolved.audioListener = *c;
        if (const auto* c = sequencers.TryGet(h)) fe.resolved.sequencerPlayer = *c;
        if (const auto* c = uiMounts.TryGet(h)) fe.resolved.uiDocumentMount = *c;
        if (const auto* c = motionScenes.TryGet(h)) fe.resolved.motionScene = *c;
        if (const auto* c = animators2D.TryGet(h)) fe.resolved.animator2D = *c;
        if (const auto* c = sockets2D.TryGet(h)) fe.resolved.socket2D = *c;
        if (const auto* c = characterBodies2D.TryGet(h)) fe.resolved.characterBody2D = *c;
        if (const auto* c = pointLights2D.TryGet(h)) fe.resolved.pointLight2D = *c;
        if (const auto* c = particleEmitters2D.TryGet(h)) fe.resolved.particleEmitter2D = *c;
        if (const auto* c = particleEmitters3D.TryGet(h)) fe.resolved.particleEmitter3D = *c;
        if (const auto* c = animators3D.TryGet(h)) fe.resolved.animator3D = *c;
        if (const auto* c = characterBodies3D.TryGet(h)) fe.resolved.characterBody3D = *c;
        if (const auto* c = navAgents3D.TryGet(h)) fe.resolved.navAgent3D = *c;
        out.push_back(std::move(fe));
    }
    return out;
}

} // namespace aero_engine::ecs
