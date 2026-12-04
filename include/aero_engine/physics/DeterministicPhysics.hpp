#pragma once

#include "aero_engine/physics/IPhysicsBackend.hpp"
#include "realscript/game/GameScripting.h"

#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string_view>
#include <vector>

namespace aero_engine {

enum class RigidBodyType : std::uint8_t {
    Static = 0,
    Dynamic = 1,
    Kinematic = 2,
};

struct PhysicsVec2 {
    double x = 0.0;
    double y = 0.0;

    constexpr bool operator==(const PhysicsVec2& o) const noexcept { return x == o.x && y == o.y; }
    constexpr bool operator!=(const PhysicsVec2& o) const noexcept { return !(*this == o); }
};

struct PhysicsVec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr bool operator==(const PhysicsVec3& o) const noexcept { return x == o.x && y == o.y && z == o.z; }
    constexpr bool operator!=(const PhysicsVec3& o) const noexcept { return !(*this == o); }
};

struct RigidBodySpec2D {
    RigidBodyType bodyType = RigidBodyType::Dynamic;
    double mass = 1.0;
    double gravityScale = 1.0;
    double linearDamping = 0.01;
    double restitution = 0.2;
    double friction = 0.4;
    PhysicsVec2 position{0.0, 0.0};
    PhysicsVec2 velocity{0.0, 0.0};
    PhysicsVec2 accumulatedForce{0.0, 0.0};
    PhysicsVec2 accumulatedImpulse{0.0, 0.0};
    PhysicsVec2 halfExtents{0.5, 0.5};
    PhysicsVec2 offset{0.0, 0.0};
    double radius = 0.5;
    bool isCircle = false;
    std::uint32_t layer = 1u;
    std::uint32_t mask = 0xFFFFFFFFu;
    double rotationRad = 0.0;
    bool fixedRotation = false;
    bool oneWayPlatform = false;
    bool isTrigger = false;
    bool active = true;
};

struct RigidBodySpec3D {
    RigidBodyType bodyType = RigidBodyType::Dynamic;
    double mass = 1.0;
    double gravityScale = 1.0;
    double linearDamping = 0.01;
    double restitution = 0.2;
    double friction = 0.4;
    PhysicsVec3 position{0.0, 0.0, 0.0};
    PhysicsVec3 velocity{0.0, 0.0, 0.0};
    PhysicsVec3 accumulatedForce{0.0, 0.0, 0.0};
    PhysicsVec3 accumulatedImpulse{0.0, 0.0, 0.0};
    PhysicsVec3 halfExtents{0.5, 0.5, 0.5};
    PhysicsVec3 offset{0.0, 0.0, 0.0};
    double radius = 0.5;
    int shapeKind = 0; // 0=Box, 1=Sphere, 2=Capsule
    bool isSphere = false;
    float rotationQuat[4]{0.0f, 0.0f, 0.0f, 1.0f};
    bool freezeRotation = false;
    std::uint32_t layer = 1u;
    std::uint32_t mask = 0xFFFFFFFFu;
    bool isTrigger = false;
    bool active = true;
};

struct PhysicsContact2D {
    std::uint64_t entityA = 0;
    std::uint64_t entityB = 0;
    PhysicsVec2 point{0.0, 0.0};
    PhysicsVec2 normal{0.0, 0.0}; // Points from A to B
    double penetration = 0.0;
    bool isTrigger = false;
};

struct PhysicsContact3D {
    std::uint64_t entityA = 0;
    std::uint64_t entityB = 0;
    PhysicsVec3 point{0.0, 0.0, 0.0};
    PhysicsVec3 normal{0.0, 0.0, 0.0}; // Points from A to B
    double penetration = 0.0;
    bool isTrigger = false;
};

struct PhysicsRaycastHit2D {
    std::uint64_t entity = 0;
    PhysicsVec2 point{0.0, 0.0};
    PhysicsVec2 normal{0.0, 0.0};
    double distance = 0.0;
};

struct PhysicsRaycastHit3D {
    std::uint64_t entity = 0;
    PhysicsVec3 point{0.0, 0.0, 0.0};
    PhysicsVec3 normal{0.0, 0.0, 0.0};
    double distance = 0.0;
};

class DeterministicPhysicsWorld {
public:
    DeterministicPhysicsWorld() = default;

    void Clear() noexcept;

    // Pluggable Backend SPI (Deterministic default; Box2D v3.1 & Jolt Physics industrial backends)
    void SetBackend2D(PhysicsBackend2DKind kind);
    [[nodiscard]] PhysicsBackend2DKind Backend2DKind() const noexcept { return backend2DKind_; }
    [[nodiscard]] std::string_view Backend2DName() const noexcept;

    void SetBackend3D(PhysicsBackend3DKind kind);
    [[nodiscard]] PhysicsBackend3DKind Backend3DKind() const noexcept { return backend3DKind_; }
    [[nodiscard]] std::string_view Backend3DName() const noexcept;

    void SetGravity2D(PhysicsVec2 g) noexcept;
    [[nodiscard]] PhysicsVec2 Gravity2D() const noexcept { return gravity2D_; }

    void SetGravity3D(PhysicsVec3 g) noexcept;
    [[nodiscard]] PhysicsVec3 Gravity3D() const noexcept { return gravity3D_; }

    void SetSolverIterations(std::uint32_t iterations) noexcept;
    [[nodiscard]] std::uint32_t SolverIterations() const noexcept { return solverIterations_; }
    [[nodiscard]] std::uint64_t StepCount() const noexcept { return stepCount_; }

    // 2D Body Management
    void SetBody2D(std::uint64_t entityId, const RigidBodySpec2D& spec);
    bool RemoveBody2D(std::uint64_t entityId);
    [[nodiscard]] RigidBodySpec2D* FindBody2D(std::uint64_t entityId) noexcept;
    [[nodiscard]] const RigidBodySpec2D* FindBody2D(std::uint64_t entityId) const noexcept;
    [[nodiscard]] const std::map<std::uint64_t, RigidBodySpec2D>& Bodies2D() const noexcept { return bodies2D_; }

    bool SetBody2DPosition(std::uint64_t entityId, PhysicsVec2 pos) noexcept;
    bool SetBody2DVelocity(std::uint64_t entityId, PhysicsVec2 vel) noexcept;
    [[nodiscard]] PhysicsVec2 GetBody2DVelocity(std::uint64_t entityId) const noexcept;
    bool AddForce2D(std::uint64_t entityId, PhysicsVec2 force) noexcept;
    bool AddImpulse2D(std::uint64_t entityId, PhysicsVec2 impulse) noexcept;
    bool SetBody2DActive(std::uint64_t entityId, bool active) noexcept;

    // Merged Tilemap2D Collision Strips & Slope/One-Way CharacterBody2D Controller
    void SetTilemapStrips2D(std::uint64_t tilemapEntityId, const std::vector<TileColliderStrip2D>& strips);
    void RemoveTilemapStrips2D(std::uint64_t tilemapEntityId);
    [[nodiscard]] CharacterSlideResult2D MoveAndSlide2D(
        std::uint64_t entityId,
        PhysicsVec2 velocity,
        double dt,
        bool wasOnFloor = false,
        const CharacterSlideSettings2D& settings = {});

    // 3D Body Management
    void SetBody3D(std::uint64_t entityId, const RigidBodySpec3D& spec);
    bool RemoveBody3D(std::uint64_t entityId);
    [[nodiscard]] RigidBodySpec3D* FindBody3D(std::uint64_t entityId) noexcept;
    [[nodiscard]] const RigidBodySpec3D* FindBody3D(std::uint64_t entityId) const noexcept;
    [[nodiscard]] const std::map<std::uint64_t, RigidBodySpec3D>& Bodies3D() const noexcept { return bodies3D_; }

    bool SetBody3DPosition(std::uint64_t entityId, PhysicsVec3 pos) noexcept;
    bool SetBody3DVelocity(std::uint64_t entityId, PhysicsVec3 vel) noexcept;
    [[nodiscard]] PhysicsVec3 GetBody3DVelocity(std::uint64_t entityId) const noexcept;
    bool AddForce3D(std::uint64_t entityId, PhysicsVec3 force) noexcept;
    bool AddImpulse3D(std::uint64_t entityId, PhysicsVec3 impulse) noexcept;
    bool SetBody3DActive(std::uint64_t entityId, bool active) noexcept;

    [[nodiscard]] CharacterSlideResult3D MoveAndSlide3D(
        std::uint64_t entityId,
        PhysicsVec3 velocity,
        double dt,
        bool wasOnFloor = false,
        const CharacterSlideSettings3D& settings = {});

    // Deterministic Simulation
    void Step(double dt);
    void Step2D(double dt);
    void Step3D(double dt);

    // Active Contacts from the most recent step
    [[nodiscard]] const std::vector<PhysicsContact2D>& Contacts2D() const noexcept { return contacts2D_; }
    [[nodiscard]] const std::vector<PhysicsContact3D>& Contacts3D() const noexcept { return contacts3D_; }

    // Spatial Queries (integrating optional SceneScriptRuntime colliders when provided)
    [[nodiscard]] std::optional<PhysicsRaycastHit2D> Raycast2D(
        PhysicsVec2 origin,
        PhysicsVec2 direction,
        double maxDistance,
        std::uint32_t layerMask = 0xFFFFFFFFu,
        const realscript::game::SceneScriptRuntime* sceneFallback = nullptr) const;

    [[nodiscard]] std::vector<PhysicsRaycastHit2D> RaycastAll2D(
        PhysicsVec2 origin,
        PhysicsVec2 direction,
        double maxDistance,
        std::uint32_t layerMask = 0xFFFFFFFFu,
        const realscript::game::SceneScriptRuntime* sceneFallback = nullptr) const;

    [[nodiscard]] std::optional<PhysicsRaycastHit3D> Raycast3D(
        PhysicsVec3 origin,
        PhysicsVec3 direction,
        double maxDistance,
        std::uint32_t layerMask = 0xFFFFFFFFu,
        const realscript::game::SceneScriptRuntime* sceneFallback = nullptr) const;

    [[nodiscard]] std::vector<PhysicsRaycastHit3D> RaycastAll3D(
        PhysicsVec3 origin,
        PhysicsVec3 direction,
        double maxDistance,
        std::uint32_t layerMask = 0xFFFFFFFFu,
        const realscript::game::SceneScriptRuntime* sceneFallback = nullptr) const;

    [[nodiscard]] std::vector<std::uint64_t> OverlapBox2D(
        PhysicsVec2 center,
        PhysicsVec2 halfExtents,
        std::uint32_t layerMask = 0xFFFFFFFFu,
        const realscript::game::SceneScriptRuntime* sceneFallback = nullptr) const;

    [[nodiscard]] std::vector<std::uint64_t> OverlapCircle2D(
        PhysicsVec2 center,
        double radius,
        std::uint32_t layerMask = 0xFFFFFFFFu,
        const realscript::game::SceneScriptRuntime* sceneFallback = nullptr) const;

    [[nodiscard]] std::vector<std::uint64_t> OverlapSphere3D(
        PhysicsVec3 center,
        double radius,
        std::uint32_t layerMask = 0xFFFFFFFFu,
        const realscript::game::SceneScriptRuntime* sceneFallback = nullptr) const;

    [[nodiscard]] std::vector<std::uint64_t> OverlapBox3D(
        PhysicsVec3 center,
        PhysicsVec3 halfExtents,
        std::uint32_t layerMask = 0xFFFFFFFFu,
        const realscript::game::SceneScriptRuntime* sceneFallback = nullptr) const;

    // Deterministic Binary Snapshot / Restore + StateHash (for RSBS Time-Travel Rewind)
    [[nodiscard]] std::vector<std::uint8_t> CaptureState() const;
    bool RestoreState(const std::vector<std::uint8_t>& stateBytes);
    [[nodiscard]] std::uint64_t StateHash() const noexcept;

private:
    PhysicsVec2 gravity2D_{0.0, -9.81};
    PhysicsVec3 gravity3D_{0.0, -9.81, 0.0};
    std::uint32_t solverIterations_ = 4u;
    std::uint64_t stepCount_ = 0u;

    std::map<std::uint64_t, RigidBodySpec2D> bodies2D_;
    std::map<std::uint64_t, RigidBodySpec3D> bodies3D_;
    std::map<std::uint64_t, std::vector<TileColliderStrip2D>> tilemapStrips2D_;
    std::vector<PhysicsContact2D> contacts2D_;
    std::vector<PhysicsContact3D> contacts3D_;

    PhysicsBackend2DKind backend2DKind_ = PhysicsBackend2DKind::Deterministic;
    PhysicsBackend3DKind backend3DKind_ = PhysicsBackend3DKind::Deterministic;
    std::unique_ptr<IPhysicsBackend2D> externalBackend2D_;
    std::unique_ptr<IPhysicsBackend3D> externalBackend3D_;
};

} // namespace aero_engine
