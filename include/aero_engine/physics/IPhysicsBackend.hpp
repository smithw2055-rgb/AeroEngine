#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string_view>
#include <vector>

namespace aero_engine {

struct PhysicsVec2;
struct PhysicsVec3;
struct RigidBodySpec2D;
struct RigidBodySpec3D;
struct PhysicsContact2D;
struct PhysicsContact3D;
struct PhysicsRaycastHit2D;
struct PhysicsRaycastHit3D;

enum class PhysicsBackend2DKind : std::uint8_t {
    Deterministic = 0,
    Box2D = 1,
};

enum class PhysicsBackend3DKind : std::uint8_t {
    Deterministic = 0,
    Jolt = 1,
};

struct CharacterSlideSettings2D {
    double maxSlopeAngleDeg = 46.0;
    double floorSnapLength = 0.15;
    double skinWidth = 0.015;
    bool oneWayCollision = true;
    int maxSlides = 4;
};

struct CharacterSlideSettings3D {
    double radius = 0.4;
    double height = 1.8;
    double maxSlopeAngleDeg = 46.0;
    double stepHeight = 0.35;
    double floorSnapLength = 0.20;
    double skinWidth = 0.02;
    int maxSlides = 4;
};

struct CharacterSlideResult3D {
    double posX = 0.0;
    double posY = 0.0;
    double posZ = 0.0;
    double velX = 0.0;
    double velY = 0.0;
    double velZ = 0.0;
    double floorNormalX = 0.0;
    double floorNormalY = 1.0;
    double floorNormalZ = 0.0;
    double wallNormalX = 0.0;
    double wallNormalY = 0.0;
    double wallNormalZ = 0.0;
    bool isOnFloor = false;
    bool isOnWall = false;
    bool isOnCeiling = false;
    bool steppedUp = false;
    std::uint64_t floorEntity = 0u;
    std::uint64_t wallEntity = 0u;
};

struct CharacterSlideResult2D {
    double posX = 0.0;
    double posY = 0.0;
    double velX = 0.0;
    double velY = 0.0;
    double floorNormalX = 0.0;
    double floorNormalY = 1.0;
    double wallNormalX = 0.0;
    double wallNormalY = 0.0;
    bool isOnFloor = false;
    bool isOnWall = false;
    bool isOnCeiling = false;
    std::uint64_t floorEntity = 0u;
    std::uint64_t wallEntity = 0u;
};

struct TileColliderStrip2D {
    std::uint64_t ownerEntityId = 0u;
    double minX = 0.0;
    double minY = 0.0;
    double maxX = 0.0;
    double maxY = 0.0;
    std::uint32_t layer = 1u;
    std::uint32_t mask = 0xFFFFFFFFu;
    bool oneWay = false;
    std::uint8_t shapeKind = 0u; // 0=Rect, 1=SlopeLeft, 2=SlopeRight, 3=Polygon
};

// Pure /GR- zero-RTTI 2D Physics Backend SPI
class IPhysicsBackend2D {
public:
    virtual ~IPhysicsBackend2D() = default;

    [[nodiscard]] virtual PhysicsBackend2DKind Kind() const noexcept = 0;
    [[nodiscard]] virtual std::string_view BackendName() const noexcept = 0;

    virtual void Clear() noexcept = 0;
    virtual void SetGravity(PhysicsVec2 g) noexcept = 0;
    virtual void SetSolverIterations(std::uint32_t iterations) noexcept = 0;

    virtual void SetBody(std::uint64_t entityId, const RigidBodySpec2D& spec) = 0;
    virtual bool RemoveBody(std::uint64_t entityId) = 0;
    virtual bool SetBodyPosition(std::uint64_t entityId, PhysicsVec2 pos) noexcept = 0;
    virtual bool SetBodyVelocity(std::uint64_t entityId, PhysicsVec2 vel) noexcept = 0;
    [[nodiscard]] virtual PhysicsVec2 GetBodyVelocity(std::uint64_t entityId) const noexcept = 0;
    virtual bool AddForce(std::uint64_t entityId, PhysicsVec2 force) noexcept = 0;
    virtual bool AddImpulse(std::uint64_t entityId, PhysicsVec2 impulse) noexcept = 0;
    virtual bool SetBodyActive(std::uint64_t entityId, bool active) noexcept = 0;

    virtual void SetTilemapStrips(std::uint64_t tilemapEntityId, const std::vector<TileColliderStrip2D>& strips) = 0;
    virtual void RemoveTilemapStrips(std::uint64_t tilemapEntityId) = 0;

    virtual void Step(
        double dt,
        std::vector<std::pair<std::uint64_t, RigidBodySpec2D>>& outSyncedBodies,
        std::vector<PhysicsContact2D>& outContacts) = 0;

    [[nodiscard]] virtual std::vector<PhysicsRaycastHit2D> RaycastAll(
        PhysicsVec2 origin,
        PhysicsVec2 direction,
        double maxDistance,
        std::uint32_t layerMask) const = 0;

    [[nodiscard]] virtual std::vector<std::uint64_t> OverlapBox(
        PhysicsVec2 center,
        PhysicsVec2 halfExtents,
        std::uint32_t layerMask) const = 0;

    [[nodiscard]] virtual std::vector<std::uint64_t> OverlapCircle(
        PhysicsVec2 center,
        double radius,
        std::uint32_t layerMask) const = 0;

    [[nodiscard]] virtual CharacterSlideResult2D MoveAndSlideCharacter(
        std::uint64_t entityId,
        const RigidBodySpec2D& charSpec,
        PhysicsVec2 velocity,
        double dt,
        bool wasOnFloor,
        const CharacterSlideSettings2D& settings) = 0;
};

// Pure /GR- zero-RTTI 3D Physics Backend SPI
class IPhysicsBackend3D {
public:
    virtual ~IPhysicsBackend3D() = default;

    [[nodiscard]] virtual PhysicsBackend3DKind Kind() const noexcept = 0;
    [[nodiscard]] virtual std::string_view BackendName() const noexcept = 0;

    virtual void Clear() noexcept = 0;
    virtual void SetGravity(PhysicsVec3 g) noexcept = 0;
    virtual void SetSolverIterations(std::uint32_t iterations) noexcept = 0;

    virtual void SetBody(std::uint64_t entityId, const RigidBodySpec3D& spec) = 0;
    virtual bool RemoveBody(std::uint64_t entityId) = 0;
    virtual bool SetBodyPosition(std::uint64_t entityId, PhysicsVec3 pos) noexcept = 0;
    virtual bool SetBodyVelocity(std::uint64_t entityId, PhysicsVec3 vel) noexcept = 0;
    [[nodiscard]] virtual PhysicsVec3 GetBodyVelocity(std::uint64_t entityId) const noexcept = 0;
    virtual bool AddForce(std::uint64_t entityId, PhysicsVec3 force) noexcept = 0;
    virtual bool AddImpulse(std::uint64_t entityId, PhysicsVec3 impulse) noexcept = 0;
    virtual bool SetBodyActive(std::uint64_t entityId, bool active) noexcept = 0;

    virtual void Step(
        double dt,
        std::vector<std::pair<std::uint64_t, RigidBodySpec3D>>& outSyncedBodies,
        std::vector<PhysicsContact3D>& outContacts) = 0;

    [[nodiscard]] virtual std::vector<PhysicsRaycastHit3D> RaycastAll(
        PhysicsVec3 origin,
        PhysicsVec3 direction,
        double maxDistance,
        std::uint32_t layerMask) const = 0;

    [[nodiscard]] virtual std::vector<std::uint64_t> OverlapSphere(
        PhysicsVec3 center,
        double radius,
        std::uint32_t layerMask) const = 0;

    [[nodiscard]] virtual std::vector<std::uint64_t> OverlapBox(
        PhysicsVec3 center,
        PhysicsVec3 halfExtents,
        std::uint32_t layerMask) const = 0;

    [[nodiscard]] virtual CharacterSlideResult3D MoveAndSlideCharacter3D(
        std::uint64_t entityId,
        const RigidBodySpec3D& charSpec,
        PhysicsVec3 velocity,
        double dt,
        bool wasOnFloor,
        const CharacterSlideSettings3D& settings) = 0;
};

[[nodiscard]] std::unique_ptr<IPhysicsBackend2D> CreateBox2DBackend2D();
[[nodiscard]] std::unique_ptr<IPhysicsBackend3D> CreateJoltBackend3D();

} // namespace aero_engine
