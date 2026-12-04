#include "aero_engine/physics/DeterministicPhysics.hpp"
#include "aero_engine/physics/IPhysicsBackend.hpp"

#include <Jolt/Jolt.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyActivationListener.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <mutex>
#include <set>
#include <unordered_map>
#include <vector>

namespace aero_engine {

namespace {

namespace Layers3D {
constexpr JPH::ObjectLayer kNonMoving = 0;
constexpr JPH::ObjectLayer kMoving = 1;
constexpr JPH::ObjectLayer kNumLayers = 2;
} // namespace Layers3D

namespace BroadPhaseLayers3D {
constexpr JPH::BroadPhaseLayer kNonMoving(0);
constexpr JPH::BroadPhaseLayer kMoving(1);
constexpr JPH::uint kNumLayers(2);
} // namespace BroadPhaseLayers3D

void EnsureJoltGlobalInitialized() {
    static std::once_flag sOnce;
    std::call_once(sOnce, []() {
        JPH::RegisterDefaultAllocator();
        if (JPH::Factory::sInstance == nullptr) {
            JPH::Factory::sInstance = new JPH::Factory();
            JPH::RegisterTypes();
        }
    });
}

class AeroBPLayerInterface final : public JPH::BroadPhaseLayerInterface {
public:
    JPH::uint GetNumBroadPhaseLayers() const override { return BroadPhaseLayers3D::kNumLayers; }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer inLayer) const override {
        return inLayer == Layers3D::kNonMoving ? BroadPhaseLayers3D::kNonMoving : BroadPhaseLayers3D::kMoving;
    }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer inLayer) const override {
        return inLayer == BroadPhaseLayers3D::kNonMoving ? "NonMoving" : "Moving";
    }
#endif
};

class AeroObjVsBpFilter final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer inLayer1, JPH::BroadPhaseLayer inLayer2) const override {
        if (inLayer1 == Layers3D::kNonMoving) {
            return inLayer2 == BroadPhaseLayers3D::kMoving;
        }
        return true;
    }
};

class AeroObjLayerPairFilter final : public JPH::ObjectLayerPairFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer inObject1, JPH::ObjectLayer inObject2) const override {
        if (inObject1 == Layers3D::kNonMoving && inObject2 == Layers3D::kNonMoving) {
            return false;
        }
        return true;
    }
};

class JoltBackend3D final : public IPhysicsBackend3D, public JPH::ContactListener {
public:
    JoltBackend3D() {
        EnsureJoltGlobalInitialized();
        tempAlloc_ = std::make_unique<JPH::TempAllocatorImpl>(8u * 1024u * 1024u);
        jobSystem_ = std::make_unique<JPH::JobSystemSingleThreaded>(JPH::cMaxPhysicsJobs);
        RecreatePhysicsSystem();
    }

    ~JoltBackend3D() override = default;

    [[nodiscard]] PhysicsBackend3DKind Kind() const noexcept override { return PhysicsBackend3DKind::Jolt; }
    [[nodiscard]] std::string_view BackendName() const noexcept override { return "Jolt Physics"; }

    void Clear() noexcept override {
        bodies_.clear();
        joltToEntity_.clear();
        stepContacts_.clear();
        RecreatePhysicsSystem();
    }

    void SetGravity(PhysicsVec3 g) noexcept override {
        gravity_ = g;
        if (physicsSystem_) {
            physicsSystem_->SetGravity(JPH::Vec3(
                static_cast<float>(g.x),
                static_cast<float>(g.y),
                static_cast<float>(g.z)));
        }
    }

    void SetSolverIterations(std::uint32_t iterations) noexcept override {
        solverIters_ = std::clamp<std::uint32_t>(iterations, 1u, 32u);
        if (physicsSystem_) {
            JPH::PhysicsSettings ps = physicsSystem_->GetPhysicsSettings();
            ps.mNumVelocitySteps = std::max<JPH::uint>(4u, solverIters_ * 2u);
            ps.mNumPositionSteps = std::max<JPH::uint>(2u, solverIters_);
            physicsSystem_->SetPhysicsSettings(ps);
        }
    }

    void SetBody(std::uint64_t entityId, const RigidBodySpec3D& spec) override {
        if (entityId == 0u || !physicsSystem_) return;
        RemoveBody(entityId);

        Entry entry{};
        entry.spec = spec;
        entry.spec.mass = spec.mass > 0.0 ? spec.mass : 1.0;

        JPH::RefConst<JPH::Shape> baseShape;
        const int effShape = (spec.shapeKind != 0) ? spec.shapeKind : (spec.isSphere ? 1 : 0);
        if (effShape == 1) {
            const double effR = (spec.radius > 0.0) ? spec.radius : std::max({spec.halfExtents.x, spec.halfExtents.y, spec.halfExtents.z});
            baseShape = new JPH::SphereShape(static_cast<float>(std::max(0.02, effR)));
        } else if (effShape == 2) {
            const double capR = std::max(0.02, (spec.radius > 0.0 && spec.shapeKind != 2) ? spec.radius : std::max(spec.halfExtents.x, spec.halfExtents.z));
            const double totalHalfH = std::max(capR + 0.01, spec.halfExtents.y);
            const float halfCyl = static_cast<float>(std::max(0.01, totalHalfH - capR));
            baseShape = new JPH::CapsuleShape(halfCyl, static_cast<float>(capR));
        } else {
            const float hx = static_cast<float>(std::max(0.02, spec.halfExtents.x));
            const float hy = static_cast<float>(std::max(0.02, spec.halfExtents.y));
            const float hz = static_cast<float>(std::max(0.02, spec.halfExtents.z));
            baseShape = new JPH::BoxShape(JPH::Vec3(hx, hy, hz), 0.01f);
        }

        if (std::fabs(spec.offset.x) > 1e-6 || std::fabs(spec.offset.y) > 1e-6 || std::fabs(spec.offset.z) > 1e-6) {
            baseShape = new JPH::RotatedTranslatedShape(
                JPH::Vec3(
                    static_cast<float>(spec.offset.x),
                    static_cast<float>(spec.offset.y),
                    static_cast<float>(spec.offset.z)),
                JPH::Quat::sIdentity(),
                baseShape);
        }

        JPH::EMotionType motionType = JPH::EMotionType::Dynamic;
        JPH::ObjectLayer objLayer = Layers3D::kMoving;
        if (spec.bodyType == RigidBodyType::Static) {
            motionType = JPH::EMotionType::Static;
            objLayer = spec.isTrigger ? Layers3D::kMoving : Layers3D::kNonMoving;
        } else if (spec.bodyType == RigidBodyType::Kinematic) {
            motionType = JPH::EMotionType::Kinematic;
            objLayer = Layers3D::kMoving;
        }

        JPH::BodyCreationSettings bcs(
            baseShape,
            JPH::RVec3(
                static_cast<float>(spec.position.x),
                static_cast<float>(spec.position.y),
                static_cast<float>(spec.position.z)),
            JPH::Quat(spec.rotationQuat[0], spec.rotationQuat[1], spec.rotationQuat[2], spec.rotationQuat[3]).Normalized(),
            motionType,
            objLayer);

        bcs.mUserData = entityId;
        bcs.mFriction = static_cast<float>(std::max(0.0, spec.friction));
        bcs.mRestitution = static_cast<float>(std::clamp(spec.restitution, 0.0, 1.0));
        bcs.mLinearDamping = static_cast<float>(std::max(0.0, spec.linearDamping));
        bcs.mGravityFactor = static_cast<float>(spec.gravityScale);
        bcs.mLinearVelocity = JPH::Vec3(
            static_cast<float>(spec.velocity.x),
            static_cast<float>(spec.velocity.y),
            static_cast<float>(spec.velocity.z));
        bcs.mIsSensor = spec.isTrigger;
        bcs.mCollideKinematicVsNonDynamic = true;
        bcs.mAllowSleeping = false;

        if (spec.freezeRotation && motionType != JPH::EMotionType::Static) {
            bcs.mAllowedDOFs = JPH::EAllowedDOFs::TranslationX |
                               JPH::EAllowedDOFs::TranslationY |
                               JPH::EAllowedDOFs::TranslationZ;
        }

        if (motionType == JPH::EMotionType::Dynamic) {
            bcs.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
            bcs.mMassPropertiesOverride.mMass = static_cast<float>(entry.spec.mass);
        }

        auto& bi = physicsSystem_->GetBodyInterface();
        entry.bodyId = bi.CreateAndAddBody(
            bcs,
            spec.active ? JPH::EActivation::Activate : JPH::EActivation::DontActivate);
        if (!spec.active && !entry.bodyId.IsInvalid()) {
            bi.RemoveBody(entry.bodyId);
        }

        if (!entry.bodyId.IsInvalid()) {
            joltToEntity_[entry.bodyId.GetIndexAndSequenceNumber()] = entityId;
        }
        bodies_[entityId] = entry;
    }

    bool RemoveBody(std::uint64_t entityId) override {
        const auto it = bodies_.find(entityId);
        if (it == bodies_.end()) return false;
        if (physicsSystem_ && !it->second.bodyId.IsInvalid()) {
            auto& bi = physicsSystem_->GetBodyInterface();
            joltToEntity_.erase(it->second.bodyId.GetIndexAndSequenceNumber());
            if (bi.IsAdded(it->second.bodyId)) {
                bi.RemoveBody(it->second.bodyId);
            }
            bi.DestroyBody(it->second.bodyId);
        }
        bodies_.erase(it);
        return true;
    }

    bool SetBodyPosition(std::uint64_t entityId, PhysicsVec3 pos) noexcept override {
        const auto it = bodies_.find(entityId);
        if (it == bodies_.end() || !physicsSystem_) return false;
        it->second.spec.position = pos;
        if (!it->second.bodyId.IsInvalid()) {
            physicsSystem_->GetBodyInterface().SetPosition(
                it->second.bodyId,
                JPH::RVec3(
                    static_cast<float>(pos.x),
                    static_cast<float>(pos.y),
                    static_cast<float>(pos.z)),
                JPH::EActivation::Activate);
        }
        return true;
    }

    bool SetBodyVelocity(std::uint64_t entityId, PhysicsVec3 vel) noexcept override {
        const auto it = bodies_.find(entityId);
        if (it == bodies_.end() || !physicsSystem_ || it->second.spec.bodyType == RigidBodyType::Static) return false;
        it->second.spec.velocity = vel;
        if (!it->second.bodyId.IsInvalid()) {
            physicsSystem_->GetBodyInterface().SetLinearVelocity(
                it->second.bodyId,
                JPH::Vec3(static_cast<float>(vel.x), static_cast<float>(vel.y), static_cast<float>(vel.z)));
        }
        return true;
    }

    [[nodiscard]] PhysicsVec3 GetBodyVelocity(std::uint64_t entityId) const noexcept override {
        const auto it = bodies_.find(entityId);
        if (it == bodies_.end()) return {};
        if (physicsSystem_ && !it->second.bodyId.IsInvalid() && physicsSystem_->GetBodyInterface().IsAdded(it->second.bodyId)) {
            const JPH::Vec3 v = physicsSystem_->GetBodyInterface().GetLinearVelocity(it->second.bodyId);
            return {static_cast<double>(v.GetX()), static_cast<double>(v.GetY()), static_cast<double>(v.GetZ())};
        }
        return it->second.spec.velocity;
    }

    bool AddForce(std::uint64_t entityId, PhysicsVec3 force) noexcept override {
        const auto it = bodies_.find(entityId);
        if (it == bodies_.end() || !physicsSystem_ || it->second.spec.bodyType != RigidBodyType::Dynamic) return false;
        if (!it->second.bodyId.IsInvalid() && physicsSystem_->GetBodyInterface().IsAdded(it->second.bodyId)) {
            physicsSystem_->GetBodyInterface().AddForce(
                it->second.bodyId,
                JPH::Vec3(static_cast<float>(force.x), static_cast<float>(force.y), static_cast<float>(force.z)));
        }
        return true;
    }

    bool AddImpulse(std::uint64_t entityId, PhysicsVec3 impulse) noexcept override {
        const auto it = bodies_.find(entityId);
        if (it == bodies_.end() || !physicsSystem_ || it->second.spec.bodyType != RigidBodyType::Dynamic) return false;
        if (!it->second.bodyId.IsInvalid() && physicsSystem_->GetBodyInterface().IsAdded(it->second.bodyId)) {
            auto& bi = physicsSystem_->GetBodyInterface();
            bi.AddImpulse(
                it->second.bodyId,
                JPH::Vec3(static_cast<float>(impulse.x), static_cast<float>(impulse.y), static_cast<float>(impulse.z)));
            const JPH::Vec3 v = bi.GetLinearVelocity(it->second.bodyId);
            it->second.spec.velocity = {static_cast<double>(v.GetX()), static_cast<double>(v.GetY()), static_cast<double>(v.GetZ())};
        }
        return true;
    }

    bool SetBodyActive(std::uint64_t entityId, bool active) noexcept override {
        const auto it = bodies_.find(entityId);
        if (it == bodies_.end() || !physicsSystem_) return false;
        it->second.spec.active = active;
        if (!it->second.bodyId.IsInvalid()) {
            auto& bi = physicsSystem_->GetBodyInterface();
            if (active && !bi.IsAdded(it->second.bodyId)) {
                bi.AddBody(it->second.bodyId, JPH::EActivation::Activate);
            } else if (!active && bi.IsAdded(it->second.bodyId)) {
                bi.RemoveBody(it->second.bodyId);
            }
        }
        return true;
    }

    void Step(
        double dt,
        std::vector<std::pair<std::uint64_t, RigidBodySpec3D>>& outSyncedBodies,
        std::vector<PhysicsContact3D>& outContacts) override {
        outSyncedBodies.clear();
        outContacts.clear();
        if (!physicsSystem_ || !std::isfinite(dt) || dt <= 0.0) return;

        {
            std::lock_guard<std::mutex> lock(contactMutex_);
            stepContacts_.clear();
        }

        physicsSystem_->Update(static_cast<float>(dt), 1, tempAlloc_.get(), jobSystem_.get());

        auto& bi = physicsSystem_->GetBodyInterface();
        outSyncedBodies.reserve(bodies_.size());
        for (auto& [eid, entry] : bodies_) {
            if (!entry.bodyId.IsInvalid() && bi.IsAdded(entry.bodyId)) {
                const JPH::RVec3 p = bi.GetPosition(entry.bodyId);
                const JPH::Vec3 v = bi.GetLinearVelocity(entry.bodyId);
                const JPH::Quat q = bi.GetRotation(entry.bodyId);
                entry.spec.position = {static_cast<double>(p.GetX()), static_cast<double>(p.GetY()), static_cast<double>(p.GetZ())};
                entry.spec.velocity = {static_cast<double>(v.GetX()), static_cast<double>(v.GetY()), static_cast<double>(v.GetZ())};
                entry.spec.rotationQuat[0] = q.GetX();
                entry.spec.rotationQuat[1] = q.GetY();
                entry.spec.rotationQuat[2] = q.GetZ();
                entry.spec.rotationQuat[3] = q.GetW();
            }
            entry.spec.accumulatedForce = {0.0, 0.0, 0.0};
            entry.spec.accumulatedImpulse = {0.0, 0.0, 0.0};
            outSyncedBodies.emplace_back(eid, entry.spec);
        }

        {
            std::lock_guard<std::mutex> lock(contactMutex_);
            outContacts = stepContacts_;
        }
        std::sort(outContacts.begin(), outContacts.end(), [](const PhysicsContact3D& a, const PhysicsContact3D& b) {
            if (a.entityA != b.entityA) return a.entityA < b.entityA;
            return a.entityB < b.entityB;
        });
    }

    [[nodiscard]] std::vector<PhysicsRaycastHit3D> RaycastAll(
        PhysicsVec3 origin,
        PhysicsVec3 direction,
        double maxDistance,
        std::uint32_t layerMask) const override {
        std::vector<PhysicsRaycastHit3D> hits;
        if (!physicsSystem_ || maxDistance <= 0.0) return hits;
        const double len = std::sqrt(direction.x * direction.x + direction.y * direction.y + direction.z * direction.z);
        if (len <= 1e-9) return hits;
        const PhysicsVec3 dir{direction.x / len, direction.y / len, direction.z / len};

        const JPH::RRayCast ray(
            JPH::RVec3(
                static_cast<float>(origin.x),
                static_cast<float>(origin.y),
                static_cast<float>(origin.z)),
            JPH::Vec3(
                static_cast<float>(dir.x * maxDistance),
                static_cast<float>(dir.y * maxDistance),
                static_cast<float>(dir.z * maxDistance)));

        JPH::RayCastSettings rcs;
        rcs.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
        rcs.mBackFaceModeConvex = JPH::EBackFaceMode::IgnoreBackFaces;
        rcs.mTreatConvexAsSolid = true;

        JPH::AllHitCollisionCollector<JPH::CastRayCollector> collector;
        physicsSystem_->GetNarrowPhaseQuery().CastRay(ray, rcs, collector);

        const auto& lockIface = physicsSystem_->GetBodyLockInterfaceNoLock();
        for (const JPH::RayCastResult& r : collector.mHits) {
            JPH::BodyLockRead lock(lockIface, r.mBodyID);
            if (!lock.Succeeded()) continue;
            const JPH::Body& body = lock.GetBody();
            const std::uint64_t eid = body.GetUserData();
            if (eid == 0u) continue;
            const auto bit = bodies_.find(eid);
            if (bit != bodies_.end() && (bit->second.spec.layer & layerMask) == 0u) continue;

            const JPH::RVec3 hitPt = ray.GetPointOnRay(r.mFraction);
            const JPH::Vec3 n = body.GetWorldSpaceSurfaceNormal(r.mSubShapeID2, hitPt);
            PhysicsRaycastHit3D h{};
            h.entity = eid;
            h.point = {static_cast<double>(hitPt.GetX()), static_cast<double>(hitPt.GetY()), static_cast<double>(hitPt.GetZ())};
            h.normal = {static_cast<double>(n.GetX()), static_cast<double>(n.GetY()), static_cast<double>(n.GetZ())};
            h.distance = static_cast<double>(r.mFraction) * maxDistance;
            hits.push_back(h);
        }

        std::sort(hits.begin(), hits.end(), [](const PhysicsRaycastHit3D& a, const PhysicsRaycastHit3D& b) {
            if (std::fabs(a.distance - b.distance) > 1e-9) return a.distance < b.distance;
            return a.entity < b.entity;
        });
        return hits;
    }

    [[nodiscard]] std::vector<std::uint64_t> OverlapSphere(
        PhysicsVec3 center,
        double radius,
        std::uint32_t layerMask) const override {
        JPH::SphereShape sphere(static_cast<float>(std::max(0.01, radius)));
        return CollideProbeShape(&sphere, center, layerMask);
    }

    [[nodiscard]] std::vector<std::uint64_t> OverlapBox(
        PhysicsVec3 center,
        PhysicsVec3 halfExtents,
        std::uint32_t layerMask) const override {
        JPH::BoxShape box(
            JPH::Vec3(
                static_cast<float>(std::max(0.01, halfExtents.x)),
                static_cast<float>(std::max(0.01, halfExtents.y)),
                static_cast<float>(std::max(0.01, halfExtents.z))),
            0.0f);
        return CollideProbeShape(&box, center, layerMask);
    }

    [[nodiscard]] CharacterSlideResult3D MoveAndSlideCharacter3D(
        std::uint64_t entityId,
        const RigidBodySpec3D& charSpec,
        PhysicsVec3 velocity,
        double dt,
        bool wasOnFloor,
        const CharacterSlideSettings3D& settings) override {
        CharacterSlideResult3D res{};
        res.posX = charSpec.position.x;
        res.posY = charSpec.position.y;
        res.posZ = charSpec.position.z;
        res.velX = velocity.x;
        res.velY = velocity.y;
        res.velZ = velocity.z;
        if (!physicsSystem_ || !std::isfinite(dt) || dt <= 0.0) return res;

        const double skin = std::max(0.002, settings.skinWidth);
        const float capRad = static_cast<float>(std::max(0.03, settings.radius - skin));
        const float halfCyl = static_cast<float>(std::max(0.01, 0.5 * settings.height - settings.radius));
        JPH::CapsuleShape capsule(halfCyl, capRad);
        const double maxSlopeCos = std::cos(settings.maxSlopeAngleDeg * (3.14159265358979323846 / 180.0));

        auto castCapsule = [&](PhysicsVec3 startPos, PhysicsVec3 delta, double& outFrac, PhysicsVec3& outNormal, std::uint64_t& outEnt) -> bool {
            const double dLen = std::sqrt(delta.x * delta.x + delta.y * delta.y + delta.z * delta.z);
            if (dLen <= 1e-8) return false;
            JPH::RShapeCast sc(
                &capsule,
                JPH::Vec3::sReplicate(1.0f),
                JPH::RMat44::sTranslation(JPH::RVec3(
                    static_cast<float>(startPos.x + charSpec.offset.x),
                    static_cast<float>(startPos.y + charSpec.offset.y),
                    static_cast<float>(startPos.z + charSpec.offset.z))),
                JPH::Vec3(static_cast<float>(delta.x), static_cast<float>(delta.y), static_cast<float>(delta.z)));
            JPH::ShapeCastSettings scs;
            JPH::AllHitCollisionCollector<JPH::CastShapeCollector> collector;
            physicsSystem_->GetNarrowPhaseQuery().CastShape(sc, scs, JPH::RVec3::sZero(), collector);

            const auto& lockIface = physicsSystem_->GetBodyLockInterfaceNoLock();
            bool found = false;
            float bestFrac = 2.0f;
            for (const JPH::ShapeCastResult& hit : collector.mHits) {
                JPH::BodyLockRead lock(lockIface, hit.mBodyID2);
                if (!lock.Succeeded()) continue;
                const JPH::Body& b = lock.GetBody();
                if (b.IsSensor()) continue;
                const std::uint64_t eid = b.GetUserData();
                if (eid == 0u || eid == entityId) continue;
                const auto bit = bodies_.find(eid);
                if (bit != bodies_.end()) {
                    const bool match = ((charSpec.layer & bit->second.spec.mask) != 0u) &&
                                       ((bit->second.spec.layer & charSpec.mask) != 0u);
                    if (!match) continue;
                }
                if (hit.mFraction < bestFrac) {
                    const JPH::Vec3 axis = hit.mPenetrationAxis;
                    const float aLen = axis.Length();
                    if (aLen <= 1e-6f) continue;
                    const JPH::Vec3 pushN = -axis / aLen;
                    // Ignore hits where we are already moving away from surface
                    const double dotMove = delta.x * pushN.GetX() + delta.y * pushN.GetY() + delta.z * pushN.GetZ();
                    if (dotMove >= -1e-6) continue;
                    bestFrac = hit.mFraction;
                    outFrac = static_cast<double>(hit.mFraction);
                    outNormal = {static_cast<double>(pushN.GetX()), static_cast<double>(pushN.GetY()), static_cast<double>(pushN.GetZ())};
                    outEnt = eid;
                    found = true;
                }
            }
            return found;
        };

        PhysicsVec3 curPos = charSpec.position;
        PhysicsVec3 rem{velocity.x * dt, velocity.y * dt, velocity.z * dt};
        const int maxSlides = std::clamp(settings.maxSlides, 1, 8);

        for (int s = 0; s < maxSlides; ++s) {
            const double moveLen = std::sqrt(rem.x * rem.x + rem.y * rem.y + rem.z * rem.z);
            if (moveLen <= 1e-7) break;

            double frac = 1.0;
            PhysicsVec3 n{0.0, 1.0, 0.0};
            std::uint64_t hitEnt = 0u;
            if (!castCapsule(curPos, rem, frac, n, hitEnt)) {
                curPos.x += rem.x;
                curPos.y += rem.y;
                curPos.z += rem.z;
                break;
            }

            const double safeDist = std::max(0.0, frac * moveLen - skin);
            const double invLen = 1.0 / moveLen;
            curPos.x += rem.x * invLen * safeDist;
            curPos.y += rem.y * invLen * safeDist;
            curPos.z += rem.z * invLen * safeDist;

            const double leftover = std::max(0.0, moveLen - safeDist);
            rem.x = rem.x * invLen * leftover;
            rem.y = rem.y * invLen * leftover;
            rem.z = rem.z * invLen * leftover;

            // Try stair-stepping when blocked horizontally while grounded
            const double horizLeft = std::sqrt(rem.x * rem.x + rem.z * rem.z);
            if (n.y < maxSlopeCos && n.y > -0.35 && (wasOnFloor || res.isOnFloor) &&
                settings.stepHeight > 0.01 && horizLeft > 1e-5) {
                double upFrac = 1.0, fwdFrac = 1.0, dnFrac = 1.0;
                PhysicsVec3 tmpN{};
                std::uint64_t tmpEnt = 0u;
                double actualUp = settings.stepHeight;
                if (castCapsule(curPos, {0.0, settings.stepHeight, 0.0}, upFrac, tmpN, tmpEnt)) {
                    actualUp = std::max(0.0, upFrac * settings.stepHeight - skin);
                }
                if (actualUp > 0.02) {
                    const PhysicsVec3 upPos{curPos.x, curPos.y + actualUp, curPos.z};
                    const PhysicsVec3 hMove{rem.x, 0.0, rem.z};
                    double hAdvance = 1.0;
                    if (castCapsule(upPos, hMove, fwdFrac, tmpN, tmpEnt)) {
                        hAdvance = std::max(0.0, (fwdFrac * horizLeft - skin) / horizLeft);
                    }
                    if (hAdvance > 0.05) {
                        const PhysicsVec3 fwdPos{upPos.x + hMove.x * hAdvance, upPos.y, upPos.z + hMove.z * hAdvance};
                        const double downProbe = actualUp + skin * 2.0;
                        PhysicsVec3 dnNormal{0.0, 1.0, 0.0};
                        std::uint64_t dnEnt = 0u;
                        if (castCapsule(fwdPos, {0.0, -downProbe, 0.0}, dnFrac, dnNormal, dnEnt)) {
                            bool walkableTread = (dnNormal.y >= maxSlopeCos);
                            if (!walkableTread && dnNormal.y > 0.15) {
                                // Capsule hemisphere grazing a sharp step edge tilts mPenetrationAxis; verify actual tread surface normal
                                const double hDirX = hMove.x / horizLeft;
                                const double hDirZ = hMove.z / horizLeft;
                                const PhysicsVec3 treadRayOrigin{
                                    fwdPos.x + hDirX * static_cast<double>(capRad) * 0.95,
                                    fwdPos.y,
                                    fwdPos.z + hDirZ * static_cast<double>(capRad) * 0.95};
                                const auto treadHits = RaycastAll(
                                    treadRayOrigin,
                                    {0.0, -1.0, 0.0},
                                    static_cast<double>(halfCyl + capRad) + downProbe + 0.05,
                                    charSpec.mask);
                                for (const auto& th : treadHits) {
                                    if (th.entity == entityId) continue;
                                    if (th.normal.y >= maxSlopeCos) {
                                        walkableTread = true;
                                        dnNormal = th.normal;
                                    }
                                    break;
                                }
                            }
                            if (walkableTread) {
                                const double dropDist = std::max(0.0, dnFrac * downProbe - skin);
                                const double landY = fwdPos.y - dropDist;
                                if (landY > curPos.y + 0.005 && landY <= curPos.y + settings.stepHeight + 0.03) {
                                    curPos = {fwdPos.x, landY, fwdPos.z};
                                    rem.x *= (1.0 - hAdvance);
                                    rem.z *= (1.0 - hAdvance);
                                    res.isOnFloor = true;
                                    res.steppedUp = true;
                                    res.floorNormalX = dnNormal.x;
                                    res.floorNormalY = dnNormal.y;
                                    res.floorNormalZ = dnNormal.z;
                                    res.floorEntity = dnEnt;
                                    if (res.velY < 0.0) res.velY = 0.0;
                                    continue;
                                }
                            }
                        }
                    }
                }
            }

            if (n.y >= maxSlopeCos) {
                res.isOnFloor = true;
                res.floorNormalX = n.x; res.floorNormalY = n.y; res.floorNormalZ = n.z;
                res.floorEntity = hitEnt;
                if (res.velY < 0.0) res.velY = 0.0;
                // Project horizontal motion onto walkable slope without losing uphill speed
                const double hMag = std::sqrt(rem.x * rem.x + rem.z * rem.z);
                if (hMag > 1e-6 && n.y > 0.1) {
                    rem.y = -(n.x * rem.x + n.z * rem.z) / n.y;
                } else {
                    rem.y = 0.0;
                }
            } else if (n.y <= -maxSlopeCos) {
                res.isOnCeiling = true;
                if (res.velY > 0.0) res.velY = 0.0;
                const double dotRem = rem.x * n.x + rem.y * n.y + rem.z * n.z;
                if (dotRem < 0.0) { rem.x -= dotRem * n.x; rem.y -= dotRem * n.y; rem.z -= dotRem * n.z; }
            } else {
                res.isOnWall = true;
                res.wallNormalX = n.x; res.wallNormalY = n.y; res.wallNormalZ = n.z;
                res.wallEntity = hitEnt;
                // Prevent climbing steep cliffs: slide horizontally when pushing uphill into steep slope
                PhysicsVec3 slideN = n;
                if (n.y > 0.0 && rem.y > -1e-5) {
                    const double hLen = std::sqrt(n.x * n.x + n.z * n.z);
                    if (hLen > 1e-6) slideN = {n.x / hLen, 0.0, n.z / hLen};
                }
                const double dotRem = rem.x * slideN.x + rem.y * slideN.y + rem.z * slideN.z;
                if (dotRem < 0.0) {
                    rem.x -= dotRem * slideN.x;
                    rem.y -= dotRem * slideN.y;
                    rem.z -= dotRem * slideN.z;
                }
                const double dotVel = res.velX * slideN.x + res.velY * slideN.y + res.velZ * slideN.z;
                if (dotVel < 0.0) {
                    res.velX -= dotVel * slideN.x;
                    res.velY -= dotVel * slideN.y;
                    res.velZ -= dotVel * slideN.z;
                }
            }
        }

        // Downhill floor snap
        if (!res.isOnFloor && wasOnFloor && velocity.y <= 0.05 && settings.floorSnapLength > 0.0) {
            double snapFrac = 1.0;
            PhysicsVec3 snapN{0.0, 1.0, 0.0};
            std::uint64_t snapEnt = 0u;
            if (castCapsule(curPos, {0.0, -settings.floorSnapLength, 0.0}, snapFrac, snapN, snapEnt) &&
                snapN.y >= maxSlopeCos) {
                const double snapDist = std::max(0.0, snapFrac * settings.floorSnapLength - skin);
                curPos.y -= snapDist;
                res.isOnFloor = true;
                res.floorNormalX = snapN.x; res.floorNormalY = snapN.y; res.floorNormalZ = snapN.z;
                res.floorEntity = snapEnt;
                if (res.velY < 0.0) res.velY = 0.0;
            }
        }

        res.posX = curPos.x;
        res.posY = curPos.y;
        res.posZ = curPos.z;
        auto it = bodies_.find(entityId);
        if (it != bodies_.end()) {
            it->second.spec.position = curPos;
            it->second.spec.velocity = {res.velX, res.velY, res.velZ};
            physicsSystem_->GetBodyInterface().SetPosition(
                it->second.bodyId,
                JPH::RVec3(
                    static_cast<float>(curPos.x + it->second.spec.offset.x),
                    static_cast<float>(curPos.y + it->second.spec.offset.y),
                    static_cast<float>(curPos.z + it->second.spec.offset.z)),
                JPH::EActivation::Activate);
        }
        return res;
    }

    // JPH::ContactListener
    JPH::ValidateResult OnContactValidate(
        const JPH::Body& inBody1,
        const JPH::Body& inBody2,
        JPH::RVec3Arg,
        const JPH::CollideShapeResult&) override {
        const auto itA = bodies_.find(inBody1.GetUserData());
        const auto itB = bodies_.find(inBody2.GetUserData());
        if (itA != bodies_.end() && itB != bodies_.end()) {
            const bool match =
                ((itA->second.spec.layer & itB->second.spec.mask) != 0u) &&
                ((itB->second.spec.layer & itA->second.spec.mask) != 0u);
            if (!match) {
                return JPH::ValidateResult::RejectAllContactsForThisBodyPair;
            }
        }
        return JPH::ValidateResult::AcceptAllContactsForThisBodyPair;
    }

    void OnContactAdded(
        const JPH::Body& inBody1,
        const JPH::Body& inBody2,
        const JPH::ContactManifold& inManifold,
        JPH::ContactSettings&) override {
        RecordContact(inBody1, inBody2, inManifold);
    }

    void OnContactPersisted(
        const JPH::Body& inBody1,
        const JPH::Body& inBody2,
        const JPH::ContactManifold& inManifold,
        JPH::ContactSettings&) override {
        RecordContact(inBody1, inBody2, inManifold);
    }

private:
    struct Entry {
        RigidBodySpec3D spec{};
        JPH::BodyID bodyId{};
    };

    void RecreatePhysicsSystem() {
        physicsSystem_ = std::make_unique<JPH::PhysicsSystem>();
        physicsSystem_->Init(4096u, 0u, 4096u, 2048u, bpLayerIface_, objVsBpFilter_, objPairFilter_);
        physicsSystem_->SetGravity(JPH::Vec3(
            static_cast<float>(gravity_.x),
            static_cast<float>(gravity_.y),
            static_cast<float>(gravity_.z)));
        physicsSystem_->SetContactListener(this);
        SetSolverIterations(solverIters_);
    }

    void RecordContact(
        const JPH::Body& b1,
        const JPH::Body& b2,
        const JPH::ContactManifold& manifold) {
        const std::uint64_t id1 = b1.GetUserData();
        const std::uint64_t id2 = b2.GetUserData();
        if (id1 == 0u || id2 == 0u || id1 == id2) return;

        PhysicsContact3D c{};
        if (id1 < id2) {
            c.entityA = id1;
            c.entityB = id2;
            c.normal = {
                static_cast<double>(manifold.mWorldSpaceNormal.GetX()),
                static_cast<double>(manifold.mWorldSpaceNormal.GetY()),
                static_cast<double>(manifold.mWorldSpaceNormal.GetZ())};
        } else {
            c.entityA = id2;
            c.entityB = id1;
            c.normal = {
                -static_cast<double>(manifold.mWorldSpaceNormal.GetX()),
                -static_cast<double>(manifold.mWorldSpaceNormal.GetY()),
                -static_cast<double>(manifold.mWorldSpaceNormal.GetZ())};
        }
        if (!manifold.mRelativeContactPointsOn1.empty()) {
            const JPH::RVec3 wp = manifold.GetWorldSpaceContactPointOn1(0);
            c.point = {static_cast<double>(wp.GetX()), static_cast<double>(wp.GetY()), static_cast<double>(wp.GetZ())};
        }
        c.penetration = std::max(0.0, static_cast<double>(manifold.mPenetrationDepth));
        c.isTrigger = b1.IsSensor() || b2.IsSensor();

        std::lock_guard<std::mutex> lock(contactMutex_);
        for (const auto& existing : stepContacts_) {
            if (existing.entityA == c.entityA && existing.entityB == c.entityB) return;
        }
        stepContacts_.push_back(c);
    }

    [[nodiscard]] std::vector<std::uint64_t> CollideProbeShape(
        const JPH::Shape* shape,
        PhysicsVec3 center,
        std::uint32_t layerMask) const {
        std::set<std::uint64_t> out;
        if (!physicsSystem_ || !shape) return {};

        JPH::CollideShapeSettings css;
        JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> collector;
        physicsSystem_->GetNarrowPhaseQuery().CollideShape(
            shape,
            JPH::Vec3::sReplicate(1.0f),
            JPH::RMat44::sTranslation(JPH::RVec3(
                static_cast<float>(center.x),
                static_cast<float>(center.y),
                static_cast<float>(center.z))),
            css,
            JPH::RVec3::sZero(),
            collector);

        const auto& lockIface = physicsSystem_->GetBodyLockInterfaceNoLock();
        for (const JPH::CollideShapeResult& hit : collector.mHits) {
            JPH::BodyLockRead lock(lockIface, hit.mBodyID2);
            if (!lock.Succeeded()) continue;
            const std::uint64_t eid = lock.GetBody().GetUserData();
            if (eid == 0u) continue;
            const auto bit = bodies_.find(eid);
            if (bit != bodies_.end() && (bit->second.spec.layer & layerMask) == 0u) continue;
            out.insert(eid);
        }
        return std::vector<std::uint64_t>(out.begin(), out.end());
    }

    AeroBPLayerInterface bpLayerIface_;
    AeroObjVsBpFilter objVsBpFilter_;
    AeroObjLayerPairFilter objPairFilter_;
    std::unique_ptr<JPH::TempAllocatorImpl> tempAlloc_;
    std::unique_ptr<JPH::JobSystemSingleThreaded> jobSystem_;
    std::unique_ptr<JPH::PhysicsSystem> physicsSystem_;

    PhysicsVec3 gravity_{0.0, -9.81, 0.0};
    std::uint32_t solverIters_ = 4u;
    std::map<std::uint64_t, Entry> bodies_;
    std::unordered_map<std::uint32_t, std::uint64_t> joltToEntity_;
    std::mutex contactMutex_;
    std::vector<PhysicsContact3D> stepContacts_;
};

} // namespace

std::unique_ptr<IPhysicsBackend3D> CreateJoltBackend3D() {
    return std::make_unique<JoltBackend3D>();
}

} // namespace aero_engine
