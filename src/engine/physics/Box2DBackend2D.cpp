#include "aero_engine/physics/DeterministicPhysics.hpp"
#include "aero_engine/physics/IPhysicsBackend.hpp"

#include "box2d/box2d.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <set>
#include <unordered_map>
#include <utility>
#include <vector>

namespace aero_engine {

namespace {

constexpr double kB2Pi = 3.14159265358979323846;

[[nodiscard]] std::uint64_t PackShapeKey(b2ShapeId sid) noexcept {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(sid.index1)) << 32u) |
           (static_cast<std::uint64_t>(sid.world0) << 16u) |
           static_cast<std::uint64_t>(sid.generation);
}

class Box2DBackend2D final : public IPhysicsBackend2D {
public:
    Box2DBackend2D() {
        RecreateWorld();
    }

    ~Box2DBackend2D() override {
        DestroyWorldIfValid();
    }

    [[nodiscard]] PhysicsBackend2DKind Kind() const noexcept override { return PhysicsBackend2DKind::Box2D; }
    [[nodiscard]] std::string_view BackendName() const noexcept override { return "Box2D v3.1"; }

    void Clear() noexcept override {
        bodies_.clear();
        shapeToEntity_.clear();
        oneWayShapes_.clear();
        tilemapBodies_.clear();
        RecreateWorld();
    }

    void SetGravity(PhysicsVec2 g) noexcept override {
        gravity_ = g;
        if (b2World_IsValid(worldId_)) {
            b2World_SetGravity(worldId_, b2Vec2{static_cast<float>(g.x), static_cast<float>(g.y)});
        }
    }

    void SetSolverIterations(std::uint32_t iterations) noexcept override {
        subSteps_ = static_cast<int>(std::clamp<std::uint32_t>(iterations, 1u, 16u));
    }

    void SetBody(std::uint64_t entityId, const RigidBodySpec2D& spec) override {
        if (entityId == 0u) return;
        RemoveBody(entityId);

        Entry entry{};
        entry.spec = spec;
        entry.spec.mass = spec.mass > 0.0 ? spec.mass : 1.0;

        b2BodyDef bd = b2DefaultBodyDef();
        if (spec.bodyType == RigidBodyType::Static) bd.type = b2_staticBody;
        else if (spec.bodyType == RigidBodyType::Kinematic) bd.type = b2_kinematicBody;
        else bd.type = b2_dynamicBody;

        bd.position = b2Vec2{static_cast<float>(spec.position.x), static_cast<float>(spec.position.y)};
        bd.rotation = b2MakeRot(static_cast<float>(spec.rotationRad));
        bd.linearVelocity = b2Vec2{static_cast<float>(spec.velocity.x), static_cast<float>(spec.velocity.y)};
        bd.linearDamping = static_cast<float>(std::max(0.0, spec.linearDamping));
        bd.gravityScale = static_cast<float>(spec.gravityScale);
        bd.fixedRotation = spec.fixedRotation;
        bd.isEnabled = spec.active;
        bd.enableSleep = false;

        entry.bodyId = b2CreateBody(worldId_, &bd);

        b2ShapeDef sd = b2DefaultShapeDef();
        sd.material.friction = static_cast<float>(std::max(0.0, spec.friction));
        sd.material.restitution = static_cast<float>(std::clamp(spec.restitution, 0.0, 1.0));
        sd.filter.categoryBits = spec.layer;
        sd.filter.maskBits = spec.mask;
        sd.isSensor = spec.isTrigger;
        sd.enableSensorEvents = true;
        sd.enableContactEvents = !spec.isTrigger;
        sd.enablePreSolveEvents = spec.oneWayPlatform && !spec.isTrigger;

        if (spec.isCircle) {
            b2Circle circle{};
            circle.center = b2Vec2{static_cast<float>(spec.offset.x), static_cast<float>(spec.offset.y)};
            circle.radius = static_cast<float>(std::max(0.01, spec.radius));
            entry.shapeId = b2CreateCircleShape(entry.bodyId, &sd, &circle);
        } else {
            const float hx = static_cast<float>(std::max(0.01, spec.halfExtents.x));
            const float hy = static_cast<float>(std::max(0.01, spec.halfExtents.y));
            const b2Polygon box = b2MakeOffsetBox(
                hx,
                hy,
                b2Vec2{static_cast<float>(spec.offset.x), static_cast<float>(spec.offset.y)},
                b2Rot_identity);
            entry.shapeId = b2CreatePolygonShape(entry.bodyId, &sd, &box);
        }

        if (spec.bodyType == RigidBodyType::Dynamic) {
            b2MassData md = b2Body_GetMassData(entry.bodyId);
            md.mass = static_cast<float>(entry.spec.mass);
            if (md.rotationalInertia <= 0.0f && !spec.fixedRotation) {
                md.rotationalInertia = md.mass * 0.5f;
            }
            b2Body_SetMassData(entry.bodyId, md);
        }

        const std::uint64_t skey = PackShapeKey(entry.shapeId);
        shapeToEntity_[skey] = entityId;
        if (spec.oneWayPlatform) {
            oneWayShapes_.insert(skey);
        }
        bodies_[entityId] = entry;
    }

    bool RemoveBody(std::uint64_t entityId) override {
        const auto it = bodies_.find(entityId);
        if (it == bodies_.end()) return false;
        const std::uint64_t skey = PackShapeKey(it->second.shapeId);
        shapeToEntity_.erase(skey);
        oneWayShapes_.erase(skey);
        if (b2Body_IsValid(it->second.bodyId)) {
            b2DestroyBody(it->second.bodyId);
        }
        bodies_.erase(it);
        return true;
    }

    bool SetBodyPosition(std::uint64_t entityId, PhysicsVec2 pos) noexcept override {
        const auto it = bodies_.find(entityId);
        if (it == bodies_.end()) return false;
        it->second.spec.position = pos;
        if (b2Body_IsValid(it->second.bodyId)) {
            const b2Rot rot = b2Body_GetRotation(it->second.bodyId);
            b2Body_SetTransform(it->second.bodyId, b2Vec2{static_cast<float>(pos.x), static_cast<float>(pos.y)}, rot);
        }
        return true;
    }

    bool SetBodyVelocity(std::uint64_t entityId, PhysicsVec2 vel) noexcept override {
        const auto it = bodies_.find(entityId);
        if (it == bodies_.end() || it->second.spec.bodyType == RigidBodyType::Static) return false;
        it->second.spec.velocity = vel;
        if (b2Body_IsValid(it->second.bodyId)) {
            b2Body_SetLinearVelocity(it->second.bodyId, b2Vec2{static_cast<float>(vel.x), static_cast<float>(vel.y)});
        }
        return true;
    }

    [[nodiscard]] PhysicsVec2 GetBodyVelocity(std::uint64_t entityId) const noexcept override {
        const auto it = bodies_.find(entityId);
        if (it == bodies_.end()) return {};
        if (b2Body_IsValid(it->second.bodyId)) {
            const b2Vec2 v = b2Body_GetLinearVelocity(it->second.bodyId);
            return {static_cast<double>(v.x), static_cast<double>(v.y)};
        }
        return it->second.spec.velocity;
    }

    bool AddForce(std::uint64_t entityId, PhysicsVec2 force) noexcept override {
        const auto it = bodies_.find(entityId);
        if (it == bodies_.end() || it->second.spec.bodyType != RigidBodyType::Dynamic) return false;
        if (b2Body_IsValid(it->second.bodyId)) {
            b2Body_ApplyForceToCenter(
                it->second.bodyId,
                b2Vec2{static_cast<float>(force.x), static_cast<float>(force.y)},
                true);
        }
        return true;
    }

    bool AddImpulse(std::uint64_t entityId, PhysicsVec2 impulse) noexcept override {
        const auto it = bodies_.find(entityId);
        if (it == bodies_.end() || it->second.spec.bodyType != RigidBodyType::Dynamic) return false;
        if (b2Body_IsValid(it->second.bodyId)) {
            b2Body_ApplyLinearImpulseToCenter(
                it->second.bodyId,
                b2Vec2{static_cast<float>(impulse.x), static_cast<float>(impulse.y)},
                true);
            const b2Vec2 v = b2Body_GetLinearVelocity(it->second.bodyId);
            it->second.spec.velocity = {static_cast<double>(v.x), static_cast<double>(v.y)};
        }
        return true;
    }

    bool SetBodyActive(std::uint64_t entityId, bool active) noexcept override {
        const auto it = bodies_.find(entityId);
        if (it == bodies_.end()) return false;
        it->second.spec.active = active;
        if (b2Body_IsValid(it->second.bodyId)) {
            if (active) b2Body_Enable(it->second.bodyId);
            else b2Body_Disable(it->second.bodyId);
        }
        return true;
    }

    void SetTilemapStrips(std::uint64_t tilemapEntityId, const std::vector<TileColliderStrip2D>& strips) override {
        RemoveTilemapStrips(tilemapEntityId);
        if (strips.empty()) return;

        b2BodyDef bd = b2DefaultBodyDef();
        bd.type = b2_staticBody;
        bd.enableSleep = true;
        const b2BodyId bodyId = b2CreateBody(worldId_, &bd);

        std::vector<std::uint64_t> shapeKeys;
        shapeKeys.reserve(strips.size());
        for (const auto& st : strips) {
            const float cx = static_cast<float>(0.5 * (st.minX + st.maxX));
            const float cy = static_cast<float>(0.5 * (st.minY + st.maxY));
            const float hx = static_cast<float>(std::max(0.01, 0.5 * (st.maxX - st.minX)));
            const float hy = static_cast<float>(std::max(0.01, 0.5 * (st.maxY - st.minY)));

            b2ShapeDef sd = b2DefaultShapeDef();
            sd.material.friction = 0.5f;
            sd.material.restitution = 0.0f;
            sd.filter.categoryBits = st.layer;
            sd.filter.maskBits = st.mask;
            sd.enableSensorEvents = true;
            sd.enableContactEvents = true;
            sd.enablePreSolveEvents = st.oneWay;

            const b2Polygon poly = b2MakeOffsetBox(hx, hy, b2Vec2{cx, cy}, b2Rot_identity);
            const b2ShapeId sid = b2CreatePolygonShape(bodyId, &sd, &poly);
            const std::uint64_t skey = PackShapeKey(sid);
            const std::uint64_t mappedEntity = st.ownerEntityId != 0u ? st.ownerEntityId : tilemapEntityId;
            shapeToEntity_[skey] = mappedEntity;
            if (st.oneWay) {
                oneWayShapes_.insert(skey);
            }
            shapeKeys.push_back(skey);
        }

        tilemapBodies_[tilemapEntityId] = TilemapBodyEntry{bodyId, std::move(shapeKeys), strips};
    }

    void RemoveTilemapStrips(std::uint64_t tilemapEntityId) override {
        const auto it = tilemapBodies_.find(tilemapEntityId);
        if (it == tilemapBodies_.end()) return;
        for (const std::uint64_t sk : it->second.shapeKeys) {
            shapeToEntity_.erase(sk);
            oneWayShapes_.erase(sk);
        }
        if (b2Body_IsValid(it->second.bodyId)) {
            b2DestroyBody(it->second.bodyId);
        }
        tilemapBodies_.erase(it);
    }

    void Step(
        double dt,
        std::vector<std::pair<std::uint64_t, RigidBodySpec2D>>& outSyncedBodies,
        std::vector<PhysicsContact2D>& outContacts) override {
        outSyncedBodies.clear();
        outContacts.clear();
        if (!std::isfinite(dt) || dt <= 0.0 || !b2World_IsValid(worldId_)) return;

        b2World_Step(worldId_, static_cast<float>(dt), subSteps_);

        outSyncedBodies.reserve(bodies_.size());
        std::set<std::pair<std::uint64_t, std::uint64_t>> seenPairs;

        for (auto& [eid, entry] : bodies_) {
            if (!b2Body_IsValid(entry.bodyId)) continue;
            const b2Vec2 p = b2Body_GetPosition(entry.bodyId);
            const b2Vec2 v = b2Body_GetLinearVelocity(entry.bodyId);
            const b2Rot r = b2Body_GetRotation(entry.bodyId);
            entry.spec.position = {static_cast<double>(p.x), static_cast<double>(p.y)};
            entry.spec.velocity = {static_cast<double>(v.x), static_cast<double>(v.y)};
            entry.spec.rotationRad = std::atan2(static_cast<double>(r.s), static_cast<double>(r.c));
            entry.spec.accumulatedForce = {0.0, 0.0};
            entry.spec.accumulatedImpulse = {0.0, 0.0};
            outSyncedBodies.emplace_back(eid, entry.spec);

            if (!entry.spec.active || entry.spec.isTrigger) continue;

            const int cap = b2Body_GetContactCapacity(entry.bodyId);
            if (cap > 0) {
                std::vector<b2ContactData> cdata(static_cast<std::size_t>(cap));
                const int count = b2Body_GetContactData(entry.bodyId, cdata.data(), cap);
                for (int i = 0; i < count; ++i) {
                    const auto& cd = cdata[static_cast<std::size_t>(i)];
                    if (cd.manifold.pointCount <= 0) continue;
                    const std::uint64_t idA = LookupEntityByShape(cd.shapeIdA);
                    const std::uint64_t idB = LookupEntityByShape(cd.shapeIdB);
                    if (idA == 0u || idB == 0u || idA == idB) continue;
                    const auto key = idA < idB ? std::make_pair(idA, idB) : std::make_pair(idB, idA);
                    if (!seenPairs.insert(key).second) continue;

                    PhysicsContact2D c{};
                    if (idA < idB) {
                        c.entityA = idA;
                        c.entityB = idB;
                        c.normal = {static_cast<double>(cd.manifold.normal.x), static_cast<double>(cd.manifold.normal.y)};
                    } else {
                        c.entityA = idB;
                        c.entityB = idA;
                        c.normal = {-static_cast<double>(cd.manifold.normal.x), -static_cast<double>(cd.manifold.normal.y)};
                    }
                    c.point = {
                        static_cast<double>(cd.manifold.points[0].point.x),
                        static_cast<double>(cd.manifold.points[0].point.y)};
                    c.penetration = std::max(0.0, -static_cast<double>(cd.manifold.points[0].separation));
                    c.isTrigger = false;
                    outContacts.push_back(c);
                }
            }
        }

        // Sensor / Trigger overlap evaluation (deterministic geometric + Box2D sensor overlap check)
        for (const auto& [sensorId, sensorEntry] : bodies_) {
            if (!sensorEntry.spec.active || !sensorEntry.spec.isTrigger) continue;
            const b2ShapeProxy proxy = MakeShapeProxy(sensorEntry.spec, sensorEntry.spec.position);
            b2QueryFilter qf = b2DefaultQueryFilter();
            qf.categoryBits = sensorEntry.spec.layer;
            qf.maskBits = sensorEntry.spec.mask;

            struct OverlapCtx {
                const Box2DBackend2D* self = nullptr;
                std::uint64_t sensorEntity = 0u;
                std::vector<std::uint64_t> visitors;
            } ctx{this, sensorId, {}};

            b2World_OverlapShape(
                worldId_,
                &proxy,
                qf,
                [](b2ShapeId sid, void* raw) -> bool {
                    auto* c = static_cast<OverlapCtx*>(raw);
                    const std::uint64_t other = c->self->LookupEntityByShape(sid);
                    if (other != 0u && other != c->sensorEntity) {
                        c->visitors.push_back(other);
                    }
                    return true;
                },
                &ctx);

            for (const std::uint64_t otherId : ctx.visitors) {
                const auto key = sensorId < otherId ? std::make_pair(sensorId, otherId) : std::make_pair(otherId, sensorId);
                if (!seenPairs.insert(key).second) continue;
                PhysicsContact2D tc{};
                tc.entityA = key.first;
                tc.entityB = key.second;
                tc.point = sensorEntry.spec.position;
                tc.normal = {0.0, 1.0};
                tc.penetration = 0.01;
                tc.isTrigger = true;
                outContacts.push_back(tc);
            }
        }
    }

    [[nodiscard]] std::vector<PhysicsRaycastHit2D> RaycastAll(
        PhysicsVec2 origin,
        PhysicsVec2 direction,
        double maxDistance,
        std::uint32_t layerMask) const override {
        std::vector<PhysicsRaycastHit2D> hits;
        if (!b2World_IsValid(worldId_) || maxDistance <= 0.0) return hits;
        const double len = std::sqrt(direction.x * direction.x + direction.y * direction.y);
        if (len <= 1e-9) return hits;
        const PhysicsVec2 dir{direction.x / len, direction.y / len};

        struct RayCtx {
            const Box2DBackend2D* self = nullptr;
            double maxDist = 0.0;
            std::vector<PhysicsRaycastHit2D>* out = nullptr;
        } ctx{this, maxDistance, &hits};

        b2QueryFilter filter = b2DefaultQueryFilter();
        filter.maskBits = layerMask;
        b2World_CastRay(
            worldId_,
            b2Vec2{static_cast<float>(origin.x), static_cast<float>(origin.y)},
            b2Vec2{static_cast<float>(dir.x * maxDistance), static_cast<float>(dir.y * maxDistance)},
            filter,
            [](b2ShapeId shapeId, b2Vec2 point, b2Vec2 normal, float fraction, void* userCtx) -> float {
                auto* rc = static_cast<RayCtx*>(userCtx);
                const std::uint64_t eid = rc->self->LookupEntityByShape(shapeId);
                if (eid != 0u) {
                    PhysicsRaycastHit2D h{};
                    h.entity = eid;
                    h.point = {static_cast<double>(point.x), static_cast<double>(point.y)};
                    h.normal = {static_cast<double>(normal.x), static_cast<double>(normal.y)};
                    h.distance = static_cast<double>(fraction) * rc->maxDist;
                    rc->out->push_back(h);
                }
                return 1.0f; // Collect all hits
            },
            &ctx);

        std::sort(hits.begin(), hits.end(), [](const PhysicsRaycastHit2D& a, const PhysicsRaycastHit2D& b) {
            if (std::fabs(a.distance - b.distance) > 1e-9) return a.distance < b.distance;
            return a.entity < b.entity;
        });
        return hits;
    }

    [[nodiscard]] std::vector<std::uint64_t> OverlapBox(
        PhysicsVec2 center,
        PhysicsVec2 halfExtents,
        std::uint32_t layerMask) const override {
        RigidBodySpec2D probe{};
        probe.halfExtents = {std::max(0.001, halfExtents.x), std::max(0.001, halfExtents.y)};
        probe.isCircle = false;
        return OverlapProxy(MakeShapeProxy(probe, center), layerMask);
    }

    [[nodiscard]] std::vector<std::uint64_t> OverlapCircle(
        PhysicsVec2 center,
        double radius,
        std::uint32_t layerMask) const override {
        RigidBodySpec2D probe{};
        probe.radius = std::max(0.001, radius);
        probe.isCircle = true;
        return OverlapProxy(MakeShapeProxy(probe, center), layerMask);
    }

    [[nodiscard]] CharacterSlideResult2D MoveAndSlideCharacter(
        std::uint64_t entityId,
        const RigidBodySpec2D& charSpec,
        PhysicsVec2 velocity,
        double dt,
        bool wasOnFloor,
        const CharacterSlideSettings2D& settings) override {
        CharacterSlideResult2D res{};
        res.posX = charSpec.position.x;
        res.posY = charSpec.position.y;
        res.velX = velocity.x;
        res.velY = velocity.y;
        if (dt <= 0.0 || !b2World_IsValid(worldId_)) return res;

        const double maxSlopeCos = std::cos(settings.maxSlopeAngleDeg * (kB2Pi / 180.0));
        const double skin = std::max(0.002, settings.skinWidth);
        PhysicsVec2 curPos = charSpec.position;
        PhysicsVec2 remMotion{velocity.x * dt, velocity.y * dt};

        const int maxSlides = std::clamp(settings.maxSlides, 1, 8);
        for (int iter = 0; iter < maxSlides; ++iter) {
            const double moveLen = std::sqrt(remMotion.x * remMotion.x + remMotion.y * remMotion.y);
            if (moveLen <= 1e-6) break;

            const SweepHit hit = CastCharacterShape(entityId, charSpec, curPos, remMotion, settings.oneWayCollision);
            if (!hit.hit) {
                curPos.x += remMotion.x;
                curPos.y += remMotion.y;
                break;
            }

            const double safeDist = std::max(0.0, hit.fraction * moveLen - skin);
            const double dirX = remMotion.x / moveLen;
            const double dirY = remMotion.y / moveLen;
            curPos.x += dirX * safeDist;
            curPos.y += dirY * safeDist;

            const double leftover = std::max(0.0, moveLen - safeDist);
            remMotion.x = dirX * leftover;
            remMotion.y = dirY * leftover;

            // Classify surface normal (up = +Y)
            if (hit.normal.y >= maxSlopeCos) {
                res.isOnFloor = true;
                res.floorNormalX = hit.normal.x;
                res.floorNormalY = hit.normal.y;
                res.floorEntity = hit.entity;
                if (res.velY < 0.0) res.velY = 0.0;
            } else if (hit.normal.y <= -maxSlopeCos) {
                res.isOnCeiling = true;
                if (res.velY > 0.0) res.velY = 0.0;
            } else {
                res.isOnWall = true;
                res.wallNormalX = hit.normal.x;
                res.wallNormalY = hit.normal.y;
                res.wallEntity = hit.entity;
            }

            // Slide remaining motion along tangent plane (prevent downhill creep on walkable slopes)
            if (hit.normal.y >= maxSlopeCos && std::fabs(velocity.x) > 1e-5) {
                // Redirect horizontal movement smoothly along walkable slope tangent!
                const double tx = hit.normal.y;
                const double ty = -hit.normal.x;
                const double horizSign = remMotion.x >= 0.0 ? 1.0 : -1.0;
                const double mag = std::fabs(remMotion.x);
                remMotion.x = tx * horizSign * mag;
                remMotion.y = ty * horizSign * mag;
            } else {
                const double vn = remMotion.x * hit.normal.x + remMotion.y * hit.normal.y;
                if (vn < 0.0) {
                    remMotion.x -= vn * hit.normal.x;
                    remMotion.y -= vn * hit.normal.y;
                }
                const double velDotN = res.velX * hit.normal.x + res.velY * hit.normal.y;
                if (velDotN < 0.0) {
                    res.velX -= velDotN * hit.normal.x;
                    res.velY -= velDotN * hit.normal.y;
                }
            }
        }

        // Downhill floor snap when walking off a gentle slope without jumping
        if (!res.isOnFloor && wasOnFloor && velocity.y <= 0.05 && settings.floorSnapLength > 0.0) {
            const SweepHit snapHit = CastCharacterShape(
                entityId,
                charSpec,
                curPos,
                PhysicsVec2{0.0, -settings.floorSnapLength},
                settings.oneWayCollision);
            if (snapHit.hit && snapHit.normal.y >= maxSlopeCos) {
                const double snapDist = std::max(0.0, snapHit.fraction * settings.floorSnapLength - skin);
                curPos.y -= snapDist;
                res.isOnFloor = true;
                res.floorNormalX = snapHit.normal.x;
                res.floorNormalY = snapHit.normal.y;
                res.floorEntity = snapHit.entity;
                if (res.velY < 0.0) res.velY = 0.0;
            }
        }

        res.posX = curPos.x;
        res.posY = curPos.y;
        SetBodyPosition(entityId, curPos);
        SetBodyVelocity(entityId, {res.velX, res.velY});
        return res;
    }

private:
    struct Entry {
        RigidBodySpec2D spec{};
        b2BodyId bodyId = b2_nullBodyId;
        b2ShapeId shapeId = b2_nullShapeId;
    };

    struct TilemapBodyEntry {
        b2BodyId bodyId = b2_nullBodyId;
        std::vector<std::uint64_t> shapeKeys;
        std::vector<TileColliderStrip2D> strips;
    };

    struct SweepHit {
        bool hit = false;
        double fraction = 1.0;
        PhysicsVec2 normal{0.0, 1.0};
        std::uint64_t entity = 0u;
    };

    static bool PreSolveThunk(b2ShapeId shapeIdA, b2ShapeId shapeIdB, b2Manifold* manifold, void* context) {
        auto* self = static_cast<Box2DBackend2D*>(context);
        if (!self || !manifold) return true;
        const bool aOneWay = self->oneWayShapes_.find(PackShapeKey(shapeIdA)) != self->oneWayShapes_.end();
        const bool bOneWay = self->oneWayShapes_.find(PackShapeKey(shapeIdB)) != self->oneWayShapes_.end();
        if (!aOneWay && !bOneWay) return true;
        // Normal points from A to B. If A is a one-way platform (+Y top), B must be above A (normal.y > 0.5).
        if (aOneWay && manifold->normal.y < 0.5f) return false;
        if (bOneWay && manifold->normal.y > -0.5f) return false;
        return true;
    }

    void RecreateWorld() noexcept {
        DestroyWorldIfValid();
        b2WorldDef wd = b2DefaultWorldDef();
        wd.gravity = b2Vec2{static_cast<float>(gravity_.x), static_cast<float>(gravity_.y)};
        wd.restitutionThreshold = 0.15f;
        wd.enableContinuous = true;
        wd.enableSleep = false;
        worldId_ = b2CreateWorld(&wd);
        b2World_SetPreSolveCallback(worldId_, &Box2DBackend2D::PreSolveThunk, this);
    }

    void DestroyWorldIfValid() noexcept {
        if (b2World_IsValid(worldId_)) {
            b2DestroyWorld(worldId_);
            worldId_ = b2_nullWorldId;
        }
    }

    [[nodiscard]] std::uint64_t LookupEntityByShape(b2ShapeId sid) const noexcept {
        const auto it = shapeToEntity_.find(PackShapeKey(sid));
        return it != shapeToEntity_.end() ? it->second : 0u;
    }

    [[nodiscard]] static b2ShapeProxy MakeShapeProxy(const RigidBodySpec2D& spec, PhysicsVec2 worldPos) noexcept {
        b2ShapeProxy proxy{};
        const float cx = static_cast<float>(worldPos.x + spec.offset.x);
        const float cy = static_cast<float>(worldPos.y + spec.offset.y);
        if (spec.isCircle) {
            proxy.points[0] = b2Vec2{cx, cy};
            proxy.count = 1;
            proxy.radius = static_cast<float>(std::max(0.005, spec.radius));
        } else {
            const float hx = static_cast<float>(std::max(0.005, spec.halfExtents.x));
            const float hy = static_cast<float>(std::max(0.005, spec.halfExtents.y));
            proxy.points[0] = b2Vec2{cx - hx, cy - hy};
            proxy.points[1] = b2Vec2{cx + hx, cy - hy};
            proxy.points[2] = b2Vec2{cx + hx, cy + hy};
            proxy.points[3] = b2Vec2{cx - hx, cy + hy};
            proxy.count = 4;
            proxy.radius = 0.0f;
        }
        return proxy;
    }

    [[nodiscard]] std::vector<std::uint64_t> OverlapProxy(const b2ShapeProxy& proxy, std::uint32_t layerMask) const {
        std::set<std::uint64_t> found;
        if (!b2World_IsValid(worldId_)) return {};
        b2QueryFilter filter = b2DefaultQueryFilter();
        filter.maskBits = layerMask;

        struct Ctx {
            const Box2DBackend2D* self = nullptr;
            std::set<std::uint64_t>* out = nullptr;
        } ctx{this, &found};

        b2World_OverlapShape(
            worldId_,
            &proxy,
            filter,
            [](b2ShapeId sid, void* raw) -> bool {
                auto* c = static_cast<Ctx*>(raw);
                const std::uint64_t eid = c->self->LookupEntityByShape(sid);
                if (eid != 0u) c->out->insert(eid);
                return true;
            },
            &ctx);
        return std::vector<std::uint64_t>(found.begin(), found.end());
    }

    [[nodiscard]] SweepHit CastCharacterShape(
        std::uint64_t selfEntityId,
        const RigidBodySpec2D& charSpec,
        PhysicsVec2 startPos,
        PhysicsVec2 delta,
        bool honorOneWay) const {
        RigidBodySpec2D shrunk = charSpec;
        if (shrunk.isCircle) {
            shrunk.radius = std::max(0.01, shrunk.radius - 0.01);
        } else {
            shrunk.halfExtents.x = std::max(0.01, shrunk.halfExtents.x - 0.01);
            shrunk.halfExtents.y = std::max(0.01, shrunk.halfExtents.y - 0.01);
        }
        const b2ShapeProxy proxy = MakeShapeProxy(shrunk, startPos);

        struct CastCtx {
            const Box2DBackend2D* self = nullptr;
            std::uint64_t ignoreEntity = 0u;
            PhysicsVec2 delta{};
            double charBottomY = 0.0;
            bool honorOneWay = true;
            SweepHit best{};
        } ctx{
            this,
            selfEntityId,
            delta,
            startPos.y + charSpec.offset.y - (charSpec.isCircle ? charSpec.radius : charSpec.halfExtents.y),
            honorOneWay,
            {}};

        b2QueryFilter qf = b2DefaultQueryFilter();
        qf.categoryBits = charSpec.layer;
        qf.maskBits = charSpec.mask;

        b2World_CastShape(
            worldId_,
            &proxy,
            b2Vec2{static_cast<float>(delta.x), static_cast<float>(delta.y)},
            qf,
            [](b2ShapeId sid, b2Vec2 point, b2Vec2 normal, float fraction, void* raw) -> float {
                auto* c = static_cast<CastCtx*>(raw);
                if (b2Shape_IsSensor(sid)) return -1.0f;
                const std::uint64_t hitEnt = c->self->LookupEntityByShape(sid);
                if (hitEnt == 0u || hitEnt == c->ignoreEntity) return -1.0f;

                if (c->honorOneWay && c->self->oneWayShapes_.find(PackShapeKey(sid)) != c->self->oneWayShapes_.end()) {
                    // Ignore one-way platform when moving upward or starting below platform top!
                    if (c->delta.y > 1e-5 || normal.y < 0.7f || c->charBottomY < static_cast<double>(point.y) - 0.08) {
                        return -1.0f;
                    }
                }

                if (!c->best.hit || static_cast<double>(fraction) < c->best.fraction) {
                    c->best.hit = true;
                    c->best.fraction = static_cast<double>(fraction);
                    c->best.normal = {static_cast<double>(normal.x), static_cast<double>(normal.y)};
                    c->best.entity = hitEnt;
                }
                return fraction;
            },
            &ctx);
        return ctx.best;
    }

    b2WorldId worldId_ = b2_nullWorldId;
    PhysicsVec2 gravity_{0.0, -9.81};
    int subSteps_ = 4;
    std::map<std::uint64_t, Entry> bodies_;
    std::unordered_map<std::uint64_t, std::uint64_t> shapeToEntity_;
    std::set<std::uint64_t> oneWayShapes_;
    std::unordered_map<std::uint64_t, TilemapBodyEntry> tilemapBodies_;
};

} // namespace

std::unique_ptr<IPhysicsBackend2D> CreateBox2DBackend2D() {
    return std::make_unique<Box2DBackend2D>();
}

} // namespace aero_engine
