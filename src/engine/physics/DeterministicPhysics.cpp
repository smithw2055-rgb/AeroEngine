#include "aero_engine/physics/DeterministicPhysics.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <set>

namespace aero_engine {

namespace {

constexpr std::uint32_t kPhysicsSnapshotMagic = 0x59485041u; // "APHY"
constexpr std::uint32_t kPhysicsSnapshotVersion = 1u;
constexpr std::uint64_t kFnvOffset = 14695981039346656037ULL;
constexpr std::uint64_t kFnvPrime = 1099511628211ULL;
constexpr double kEpsilon = 1e-9;

[[nodiscard]] double ClampDouble(double v, double lo, double hi) noexcept {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

[[nodiscard]] double CanonicalDouble(double v) noexcept {
    if (!std::isfinite(v) || v == 0.0) return 0.0;
    return v;
}

[[nodiscard]] std::uint64_t CanonicalDoubleBits(double v) noexcept {
    const double clean = CanonicalDouble(v);
    std::uint64_t bits = 0;
    std::memcpy(&bits, &clean, sizeof(bits));
    return bits;
}

void HashByte(std::uint64_t& h, std::uint8_t b) noexcept {
    h ^= b;
    h *= kFnvPrime;
}

void HashU32(std::uint64_t& h, std::uint32_t v) noexcept {
    for (unsigned s = 0; s < 32u; s += 8u) {
        HashByte(h, static_cast<std::uint8_t>((v >> s) & 0xFFu));
    }
}

void HashU64(std::uint64_t& h, std::uint64_t v) noexcept {
    for (unsigned s = 0; s < 64u; s += 8u) {
        HashByte(h, static_cast<std::uint8_t>((v >> s) & 0xFFu));
    }
}

void HashDouble(std::uint64_t& h, double v) noexcept {
    HashU64(h, CanonicalDoubleBits(v));
}

void HashVec2(std::uint64_t& h, PhysicsVec2 v) noexcept {
    HashDouble(h, v.x);
    HashDouble(h, v.y);
}

void HashVec3(std::uint64_t& h, PhysicsVec3 v) noexcept {
    HashDouble(h, v.x);
    HashDouble(h, v.y);
    HashDouble(h, v.z);
}

void WriteU8(std::vector<std::uint8_t>& out, std::uint8_t v) {
    out.push_back(v);
}

void WriteU32(std::vector<std::uint8_t>& out, std::uint32_t v) {
    for (unsigned s = 0; s < 32u; s += 8u) {
        out.push_back(static_cast<std::uint8_t>((v >> s) & 0xFFu));
    }
}

void WriteU64(std::vector<std::uint8_t>& out, std::uint64_t v) {
    for (unsigned s = 0; s < 64u; s += 8u) {
        out.push_back(static_cast<std::uint8_t>((v >> s) & 0xFFu));
    }
}

void WriteDouble(std::vector<std::uint8_t>& out, double v) {
    WriteU64(out, CanonicalDoubleBits(v));
}

void WriteVec2(std::vector<std::uint8_t>& out, PhysicsVec2 v) {
    WriteDouble(out, v.x);
    WriteDouble(out, v.y);
}

void WriteVec3(std::vector<std::uint8_t>& out, PhysicsVec3 v) {
    WriteDouble(out, v.x);
    WriteDouble(out, v.y);
    WriteDouble(out, v.z);
}

struct ByteReader {
    const std::uint8_t* data = nullptr;
    std::size_t size = 0;
    std::size_t pos = 0;

    bool ReadU8(std::uint8_t& out) noexcept {
        if (pos + 1u > size) return false;
        out = data[pos++];
        return true;
    }

    bool ReadU32(std::uint32_t& out) noexcept {
        if (pos + 4u > size) return false;
        out = static_cast<std::uint32_t>(data[pos]) |
              (static_cast<std::uint32_t>(data[pos + 1u]) << 8u) |
              (static_cast<std::uint32_t>(data[pos + 2u]) << 16u) |
              (static_cast<std::uint32_t>(data[pos + 3u]) << 24u);
        pos += 4u;
        return true;
    }

    bool ReadU64(std::uint64_t& out) noexcept {
        if (pos + 8u > size) return false;
        out = 0u;
        for (unsigned i = 0; i < 8u; ++i) {
            out |= static_cast<std::uint64_t>(data[pos + i]) << (i * 8u);
        }
        pos += 8u;
        return true;
    }

    bool ReadDouble(double& out) noexcept {
        std::uint64_t bits = 0u;
        if (!ReadU64(bits)) return false;
        std::memcpy(&out, &bits, sizeof(out));
        out = CanonicalDouble(out);
        return true;
    }

    bool ReadVec2(PhysicsVec2& out) noexcept {
        return ReadDouble(out.x) && ReadDouble(out.y);
    }

    bool ReadVec3(PhysicsVec3& out) noexcept {
        return ReadDouble(out.x) && ReadDouble(out.y) && ReadDouble(out.z);
    }
};

[[nodiscard]] double InvMassOf(RigidBodyType type, double mass) noexcept {
    if (type != RigidBodyType::Dynamic || mass <= kEpsilon || !std::isfinite(mass)) {
        return 0.0;
    }
    return 1.0 / mass;
}

[[nodiscard]] bool LayersMatch(std::uint32_t layerA, std::uint32_t maskA, std::uint32_t layerB, std::uint32_t maskB) noexcept {
    return ((layerA & maskB) != 0u) && ((layerB & maskA) != 0u);
}

[[nodiscard]] PhysicsVec2 BodyCenter2D(const RigidBodySpec2D& b) noexcept {
    return PhysicsVec2{b.position.x + b.offset.x, b.position.y + b.offset.y};
}

[[nodiscard]] PhysicsVec3 BodyCenter3D(const RigidBodySpec3D& b) noexcept {
    return PhysicsVec3{b.position.x + b.offset.x, b.position.y + b.offset.y, b.position.z + b.offset.z};
}

[[nodiscard]] bool DetectContact2D(
    std::uint64_t idA,
    const RigidBodySpec2D& a,
    std::uint64_t idB,
    const RigidBodySpec2D& b,
    PhysicsContact2D& out) noexcept {
    const PhysicsVec2 cA = BodyCenter2D(a);
    const PhysicsVec2 cB = BodyCenter2D(b);

    if (a.isCircle && b.isCircle) {
        const double dx = cB.x - cA.x;
        const double dy = cB.y - cA.y;
        const double sumR = std::max(0.0, a.radius) + std::max(0.0, b.radius);
        const double distSq = dx * dx + dy * dy;
        if (distSq >= sumR * sumR) return false;

        out.entityA = idA;
        out.entityB = idB;
        out.isTrigger = a.isTrigger || b.isTrigger;
        if (distSq > kEpsilon * kEpsilon) {
            const double dist = std::sqrt(distSq);
            out.normal = {dx / dist, dy / dist};
            out.penetration = sumR - dist;
        } else {
            out.normal = {0.0, 1.0};
            out.penetration = sumR;
        }
        out.point = {cA.x + out.normal.x * a.radius, cA.y + out.normal.y * a.radius};
        return true;
    }

    if (!a.isCircle && !b.isCircle) {
        const double dx = cB.x - cA.x;
        const double dy = cB.y - cA.y;
        const double overlapX = (std::max(0.0, a.halfExtents.x) + std::max(0.0, b.halfExtents.x)) - std::fabs(dx);
        if (overlapX <= 0.0) return false;
        const double overlapY = (std::max(0.0, a.halfExtents.y) + std::max(0.0, b.halfExtents.y)) - std::fabs(dy);
        if (overlapY <= 0.0) return false;

        out.entityA = idA;
        out.entityB = idB;
        out.isTrigger = a.isTrigger || b.isTrigger;
        if (overlapX < overlapY) {
            const double sign = dx >= 0.0 ? 1.0 : -1.0;
            out.normal = {sign, 0.0};
            out.penetration = overlapX;
            out.point = {cA.x + sign * a.halfExtents.x, 0.5 * (cA.y + cB.y)};
        } else {
            const double sign = dy >= 0.0 ? 1.0 : -1.0;
            out.normal = {0.0, sign};
            out.penetration = overlapY;
            out.point = {0.5 * (cA.x + cB.x), cA.y + sign * a.halfExtents.y};
        }
        return true;
    }

    // Circle vs Box
    const bool aIsCircle = a.isCircle;
    const PhysicsVec2 cCircle = aIsCircle ? cA : cB;
    const double radius = std::max(0.0, aIsCircle ? a.radius : b.radius);
    const PhysicsVec2 cBox = aIsCircle ? cB : cA;
    const PhysicsVec2 hBox = aIsCircle ? b.halfExtents : a.halfExtents;

    const double relX = cCircle.x - cBox.x;
    const double relY = cCircle.y - cBox.y;
    const double clampedX = ClampDouble(relX, -hBox.x, hBox.x);
    const double clampedY = ClampDouble(relY, -hBox.y, hBox.y);
    const double diffX = relX - clampedX;
    const double diffY = relY - clampedY;
    const double distSq = diffX * diffX + diffY * diffY;

    double nxBoxToCircle = 0.0;
    double nyBoxToCircle = 0.0;
    double pen = 0.0;

    if (distSq > kEpsilon * kEpsilon) {
        if (distSq >= radius * radius) return false;
        const double dist = std::sqrt(distSq);
        nxBoxToCircle = diffX / dist;
        nyBoxToCircle = diffY / dist;
        pen = radius - dist;
    } else {
        // Circle center lies inside the box: push out along shallowest axis
        const double penX = hBox.x - std::fabs(relX);
        const double penY = hBox.y - std::fabs(relY);
        if (penX < penY) {
            nxBoxToCircle = relX >= 0.0 ? 1.0 : -1.0;
            nyBoxToCircle = 0.0;
            pen = penX + radius;
        } else {
            nxBoxToCircle = 0.0;
            nyBoxToCircle = relY >= 0.0 ? 1.0 : -1.0;
            pen = penY + radius;
        }
    }

    out.entityA = idA;
    out.entityB = idB;
    out.isTrigger = a.isTrigger || b.isTrigger;
    out.penetration = pen;
    // Normal points from A to B
    if (aIsCircle) {
        out.normal = {-nxBoxToCircle, -nyBoxToCircle};
    } else {
        out.normal = {nxBoxToCircle, nyBoxToCircle};
    }
    out.point = {cBox.x + clampedX, cBox.y + clampedY};
    return true;
}

[[nodiscard]] bool DetectContact3D(
    std::uint64_t idA,
    const RigidBodySpec3D& aIn,
    std::uint64_t idB,
    const RigidBodySpec3D& bIn,
    PhysicsContact3D& out) noexcept {
    RigidBodySpec3D a = aIn;
    RigidBodySpec3D b = bIn;
    const int shapeA = (a.shapeKind != 0) ? a.shapeKind : (a.isSphere ? 1 : 0);
    const int shapeB = (b.shapeKind != 0) ? b.shapeKind : (b.isSphere ? 1 : 0);
    if (shapeA == 1) {
        a.isSphere = true;
        if (a.radius <= 0.0) a.radius = std::max({a.halfExtents.x, a.halfExtents.y, a.halfExtents.z});
    }
    if (shapeB == 1) {
        b.isSphere = true;
        if (b.radius <= 0.0) b.radius = std::max({b.halfExtents.x, b.halfExtents.y, b.halfExtents.z});
    }
    if (shapeA == 2 || shapeB == 2) {
        const PhysicsVec3 rawCA = BodyCenter3D(a);
        const PhysicsVec3 rawCB = BodyCenter3D(b);
        const double rA = std::max(0.01, std::max(a.halfExtents.x, a.halfExtents.z));
        const double rB = std::max(0.01, std::max(b.halfExtents.x, b.halfExtents.z));
        const double hCylA = std::max(0.0, a.halfExtents.y - rA);
        const double hCylB = std::max(0.0, b.halfExtents.y - rB);
        if (shapeA == 2 && shapeB == 2) {
            const double minA = rawCA.y - hCylA, maxA = rawCA.y + hCylA;
            const double minB = rawCB.y - hCylB, maxB = rawCB.y + hCylB;
            const double ovMin = std::max(minA, minB), ovMax = std::min(maxA, maxB);
            double yA = rawCA.y, yB = rawCB.y;
            if (ovMin <= ovMax) {
                yA = yB = 0.5 * (ovMin + ovMax);
            } else if (maxA < minB) {
                yA = maxA; yB = minB;
            } else {
                yA = minA; yB = maxB;
            }
            a.position = {rawCA.x, yA, rawCA.z}; a.offset = {0.0, 0.0, 0.0}; a.isSphere = true; a.radius = rA;
            b.position = {rawCB.x, yB, rawCB.z}; b.offset = {0.0, 0.0, 0.0}; b.isSphere = true; b.radius = rB;
        } else if (shapeA == 2) {
            double yA = rawCA.y;
            if (b.isSphere) {
                yA = ClampDouble(rawCB.y, rawCA.y - hCylA, rawCA.y + hCylA);
            } else {
                const double ovMin = std::max(rawCA.y - hCylA, rawCB.y - b.halfExtents.y);
                const double ovMax = std::min(rawCA.y + hCylA, rawCB.y + b.halfExtents.y);
                yA = (ovMin <= ovMax) ? 0.5 * (ovMin + ovMax) : ClampDouble(rawCB.y, rawCA.y - hCylA, rawCA.y + hCylA);
            }
            a.position = {rawCA.x, yA, rawCA.z}; a.offset = {0.0, 0.0, 0.0}; a.isSphere = true; a.radius = rA;
        } else {
            double yB = rawCB.y;
            if (a.isSphere) {
                yB = ClampDouble(rawCA.y, rawCB.y - hCylB, rawCB.y + hCylB);
            } else {
                const double ovMin = std::max(rawCB.y - hCylB, rawCA.y - a.halfExtents.y);
                const double ovMax = std::min(rawCB.y + hCylB, rawCA.y + a.halfExtents.y);
                yB = (ovMin <= ovMax) ? 0.5 * (ovMin + ovMax) : ClampDouble(rawCA.y, rawCB.y - hCylB, rawCB.y + hCylB);
            }
            b.position = {rawCB.x, yB, rawCB.z}; b.offset = {0.0, 0.0, 0.0}; b.isSphere = true; b.radius = rB;
        }
    }

    const PhysicsVec3 cA = BodyCenter3D(a);
    const PhysicsVec3 cB = BodyCenter3D(b);

    if (a.isSphere && b.isSphere) {
        const double dx = cB.x - cA.x;
        const double dy = cB.y - cA.y;
        const double dz = cB.z - cA.z;
        const double sumR = std::max(0.0, a.radius) + std::max(0.0, b.radius);
        const double distSq = dx * dx + dy * dy + dz * dz;
        if (distSq >= sumR * sumR) return false;

        out.entityA = idA;
        out.entityB = idB;
        out.isTrigger = a.isTrigger || b.isTrigger;
        if (distSq > kEpsilon * kEpsilon) {
            const double dist = std::sqrt(distSq);
            out.normal = {dx / dist, dy / dist, dz / dist};
            out.penetration = sumR - dist;
        } else {
            out.normal = {0.0, 1.0, 0.0};
            out.penetration = sumR;
        }
        out.point = {
            cA.x + out.normal.x * a.radius,
            cA.y + out.normal.y * a.radius,
            cA.z + out.normal.z * a.radius};
        return true;
    }

    if (!a.isSphere && !b.isSphere) {
        const double dx = cB.x - cA.x;
        const double dy = cB.y - cA.y;
        const double dz = cB.z - cA.z;
        const double overlapX = (std::max(0.0, a.halfExtents.x) + std::max(0.0, b.halfExtents.x)) - std::fabs(dx);
        if (overlapX <= 0.0) return false;
        const double overlapY = (std::max(0.0, a.halfExtents.y) + std::max(0.0, b.halfExtents.y)) - std::fabs(dy);
        if (overlapY <= 0.0) return false;
        const double overlapZ = (std::max(0.0, a.halfExtents.z) + std::max(0.0, b.halfExtents.z)) - std::fabs(dz);
        if (overlapZ <= 0.0) return false;

        out.entityA = idA;
        out.entityB = idB;
        out.isTrigger = a.isTrigger || b.isTrigger;
        if (overlapX <= overlapY && overlapX <= overlapZ) {
            const double sign = dx >= 0.0 ? 1.0 : -1.0;
            out.normal = {sign, 0.0, 0.0};
            out.penetration = overlapX;
            out.point = {cA.x + sign * a.halfExtents.x, 0.5 * (cA.y + cB.y), 0.5 * (cA.z + cB.z)};
        } else if (overlapY <= overlapZ) {
            const double sign = dy >= 0.0 ? 1.0 : -1.0;
            out.normal = {0.0, sign, 0.0};
            out.penetration = overlapY;
            out.point = {0.5 * (cA.x + cB.x), cA.y + sign * a.halfExtents.y, 0.5 * (cA.z + cB.z)};
        } else {
            const double sign = dz >= 0.0 ? 1.0 : -1.0;
            out.normal = {0.0, 0.0, sign};
            out.penetration = overlapZ;
            out.point = {0.5 * (cA.x + cB.x), 0.5 * (cA.y + cB.y), cA.z + sign * a.halfExtents.z};
        }
        return true;
    }

    // Sphere vs Box
    const bool aIsSphere = a.isSphere;
    const PhysicsVec3 cSphere = aIsSphere ? cA : cB;
    const double radius = std::max(0.0, aIsSphere ? a.radius : b.radius);
    const PhysicsVec3 cBox = aIsSphere ? cB : cA;
    const PhysicsVec3 hBox = aIsSphere ? b.halfExtents : a.halfExtents;

    const double relX = cSphere.x - cBox.x;
    const double relY = cSphere.y - cBox.y;
    const double relZ = cSphere.z - cBox.z;
    const double clampedX = ClampDouble(relX, -hBox.x, hBox.x);
    const double clampedY = ClampDouble(relY, -hBox.y, hBox.y);
    const double clampedZ = ClampDouble(relZ, -hBox.z, hBox.z);
    const double diffX = relX - clampedX;
    const double diffY = relY - clampedY;
    const double diffZ = relZ - clampedZ;
    const double distSq = diffX * diffX + diffY * diffY + diffZ * diffZ;

    double nxBoxToSphere = 0.0;
    double nyBoxToSphere = 0.0;
    double nzBoxToSphere = 0.0;
    double pen = 0.0;

    if (distSq > kEpsilon * kEpsilon) {
        if (distSq >= radius * radius) return false;
        const double dist = std::sqrt(distSq);
        nxBoxToSphere = diffX / dist;
        nyBoxToSphere = diffY / dist;
        nzBoxToSphere = diffZ / dist;
        pen = radius - dist;
    } else {
        const double penX = hBox.x - std::fabs(relX);
        const double penY = hBox.y - std::fabs(relY);
        const double penZ = hBox.z - std::fabs(relZ);
        if (penX <= penY && penX <= penZ) {
            nxBoxToSphere = relX >= 0.0 ? 1.0 : -1.0;
            pen = penX + radius;
        } else if (penY <= penZ) {
            nyBoxToSphere = relY >= 0.0 ? 1.0 : -1.0;
            pen = penY + radius;
        } else {
            nzBoxToSphere = relZ >= 0.0 ? 1.0 : -1.0;
            pen = penZ + radius;
        }
    }

    out.entityA = idA;
    out.entityB = idB;
    out.isTrigger = a.isTrigger || b.isTrigger;
    out.penetration = pen;
    if (aIsSphere) {
        out.normal = {-nxBoxToSphere, -nyBoxToSphere, -nzBoxToSphere};
    } else {
        out.normal = {nxBoxToSphere, nyBoxToSphere, nzBoxToSphere};
    }
    out.point = {cBox.x + clampedX, cBox.y + clampedY, cBox.z + clampedZ};
    return true;
}

[[nodiscard]] bool RaycastShape2D(
    PhysicsVec2 origin,
    PhysicsVec2 dir,
    double maxDist,
    PhysicsVec2 center,
    PhysicsVec2 halfExtents,
    double radius,
    bool isCircle,
    PhysicsRaycastHit2D& outHit) noexcept {
    if (isCircle) {
        const double ocX = origin.x - center.x;
        const double ocY = origin.y - center.y;
        const double b = ocX * dir.x + ocY * dir.y;
        const double c = ocX * ocX + ocY * ocY - radius * radius;
        const double disc = b * b - c;
        if (disc < 0.0) return false;
        const double sqrtDisc = std::sqrt(disc);
        double t = -b - sqrtDisc;
        if (t < 0.0) {
            if (-b + sqrtDisc < 0.0) return false;
            t = 0.0;
        }
        if (t > maxDist) return false;
        outHit.distance = t;
        outHit.point = {origin.x + dir.x * t, origin.y + dir.y * t};
        const double nx = outHit.point.x - center.x;
        const double ny = outHit.point.y - center.y;
        const double nLen = std::sqrt(nx * nx + ny * ny);
        outHit.normal = nLen > kEpsilon ? PhysicsVec2{nx / nLen, ny / nLen} : PhysicsVec2{-dir.x, -dir.y};
        return true;
    }

    double tMin = 0.0;
    double tMax = maxDist;
    int hitAxis = -1;
    double hitSign = 0.0;

    const double oArr[2] = {origin.x, origin.y};
    const double dArr[2] = {dir.x, dir.y};
    const double cArr[2] = {center.x, center.y};
    const double hArr[2] = {std::max(0.0, halfExtents.x), std::max(0.0, halfExtents.y)};

    for (int axis = 0; axis < 2; ++axis) {
        const double bMin = cArr[axis] - hArr[axis];
        const double bMax = cArr[axis] + hArr[axis];
        if (std::fabs(dArr[axis]) < kEpsilon) {
            if (oArr[axis] < bMin || oArr[axis] > bMax) return false;
        } else {
            const double invD = 1.0 / dArr[axis];
            double t1 = (bMin - oArr[axis]) * invD;
            double t2 = (bMax - oArr[axis]) * invD;
            double sign = -1.0;
            if (t1 > t2) {
                std::swap(t1, t2);
                sign = 1.0;
            }
            if (t1 > tMin) {
                tMin = t1;
                hitAxis = axis;
                hitSign = sign;
            }
            if (t2 < tMax) tMax = t2;
            if (tMin > tMax) return false;
        }
    }

    if (tMin < 0.0 || tMin > maxDist) return false;
    outHit.distance = tMin;
    outHit.point = {origin.x + dir.x * tMin, origin.y + dir.y * tMin};
    if (hitAxis == 0) {
        outHit.normal = {hitSign, 0.0};
    } else if (hitAxis == 1) {
        outHit.normal = {0.0, hitSign};
    } else {
        outHit.normal = {-dir.x, -dir.y};
    }
    return true;
}

[[nodiscard]] bool RaycastShape3D(
    PhysicsVec3 origin,
    PhysicsVec3 dir,
    double maxDist,
    PhysicsVec3 center,
    PhysicsVec3 halfExtents,
    double radius,
    bool isSphere,
    PhysicsRaycastHit3D& outHit,
    int shapeKind = 0) noexcept {
    const int effShape = (shapeKind != 0) ? shapeKind : (isSphere ? 1 : 0);
    if (effShape == 2) {
        const double capR = std::max(0.01, std::max(halfExtents.x, halfExtents.z));
        const double halfCyl = std::max(0.0, halfExtents.y - capR);
        bool bestValid = false;
        PhysicsRaycastHit3D best{};
        best.distance = maxDist + 1.0;

        PhysicsRaycastHit3D tmp{};
        if (RaycastShape3D(origin, dir, maxDist, {center.x, center.y + halfCyl, center.z}, halfExtents, capR, true, tmp, 1) &&
            tmp.distance < best.distance) {
            best = tmp;
            bestValid = true;
        }
        if (RaycastShape3D(origin, dir, maxDist, {center.x, center.y - halfCyl, center.z}, halfExtents, capR, true, tmp, 1) &&
            tmp.distance < best.distance) {
            best = tmp;
            bestValid = true;
        }
        if (halfCyl > kEpsilon) {
            const double ocX = origin.x - center.x;
            const double ocZ = origin.z - center.z;
            const double aC = dir.x * dir.x + dir.z * dir.z;
            const double bC = ocX * dir.x + ocZ * dir.z;
            const double cC = ocX * ocX + ocZ * ocZ - capR * capR;
            if (cC <= 0.0 && origin.y >= center.y - halfCyl && origin.y <= center.y + halfCyl) {
                outHit.distance = 0.0;
                outHit.point = origin;
                outHit.normal = {-dir.x, -dir.y, -dir.z};
                return true;
            }
            if (aC > kEpsilon) {
                const double disc = bC * bC - aC * cC;
                if (disc >= 0.0) {
                    const double tCyl = (-bC - std::sqrt(disc)) / aC;
                    if (tCyl >= 0.0 && tCyl <= maxDist && tCyl < best.distance) {
                        const double hitY = origin.y + dir.y * tCyl;
                        if (hitY >= center.y - halfCyl && hitY <= center.y + halfCyl) {
                            best.distance = tCyl;
                            best.point = {origin.x + dir.x * tCyl, hitY, origin.z + dir.z * tCyl};
                            const double nx = best.point.x - center.x;
                            const double nz = best.point.z - center.z;
                            const double nl = std::sqrt(nx * nx + nz * nz);
                            best.normal = (nl > kEpsilon) ? PhysicsVec3{nx / nl, 0.0, nz / nl} : PhysicsVec3{-dir.x, 0.0, -dir.z};
                            bestValid = true;
                        }
                    }
                }
            }
        }
        if (bestValid) {
            outHit = best;
            return true;
        }
        return false;
    }
    if (effShape == 1) {
        const double effR = (radius > 0.0) ? radius : std::max({halfExtents.x, halfExtents.y, halfExtents.z});
        const double ocX = origin.x - center.x;
        const double ocY = origin.y - center.y;
        const double ocZ = origin.z - center.z;
        const double b = ocX * dir.x + ocY * dir.y + ocZ * dir.z;
        const double c = ocX * ocX + ocY * ocY + ocZ * ocZ - effR * effR;
        const double disc = b * b - c;
        if (disc < 0.0) return false;
        const double sqrtDisc = std::sqrt(disc);
        double t = -b - sqrtDisc;
        if (t < 0.0) {
            if (-b + sqrtDisc < 0.0) return false;
            t = 0.0;
        }
        if (t > maxDist) return false;
        outHit.distance = t;
        outHit.point = {origin.x + dir.x * t, origin.y + dir.y * t, origin.z + dir.z * t};
        const double nx = outHit.point.x - center.x;
        const double ny = outHit.point.y - center.y;
        const double nz = outHit.point.z - center.z;
        const double nLen = std::sqrt(nx * nx + ny * ny + nz * nz);
        outHit.normal = nLen > kEpsilon
            ? PhysicsVec3{nx / nLen, ny / nLen, nz / nLen}
            : PhysicsVec3{-dir.x, -dir.y, -dir.z};
        return true;
    }

    double tMin = 0.0;
    double tMax = maxDist;
    int hitAxis = -1;
    double hitSign = 0.0;

    const double oArr[3] = {origin.x, origin.y, origin.z};
    const double dArr[3] = {dir.x, dir.y, dir.z};
    const double cArr[3] = {center.x, center.y, center.z};
    const double hArr[3] = {
        std::max(0.0, halfExtents.x),
        std::max(0.0, halfExtents.y),
        std::max(0.0, halfExtents.z)};

    for (int axis = 0; axis < 3; ++axis) {
        const double bMin = cArr[axis] - hArr[axis];
        const double bMax = cArr[axis] + hArr[axis];
        if (std::fabs(dArr[axis]) < kEpsilon) {
            if (oArr[axis] < bMin || oArr[axis] > bMax) return false;
        } else {
            const double invD = 1.0 / dArr[axis];
            double t1 = (bMin - oArr[axis]) * invD;
            double t2 = (bMax - oArr[axis]) * invD;
            double sign = -1.0;
            if (t1 > t2) {
                std::swap(t1, t2);
                sign = 1.0;
            }
            if (t1 > tMin) {
                tMin = t1;
                hitAxis = axis;
                hitSign = sign;
            }
            if (t2 < tMax) tMax = t2;
            if (tMin > tMax) return false;
        }
    }

    if (tMin < 0.0 || tMin > maxDist) return false;
    outHit.distance = tMin;
    outHit.point = {origin.x + dir.x * tMin, origin.y + dir.y * tMin, origin.z + dir.z * tMin};
    if (hitAxis == 0) {
        outHit.normal = {hitSign, 0.0, 0.0};
    } else if (hitAxis == 1) {
        outHit.normal = {0.0, hitSign, 0.0};
    } else if (hitAxis == 2) {
        outHit.normal = {0.0, 0.0, hitSign};
    } else {
        outHit.normal = {-dir.x, -dir.y, -dir.z};
    }
    return true;
}

} // namespace

void DeterministicPhysicsWorld::Clear() noexcept {
    bodies2D_.clear();
    bodies3D_.clear();
    tilemapStrips2D_.clear();
    contacts2D_.clear();
    contacts3D_.clear();
    stepCount_ = 0u;
    if (externalBackend2D_) externalBackend2D_->Clear();
    if (externalBackend3D_) externalBackend3D_->Clear();
}

void DeterministicPhysicsWorld::SetBackend2D(PhysicsBackend2DKind kind) {
    if (backend2DKind_ == kind && (kind == PhysicsBackend2DKind::Deterministic || externalBackend2D_ != nullptr)) {
        return;
    }
    backend2DKind_ = kind;
    if (kind == PhysicsBackend2DKind::Box2D) {
        externalBackend2D_ = CreateBox2DBackend2D();
        externalBackend2D_->SetGravity(gravity2D_);
        externalBackend2D_->SetSolverIterations(solverIterations_);
        for (const auto& [eid, spec] : bodies2D_) {
            externalBackend2D_->SetBody(eid, spec);
        }
        for (const auto& [tid, strips] : tilemapStrips2D_) {
            externalBackend2D_->SetTilemapStrips(tid, strips);
        }
    } else {
        externalBackend2D_.reset();
    }
}

std::string_view DeterministicPhysicsWorld::Backend2DName() const noexcept {
    return externalBackend2D_ ? externalBackend2D_->BackendName() : std::string_view{"AeroDeterministic2D"};
}

void DeterministicPhysicsWorld::SetBackend3D(PhysicsBackend3DKind kind) {
    if (backend3DKind_ == kind && (kind == PhysicsBackend3DKind::Deterministic || externalBackend3D_ != nullptr)) {
        return;
    }
    backend3DKind_ = kind;
    if (kind == PhysicsBackend3DKind::Jolt) {
        externalBackend3D_ = CreateJoltBackend3D();
        externalBackend3D_->SetGravity(gravity3D_);
        externalBackend3D_->SetSolverIterations(solverIterations_);
        for (const auto& [eid, spec] : bodies3D_) {
            externalBackend3D_->SetBody(eid, spec);
        }
    } else {
        externalBackend3D_.reset();
    }
}

std::string_view DeterministicPhysicsWorld::Backend3DName() const noexcept {
    return externalBackend3D_ ? externalBackend3D_->BackendName() : std::string_view{"AeroDeterministic3D"};
}

void DeterministicPhysicsWorld::SetGravity2D(PhysicsVec2 g) noexcept {
    gravity2D_ = g;
    if (externalBackend2D_) externalBackend2D_->SetGravity(g);
}

void DeterministicPhysicsWorld::SetGravity3D(PhysicsVec3 g) noexcept {
    gravity3D_ = g;
    if (externalBackend3D_) externalBackend3D_->SetGravity(g);
}

void DeterministicPhysicsWorld::SetSolverIterations(std::uint32_t iterations) noexcept {
    solverIterations_ = iterations == 0u ? 1u : iterations;
    if (externalBackend2D_) externalBackend2D_->SetSolverIterations(solverIterations_);
    if (externalBackend3D_) externalBackend3D_->SetSolverIterations(solverIterations_);
}

void DeterministicPhysicsWorld::SetBody2D(std::uint64_t entityId, const RigidBodySpec2D& spec) {
    if (entityId == 0u) return;
    RigidBodySpec2D clean = spec;
    clean.mass = clean.mass > 0.0 ? clean.mass : 1.0;
    clean.restitution = ClampDouble(clean.restitution, 0.0, 1.0);
    clean.friction = std::max(0.0, clean.friction);
    clean.linearDamping = std::max(0.0, clean.linearDamping);
    bodies2D_[entityId] = clean;
    if (externalBackend2D_) externalBackend2D_->SetBody(entityId, clean);
}

bool DeterministicPhysicsWorld::RemoveBody2D(std::uint64_t entityId) {
    if (externalBackend2D_) (void)externalBackend2D_->RemoveBody(entityId);
    return bodies2D_.erase(entityId) > 0u;
}

RigidBodySpec2D* DeterministicPhysicsWorld::FindBody2D(std::uint64_t entityId) noexcept {
    const auto it = bodies2D_.find(entityId);
    return it != bodies2D_.end() ? &it->second : nullptr;
}

const RigidBodySpec2D* DeterministicPhysicsWorld::FindBody2D(std::uint64_t entityId) const noexcept {
    const auto it = bodies2D_.find(entityId);
    return it != bodies2D_.end() ? &it->second : nullptr;
}

bool DeterministicPhysicsWorld::SetBody2DPosition(std::uint64_t entityId, PhysicsVec2 pos) noexcept {
    auto* b = FindBody2D(entityId);
    if (!b) return false;
    b->position = {CanonicalDouble(pos.x), CanonicalDouble(pos.y)};
    if (externalBackend2D_) (void)externalBackend2D_->SetBodyPosition(entityId, b->position);
    return true;
}

bool DeterministicPhysicsWorld::SetBody2DVelocity(std::uint64_t entityId, PhysicsVec2 vel) noexcept {
    auto* b = FindBody2D(entityId);
    if (!b) return false;
    if (b->bodyType == RigidBodyType::Static) return false;
    b->velocity = {CanonicalDouble(vel.x), CanonicalDouble(vel.y)};
    if (externalBackend2D_) (void)externalBackend2D_->SetBodyVelocity(entityId, b->velocity);
    return true;
}

PhysicsVec2 DeterministicPhysicsWorld::GetBody2DVelocity(std::uint64_t entityId) const noexcept {
    if (externalBackend2D_) return externalBackend2D_->GetBodyVelocity(entityId);
    const auto* b = FindBody2D(entityId);
    return b ? b->velocity : PhysicsVec2{};
}

bool DeterministicPhysicsWorld::AddForce2D(std::uint64_t entityId, PhysicsVec2 force) noexcept {
    auto* b = FindBody2D(entityId);
    if (!b || b->bodyType != RigidBodyType::Dynamic) return false;
    const PhysicsVec2 cleanF{CanonicalDouble(force.x), CanonicalDouble(force.y)};
    if (externalBackend2D_) return externalBackend2D_->AddForce(entityId, cleanF);
    b->accumulatedForce.x += cleanF.x;
    b->accumulatedForce.y += cleanF.y;
    return true;
}

bool DeterministicPhysicsWorld::AddImpulse2D(std::uint64_t entityId, PhysicsVec2 impulse) noexcept {
    auto* b = FindBody2D(entityId);
    if (!b || b->bodyType != RigidBodyType::Dynamic) return false;
    const PhysicsVec2 cleanI{CanonicalDouble(impulse.x), CanonicalDouble(impulse.y)};
    if (externalBackend2D_) {
        const bool ok = externalBackend2D_->AddImpulse(entityId, cleanI);
        if (ok) b->velocity = externalBackend2D_->GetBodyVelocity(entityId);
        return ok;
    }
    b->accumulatedImpulse.x += cleanI.x;
    b->accumulatedImpulse.y += cleanI.y;
    return true;
}

bool DeterministicPhysicsWorld::SetBody2DActive(std::uint64_t entityId, bool active) noexcept {
    auto* b = FindBody2D(entityId);
    if (!b) return false;
    b->active = active;
    if (externalBackend2D_) (void)externalBackend2D_->SetBodyActive(entityId, active);
    return true;
}

void DeterministicPhysicsWorld::SetTilemapStrips2D(
    std::uint64_t tilemapEntityId,
    const std::vector<TileColliderStrip2D>& strips) {
    RemoveTilemapStrips2D(tilemapEntityId);
    if (strips.empty()) return;
    tilemapStrips2D_[tilemapEntityId] = strips;
    if (externalBackend2D_) {
        externalBackend2D_->SetTilemapStrips(tilemapEntityId, strips);
    }
}

void DeterministicPhysicsWorld::RemoveTilemapStrips2D(std::uint64_t tilemapEntityId) {
    tilemapStrips2D_.erase(tilemapEntityId);
    if (externalBackend2D_) {
        externalBackend2D_->RemoveTilemapStrips(tilemapEntityId);
    }
}

CharacterSlideResult2D DeterministicPhysicsWorld::MoveAndSlide2D(
    std::uint64_t entityId,
    PhysicsVec2 velocity,
    double dt,
    bool wasOnFloor,
    const CharacterSlideSettings2D& settings) {
    CharacterSlideResult2D res{};
    auto* selfBody = FindBody2D(entityId);
    RigidBodySpec2D charSpec{};
    if (selfBody) {
        charSpec = *selfBody;
    } else {
        charSpec.bodyType = RigidBodyType::Kinematic;
        charSpec.halfExtents = {0.4, 0.5};
    }

    if (externalBackend2D_) {
        res = externalBackend2D_->MoveAndSlideCharacter(entityId, charSpec, velocity, dt, wasOnFloor, settings);
        if (selfBody) {
            selfBody->position = {res.posX, res.posY};
            selfBody->velocity = {res.velX, res.velY};
        }
        return res;
    }

    // Deterministic swept AABB / slope / one-way platform slide solver
    res.posX = charSpec.position.x;
    res.posY = charSpec.position.y;
    res.velX = velocity.x;
    res.velY = velocity.y;
    if (!std::isfinite(dt) || dt <= 0.0) return res;

    const double maxSlopeCos = std::cos(settings.maxSlopeAngleDeg * (3.14159265358979323846 / 180.0));
    const double skin = std::max(0.001, settings.skinWidth);
    const double charHx = charSpec.isCircle ? std::max(0.05, charSpec.radius) : std::max(0.05, charSpec.halfExtents.x);
    const double charHy = charSpec.isCircle ? std::max(0.05, charSpec.radius) : std::max(0.05, charSpec.halfExtents.y);

    struct StaticObstacle {
        std::uint64_t entityId = 0u;
        double cx = 0.0;
        double cy = 0.0;
        double hx = 0.5;
        double hy = 0.5;
        double radius = 0.0;
        bool isCircle = false;
        bool oneWay = false;
    };
    std::vector<StaticObstacle> obstacles;
    obstacles.reserve(bodies2D_.size() + 16u);
    for (const auto& [oid, ob] : bodies2D_) {
        if (oid == entityId || !ob.active || ob.isTrigger) continue;
        if (!LayersMatch(charSpec.layer, charSpec.mask, ob.layer, ob.mask)) continue;
        StaticObstacle so{};
        so.entityId = oid;
        so.cx = ob.position.x + ob.offset.x;
        so.cy = ob.position.y + ob.offset.y;
        so.hx = std::max(0.0, ob.halfExtents.x);
        so.hy = std::max(0.0, ob.halfExtents.y);
        so.radius = std::max(0.0, ob.radius);
        so.isCircle = ob.isCircle;
        so.oneWay = ob.oneWayPlatform;
        obstacles.push_back(so);
    }
    for (const auto& [tid, strips] : tilemapStrips2D_) {
        for (const auto& st : strips) {
            if (!LayersMatch(charSpec.layer, charSpec.mask, st.layer, st.mask)) continue;
            StaticObstacle so{};
            so.entityId = st.ownerEntityId != 0u ? st.ownerEntityId : tid;
            so.cx = 0.5 * (st.minX + st.maxX);
            so.cy = 0.5 * (st.minY + st.maxY);
            so.hx = 0.5 * (st.maxX - st.minX);
            so.hy = 0.5 * (st.maxY - st.minY);
            so.oneWay = st.oneWay;
            obstacles.push_back(so);
        }
    }

    auto sweepAgainstObstacles = [&](PhysicsVec2 startPos, PhysicsVec2 delta, double& outFrac, PhysicsVec2& outNormal, std::uint64_t& outEnt) -> bool {
        const double dLen = std::sqrt(delta.x * delta.x + delta.y * delta.y);
        if (dLen <= 1e-9) return false;
        const PhysicsVec2 dir{delta.x / dLen, delta.y / dLen};
        const PhysicsVec2 startCenter{startPos.x + charSpec.offset.x, startPos.y + charSpec.offset.y};
        const double startBottom = startCenter.y - charHy;

        bool anyHit = false;
        double bestDist = dLen + 1.0;
        for (const auto& ob : obstacles) {
            if (settings.oneWayCollision && ob.oneWay) {
                const double platTop = ob.cy + (ob.isCircle ? ob.radius : ob.hy);
                if (delta.y > 1e-6 || startBottom < platTop - 0.08) {
                    continue;
                }
            }
            PhysicsRaycastHit2D hit{};
            // Minkowski sum expansion of obstacle by shrunk character extents
            const PhysicsVec2 expandedHalf{
                (ob.isCircle ? ob.radius : ob.hx) + std::max(0.005, charHx - skin),
                (ob.isCircle ? ob.radius : ob.hy) + std::max(0.005, charHy - skin)};
            const double sumR = ob.isCircle && charSpec.isCircle
                ? (ob.radius + std::max(0.005, charSpec.radius - skin))
                : 0.0;
            const bool useCircleMinkowski = ob.isCircle && charSpec.isCircle;
            if (RaycastShape2D(startCenter, dir, dLen, {ob.cx, ob.cy}, expandedHalf, sumR, useCircleMinkowski, hit)) {
                if (settings.oneWayCollision && ob.oneWay && hit.normal.y < 0.7) {
                    continue;
                }
                if (hit.distance < bestDist) {
                    bestDist = hit.distance;
                    outFrac = hit.distance / dLen;
                    outNormal = hit.normal;
                    outEnt = ob.entityId;
                    anyHit = true;
                }
            }
        }
        return anyHit;
    };

    PhysicsVec2 curPos = charSpec.position;
    PhysicsVec2 rem{velocity.x * dt, velocity.y * dt};
    const int maxSlides = std::clamp(settings.maxSlides, 1, 8);
    for (int s = 0; s < maxSlides; ++s) {
        const double moveLen = std::sqrt(rem.x * rem.x + rem.y * rem.y);
        if (moveLen <= 1e-7) break;

        double frac = 1.0;
        PhysicsVec2 n{0.0, 1.0};
        std::uint64_t hitEnt = 0u;
        if (!sweepAgainstObstacles(curPos, rem, frac, n, hitEnt)) {
            curPos.x = CanonicalDouble(curPos.x + rem.x);
            curPos.y = CanonicalDouble(curPos.y + rem.y);
            break;
        }

        const double safeDist = std::max(0.0, frac * moveLen - skin);
        const double dx = rem.x / moveLen;
        const double dy = rem.y / moveLen;
        curPos.x = CanonicalDouble(curPos.x + dx * safeDist);
        curPos.y = CanonicalDouble(curPos.y + dy * safeDist);

        const double leftover = std::max(0.0, moveLen - safeDist);
        rem.x = dx * leftover;
        rem.y = dy * leftover;

        if (n.y >= maxSlopeCos) {
            res.isOnFloor = true;
            res.floorNormalX = n.x;
            res.floorNormalY = n.y;
            res.floorEntity = hitEnt;
            if (res.velY < 0.0) res.velY = 0.0;
        } else if (n.y <= -maxSlopeCos) {
            res.isOnCeiling = true;
            if (res.velY > 0.0) res.velY = 0.0;
        } else {
            res.isOnWall = true;
            res.wallNormalX = n.x;
            res.wallNormalY = n.y;
            res.wallEntity = hitEnt;
        }

        if (n.y >= maxSlopeCos && std::fabs(velocity.x) > 1e-5) {
            const double tx = n.y;
            const double ty = -n.x;
            const double signX = rem.x >= 0.0 ? 1.0 : -1.0;
            const double mag = std::fabs(rem.x);
            rem.x = tx * signX * mag;
            rem.y = ty * signX * mag;
        } else {
            const double dotRem = rem.x * n.x + rem.y * n.y;
            if (dotRem < 0.0) {
                rem.x -= dotRem * n.x;
                rem.y -= dotRem * n.y;
            }
            const double dotVel = res.velX * n.x + res.velY * n.y;
            if (dotVel < 0.0) {
                res.velX = CanonicalDouble(res.velX - dotVel * n.x);
                res.velY = CanonicalDouble(res.velY - dotVel * n.y);
            }
        }
    }

    if (!res.isOnFloor && wasOnFloor && velocity.y <= 0.05 && settings.floorSnapLength > 0.0) {
        double snapFrac = 1.0;
        PhysicsVec2 snapN{0.0, 1.0};
        std::uint64_t snapEnt = 0u;
        if (sweepAgainstObstacles(curPos, {0.0, -settings.floorSnapLength}, snapFrac, snapN, snapEnt) &&
            snapN.y >= maxSlopeCos) {
            const double snapDist = std::max(0.0, snapFrac * settings.floorSnapLength - skin);
            curPos.y = CanonicalDouble(curPos.y - snapDist);
            res.isOnFloor = true;
            res.floorNormalX = snapN.x;
            res.floorNormalY = snapN.y;
            res.floorEntity = snapEnt;
            if (res.velY < 0.0) res.velY = 0.0;
        }
    }

    res.posX = curPos.x;
    res.posY = curPos.y;
    if (selfBody) {
        selfBody->position = curPos;
        selfBody->velocity = {res.velX, res.velY};
    }
    return res;
}

CharacterSlideResult3D DeterministicPhysicsWorld::MoveAndSlide3D(
    std::uint64_t entityId,
    PhysicsVec3 velocity,
    double dt,
    bool wasOnFloor,
    const CharacterSlideSettings3D& settings) {
    CharacterSlideResult3D res{};
    auto* selfBody = FindBody3D(entityId);
    RigidBodySpec3D charSpec{};
    if (selfBody) {
        charSpec = *selfBody;
    } else {
        charSpec.bodyType = RigidBodyType::Kinematic;
        charSpec.halfExtents = {settings.radius, 0.5 * settings.height, settings.radius};
    }

    if (externalBackend3D_) {
        res = externalBackend3D_->MoveAndSlideCharacter3D(entityId, charSpec, velocity, dt, wasOnFloor, settings);
        if (selfBody) {
            selfBody->position = {res.posX, res.posY, res.posZ};
            selfBody->velocity = {res.velX, res.velY, res.velZ};
        }
        return res;
    }

    res.posX = charSpec.position.x;
    res.posY = charSpec.position.y;
    res.posZ = charSpec.position.z;
    res.velX = velocity.x;
    res.velY = velocity.y;
    res.velZ = velocity.z;
    if (!std::isfinite(dt) || dt <= 0.0) return res;

    const double skin = std::max(0.002, settings.skinWidth);
    const double maxSlopeCos = std::cos(settings.maxSlopeAngleDeg * (3.14159265358979323846 / 180.0));
    const double charR = std::max(0.05, settings.radius - skin);
    const double charHy = std::max(0.05, 0.5 * settings.height - skin);

    auto sweepObstacles3D = [&](PhysicsVec3 startPos, PhysicsVec3 delta, double& outFrac, PhysicsVec3& outNormal, std::uint64_t& outEnt) -> bool {
        const double dLen = std::sqrt(delta.x * delta.x + delta.y * delta.y + delta.z * delta.z);
        if (dLen <= 1e-9) return false;
        const PhysicsVec3 dir{delta.x / dLen, delta.y / dLen, delta.z / dLen};
        const PhysicsVec3 startCenter{
            startPos.x + charSpec.offset.x,
            startPos.y + charSpec.offset.y,
            startPos.z + charSpec.offset.z};

        bool anyHit = false;
        double bestDist = dLen + 1.0;
        for (const auto& [oid, ob] : bodies3D_) {
            if (oid == entityId || !ob.active || ob.isTrigger) continue;
            if (!LayersMatch(charSpec.layer, charSpec.mask, ob.layer, ob.mask)) continue;
            PhysicsRaycastHit3D hit{};
            const PhysicsVec3 obCenter = BodyCenter3D(ob);
            const PhysicsVec3 expHalf{
                (ob.isSphere ? ob.radius : ob.halfExtents.x) + charR,
                (ob.isSphere ? ob.radius : ob.halfExtents.y) + charHy,
                (ob.isSphere ? ob.radius : ob.halfExtents.z) + charR};
            if (RaycastShape3D(startCenter, dir, dLen, obCenter, expHalf, 0.0, false, hit)) {
                const double dotMove = delta.x * hit.normal.x + delta.y * hit.normal.y + delta.z * hit.normal.z;
                if (dotMove >= -1e-6) continue;
                if (hit.distance < bestDist) {
                    bestDist = hit.distance;
                    outFrac = hit.distance / dLen;
                    outNormal = hit.normal;
                    outEnt = oid;
                    anyHit = true;
                }
            }
        }
        return anyHit;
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
        if (!sweepObstacles3D(curPos, rem, frac, n, hitEnt)) {
            curPos.x = CanonicalDouble(curPos.x + rem.x);
            curPos.y = CanonicalDouble(curPos.y + rem.y);
            curPos.z = CanonicalDouble(curPos.z + rem.z);
            break;
        }

        const double safeDist = std::max(0.0, frac * moveLen - skin);
        const double invLen = 1.0 / moveLen;
        curPos.x = CanonicalDouble(curPos.x + rem.x * invLen * safeDist);
        curPos.y = CanonicalDouble(curPos.y + rem.y * invLen * safeDist);
        curPos.z = CanonicalDouble(curPos.z + rem.z * invLen * safeDist);

        const double leftover = std::max(0.0, moveLen - safeDist);
        rem.x = rem.x * invLen * leftover;
        rem.y = rem.y * invLen * leftover;
        rem.z = rem.z * invLen * leftover;

        const double horizLeft = std::sqrt(rem.x * rem.x + rem.z * rem.z);
        if (n.y < maxSlopeCos && n.y > -0.35 && (wasOnFloor || res.isOnFloor) &&
            settings.stepHeight > 0.01 && horizLeft > 1e-5) {
            double upFrac = 1.0, fwdFrac = 1.0, dnFrac = 1.0;
            PhysicsVec3 tmpN{};
            std::uint64_t tmpEnt = 0u;
            double actualUp = settings.stepHeight;
            if (sweepObstacles3D(curPos, {0.0, settings.stepHeight, 0.0}, upFrac, tmpN, tmpEnt)) {
                actualUp = std::max(0.0, upFrac * settings.stepHeight - skin);
            }
            if (actualUp > 0.02) {
                const PhysicsVec3 upPos{curPos.x, curPos.y + actualUp, curPos.z};
                const PhysicsVec3 hMove{rem.x, 0.0, rem.z};
                double hAdvance = 1.0;
                if (sweepObstacles3D(upPos, hMove, fwdFrac, tmpN, tmpEnt)) {
                    hAdvance = std::max(0.0, (fwdFrac * horizLeft - skin) / horizLeft);
                }
                if (hAdvance > 0.05) {
                    const PhysicsVec3 fwdPos{upPos.x + hMove.x * hAdvance, upPos.y, upPos.z + hMove.z * hAdvance};
                    const double downProbe = actualUp + skin * 2.0;
                    PhysicsVec3 dnNormal{0.0, 1.0, 0.0};
                    std::uint64_t dnEnt = 0u;
                    if (sweepObstacles3D(fwdPos, {0.0, -downProbe, 0.0}, dnFrac, dnNormal, dnEnt) &&
                        dnNormal.y >= maxSlopeCos) {
                        const double dropDist = std::max(0.0, dnFrac * downProbe - skin);
                        const double landY = fwdPos.y - dropDist;
                        if (landY > curPos.y + 0.005 && landY <= curPos.y + settings.stepHeight + 0.03) {
                            curPos = {CanonicalDouble(fwdPos.x), CanonicalDouble(landY), CanonicalDouble(fwdPos.z)};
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

        if (n.y >= maxSlopeCos) {
            res.isOnFloor = true;
            res.floorNormalX = n.x; res.floorNormalY = n.y; res.floorNormalZ = n.z;
            res.floorEntity = hitEnt;
            if (res.velY < 0.0) res.velY = 0.0;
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
                res.velX = CanonicalDouble(res.velX - dotVel * slideN.x);
                res.velY = CanonicalDouble(res.velY - dotVel * slideN.y);
                res.velZ = CanonicalDouble(res.velZ - dotVel * slideN.z);
            }
        }
    }

    if (!res.isOnFloor && wasOnFloor && velocity.y <= 0.05 && settings.floorSnapLength > 0.0) {
        double snapFrac = 1.0;
        PhysicsVec3 snapN{0.0, 1.0, 0.0};
        std::uint64_t snapEnt = 0u;
        if (sweepObstacles3D(curPos, {0.0, -settings.floorSnapLength, 0.0}, snapFrac, snapN, snapEnt) &&
            snapN.y >= maxSlopeCos) {
            const double snapDist = std::max(0.0, snapFrac * settings.floorSnapLength - skin);
            curPos.y = CanonicalDouble(curPos.y - snapDist);
            res.isOnFloor = true;
            res.floorNormalX = snapN.x; res.floorNormalY = snapN.y; res.floorNormalZ = snapN.z;
            res.floorEntity = snapEnt;
            if (res.velY < 0.0) res.velY = 0.0;
        }
    }

    res.posX = curPos.x;
    res.posY = curPos.y;
    res.posZ = curPos.z;
    if (selfBody) {
        selfBody->position = curPos;
        selfBody->velocity = {res.velX, res.velY, res.velZ};
    }
    return res;
}

void DeterministicPhysicsWorld::SetBody3D(std::uint64_t entityId, const RigidBodySpec3D& spec) {
    if (entityId == 0u) return;
    RigidBodySpec3D clean = spec;
    clean.mass = clean.mass > 0.0 ? clean.mass : 1.0;
    clean.linearDamping = std::max(0.0, clean.linearDamping);
    clean.friction = std::max(0.0, clean.friction);
    clean.restitution = ClampDouble(clean.restitution, 0.0, 1.0);
    if (clean.shapeKind == 1) {
        clean.isSphere = true;
        if (clean.radius <= 0.0) clean.radius = std::max({clean.halfExtents.x, clean.halfExtents.y, clean.halfExtents.z});
    } else if (clean.isSphere && clean.shapeKind == 0) {
        clean.shapeKind = 1;
    } else if (clean.shapeKind == 2) {
        clean.isSphere = false;
        clean.radius = std::max(0.01, std::max(clean.halfExtents.x, clean.halfExtents.z));
    }
    clean.friction = std::max(0.0, clean.friction);
    clean.linearDamping = std::max(0.0, clean.linearDamping);
    bodies3D_[entityId] = clean;
    if (externalBackend3D_) externalBackend3D_->SetBody(entityId, clean);
}

bool DeterministicPhysicsWorld::RemoveBody3D(std::uint64_t entityId) {
    if (externalBackend3D_) (void)externalBackend3D_->RemoveBody(entityId);
    return bodies3D_.erase(entityId) > 0u;
}

RigidBodySpec3D* DeterministicPhysicsWorld::FindBody3D(std::uint64_t entityId) noexcept {
    const auto it = bodies3D_.find(entityId);
    return it != bodies3D_.end() ? &it->second : nullptr;
}

const RigidBodySpec3D* DeterministicPhysicsWorld::FindBody3D(std::uint64_t entityId) const noexcept {
    const auto it = bodies3D_.find(entityId);
    return it != bodies3D_.end() ? &it->second : nullptr;
}

bool DeterministicPhysicsWorld::SetBody3DPosition(std::uint64_t entityId, PhysicsVec3 pos) noexcept {
    auto* b = FindBody3D(entityId);
    if (!b) return false;
    b->position = {CanonicalDouble(pos.x), CanonicalDouble(pos.y), CanonicalDouble(pos.z)};
    if (externalBackend3D_) (void)externalBackend3D_->SetBodyPosition(entityId, b->position);
    return true;
}

bool DeterministicPhysicsWorld::SetBody3DVelocity(std::uint64_t entityId, PhysicsVec3 vel) noexcept {
    auto* b = FindBody3D(entityId);
    if (!b) return false;
    if (b->bodyType == RigidBodyType::Static) return false;
    b->velocity = {CanonicalDouble(vel.x), CanonicalDouble(vel.y), CanonicalDouble(vel.z)};
    if (externalBackend3D_) (void)externalBackend3D_->SetBodyVelocity(entityId, b->velocity);
    return true;
}

PhysicsVec3 DeterministicPhysicsWorld::GetBody3DVelocity(std::uint64_t entityId) const noexcept {
    if (externalBackend3D_) return externalBackend3D_->GetBodyVelocity(entityId);
    const auto* b = FindBody3D(entityId);
    return b ? b->velocity : PhysicsVec3{};
}

bool DeterministicPhysicsWorld::AddForce3D(std::uint64_t entityId, PhysicsVec3 force) noexcept {
    auto* b = FindBody3D(entityId);
    if (!b || b->bodyType != RigidBodyType::Dynamic) return false;
    const PhysicsVec3 cleanF{CanonicalDouble(force.x), CanonicalDouble(force.y), CanonicalDouble(force.z)};
    if (externalBackend3D_) return externalBackend3D_->AddForce(entityId, cleanF);
    b->accumulatedForce.x += cleanF.x;
    b->accumulatedForce.y += cleanF.y;
    b->accumulatedForce.z += cleanF.z;
    return true;
}

bool DeterministicPhysicsWorld::AddImpulse3D(std::uint64_t entityId, PhysicsVec3 impulse) noexcept {
    auto* b = FindBody3D(entityId);
    if (!b || b->bodyType != RigidBodyType::Dynamic) return false;
    const PhysicsVec3 cleanI{CanonicalDouble(impulse.x), CanonicalDouble(impulse.y), CanonicalDouble(impulse.z)};
    if (externalBackend3D_) {
        const bool ok = externalBackend3D_->AddImpulse(entityId, cleanI);
        if (ok) b->velocity = externalBackend3D_->GetBodyVelocity(entityId);
        return ok;
    }
    b->accumulatedImpulse.x += cleanI.x;
    b->accumulatedImpulse.y += cleanI.y;
    b->accumulatedImpulse.z += cleanI.z;
    return true;
}

bool DeterministicPhysicsWorld::SetBody3DActive(std::uint64_t entityId, bool active) noexcept {
    auto* b = FindBody3D(entityId);
    if (!b) return false;
    b->active = active;
    if (externalBackend3D_) (void)externalBackend3D_->SetBodyActive(entityId, active);
    return true;
}

void DeterministicPhysicsWorld::Step(double dt) {
    if (!std::isfinite(dt) || dt <= 0.0) return;
    Step2D(dt);
    Step3D(dt);
    ++stepCount_;
}

void DeterministicPhysicsWorld::Step2D(double dt) {
    if (!std::isfinite(dt) || dt <= 0.0) return;
    if (externalBackend2D_) {
        std::vector<std::pair<std::uint64_t, RigidBodySpec2D>> synced;
        externalBackend2D_->Step(dt, synced, contacts2D_);
        for (const auto& [eid, spec] : synced) {
            bodies2D_[eid] = spec;
        }
        return;
    }

    // 1. Integrate forces, impulses, gravity, damping, and positions (deterministic map order)
    for (auto& [id, body] : bodies2D_) {
        if (!body.active) continue;
        if (body.bodyType == RigidBodyType::Dynamic) {
            const double invMass = InvMassOf(body.bodyType, body.mass);
            body.velocity.x += (gravity2D_.x * body.gravityScale + body.accumulatedForce.x * invMass) * dt;
            body.velocity.y += (gravity2D_.y * body.gravityScale + body.accumulatedForce.y * invMass) * dt;
            body.velocity.x += body.accumulatedImpulse.x * invMass;
            body.velocity.y += body.accumulatedImpulse.y * invMass;

            const double damp = ClampDouble(1.0 - body.linearDamping * dt, 0.0, 1.0);
            body.velocity.x = CanonicalDouble(body.velocity.x * damp);
            body.velocity.y = CanonicalDouble(body.velocity.y * damp);

            body.position.x = CanonicalDouble(body.position.x + body.velocity.x * dt);
            body.position.y = CanonicalDouble(body.position.y + body.velocity.y * dt);
        } else if (body.bodyType == RigidBodyType::Kinematic) {
            body.position.x = CanonicalDouble(body.position.x + body.velocity.x * dt);
            body.position.y = CanonicalDouble(body.position.y + body.velocity.y * dt);
        } else {
            body.velocity = {0.0, 0.0};
        }
        body.accumulatedForce = {0.0, 0.0};
        body.accumulatedImpulse = {0.0, 0.0};
    }

    // 2. Deterministic sorted pair collision detection
    contacts2D_.clear();
    std::vector<std::pair<std::uint64_t, RigidBodySpec2D*>> active;
    active.reserve(bodies2D_.size());
    for (auto& [id, body] : bodies2D_) {
        if (body.active) active.emplace_back(id, &body);
    }

    struct ContactPair2D {
        RigidBodySpec2D* a = nullptr;
        RigidBodySpec2D* b = nullptr;
        PhysicsContact2D contact{};
    };
    std::vector<ContactPair2D> solidContacts;

    for (std::size_t i = 0; i < active.size(); ++i) {
        for (std::size_t j = i + 1u; j < active.size(); ++j) {
            RigidBodySpec2D& a = *active[i].second;
            RigidBodySpec2D& b = *active[j].second;
            if (!LayersMatch(a.layer, a.mask, b.layer, b.mask)) continue;
            if (a.bodyType == RigidBodyType::Static && b.bodyType == RigidBodyType::Static &&
                !a.isTrigger && !b.isTrigger) {
                continue;
            }
            PhysicsContact2D contact{};
            if (DetectContact2D(active[i].first, a, active[j].first, b, contact)) {
                contacts2D_.push_back(contact);
                if (!contact.isTrigger) {
                    solidContacts.push_back(ContactPair2D{&a, &b, contact});
                }
            }
        }
    }

    // 3. Iterative Impulse Solver (restitution + Coulomb friction)
    for (std::uint32_t iter = 0; iter < solverIterations_; ++iter) {
        for (const auto& pair : solidContacts) {
            RigidBodySpec2D& a = *pair.a;
            RigidBodySpec2D& b = *pair.b;
            const double invMassA = InvMassOf(a.bodyType, a.mass);
            const double invMassB = InvMassOf(b.bodyType, b.mass);
            const double invMassSum = invMassA + invMassB;
            if (invMassSum <= 0.0) continue;

            const double nx = pair.contact.normal.x;
            const double ny = pair.contact.normal.y;
            const double rvx = b.velocity.x - a.velocity.x;
            const double rvy = b.velocity.y - a.velocity.y;
            const double velAlongNormal = rvx * nx + rvy * ny;
            if (velAlongNormal >= 0.0) continue;

            const double e = ClampDouble(std::max(a.restitution, b.restitution), 0.0, 1.0);
            const double j = -(1.0 + e) * velAlongNormal / invMassSum;

            a.velocity.x = CanonicalDouble(a.velocity.x - nx * j * invMassA);
            a.velocity.y = CanonicalDouble(a.velocity.y - ny * j * invMassA);
            b.velocity.x = CanonicalDouble(b.velocity.x + nx * j * invMassB);
            b.velocity.y = CanonicalDouble(b.velocity.y + ny * j * invMassB);

            // Tangential Coulomb friction
            const double rvx2 = b.velocity.x - a.velocity.x;
            const double rvy2 = b.velocity.y - a.velocity.y;
            const double vn2 = rvx2 * nx + rvy2 * ny;
            double tx = rvx2 - vn2 * nx;
            double ty = rvy2 - vn2 * ny;
            const double tLen = std::sqrt(tx * tx + ty * ty);
            if (tLen > kEpsilon) {
                tx /= tLen;
                ty /= tLen;
                double jt = -(rvx2 * tx + rvy2 * ty) / invMassSum;
                const double mu = std::sqrt(std::max(0.0, a.friction * b.friction));
                const double maxFriction = j * mu;
                jt = ClampDouble(jt, -maxFriction, maxFriction);

                a.velocity.x = CanonicalDouble(a.velocity.x - tx * jt * invMassA);
                a.velocity.y = CanonicalDouble(a.velocity.y - ty * jt * invMassA);
                b.velocity.x = CanonicalDouble(b.velocity.x + tx * jt * invMassB);
                b.velocity.y = CanonicalDouble(b.velocity.y + ty * jt * invMassB);
            }
        }
    }

    // 4. Positional Separation (prevents sinking into static floors & dynamic interpenetration)
    constexpr double kSlop = 1e-4;
    for (const auto& pair : solidContacts) {
        RigidBodySpec2D& a = *pair.a;
        RigidBodySpec2D& b = *pair.b;
        const double invMassA = InvMassOf(a.bodyType, a.mass);
        const double invMassB = InvMassOf(b.bodyType, b.mass);
        const double invMassSum = invMassA + invMassB;
        if (invMassSum <= 0.0) continue;

        const double corrMag = std::max(0.0, pair.contact.penetration - kSlop) / invMassSum;
        if (corrMag <= 0.0) continue;
        a.position.x = CanonicalDouble(a.position.x - pair.contact.normal.x * corrMag * invMassA);
        a.position.y = CanonicalDouble(a.position.y - pair.contact.normal.y * corrMag * invMassA);
        b.position.x = CanonicalDouble(b.position.x + pair.contact.normal.x * corrMag * invMassB);
        b.position.y = CanonicalDouble(b.position.y + pair.contact.normal.y * corrMag * invMassB);
    }
}

void DeterministicPhysicsWorld::Step3D(double dt) {
    if (!std::isfinite(dt) || dt <= 0.0) return;
    if (externalBackend3D_) {
        std::vector<std::pair<std::uint64_t, RigidBodySpec3D>> synced;
        externalBackend3D_->Step(dt, synced, contacts3D_);
        for (const auto& [eid, spec] : synced) {
            bodies3D_[eid] = spec;
        }
        return;
    }

    // 1. Integrate 3D bodies
    for (auto& [id, body] : bodies3D_) {
        if (!body.active) continue;
        if (body.bodyType == RigidBodyType::Dynamic) {
            const double invMass = InvMassOf(body.bodyType, body.mass);
            body.velocity.x += (gravity3D_.x * body.gravityScale + body.accumulatedForce.x * invMass) * dt;
            body.velocity.y += (gravity3D_.y * body.gravityScale + body.accumulatedForce.y * invMass) * dt;
            body.velocity.z += (gravity3D_.z * body.gravityScale + body.accumulatedForce.z * invMass) * dt;
            body.velocity.x += body.accumulatedImpulse.x * invMass;
            body.velocity.y += body.accumulatedImpulse.y * invMass;
            body.velocity.z += body.accumulatedImpulse.z * invMass;

            const double damp = ClampDouble(1.0 - body.linearDamping * dt, 0.0, 1.0);
            body.velocity.x = CanonicalDouble(body.velocity.x * damp);
            body.velocity.y = CanonicalDouble(body.velocity.y * damp);
            body.velocity.z = CanonicalDouble(body.velocity.z * damp);

            body.position.x = CanonicalDouble(body.position.x + body.velocity.x * dt);
            body.position.y = CanonicalDouble(body.position.y + body.velocity.y * dt);
            body.position.z = CanonicalDouble(body.position.z + body.velocity.z * dt);
        } else if (body.bodyType == RigidBodyType::Kinematic) {
            body.position.x = CanonicalDouble(body.position.x + body.velocity.x * dt);
            body.position.y = CanonicalDouble(body.position.y + body.velocity.y * dt);
            body.position.z = CanonicalDouble(body.position.z + body.velocity.z * dt);
        } else {
            body.velocity = {0.0, 0.0, 0.0};
        }
        body.accumulatedForce = {0.0, 0.0, 0.0};
        body.accumulatedImpulse = {0.0, 0.0, 0.0};
    }

    // 2. Deterministic sorted pair collision detection
    contacts3D_.clear();
    std::vector<std::pair<std::uint64_t, RigidBodySpec3D*>> active;
    active.reserve(bodies3D_.size());
    for (auto& [id, body] : bodies3D_) {
        if (body.active) active.emplace_back(id, &body);
    }

    struct ContactPair3D {
        RigidBodySpec3D* a = nullptr;
        RigidBodySpec3D* b = nullptr;
        PhysicsContact3D contact{};
    };
    std::vector<ContactPair3D> solidContacts;

    for (std::size_t i = 0; i < active.size(); ++i) {
        for (std::size_t j = i + 1u; j < active.size(); ++j) {
            RigidBodySpec3D& a = *active[i].second;
            RigidBodySpec3D& b = *active[j].second;
            if (!LayersMatch(a.layer, a.mask, b.layer, b.mask)) continue;
            if (a.bodyType == RigidBodyType::Static && b.bodyType == RigidBodyType::Static &&
                !a.isTrigger && !b.isTrigger) {
                continue;
            }
            PhysicsContact3D contact{};
            if (DetectContact3D(active[i].first, a, active[j].first, b, contact)) {
                contacts3D_.push_back(contact);
                if (!contact.isTrigger) {
                    solidContacts.push_back(ContactPair3D{&a, &b, contact});
                }
            }
        }
    }

    // 3. Iterative Impulse Solver (restitution + Coulomb friction)
    for (std::uint32_t iter = 0; iter < solverIterations_; ++iter) {
        for (const auto& pair : solidContacts) {
            RigidBodySpec3D& a = *pair.a;
            RigidBodySpec3D& b = *pair.b;
            const double invMassA = InvMassOf(a.bodyType, a.mass);
            const double invMassB = InvMassOf(b.bodyType, b.mass);
            const double invMassSum = invMassA + invMassB;
            if (invMassSum <= 0.0) continue;

            const double nx = pair.contact.normal.x;
            const double ny = pair.contact.normal.y;
            const double nz = pair.contact.normal.z;
            const double rvx = b.velocity.x - a.velocity.x;
            const double rvy = b.velocity.y - a.velocity.y;
            const double rvz = b.velocity.z - a.velocity.z;
            const double velAlongNormal = rvx * nx + rvy * ny + rvz * nz;
            if (velAlongNormal >= 0.0) continue;

            const double e = ClampDouble(std::max(a.restitution, b.restitution), 0.0, 1.0);
            const double j = -(1.0 + e) * velAlongNormal / invMassSum;

            a.velocity.x = CanonicalDouble(a.velocity.x - nx * j * invMassA);
            a.velocity.y = CanonicalDouble(a.velocity.y - ny * j * invMassA);
            a.velocity.z = CanonicalDouble(a.velocity.z - nz * j * invMassA);
            b.velocity.x = CanonicalDouble(b.velocity.x + nx * j * invMassB);
            b.velocity.y = CanonicalDouble(b.velocity.y + ny * j * invMassB);
            b.velocity.z = CanonicalDouble(b.velocity.z + nz * j * invMassB);

            const double rvx2 = b.velocity.x - a.velocity.x;
            const double rvy2 = b.velocity.y - a.velocity.y;
            const double rvz2 = b.velocity.z - a.velocity.z;
            const double vn2 = rvx2 * nx + rvy2 * ny + rvz2 * nz;
            double tx = rvx2 - vn2 * nx;
            double ty = rvy2 - vn2 * ny;
            double tz = rvz2 - vn2 * nz;
            const double tLen = std::sqrt(tx * tx + ty * ty + tz * tz);
            if (tLen > kEpsilon) {
                tx /= tLen;
                ty /= tLen;
                tz /= tLen;
                double jt = -(rvx2 * tx + rvy2 * ty + rvz2 * tz) / invMassSum;
                const double mu = std::sqrt(std::max(0.0, a.friction * b.friction));
                const double maxFriction = j * mu;
                jt = ClampDouble(jt, -maxFriction, maxFriction);

                a.velocity.x = CanonicalDouble(a.velocity.x - tx * jt * invMassA);
                a.velocity.y = CanonicalDouble(a.velocity.y - ty * jt * invMassA);
                a.velocity.z = CanonicalDouble(a.velocity.z - tz * jt * invMassA);
                b.velocity.x = CanonicalDouble(b.velocity.x + tx * jt * invMassB);
                b.velocity.y = CanonicalDouble(b.velocity.y + ty * jt * invMassB);
                b.velocity.z = CanonicalDouble(b.velocity.z + tz * jt * invMassB);
            }
        }
    }

    // 4. Positional Separation
    constexpr double kSlop = 1e-4;
    for (const auto& pair : solidContacts) {
        RigidBodySpec3D& a = *pair.a;
        RigidBodySpec3D& b = *pair.b;
        const double invMassA = InvMassOf(a.bodyType, a.mass);
        const double invMassB = InvMassOf(b.bodyType, b.mass);
        const double invMassSum = invMassA + invMassB;
        if (invMassSum <= 0.0) continue;

        const double corrMag = std::max(0.0, pair.contact.penetration - kSlop) / invMassSum;
        if (corrMag <= 0.0) continue;
        a.position.x = CanonicalDouble(a.position.x - pair.contact.normal.x * corrMag * invMassA);
        a.position.y = CanonicalDouble(a.position.y - pair.contact.normal.y * corrMag * invMassA);
        a.position.z = CanonicalDouble(a.position.z - pair.contact.normal.z * corrMag * invMassA);
        b.position.x = CanonicalDouble(b.position.x + pair.contact.normal.x * corrMag * invMassB);
        b.position.y = CanonicalDouble(b.position.y + pair.contact.normal.y * corrMag * invMassB);
        b.position.z = CanonicalDouble(b.position.z + pair.contact.normal.z * corrMag * invMassB);
    }
}

std::vector<PhysicsRaycastHit2D> DeterministicPhysicsWorld::RaycastAll2D(
    PhysicsVec2 origin,
    PhysicsVec2 direction,
    double maxDistance,
    std::uint32_t layerMask,
    const realscript::game::SceneScriptRuntime* sceneFallback) const {
    if (externalBackend2D_ && !sceneFallback) {
        return externalBackend2D_->RaycastAll(origin, direction, maxDistance, layerMask);
    }
    std::vector<PhysicsRaycastHit2D> hits;
    if (!std::isfinite(maxDistance) || maxDistance < 0.0) return hits;
    const double dLen = std::sqrt(direction.x * direction.x + direction.y * direction.y);
    if (dLen <= kEpsilon) return hits;
    const PhysicsVec2 dir{direction.x / dLen, direction.y / dLen};

    std::set<std::uint64_t> seenEntities;
    for (const auto& [entityId, body] : bodies2D_) {
        if (!body.active || (body.layer & layerMask) == 0u) continue;
        PhysicsRaycastHit2D hit{};
        if (RaycastShape2D(origin, dir, maxDistance, BodyCenter2D(body), body.halfExtents, body.radius, body.isCircle, hit)) {
            hit.entity = entityId;
            hits.push_back(hit);
            seenEntities.insert(entityId);
        }
    }

    if (sceneFallback) {
        for (const auto& [reid, col] : sceneFallback->colliders2D()) {
            const std::uint64_t eid = static_cast<std::uint64_t>(reid);
            if (seenEntities.find(eid) != seenEntities.end()) continue;
            if (!sceneFallback->isActiveInHierarchy(reid)) continue;
            if ((col.layerMask & layerMask) == 0u) continue;
            const auto pos = sceneFallback->getWorldPosition2D(reid);
            const PhysicsVec2 center{static_cast<double>(pos.x.raw) / 256.0, static_cast<double>(pos.y.raw) / 256.0};
            const PhysicsVec2 halfExt{static_cast<double>(col.halfExtents.x.raw) / 256.0, static_cast<double>(col.halfExtents.y.raw) / 256.0};
            const double radius = static_cast<double>(col.radius.raw) / 256.0;
            PhysicsRaycastHit2D hit{};
            if (RaycastShape2D(origin, dir, maxDistance, center, halfExt, radius, col.isCircle, hit)) {
                hit.entity = eid;
                hits.push_back(hit);
            }
        }
    }

    std::sort(hits.begin(), hits.end(), [](const PhysicsRaycastHit2D& a, const PhysicsRaycastHit2D& b) {
        if (std::fabs(a.distance - b.distance) > 1e-12) return a.distance < b.distance;
        return a.entity < b.entity;
    });
    return hits;
}

std::optional<PhysicsRaycastHit2D> DeterministicPhysicsWorld::Raycast2D(
    PhysicsVec2 origin,
    PhysicsVec2 direction,
    double maxDistance,
    std::uint32_t layerMask,
    const realscript::game::SceneScriptRuntime* sceneFallback) const {
    const auto all = RaycastAll2D(origin, direction, maxDistance, layerMask, sceneFallback);
    if (all.empty()) return std::nullopt;
    return all.front();
}

std::vector<PhysicsRaycastHit3D> DeterministicPhysicsWorld::RaycastAll3D(
    PhysicsVec3 origin,
    PhysicsVec3 direction,
    double maxDistance,
    std::uint32_t layerMask,
    const realscript::game::SceneScriptRuntime* sceneFallback) const {
    if (externalBackend3D_ && !sceneFallback) {
        return externalBackend3D_->RaycastAll(origin, direction, maxDistance, layerMask);
    }
    std::vector<PhysicsRaycastHit3D> hits;
    if (!std::isfinite(maxDistance) || maxDistance < 0.0) return hits;
    const double dLen = std::sqrt(direction.x * direction.x + direction.y * direction.y + direction.z * direction.z);
    if (dLen <= kEpsilon) return hits;
    const PhysicsVec3 dir{direction.x / dLen, direction.y / dLen, direction.z / dLen};

    std::set<std::uint64_t> seenEntities;
    if (externalBackend3D_) {
        hits = externalBackend3D_->RaycastAll(origin, direction, maxDistance, layerMask);
        for (const auto& h : hits) seenEntities.insert(h.entity);
        for (const auto& [eid, _] : bodies3D_) seenEntities.insert(eid);
    } else {
        for (const auto& [entityId, body] : bodies3D_) {
            if (!body.active || (body.layer & layerMask) == 0u) continue;
            PhysicsRaycastHit3D hit{};
            if (RaycastShape3D(origin, dir, maxDistance, BodyCenter3D(body), body.halfExtents, body.radius, body.isSphere, hit, body.shapeKind)) {
                hit.entity = entityId;
                hits.push_back(hit);
                seenEntities.insert(entityId);
            }
        }
    }

    if (sceneFallback) {
        for (const auto& [reid, col] : sceneFallback->colliders3D()) {
            const std::uint64_t eid = static_cast<std::uint64_t>(reid);
            if (seenEntities.find(eid) != seenEntities.end()) continue;
            if (!sceneFallback->isActiveInHierarchy(reid)) continue;
            if ((col.layerMask & layerMask) == 0u) continue;
            const auto tr = sceneFallback->getWorldTransform(reid);
            const PhysicsVec3 center{
                static_cast<double>(tr.position.x.raw) / 256.0,
                static_cast<double>(tr.position.y.raw) / 256.0,
                static_cast<double>(tr.position.z.raw) / 256.0};
            const PhysicsVec3 halfExt{
                static_cast<double>(col.halfExtents.x.raw) / 256.0,
                static_cast<double>(col.halfExtents.y.raw) / 256.0,
                static_cast<double>(col.halfExtents.z.raw) / 256.0};
            const double radius = static_cast<double>(col.radius.raw) / 256.0;
            PhysicsRaycastHit3D hit{};
            if (RaycastShape3D(origin, dir, maxDistance, center, halfExt, radius, col.isSphere, hit)) {
                hit.entity = eid;
                hits.push_back(hit);
            }
        }
    }

    std::sort(hits.begin(), hits.end(), [](const PhysicsRaycastHit3D& a, const PhysicsRaycastHit3D& b) {
        if (std::fabs(a.distance - b.distance) > 1e-12) return a.distance < b.distance;
        return a.entity < b.entity;
    });
    return hits;
}

std::optional<PhysicsRaycastHit3D> DeterministicPhysicsWorld::Raycast3D(
    PhysicsVec3 origin,
    PhysicsVec3 direction,
    double maxDistance,
    std::uint32_t layerMask,
    const realscript::game::SceneScriptRuntime* sceneFallback) const {
    const auto all = RaycastAll3D(origin, direction, maxDistance, layerMask, sceneFallback);
    if (all.empty()) return std::nullopt;
    return all.front();
}

std::vector<std::uint64_t> DeterministicPhysicsWorld::OverlapBox2D(
    PhysicsVec2 center,
    PhysicsVec2 halfExtents,
    std::uint32_t layerMask,
    const realscript::game::SceneScriptRuntime* sceneFallback) const {
    if (externalBackend2D_ && !sceneFallback) {
        return externalBackend2D_->OverlapBox(center, halfExtents, layerMask);
    }
    RigidBodySpec2D probe{};
    probe.position = center;
    probe.halfExtents = {std::max(0.0, halfExtents.x), std::max(0.0, halfExtents.y)};
    probe.isCircle = false;
    probe.layer = layerMask;
    probe.mask = layerMask;

    std::set<std::uint64_t> outSet;
    for (const auto& [entityId, body] : bodies2D_) {
        if (!body.active || (body.layer & layerMask) == 0u) continue;
        PhysicsContact2D c{};
        if (DetectContact2D(0u, probe, entityId, body, c)) {
            outSet.insert(entityId);
        }
    }
    if (sceneFallback) {
        for (const auto& [reid, col] : sceneFallback->colliders2D()) {
            const std::uint64_t eid = static_cast<std::uint64_t>(reid);
            if (outSet.find(eid) != outSet.end()) continue;
            if (!sceneFallback->isActiveInHierarchy(reid) || (col.layerMask & layerMask) == 0u) continue;
            RigidBodySpec2D tmp{};
            const auto p = sceneFallback->getWorldPosition2D(reid);
            tmp.position = {static_cast<double>(p.x.raw) / 256.0, static_cast<double>(p.y.raw) / 256.0};
            tmp.halfExtents = {static_cast<double>(col.halfExtents.x.raw) / 256.0, static_cast<double>(col.halfExtents.y.raw) / 256.0};
            tmp.radius = static_cast<double>(col.radius.raw) / 256.0;
            tmp.isCircle = col.isCircle;
            PhysicsContact2D c{};
            if (DetectContact2D(0u, probe, eid, tmp, c)) {
                outSet.insert(eid);
            }
        }
    }
    return std::vector<std::uint64_t>(outSet.begin(), outSet.end());
}

std::vector<std::uint64_t> DeterministicPhysicsWorld::OverlapCircle2D(
    PhysicsVec2 center,
    double radius,
    std::uint32_t layerMask,
    const realscript::game::SceneScriptRuntime* sceneFallback) const {
    if (externalBackend2D_ && !sceneFallback) {
        return externalBackend2D_->OverlapCircle(center, radius, layerMask);
    }
    RigidBodySpec2D probe{};
    probe.position = center;
    probe.radius = std::max(0.0, radius);
    probe.isCircle = true;
    probe.layer = layerMask;
    probe.mask = layerMask;

    std::set<std::uint64_t> outSet;
    for (const auto& [entityId, body] : bodies2D_) {
        if (!body.active || (body.layer & layerMask) == 0u) continue;
        PhysicsContact2D c{};
        if (DetectContact2D(0u, probe, entityId, body, c)) {
            outSet.insert(entityId);
        }
    }
    if (sceneFallback) {
        for (const auto& [reid, col] : sceneFallback->colliders2D()) {
            const std::uint64_t eid = static_cast<std::uint64_t>(reid);
            if (outSet.find(eid) != outSet.end()) continue;
            if (!sceneFallback->isActiveInHierarchy(reid) || (col.layerMask & layerMask) == 0u) continue;
            RigidBodySpec2D tmp{};
            const auto p = sceneFallback->getWorldPosition2D(reid);
            tmp.position = {static_cast<double>(p.x.raw) / 256.0, static_cast<double>(p.y.raw) / 256.0};
            tmp.halfExtents = {static_cast<double>(col.halfExtents.x.raw) / 256.0, static_cast<double>(col.halfExtents.y.raw) / 256.0};
            tmp.radius = static_cast<double>(col.radius.raw) / 256.0;
            tmp.isCircle = col.isCircle;
            PhysicsContact2D c{};
            if (DetectContact2D(0u, probe, eid, tmp, c)) {
                outSet.insert(eid);
            }
        }
    }
    return std::vector<std::uint64_t>(outSet.begin(), outSet.end());
}

std::vector<std::uint64_t> DeterministicPhysicsWorld::OverlapSphere3D(
    PhysicsVec3 center,
    double radius,
    std::uint32_t layerMask,
    const realscript::game::SceneScriptRuntime* sceneFallback) const {
    if (externalBackend3D_ && !sceneFallback) {
        return externalBackend3D_->OverlapSphere(center, radius, layerMask);
    }
    RigidBodySpec3D probe{};
    probe.position = center;
    probe.radius = std::max(0.0, radius);
    probe.shapeKind = 1;
    probe.isSphere = true;
    probe.layer = layerMask;
    probe.mask = layerMask;

    std::set<std::uint64_t> outSet;
    std::set<std::uint64_t> coveredByBackend;
    if (externalBackend3D_) {
        for (std::uint64_t eid : externalBackend3D_->OverlapSphere(center, radius, layerMask)) {
            outSet.insert(eid);
        }
        for (const auto& [eid, _] : bodies3D_) coveredByBackend.insert(eid);
    } else {
        for (const auto& [entityId, body] : bodies3D_) {
            if (!body.active || (body.layer & layerMask) == 0u) continue;
            PhysicsContact3D c{};
            if (DetectContact3D(0u, probe, entityId, body, c)) {
                outSet.insert(entityId);
            }
        }
    }
    if (sceneFallback) {
        for (const auto& [reid, col] : sceneFallback->colliders3D()) {
            const std::uint64_t eid = static_cast<std::uint64_t>(reid);
            if (outSet.find(eid) != outSet.end() || coveredByBackend.find(eid) != coveredByBackend.end()) continue;
            if (!sceneFallback->isActiveInHierarchy(reid) || (col.layerMask & layerMask) == 0u) continue;
            RigidBodySpec3D tmp{};
            const auto tr = sceneFallback->getWorldTransform(reid);
            tmp.position = {
                static_cast<double>(tr.position.x.raw) / 256.0,
                static_cast<double>(tr.position.y.raw) / 256.0,
                static_cast<double>(tr.position.z.raw) / 256.0};
            tmp.halfExtents = {
                static_cast<double>(col.halfExtents.x.raw) / 256.0,
                static_cast<double>(col.halfExtents.y.raw) / 256.0,
                static_cast<double>(col.halfExtents.z.raw) / 256.0};
            tmp.radius = static_cast<double>(col.radius.raw) / 256.0;
            tmp.isSphere = col.isSphere;
            PhysicsContact3D c{};
            if (DetectContact3D(0u, probe, eid, tmp, c)) {
                outSet.insert(eid);
            }
        }
    }
    return std::vector<std::uint64_t>(outSet.begin(), outSet.end());
}

std::vector<std::uint64_t> DeterministicPhysicsWorld::OverlapBox3D(
    PhysicsVec3 center,
    PhysicsVec3 halfExtents,
    std::uint32_t layerMask,
    const realscript::game::SceneScriptRuntime* sceneFallback) const {
    if (externalBackend3D_ && !sceneFallback) {
        return externalBackend3D_->OverlapBox(center, halfExtents, layerMask);
    }
    RigidBodySpec3D probe{};
    probe.position = center;
    probe.halfExtents = {
        std::max(0.0, halfExtents.x),
        std::max(0.0, halfExtents.y),
        std::max(0.0, halfExtents.z)};
    probe.isSphere = false;
    probe.layer = layerMask;
    probe.mask = layerMask;

    std::set<std::uint64_t> outSet;
    for (const auto& [entityId, body] : bodies3D_) {
        if (!body.active || (body.layer & layerMask) == 0u) continue;
        PhysicsContact3D c{};
        if (DetectContact3D(0u, probe, entityId, body, c)) {
            outSet.insert(entityId);
        }
    }
    if (sceneFallback) {
        for (const auto& [reid, col] : sceneFallback->colliders3D()) {
            const std::uint64_t eid = static_cast<std::uint64_t>(reid);
            if (outSet.find(eid) != outSet.end()) continue;
            if (!sceneFallback->isActiveInHierarchy(reid) || (col.layerMask & layerMask) == 0u) continue;
            RigidBodySpec3D tmp{};
            const auto tr = sceneFallback->getWorldTransform(reid);
            tmp.position = {
                static_cast<double>(tr.position.x.raw) / 256.0,
                static_cast<double>(tr.position.y.raw) / 256.0,
                static_cast<double>(tr.position.z.raw) / 256.0};
            tmp.halfExtents = {
                static_cast<double>(col.halfExtents.x.raw) / 256.0,
                static_cast<double>(col.halfExtents.y.raw) / 256.0,
                static_cast<double>(col.halfExtents.z.raw) / 256.0};
            tmp.radius = static_cast<double>(col.radius.raw) / 256.0;
            tmp.isSphere = col.isSphere;
            PhysicsContact3D c{};
            if (DetectContact3D(0u, probe, eid, tmp, c)) {
                outSet.insert(eid);
            }
        }
    }
    return std::vector<std::uint64_t>(outSet.begin(), outSet.end());
}

std::vector<std::uint8_t> DeterministicPhysicsWorld::CaptureState() const {
    std::vector<std::uint8_t> out;
    out.reserve(128u + bodies2D_.size() * 160u + bodies3D_.size() * 208u);

    WriteU32(out, kPhysicsSnapshotMagic);
    WriteU32(out, kPhysicsSnapshotVersion);
    WriteVec2(out, gravity2D_);
    WriteVec3(out, gravity3D_);
    WriteU32(out, solverIterations_);
    WriteU64(out, stepCount_);

    WriteU32(out, static_cast<std::uint32_t>(bodies2D_.size()));
    for (const auto& [id, b] : bodies2D_) {
        WriteU64(out, id);
        WriteU8(out, static_cast<std::uint8_t>(b.bodyType));
        WriteDouble(out, b.mass);
        WriteDouble(out, b.gravityScale);
        WriteDouble(out, b.linearDamping);
        WriteDouble(out, b.restitution);
        WriteDouble(out, b.friction);
        WriteVec2(out, b.position);
        WriteVec2(out, b.velocity);
        WriteVec2(out, b.accumulatedForce);
        WriteVec2(out, b.accumulatedImpulse);
        WriteVec2(out, b.halfExtents);
        WriteVec2(out, b.offset);
        WriteDouble(out, b.radius);
        WriteU8(out, b.isCircle ? 1u : 0u);
        WriteU32(out, b.layer);
        WriteU32(out, b.mask);
        WriteU8(out, b.isTrigger ? 1u : 0u);
        WriteU8(out, b.active ? 1u : 0u);
    }

    WriteU32(out, static_cast<std::uint32_t>(bodies3D_.size()));
    for (const auto& [id, b] : bodies3D_) {
        WriteU64(out, id);
        WriteU8(out, static_cast<std::uint8_t>(b.bodyType));
        WriteDouble(out, b.mass);
        WriteDouble(out, b.gravityScale);
        WriteDouble(out, b.linearDamping);
        WriteDouble(out, b.restitution);
        WriteDouble(out, b.friction);
        WriteVec3(out, b.position);
        WriteVec3(out, b.velocity);
        WriteVec3(out, b.accumulatedForce);
        WriteVec3(out, b.accumulatedImpulse);
        WriteVec3(out, b.halfExtents);
        WriteVec3(out, b.offset);
        WriteDouble(out, b.radius);
        const std::uint8_t shapeTag = (b.shapeKind != 0) ? static_cast<std::uint8_t>(b.shapeKind) : (b.isSphere ? 1u : 0u);
        WriteU8(out, shapeTag);
        WriteU32(out, b.layer);
        WriteU32(out, b.mask);
        WriteU8(out, b.isTrigger ? 1u : 0u);
        WriteU8(out, b.active ? 1u : 0u);
    }

    WriteU32(out, static_cast<std::uint32_t>(contacts2D_.size()));
    for (const auto& c : contacts2D_) {
        WriteU64(out, c.entityA);
        WriteU64(out, c.entityB);
        WriteVec2(out, c.point);
        WriteVec2(out, c.normal);
        WriteDouble(out, c.penetration);
        WriteU8(out, c.isTrigger ? 1u : 0u);
    }

    WriteU32(out, static_cast<std::uint32_t>(contacts3D_.size()));
    for (const auto& c : contacts3D_) {
        WriteU64(out, c.entityA);
        WriteU64(out, c.entityB);
        WriteVec3(out, c.point);
        WriteVec3(out, c.normal);
        WriteDouble(out, c.penetration);
        WriteU8(out, c.isTrigger ? 1u : 0u);
    }

    return out;
}

bool DeterministicPhysicsWorld::RestoreState(const std::vector<std::uint8_t>& stateBytes) {
    ByteReader rd{stateBytes.data(), stateBytes.size(), 0u};
    std::uint32_t magic = 0u;
    std::uint32_t version = 0u;
    if (!rd.ReadU32(magic) || magic != kPhysicsSnapshotMagic) return false;
    if (!rd.ReadU32(version) || version != kPhysicsSnapshotVersion) return false;

    PhysicsVec2 g2{};
    PhysicsVec3 g3{};
    std::uint32_t iters = 4u;
    std::uint64_t steps = 0u;
    if (!rd.ReadVec2(g2) || !rd.ReadVec3(g3) || !rd.ReadU32(iters) || !rd.ReadU64(steps)) {
        return false;
    }

    std::uint32_t count2D = 0u;
    if (!rd.ReadU32(count2D)) return false;
    std::map<std::uint64_t, RigidBodySpec2D> next2D;
    for (std::uint32_t i = 0; i < count2D; ++i) {
        std::uint64_t id = 0u;
        std::uint8_t typeRaw = 0u, isCirc = 0u, isTrig = 0u, act = 0u;
        RigidBodySpec2D b{};
        if (!rd.ReadU64(id) || !rd.ReadU8(typeRaw) ||
            !rd.ReadDouble(b.mass) || !rd.ReadDouble(b.gravityScale) ||
            !rd.ReadDouble(b.linearDamping) || !rd.ReadDouble(b.restitution) || !rd.ReadDouble(b.friction) ||
            !rd.ReadVec2(b.position) || !rd.ReadVec2(b.velocity) ||
            !rd.ReadVec2(b.accumulatedForce) || !rd.ReadVec2(b.accumulatedImpulse) ||
            !rd.ReadVec2(b.halfExtents) || !rd.ReadVec2(b.offset) ||
            !rd.ReadDouble(b.radius) || !rd.ReadU8(isCirc) ||
            !rd.ReadU32(b.layer) || !rd.ReadU32(b.mask) ||
            !rd.ReadU8(isTrig) || !rd.ReadU8(act)) {
            return false;
        }
        b.bodyType = static_cast<RigidBodyType>(typeRaw);
        b.isCircle = isCirc != 0u;
        b.isTrigger = isTrig != 0u;
        b.active = act != 0u;
        next2D[id] = b;
    }

    std::uint32_t count3D = 0u;
    if (!rd.ReadU32(count3D)) return false;
    std::map<std::uint64_t, RigidBodySpec3D> next3D;
    for (std::uint32_t i = 0; i < count3D; ++i) {
        std::uint64_t id = 0u;
        std::uint8_t typeRaw = 0u, isSph = 0u, isTrig = 0u, act = 0u;
        RigidBodySpec3D b{};
        if (!rd.ReadU64(id) || !rd.ReadU8(typeRaw) ||
            !rd.ReadDouble(b.mass) || !rd.ReadDouble(b.gravityScale) ||
            !rd.ReadDouble(b.linearDamping) || !rd.ReadDouble(b.restitution) || !rd.ReadDouble(b.friction) ||
            !rd.ReadVec3(b.position) || !rd.ReadVec3(b.velocity) ||
            !rd.ReadVec3(b.accumulatedForce) || !rd.ReadVec3(b.accumulatedImpulse) ||
            !rd.ReadVec3(b.halfExtents) || !rd.ReadVec3(b.offset) ||
            !rd.ReadDouble(b.radius) || !rd.ReadU8(isSph) ||
            !rd.ReadU32(b.layer) || !rd.ReadU32(b.mask) ||
            !rd.ReadU8(isTrig) || !rd.ReadU8(act)) {
            return false;
        }
        b.bodyType = static_cast<RigidBodyType>(typeRaw);
        b.shapeKind = std::clamp(static_cast<int>(isSph), 0, 2);
        b.isSphere = (b.shapeKind == 1);
        b.isTrigger = isTrig != 0u;
        b.active = act != 0u;
        next3D[id] = b;
    }

    std::uint32_t c2Count = 0u;
    if (!rd.ReadU32(c2Count)) return false;
    std::vector<PhysicsContact2D> nextContacts2D;
    nextContacts2D.reserve(c2Count);
    for (std::uint32_t i = 0; i < c2Count; ++i) {
        PhysicsContact2D c{};
        std::uint8_t isTrig = 0u;
        if (!rd.ReadU64(c.entityA) || !rd.ReadU64(c.entityB) ||
            !rd.ReadVec2(c.point) || !rd.ReadVec2(c.normal) ||
            !rd.ReadDouble(c.penetration) || !rd.ReadU8(isTrig)) {
            return false;
        }
        c.isTrigger = isTrig != 0u;
        nextContacts2D.push_back(c);
    }

    std::uint32_t c3Count = 0u;
    if (!rd.ReadU32(c3Count)) return false;
    std::vector<PhysicsContact3D> nextContacts3D;
    nextContacts3D.reserve(c3Count);
    for (std::uint32_t i = 0; i < c3Count; ++i) {
        PhysicsContact3D c{};
        std::uint8_t isTrig = 0u;
        if (!rd.ReadU64(c.entityA) || !rd.ReadU64(c.entityB) ||
            !rd.ReadVec3(c.point) || !rd.ReadVec3(c.normal) ||
            !rd.ReadDouble(c.penetration) || !rd.ReadU8(isTrig)) {
            return false;
        }
        c.isTrigger = isTrig != 0u;
        nextContacts3D.push_back(c);
    }

    if (rd.pos != rd.size) return false;

    gravity2D_ = g2;
    gravity3D_ = g3;
    solverIterations_ = iters == 0u ? 1u : iters;
    stepCount_ = steps;
    bodies2D_ = std::move(next2D);
    bodies3D_ = std::move(next3D);
    contacts2D_ = std::move(nextContacts2D);
    contacts3D_ = std::move(nextContacts3D);
    if (externalBackend2D_) {
        externalBackend2D_->Clear();
        externalBackend2D_->SetGravity(gravity2D_);
        externalBackend2D_->SetSolverIterations(solverIterations_);
        for (const auto& [eid, spec] : bodies2D_) {
            externalBackend2D_->SetBody(eid, spec);
        }
        for (const auto& [tid, strips] : tilemapStrips2D_) {
            externalBackend2D_->SetTilemapStrips(tid, strips);
        }
    }
    if (externalBackend3D_) {
        externalBackend3D_->Clear();
        externalBackend3D_->SetGravity(gravity3D_);
        externalBackend3D_->SetSolverIterations(solverIterations_);
        for (const auto& [eid, spec] : bodies3D_) {
            externalBackend3D_->SetBody(eid, spec);
        }
    }
    return true;
}

std::uint64_t DeterministicPhysicsWorld::StateHash() const noexcept {
    std::uint64_t h = kFnvOffset;
    HashVec2(h, gravity2D_);
    HashVec3(h, gravity3D_);
    HashU32(h, solverIterations_);
    HashU64(h, stepCount_);

    HashU64(h, static_cast<std::uint64_t>(bodies2D_.size()));
    for (const auto& [id, b] : bodies2D_) {
        HashU64(h, id);
        HashByte(h, static_cast<std::uint8_t>(b.bodyType));
        HashDouble(h, b.mass);
        HashDouble(h, b.gravityScale);
        HashDouble(h, b.linearDamping);
        HashDouble(h, b.restitution);
        HashDouble(h, b.friction);
        HashVec2(h, b.position);
        HashVec2(h, b.velocity);
        HashVec2(h, b.accumulatedForce);
        HashVec2(h, b.accumulatedImpulse);
        HashVec2(h, b.halfExtents);
        HashVec2(h, b.offset);
        HashDouble(h, b.radius);
        HashByte(h, b.isCircle ? 1u : 0u);
        HashU32(h, b.layer);
        HashU32(h, b.mask);
        HashByte(h, b.isTrigger ? 1u : 0u);
        HashByte(h, b.active ? 1u : 0u);
    }

    HashU64(h, static_cast<std::uint64_t>(bodies3D_.size()));
    for (const auto& [id, b] : bodies3D_) {
        HashU64(h, id);
        HashByte(h, static_cast<std::uint8_t>(b.bodyType));
        HashDouble(h, b.mass);
        HashDouble(h, b.gravityScale);
        HashDouble(h, b.linearDamping);
        HashDouble(h, b.restitution);
        HashDouble(h, b.friction);
        HashVec3(h, b.position);
        HashVec3(h, b.velocity);
        HashVec3(h, b.accumulatedForce);
        HashVec3(h, b.accumulatedImpulse);
        HashVec3(h, b.halfExtents);
        HashVec3(h, b.offset);
        HashDouble(h, b.radius);
        const std::uint8_t shapeTag = (b.shapeKind != 0) ? static_cast<std::uint8_t>(b.shapeKind) : (b.isSphere ? 1u : 0u);
        HashByte(h, shapeTag);
        HashU32(h, b.layer);
        HashU32(h, b.mask);
        HashByte(h, b.isTrigger ? 1u : 0u);
        HashByte(h, b.active ? 1u : 0u);
    }

    HashU64(h, static_cast<std::uint64_t>(contacts2D_.size()));
    for (const auto& c : contacts2D_) {
        HashU64(h, c.entityA);
        HashU64(h, c.entityB);
        HashVec2(h, c.point);
        HashVec2(h, c.normal);
        HashDouble(h, c.penetration);
        HashByte(h, c.isTrigger ? 1u : 0u);
    }

    HashU64(h, static_cast<std::uint64_t>(contacts3D_.size()));
    for (const auto& c : contacts3D_) {
        HashU64(h, c.entityA);
        HashU64(h, c.entityB);
        HashVec3(h, c.point);
        HashVec3(h, c.normal);
        HashDouble(h, c.penetration);
        HashByte(h, c.isTrigger ? 1u : 0u);
    }

    return h;
}

} // namespace aero_engine
