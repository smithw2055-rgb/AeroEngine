#include "aero_engine/navigation/NavMesh3D.hpp"
#include "aero_engine/assets/GltfLoader.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace aero_engine {

namespace {

struct WorldTri {
    FloatVec3 a{};
    FloatVec3 b{};
    FloatVec3 c{};
    float normalY = 1.0f;
    float minX = 0.0f, maxX = 0.0f;
    float minZ = 0.0f, maxZ = 0.0f;
};

struct WorldSolidBox {
    FloatMat4 invWorld{};
    FloatVec3 halfExtents{0.5f, 0.5f, 0.5f};
    float minX = 0.0f, maxX = 0.0f;
    float minY = 0.0f, maxY = 0.0f;
    float minZ = 0.0f, maxZ = 0.0f;
};

bool InvertAffineOrGeneralMat4(const FloatMat4& m, FloatMat4& invOut) noexcept {
    const auto& a = m.m;
    float inv[16];
    inv[0] = a[5] * a[10] * a[15] - a[5] * a[11] * a[14] - a[9] * a[6] * a[15] + a[9] * a[7] * a[14] + a[13] * a[6] * a[11] - a[13] * a[7] * a[10];
    inv[4] = -a[4] * a[10] * a[15] + a[4] * a[11] * a[14] + a[8] * a[6] * a[15] - a[8] * a[7] * a[14] - a[12] * a[6] * a[11] + a[12] * a[7] * a[10];
    inv[8] = a[4] * a[9] * a[15] - a[4] * a[11] * a[13] - a[8] * a[5] * a[15] + a[8] * a[7] * a[13] + a[12] * a[5] * a[11] - a[12] * a[7] * a[9];
    inv[12] = -a[4] * a[9] * a[14] + a[4] * a[10] * a[13] + a[8] * a[5] * a[14] - a[8] * a[6] * a[13] - a[12] * a[5] * a[10] + a[12] * a[6] * a[9];
    inv[1] = -a[1] * a[10] * a[15] + a[1] * a[11] * a[14] + a[9] * a[2] * a[15] - a[9] * a[3] * a[14] - a[13] * a[2] * a[11] + a[13] * a[3] * a[10];
    inv[5] = a[0] * a[10] * a[15] - a[0] * a[11] * a[14] - a[8] * a[2] * a[15] + a[8] * a[3] * a[14] + a[12] * a[2] * a[11] - a[12] * a[3] * a[10];
    inv[9] = -a[0] * a[9] * a[15] + a[0] * a[11] * a[13] + a[8] * a[1] * a[15] - a[8] * a[3] * a[13] - a[12] * a[1] * a[11] + a[12] * a[3] * a[9];
    inv[13] = a[0] * a[9] * a[14] - a[0] * a[10] * a[13] - a[8] * a[1] * a[14] + a[8] * a[2] * a[13] + a[12] * a[1] * a[10] - a[12] * a[2] * a[9];
    inv[2] = a[1] * a[6] * a[15] - a[1] * a[7] * a[14] - a[5] * a[2] * a[15] + a[5] * a[3] * a[14] + a[13] * a[2] * a[7] - a[13] * a[3] * a[6];
    inv[6] = -a[0] * a[6] * a[15] + a[0] * a[7] * a[14] + a[4] * a[2] * a[15] - a[4] * a[3] * a[14] - a[12] * a[2] * a[7] + a[12] * a[3] * a[6];
    inv[10] = a[0] * a[5] * a[15] - a[0] * a[7] * a[13] - a[4] * a[1] * a[15] + a[4] * a[3] * a[13] + a[12] * a[1] * a[7] - a[12] * a[3] * a[5];
    inv[14] = -a[0] * a[5] * a[14] + a[0] * a[6] * a[13] + a[4] * a[1] * a[14] - a[4] * a[2] * a[13] - a[12] * a[1] * a[6] + a[12] * a[2] * a[5];
    inv[3] = -a[1] * a[6] * a[11] + a[1] * a[7] * a[10] + a[5] * a[2] * a[11] - a[5] * a[3] * a[10] - a[9] * a[2] * a[7] + a[9] * a[3] * a[6];
    inv[7] = a[0] * a[6] * a[11] - a[0] * a[7] * a[10] - a[4] * a[2] * a[11] + a[4] * a[3] * a[10] + a[8] * a[2] * a[7] - a[8] * a[3] * a[6];
    inv[11] = -a[0] * a[5] * a[11] + a[0] * a[7] * a[9] + a[4] * a[1] * a[11] - a[4] * a[3] * a[9] - a[8] * a[1] * a[7] + a[8] * a[3] * a[5];
    inv[15] = a[0] * a[5] * a[10] - a[0] * a[6] * a[9] - a[4] * a[1] * a[10] + a[4] * a[2] * a[9] + a[8] * a[1] * a[6] - a[8] * a[2] * a[5];

    const float det = a[0] * inv[0] + a[1] * inv[4] + a[2] * inv[8] + a[3] * inv[12];
    if (std::fabs(det) < 1e-8f) return false;
    const float invDet = 1.0f / det;
    for (int i = 0; i < 16; ++i) invOut.m[static_cast<std::size_t>(i)] = inv[i] * invDet;
    return true;
}

void AppendMeshTriangles(
    const MeshData& mesh,
    const FloatMat4& worldMat,
    std::vector<WorldTri>& outTris,
    float& minX, float& maxX,
    float& minZ, float& maxZ) {
    for (std::size_t i = 0u; i + 2u < mesh.indices.size(); i += 3u) {
        const std::uint32_t i0 = mesh.indices[i];
        const std::uint32_t i1 = mesh.indices[i + 1u];
        const std::uint32_t i2 = mesh.indices[i + 2u];
        if (i0 >= mesh.vertices.size() || i1 >= mesh.vertices.size() || i2 >= mesh.vertices.size()) continue;
        const Float4 p0 = worldMat.TransformVec4(mesh.vertices[i0].px, mesh.vertices[i0].py, mesh.vertices[i0].pz, 1.0f);
        const Float4 p1 = worldMat.TransformVec4(mesh.vertices[i1].px, mesh.vertices[i1].py, mesh.vertices[i1].pz, 1.0f);
        const Float4 p2 = worldMat.TransformVec4(mesh.vertices[i2].px, mesh.vertices[i2].py, mesh.vertices[i2].pz, 1.0f);

        const float ux = p1.x - p0.x, uy = p1.y - p0.y, uz = p1.z - p0.z;
        const float vx = p2.x - p0.x, vy = p2.y - p0.y, vz = p2.z - p0.z;
        const float nx = uy * vz - uz * vy;
        const float ny = uz * vx - ux * vz;
        const float nz = ux * vy - uy * vx;
        const float nLen = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (nLen < 1e-6f) continue;

        WorldTri tri{};
        tri.a = {p0.x, p0.y, p0.z};
        tri.b = {p1.x, p1.y, p1.z};
        tri.c = {p2.x, p2.y, p2.z};
        tri.normalY = ny / nLen;
        tri.minX = std::min({p0.x, p1.x, p2.x});
        tri.maxX = std::max({p0.x, p1.x, p2.x});
        tri.minZ = std::min({p0.z, p1.z, p2.z});
        tri.maxZ = std::max({p0.z, p1.z, p2.z});
        minX = std::min(minX, tri.minX);
        maxX = std::max(maxX, tri.maxX);
        minZ = std::min(minZ, tri.minZ);
        maxZ = std::max(maxZ, tri.maxZ);
        outTris.push_back(tri);
    }
}

bool SampleTriangleHeightXZ(const WorldTri& t, float x, float z, float& outY) noexcept {
    if (x < t.minX - 1e-4f || x > t.maxX + 1e-4f || z < t.minZ - 1e-4f || z > t.maxZ + 1e-4f) {
        return false;
    }
    const float v0x = t.c.x - t.a.x, v0z = t.c.z - t.a.z;
    const float v1x = t.b.x - t.a.x, v1z = t.b.z - t.a.z;
    const float v2x = x - t.a.x, v2z = z - t.a.z;
    const float dot00 = v0x * v0x + v0z * v0z;
    const float dot01 = v0x * v1x + v0z * v1z;
    const float dot02 = v0x * v2x + v0z * v2z;
    const float dot11 = v1x * v1x + v1z * v1z;
    const float dot12 = v1x * v2x + v1z * v2z;
    const float denom = dot00 * dot11 - dot01 * dot01;
    if (std::fabs(denom) < 1e-8f) return false;
    const float invDenom = 1.0f / denom;
    const float u = (dot11 * dot02 - dot01 * dot12) * invDenom;
    const float v = (dot00 * dot12 - dot01 * dot02) * invDenom;
    if (u < -1e-4f || v < -1e-4f || (u + v) > 1.0002f) return false;
    outY = t.a.y + u * (t.c.y - t.a.y) + v * (t.b.y - t.a.y);
    return true;
}

bool VerticalColumnHitsBox(const WorldSolidBox& box, float wx, float wz, float yLow, float yHigh) noexcept {
    if (wx < box.minX || wx > box.maxX || wz < box.minZ || wz > box.maxZ) return false;
    if (yHigh < box.minY || yLow > box.maxY) return false;
    // Sample 4 points along [yLow, yHigh] in OBB local space
    for (int s = 0; s <= 3; ++s) {
        const float y = yLow + (yHigh - yLow) * (static_cast<float>(s) / 3.0f);
        const Float4 lp = box.invWorld.TransformVec4(wx, y, wz, 1.0f);
        if (std::fabs(lp.x) <= box.halfExtents.x &&
            std::fabs(lp.y) <= box.halfExtents.y &&
            std::fabs(lp.z) <= box.halfExtents.z) {
            return true;
        }
    }
    return false;
}

float Dist3D(const FloatVec3& a, const FloatVec3& b) noexcept {
    const float dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

} // namespace

void NavMesh3D::Clear() noexcept {
    cells_.clear();
    columnCells_.clear();
    gridW_ = 0;
    gridH_ = 0;
    originX_ = 0.0f;
    originZ_ = 0.0f;
}

bool NavMesh3D::BakeFromScene(
    const SceneDocument& doc,
    const NavMeshBakeSettings& settings,
    const std::filesystem::path& assetRootDir) {
    Clear();
    settings_ = settings;
    settings_.cellSize = std::clamp(settings_.cellSize, 0.1f, 10.0f);
    settings_.agentRadius = std::max(0.0f, settings_.agentRadius);
    settings_.agentHeight = std::max(0.2f, settings_.agentHeight);
    settings_.agentMaxClimb = std::max(0.02f, settings_.agentMaxClimb);

    const float maxSlopeCos = std::cos(settings_.agentMaxSlopeDeg * (3.14159265f / 180.0f));
    const MeshData unitCube = GltfLoader::MakeCubeMesh(1.0f);
    const MeshData unitPlane = GltfLoader::MakePlaneMesh(10.0f);
    const MeshData unitSphere = GltfLoader::MakeSphereMesh(0.5f, 8, 12);

    std::vector<WorldTri> tris;
    std::vector<WorldSolidBox> solidBoxes;
    float minX = std::numeric_limits<float>::max();
    float maxX = std::numeric_limits<float>::lowest();
    float minZ = std::numeric_limits<float>::max();
    float maxZ = std::numeric_limits<float>::lowest();

    const auto flattened = doc.Flatten();
    for (const auto& fe : flattened) {
        const EntityRecord& e = fe.resolved;
        if (!e.active) continue;
        // Skip dynamic/kinematic characters and moving rigid bodies during static NavMesh bake
        if (e.characterBody2D.has_value()) continue;
        if (e.rigidBody3D.has_value() && e.rigidBody3D->bodyType != 0) continue;

        const FloatMat4 worldMat = doc.ComputeWorldMatrix(fe.documentEntityId != 0u ? fe.documentEntityId : e.id);

        if (e.collider3D.has_value() && !e.collider3D->isTrigger) {
            const auto& col = *e.collider3D;
            const FloatMat4 localOff = FloatMat4::Trs(
                col.offset.x, col.offset.y, col.offset.z,
                0.0f, 0.0f, 0.0f, 1.0f,
                col.halfExtents.x * 2.0f, col.halfExtents.y * 2.0f, col.halfExtents.z * 2.0f);
            const FloatMat4 boxWorld = worldMat.Multiply(localOff);
            AppendMeshTriangles(unitCube, boxWorld, tris, minX, maxX, minZ, maxZ);

            const FloatMat4 unscaledBoxWorld = worldMat.Multiply(FloatMat4::Trs(
                col.offset.x, col.offset.y, col.offset.z,
                0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f));
            WorldSolidBox sb{};
            if (InvertAffineOrGeneralMat4(unscaledBoxWorld, sb.invWorld)) {
                sb.halfExtents = col.halfExtents;
                sb.minX = sb.minY = sb.minZ = std::numeric_limits<float>::max();
                sb.maxX = sb.maxY = sb.maxZ = std::numeric_limits<float>::lowest();
                for (int mask = 0; mask < 8; ++mask) {
                    const float lx = ((mask & 1) ? 1.0f : -1.0f) * col.halfExtents.x;
                    const float ly = ((mask & 2) ? 1.0f : -1.0f) * col.halfExtents.y;
                    const float lz = ((mask & 4) ? 1.0f : -1.0f) * col.halfExtents.z;
                    const Float4 wp = unscaledBoxWorld.TransformVec4(lx, ly, lz, 1.0f);
                    sb.minX = std::min(sb.minX, wp.x); sb.maxX = std::max(sb.maxX, wp.x);
                    sb.minY = std::min(sb.minY, wp.y); sb.maxY = std::max(sb.maxY, wp.y);
                    sb.minZ = std::min(sb.minZ, wp.z); sb.maxZ = std::max(sb.maxZ, wp.z);
                }
                solidBoxes.push_back(sb);
            }
        } else if (e.mesh3D.has_value()) {
            const auto& mr = *e.mesh3D;
            if (mr.primitive == MeshPrimitiveKind::Plane) {
                AppendMeshTriangles(unitPlane, worldMat, tris, minX, maxX, minZ, maxZ);
            } else if (mr.primitive == MeshPrimitiveKind::Cube) {
                AppendMeshTriangles(unitCube, worldMat, tris, minX, maxX, minZ, maxZ);
            } else if (mr.primitive == MeshPrimitiveKind::Sphere) {
                AppendMeshTriangles(unitSphere, worldMat, tris, minX, maxX, minZ, maxZ);
            } else if (mr.primitive == MeshPrimitiveKind::ExternalGltf && !mr.meshPath.empty()) {
                GltfSceneAsset asset;
                const std::filesystem::path fullPath = assetRootDir.empty()
                    ? std::filesystem::path(mr.meshPath)
                    : (assetRootDir / mr.meshPath);
                if (GltfLoader::LoadFromFile(fullPath, asset, nullptr)) {
                    for (std::size_t ni = 0u; ni < asset.nodes.size(); ++ni) {
                        const int mi = asset.nodes[ni].meshIndex;
                        if (mi >= 0 && static_cast<std::size_t>(mi) < asset.meshes.size()) {
                            AppendMeshTriangles(
                                asset.meshes[static_cast<std::size_t>(mi)],
                                worldMat.Multiply(asset.ComputeNodeWorldMatrix(ni)),
                                tris, minX, maxX, minZ, maxZ);
                        }
                    }
                }
            }
        }
    }

    if (tris.empty() || minX > maxX || minZ > maxZ) {
        return false;
    }

    float cs = settings_.cellSize;
    const float spanX = std::max(cs, maxX - minX);
    const float spanZ = std::max(cs, maxZ - minZ);
    if (spanX / cs > 200.0f || spanZ / cs > 200.0f) {
        cs = std::max(spanX, spanZ) / 200.0f;
        settings_.cellSize = cs;
    }

    originX_ = minX;
    originZ_ = minZ;
    gridW_ = std::clamp(static_cast<int>(std::ceil(spanX / cs)), 1, 256);
    gridH_ = std::clamp(static_cast<int>(std::ceil(spanZ / cs)), 1, 256);
    columnCells_.assign(static_cast<std::size_t>(gridW_ * gridH_), {});

    // 1. Sample walkable spans per (gx, gz) column and filter out headroom / obstacle overlaps
    std::vector<std::vector<float>> rawSpans(static_cast<std::size_t>(gridW_ * gridH_));
    std::vector<float> colHits;
    for (int gz = 0; gz < gridH_; ++gz) {
        const float wz = originZ_ + (static_cast<float>(gz) + 0.5f) * cs;
        for (int gx = 0; gx < gridW_; ++gx) {
            const float wx = originX_ + (static_cast<float>(gx) + 0.5f) * cs;
            colHits.clear();
            for (const auto& t : tris) {
                if (t.normalY < maxSlopeCos) continue;
                float hy = 0.0f;
                if (SampleTriangleHeightXZ(t, wx, wz, hy)) {
                    colHits.push_back(hy);
                }
            }
            if (colHits.empty()) continue;
            std::sort(colHits.begin(), colHits.end());

            auto& spansOut = rawSpans[static_cast<std::size_t>(gz * gridW_ + gx)];
            for (float floorY : colHits) {
                if (!spansOut.empty() && std::fabs(floorY - spansOut.back()) < 0.15f) {
                    spansOut.back() = std::max(spansOut.back(), floorY);
                    continue;
                }
                // Check headroom [floorY + 0.08, floorY + agentHeight] against solid OBBs (and radius ring)
                bool blocked = false;
                const float rProbe = std::max(0.0f, settings_.agentRadius - cs * 0.25f);
                const float offsets[5][2] = {{0.0f, 0.0f}, {rProbe, 0.0f}, {-rProbe, 0.0f}, {0.0f, rProbe}, {0.0f, -rProbe}};
                for (const auto& sb : solidBoxes) {
                    for (const auto& off : offsets) {
                        if (VerticalColumnHitsBox(sb, wx + off[0], wz + off[1], floorY + 0.08f, floorY + settings_.agentHeight)) {
                            blocked = true;
                            break;
                        }
                    }
                    if (blocked) break;
                }
                if (!blocked) {
                    spansOut.push_back(floorY);
                }
            }
        }
    }

    // 2. Materialize NavSpanCells
    for (int gz = 0; gz < gridH_; ++gz) {
        const float wz = originZ_ + (static_cast<float>(gz) + 0.5f) * cs;
        for (int gx = 0; gx < gridW_; ++gx) {
            const float wx = originX_ + (static_cast<float>(gx) + 0.5f) * cs;
            const auto& sp = rawSpans[static_cast<std::size_t>(gz * gridW_ + gx)];
            for (float fy : sp) {
                NavSpanCell cell{};
                cell.id = static_cast<std::uint32_t>(cells_.size());
                cell.gx = gx;
                cell.gz = gz;
                cell.center = {wx, fy, wz};
                cell.halfSize = cs * 0.5f;
                columnCells_[static_cast<std::size_t>(gz * gridW_ + gx)].push_back(cell.id);
                cells_.push_back(std::move(cell));
            }
        }
    }

    // 3. Link 8-connected neighbor spans within agentMaxClimb (preventing corner-cutting)
    const int kDirs[8][2] = {
        {1, 0}, {-1, 0}, {0, 1}, {0, -1},
        {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};
    for (auto& cell : cells_) {
        for (int d = 0; d < 8; ++d) {
            const int nx = cell.gx + kDirs[d][0];
            const int nz = cell.gz + kDirs[d][1];
            const NavSpanCell* nb = FindCellInColumn(nx, nz, cell.center.y, settings_.agentMaxClimb);
            if (!nb) continue;
            if (d >= 4) {
                // Diagonal move requires both flanking cardinal cells to be walkable
                const NavSpanCell* sideA = FindCellInColumn(cell.gx + kDirs[d][0], cell.gz, cell.center.y, settings_.agentMaxClimb);
                const NavSpanCell* sideB = FindCellInColumn(cell.gx, cell.gz + kDirs[d][1], cell.center.y, settings_.agentMaxClimb);
                if (!sideA || !sideB) continue;
            }
            cell.neighbors.push_back(nb->id);
        }
    }

    return !cells_.empty();
}

const NavSpanCell* NavMesh3D::FindCellInColumn(int gx, int gz, float refY, float maxVertDiff) const noexcept {
    if (gx < 0 || gx >= gridW_ || gz < 0 || gz >= gridH_) return nullptr;
    const auto& bucket = columnCells_[static_cast<std::size_t>(gz * gridW_ + gx)];
    const NavSpanCell* best = nullptr;
    float bestDiff = maxVertDiff;
    for (std::uint32_t id : bucket) {
        const NavSpanCell& c = cells_[id];
        const float dy = std::fabs(c.center.y - refY);
        if (dy <= bestDiff) {
            bestDiff = dy;
            best = &c;
        }
    }
    return best;
}

bool NavMesh3D::SampleNearestPoint(
    const FloatVec3& queryPos,
    float maxSearchRadius,
    FloatVec3& outNavPoint,
    std::uint32_t* outCellId) const noexcept {
    if (cells_.empty()) return false;
    const float maxDistSq = maxSearchRadius * maxSearchRadius;
    float bestDistSq = std::numeric_limits<float>::max();
    const NavSpanCell* bestCell = nullptr;

    for (const auto& c : cells_) {
        const float dx = queryPos.x - c.center.x;
        const float dy = queryPos.y - c.center.y;
        const float dz = queryPos.z - c.center.z;
        const float d2 = dx * dx + dy * dy + dz * dz;
        if (d2 < bestDistSq && d2 <= maxDistSq) {
            bestDistSq = d2;
            bestCell = &c;
        }
    }
    if (!bestCell) return false;
    if (outCellId) *outCellId = bestCell->id;
    outNavPoint = {
        std::clamp(queryPos.x, bestCell->center.x - bestCell->halfSize, bestCell->center.x + bestCell->halfSize),
        bestCell->center.y,
        std::clamp(queryPos.z, bestCell->center.z - bestCell->halfSize, bestCell->center.z + bestCell->halfSize)};
    return true;
}

bool NavMesh3D::HasDirectWalkableSight(const NavSpanCell& a, const NavSpanCell& b) const noexcept {
    const int dx = std::abs(b.gx - a.gx);
    const int dz = std::abs(b.gz - a.gz);
    const int steps = std::max(dx, dz) * 2;
    if (steps <= 1) return true;

    float prevY = a.center.y;
    for (int s = 1; s <= steps; ++s) {
        const float t = static_cast<float>(s) / static_cast<float>(steps);
        const float wx = a.center.x + (b.center.x - a.center.x) * t;
        const float wz = a.center.z + (b.center.z - a.center.z) * t;
        const int gx = static_cast<int>(std::floor((wx - originX_) / settings_.cellSize));
        const int gz = static_cast<int>(std::floor((wz - originZ_) / settings_.cellSize));
        const NavSpanCell* cur = FindCellInColumn(gx, gz, prevY, settings_.agentMaxClimb);
        if (!cur) return false;
        prevY = cur->center.y;
    }
    return std::fabs(prevY - b.center.y) <= settings_.agentMaxClimb;
}

bool NavMesh3D::FindPath(
    const FloatVec3& startPos,
    const FloatVec3& goalPos,
    std::vector<FloatVec3>& outWaypoints) const {
    outWaypoints.clear();
    if (cells_.empty()) return false;

    FloatVec3 snappedStart{}, snappedGoal{};
    std::uint32_t startId = 0u, goalId = 0u;
    const float searchRad = std::max(8.0f, settings_.cellSize * 12.0f);
    if (!SampleNearestPoint(startPos, searchRad, snappedStart, &startId) ||
        !SampleNearestPoint(goalPos, searchRad, snappedGoal, &goalId)) {
        return false;
    }

    if (startId == goalId) {
        outWaypoints.push_back(snappedStart);
        outWaypoints.push_back(snappedGoal);
        return true;
    }

    // A* search over NavSpanCells
    const std::size_t n = cells_.size();
    std::vector<float> gScore(n, std::numeric_limits<float>::infinity());
    std::vector<std::uint32_t> cameFrom(n, std::numeric_limits<std::uint32_t>::max());
    std::vector<std::uint8_t> closed(n, 0u);

    struct OpenNode {
        float f = 0.0f;
        std::uint32_t id = 0u;
        bool operator>(const OpenNode& rhs) const noexcept { return f > rhs.f; }
    };
    std::priority_queue<OpenNode, std::vector<OpenNode>, std::greater<OpenNode>> open;

    gScore[startId] = 0.0f;
    open.push(OpenNode{Dist3D(cells_[startId].center, cells_[goalId].center), startId});

    bool found = false;
    while (!open.empty()) {
        const OpenNode top = open.top();
        open.pop();
        if (closed[top.id]) continue;
        if (top.id == goalId) {
            found = true;
            break;
        }
        closed[top.id] = 1u;

        const NavSpanCell& cur = cells_[top.id];
        for (std::uint32_t nbId : cur.neighbors) {
            if (closed[nbId]) continue;
            const float tentativeG = gScore[top.id] + Dist3D(cur.center, cells_[nbId].center);
            if (tentativeG < gScore[nbId]) {
                gScore[nbId] = tentativeG;
                cameFrom[nbId] = top.id;
                const float f = tentativeG + Dist3D(cells_[nbId].center, cells_[goalId].center);
                open.push(OpenNode{f, nbId});
            }
        }
    }

    if (!found) return false;

    std::vector<std::uint32_t> cellChain;
    for (std::uint32_t cur = goalId; cur != std::numeric_limits<std::uint32_t>::max(); cur = cameFrom[cur]) {
        cellChain.push_back(cur);
        if (cur == startId) break;
    }
    std::reverse(cellChain.begin(), cellChain.end());

    // Funnel / walkable Line-of-Sight string-pulling smoothing
    outWaypoints.push_back(snappedStart);
    std::size_t anchorIdx = 0u;
    while (anchorIdx + 1u < cellChain.size()) {
        std::size_t farthest = anchorIdx + 1u;
        for (std::size_t probe = cellChain.size() - 1u; probe > anchorIdx + 1u; --probe) {
            if (HasDirectWalkableSight(cells_[cellChain[anchorIdx]], cells_[cellChain[probe]])) {
                farthest = probe;
                break;
            }
        }
        if (farthest + 1u < cellChain.size()) {
            outWaypoints.push_back(cells_[cellChain[farthest]].center);
        }
        anchorIdx = farthest;
    }
    outWaypoints.push_back(snappedGoal);
    return true;
}

} // namespace aero_engine
