#include "aero_engine/render/WorldRenderer.hpp"

#include "aero/motion/MotionBinaryCodec.hpp"
#include "aero_engine/assets/TextureLoader.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <mutex>
#include <set>
#include <sstream>
#include <unordered_set>

namespace aero_engine {

namespace {

constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;
constexpr float kTwoPi = 6.28318530717958647692f;

[[nodiscard]] FloatVec3 NormalizeVec3(float x, float y, float z, FloatVec3 fallback) noexcept {
    const float len = std::sqrt(x * x + y * y + z * z);
    if (len > 1e-5f) {
        return {x / len, y / len, z / len};
    }
    return fallback;
}

void ExtractOrthonormalBasis(
    const FloatMat4* matrix,
    FloatVec3& outX,
    FloatVec3& outY,
    FloatVec3& outZ) noexcept {
    if (matrix) {
        outX = NormalizeVec3(matrix->m[0], matrix->m[4], matrix->m[8], {1.0f, 0.0f, 0.0f});
        outY = NormalizeVec3(matrix->m[1], matrix->m[5], matrix->m[9], {0.0f, 1.0f, 0.0f});
        outZ = NormalizeVec3(matrix->m[2], matrix->m[6], matrix->m[10], {0.0f, 0.0f, 1.0f});
        return;
    }
    outX = {1.0f, 0.0f, 0.0f};
    outY = {0.0f, 1.0f, 0.0f};
    outZ = {0.0f, 0.0f, 1.0f};
}

[[nodiscard]] FloatMat4 ApplyBillboardModeToWorldMatrix(
    const FloatMat4& worldMat,
    const ViewportCamera& camera,
    int billboardMode) noexcept {
    if (billboardMode <= 0) {
        return worldMat;
    }
    const float px = worldMat.m[3];
    const float py = worldMat.m[7];
    const float pz = worldMat.m[11];
    float sx = std::sqrt(worldMat.m[0] * worldMat.m[0] + worldMat.m[4] * worldMat.m[4] + worldMat.m[8] * worldMat.m[8]);
    float sy = std::sqrt(worldMat.m[1] * worldMat.m[1] + worldMat.m[5] * worldMat.m[5] + worldMat.m[9] * worldMat.m[9]);
    float sz = std::sqrt(worldMat.m[2] * worldMat.m[2] + worldMat.m[6] * worldMat.m[6] + worldMat.m[10] * worldMat.m[10]);
    if (sx < 1e-6f) sx = 1.0f;
    if (sy < 1e-6f) sy = 1.0f;
    if (sz < 1e-6f) sz = 1.0f;

    FloatVec3 fwd{0.0f, 0.0f, 1.0f};
    FloatVec3 up{0.0f, 1.0f, 0.0f};
    FloatVec3 right{1.0f, 0.0f, 0.0f};
    if (billboardMode == 1) {
        // HD-2D cylindrical Y-axis billboard
        fwd = NormalizeVec3(camera.position.x - px, 0.0f, camera.position.z - pz, {0.0f, 0.0f, 1.0f});
        right = NormalizeVec3(up.y * fwd.z - up.z * fwd.y, 0.0f, up.x * fwd.y - up.y * fwd.x, {1.0f, 0.0f, 0.0f});
    } else {
        // Full camera-facing spherical billboard
        fwd = NormalizeVec3(camera.position.x - px, camera.position.y - py, camera.position.z - pz, {0.0f, 0.0f, 1.0f});
        const FloatVec3 refUp = (std::fabs(fwd.y) > 0.96f) ? FloatVec3{0.0f, 0.0f, -1.0f} : FloatVec3{0.0f, 1.0f, 0.0f};
        right = NormalizeVec3(
            refUp.y * fwd.z - refUp.z * fwd.y,
            refUp.z * fwd.x - refUp.x * fwd.z,
            refUp.x * fwd.y - refUp.y * fwd.x,
            {1.0f, 0.0f, 0.0f});
        up = NormalizeVec3(
            fwd.y * right.z - fwd.z * right.y,
            fwd.z * right.x - fwd.x * right.z,
            fwd.x * right.y - fwd.y * right.x,
            {0.0f, 1.0f, 0.0f});
    }

    FloatMat4 out = FloatMat4::Identity();
    out.m[0] = right.x * sx; out.m[1] = up.x * sy; out.m[2] = fwd.x * sz; out.m[3] = px;
    out.m[4] = right.y * sx; out.m[5] = up.y * sy; out.m[6] = fwd.y * sz; out.m[7] = py;
    out.m[8] = right.z * sx; out.m[9] = up.z * sy; out.m[10] = fwd.z * sz; out.m[11] = pz;
    return out;
}

[[nodiscard]] FloatColor UnpackMotionArgb(std::uint32_t argb, float mulAlpha = 1.0f) noexcept {
    const float a = static_cast<float>((argb >> 24u) & 0xFFu) * (1.0f / 255.0f) * mulAlpha;
    const float r = static_cast<float>((argb >> 16u) & 0xFFu) * (1.0f / 255.0f);
    const float g = static_cast<float>((argb >> 8u) & 0xFFu) * (1.0f / 255.0f);
    const float b = static_cast<float>(argb & 0xFFu) * (1.0f / 255.0f);
    return FloatColor{r, g, b, std::clamp(a, 0.0f, 1.0f)};
}

[[nodiscard]] bool PointInQuad2D(
    float px, float py,
    float x0, float y0,
    float x1, float y1,
    float x2, float y2,
    float x3, float y3) noexcept {
    auto cross2 = [](float ax, float ay, float bx, float by, float cx, float cy) noexcept {
        return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
    };
    const float c0 = cross2(x0, y0, x1, y1, px, py);
    const float c1 = cross2(x1, y1, x2, y2, px, py);
    const float c2 = cross2(x2, y2, x3, y3, px, py);
    const float c3 = cross2(x3, y3, x0, y0, px, py);
    const bool allPos = (c0 >= -1.0f && c1 >= -1.0f && c2 >= -1.0f && c3 >= -1.0f);
    const bool allNeg = (c0 <= 1.0f && c1 <= 1.0f && c2 <= 1.0f && c3 <= 1.0f);
    return allPos || allNeg;
}

[[nodiscard]] std::string MakeTargetCachePrefix(const LightRhiTarget& target) {
    return std::to_string(reinterpret_cast<std::uintptr_t>(&target)) + "#" +
           std::to_string(target.TargetGeneration()) + ":";
}

[[nodiscard]] std::filesystem::path ResolveAssetPath(
    const std::filesystem::path& assetRoot,
    const std::string& relOrAbs) {
    const std::filesystem::path p(relOrAbs);
    if (assetRoot.empty() || p.is_absolute()) {
        return p;
    }
    return assetRoot / p;
}

void DrawWireBox(
    LightRhiTarget& target,
    const FloatMat4& worldMat,
    const FloatMat4& viewProj,
    const FloatVec3& center,
    const FloatVec3& halfExtents,
    float r, float g, float b, float a,
    bool depthTest,
    std::uint64_t pickId = 0) {
    const float cx = center.x, cy = center.y, cz = center.z;
    const float hx = halfExtents.x, hy = halfExtents.y, hz = halfExtents.z;
    const FloatVec3 corners[8] = {
        {cx - hx, cy - hy, cz - hz}, {cx + hx, cy - hy, cz - hz},
        {cx + hx, cy + hy, cz - hz}, {cx - hx, cy + hy, cz - hz},
        {cx - hx, cy - hy, cz + hz}, {cx + hx, cy - hy, cz + hz},
        {cx + hx, cy + hy, cz + hz}, {cx - hx, cy + hy, cz + hz}};
    Float4 wc[8];
    for (int k = 0; k < 8; ++k) {
        wc[k] = worldMat.TransformVec4(corners[k].x, corners[k].y, corners[k].z, 1.0f);
    }
    static constexpr int edges[12][2] = {
        {0,1},{1,2},{2,3},{3,0},
        {4,5},{5,6},{6,7},{7,4},
        {0,4},{1,5},{2,6},{3,7}};
    for (const auto& ed : edges) {
        target.DrawLine3D(
            wc[ed[0]].x, wc[ed[0]].y, wc[ed[0]].z,
            wc[ed[1]].x, wc[ed[1]].y, wc[ed[1]].z,
            viewProj, r, g, b, a, depthTest, pickId);
    }
}

void DrawCircle3D(
    LightRhiTarget& target,
    const FloatMat4& viewProj,
    const FloatVec3& center,
    const FloatVec3& axisU,
    const FloatVec3& axisV,
    float radius,
    int segments,
    float r, float g, float b, float a,
    bool depthTest,
    std::uint64_t pickId = 0) {
    const int safeSegments = std::max(3, segments);
    for (int s = 0; s < safeSegments; ++s) {
        const float a0 = kTwoPi * static_cast<float>(s) / static_cast<float>(safeSegments);
        const float a1 = kTwoPi * static_cast<float>(s + 1) / static_cast<float>(safeSegments);
        const float c0 = std::cos(a0) * radius, s0 = std::sin(a0) * radius;
        const float c1 = std::cos(a1) * radius, s1 = std::sin(a1) * radius;
        target.DrawLine3D(
            center.x + axisU.x * c0 + axisV.x * s0,
            center.y + axisU.y * c0 + axisV.y * s0,
            center.z + axisU.z * c0 + axisV.z * s0,
            center.x + axisU.x * c1 + axisV.x * s1,
            center.y + axisU.y * c1 + axisV.y * s1,
            center.z + axisU.z * c1 + axisV.z * s1,
            viewProj, r, g, b, a, depthTest, pickId);
    }
}

[[nodiscard]] std::string NormalizeCacheKey(const std::filesystem::path& p) {
    return WorldRenderer::NormalizeAssetCacheKey(p);
}

std::mutex gNormalizedAssetKeyMutex;
std::unordered_map<std::string, std::string> gNormalizedAssetKeyCache;

void ClearNormalizedAssetKeyCache() {
    std::lock_guard<std::mutex> lock(gNormalizedAssetKeyMutex);
    gNormalizedAssetKeyCache.clear();
}

[[nodiscard]] bool CachePathEquals(std::string_view a, std::string_view b) noexcept {
#ifdef _WIN32
    if (a.size() != b.size()) return false;
    for (std::size_t i = 0; i < a.size(); ++i) {
        const unsigned char ca = static_cast<unsigned char>(a[i]);
        const unsigned char cb = static_cast<unsigned char>(b[i]);
        const unsigned char la = (ca >= 'A' && ca <= 'Z') ? static_cast<unsigned char>(ca + ('a' - 'A')) : ca;
        const unsigned char lb = (cb >= 'A' && cb <= 'Z') ? static_cast<unsigned char>(cb + ('a' - 'A')) : cb;
        if (la != lb) return false;
    }
    return true;
#else
    return a == b;
#endif
}

[[nodiscard]] bool CacheKeyMatchesPath(const std::string& cacheKey, const std::string& normPath, bool hasTargetPrefix) {
    if (normPath.empty()) return true;
    std::string_view keyPath(cacheKey);
    if (hasTargetPrefix) {
        const std::size_t hashPos = cacheKey.find('#');
        const std::size_t colonPos = cacheKey.find(':');
        if (hashPos != std::string::npos && colonPos != std::string::npos && hashPos < colonPos) {
            bool digitsPrefix = (hashPos > 0u) && (colonPos > hashPos + 1u);
            for (std::size_t i = 0; i < hashPos && digitsPrefix; ++i) {
                if (cacheKey[i] < '0' || cacheKey[i] > '9') digitsPrefix = false;
            }
            for (std::size_t i = hashPos + 1u; i < colonPos && digitsPrefix; ++i) {
                if (cacheKey[i] < '0' || cacheKey[i] > '9') digitsPrefix = false;
            }
            if (digitsPrefix) {
                keyPath = std::string_view(cacheKey).substr(colonPos + 1u);
            }
        }
    }
    if (CachePathEquals(keyPath, normPath)) return true;
    if (keyPath.size() > normPath.size() + 1u &&
        keyPath[keyPath.size() - normPath.size() - 1u] == '/' &&
        CachePathEquals(keyPath.substr(keyPath.size() - normPath.size()), normPath)) {
        return true;
    }
    return false;
}

} // namespace

void ViewportCamera::Orbit(float deltaYawDeg, float deltaPitchDeg) noexcept {
    if (projection == CameraProjectionKind::Orthographic2D) {
        return;
    }
    const float dx = position.x - target.x;
    const float dy = position.y - target.y;
    const float dz = position.z - target.z;
    const float dist = std::max(0.5f, std::sqrt(dx * dx + dy * dy + dz * dz));

    float yaw = std::atan2(dx, dz) + deltaYawDeg * kDegToRad;
    float pitch = std::asin(std::clamp(dy / dist, -0.98f, 0.98f)) + deltaPitchDeg * kDegToRad;
    pitch = std::clamp(pitch, -1.45f, 1.45f);

    position.x = target.x + dist * std::cos(pitch) * std::sin(yaw);
    position.y = target.y + dist * std::sin(pitch);
    position.z = target.z + dist * std::cos(pitch) * std::cos(yaw);
}

void ViewportCamera::Look(float deltaYawDeg, float deltaPitchDeg) noexcept {
    if (projection == CameraProjectionKind::Orthographic2D) {
        return;
    }
    const float fx = target.x - position.x;
    const float fy = target.y - position.y;
    const float fz = target.z - position.z;
    const float dist = std::max(0.5f, std::sqrt(fx * fx + fy * fy + fz * fz));

    const float yaw = std::atan2(fx, fz) - deltaYawDeg * kDegToRad;
    float pitch = std::asin(std::clamp(fy / dist, -0.98f, 0.98f)) + deltaPitchDeg * kDegToRad;
    pitch = std::clamp(pitch, -1.45f, 1.45f);

    target.x = position.x + dist * std::cos(pitch) * std::sin(yaw);
    target.y = position.y + dist * std::sin(pitch);
    target.z = position.z + dist * std::cos(pitch) * std::cos(yaw);
}

void ViewportCamera::Zoom(float deltaUnits) noexcept {
    if (projection == CameraProjectionKind::Orthographic2D) {
        const float factor = std::pow(0.88f, std::clamp(deltaUnits, -10.0f, 10.0f));
        orthoHalfHeight = std::clamp(orthoHalfHeight * factor, 0.25f, 150.0f);
        return;
    }
    float fx = target.x - position.x;
    float fy = target.y - position.y;
    float fz = target.z - position.z;
    const float dist = std::sqrt(fx * fx + fy * fy + fz * fz);
    if (dist < 1e-4f) return;
    fx /= dist; fy /= dist; fz /= dist;
    const float factor = std::pow(0.86f, std::clamp(deltaUnits, -10.0f, 10.0f));
    const float nextDist = std::clamp(dist * factor, 0.35f, 300.0f);
    position.x = target.x - fx * nextDist;
    position.y = target.y - fy * nextDist;
    position.z = target.z - fz * nextDist;
}

void ViewportCamera::Pan(float dxUnits, float dyUnits) noexcept {
    if (projection == CameraProjectionKind::Orthographic2D) {
        position.x += dxUnits;
        target.x += dxUnits;
        position.y += dyUnits;
        target.y += dyUnits;
        return;
    }
    float fx = target.x - position.x;
    float fy = target.y - position.y;
    float fz = target.z - position.z;
    const float flen = std::sqrt(fx * fx + fy * fy + fz * fz);
    if (flen > 1e-4f) {
        fx /= flen; fy /= flen; fz /= flen;
    } else {
        fx = 0.0f; fy = 0.0f; fz = -1.0f;
    }
    float rx = -fz;
    float ry = 0.0f;
    float rz = fx;
    const float rlen = std::sqrt(rx * rx + rz * rz);
    if (rlen > 1e-4f) {
        rx /= rlen; rz /= rlen;
    } else {
        rx = 1.0f; rz = 0.0f;
    }
    const float ux = ry * fz - rz * fy;
    const float uy = rz * fx - rx * fz;
    const float uz = rx * fy - ry * fx;

    const float mx = rx * dxUnits + ux * dyUnits;
    const float my = ry * dxUnits + uy * dyUnits;
    const float mz = rz * dxUnits + uz * dyUnits;
    position.x += mx;
    position.y += my;
    position.z += mz;
    target.x += mx;
    target.y += my;
    target.z += mz;
}

void ViewportCamera::FocusOn(const FloatVec3& worldCenter, float radius) noexcept {
    const float safeRadius = std::max(0.25f, radius);
    if (projection == CameraProjectionKind::Orthographic2D) {
        position.x = worldCenter.x;
        position.y = worldCenter.y;
        target.x = worldCenter.x;
        target.y = worldCenter.y;
        orthoHalfHeight = std::clamp(safeRadius * 2.0f, 1.5f, 60.0f);
        return;
    }
    float dx = position.x - target.x;
    float dy = position.y - target.y;
    float dz = position.z - target.z;
    const float len = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (len > 1e-4f) {
        dx /= len; dy /= len; dz /= len;
    } else {
        dx = 0.0f; dy = 0.4f; dz = 0.9165f;
    }
    const float dist = std::clamp(safeRadius * 3.2f, 2.5f, 80.0f);
    target = worldCenter;
    position.x = target.x + dx * dist;
    position.y = target.y + dy * dist;
    position.z = target.z + dz * dist;
}

void ViewportCamera::FlyMove(float forwardUnits, float rightUnits, float upUnits) noexcept {
    if (projection == CameraProjectionKind::Orthographic2D) {
        position.x += rightUnits;
        target.x += rightUnits;
        position.y += upUnits + forwardUnits;
        target.y += upUnits + forwardUnits;
        return;
    }
    float fx = target.x - position.x;
    float fy = target.y - position.y;
    float fz = target.z - position.z;
    const float flen = std::sqrt(fx * fx + fy * fy + fz * fz);
    if (flen > 1e-4f) {
        fx /= flen; fy /= flen; fz /= flen;
    } else {
        fx = 0.0f; fy = 0.0f; fz = -1.0f;
    }
    float rx = -fz;
    float rz = fx;
    const float rlen = std::sqrt(rx * rx + rz * rz);
    if (rlen > 1e-4f) {
        rx /= rlen; rz /= rlen;
    } else {
        rx = 1.0f; rz = 0.0f;
    }
    const float mx = fx * forwardUnits + rx * rightUnits;
    const float my = fy * forwardUnits + upUnits;
    const float mz = fz * forwardUnits + rz * rightUnits;
    position.x += mx;
    position.y += my;
    position.z += mz;
    target.x += mx;
    target.y += my;
    target.z += mz;
}

FloatMat4 ViewportCamera::ViewMatrix() const noexcept {
    if (projection == CameraProjectionKind::Orthographic2D) {
        return FloatMat4::LookAt(
            position.x, position.y, 20.0f,
            position.x, position.y, 0.0f,
            0.0f, 1.0f, 0.0f);
    }
    return FloatMat4::LookAt(
        position.x, position.y, position.z,
        target.x, target.y, target.z,
        0.0f, 1.0f, 0.0f);
}

FloatMat4 ViewportCamera::ProjMatrix(float aspect) const noexcept {
    const float safeAspect = aspect > 0.01f ? aspect : 1.0f;
    if (projection == CameraProjectionKind::Orthographic2D) {
        return FloatMat4::Orthographic(
            orthoHalfHeight * safeAspect,
            orthoHalfHeight,
            -100.0f,
            100.0f);
    }
    return FloatMat4::Perspective(fovDegrees * kDegToRad, safeAspect, nearPlane, farPlane);
}

FloatMat4 ViewportCamera::ViewProjMatrix(float aspect) const noexcept {
    return ProjMatrix(aspect).Multiply(ViewMatrix());
}

void GizmoDrawList::AddLine3D(
    const FloatVec3& a,
    const FloatVec3& b,
    const FloatColor& col,
    bool depthTest,
    std::uint64_t pickId) {
    GizmoDrawCommand cmd{};
    cmd.kind = GizmoCommandKind::Line3D;
    cmd.p0 = a;
    cmd.p1 = b;
    cmd.color = col;
    cmd.depthTest = depthTest;
    cmd.pickId = pickId;
    commands.push_back(cmd);
}

void GizmoDrawList::AddLine2D(
    float normX0,
    float normY0,
    float normX1,
    float normY1,
    const FloatColor& col,
    std::uint64_t pickId) {
    GizmoDrawCommand cmd{};
    cmd.kind = GizmoCommandKind::Line2D;
    cmd.p0 = {normX0, normY0, 0.0f};
    cmd.p1 = {normX1, normY1, 0.0f};
    cmd.color = col;
    cmd.depthTest = false;
    cmd.pickId = pickId;
    commands.push_back(cmd);
}

void GizmoDrawList::AddWireBox(
    const FloatMat4& worldMat,
    const FloatVec3& center,
    const FloatVec3& halfExtents,
    const FloatColor& col,
    bool depthTest,
    std::uint64_t pickId) {
    GizmoDrawCommand cmd{};
    cmd.kind = GizmoCommandKind::WireBox;
    cmd.transform = worldMat;
    cmd.p0 = center;
    cmd.p1 = halfExtents;
    cmd.color = col;
    cmd.depthTest = depthTest;
    cmd.pickId = pickId;
    commands.push_back(cmd);
}

void GizmoDrawList::AddWireSphere(
    const FloatVec3& center,
    float radius,
    const FloatColor& col,
    int segments,
    bool depthTest,
    std::uint64_t pickId) {
    GizmoDrawCommand cmd{};
    cmd.kind = GizmoCommandKind::WireSphere;
    cmd.p0 = center;
    cmd.radius = radius;
    cmd.segments = segments;
    cmd.color = col;
    cmd.depthTest = depthTest;
    cmd.pickId = pickId;
    commands.push_back(cmd);
}

void GizmoDrawList::AddWireCircle(
    const FloatVec3& center,
    const FloatVec3& axisU,
    const FloatVec3& axisV,
    float radius,
    const FloatColor& col,
    int segments,
    bool depthTest,
    std::uint64_t pickId) {
    GizmoDrawCommand cmd{};
    cmd.kind = GizmoCommandKind::WireCircle;
    cmd.p0 = center;
    cmd.p1 = axisU;
    cmd.axisV = axisV;
    cmd.radius = radius;
    cmd.segments = segments;
    cmd.color = col;
    cmd.depthTest = depthTest;
    cmd.pickId = pickId;
    commands.push_back(cmd);
}

void GizmoDrawList::AddHandlePoint(
    const FloatVec3& center,
    float worldHalfSize,
    const FloatColor& col,
    bool depthTest,
    std::uint64_t pickId) {
    GizmoDrawCommand cmd{};
    cmd.kind = GizmoCommandKind::HandlePoint3D;
    cmd.p0 = center;
    cmd.radius = worldHalfSize;
    cmd.color = col;
    cmd.depthTest = depthTest;
    cmd.pickId = pickId;
    commands.push_back(cmd);
}

WorldRenderer::WorldRenderer()
    : cubeMesh_(GltfLoader::MakeCubeMesh(1.0f)),
      sphereMesh_(GltfLoader::MakeSphereMesh(0.5f, 12, 20)),
      planeMesh_(GltfLoader::MakePlaneMesh(1.0f)),
      spriteQuadMesh_(GltfLoader::MakeSpriteQuadMesh(1.0f, 1.0f)) {}

const GltfSceneAsset* WorldRenderer::GetOrLoadGltf(const std::filesystem::path& fullPath) {
    const std::string key = NormalizeCacheKey(fullPath);
    const auto it = gltfCache_.find(key);
    if (it != gltfCache_.end()) {
        return it->second.Empty() ? nullptr : &it->second;
    }
    GltfSceneAsset asset;
    (void)GltfLoader::LoadFromFile(fullPath, asset, nullptr);
    auto [insertedIt, _] = gltfCache_.emplace(key, std::move(asset));
    return insertedIt->second.Empty() ? nullptr : &insertedIt->second;
}

const MaterialAsset* WorldRenderer::GetOrLoadMaterial(const std::filesystem::path& fullPath) {
    const std::string key = NormalizeCacheKey(fullPath);
    if (const auto ovIt = liveMaterialOverrides_.find(key); ovIt != liveMaterialOverrides_.end()) {
        return ovIt->second.valid ? &ovIt->second.asset : nullptr;
    }
    const auto it = materialCache_.find(key);
    if (it != materialCache_.end()) {
        return it->second.valid ? &it->second.asset : nullptr;
    }
    CachedMaterialEntry entry{};
    entry.valid = entry.asset.LoadFromFile(fullPath, nullptr);
    auto [insertedIt, _] = materialCache_.emplace(key, std::move(entry));
    return insertedIt->second.valid ? &insertedIt->second.asset : nullptr;
}

const WorldRenderer::CachedTextureMeta& WorldRenderer::GetOrLoadTextureMeta(
    const std::filesystem::path& fullPath) {
    const std::string normKey = NormalizeCacheKey(fullPath);
    std::error_code ec;
    const std::filesystem::path importPath(fullPath.string() + ".import");
    std::int64_t curMtimeNs = 0;
    if (std::filesystem::exists(importPath, ec)) {
        curMtimeNs = std::filesystem::last_write_time(importPath, ec).time_since_epoch().count();
    }
    const auto it = textureMetaCache_.find(normKey);
    if (it != textureMetaCache_.end() && it->second.importMtimeNs == curMtimeNs) {
        return it->second;
    }
    CachedTextureMeta meta{};
    meta.importMtimeNs = curMtimeNs;
    if (it != textureMetaCache_.end()) {
        meta.width = it->second.width;
        meta.height = it->second.height;
    }
    if (TextureLoader::LoadImportMetadataForTexture(fullPath, meta.importMeta)) {
        if (meta.importMeta.texW > 0) meta.width = static_cast<std::uint32_t>(meta.importMeta.texW);
        if (meta.importMeta.texH > 0) meta.height = static_cast<std::uint32_t>(meta.importMeta.texH);
    }
    textureMetaCache_[normKey] = std::move(meta);
    return textureMetaCache_[normKey];
}

const TileSetAsset* WorldRenderer::GetOrLoadTileSet(const std::filesystem::path& fullPath) {
    if (fullPath.empty()) return nullptr;
    const std::string key = NormalizeCacheKey(fullPath);
    std::error_code ec;
    std::int64_t mtimeNs = 0;
    if (std::filesystem::exists(fullPath, ec)) {
        mtimeNs = std::filesystem::last_write_time(fullPath, ec).time_since_epoch().count();
    } else {
        return nullptr;
    }
    const auto it = tileSetCache_.find(key);
    if (it != tileSetCache_.end() && it->second.mtimeNs == mtimeNs) {
        return it->second.valid ? &it->second.asset : nullptr;
    }
    CachedTileSetEntry entry{};
    entry.mtimeNs = mtimeNs;
    entry.valid = entry.asset.LoadFromFile(fullPath, nullptr);
    tileSetCache_[key] = std::move(entry);
    const auto& stored = tileSetCache_[key];
    return stored.valid ? &stored.asset : nullptr;
}

RhiTextureHandle WorldRenderer::GetOrUploadTextureFromFile(
    LightRhiTarget& target,
    const std::filesystem::path& fullPath) {
    const std::string normKey = NormalizeCacheKey(fullPath);
    const std::string key = MakeTargetCachePrefix(target) + normKey;
    const auto it = textureHandleCache_.find(key);
    if (it != textureHandleCache_.end()) {
        if (it->second.handle == kInvalidRhiTexture || target.HasTexture(it->second.handle)) {
            it->second.lastFrame = textureFrame_;
            return it->second.handle;
        }
    }
    (void)GetOrLoadTextureMeta(fullPath);
    auto& meta = textureMetaCache_[normKey];
    TextureImageData img;
    RhiTextureHandle h = kInvalidRhiTexture;
    if (TextureLoader::LoadFromFile(fullPath, img, nullptr) && img.Valid()) {
        meta.width = img.width;
        meta.height = img.height;
        const bool linearFilter = !meta.importMeta.nearestFilter;
        const bool repeatWrap = !meta.importMeta.clampWrap;
        h = target.UploadTexture2D(img.width, img.height, img.rgba.data(), linearFilter, repeatWrap,
            /*keepCpuPixels=*/false);
    }
    textureHandleCache_[key] = {h, textureFrame_};
    return h;
}

RhiTextureHandle WorldRenderer::GetOrUploadTextureImage(
    LightRhiTarget& target,
    const std::string& cacheKey,
    const TextureImageData& img) {
    if (!img.Valid()) return kInvalidRhiTexture;
    const std::string key = MakeTargetCachePrefix(target) + cacheKey;
    const auto it = textureHandleCache_.find(key);
    if (it != textureHandleCache_.end()) {
        if (it->second.handle == kInvalidRhiTexture || target.HasTexture(it->second.handle)) {
            it->second.lastFrame = textureFrame_;
            return it->second.handle;
        }
    }
    const RhiTextureHandle h = target.UploadTexture2D(img.width, img.height, img.rgba.data(), true, true,
        /*keepCpuPixels=*/false);
    textureHandleCache_[key] = {h, textureFrame_};
    return h;
}

void WorldRenderer::TrimTextureCache(LightRhiTarget& target, std::size_t budgetBytes) {
    const std::string prefix = MakeTargetCachePrefix(target);
    const std::string_view targetPrefix(prefix.data(), prefix.find('#') + 1u);
    std::vector<decltype(textureHandleCache_)::iterator> candidates;
    std::size_t bytes = 0u;
    for (auto it = textureHandleCache_.begin(); it != textureHandleCache_.end();) {
        if (it->first.compare(0u, targetPrefix.size(), targetPrefix) != 0) {
            ++it;
            continue;
        }
        if (it->first.compare(0u, prefix.size(), prefix) != 0) {
            // Handles from an earlier RHI generation have already been destroyed by the target.
            it = textureHandleCache_.erase(it);
            continue;
        }
        bytes += target.TextureStorageBytes(it->second.handle);
        if (it->second.lastFrame != textureFrame_) candidates.push_back(it);
        ++it;
    }
    std::sort(candidates.begin(), candidates.end(), [](const auto a, const auto b) {
        return a->second.lastFrame < b->second.lastFrame;
    });
    for (const auto entry : candidates) {
        if (bytes <= budgetBytes) break;
        bytes -= target.TextureStorageBytes(entry->second.handle);
        target.DestroyTexture(entry->second.handle);
        textureHandleCache_.erase(entry);
    }
}

std::string WorldRenderer::GetOrCompileMaterialShader(
    LightRhiTarget& target,
    const std::filesystem::path& fullPath) {
    const std::string normPath = NormalizeCacheKey(fullPath);
    const std::string key = MakeTargetCachePrefix(target) + normPath;
    const auto it = shaderKeyCache_.find(key);
    if (it != shaderKeyCache_.end()) {
        return it->second;
    }
    if (target.HasCustomMaterialShader(normPath)) {
        shaderKeyCache_[key] = normPath;
        return normPath;
    }
    std::string compiledKey;
    std::ifstream in(fullPath, std::ios::binary);
    if (in.is_open()) {
        std::ostringstream ss;
        ss << in.rdbuf();
        const std::string src = ss.str();
        if (target.CompileCustomMaterialShader(normPath, src, nullptr)) {
            compiledKey = normPath;
        }
    }
    shaderKeyCache_[key] = compiledKey;
    return compiledKey;
}

std::shared_ptr<const aero::motion::MotionDocumentOwner> WorldRenderer::GetOrLoadMotionDoc(
    const std::filesystem::path& fullPath) {
    if (fullPath.empty()) return nullptr;
    const std::string key = NormalizeCacheKey(fullPath);
    const auto it = motionDocCache_.find(key);
    if (it != motionDocCache_.end()) {
        return it->second;
    }
    auto owner = std::make_shared<aero::motion::MotionDocumentOwner>();
    if (!aero::motion::DecodeAmobFromFile(fullPath, *owner, nullptr) || !owner->Valid()) {
        motionDocCache_[key] = nullptr;
        return nullptr;
    }
    motionDocCache_[key] = owner;
    return owner;
}

std::shared_ptr<const anim2d::Anim2DControllerAsset> WorldRenderer::GetOrLoadAnim2DAsset(
    const std::filesystem::path& fullPath) {
    if (fullPath.empty()) return nullptr;
    const std::string key = NormalizeCacheKey(fullPath);
    const auto it = anim2dAssetCache_.find(key);
    if (it != anim2dAssetCache_.end()) {
        return it->second;
    }
    auto asset = std::make_shared<anim2d::Anim2DControllerAsset>();
    if (!anim2d::Anim2DControllerAsset::LoadFromFile(fullPath, *asset, nullptr)) {
        anim2dAssetCache_[key] = nullptr;
        return nullptr;
    }
    anim2dAssetCache_[key] = asset;
    return asset;
}

void WorldRenderer::InvalidateMaterialCache(const std::string& assetPath) {
    ++materialCacheRevision_;
    ClearNormalizedAssetKeyCache();
    if (assetPath.empty()) {
        gltfCache_.clear();
        materialCache_.clear();
        shaderKeyCache_.clear();
        motionDocCache_.clear();
        anim2dAssetCache_.clear();
        for (const auto& [_, pe] : previewAnim2DInstances_) {
            previewAnim2DRuntime_.DestroyInstanceDeferred(pe.handle);
        }
        previewAnim2DRuntime_.FlushDeferredDestroys();
        previewAnim2DInstances_.clear();
        textureMetaCache_.clear();
        textureHandleCache_.clear();
        fastAnim2dTexCache_.clear();
        return;
    }
    fastAnim2dTexCache_.clear();
    std::string targetAsset = assetPath;
    if (targetAsset.size() > 7u && targetAsset.substr(targetAsset.size() - 7u) == ".import") {
        targetAsset.resize(targetAsset.size() - 7u);
    }
    const std::string normPath = NormalizeCacheKey(std::filesystem::path(targetAsset));
    for (auto it = gltfCache_.begin(); it != gltfCache_.end();) {
        if (CacheKeyMatchesPath(it->first, normPath, false)) {
            it = gltfCache_.erase(it);
        } else {
            ++it;
        }
    }
    for (auto it = materialCache_.begin(); it != materialCache_.end();) {
        if (CacheKeyMatchesPath(it->first, normPath, false)) {
            it = materialCache_.erase(it);
        } else {
            ++it;
        }
    }
    for (auto it = shaderKeyCache_.begin(); it != shaderKeyCache_.end();) {
        if (CacheKeyMatchesPath(it->first, normPath, true)) {
            it = shaderKeyCache_.erase(it);
        } else {
            ++it;
        }
    }
    for (auto it = textureMetaCache_.begin(); it != textureMetaCache_.end();) {
        if (CacheKeyMatchesPath(it->first, normPath, false)) {
            it = textureMetaCache_.erase(it);
        } else {
            ++it;
        }
    }
    for (auto it = textureHandleCache_.begin(); it != textureHandleCache_.end();) {
        if (CacheKeyMatchesPath(it->first, normPath, true)) {
            it = textureHandleCache_.erase(it);
        } else {
            ++it;
        }
    }
}

void WorldRenderer::SetLiveMaterialOverride(const std::filesystem::path& fullPath, const MaterialAsset& asset) {
    if (fullPath.empty()) return;
    ++materialCacheRevision_;
    const std::string key = NormalizeCacheKey(fullPath);
    CachedMaterialEntry entry{};
    entry.valid = true;
    entry.asset = asset;
    liveMaterialOverrides_[key] = std::move(entry);
    materialCache_.erase(key);
}

void WorldRenderer::ClearLiveMaterialOverride(const std::filesystem::path& fullPath) {
    ++materialCacheRevision_;
    if (fullPath.empty()) {
        liveMaterialOverrides_.clear();
        return;
    }
    const std::string key = NormalizeCacheKey(fullPath);
    liveMaterialOverrides_.erase(key);
    materialCache_.erase(key);
}

std::string WorldRenderer::NormalizeAssetCacheKey(const std::filesystem::path& path) {
    if (path.empty()) return {};
    const std::string rawKey = path.generic_string();
    {
        std::lock_guard<std::mutex> lock(gNormalizedAssetKeyMutex);
        const auto it = gNormalizedAssetKeyCache.find(rawKey);
        if (it != gNormalizedAssetKeyCache.end()) {
            return it->second;
        }
    }
    std::filesystem::path norm;
    if (path.is_absolute()) {
        std::error_code ec;
        norm = std::filesystem::weakly_canonical(path, ec);
        if (ec) norm = path.lexically_normal();
    } else {
        norm = path.lexically_normal();
    }
    std::string out = norm.generic_string();
#ifdef _WIN32
    for (char& ch : out) {
        if (ch >= 'A' && ch <= 'Z') {
            ch = static_cast<char>(ch + ('a' - 'A'));
        }
    }
#endif
    {
        std::lock_guard<std::mutex> lock(gNormalizedAssetKeyMutex);
        if (gNormalizedAssetKeyCache.size() > 8192u) {
            gNormalizedAssetKeyCache.clear();
        }
        gNormalizedAssetKeyCache.emplace(rawKey, out);
    }
    return out;
}

std::string WorldRenderer::CachedMaterialShaderKey(
    const LightRhiTarget& target,
    const std::filesystem::path& fullPath) const {
    const std::string key = MakeTargetCachePrefix(target) + NormalizeAssetCacheKey(fullPath);
    const auto it = shaderKeyCache_.find(key);
    if (it != shaderKeyCache_.end()) {
        return it->second;
    }
    return {};
}

std::vector<std::uint64_t> WorldRenderer::PickEntitiesInRect(
    const LightRhiTarget& target,
    const SceneDocument& document,
    int x0,
    int y0,
    int x1,
    int y1,
    bool skipLocked) {
    std::vector<std::uint64_t> picked = target.PickEntitiesInRect(x0, y0, x1, y1);
    if (!skipLocked || picked.empty()) {
        return picked;
    }
    std::vector<std::uint64_t> filtered;
    filtered.reserve(picked.size());
    for (std::uint64_t id : picked) {
        const EntityRecord* ent = document.FindEntity(id);
        if (ent && ent->locked) {
            continue;
        }
        filtered.push_back(id);
    }
    return filtered;
}

std::vector<std::uint64_t> WorldRenderer::PickEntitiesInRect(
    const LightRhiTarget& target,
    const std::vector<FlattenedEntity>& entities,
    int x0,
    int y0,
    int x1,
    int y1,
    bool skipLocked) {
    std::vector<std::uint64_t> picked = target.PickEntitiesInRect(x0, y0, x1, y1);
    if (!skipLocked || picked.empty()) {
        return picked;
    }
    std::unordered_set<std::uint64_t> lockedIds;
    for (const auto& fe : entities) {
        const std::uint64_t docId = fe.documentEntityId != 0 ? fe.documentEntityId : fe.resolved.id;
        if (docId != 0 && fe.resolved.locked) {
            lockedIds.insert(docId);
        }
    }
    if (lockedIds.empty()) {
        return picked;
    }
    std::vector<std::uint64_t> filtered;
    filtered.reserve(picked.size());
    for (std::uint64_t id : picked) {
        if (lockedIds.count(id) == 0u) {
            filtered.push_back(id);
        }
    }
    return filtered;
}

bool WorldRenderer::RenderPreviewStage(
    LightRhiTarget& target,
    const PreviewStageOptions& options,
    std::string* outError) {
    if (target.Width() == 0u || target.Height() == 0u) {
        if (outError) *outError = "Preview LightRhiTarget is not initialized";
        return false;
    }

    target.SetShadingMode(options.shadingMode);
    target.SetElapsedTime(options.elapsedTimeSec);

    RhiEnvironmentSettings env{};
    env.skyTop[0] = 0.14f; env.skyTop[1] = 0.20f; env.skyTop[2] = 0.30f;
    env.skyHorizon[0] = 0.24f; env.skyHorizon[1] = 0.28f; env.skyHorizon[2] = 0.35f;
    env.groundColor[0] = 0.08f; env.groundColor[1] = 0.09f; env.groundColor[2] = 0.11f;
    env.exposure = 1.05f;
    env.enableTonemapping = true;
    env.useProceduralSky = true;
    target.SetEnvironment(env);

    RhiDirectionalLight sun{};
    sun.dirX = -0.55f;
    sun.dirY = -0.68f;
    sun.dirZ = -0.49f;
    sun.colorR = 1.0f;
    sun.colorG = 0.98f;
    sun.colorB = 0.94f;
    sun.intensity = 1.35f;
    sun.ambientR = 0.18f;
    sun.ambientG = 0.20f;
    sun.ambientB = 0.26f;

    RhiPointLight rimLight{};
    rimLight.posX = 2.2f;
    rimLight.posY = 1.4f;
    rimLight.posZ = -1.8f;
    rimLight.colorR = 0.72f;
    rimLight.colorG = 0.85f;
    rimLight.colorB = 1.0f;
    rimLight.intensity = 1.8f;
    rimLight.range = 10.0f;
    target.SetPointLights(&rimLight, 1u);
    target.SetSpotLights(nullptr, 0u);

    auto applyMaterialAsset = [&](const MaterialAsset& amat, RhiMaterial& mat) {
        mat.baseColor[0] = amat.albedo.r;
        mat.baseColor[1] = amat.albedo.g;
        mat.baseColor[2] = amat.albedo.b;
        mat.baseColor[3] = amat.albedo.a;
        mat.metallic = amat.metallic;
        mat.roughness = amat.roughness;
        mat.emissiveColor[0] = amat.emissive.r;
        mat.emissiveColor[1] = amat.emissive.g;
        mat.emissiveColor[2] = amat.emissive.b;
        mat.doubleSided = amat.doubleSided;
        mat.alphaBlend = amat.alphaBlend;
        mat.unlit = amat.unlit;
        if (!amat.baseColorTexPath.empty()) {
            mat.baseColorTex = GetOrUploadTextureFromFile(target, ResolveAssetPath(options.assetRootDir, amat.baseColorTexPath));
        }
        if (!amat.normalTexPath.empty()) {
            mat.normalTex = GetOrUploadTextureFromFile(target, ResolveAssetPath(options.assetRootDir, amat.normalTexPath));
        }
        if (!amat.metallicRoughnessTexPath.empty()) {
            mat.metallicRoughnessTex = GetOrUploadTextureFromFile(target, ResolveAssetPath(options.assetRootDir, amat.metallicRoughnessTexPath));
        }
        if (!amat.emissiveTexPath.empty()) {
            mat.emissiveTex = GetOrUploadTextureFromFile(target, ResolveAssetPath(options.assetRootDir, amat.emissiveTexPath));
        }
        if (!amat.customShaderGraphPath.empty()) {
            mat.customShaderKey = GetOrCompileMaterialShader(target, ResolveAssetPath(options.assetRootDir, amat.customShaderGraphPath));
        }
    };

    const float aspect = static_cast<float>(target.Width()) / static_cast<float>(target.Height());
    const float yawRad = options.yawDegrees * kDegToRad;
    const float pitchRad = std::clamp(options.pitchDegrees, -75.0f, 75.0f) * kDegToRad;
    const float distScale = std::max(0.25f, options.distanceScale);

    if (options.subject == PreviewSubjectKind::GltfAsset) {
        const std::filesystem::path fullPath = ResolveAssetPath(options.assetRootDir, options.gltfPath.generic_string());
        const GltfSceneAsset* gltf = GetOrLoadGltf(fullPath);
        if (!gltf || gltf->Empty()) {
            if (outError) *outError = "Failed to load glTF preview asset: " + fullPath.generic_string();
            return false;
        }

        // Compute world-space AABB across all drawn nodes for auto-framing
        float minX = 1e9f, minY = 1e9f, minZ = 1e9f;
        float maxX = -1e9f, maxY = -1e9f, maxZ = -1e9f;
        bool anyBounds = false;
        auto expandBounds = [&](const MeshData& m, const FloatMat4& wm) {
            for (int cx = 0; cx < 2; ++cx) {
                for (int cy = 0; cy < 2; ++cy) {
                    for (int cz = 0; cz < 2; ++cz) {
                        const Float4 wp = wm.TransformVec4(
                            cx ? m.boundsMax[0] : m.boundsMin[0],
                            cy ? m.boundsMax[1] : m.boundsMin[1],
                            cz ? m.boundsMax[2] : m.boundsMin[2],
                            1.0f);
                        minX = std::min(minX, wp.x); minY = std::min(minY, wp.y); minZ = std::min(minZ, wp.z);
                        maxX = std::max(maxX, wp.x); maxY = std::max(maxY, wp.y); maxZ = std::max(maxZ, wp.z);
                        anyBounds = true;
                    }
                }
            }
        };

        bool hasNodes = false;
        for (std::size_t ni = 0; ni < gltf->nodes.size(); ++ni) {
            const int mi = gltf->nodes[ni].meshIndex;
            if (mi < 0 || static_cast<std::size_t>(mi) >= gltf->meshes.size()) continue;
            expandBounds(gltf->meshes[static_cast<std::size_t>(mi)], gltf->ComputeNodeWorldMatrix(ni));
            hasNodes = true;
        }
        if (!hasNodes) {
            for (const auto& gm : gltf->meshes) {
                expandBounds(gm, FloatMat4::Identity());
            }
        }

        FloatVec3 center{0.0f, 0.0f, 0.0f};
        float radius = 1.0f;
        if (anyBounds) {
            center = {(minX + maxX) * 0.5f, (minY + maxY) * 0.5f, (minZ + maxZ) * 0.5f};
            const float dx = (maxX - minX) * 0.5f;
            const float dy = (maxY - minY) * 0.5f;
            const float dz = (maxZ - minZ) * 0.5f;
            radius = std::max(1e-4f, std::sqrt(dx * dx + dy * dy + dz * dz));
        }

        const float dist = radius * 2.5f * distScale;
        const float camX = center.x + dist * std::cos(pitchRad) * std::sin(yawRad);
        const float camY = center.y + dist * std::sin(pitchRad);
        const float camZ = center.z + dist * std::cos(pitchRad) * std::cos(yawRad);
        const FloatMat4 view = FloatMat4::LookAt(camX, camY, camZ, center.x, center.y, center.z, 0.0f, 1.0f, 0.0f);
        const float zNear = std::max(1e-5f, radius * 0.02f);
        const float zFar = std::max(1.0f, dist * 10.0f);
        const FloatMat4 proj = FloatMat4::Perspective(45.0f * kDegToRad, aspect, zNear, zFar);
        const FloatMat4 viewProj = proj.Multiply(view);

        const std::string gltfKey = NormalizeCacheKey(fullPath);
        RhiMaterial overrideMat{};
        bool hasOverrideMat = false;
        if (options.material) {
            applyMaterialAsset(*options.material, overrideMat);
            hasOverrideMat = true;
        } else if (!options.materialPath.empty()) {
            const std::filesystem::path mFull = ResolveAssetPath(options.assetRootDir, options.materialPath.generic_string());
            if (const MaterialAsset* amat = GetOrLoadMaterial(mFull)) {
                applyMaterialAsset(*amat, overrideMat);
                hasOverrideMat = true;
            }
        }

        target.BeginFrame(0.10f, 0.13f, 0.19f, 0.05f, 0.06f, 0.09f);
        auto drawGltfMesh = [&](const MeshData& mesh, const FloatMat4& wm) {
            if (mesh.vertices.empty() || mesh.indices.empty()) return;
            RhiMaterial drawMat = hasOverrideMat ? overrideMat : mesh.defaultMaterial;
            if (!hasOverrideMat) {
                auto bindTex = [&](int texIdx) -> RhiTextureHandle {
                    const GltfTextureImage* gImg = gltf->ResolveTextureImage(texIdx);
                    if (!gImg || !gImg->image.Valid()) return kInvalidRhiTexture;
                    const int imgIdx = gltf->textures[static_cast<std::size_t>(texIdx)].sourceImageIndex;
                    return GetOrUploadTextureImage(target, gltfKey + "#img" + std::to_string(imgIdx), gImg->image);
                };
                drawMat.baseColorTex = bindTex(mesh.baseColorTextureIndex);
                drawMat.normalTex = bindTex(mesh.normalTextureIndex);
                drawMat.metallicRoughnessTex = bindTex(mesh.metallicRoughnessTextureIndex);
                drawMat.emissiveTex = bindTex(mesh.emissiveTextureIndex);
            }
            target.DrawIndexedTriangles(
                mesh.vertices.data(), mesh.vertices.size(),
                mesh.indices.data(), mesh.indices.size(),
                wm, viewProj, drawMat, sun, camX, camY, camZ, 1u);
        };

        if (hasNodes) {
            for (std::size_t ni = 0; ni < gltf->nodes.size(); ++ni) {
                const int mi = gltf->nodes[ni].meshIndex;
                if (mi < 0 || static_cast<std::size_t>(mi) >= gltf->meshes.size()) continue;
                drawGltfMesh(gltf->meshes[static_cast<std::size_t>(mi)], gltf->ComputeNodeWorldMatrix(ni));
            }
        } else {
            for (const auto& gm : gltf->meshes) {
                drawGltfMesh(gm, FloatMat4::Identity());
            }
        }
        target.EndFrame();
        return true;
    }

    // Material Sphere / Cube / Plane preview
    RhiMaterial mat{};
    if (options.material) {
        applyMaterialAsset(*options.material, mat);
    } else if (!options.materialPath.empty()) {
        const std::filesystem::path mFull = ResolveAssetPath(options.assetRootDir, options.materialPath.generic_string());
        const MaterialAsset* amat = GetOrLoadMaterial(mFull);
        if (!amat) {
            if (outError) *outError = "Failed to load preview material: " + mFull.generic_string();
            return false;
        }
        applyMaterialAsset(*amat, mat);
    }

    const MeshData* previewMesh = &sphereMesh_;
    FloatMat4 model = FloatMat4::Trs(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.8f, 1.8f, 1.8f);
    if (options.subject == PreviewSubjectKind::MaterialCube) {
        previewMesh = &cubeMesh_;
        model = FloatMat4::Trs(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.15f, 1.15f, 1.15f);
    } else if (options.subject == PreviewSubjectKind::MaterialPlane) {
        previewMesh = &planeMesh_;
        model = FloatMat4::Trs(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.3f, 1.3f, 1.3f);
    }

    const float dist = 2.65f * distScale;
    const float camX = dist * std::cos(pitchRad) * std::sin(yawRad);
    const float camY = dist * std::sin(pitchRad);
    const float camZ = dist * std::cos(pitchRad) * std::cos(yawRad);
    const FloatMat4 view = FloatMat4::LookAt(camX, camY, camZ, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f);
    const FloatMat4 proj = FloatMat4::Perspective(45.0f * kDegToRad, aspect, 0.1f, 50.0f);
    const FloatMat4 viewProj = proj.Multiply(view);

    target.BeginFrame(0.09f, 0.11f, 0.16f, 0.04f, 0.05f, 0.08f);
    target.DrawIndexedTriangles(
        previewMesh->vertices.data(), previewMesh->vertices.size(),
        previewMesh->indices.data(), previewMesh->indices.size(),
        model, viewProj, mat, sun, camX, camY, camZ, 1u);
    target.EndFrame();
    return true;
}

void WorldRenderer::RenderDocument(
    LightRhiTarget& target,
    const SceneDocument& document,
    const ViewportCamera& camera,
    const WorldRenderOptions& options,
    const PrefabResolverFn& resolver) {
    const std::vector<FlattenedEntity> flat = document.Flatten(resolver);
    RenderFlattenedScene(target, flat, camera, options);
}

void WorldRenderer::RenderFlattenedScene(
    LightRhiTarget& target,
    const std::vector<FlattenedEntity>& entities,
    const ViewportCamera& camera,
    const WorldRenderOptions& options) {
    if (target.Width() == 0 || target.Height() == 0) return;

    ++textureFrame_;
    target.SetShadingMode(options.shadingMode);
    target.SetElapsedTime(options.elapsedTimeSec);

    const float aspect = static_cast<float>(target.Width()) / static_cast<float>(target.Height());
    const FloatMat4 viewProj = camera.ViewProjMatrix(aspect);

    // Build parent lookup & world matrices
    std::unordered_map<std::uint64_t, std::size_t> idMap;
    idMap.reserve(entities.size());
    for (std::size_t i = 0; i < entities.size(); ++i) {
        idMap[entities[i].resolved.id] = i;
    }

    auto isActiveHierarchy = [&](std::size_t idx) -> bool {
        std::size_t cur = idx;
        int guard = 0;
        while (guard++ < 128) {
            if (!entities[cur].resolved.active) return false;
            const std::uint64_t pid = entities[cur].resolved.parentId;
            if (pid == 0) return true;
            const auto pIt = idMap.find(pid);
            if (pIt == idMap.end()) return true;
            cur = pIt->second;
        }
        return true;
    };

    auto worldMatrixOf = [&](std::size_t idx) -> FloatMat4 {
        FloatMat4 m = entities[idx].resolved.localTransform.ToMatrix();
        std::uint64_t pid = entities[idx].resolved.parentId;
        int guard = 0;
        while (pid != 0 && guard++ < 128) {
            const auto pIt = idMap.find(pid);
            if (pIt == idMap.end()) break;
            m = entities[pIt->second].resolved.localTransform.ToMatrix().Multiply(m);
            pid = entities[pIt->second].resolved.parentId;
        }
        return m;
    };

    auto resolveAncestorGrid = [&](std::size_t idx) -> const TilemapGrid* {
        std::uint64_t pid = entities[idx].resolved.parentId;
        int guard = 0;
        while (pid != 0 && guard++ < 128) {
            const auto pIt = idMap.find(pid);
            if (pIt == idMap.end()) break;
            const auto& pe = entities[pIt->second].resolved;
            if (pe.tilemapGrid.has_value()) return &(*pe.tilemapGrid);
            pid = pe.parentId;
        }
        return nullptr;
    };

    // Extract active WorldEnvironment, DirectionalLight3D, PointLight3D (up to 8), SpotLight3D (up to 4)
    RhiEnvironmentSettings envSettings{};
    envSettings.useProceduralSky = false;
    envSettings.enableTonemapping = true;
    bool hasWorldEnv = false;

    RhiDirectionalLight sun{};
    bool hasDirLight = false;
    std::vector<RhiPointLight> pointLights;
    std::vector<RhiSpotLight> spotLights;
    std::vector<PointLight2DInstance> lights2D;

    for (std::size_t i = 0; i < entities.size(); ++i) {
        if (!isActiveHierarchy(i)) continue;
        const EntityRecord& e = entities[i].resolved;

        if (!hasWorldEnv && e.worldEnvironment.has_value()) {
            const auto& we = *e.worldEnvironment;
            envSettings.skyTop[0] = we.skyTop.r;
            envSettings.skyTop[1] = we.skyTop.g;
            envSettings.skyTop[2] = we.skyTop.b;
            envSettings.skyHorizon[0] = we.skyHorizon.r;
            envSettings.skyHorizon[1] = we.skyHorizon.g;
            envSettings.skyHorizon[2] = we.skyHorizon.b;
            envSettings.groundColor[0] = we.groundColor.r;
            envSettings.groundColor[1] = we.groundColor.g;
            envSettings.groundColor[2] = we.groundColor.b;
            envSettings.fogColor[0] = we.fogColor.r;
            envSettings.fogColor[1] = we.fogColor.g;
            envSettings.fogColor[2] = we.fogColor.b;
            envSettings.fogDensity = we.fogDensity;
            envSettings.exposure = we.exposure;
            envSettings.iblIntensity = we.iblIntensity;
            envSettings.enableBloom = we.enableBloom;
            envSettings.bloomThreshold = we.bloomThreshold;
            envSettings.bloomIntensity = we.bloomIntensity;
            envSettings.enableSsao = we.enableSsao;
            envSettings.ssaoIntensity = we.ssaoIntensity;
            envSettings.enableFxaa = we.enableFxaa;
            envSettings.enableTonemapping = true;
            envSettings.useProceduralSky = true;
            hasWorldEnv = true;
        }
        if (!hasDirLight && e.dirLight3D.has_value()) {
            const FloatMat4 wm = worldMatrixOf(i);
            const Float4 fwd = wm.TransformVec4(0.0f, -0.7f, -0.7f, 0.0f);
            sun.dirX = fwd.x;
            sun.dirY = fwd.y;
            sun.dirZ = fwd.z;
            sun.colorR = e.dirLight3D->color.r;
            sun.colorG = e.dirLight3D->color.g;
            sun.colorB = e.dirLight3D->color.b;
            sun.intensity = e.dirLight3D->intensity;
            sun.castShadows = e.dirLight3D->castShadows;
            sun.csmCascades = static_cast<std::uint32_t>(std::clamp(e.dirLight3D->csmCascades, 1, 2));
            sun.csmSplitRatio = e.dirLight3D->csmSplitRatio;
            sun.shadowOrthoExtent = e.dirLight3D->shadowOrthoExtent;
            hasDirLight = true;
        }
        if (e.pointLight3D.has_value() && pointLights.size() < kMaxRhiPointLights) {
            const FloatMat4 wm = worldMatrixOf(i);
            const Float4 wp = wm.TransformVec4(0.0f, 0.0f, 0.0f, 1.0f);
            RhiPointLight pl{};
            pl.posX = wp.x; pl.posY = wp.y; pl.posZ = wp.z;
            pl.colorR = e.pointLight3D->color.r;
            pl.colorG = e.pointLight3D->color.g;
            pl.colorB = e.pointLight3D->color.b;
            pl.intensity = e.pointLight3D->intensity;
            pl.range = e.pointLight3D->range;
            pl.castShadows = e.pointLight3D->castShadows;
            pointLights.push_back(pl);
        }
        if (e.spotLight3D.has_value() && spotLights.size() < kMaxRhiSpotLights) {
            const FloatMat4 wm = worldMatrixOf(i);
            const Float4 wp = wm.TransformVec4(0.0f, 0.0f, 0.0f, 1.0f);
            const Float4 dir = wm.TransformVec4(0.0f, -1.0f, 0.0f, 0.0f);
            const FloatVec3 nd = NormalizeVec3(dir.x, dir.y, dir.z, {0.0f, -1.0f, 0.0f});
            RhiSpotLight sl{};
            sl.posX = wp.x; sl.posY = wp.y; sl.posZ = wp.z;
            sl.dirX = nd.x; sl.dirY = nd.y; sl.dirZ = nd.z;
            sl.colorR = e.spotLight3D->color.r;
            sl.colorG = e.spotLight3D->color.g;
            sl.colorB = e.spotLight3D->color.b;
            sl.intensity = e.spotLight3D->intensity;
            sl.range = e.spotLight3D->range;
            sl.innerConeDeg = e.spotLight3D->innerConeDeg;
            sl.outerConeDeg = e.spotLight3D->outerConeDeg;
            spotLights.push_back(sl);
        }
        if (e.pointLight2D.has_value() && lights2D.size() < 16u) {
            const FloatMat4 wm = worldMatrixOf(i);
            const Float4 wp = wm.TransformVec4(0.0f, 0.0f, 0.0f, 1.0f);
            PointLight2DInstance l2{};
            l2.worldPos = {wp.x, wp.y, wp.z + e.pointLight2D->heightZ};
            l2.color = e.pointLight2D->color;
            l2.intensity = e.pointLight2D->intensity;
            l2.radius = e.pointLight2D->radius;
            lights2D.push_back(l2);
        }
    }

    target.SetEnvironment(envSettings);
    target.SetPointLights(pointLights.data(), pointLights.size());
    target.SetSpotLights(spotLights.data(), spotLights.size());

    // Helper to iterate a mesh entity's sub-draws (including glTF multi-node hierarchy & skeletal skinning!)
    std::vector<GltfNodeData> animPoseA;
    std::vector<GltfNodeData> animPoseB;
    std::vector<GltfNodeData> animPoseFinal;
    std::vector<FloatMat4> skinJointPalette;

    auto forEachMeshSubDraw = [&](std::size_t entIdx, const FloatMat4& entityWorldMat, auto&& fn) {
        const EntityRecord& e = entities[entIdx].resolved;
        const std::uint64_t entKeyId = entities[entIdx].documentEntityId != 0 ? entities[entIdx].documentEntityId : e.id;
        if (e.mesh3D->primitive == MeshPrimitiveKind::Sphere) {
            fn(&sphereMesh_, entityWorldMat, nullptr, std::string{}, static_cast<const FloatMat4*>(nullptr), std::size_t{0u});
        } else if (e.mesh3D->primitive == MeshPrimitiveKind::Plane) {
            fn(&planeMesh_, entityWorldMat, nullptr, std::string{}, static_cast<const FloatMat4*>(nullptr), std::size_t{0u});
        } else if (e.mesh3D->primitive == MeshPrimitiveKind::ExternalGltf && !e.mesh3D->meshPath.empty()) {
            const std::filesystem::path fullPath = ResolveAssetPath(options.assetRootDir, e.mesh3D->meshPath);
            if (const GltfSceneAsset* gltf = GetOrLoadGltf(fullPath); gltf && !gltf->meshes.empty()) {
                const std::string gltfKey = fullPath.generic_string();
                const std::vector<GltfNodeData>* activeNodes = &gltf->nodes;
                if (!gltf->animations.empty()) {
                    if (options.liveAnimator3DOverrides != nullptr) {
                        const auto ovIt = options.liveAnimator3DOverrides->find(entKeyId);
                        if (ovIt != options.liveAnimator3DOverrides->end()) {
                            const auto& ov = ovIt->second;
                            const int clipB = gltf->FindAnimationClipIndex(ov.clipName);
                            gltf->EvaluateAnimationPose(clipB, ov.currentTimeSec, ov.loop, animPoseB);
                            if (ov.blendAlpha < 0.999f && !ov.prevClipName.empty()) {
                                const int clipA = gltf->FindAnimationClipIndex(ov.prevClipName);
                                gltf->EvaluateAnimationPose(clipA, ov.prevTimeSec, ov.prevLoop, animPoseA);
                                GltfSceneAsset::BlendAnimationPoses(animPoseA, animPoseB, ov.blendAlpha, animPoseFinal);
                                activeNodes = &animPoseFinal;
                            } else {
                                activeNodes = &animPoseB;
                            }
                        }
                    }
                    if (activeNodes == &gltf->nodes && e.animator3D.has_value() && e.animator3D->playing) {
                        const int clipIdx = gltf->FindAnimationClipIndex(e.animator3D->clipName);
                        if (clipIdx >= 0) {
                            gltf->EvaluateAnimationPose(
                                clipIdx,
                                options.elapsedTimeSec * e.animator3D->speed,
                                e.animator3D->loop,
                                animPoseFinal);
                            activeNodes = &animPoseFinal;
                        }
                    }
                }

                bool drewNode = false;
                for (std::size_t ni = 0; ni < activeNodes->size(); ++ni) {
                    const GltfNodeData& nd = (*activeNodes)[ni];
                    const int mi = nd.meshIndex;
                    if (mi < 0 || static_cast<std::size_t>(mi) >= gltf->meshes.size()) continue;
                    const MeshData& gm = gltf->meshes[static_cast<std::size_t>(mi)];
                    if (nd.skinIndex >= 0 && gm.IsSkinned()) {
                        gltf->ComputeSkinMatrixPalette(nd.skinIndex, *activeNodes, skinJointPalette);
                        if (!skinJointPalette.empty()) {
                            fn(&gm, entityWorldMat, gltf, gltfKey, skinJointPalette.data(), skinJointPalette.size());
                            drewNode = true;
                            continue;
                        }
                    }
                    const FloatMat4 nodeWorld = entityWorldMat.Multiply(GltfSceneAsset::ComputePoseNodeWorldMatrix(*activeNodes, ni));
                    fn(&gm, nodeWorld, gltf, gltfKey, static_cast<const FloatMat4*>(nullptr), std::size_t{0u});
                    drewNode = true;
                }
                if (!drewNode) {
                    for (const auto& gm : gltf->meshes) {
                        if (!gltf->skins.empty() && gm.IsSkinned()) {
                            gltf->ComputeSkinMatrixPalette(0, *activeNodes, skinJointPalette);
                            fn(&gm, entityWorldMat, gltf, gltfKey, skinJointPalette.data(), skinJointPalette.size());
                        } else {
                            fn(&gm, entityWorldMat, gltf, gltfKey, static_cast<const FloatMat4*>(nullptr), std::size_t{0u});
                        }
                    }
                }
                return;
            }
            fn(&cubeMesh_, entityWorldMat, nullptr, std::string{}, static_cast<const FloatMat4*>(nullptr), std::size_t{0u});
        } else {
            fn(&cubeMesh_, entityWorldMat, nullptr, std::string{}, static_cast<const FloatMat4*>(nullptr), std::size_t{0u});
        }
    };

    // 0. Directional / Cascaded Shadow Map (CSM) Pass (before main color pass)
    if (options.enableShadows && sun.castShadows &&
        camera.projection == CameraProjectionKind::Perspective3D &&
        options.shadingMode == RhiShadingMode::Lit) {
        auto submitAllShadowCasters = [&]() {
            for (std::size_t i = 0; i < entities.size(); ++i) {
                const EntityRecord& e = entities[i].resolved;
                if (!e.mesh3D.has_value() || !isActiveHierarchy(i) || e.mesh3D->unlit) continue;
                const FloatMat4 worldMat = worldMatrixOf(i);
                forEachMeshSubDraw(i, worldMat, [&](
                    const MeshData* meshPtr,
                    const FloatMat4& drawMat,
                    const GltfSceneAsset*,
                    const std::string&,
                    const FloatMat4* joints,
                    std::size_t jointCount) {
                    if (!meshPtr || meshPtr->vertices.empty() || meshPtr->indices.empty()) return;
                    if (joints != nullptr && jointCount > 0u && meshPtr->IsSkinned()) {
                        target.DrawSkinnedShadowCaster(
                            meshPtr->vertices.data(), meshPtr->skinWeights.data(), meshPtr->vertices.size(),
                            meshPtr->indices.data(), meshPtr->indices.size(),
                            drawMat, joints, jointCount);
                    } else {
                        target.DrawShadowCaster(
                            meshPtr->vertices.data(), meshPtr->vertices.size(),
                            meshPtr->indices.data(), meshPtr->indices.size(),
                            drawMat);
                    }
                });
            }
        };

        const std::uint32_t cascadeCount = (target.BackendKind() == LightRhiBackendKind::OpenGL33)
            ? 1u
            : std::clamp<std::uint32_t>(sun.csmCascades, 1u, kMaxRhiShadowCascades);
        if (cascadeCount >= 2u) {
            const float nearExt = std::max(4.0f, sun.shadowOrthoExtent * std::clamp(sun.csmSplitRatio, 0.15f, 0.85f));
            const float farExt = std::max(nearExt * 2.2f, sun.shadowOrthoExtent * 1.85f);
            target.BeginShadowCascadePass(0u, 2u, sun, camera.target.x, camera.target.y, camera.target.z, nearExt);
            submitAllShadowCasters();
            target.EndShadowPass();

            target.BeginShadowCascadePass(1u, 2u, sun, camera.target.x, camera.target.y, camera.target.z, farExt);
            submitAllShadowCasters();
            target.EndShadowPass();
        } else {
            target.BeginShadowPass(sun, camera.target.x, camera.target.y, camera.target.z);
            submitAllShadowCasters();
            target.EndShadowPass();
        }
    }

    if (camera.projection == CameraProjectionKind::Orthographic2D) {
        target.BeginFrame(0.06f, 0.09f, 0.16f, 0.09f, 0.14f, 0.23f);
    } else {
        target.BeginFrame(0.08f, 0.12f, 0.21f, 0.15f, 0.20f, 0.28f);
    }

    bool hasTilemap2D = false;
    if (options.drawWorldGrid && camera.projection == CameraProjectionKind::Orthographic2D) {
        for (std::size_t i = 0; i < entities.size(); ++i) {
            if (entities[i].resolved.tilemapGrid.has_value() ||
                entities[i].resolved.tilemap2D.has_value() ||
                entities[i].resolved.tilemapLayer.has_value()) {
                hasTilemap2D = true;
                break;
            }
        }
    }

    // World Grid (suppressed on 2D Tilemap scenes; active brush draws local Godot-style grid)
    if (options.drawWorldGrid) {
        if (camera.projection == CameraProjectionKind::Orthographic2D) {
          if (!hasTilemap2D) {
            const float halfH = std::max(0.25f, camera.orthoHalfHeight);
            const float halfW = halfH * std::max(0.2f, aspect);
            float gridStep = 1.0f;
            if (halfH > 48.0f) gridStep = 8.0f;
            else if (halfH > 24.0f) gridStep = 4.0f;
            else if (halfH > 12.0f) gridStep = 2.0f;

            const float minX = camera.position.x - halfW;
            const float maxX = camera.position.x + halfW;
            const float minY = camera.position.y - halfH;
            const float maxY = camera.position.y + halfH;
            const int gxMin = static_cast<int>(std::floor(minX / gridStep)) - 1;
            const int gxMax = static_cast<int>(std::ceil(maxX / gridStep)) + 1;
            const int gyMin = static_cast<int>(std::floor(minY / gridStep)) - 1;
            const int gyMax = static_cast<int>(std::ceil(maxY / gridStep)) + 1;

            for (int gx = gxMin; gx <= gxMax; ++gx) {
                const float x = static_cast<float>(gx) * gridStep;
                const bool isAxis = (gx == 0);
                const bool isMajor = (!isAxis && (gx % 4 == 0));
                const float r = isAxis ? 0.28f : (isMajor ? 0.40f : 0.32f);
                const float g = isAxis ? 0.78f : (isMajor ? 0.50f : 0.42f);
                const float b = isAxis ? 0.48f : (isMajor ? 0.68f : 0.58f);
                const float a = isAxis ? 0.62f : (isMajor ? 0.28f : 0.14f);
                target.DrawLine3D(x, minY, -0.05f, x, maxY, -0.05f, viewProj, r, g, b, a);
            }
            for (int gy = gyMin; gy <= gyMax; ++gy) {
                const float y = static_cast<float>(gy) * gridStep;
                const bool isAxis = (gy == 0);
                const bool isMajor = (!isAxis && (gy % 4 == 0));
                const float r = isAxis ? 0.88f : (isMajor ? 0.40f : 0.32f);
                const float g = isAxis ? 0.34f : (isMajor ? 0.50f : 0.42f);
                const float b = isAxis ? 0.40f : (isMajor ? 0.68f : 0.58f);
                const float a = isAxis ? 0.62f : (isMajor ? 0.28f : 0.14f);
                target.DrawLine3D(minX, y, -0.05f, maxX, y, -0.05f, viewProj, r, g, b, a);
            }
          }
        } else {
            constexpr int kGridHalfExtent = 18;
            const float maxExtent = static_cast<float>(kGridHalfExtent);
            for (int g = -kGridHalfExtent; g <= kGridHalfExtent; ++g) {
                const float gf = static_cast<float>(g);
                if (g == 0) {
                    target.DrawLine3D(-maxExtent, 0.0f, 0.0f, maxExtent, 0.0f, 0.0f, viewProj, 0.94f, 0.32f, 0.38f, 0.78f);
                    target.DrawLine3D(0.0f, 0.0f, -maxExtent, 0.0f, 0.0f, maxExtent, viewProj, 0.28f, 0.56f, 0.96f, 0.78f);
                } else {
                    const float distRatio = std::fabs(gf) / maxExtent;
                    const float fade = std::max(0.05f, (1.0f - distRatio * distRatio));
                    const bool isMajor = (g % 5 == 0);
                    const float baseAlpha = (isMajor ? 0.36f : 0.19f) * fade;
                    const float r = isMajor ? 0.36f : 0.28f;
                    const float gr = isMajor ? 0.44f : 0.35f;
                    const float b = isMajor ? 0.58f : 0.46f;
                    target.DrawLine3D(-maxExtent, 0.0f, gf, maxExtent, 0.0f, gf, viewProj, r, gr, b, baseAlpha);
                    target.DrawLine3D(gf, 0.0f, -maxExtent, gf, 0.0f, maxExtent, viewProj, r, gr, b, baseAlpha);
                }
            }
        }
    }

    // 1. 3D Meshes (Primitives, glTF Multi-Node + Textures, and .amat Materials)
    for (std::size_t i = 0; i < entities.size(); ++i) {
        const EntityRecord& e = entities[i].resolved;
        if (!e.mesh3D.has_value() || !isActiveHierarchy(i)) continue;

        const FloatMat4 worldMat = worldMatrixOf(i);
        const std::uint64_t pickId = entities[i].documentEntityId != 0 ? entities[i].documentEntityId : e.id;

        RhiMaterial baseMat{};
        baseMat.baseColor[0] = e.mesh3D->albedo.r;
        baseMat.baseColor[1] = e.mesh3D->albedo.g;
        baseMat.baseColor[2] = e.mesh3D->albedo.b;
        baseMat.baseColor[3] = e.mesh3D->albedo.a;
        baseMat.metallic = e.mesh3D->metallic;
        baseMat.roughness = e.mesh3D->roughness;
        baseMat.unlit = e.mesh3D->unlit;
        baseMat.stylizedToon = e.mesh3D->stylizedToon;
        baseMat.toonSteps = e.mesh3D->toonSteps;
        baseMat.rimStrength = e.mesh3D->rimStrength;

        bool hasCustomAmat = false;
        if (!e.mesh3D->materialPath.empty()) {
            const std::filesystem::path matFullPath = ResolveAssetPath(options.assetRootDir, e.mesh3D->materialPath);
            if (const MaterialAsset* amat = GetOrLoadMaterial(matFullPath)) {
                hasCustomAmat = true;
                baseMat.baseColor[0] = amat->albedo.r;
                baseMat.baseColor[1] = amat->albedo.g;
                baseMat.baseColor[2] = amat->albedo.b;
                baseMat.baseColor[3] = amat->albedo.a;
                baseMat.metallic = amat->metallic;
                baseMat.roughness = amat->roughness;
                baseMat.emissiveColor[0] = amat->emissive.r;
                baseMat.emissiveColor[1] = amat->emissive.g;
                baseMat.emissiveColor[2] = amat->emissive.b;
                baseMat.doubleSided = amat->doubleSided;
                baseMat.alphaBlend = amat->alphaBlend;
                baseMat.unlit = amat->unlit;
                if (!amat->baseColorTexPath.empty()) {
                    baseMat.baseColorTex = GetOrUploadTextureFromFile(target, ResolveAssetPath(options.assetRootDir, amat->baseColorTexPath));
                }
                if (!amat->normalTexPath.empty()) {
                    baseMat.normalTex = GetOrUploadTextureFromFile(target, ResolveAssetPath(options.assetRootDir, amat->normalTexPath));
                }
                if (!amat->metallicRoughnessTexPath.empty()) {
                    baseMat.metallicRoughnessTex = GetOrUploadTextureFromFile(target, ResolveAssetPath(options.assetRootDir, amat->metallicRoughnessTexPath));
                }
                if (!amat->emissiveTexPath.empty()) {
                    baseMat.emissiveTex = GetOrUploadTextureFromFile(target, ResolveAssetPath(options.assetRootDir, amat->emissiveTexPath));
                }
                if (!amat->customShaderGraphPath.empty()) {
                    baseMat.customShaderKey = GetOrCompileMaterialShader(target, ResolveAssetPath(options.assetRootDir, amat->customShaderGraphPath));
                }
            }
        }

        forEachMeshSubDraw(i, worldMat, [&](
            const MeshData* meshPtr,
            const FloatMat4& drawMat,
            const GltfSceneAsset* gltf,
            const std::string& gltfKey,
            const FloatMat4* joints,
            std::size_t jointCount) {
            if (!meshPtr || meshPtr->vertices.empty() || meshPtr->indices.empty()) return;

            RhiMaterial drawMatState = baseMat;
            if (gltf && !hasCustomAmat) {
                drawMatState.baseColor[0] *= meshPtr->defaultMaterial.baseColor[0];
                drawMatState.baseColor[1] *= meshPtr->defaultMaterial.baseColor[1];
                drawMatState.baseColor[2] *= meshPtr->defaultMaterial.baseColor[2];
                drawMatState.baseColor[3] *= meshPtr->defaultMaterial.baseColor[3];
                drawMatState.emissiveColor[0] = meshPtr->defaultMaterial.emissiveColor[0];
                drawMatState.emissiveColor[1] = meshPtr->defaultMaterial.emissiveColor[1];
                drawMatState.emissiveColor[2] = meshPtr->defaultMaterial.emissiveColor[2];
                drawMatState.doubleSided = meshPtr->defaultMaterial.doubleSided;
                drawMatState.alphaBlend = meshPtr->defaultMaterial.alphaBlend;

                auto bindGltfTex = [&](int texIdx) -> RhiTextureHandle {
                    const GltfTextureImage* gImg = gltf->ResolveTextureImage(texIdx);
                    if (!gImg || !gImg->image.Valid()) return kInvalidRhiTexture;
                    const int imgIdx = gltf->textures[static_cast<std::size_t>(texIdx)].sourceImageIndex;
                    return GetOrUploadTextureImage(target, gltfKey + "#img" + std::to_string(imgIdx), gImg->image);
                };
                drawMatState.baseColorTex = bindGltfTex(meshPtr->baseColorTextureIndex);
                drawMatState.normalTex = bindGltfTex(meshPtr->normalTextureIndex);
                drawMatState.metallicRoughnessTex = bindGltfTex(meshPtr->metallicRoughnessTextureIndex);
                drawMatState.emissiveTex = bindGltfTex(meshPtr->emissiveTextureIndex);
            }

            if (joints != nullptr && jointCount > 0u && meshPtr->IsSkinned()) {
                target.DrawSkinnedIndexedTriangles(
                    meshPtr->vertices.data(), meshPtr->skinWeights.data(), meshPtr->vertices.size(),
                    meshPtr->indices.data(), meshPtr->indices.size(),
                    drawMat, viewProj, drawMatState, sun,
                    camera.position.x, camera.position.y, camera.position.z,
                    pickId, joints, jointCount);
            } else {
                target.DrawIndexedTriangles(
                    meshPtr->vertices.data(), meshPtr->vertices.size(),
                    meshPtr->indices.data(), meshPtr->indices.size(),
                    drawMat, viewProj, drawMatState, sun,
                    camera.position.x, camera.position.y, camera.position.z,
                    pickId);
            }
        });
    }

    // 2. 2D & HD-2D Production Batcher (Tilemaps, 9-Slice/Billboard Sprites, Particles, .amob MotionActors, 3D UI Panels)
    const bool use2DLighting = !lights2D.empty();
    spriteBatch2D_.Begin(use2DLighting ? &lights2D : nullptr);

    // Edit-mode Animator2D preview evaluation cache (zero-copy pointer map + stale eviction)
    std::unordered_map<std::uint64_t, const anim2d::Anim2DEvaluatedPose*> editAnim2DPoses;
    if (!options.liveAnim2DRuntime) {
        bool anyAnim2D = false;
        std::unordered_set<std::uint64_t> activePreviewIds;
        for (std::size_t i = 0u; i < entities.size(); ++i) {
            if (!isActiveHierarchy(i)) continue;
            const EntityRecord& e = entities[i].resolved;
            if (!e.animator2D.has_value() || e.animator2D->controllerPath.empty()) continue;
            const std::uint64_t pickId = entities[i].documentEntityId != 0 ? entities[i].documentEntityId : e.id;
            activePreviewIds.insert(pickId);
            const auto asset = GetOrLoadAnim2DAsset(ResolveAssetPath(options.assetRootDir, e.animator2D->controllerPath));
            if (!asset) continue;
            auto& pe = previewAnim2DInstances_[pickId];
            if (pe.controllerPath != e.animator2D->controllerPath ||
                pe.initialState != e.animator2D->initialState ||
                !previewAnim2DRuntime_.IsAlive(pe.handle)) {
                if (pe.handle.IsValid()) {
                    previewAnim2DRuntime_.DestroyInstanceDeferred(pe.handle);
                    previewAnim2DRuntime_.FlushDeferredDestroys();
                }
                pe.controllerPath = e.animator2D->controllerPath;
                pe.initialState = e.animator2D->initialState;
                pe.directionIndex = e.animator2D->directionIndex;
                pe.lastElapsedSec = options.elapsedTimeSec;
                pe.handle = previewAnim2DRuntime_.CreateInstance(asset, pe.initialState);
                if (pe.handle.IsValid()) {
                    (void)previewAnim2DRuntime_.SetDirectionIndex(pe.handle, pe.directionIndex);
                }
            }
            if (previewAnim2DRuntime_.IsAlive(pe.handle)) {
                if (pe.directionIndex != e.animator2D->directionIndex) {
                    pe.directionIndex = e.animator2D->directionIndex;
                    (void)previewAnim2DRuntime_.SetDirectionIndex(pe.handle, pe.directionIndex);
                }
                (void)previewAnim2DRuntime_.SetSpeed(pe.handle, e.animator2D->speed);
                (void)previewAnim2DRuntime_.SetPaused(pe.handle, !e.animator2D->autoPlay);
                anyAnim2D = true;
            }
        }
        for (auto it = previewAnim2DInstances_.begin(); it != previewAnim2DInstances_.end(); ) {
            if (activePreviewIds.find(it->first) == activePreviewIds.end()) {
                if (it->second.handle.IsValid()) previewAnim2DRuntime_.DestroyInstanceDeferred(it->second.handle);
                it = previewAnim2DInstances_.erase(it);
            } else {
                ++it;
            }
        }
        previewAnim2DRuntime_.FlushDeferredDestroys();
        if (anyAnim2D) {
            float stepDt = 0.0f;
            for (auto& [pid, pe] : previewAnim2DInstances_) {
                (void)pid;
                if (options.elapsedTimeSec > pe.lastElapsedSec) {
                    stepDt = std::max(stepDt, std::min(0.1f, options.elapsedTimeSec - pe.lastElapsedSec));
                }
                pe.lastElapsedSec = options.elapsedTimeSec;
            }
            if (stepDt > 1e-5f) {
                (void)previewAnim2DRuntime_.StepDeterministic(stepDt);
            }
            for (std::size_t i = 0u; i < entities.size(); ++i) {
                if (!isActiveHierarchy(i)) continue;
                const EntityRecord& e = entities[i].resolved;
                if (!e.animator2D.has_value()) continue;
                const std::uint64_t pickId = entities[i].documentEntityId != 0 ? entities[i].documentEntityId : e.id;
                const auto pIt = previewAnim2DInstances_.find(pickId);
                if (pIt != previewAnim2DInstances_.end() && previewAnim2DRuntime_.IsAlive(pIt->second.handle)) {
                    if (const auto* pose = previewAnim2DRuntime_.GetEvaluatedPose(pIt->second.handle)) {
                        editAnim2DPoses[e.id] = pose;
                        if (pickId != e.id) editAnim2DPoses[pickId] = pose;
                    }
                }
            }
        }
    }

    const auto isSpriteVisible = [&](const SpriteRenderer2D& sprite, const FloatMat4& world) {
        if (!options.cullOffscreenSprites || camera.projection != CameraProjectionKind::Orthographic2D) return true;
        const float width = std::max(0.001f, sprite.size.x);
        const float height = std::max(0.001f, sprite.size.y);
        const FloatMat4 clipTransform = viewProj.Multiply(world);
        const Float4 center = clipTransform.TransformVec4(
            (0.5f - sprite.pivot.x) * width, (0.5f - sprite.pivot.y) * height, 0.0f, 1.0f);
        const float halfX = 0.5f * (std::abs(clipTransform.m[0]) * width + std::abs(clipTransform.m[1]) * height);
        const float halfY = 0.5f * (std::abs(clipTransform.m[4]) * width + std::abs(clipTransform.m[5]) * height);
        // Keep a pixel of padding for the rasterizer at the viewport boundary.
        return std::abs(center.x) <= center.w + halfX + 2.0f / target.Width() &&
               std::abs(center.y) <= center.w + halfY + 2.0f / target.Height();
    };

    for (std::size_t i = 0; i < entities.size(); ++i) {
        const EntityRecord& e = entities[i].resolved;
        if (!isActiveHierarchy(i)) continue;
        FloatMat4 entityWorld = worldMatrixOf(i);
        const std::uint64_t pickId = entities[i].documentEntityId != 0 ? entities[i].documentEntityId : e.id;

        // Apply Edit-mode parent Animator2D socket offsets to SocketMount children
        bool socketHidden = false;
        bool socketHasOrder = false;
        int socketSortingOrder = 0;
        bool socketHasFlipX = false;
        bool socketFlipX = false;
        FloatColor inheritedMaskTint{0.0f, 0.0f, 0.0f, 0.0f};
        bool hasInheritedMaskTint = false;
        if (!options.liveAnim2DRuntime && e.socket2D.has_value() && e.parentId != 0u) {
            auto pIt = editAnim2DPoses.find(e.parentId);
            if (pIt != editAnim2DPoses.end() && pIt->second != nullptr) {
                for (const auto& sk : pIt->second->sockets) {
                    if (sk.name == e.socket2D->socketName) {
                        if (e.socket2D->inheritVisibility && !sk.visible) {
                            socketHidden = true;
                        }
                        const float rotRad = e.socket2D->syncRotation ? (sk.rotationDeg * kDegToRad) : 0.0f;
                        const float h = 0.5f * rotRad;
                        FloatMat4 parentMat = FloatMat4::Identity();
                        for (std::size_t pi = 0u; pi < entities.size(); ++pi) {
                            if (entities[pi].resolved.id == e.parentId) {
                                parentMat = worldMatrixOf(pi);
                                if (e.socket2D->inheritMaskTint && entities[pi].resolved.sprite2D.has_value()) {
                                    inheritedMaskTint = entities[pi].resolved.sprite2D->maskTint;
                                    hasInheritedMaskTint = true;
                                }
                                if (entities[pi].resolved.sprite2D.has_value()) {
                                    socketHasOrder = true;
                                    socketSortingOrder = entities[pi].resolved.sprite2D->sortingOrder +
                                                         e.socket2D->sortingOrderOffset +
                                                         sk.sortingOrderOffset;
                                }
                                break;
                            }
                        }
                        entityWorld = parentMat.Multiply(FloatMat4::Trs(
                            sk.localX, sk.localY, e.localTransform.position.z,
                            0.0f, 0.0f, std::sin(h), std::cos(h),
                            e.localTransform.scale.x * sk.scaleX,
                            e.localTransform.scale.y * sk.scaleY,
                            e.localTransform.scale.z));
                        if (e.socket2D->syncFlip) {
                            socketHasFlipX = true;
                            socketFlipX = sk.flipX;
                        }
                        break;
                    }
                }
            }
        }
        if (socketHidden) continue;

        if (e.tilemap2D.has_value()) {
            const auto& tm = *e.tilemap2D;
            RhiTextureHandle tilesetTex = kInvalidRhiTexture;
            const CachedTextureMeta* tilesetMeta = nullptr;
            if (!tm.tilesetPath.empty()) {
                const std::filesystem::path fullTileset = ResolveAssetPath(options.assetRootDir, tm.tilesetPath);
                tilesetTex = GetOrUploadTextureFromFile(target, fullTileset);
                tilesetMeta = &GetOrLoadTextureMeta(fullTileset);
            }
            const FloatColor tint = (tilesetTex != kInvalidRhiTexture)
                ? FloatColor{tm.tileColor.r, tm.tileColor.g, tm.tileColor.b, tm.tileColor.a}
                : tm.tileColor;
            const FloatColor effectiveTint = (tilesetTex != kInvalidRhiTexture &&
                                              std::fabs(tm.tileColor.r - 0.22f) < 0.02f &&
                                              std::fabs(tm.tileColor.g - 0.65f) < 0.02f &&
                                              std::fabs(tm.tileColor.b - 0.45f) < 0.02f)
                ? FloatColor{1.0f, 1.0f, 1.0f, tm.tileColor.a}
                : ((tilesetTex != kInvalidRhiTexture) ? tint : tm.tileColor);
            const float quadSize = (tilesetTex != kInvalidRhiTexture) ? tm.tileSize : (tm.tileSize * 0.96f);
            const int cols = std::max(1, tm.tilesetCols);
            const int rows = std::max(1, tm.tilesetRows);

            auto submitLayerCells = [&](const std::vector<int>& layerCells, int layerSortOrder, float zOffset) {
                int minTx = 0;
                int maxTx = tm.width - 1;
                int minTy = 0;
                int maxTy = tm.height - 1;
                if (camera.projection == CameraProjectionKind::Orthographic2D && tm.tileSize > 1e-4f) {
                    const float halfH = std::max(0.2f, camera.orthoHalfHeight);
                    const float halfW = halfH * std::max(0.2f, aspect);
                    const float scaleX = std::max(1e-4f, std::sqrt(
                        entityWorld.m[0] * entityWorld.m[0] + entityWorld.m[4] * entityWorld.m[4]));
                    const float scaleY = std::max(1e-4f, std::sqrt(
                        entityWorld.m[1] * entityWorld.m[1] + entityWorld.m[5] * entityWorld.m[5]));
                    const float originX = entityWorld.m[3];
                    const float originY = entityWorld.m[7];
                    const float invStepX = 1.0f / (tm.tileSize * scaleX);
                    const float invStepY = 1.0f / (tm.tileSize * scaleY);
                    const float camMinX = camera.position.x - halfW;
                    const float camMaxX = camera.position.x + halfW;
                    const float camMinY = camera.position.y - halfH;
                    const float camMaxY = camera.position.y + halfH;
                    minTx = std::max(0, static_cast<int>(std::floor((camMinX - originX) * invStepX)) - 2);
                    maxTx = std::min(tm.width - 1, static_cast<int>(std::ceil((camMaxX - originX) * invStepX)) + 2);
                    minTy = std::max(0, static_cast<int>(std::floor((camMinY - originY) * invStepY)) - 2);
                    maxTy = std::min(tm.height - 1, static_cast<int>(std::ceil((camMaxY - originY) * invStepY)) + 2);
                }
                for (int ty = minTy; ty <= maxTy; ++ty) {
                    for (int tx = minTx; tx <= maxTx; ++tx) {
                        const std::size_t cIdx = static_cast<std::size_t>(ty * tm.width + tx);
                        if (cIdx >= layerCells.size()) continue;
                        const int tileId = layerCells[cIdx];
                        if (tileId <= 0) continue;

                        const FloatMat4 cellMat = entityWorld.Multiply(FloatMat4::Trs(
                            (static_cast<float>(tx) + 0.5f) * tm.tileSize,
                            (static_cast<float>(ty) + 0.5f) * tm.tileSize,
                            zOffset,
                            0.0f, 0.0f, 0.0f, 1.0f,
                            1.0f, 1.0f, 1.0f));

                        SpriteQuad2DDesc q{};
                        q.worldTransform = cellMat;
                        q.size = {quadSize, quadSize};
                        q.pivot = {0.5f, 0.5f};
                        q.color = effectiveTint;
                        q.texture = tilesetTex;
                        q.sortingOrder = layerSortOrder;
                        q.lit2D = use2DLighting;
                        q.pickId = pickId;
                        if (tilesetTex != kInvalidRhiTexture) {
                            const int zeroIdx = std::max(0, tileId - 1);
                            bool resolvedFromImport = false;
                            if (tilesetMeta && tilesetMeta->importMeta.valid &&
                                static_cast<int>(tilesetMeta->importMeta.slices.size()) == cols * rows &&
                                zeroIdx < static_cast<int>(tilesetMeta->importMeta.slices.size())) {
                                const auto& sl = tilesetMeta->importMeta.slices[static_cast<std::size_t>(zeroIdx)];
                                const std::uint32_t tw = tilesetMeta->width > 0u
                                    ? tilesetMeta->width
                                    : static_cast<std::uint32_t>(std::max(0, tilesetMeta->importMeta.texW));
                                const std::uint32_t th = tilesetMeta->height > 0u
                                    ? tilesetMeta->height
                                    : static_cast<std::uint32_t>(std::max(0, tilesetMeta->importMeta.texH));
                                if (sl.hasPixelRect && tw > 0u && th > 0u) {
                                    q.uvRect = {
                                        static_cast<float>(sl.pxX) / static_cast<float>(tw),
                                        static_cast<float>(sl.pxY) / static_cast<float>(th),
                                        static_cast<float>(sl.pxX + sl.pxW) / static_cast<float>(tw),
                                        static_cast<float>(sl.pxY + sl.pxH) / static_cast<float>(th)};
                                    resolvedFromImport = true;
                                } else if (sl.hasExplicitUv) {
                                    q.uvRect = {sl.u0, sl.v0, sl.u1, sl.v1};
                                    resolvedFromImport = true;
                                }
                            }
                            if (!resolvedFromImport) {
                                const int col = zeroIdx % cols;
                                const int row = (zeroIdx / cols) % rows;
                                const float du = (tilesetMeta && tilesetMeta->width > 0u)
                                    ? (0.5f / static_cast<float>(tilesetMeta->width))
                                    : 0.0f;
                                const float dv = (tilesetMeta && tilesetMeta->height > 0u)
                                    ? (0.5f / static_cast<float>(tilesetMeta->height))
                                    : 0.0f;
                                q.uvRect = {
                                    static_cast<float>(col) / static_cast<float>(cols) + du,
                                    static_cast<float>(row) / static_cast<float>(rows) + dv,
                                    static_cast<float>(col + 1) / static_cast<float>(cols) - du,
                                    static_cast<float>(row + 1) / static_cast<float>(rows) - dv};
                            }
                        }
                        spriteBatch2D_.SubmitQuad(q);
                    }
                }
            };

            if (tm.layers.empty()) {
                submitLayerCells(tm.cells, -10, 0.0f);
            } else {
                std::vector<std::size_t> visibleOrder;
                visibleOrder.reserve(tm.layers.size());
                for (std::size_t li = 0; li < tm.layers.size(); ++li) {
                    if (tm.layers[li].visible) visibleOrder.push_back(li);
                }
                std::stable_sort(visibleOrder.begin(), visibleOrder.end(), [&](std::size_t a, std::size_t b) {
                    return tm.layers[a].sortingOrder < tm.layers[b].sortingOrder;
                });
                for (std::size_t drawIdx = 0; drawIdx < visibleOrder.size(); ++drawIdx) {
                    const auto& l = tm.layers[visibleOrder[drawIdx]];
                    submitLayerCells(l.cells, l.sortingOrder, static_cast<float>(drawIdx) * 0.002f);
                }
            }
        }

        if (e.tilemapLayer.has_value()) {
            const auto& tl = *e.tilemapLayer;
            const TilemapGrid* parentGrid = resolveAncestorGrid(i);
            const int effWidth = tl.width > 0 ? tl.width : (parentGrid ? parentGrid->width : 8);
            const int effHeight = tl.height > 0 ? tl.height : (parentGrid ? parentGrid->height : 4);
            const float effTileSize = tl.tileSize > 0.0f ? tl.tileSize : (parentGrid ? parentGrid->tileSize : 1.0f);
            const float effCellW = parentGrid ? parentGrid->EffectiveCellW() : effTileSize;
            const float effCellH = parentGrid ? parentGrid->EffectiveCellH() : effTileSize;
            const bool effYSort = tl.ySortEnabled || (parentGrid && parentGrid->ySortEnabled);

            const std::string& effTileSetAssetPath = !tl.tileSetPath.empty()
                ? tl.tileSetPath
                : (parentGrid && !parentGrid->tileSetPath.empty() ? parentGrid->tileSetPath : std::string{});
            const std::string& effTilesetPath = !tl.tilesetPath.empty()
                ? tl.tilesetPath
                : (parentGrid ? parentGrid->tilesetPath : std::string{});
            const TileSetAsset* tileSetAsset = nullptr;
            if (!effTileSetAssetPath.empty()) {
                tileSetAsset = GetOrLoadTileSet(ResolveAssetPath(options.assetRootDir, effTileSetAssetPath));
            } else if (effTilesetPath.size() > 9u &&
                       effTilesetPath.compare(effTilesetPath.size() - 9u, 9u, ".atileset") == 0) {
                tileSetAsset = GetOrLoadTileSet(ResolveAssetPath(options.assetRootDir, effTilesetPath));
            }

            const int cols = std::max(1, tl.tilesetCols > 0 ? tl.tilesetCols : (parentGrid ? parentGrid->tilesetCols : 4));
            const int rows = std::max(1, tl.tilesetRows > 0 ? tl.tilesetRows : (parentGrid ? parentGrid->tilesetRows : 4));

            RhiTextureHandle tilesetTex = kInvalidRhiTexture;
            const CachedTextureMeta* tilesetMeta = nullptr;
            if (!tileSetAsset && !effTilesetPath.empty() && tl.layerKind < 3) {
                const std::filesystem::path fullTileset = ResolveAssetPath(options.assetRootDir, effTilesetPath);
                tilesetTex = GetOrUploadTextureFromFile(target, fullTileset);
                tilesetMeta = &GetOrLoadTextureMeta(fullTileset);
            }
            const bool hasArt = (tileSetAsset != nullptr && !tileSetAsset->sources.empty()) || (tilesetTex != kInvalidRhiTexture);
            FloatColor effectiveTint = hasArt
                ? tl.tileColor
                : ((tl.layerKind == 3) ? FloatColor{0.20f, 0.85f, 0.45f, 0.45f}
                   : (tl.layerKind == 4) ? FloatColor{0.12f, 0.14f, 0.24f, 0.65f}
                   : (tl.layerKind == 5) ? FloatColor{0.25f, 0.72f, 0.96f, 0.45f}
                   : tl.tileColor);
            if (options.dimInactiveTilemapLayers && options.selectedEntityId != 0u && options.selectedEntityId != pickId) {
                effectiveTint.a *= 0.35f;
            }
            const float quadW = hasArt ? effCellW : (effCellW * 0.96f);
            const float quadH = hasArt ? effCellH : (effCellH * 0.96f);

            int minTx = 0, maxTx = effWidth - 1, minTy = 0, maxTy = effHeight - 1;
            if (!tl.chunks.empty()) {
                int bMinX = 0, bMinY = 0, bMaxX = effWidth - 1, bMaxY = effHeight - 1;
                if (tl.ComputeChunkBounds(effWidth, effHeight, bMinX, bMinY, bMaxX, bMaxY)) {
                    minTx = bMinX;
                    minTy = bMinY;
                    maxTx = bMaxX;
                    maxTy = bMaxY;
                }
            }
            if (camera.projection == CameraProjectionKind::Orthographic2D && effCellW > 1e-4f && effCellH > 1e-4f &&
                (!parentGrid || parentGrid->gridShape == 0)) {
                const float halfH = std::max(0.2f, camera.orthoHalfHeight);
                const float halfW = halfH * std::max(0.2f, aspect);
                const float scaleX = std::max(1e-4f, std::sqrt(
                    entityWorld.m[0] * entityWorld.m[0] + entityWorld.m[4] * entityWorld.m[4]));
                const float scaleY = std::max(1e-4f, std::sqrt(
                    entityWorld.m[1] * entityWorld.m[1] + entityWorld.m[5] * entityWorld.m[5]));
                const float originX = entityWorld.m[3];
                const float originY = entityWorld.m[7];
                const float invStepX = 1.0f / (effCellW * scaleX);
                const float invStepY = 1.0f / (effCellH * scaleY);
                const int cMinX = static_cast<int>(std::floor((camera.position.x - halfW - originX) * invStepX)) - 2;
                const int cMaxX = static_cast<int>(std::ceil((camera.position.x + halfW - originX) * invStepX)) + 2;
                const int cMinY = static_cast<int>(std::floor((camera.position.y - halfH - originY) * invStepY)) - 2;
                const int cMaxY = static_cast<int>(std::ceil((camera.position.y + halfH - originY) * invStepY)) + 2;
                minTx = std::max(minTx, cMinX);
                maxTx = std::min(maxTx, cMaxX);
                minTy = std::max(minTy, cMinY);
                maxTy = std::min(maxTy, cMaxY);
            }

            std::unordered_map<int, std::pair<RhiTextureHandle, const CachedTextureMeta*>> sourceTexCache;
            auto getSourceTex = [&](int srcId) -> std::pair<RhiTextureHandle, const CachedTextureMeta*> {
                const auto sit = sourceTexCache.find(srcId);
                if (sit != sourceTexCache.end()) return sit->second;
                std::pair<RhiTextureHandle, const CachedTextureMeta*> res{kInvalidRhiTexture, nullptr};
                if (tileSetAsset) {
                    if (const auto* src = tileSetAsset->FindSource(srcId); src && !src->path.empty()) {
                        const std::filesystem::path full = ResolveAssetPath(options.assetRootDir, src->path);
                        res.first = GetOrUploadTextureFromFile(target, full);
                        res.second = &GetOrLoadTextureMeta(full);
                    }
                }
                sourceTexCache[srcId] = res;
                return res;
            };

            for (int ty = minTy; ty <= maxTy; ++ty) {
                for (int tx = minTx; tx <= maxTx; ++tx) {
                    const int rawTileId = tl.GetCell(tx, ty, effWidth, effHeight);
                    if (rawTileId <= 0) continue;
                    const std::uint32_t cFlags = tl.GetCellFlags(tx, ty);
                    const int tileId = tileSetAsset
                        ? tileSetAsset->ResolveAnimatedTileId(rawTileId, static_cast<double>(options.elapsedTimeSec))
                        : rawTileId;

                    float lx = 0.0f, ly = 0.0f;
                    if (parentGrid) {
                        parentGrid->CellToLocalXY(tx, ty, lx, ly);
                    } else {
                        lx = (static_cast<float>(tx) + 0.5f) * effCellW;
                        ly = (static_cast<float>(ty) + 0.5f) * effCellH;
                    }
                    const TileSetTileDef* tDef = (tileSetAsset && tl.layerKind < 3) ? tileSetAsset->FindTile(tileId) : nullptr;
                    const int cellElev = (TileCellFlagBits::Elevation(cFlags) != 0)
                        ? TileCellFlagBits::Elevation(cFlags)
                        : (tDef ? tDef->elevation : 0);
                    const float yLift = static_cast<float>(cellElev) * tl.elevationStepY + (tDef ? tDef->yOffset : 0.0f);
                    const float rotDeg = -90.0f * static_cast<float>(TileCellFlagBits::Rot90(cFlags));

                    const FloatMat4 cellMat = entityWorld.Multiply(FloatMat4::Trs(
                        lx,
                        ly + yLift,
                        0.0f,
                        0.0f, 0.0f, rotDeg, 1.0f,
                        1.0f, 1.0f, 1.0f));

                    SpriteQuad2DDesc q{};
                    q.worldTransform = cellMat;
                    q.size = {quadW, quadH};
                    q.pivot = {0.5f, 0.5f};
                    q.color = effectiveTint;
                    q.sortingOrder = tl.sortingOrder;
                    q.ySort = effYSort;
                    q.flipX = TileCellFlagBits::FlipH(cFlags);
                    q.flipY = TileCellFlagBits::FlipV(cFlags);
                    q.lit2D = use2DLighting;
                    q.pickId = pickId;

                    if (tileSetAsset && tl.layerKind < 3) {
                        const int srcOverride = TileCellFlagBits::SourceId(cFlags) > 0
                            ? TileCellFlagBits::SourceId(cFlags) : -1;
                        const int targetSrcId = (srcOverride >= 0) ? srcOverride : (tDef ? tDef->sourceId : 0);
                        const auto [srcTex, srcMeta] = getSourceTex(targetSrcId);
                        q.texture = srcTex;
                        const int tw = srcMeta ? static_cast<int>(srcMeta->width) : 0;
                        const int th = srcMeta ? static_cast<int>(srcMeta->height) : 0;
                        int outSrc = 0;
                        float uv[4]{0.0f, 0.0f, 1.0f, 1.0f};
                        if (tileSetAsset->ResolveTileUv(tileId, srcOverride, tw, th, outSrc, uv)) {
                            q.uvRect = {uv[0], uv[1], uv[2], uv[3]};
                        }
                        spriteBatch2D_.SubmitQuad(q);
                    } else if (tilesetTex != kInvalidRhiTexture) {
                        q.texture = tilesetTex;
                        const int zeroIdx = std::max(0, tileId - 1);
                        bool resolvedFromImport = false;
                        if (tilesetMeta && tilesetMeta->importMeta.valid &&
                            static_cast<int>(tilesetMeta->importMeta.slices.size()) == cols * rows &&
                            zeroIdx < static_cast<int>(tilesetMeta->importMeta.slices.size())) {
                            const auto& sl = tilesetMeta->importMeta.slices[static_cast<std::size_t>(zeroIdx)];
                            const std::uint32_t tw = tilesetMeta->width > 0u
                                ? tilesetMeta->width
                                : static_cast<std::uint32_t>(std::max(0, tilesetMeta->importMeta.texW));
                            const std::uint32_t th = tilesetMeta->height > 0u
                                ? tilesetMeta->height
                                : static_cast<std::uint32_t>(std::max(0, tilesetMeta->importMeta.texH));
                            if (sl.hasPixelRect && tw > 0u && th > 0u) {
                                q.uvRect = {
                                    static_cast<float>(sl.pxX) / static_cast<float>(tw),
                                    static_cast<float>(sl.pxY) / static_cast<float>(th),
                                    static_cast<float>(sl.pxX + sl.pxW) / static_cast<float>(tw),
                                    static_cast<float>(sl.pxY + sl.pxH) / static_cast<float>(th)};
                                resolvedFromImport = true;
                            } else if (sl.hasExplicitUv) {
                                q.uvRect = {sl.u0, sl.v0, sl.u1, sl.v1};
                                resolvedFromImport = true;
                            }
                        }
                        if (!resolvedFromImport) {
                            const int col = zeroIdx % cols;
                            const int row = (zeroIdx / cols) % rows;
                            const float du = (tilesetMeta && tilesetMeta->width > 0u)
                                ? (0.5f / static_cast<float>(tilesetMeta->width)) : 0.0f;
                            const float dv = (tilesetMeta && tilesetMeta->height > 0u)
                                ? (0.5f / static_cast<float>(tilesetMeta->height)) : 0.0f;
                            q.uvRect = {
                                static_cast<float>(col) / static_cast<float>(cols) + du,
                                static_cast<float>(row) / static_cast<float>(rows) + dv,
                                static_cast<float>(col + 1) / static_cast<float>(cols) - du,
                                static_cast<float>(row + 1) / static_cast<float>(rows) - dv};
                        }
                        spriteBatch2D_.SubmitQuad(q);
                    } else if (tl.layerKind == 3) {
                        FloatColor navCol = effectiveTint;
                        if (rawTileId == 2) {
                            navCol = FloatColor{0.94f, 0.25f, 0.30f, std::max(0.45f, effectiveTint.a)};
                        }
                        const TileNavShape nShape = TileCellFlagBits::NavShape(cFlags);
                        const bool hasPoly = (nShape != TileNavShape::Full ||
                                              TileCellFlagBits::NavInvert(cFlags) ||
                                              tl.cellPolygons.find(TilemapLayerComponent::PackChunkKey(tx, ty)) != tl.cellPolygons.end());
                        std::vector<FloatVec2> normPoly;
                        bool navInvert = false;
                        if (hasPoly && tl.GetCellNavPolygon(tx, ty, effWidth, effHeight, normPoly, navInvert) && normPoly.size() >= 3u) {
                            const FloatMat4 unrotMat = entityWorld.Multiply(FloatMat4::Trs(
                                lx, ly + yLift, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f));
                            std::vector<FloatVec2> localPts;
                            localPts.reserve(normPoly.size());
                            for (const auto& np : normPoly) {
                                localPts.push_back(FloatVec2{(np.x - 0.5f) * quadW, (np.y - 0.5f) * quadH});
                            }
                            if (!navInvert) {
                                spriteBatch2D_.SubmitPolygon2D(
                                    unrotMat, localPts.data(), localPts.size(),
                                    navCol, tl.sortingOrder, effYSort, pickId);
                            } else {
                                // Exact Y-slab complement decomposition on [0,1]^2 \ normPoly
                                std::vector<float> ys;
                                ys.reserve(normPoly.size() + 2u);
                                ys.push_back(0.0f);
                                ys.push_back(1.0f);
                                for (const auto& np : normPoly) ys.push_back(std::clamp(np.y, 0.0f, 1.0f));
                                std::sort(ys.begin(), ys.end());
                                ys.erase(std::unique(ys.begin(), ys.end(), [](float a, float b) { return std::fabs(a - b) < 1e-4f; }), ys.end());
                                auto xCrossingsAt = [&](float yq, std::vector<float>& xsOut) {
                                    xsOut.clear();
                                    const std::size_t n = normPoly.size();
                                    for (std::size_t ei = 0u; ei < n; ++ei) {
                                        const FloatVec2& a = normPoly[ei];
                                        const FloatVec2& b = normPoly[(ei + 1u) % n];
                                        if ((a.y <= yq && b.y > yq) || (b.y <= yq && a.y > yq)) {
                                            const float t = (yq - a.y) / (b.y - a.y);
                                            xsOut.push_back(std::clamp(a.x + t * (b.x - a.x), 0.0f, 1.0f));
                                        }
                                    }
                                    std::sort(xsOut.begin(), xsOut.end());
                                };
                                std::vector<float> xLo, xHi;
                                for (std::size_t si = 0u; si + 1u < ys.size(); ++si) {
                                    const float y0 = ys[si];
                                    const float y1 = ys[si + 1u];
                                    if (y1 - y0 < 1e-4f) continue;
                                    const float yMid = 0.5f * (y0 + y1);
                                    xCrossingsAt(yMid, xLo);
                                    // Evaluate exact intercepts at y0+eps and y1-eps along the active edges
                                    std::vector<float> xsA, xsB;
                                    xCrossingsAt(y0 + (y1 - y0) * 0.01f, xsA);
                                    xCrossingsAt(y1 - (y1 - y0) * 0.01f, xsB);
                                    if (xsA.size() != xsB.size()) {
                                        xsA = xLo;
                                        xsB = xLo;
                                    }
                                    // Complement intervals: [0, x0], [x1, x2], ..., [x_{last}, 1]
                                    std::vector<std::pair<float, float>> intA, intB;
                                    float curA = 0.0f;
                                    for (std::size_t k = 0u; k + 1u < xsA.size(); k += 2u) {
                                        if (xsA[k] > curA) intA.emplace_back(curA, xsA[k]);
                                        curA = xsA[k + 1u];
                                    }
                                    if (curA < 1.0f) intA.emplace_back(curA, 1.0f);
                                    float curB = 0.0f;
                                    for (std::size_t k = 0u; k + 1u < xsB.size(); k += 2u) {
                                        if (xsB[k] > curB) intB.emplace_back(curB, xsB[k]);
                                        curB = xsB[k + 1u];
                                    }
                                    if (curB < 1.0f) intB.emplace_back(curB, 1.0f);
                                    const std::size_t m = std::min(intA.size(), intB.size());
                                    if (m == 0u && xsA.empty()) {
                                        const FloatVec2 trap[4] = {
                                            {(-0.5f) * quadW, (y0 - 0.5f) * quadH},
                                            {(0.5f) * quadW, (y0 - 0.5f) * quadH},
                                            {(0.5f) * quadW, (y1 - 0.5f) * quadH},
                                            {(-0.5f) * quadW, (y1 - 0.5f) * quadH}};
                                        spriteBatch2D_.SubmitPolygon2D(unrotMat, trap, 4u, navCol, tl.sortingOrder, effYSort, pickId);
                                    } else {
                                        for (std::size_t k = 0u; k < m; ++k) {
                                            const FloatVec2 trap[4] = {
                                                {(intA[k].first - 0.5f) * quadW, (y0 - 0.5f) * quadH},
                                                {(intA[k].second - 0.5f) * quadW, (y0 - 0.5f) * quadH},
                                                {(intB[k].second - 0.5f) * quadW, (y1 - 0.5f) * quadH},
                                                {(intB[k].first - 0.5f) * quadW, (y1 - 0.5f) * quadH}};
                                            spriteBatch2D_.SubmitPolygon2D(unrotMat, trap, 4u, navCol, tl.sortingOrder, effYSort, pickId);
                                        }
                                    }
                                }
                                spriteBatch2D_.SubmitPolygon2D(
                                    unrotMat, localPts.data(), localPts.size(),
                                    FloatColor{0.92f, 0.22f, 0.26f, 0.34f}, tl.sortingOrder + 1, effYSort, pickId);
                            }
                        } else {
                            q.color = navCol;
                            spriteBatch2D_.SubmitQuad(q);
                        }
                    } else {
                        spriteBatch2D_.SubmitQuad(q);
                    }

                    // Optional editor heatmap debug overlay (Walkable / Buildable / Elevation)
                    if (options.tilemapDebugOverlayMode > 0 && options.tilemapDebugOverlayMode <= 3 && tl.layerKind == 0) {
                        FloatColor ovCol{0.2f, 0.85f, 0.45f, 0.32f};
                        if (options.tilemapDebugOverlayMode == 1) {
                            const bool walk = tDef ? tDef->walkable : true;
                            ovCol = walk ? FloatColor{0.18f, 0.85f, 0.42f, 0.30f} : FloatColor{0.92f, 0.22f, 0.20f, 0.42f};
                        } else if (options.tilemapDebugOverlayMode == 2) {
                            const bool bld = tDef ? tDef->buildable : true;
                            ovCol = bld ? FloatColor{0.20f, 0.72f, 0.96f, 0.30f} : FloatColor{0.95f, 0.58f, 0.16f, 0.38f};
                        } else {
                            const float t = std::clamp(static_cast<float>(cellElev + 2) / 6.0f, 0.0f, 1.0f);
                            ovCol = FloatColor{t, 0.45f + 0.35f * (1.0f - t), 1.0f - t, 0.36f};
                        }
                        SpriteQuad2DDesc ov{};
                        ov.worldTransform = cellMat;
                        ov.size = {effCellW * 0.90f, effCellH * 0.90f};
                        ov.pivot = {0.5f, 0.5f};
                        ov.color = ovCol;
                        ov.sortingOrder = tl.sortingOrder + 50;
                        ov.lit2D = false;
                        ov.pickId = 0u;
                        spriteBatch2D_.SubmitQuad(ov);
                    }
                }
            }
        }

        // Resolve effective Sprite2D / Animator2D v3 multi-visual pose
        std::optional<Sprite2DData> effectiveSprite = e.sprite2D;
        const anim2d::Anim2DEvaluatedPose* activeAnim2dPose = nullptr;
        if (e.animator2D.has_value() && e.animator2D->syncSpriteRenderer) {
            const anim2d::Anim2DEvaluatedPose* activePose = nullptr;
            if (options.liveAnim2DRuntime && options.liveAnim2DInstances) {
                const auto aIt = options.liveAnim2DInstances->find(pickId);
                if (aIt != options.liveAnim2DInstances->end()) {
                    activePose = options.liveAnim2DRuntime->GetEvaluatedPose(aIt->second);
                }
            } else {
                const auto pIt = editAnim2DPoses.find(e.id);
                if (pIt != editAnim2DPoses.end()) activePose = pIt->second;
            }
            activeAnim2dPose = activePose;
        }
        if (effectiveSprite.has_value()) {
            if (socketHasOrder) effectiveSprite->sortingOrder = socketSortingOrder;
            if (socketHasFlipX) effectiveSprite->flipX = socketFlipX;
            if (hasInheritedMaskTint) effectiveSprite->maskTint = inheritedMaskTint;
        }

        const auto mapAnimBlend = [](anim2d::Anim2DBlendMode m) noexcept -> RhiBlendMode {
            switch (m) {
            case anim2d::Anim2DBlendMode::Additive: return RhiBlendMode::Additive;
            case anim2d::Anim2DBlendMode::Multiply: return RhiBlendMode::Multiply;
            case anim2d::Anim2DBlendMode::Alpha:
            default:                                return RhiBlendMode::Alpha;
            }
        };

        const std::uint64_t effPickId = options.enablePicking ? pickId : 0u;
        if (activeAnim2dPose != nullptr && !activeAnim2dPose->visuals.empty()) {
            const Sprite2DData baseSp = effectiveSprite.value_or(Sprite2DData{});
            FloatMat4 baseWorld = ApplyBillboardModeToWorldMatrix(entityWorld, camera, baseSp.billboardMode);
            auto resolveCachedAnimTex = [&](std::uint64_t texHash, std::string_view relPath, const CachedTextureMeta** outMeta) -> RhiTextureHandle {
                if (relPath.empty()) return kInvalidRhiTexture;
                const std::uint64_t h = (texHash != 0u) ? texHash : anim2d::HashName64(relPath);
                if (const auto fIt = fastAnim2dTexCache_.find(h);
                    fIt != fastAnim2dTexCache_.end() && fIt->second.tex != kInvalidRhiTexture) {
                    fIt->second.frameSeen = textureFrame_;
                    if (outMeta) *outMeta = fIt->second.meta;
                    return fIt->second.tex;
                }
                const std::filesystem::path fullPath = ResolveAssetPath(options.assetRootDir, std::string(relPath));
                const RhiTextureHandle t = GetOrUploadTextureFromFile(target, fullPath);
                if (t == kInvalidRhiTexture) return kInvalidRhiTexture;
                const CachedTextureMeta* mp = &GetOrLoadTextureMeta(fullPath);
                fastAnim2dTexCache_[h] = FastAnim2DTexEntry{t, mp, textureFrame_};
                if (outMeta) *outMeta = mp;
                return t;
            };

            auto isAnimQuadVisible = [&](float quadW, float quadH, float pivX, float pivY, const FloatMat4& worldMat) -> bool {
                if (!options.cullOffscreenSprites || camera.projection != CameraProjectionKind::Orthographic2D) return true;
                const float w = std::max(0.001f, quadW);
                const float h = std::max(0.001f, quadH);
                const FloatMat4 clipTransform = viewProj.Multiply(worldMat);
                const Float4 center = clipTransform.TransformVec4(
                    (0.5f - pivX) * w, (0.5f - pivY) * h, 0.0f, 1.0f);
                const float halfX = 0.5f * (std::abs(clipTransform.m[0]) * w + std::abs(clipTransform.m[1]) * h);
                const float halfY = 0.5f * (std::abs(clipTransform.m[4]) * w + std::abs(clipTransform.m[5]) * h);
                return std::abs(center.x) <= center.w + halfX + 2.0f / target.Width() &&
                       std::abs(center.y) <= center.w + halfY + 2.0f / target.Height();
            };

            auto submitAnimLeafVisual = [&](const anim2d::Anim2DEvaluatedVisual& vis, const FloatMat4& parentMat, int baseOrder, bool parentFlipX, bool parentFlipY) {
                if (vis.baseColorPath.empty()) return;
                const std::string_view drawTexPath = vis.baseColorPath;
                const std::string_view drawNormPath = vis.normalMapPath;
                const std::string_view drawEmisPath = vis.emissiveMapPath;
                const std::string_view drawSlice = vis.sliceName;
                float drawW = vis.worldWidth;
                float drawH = vis.worldHeight;
                bool drawFlipX = (vis.flipX != parentFlipX);
                bool drawFlipY = (vis.flipY != parentFlipY);
                float drawPivotX = parentFlipX ? (1.0f - vis.pivotX) : vis.pivotX;
                float drawPivotY = vis.pivotY;
                RhiBlendMode drawBlend = mapAnimBlend(vis.blendMode);
                bool drawLit2D = vis.lit2D && use2DLighting;

                const CachedTextureMeta* metaPtr = nullptr;
                const RhiTextureHandle tex = resolveCachedAnimTex(vis.texturePathHash64, drawTexPath, &metaPtr);
                if (tex == kInvalidRhiTexture || metaPtr == nullptr) return;
                const CachedTextureMeta& meta = *metaPtr;
                const RhiTextureHandle normTex = resolveCachedAnimTex(vis.normalPathHash64, drawNormPath, nullptr);
                const RhiTextureHandle emisTex = resolveCachedAnimTex(vis.emissivePathHash64, drawEmisPath, nullptr);

                float snapPpu = 32.0f;
                FloatVec4 uvRect{0.0f, 0.0f, 1.0f, 1.0f};
                if (meta.importMeta.valid) {
                    const std::uint32_t tw = meta.width > 0u ? meta.width : static_cast<std::uint32_t>(std::max(0, meta.importMeta.texW));
                    const std::uint32_t th = meta.height > 0u ? meta.height : static_cast<std::uint32_t>(std::max(0, meta.importMeta.texH));
                    snapPpu = std::max(1.0f, meta.importMeta.pixelsPerUnit);
                    const float invPpu = 1.0f / snapPpu;
                    if (!drawSlice.empty()) {
                        if (const auto* sl = meta.importMeta.FindSliceByHash(vis.sliceNameHash64, drawSlice)) {
                            if (sl->hasPixelRect && tw > 0u && th > 0u) {
                                uvRect = {
                                    static_cast<float>(sl->pxX) / static_cast<float>(tw),
                                    static_cast<float>(sl->pxY) / static_cast<float>(th),
                                    static_cast<float>(sl->pxX + sl->pxW) / static_cast<float>(tw),
                                    static_cast<float>(sl->pxY + sl->pxH) / static_cast<float>(th)};
                                if (drawW <= 1e-4f) drawW = static_cast<float>(sl->pxW) * invPpu;
                                if (drawH <= 1e-4f) drawH = static_cast<float>(sl->pxH) * invPpu;
                            } else if (sl->hasExplicitUv) {
                                uvRect = {sl->u0, sl->v0, sl->u1, sl->v1};
                            }
                            if (sl->hasPivot && std::fabs(drawPivotX - 0.5f) < 1e-4f && std::fabs(drawPivotY - 0.5f) < 1e-4f) {
                                drawPivotX = drawFlipX ? (1.0f - sl->pivotX) : sl->pivotX;
                                drawPivotY = sl->pivotY;
                            }
                        }
                    } else if (tw > 0u && th > 0u) {
                        if (drawW <= 1e-4f) drawW = static_cast<float>(tw) * invPpu;
                        if (drawH <= 1e-4f) drawH = static_cast<float>(th) * invPpu;
                    }
                }
                if (drawW <= 1e-4f) drawW = baseSp.size.x > 1e-4f ? baseSp.size.x : 1.0f;
                if (drawH <= 1e-4f) drawH = baseSp.size.y > 1e-4f ? baseSp.size.y : 1.0f;

                const float effLx = parentFlipX ? -vis.localX : vis.localX;
                const float effLy = parentFlipY ? -vis.localY : vis.localY;
                const float effRotDeg = parentFlipX ? -vis.rotationDeg : vis.rotationDeg;
                const float halfRad = 0.5f * effRotDeg * kDegToRad;
                const FloatMat4 localMat = FloatMat4::Trs(
                    effLx, effLy, 0.0f,
                    0.0f, 0.0f, std::sin(halfRad), std::cos(halfRad),
                    vis.scaleX, vis.scaleY, 1.0f);
                const FloatMat4 quadWorld = parentMat.Multiply(localMat);
                if (!isAnimQuadVisible(drawW, drawH, drawPivotX, drawPivotY, quadWorld)) {
                    return;
                }
                SpriteQuad2DDesc q{};
                q.worldTransform = quadWorld;
                q.size = {drawW, drawH};
                q.pivot = {drawPivotX, drawPivotY};
                q.uvRect = uvRect;
                q.color = FloatColor{
                    baseSp.color.r * vis.tintR,
                    baseSp.color.g * vis.tintG,
                    baseSp.color.b * vis.tintB,
                    baseSp.color.a * vis.opacity};
                q.emissiveIntensity = vis.emissiveIntensity;
                q.maskTint = vis.useMaskTint ? baseSp.maskTint : FloatColor{0.0f, 0.0f, 0.0f, 0.0f};
                q.texture = tex;
                q.normalTexture = normTex;
                q.emissiveTexture = emisTex;
                q.packedSpriteMaps = vis.packedSpriteMaps || (normTex != kInvalidRhiTexture) || (emisTex != kInvalidRhiTexture);
                q.sortingOrder = baseOrder + vis.sortingOrderOffset;
                q.ySort = baseSp.ySortEnabled;
                q.flipX = drawFlipX;
                q.flipY = drawFlipY;
                q.pixelSnap = baseSp.pixelSnap;
                q.pixelSnapPpu = snapPpu;
                q.lit2D = drawLit2D;
                q.blendMode = drawBlend;
                q.pickId = effPickId;
                spriteBatch2D_.SubmitQuad(q);
            };

            auto submitAnimVisual = [&](const anim2d::Anim2DEvaluatedVisual& vis, const FloatMat4& parentMat, int baseOrder) {
                if (vis.baseColorPath.empty()) return;
                const bool isSubAnim = (vis.baseColorPath.size() >= 7u &&
                    (vis.baseColorPath.compare(vis.baseColorPath.size() - 7u, 7u, ".anim2d") == 0 ||
                     vis.baseColorPath.compare(vis.baseColorPath.size() - 7u, 7u, ".ANIM2D") == 0));
                if (isSubAnim) {
                    const auto subAsset = GetOrLoadAnim2DAsset(ResolveAssetPath(options.assetRootDir, std::string(vis.baseColorPath)));
                    if (!subAsset || subAsset->clips.empty()) return;
                    std::uint32_t scIdx = 0u;
                    if (!vis.sliceName.empty()) {
                        const std::uint32_t found = subAsset->FindClipIndex(vis.sliceName);
                        if (found < subAsset->clips.size()) scIdx = found;
                    }
                    if (!anim2d::Anim2DRuntime::EvaluateClipPose(
                            *subAsset, scIdx, vis.localTimeSec, activeAnim2dPose->dir32, subAsset->clips[scIdx].name, scratchSubAnimPose_) ||
                        scratchSubAnimPose_.visuals.empty()) {
                        return;
                    }
                    const float halfRad = 0.5f * vis.rotationDeg * kDegToRad;
                    const FloatMat4 equipMat = parentMat.Multiply(FloatMat4::Trs(
                        vis.localX, vis.localY, 0.0f,
                        0.0f, 0.0f, std::sin(halfRad), std::cos(halfRad),
                        vis.scaleX, vis.scaleY, 1.0f));
                    for (const auto& sv : scratchSubAnimPose_.visuals) {
                        submitAnimLeafVisual(sv, equipMat, baseOrder + vis.sortingOrderOffset, vis.flipX, vis.flipY);
                    }
                    return;
                }
                submitAnimLeafVisual(vis, parentMat, baseOrder, false, false);
            };

            for (const auto& vis : activeAnim2dPose->visuals) {
                submitAnimVisual(vis, baseWorld, baseSp.sortingOrder);
            }
        } else if (effectiveSprite) {
            FloatMat4 spriteWorld = ApplyBillboardModeToWorldMatrix(entityWorld, camera, effectiveSprite->billboardMode);
            if (effectiveSprite->pixelSnap) {
                spriteWorld.m[3] = std::round(spriteWorld.m[3] * 32.0f) / 32.0f;
                spriteWorld.m[7] = std::round(spriteWorld.m[7] * 32.0f) / 32.0f;
            }
            if (isSpriteVisible(*effectiveSprite, spriteWorld)) {
                const auto& sp = *effectiveSprite;
                RhiTextureHandle spTex = kInvalidRhiTexture;
                RhiTextureHandle spNormalTex = kInvalidRhiTexture;
                RhiTextureHandle spEmissiveTex = kInvalidRhiTexture;
                const CachedTextureMeta* spMeta = nullptr;
                if (!sp.texturePath.empty()) {
                    const std::filesystem::path fullSp = ResolveAssetPath(options.assetRootDir, sp.texturePath);
                    spTex = GetOrUploadTextureFromFile(target, fullSp);
                    spMeta = &GetOrLoadTextureMeta(fullSp);
                }
                if (!sp.normalMapPath.empty()) {
                    spNormalTex = GetOrUploadTextureFromFile(target, ResolveAssetPath(options.assetRootDir, sp.normalMapPath));
                }
                if (!sp.emissiveMapPath.empty()) {
                    spEmissiveTex = GetOrUploadTextureFromFile(target, ResolveAssetPath(options.assetRootDir, sp.emissiveMapPath));
                }
                SpriteQuad2DDesc q{};
                q.worldTransform = spriteWorld;
                q.size = sp.size;
                q.pivot = sp.pivot;
                q.uvRect = sp.uvRect;
                q.nineSliceBorders = sp.nineSliceBorders;
                q.color = sp.color;
                q.maskTint = sp.maskTint;
                q.texture = spTex;
                q.normalTexture = spNormalTex;
                q.emissiveTexture = spEmissiveTex;
                q.packedSpriteMaps = (spNormalTex != kInvalidRhiTexture) ||
                                     (spEmissiveTex != kInvalidRhiTexture) ||
                                     (sp.maskTint.a > 0.001f);
                q.sortingOrder = sp.sortingOrder;
                q.ySort = sp.ySortEnabled;
                q.flipX = sp.flipX;
                q.flipY = sp.flipY;
                q.pixelSnap = sp.pixelSnap;
                q.lit2D = use2DLighting;
                q.blendMode = RhiBlendMode::Alpha;
                q.pickId = effPickId;

                if (spMeta && spMeta->importMeta.valid) {
                    const std::uint32_t tw = spMeta->width > 0u
                        ? spMeta->width
                        : static_cast<std::uint32_t>(std::max(0, spMeta->importMeta.texW));
                    const std::uint32_t th = spMeta->height > 0u
                        ? spMeta->height
                        : static_cast<std::uint32_t>(std::max(0, spMeta->importMeta.texH));
                    const float invPpu = 1.0f / std::max(1.0f, spMeta->importMeta.pixelsPerUnit);
                    bool nineSliceApplied =
                        (q.nineSliceBorders.x > 1e-6f || q.nineSliceBorders.y > 1e-6f ||
                         q.nineSliceBorders.z > 1e-6f || q.nineSliceBorders.w > 1e-6f);

                    if (!sp.sliceName.empty()) {
                        if (const auto* sl = spMeta->importMeta.FindSlice(sp.sliceName)) {
                            if (sl->hasPixelRect && tw > 0u && th > 0u) {
                                q.uvRect = {
                                    static_cast<float>(sl->pxX) / static_cast<float>(tw),
                                    static_cast<float>(sl->pxY) / static_cast<float>(th),
                                    static_cast<float>(sl->pxX + sl->pxW) / static_cast<float>(tw),
                                    static_cast<float>(sl->pxY + sl->pxH) / static_cast<float>(th)};
                            } else if (sl->hasExplicitUv) {
                                q.uvRect = {sl->u0, sl->v0, sl->u1, sl->v1};
                            }
                            if (sl->hasPivot) {
                                q.pivot = {sp.flipX ? (1.0f - sl->pivotX) : sl->pivotX, sl->pivotY};
                            }
                            if (!nineSliceApplied && sl->hasNineSlice) {
                                q.nineSliceBorders = {
                                    std::max(0.0f, sl->nineSliceBordersPx[0] * invPpu),
                                    std::max(0.0f, sl->nineSliceBordersPx[1] * invPpu),
                                    std::max(0.0f, sl->nineSliceBordersPx[2] * invPpu),
                                    std::max(0.0f, sl->nineSliceBordersPx[3] * invPpu)};
                                nineSliceApplied = true;
                            }
                        }
                    }
                    if (!nineSliceApplied && spMeta->importMeta.hasNineSlice) {
                        q.nineSliceBorders = {
                            std::max(0.0f, spMeta->importMeta.nineSliceBordersPx[0] * invPpu),
                            std::max(0.0f, spMeta->importMeta.nineSliceBordersPx[1] * invPpu),
                            std::max(0.0f, spMeta->importMeta.nineSliceBordersPx[2] * invPpu),
                            std::max(0.0f, spMeta->importMeta.nineSliceBordersPx[3] * invPpu)};
                    }
                }
                spriteBatch2D_.SubmitQuad(q);
            }
        }

        if (e.particleEmitter2D.has_value()) {
            const auto& pe = *e.particleEmitter2D;
            RhiTextureHandle peTex = kInvalidRhiTexture;
            const CachedTextureMeta* peMeta = nullptr;
            if (!pe.texturePath.empty()) {
                const std::filesystem::path fullPe = ResolveAssetPath(options.assetRootDir, pe.texturePath);
                peTex = GetOrUploadTextureFromFile(target, fullPe);
                peMeta = &GetOrLoadTextureMeta(fullPe);
            }
            std::vector<std::string_view> peSlices;
            if (!pe.sliceNamesCsv.empty()) {
                std::size_t pos = 0u;
                while (pos <= pe.sliceNamesCsv.size()) {
                    const std::size_t comma = pe.sliceNamesCsv.find(',', pos);
                    const std::string_view seg = (comma == std::string_view::npos)
                        ? std::string_view(pe.sliceNamesCsv).substr(pos)
                        : std::string_view(pe.sliceNamesCsv).substr(pos, comma - pos);
                    if (!seg.empty()) peSlices.push_back(seg);
                    if (comma == std::string_view::npos) break;
                    pos = comma + 1u;
                }
            }

            const float life = std::max(0.05f, pe.lifetime);
            const float simTime = (options.elapsedTimeSec > 0.0f) ? options.elapsedTimeSec : (life * 0.45f);
            const float halfSpreadRad = pe.spreadDeg * 0.5f * kDegToRad;

            auto submitOneParticle = [&](std::uint64_t seed, float age, int zIndex) {
                if (age < 0.0f || age >= life) return;
                auto nextUnit = [&]() noexcept -> float {
                    seed ^= seed >> 12u;
                    seed ^= seed << 25u;
                    seed ^= seed >> 27u;
                    const std::uint32_t v = static_cast<std::uint32_t>((seed * 2685821657736338717ULL) >> 32u);
                    return static_cast<float>(v & 0xFFFFu) * (1.0f / 65535.0f);
                };
                const float angleJitter = (nextUnit() * 2.0f - 1.0f) * halfSpreadRad;
                const float speedScale = 0.75f + 0.50f * nextUnit();
                const float u = std::clamp(age / life, 0.0f, 1.0f);
                const float ang = (90.0f * kDegToRad) + angleJitter;
                const float vx = std::cos(ang) * pe.speed * speedScale;
                const float vy = std::sin(ang) * pe.speed * speedScale;
                const float lx = vx * age;
                const float ly = vy * age + 0.5f * pe.gravityY * age * age;
                const float sz = std::max(0.01f, pe.startSize + (pe.endSize - pe.startSize) * u);

                SpriteQuad2DDesc pq{};
                pq.worldTransform = entityWorld.Multiply(FloatMat4::Trs(
                    lx, ly, 0.02f + static_cast<float>(zIndex) * 0.0002f,
                    0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f));
                pq.size = {sz, sz};
                pq.texture = peTex;
                if (peMeta && peMeta->importMeta.valid && !peSlices.empty()) {
                    std::size_t sfIdx = 0u;
                    if (pe.frameFps > 0.05f) {
                        sfIdx = static_cast<std::size_t>(std::floor(age * pe.frameFps)) % peSlices.size();
                    } else {
                        sfIdx = std::min<std::size_t>(
                            peSlices.size() - 1u,
                            static_cast<std::size_t>(u * static_cast<float>(peSlices.size())));
                    }
                    if (const auto* sl = peMeta->importMeta.FindSlice(peSlices[sfIdx])) {
                        const std::uint32_t tw = peMeta->width > 0u ? peMeta->width : static_cast<std::uint32_t>(std::max(1, peMeta->importMeta.texW));
                        const std::uint32_t th = peMeta->height > 0u ? peMeta->height : static_cast<std::uint32_t>(std::max(1, peMeta->importMeta.texH));
                        if (sl->hasPixelRect && tw > 0u && th > 0u) {
                            pq.uvRect = {
                                static_cast<float>(sl->pxX) / static_cast<float>(tw),
                                static_cast<float>(sl->pxY) / static_cast<float>(th),
                                static_cast<float>(sl->pxX + sl->pxW) / static_cast<float>(tw),
                                static_cast<float>(sl->pxY + sl->pxH) / static_cast<float>(th)};
                        } else if (sl->hasExplicitUv) {
                            pq.uvRect = {sl->u0, sl->v0, sl->u1, sl->v1};
                        }
                    }
                }
                pq.color = FloatColor{
                    pe.startColor.r + (pe.endColor.r - pe.startColor.r) * u,
                    pe.startColor.g + (pe.endColor.g - pe.startColor.g) * u,
                    pe.startColor.b + (pe.endColor.b - pe.startColor.b) * u,
                    pe.startColor.a + (pe.endColor.a - pe.startColor.a) * u};
                pq.sortingOrder = socketHasOrder ? socketSortingOrder : pe.sortingOrder;
                pq.lit2D = (pe.blendMode == 0) && use2DLighting && (peTex != kInvalidRhiTexture);
                pq.pickId = pickId;
                spriteBatch2D_.SubmitQuad(pq);
            };

            if (pe.emitting && pe.emissionRate > 0.001f) {
                const int count = std::clamp(static_cast<int>(std::ceil(pe.emissionRate * life)), 1, 96);
                for (int p = 0; p < count; ++p) {
                    const std::uint64_t baseSeed = (e.id * 2654435761ULL) ^ (static_cast<std::uint64_t>(p + 1) * 2246822519ULL);
                    std::uint64_t ps = baseSeed;
                    ps ^= ps >> 12u; ps ^= ps << 25u; ps ^= ps >> 27u;
                    const float phase = static_cast<float>(((ps * 2685821657736338717ULL) >> 32u) & 0xFFFFu) * (1.0f / 65535.0f);
                    const float cycleLen = life * (1.0f + std::clamp(pe.intervalJitter, 0.0f, 1.0f) * 1.5f);
                    const float age = std::fmod(simTime + phase * cycleLen, cycleLen);
                    submitOneParticle(baseSeed, age, p);
                }
            }

            if (options.liveParticleBursts2D) {
                const auto bIt = options.liveParticleBursts2D->find(pickId);
                if (bIt != options.liveParticleBursts2D->end()) {
                    for (std::size_t bi = 0u; bi < bIt->second.size(); ++bi) {
                        const float age = options.elapsedTimeSec - bIt->second[bi];
                        const std::uint64_t bSeed = (e.id * 2654435761ULL) ^ (static_cast<std::uint64_t>(bi + 77u) * 2246822519ULL);
                        submitOneParticle(bSeed, age, static_cast<int>(bi) + 100);
                    }
                }
            }
        }

        if (e.particleEmitter3D.has_value() && e.particleEmitter3D->emitting) {
            const auto& pe = *e.particleEmitter3D;
            const float life = std::max(0.05f, pe.lifetime);
            const float simTime = (options.elapsedTimeSec > 0.0f) ? options.elapsedTimeSec : (life * 0.45f);
            const int count = std::clamp(static_cast<int>(std::ceil(pe.emissionRate * life)), 1, 128);
            const float halfSpreadRad = pe.spreadDeg * 0.5f * kDegToRad;
            FloatVec3 basisX{}, basisY{}, basisZ{};
            ExtractOrthonormalBasis(&entityWorld, basisX, basisY, basisZ);
            const FloatVec3 emitOrigin{entityWorld.m[3], entityWorld.m[7], entityWorld.m[11]};

            for (int p = 0; p < count; ++p) {
                std::uint64_t seed = (e.id * 2654435761ULL) ^ (static_cast<std::uint64_t>(p + 1) * 2246822519ULL) ^ 0x9E3779B97F4A7C15ULL;
                auto nextUnit = [&]() noexcept -> float {
                    seed ^= seed >> 12u;
                    seed ^= seed << 25u;
                    seed ^= seed >> 27u;
                    const std::uint32_t v = static_cast<std::uint32_t>((seed * 2685821657736338717ULL) >> 32u);
                    return static_cast<float>(v & 0xFFFFu) * (1.0f / 65535.0f);
                };
                const float phase = nextUnit();
                const float theta = nextUnit() * halfSpreadRad;
                const float phi = nextUnit() * kTwoPi;
                const float speedScale = 0.75f + 0.50f * nextUnit();
                const float age = std::fmod(simTime + phase * life, life);
                const float u = std::clamp(age / life, 0.0f, 1.0f);

                const float sinT = std::sin(theta);
                const float cosT = std::cos(theta);
                const float dirLx = sinT * std::cos(phi);
                const float dirLy = cosT;
                const float dirLz = sinT * std::sin(phi);
                const float spd = pe.speed * speedScale;

                FloatVec3 worldPos{};
                if (pe.worldSpace) {
                    const float vx = (basisX.x * dirLx + basisY.x * dirLy + basisZ.x * dirLz) * spd;
                    const float vy = (basisX.y * dirLx + basisY.y * dirLy + basisZ.y * dirLz) * spd;
                    const float vz = (basisX.z * dirLx + basisY.z * dirLy + basisZ.z * dirLz) * spd;
                    worldPos = {
                        emitOrigin.x + vx * age,
                        emitOrigin.y + vy * age + 0.5f * pe.gravityY * age * age,
                        emitOrigin.z + vz * age};
                } else {
                    const float lx = dirLx * spd * age;
                    const float ly = dirLy * spd * age + 0.5f * pe.gravityY * age * age;
                    const float lz = dirLz * spd * age;
                    const Float4 wp = entityWorld.TransformVec4(lx, ly, lz, 1.0f);
                    worldPos = {wp.x, wp.y, wp.z};
                }

                const float sz = std::max(0.01f, pe.startSize + (pe.endSize - pe.startSize) * u);
                const float dxCam = worldPos.x - camera.position.x;
                const float dyCam = worldPos.y - camera.position.y;
                const float dzCam = worldPos.z - camera.position.z;
                const float distCam = std::sqrt(dxCam * dxCam + dyCam * dyCam + dzCam * dzCam);

                SpriteQuad2DDesc pq{};
                pq.worldTransform = ApplyBillboardModeToWorldMatrix(
                    FloatMat4::Trs(worldPos.x, worldPos.y, worldPos.z, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f),
                    camera,
                    2);
                pq.size = {sz, sz};
                pq.color = FloatColor{
                    pe.startColor.r + (pe.endColor.r - pe.startColor.r) * u,
                    pe.startColor.g + (pe.endColor.g - pe.startColor.g) * u,
                    pe.startColor.b + (pe.endColor.b - pe.startColor.b) * u,
                    pe.startColor.a + (pe.endColor.a - pe.startColor.a) * u};
                pq.sortingOrder = 1200 - std::clamp(static_cast<int>(distCam * 16.0f), 0, 1150);
                pq.lit2D = false;
                pq.pickId = pickId;
                spriteBatch2D_.SubmitQuad(pq);
            }
        }

        if (e.motionScene.has_value()) {
            const auto& ms = *e.motionScene;
            const FloatMat4 actorBase = (ms.worldSpace3D && ms.billboard3D)
                ? ApplyBillboardModeToWorldMatrix(entityWorld, camera, 1)
                : entityWorld;
            const float invPpu = 1.0f / std::max(1.0f, ms.pixelsPerUnit);

            const aero::motion::MotionDocumentView* docPtr = nullptr;
            std::vector<aero::motion::MotionEvaluatedNodePose> evalPoses;
            std::vector<aero::motion::MotionMat2D> worldMats;
            aero::motion::ConstSpan<aero::motion::MotionEvaluatedNodePose> poseSpan;

            if (options.liveMotionRuntime && options.liveMotionInstances) {
                const auto hIt = options.liveMotionInstances->find(pickId);
                if (hIt != options.liveMotionInstances->end() && options.liveMotionRuntime->IsAlive(hIt->second)) {
                    docPtr = options.liveMotionRuntime->GetDocumentView(hIt->second);
                    poseSpan = options.liveMotionRuntime->GetEvaluatedNodes(hIt->second);
                    options.liveMotionRuntime->ComputeArtboardNodeWorldMatrices(hIt->second, worldMats);
                }
            }
            std::shared_ptr<const aero::motion::MotionDocumentOwner> cachedDoc;
            if (!docPtr && !ms.sourcePath.empty()) {
                cachedDoc = GetOrLoadMotionDoc(ResolveAssetPath(options.assetRootDir, ms.sourcePath));
                if (cachedDoc && cachedDoc->Valid()) {
                    docPtr = &cachedDoc->View();
                    const auto& ab = docPtr->artboards[0];
                    std::uint8_t drvKind = 0u;
                    std::uint32_t drvId = 0u;
                    if (ab.stateMachinesRange.count > 0u) {
                        drvKind = 1u;
                    } else if (ab.clipsRange.count > 0u) {
                        drvKind = 2u;
                    }
                    aero::motion::UnifiedMotionRuntime::EvaluateNestedArtboardPose(
                        *docPtr, 0u, drvKind, drvId, options.elapsedTimeSec, ms.speed, ms.autoPlay, evalPoses, worldMats);
                    poseSpan = aero::motion::ConstSpan<aero::motion::MotionEvaluatedNodePose>(
                        evalPoses.data(), evalPoses.size());
                }
            }

            bool emittedAnyShape = false;
            if (docPtr && !docPtr->artboards.empty()) {
                const auto& ab = docPtr->artboards[0];
                const auto abNodes = docPtr->nodes.subspan(ab.nodesRange.offset, ab.nodesRange.count);
                if (worldMats.size() < abNodes.size()) {
                    aero::motion::UnifiedMotionRuntime::ComputeArtboardNodeWorldMatrices(*docPtr, 0u, poseSpan, worldMats);
                }
                const float centerOffX = ab.width * 0.5f;
                const float centerOffY = ab.height * 0.5f;

                for (std::size_t ni = 0u; ni < abNodes.size(); ++ni) {
                    const auto& nd = abNodes[ni];
                    const bool hidden = (ni < poseSpan.size()) ? poseSpan[ni].hidden : (nd.hidden != 0u);
                    if (hidden) continue;
                    const float nodeOpacity = (ni < poseSpan.size()) ? poseSpan[ni].opacity : nd.opacity;
                    if (nodeOpacity <= 0.001f) continue;

                    const auto& m2 = worldMats[ni];
                    const std::uint32_t globalNi = ab.nodesRange.offset + static_cast<std::uint32_t>(ni);

                    // Unified 2D Sprite-Sheet Frame / Slot Attachment emission
                    if (!docPtr->spriteFrames.empty()) {
                        std::uint32_t sfIdx = aero::motion::kMotionInvalidIndex;
                        if (ni < poseSpan.size() &&
                            (poseSpan[ni].hasSlotAttachmentOverride ||
                             poseSpan[ni].slotAttachmentIdx != aero::motion::kMotionInvalidIndex)) {
                            sfIdx = poseSpan[ni].slotAttachmentIdx;
                        } else {
                            for (const auto& sl : docPtr->slots) {
                                if (sl.anchorNodeIdx == globalNi || sl.anchorNodeIdx == static_cast<std::uint32_t>(ni)) {
                                    sfIdx = sl.defaultAttachmentIdx;
                                    break;
                                }
                            }
                            if (sfIdx == aero::motion::kMotionInvalidIndex) {
                                for (std::uint32_t si = 0u; si < docPtr->spriteFrames.size(); ++si) {
                                    if (docPtr->spriteFrames[si].ownerNodeIdx == globalNi ||
                                        docPtr->spriteFrames[si].ownerNodeIdx == static_cast<std::uint32_t>(ni)) {
                                        sfIdx = si;
                                        break;
                                    }
                                }
                            }
                        }
                        if (sfIdx < docPtr->spriteFrames.size()) {
                            const auto& sf = docPtr->spriteFrames[sfIdx];
                            const std::string_view texUri = docPtr->ResolveString(sf.textureUri);
                            const std::string_view slName = docPtr->ResolveString(sf.sliceName);
                            RhiTextureHandle sfTex = kInvalidRhiTexture;
                            const CachedTextureMeta* sfMeta = nullptr;
                            if (!texUri.empty()) {
                                const std::filesystem::path fullSf = ResolveAssetPath(options.assetRootDir, std::string(texUri));
                                sfTex = GetOrUploadTextureFromFile(target, fullSf);
                                sfMeta = &GetOrLoadTextureMeta(fullSf);
                            }

                            FloatVec4 uvRect{0.0f, 0.0f, 1.0f, 1.0f};
                            float frameW = 64.0f;
                            float frameH = 64.0f;
                            if (sfMeta && sfMeta->importMeta.valid) {
                                const std::uint32_t tw = sfMeta->width > 0u
                                    ? sfMeta->width
                                    : static_cast<std::uint32_t>(std::max(0, sfMeta->importMeta.texW));
                                const std::uint32_t th = sfMeta->height > 0u
                                    ? sfMeta->height
                                    : static_cast<std::uint32_t>(std::max(0, sfMeta->importMeta.texH));
                                if (tw > 0u && th > 0u) {
                                    frameW = static_cast<float>(tw);
                                    frameH = static_cast<float>(th);
                                }
                                if (!slName.empty()) {
                                    if (const auto* sl = sfMeta->importMeta.FindSlice(slName)) {
                                        if (sl->hasPixelRect && tw > 0u && th > 0u) {
                                            uvRect = {
                                                static_cast<float>(sl->pxX) / static_cast<float>(tw),
                                                static_cast<float>(sl->pxY) / static_cast<float>(th),
                                                static_cast<float>(sl->pxX + sl->pxW) / static_cast<float>(tw),
                                                static_cast<float>(sl->pxY + sl->pxH) / static_cast<float>(th)};
                                            frameW = static_cast<float>(std::max(1, sl->pxW));
                                            frameH = static_cast<float>(std::max(1, sl->pxH));
                                        } else if (sl->hasExplicitUv) {
                                            uvRect = {sl->u0, sl->v0, sl->u1, sl->v1};
                                        }
                                    }
                                }
                            } else if (sfMeta && sfMeta->width > 0u && sfMeta->height > 0u) {
                                frameW = static_cast<float>(sfMeta->width);
                                frameH = static_cast<float>(sfMeta->height);
                            }

                            const float wx = (m2.tx - centerOffX) * invPpu;
                            const float wy = (centerOffY - m2.ty) * invPpu;
                            const float sx = std::sqrt(m2.m00 * m2.m00 + m2.m10 * m2.m10) * sf.scaleX;
                            const float sy = std::sqrt(m2.m01 * m2.m01 + m2.m11 * m2.m11) * sf.scaleY;
                            const float rotZ = -std::atan2(m2.m10, m2.m00);
                            const float halfZ = 0.5f * rotZ;

                            FloatColor sprCol{1.0f, 1.0f, 1.0f, nodeOpacity};
                            if (ni < poseSpan.size() && poseSpan[ni].hasFillColorOverride) {
                                sprCol = UnpackMotionArgb(poseSpan[ni].fillColorOverride, nodeOpacity);
                            }

                            SpriteQuad2DDesc sq{};
                            sq.worldTransform = actorBase.Multiply(FloatMat4::Trs(
                                wx, wy, static_cast<float>(ni) * 0.001f,
                                0.0f, 0.0f, std::sin(halfZ), std::cos(halfZ),
                                sx, sy, 1.0f));
                            sq.size = {frameW * invPpu, frameH * invPpu};
                            sq.pivot = {sf.pivotX, sf.pivotY};
                            sq.uvRect = uvRect;
                            sq.color = sprCol;
                            sq.texture = sfTex;
                            sq.flipX = (sf.flipFlags & 1u) != 0u;
                            sq.flipY = (sf.flipFlags & 2u) != 0u;
                            sq.sortingOrder = (e.sprite2D.has_value() ? (e.sprite2D->sortingOrder + 1) : 10) + static_cast<int>(ni);
                            sq.ySort = e.sprite2D.has_value() ? e.sprite2D->ySortEnabled : false;
                            sq.lit2D = use2DLighting;
                            sq.pickId = pickId;
                            spriteBatch2D_.SubmitQuad(sq);
                            emittedAnyShape = true;
                        }
                    }

                    if (nd.pathsRange.count == 0u) continue;

                    FloatColor fillCol{0.35f, 0.78f, 0.98f, nodeOpacity};
                    const auto paints = docPtr->paints.subspan(nd.paintsRange.offset, nd.paintsRange.count);
                    for (const auto& pt : paints) {
                        if (pt.enabled != 0u && pt.isStroke == 0u) {
                            const std::uint32_t argb = (ni < poseSpan.size() && poseSpan[ni].hasFillColorOverride)
                                ? poseSpan[ni].fillColorOverride
                                : pt.solidArgb;
                            fillCol = UnpackMotionArgb(argb, nodeOpacity * pt.opacity);
                            break;
                        }
                    }

                    const auto paths = docPtr->paths.subspan(nd.pathsRange.offset, nd.pathsRange.count);
                    for (const auto& pathDef : paths) {
                        float pw = (ni < poseSpan.size() && poseSpan[ni].hasWidthOverride) ? poseSpan[ni].width : pathDef.width;
                        float ph = (ni < poseSpan.size() && poseSpan[ni].hasHeightOverride) ? poseSpan[ni].height : pathDef.height;
                        if (pw <= 0.01f && ph <= 0.01f && pathDef.verticesRange.count > 0u) {
                            const auto verts = docPtr->pathVertices.subspan(pathDef.verticesRange.offset, pathDef.verticesRange.count);
                            float minX = 1e9f, minY = 1e9f, maxX = -1e9f, maxY = -1e9f;
                            for (const auto& pv : verts) {
                                minX = std::min(minX, pv.x); maxX = std::max(maxX, pv.x);
                                minY = std::min(minY, pv.y); maxY = std::max(maxY, pv.y);
                            }
                            pw = std::max(4.0f, maxX - minX);
                            ph = std::max(4.0f, maxY - minY);
                        }
                        if (pw <= 0.01f || ph <= 0.01f) continue;

                        const float wx = (m2.tx - centerOffX) * invPpu;
                        const float wy = (centerOffY - m2.ty) * invPpu;
                        const float sx = std::sqrt(m2.m00 * m2.m00 + m2.m10 * m2.m10);
                        const float sy = std::sqrt(m2.m01 * m2.m01 + m2.m11 * m2.m11);
                        const float rotZ = -std::atan2(m2.m10, m2.m00);
                        const float halfZ = 0.5f * rotZ;

                        SpriteQuad2DDesc mq{};
                        mq.worldTransform = actorBase.Multiply(FloatMat4::Trs(
                            wx, wy, static_cast<float>(ni) * 0.001f,
                            0.0f, 0.0f, std::sin(halfZ), std::cos(halfZ),
                            sx, sy, 1.0f));
                        mq.size = {pw * invPpu, ph * invPpu};
                        mq.pivot = {pathDef.originX, 1.0f - pathDef.originY};
                        mq.color = fillCol;
                        mq.sortingOrder = 10 + static_cast<int>(ni);
                        mq.lit2D = use2DLighting;
                        mq.pickId = pickId;
                        spriteBatch2D_.SubmitQuad(mq);
                        emittedAnyShape = true;
                    }
                }
            }
            if (!emittedAnyShape) {
                SpriteQuad2DDesc placeholder{};
                placeholder.worldTransform = actorBase;
                placeholder.size = {0.9f, 0.9f};
                placeholder.color = {0.28f, 0.72f, 0.96f, 0.85f};
                placeholder.sortingOrder = 5;
                placeholder.lit2D = use2DLighting;
                placeholder.pickId = pickId;
                spriteBatch2D_.SubmitQuad(placeholder);
            }
        }

        if (e.uiDocumentMount.has_value() && e.uiDocumentMount->worldSpace) {
            const auto& ui = *e.uiDocumentMount;
            SpriteQuad2DDesc uq{};
            uq.worldTransform = entityWorld;
            uq.size = {std::max(0.1f, ui.worldSize.x), std::max(0.1f, ui.worldSize.y)};
            uq.color = {0.10f, 0.16f, 0.26f, 0.88f};
            uq.sortingOrder = 15;
            uq.lit2D = false;
            uq.pickId = pickId;
            spriteBatch2D_.SubmitQuad(uq);
        }
    }

    if (options.liveOverlayQuads2D && !options.liveOverlayQuads2D->empty()) {
        for (const auto& oq : *options.liveOverlayQuads2D) {
            const float halfRot = 0.5f * oq.rotationRad;
            SpriteQuad2DDesc q{};
            q.worldTransform = FloatMat4::Trs(
                oq.center.x, oq.center.y, 0.05f,
                0.0f, 0.0f, std::sin(halfRot), std::cos(halfRot),
                1.0f, 1.0f, 1.0f);
            q.size = oq.size;
            q.pivot = {0.5f, 0.5f};
            q.color = oq.color;
            q.texture = kInvalidRhiTexture;
            q.sortingOrder = oq.sortingOrder;
            q.lit2D = false;
            q.pickId = 0u;
            spriteBatch2D_.SubmitQuad(q);
        }
    }

    lastSpriteBatchQuads_ = spriteBatch2D_.QueuedQuadCount();
    (void)spriteBatch2D_.Flush(target, viewProj, sun, camera.position);

    // 3. Editor Debug Gizmos (Colliders, Camera Frustums, Lights)
    const bool draw2DColliders = options.drawColliderGizmos || options.draw2DColliderGizmos;
    if (draw2DColliders || options.drawCameraGizmos || options.drawLightGizmos) {
        for (std::size_t i = 0; i < entities.size(); ++i) {
            if (!isActiveHierarchy(i)) continue;
            const EntityRecord& e = entities[i].resolved;
            if (options.skipLockedGizmos && e.locked) continue;
            const FloatMat4 wm = worldMatrixOf(i);

            if (draw2DColliders && e.collision2D.has_value()) {
                const auto& c = *e.collision2D;
                float r = 0.22f, g = 0.94f, b = 0.42f, alpha = 0.95f;
                if (c.disabled) {
                    r = 0.55f; g = 0.58f; b = 0.62f; alpha = 0.45f;
                } else if (c.role == 1) {
                    r = 1.0f; g = 0.25f; b = 0.28f;
                } else if (c.role == 2) {
                    r = 1.0f; g = 0.85f; b = 0.22f;
                } else if (c.isTrigger || c.role == 3) {
                    r = 0.18f; g = 0.85f; b = 0.96f;
                }
                if (c.shapeKind == 1) {
                    constexpr int kSegs = 20;
                    const float rad = std::max(0.05f, c.radius);
                    for (int k = 0; k < kSegs; ++k) {
                        const float a0 = (static_cast<float>(k) / static_cast<float>(kSegs)) * 6.2831853f;
                        const float a1 = (static_cast<float>(k + 1) / static_cast<float>(kSegs)) * 6.2831853f;
                        const Float4 p0 = wm.TransformVec4(c.offset.x + std::cos(a0) * rad, c.offset.y + std::sin(a0) * rad, 0.02f, 1.0f);
                        const Float4 p1 = wm.TransformVec4(c.offset.x + std::cos(a1) * rad, c.offset.y + std::sin(a1) * rad, 0.02f, 1.0f);
                        target.DrawLine3D(p0.x, p0.y, p0.z, p1.x, p1.y, p1.z, viewProj, r, g, b, alpha, false);
                    }
                } else {
                    const FloatVec3 pts[4] = {
                        {c.offset.x - c.halfExtents.x, c.offset.y - c.halfExtents.y, 0.02f},
                        {c.offset.x + c.halfExtents.x, c.offset.y - c.halfExtents.y, 0.02f},
                        {c.offset.x + c.halfExtents.x, c.offset.y + c.halfExtents.y, 0.02f},
                        {c.offset.x - c.halfExtents.x, c.offset.y + c.halfExtents.y, 0.02f}};
                    Float4 wpts[4];
                    for (int k = 0; k < 4; ++k) {
                        wpts[k] = wm.TransformVec4(pts[k].x, pts[k].y, pts[k].z, 1.0f);
                    }
                    for (int k = 0; k < 4; ++k) {
                        const int nk = (k + 1) % 4;
                        target.DrawLine3D(wpts[k].x, wpts[k].y, wpts[k].z, wpts[nk].x, wpts[nk].y, wpts[nk].z, viewProj, r, g, b, alpha, false);
                    }
                }
            }

            if (draw2DColliders && (e.tilemap2D.has_value() || e.tilemapLayer.has_value())) {
                std::vector<TileColliderStrip2D> strips;
                if (e.tilemap2D.has_value() && e.tilemap2D->collisionEnabled) {
                    const TextureImportMetadata* tsMeta = nullptr;
                    if (!e.tilemap2D->tilesetPath.empty()) {
                        tsMeta = &GetOrLoadTextureMeta(ResolveAssetPath(options.assetRootDir, e.tilemap2D->tilesetPath)).importMeta;
                    }
                    FloatTransform3D approxTr = e.localTransform;
                    approxTr.position = {wm.m[3], wm.m[7], wm.m[11]};
                    e.tilemap2D->BakeMergedColliderStrips(e.id, approxTr, strips, tsMeta);
                }
                if (e.tilemapLayer.has_value() && e.tilemapLayer->collisionEnabled) {
                    const TilemapGrid* pg = resolveAncestorGrid(i);
                    const int ew = e.tilemapLayer->width > 0 ? e.tilemapLayer->width : (pg ? pg->width : 8);
                    const int eh = e.tilemapLayer->height > 0 ? e.tilemapLayer->height : (pg ? pg->height : 4);
                    const float ets = e.tilemapLayer->tileSize > 0.0f ? e.tilemapLayer->tileSize : (pg ? pg->tileSize : 1.0f);
                    const std::string& effTsAssetPath = !e.tilemapLayer->tileSetPath.empty()
                        ? e.tilemapLayer->tileSetPath
                        : (pg ? pg->tileSetPath : std::string{});
                    const std::string& effTsPath = !e.tilemapLayer->tilesetPath.empty()
                        ? e.tilemapLayer->tilesetPath
                        : (pg ? pg->tilesetPath : std::string{});
                    const TileSetAsset* tsAsset = !effTsAssetPath.empty()
                        ? GetOrLoadTileSet(ResolveAssetPath(options.assetRootDir, effTsAssetPath))
                        : ((effTsPath.size() > 9u && effTsPath.compare(effTsPath.size() - 9u, 9u, ".atileset") == 0)
                            ? GetOrLoadTileSet(ResolveAssetPath(options.assetRootDir, effTsPath))
                            : nullptr);
                    const TextureImportMetadata* tsMeta = nullptr;
                    if (!tsAsset && !effTsPath.empty()) {
                        tsMeta = &GetOrLoadTextureMeta(ResolveAssetPath(options.assetRootDir, effTsPath)).importMeta;
                    }
                    FloatTransform3D approxTr = e.localTransform;
                    approxTr.position = {wm.m[3], wm.m[7], wm.m[11]};
                    approxTr.scale.x = std::sqrt(wm.m[0] * wm.m[0] + wm.m[4] * wm.m[4]);
                    approxTr.scale.y = std::sqrt(wm.m[1] * wm.m[1] + wm.m[5] * wm.m[5]);
                    std::vector<TileColliderStrip2D> lStrips;
                    e.tilemapLayer->BakeMergedColliderStrips(e.id, ew, eh, ets, approxTr, lStrips, tsMeta, tsAsset, pg);
                    strips.insert(strips.end(), lStrips.begin(), lStrips.end());
                }
                for (const auto& st : strips) {
                    const float r = st.oneWay ? 0.98f : 0.20f;
                    const float g = st.oneWay ? 0.78f : 0.92f;
                    const float b = st.oneWay ? 0.22f : 0.55f;
                    const float x0 = static_cast<float>(st.minX);
                    const float x1 = static_cast<float>(st.maxX);
                    const float y0 = static_cast<float>(st.minY);
                    const float y1 = static_cast<float>(st.maxY);
                    if (st.shapeKind == 1u) {
                        target.DrawLine3D(x0, y0, 0.03f, x1, y0, 0.03f, viewProj, r, g, b, 0.95f, false);
                        target.DrawLine3D(x1, y0, 0.03f, x1, y1, 0.03f, viewProj, r, g, b, 0.95f, false);
                        target.DrawLine3D(x1, y1, 0.03f, x0, y0, 0.03f, viewProj, r, g, b, 0.95f, false);
                    } else if (st.shapeKind == 2u) {
                        target.DrawLine3D(x0, y0, 0.03f, x1, y0, 0.03f, viewProj, r, g, b, 0.95f, false);
                        target.DrawLine3D(x0, y1, 0.03f, x0, y0, 0.03f, viewProj, r, g, b, 0.95f, false);
                        target.DrawLine3D(x1, y0, 0.03f, x0, y1, 0.03f, viewProj, r, g, b, 0.95f, false);
                    } else {
                        target.DrawLine3D(x0, y0, 0.03f, x1, y0, 0.03f, viewProj, r, g, b, 0.90f, false);
                        target.DrawLine3D(x1, y0, 0.03f, x1, y1, 0.03f, viewProj, r, g, b, 0.90f, false);
                        target.DrawLine3D(x1, y1, 0.03f, x0, y1, 0.03f, viewProj, r, g, b, 0.90f, false);
                        target.DrawLine3D(x0, y1, 0.03f, x0, y0, 0.03f, viewProj, r, g, b, 0.90f, false);
                    }
                }
            }

            if (draw2DColliders && e.animator2D.has_value() && options.liveAnim2DRuntime && options.liveAnim2DInstances) {
                const std::uint64_t pickId = entities[i].documentEntityId != 0 ? entities[i].documentEntityId : e.id;
                const auto aIt = options.liveAnim2DInstances->find(pickId);
                if (aIt != options.liveAnim2DInstances->end() && options.liveAnim2DRuntime->IsAlive(aIt->second)) {
                    const float sx = std::max(0.01f, std::sqrt(wm.m[0] * wm.m[0] + wm.m[4] * wm.m[4]));
                    const float sy = std::max(0.01f, std::sqrt(wm.m[1] * wm.m[1] + wm.m[5] * wm.m[5]));
                    const float rotRad = std::atan2(wm.m[4], wm.m[0]);
                    std::vector<anim2d::Anim2DWorldCollider> cols2d;
                    options.liveAnim2DRuntime->CollectWorldColliders(
                        aIt->second, wm.m[3], wm.m[7], rotRad, sx, sy, cols2d);
                    for (const auto& mc : cols2d) {
                        const float r = (mc.role == anim2d::Anim2DColliderRole::Hitbox)
                            ? 0.98f
                            : ((mc.role == anim2d::Anim2DColliderRole::Hurtbox) ? 0.24f : 0.20f);
                        const float g = (mc.role == anim2d::Anim2DColliderRole::Hitbox)
                            ? 0.28f
                            : ((mc.role == anim2d::Anim2DColliderRole::Hurtbox) ? 0.94f : 0.85f);
                        const float b = (mc.role == anim2d::Anim2DColliderRole::Hitbox)
                            ? 0.32f
                            : ((mc.role == anim2d::Anim2DColliderRole::Hurtbox) ? 0.44f : 0.98f);
                        const float ax = std::cos(mc.rotationRad) * mc.halfW;
                        const float ay = std::sin(mc.rotationRad) * mc.halfW;
                        const float bx = -std::sin(mc.rotationRad) * mc.halfH;
                        const float by = std::cos(mc.rotationRad) * mc.halfH;
                        const float x0 = mc.centerX - ax - bx, y0 = mc.centerY - ay - by;
                        const float x1 = mc.centerX + ax - bx, y1 = mc.centerY + ay - by;
                        const float x2 = mc.centerX + ax + bx, y2 = mc.centerY + ay + by;
                        const float x3 = mc.centerX - ax + bx, y3 = mc.centerY - ay + by;
                        target.DrawLine3D(x0, y0, 0.04f, x1, y1, 0.04f, viewProj, r, g, b, 0.95f, false);
                        target.DrawLine3D(x1, y1, 0.04f, x2, y2, 0.04f, viewProj, r, g, b, 0.95f, false);
                        target.DrawLine3D(x2, y2, 0.04f, x3, y3, 0.04f, viewProj, r, g, b, 0.95f, false);
                        target.DrawLine3D(x3, y3, 0.04f, x0, y0, 0.04f, viewProj, r, g, b, 0.95f, false);
                    }
                }
            }

            if (draw2DColliders && e.motionScene.has_value() && options.liveMotionRuntime && options.liveMotionInstances) {
                const std::uint64_t pickId = entities[i].documentEntityId != 0 ? entities[i].documentEntityId : e.id;
                const auto hIt = options.liveMotionInstances->find(pickId);
                if (hIt != options.liveMotionInstances->end() && options.liveMotionRuntime->IsAlive(hIt->second)) {
                    const float invPpu = 1.0f / std::max(1.0f, e.motionScene->pixelsPerUnit);
                    std::vector<aero::motion::MotionWorldCollider> cols;
                    options.liveMotionRuntime->CollectWorldColliders(
                        hIt->second, invPpu, 0.0f, 0.0f, -invPpu, wm.m[3], wm.m[7], cols);
                    for (const auto& mc : cols) {
                        const float r = (mc.role == 0u) ? 0.98f : ((mc.role == 1u) ? 0.24f : 0.20f);
                        const float g = (mc.role == 0u) ? 0.28f : ((mc.role == 1u) ? 0.94f : 0.85f);
                        const float b = (mc.role == 0u) ? 0.32f : ((mc.role == 1u) ? 0.44f : 0.98f);
                        target.DrawLine3D(mc.aabbMinX, mc.aabbMinY, 0.04f, mc.aabbMaxX, mc.aabbMinY, 0.04f, viewProj, r, g, b, 0.95f, false);
                        target.DrawLine3D(mc.aabbMaxX, mc.aabbMinY, 0.04f, mc.aabbMaxX, mc.aabbMaxY, 0.04f, viewProj, r, g, b, 0.95f, false);
                        target.DrawLine3D(mc.aabbMaxX, mc.aabbMaxY, 0.04f, mc.aabbMinX, mc.aabbMaxY, 0.04f, viewProj, r, g, b, 0.95f, false);
                        target.DrawLine3D(mc.aabbMinX, mc.aabbMaxY, 0.04f, mc.aabbMinX, mc.aabbMinY, 0.04f, viewProj, r, g, b, 0.95f, false);
                    }
                }
            }

            if (options.drawColliderGizmos && e.collider3D.has_value()) {
                const auto& c = *e.collider3D;
                const float r = c.isTrigger ? 0.18f : 0.22f;
                const float g = c.isTrigger ? 0.85f : 0.94f;
                const float b = c.isTrigger ? 0.96f : 0.42f;
                if (c.shapeKind == 1) {
                    const Float4 cw4 = wm.TransformVec4(c.offset.x, c.offset.y, c.offset.z, 1.0f);
                    const FloatVec3 cw{cw4.x, cw4.y, cw4.z};
                    const float sx = std::sqrt(wm.m[0] * wm.m[0] + wm.m[4] * wm.m[4] + wm.m[8] * wm.m[8]);
                    const float sy = std::sqrt(wm.m[1] * wm.m[1] + wm.m[5] * wm.m[5] + wm.m[9] * wm.m[9]);
                    const float sz = std::sqrt(wm.m[2] * wm.m[2] + wm.m[6] * wm.m[6] + wm.m[10] * wm.m[10]);
                    const float maxScale = std::max({sx, sy, sz, 0.01f});
                    const float sphR = std::max(0.05f, std::max({c.halfExtents.x, c.halfExtents.y, c.halfExtents.z}) * maxScale);
                    FloatVec3 bx{}, by{}, bz{};
                    ExtractOrthonormalBasis(&wm, bx, by, bz);
                    DrawCircle3D(target, viewProj, cw, bx, by, sphR, 20, r, g, b, 0.90f, true);
                    DrawCircle3D(target, viewProj, cw, bx, bz, sphR, 20, r, g, b, 0.90f, true);
                    DrawCircle3D(target, viewProj, cw, by, bz, sphR, 20, r, g, b, 0.90f, true);
                } else if (c.shapeKind == 2) {
                    const Float4 cw4 = wm.TransformVec4(c.offset.x, c.offset.y, c.offset.z, 1.0f);
                    const FloatVec3 cw{cw4.x, cw4.y, cw4.z};
                    const float sx = std::max(0.01f, std::sqrt(wm.m[0] * wm.m[0] + wm.m[4] * wm.m[4] + wm.m[8] * wm.m[8]));
                    const float sy = std::max(0.01f, std::sqrt(wm.m[1] * wm.m[1] + wm.m[5] * wm.m[5] + wm.m[9] * wm.m[9]));
                    const float sz = std::max(0.01f, std::sqrt(wm.m[2] * wm.m[2] + wm.m[6] * wm.m[6] + wm.m[10] * wm.m[10]));
                    FloatVec3 bx{}, by{}, bz{};
                    ExtractOrthonormalBasis(&wm, bx, by, bz);
                    const float capR = std::max(0.05f, std::max(c.halfExtents.x * sx, c.halfExtents.z * sz));
                    const float totalHy = std::max(capR, c.halfExtents.y * sy);
                    const float halfCyl = std::max(0.0f, totalHy - capR);
                    const FloatVec3 topC{cw.x + by.x * halfCyl, cw.y + by.y * halfCyl, cw.z + by.z * halfCyl};
                    const FloatVec3 botC{cw.x - by.x * halfCyl, cw.y - by.y * halfCyl, cw.z - by.z * halfCyl};
                    DrawCircle3D(target, viewProj, topC, bx, bz, capR, 20, r, g, b, 0.90f, true);
                    DrawCircle3D(target, viewProj, botC, bx, bz, capR, 20, r, g, b, 0.90f, true);
                    const FloatVec3 dirs[4] = {bx, {-bx.x, -bx.y, -bx.z}, bz, {-bz.x, -bz.y, -bz.z}};
                    for (const auto& d : dirs) {
                        target.DrawLine3D(
                            botC.x + d.x * capR, botC.y + d.y * capR, botC.z + d.z * capR,
                            topC.x + d.x * capR, topC.y + d.y * capR, topC.z + d.z * capR,
                            viewProj, r, g, b, 0.90f, true);
                    }
                    auto drawCapArc = [&](const FloatVec3& cc, const FloatVec3& axisH, float upSign) {
                        constexpr int kArcSegs = 10;
                        for (int s = 0; s < kArcSegs; ++s) {
                            const float a0 = (3.14159265f * static_cast<float>(s)) / static_cast<float>(kArcSegs);
                            const float a1 = (3.14159265f * static_cast<float>(s + 1)) / static_cast<float>(kArcSegs);
                            const float c0 = std::cos(a0) * capR, s0 = std::sin(a0) * capR * upSign;
                            const float c1 = std::cos(a1) * capR, s1 = std::sin(a1) * capR * upSign;
                            target.DrawLine3D(
                                cc.x + axisH.x * c0 + by.x * s0, cc.y + axisH.y * c0 + by.y * s0, cc.z + axisH.z * c0 + by.z * s0,
                                cc.x + axisH.x * c1 + by.x * s1, cc.y + axisH.y * c1 + by.y * s1, cc.z + axisH.z * c1 + by.z * s1,
                                viewProj, r, g, b, 0.90f, true);
                        }
                    };
                    drawCapArc(topC, bx, 1.0f);
                    drawCapArc(topC, bz, 1.0f);
                    drawCapArc(botC, bx, -1.0f);
                    drawCapArc(botC, bz, -1.0f);
                } else {
                    DrawWireBox(target, wm, viewProj, c.offset, c.halfExtents, r, g, b, 0.90f, true);
                }
            }

            if (options.drawCameraGizmos && e.camera.has_value()) {
                const auto& camC = *e.camera;
                const float nearD = std::clamp(camC.nearPlane, 0.2f, 1.0f);
                const float farD = std::clamp(camC.farPlane, 2.0f, 6.0f);
                float nearH = 0.25f, farH = 1.5f;
                if (camC.projection == CameraProjectionKind::Orthographic2D) {
                    nearH = farH = std::clamp(camC.orthoHalfHeight * 0.25f, 0.3f, 2.5f);
                } else {
                    const float tanHalf = std::tan(std::clamp(camC.fovDegrees, 15.0f, 130.0f) * 0.5f * kDegToRad);
                    nearH = nearD * tanHalf;
                    farH = farD * tanHalf;
                }
                const float nearW = nearH * 1.5f;
                const float farW = farH * 1.5f;
                const FloatVec3 fPts[8] = {
                    {-nearW, -nearH, -nearD}, {nearW, -nearH, -nearD}, {nearW, nearH, -nearD}, {-nearW, nearH, -nearD},
                    {-farW, -farH, -farD}, {farW, -farH, -farD}, {farW, farH, -farD}, {-farW, farH, -farD}};
                Float4 wf[8];
                for (int k = 0; k < 8; ++k) wf[k] = wm.TransformVec4(fPts[k].x, fPts[k].y, fPts[k].z, 1.0f);
                static constexpr int fEdges[12][2] = {
                    {0,1},{1,2},{2,3},{3,0},
                    {4,5},{5,6},{6,7},{7,4},
                    {0,4},{1,5},{2,6},{3,7}};
                for (const auto& ed : fEdges) {
                    target.DrawLine3D(
                        wf[ed[0]].x, wf[ed[0]].y, wf[ed[0]].z,
                        wf[ed[1]].x, wf[ed[1]].y, wf[ed[1]].z,
                        viewProj, 0.72f, 0.90f, 1.0f, 0.90f, true);
                }
                // Up-arrow triangle above near top edge
                const Float4 upTip = wm.TransformVec4(0.0f, nearH * 1.55f, -nearD, 1.0f);
                target.DrawLine3D(wf[2].x, wf[2].y, wf[2].z, upTip.x, upTip.y, upTip.z, viewProj, 0.72f, 0.90f, 1.0f, 0.95f, true);
                target.DrawLine3D(wf[3].x, wf[3].y, wf[3].z, upTip.x, upTip.y, upTip.z, viewProj, 0.72f, 0.90f, 1.0f, 0.95f, true);
            }

            if (options.drawLightGizmos) {
                const Float4 origin = wm.TransformVec4(0.0f, 0.0f, 0.0f, 1.0f);
                const FloatVec3 oPos{origin.x, origin.y, origin.z};
                if (e.dirLight3D.has_value()) {
                    const Float4 fwd = wm.TransformVec4(0.0f, -0.7f, -0.7f, 0.0f);
                    const FloatVec3 d = NormalizeVec3(fwd.x, fwd.y, fwd.z, {0.0f, -0.7f, -0.7f});
                    const float cr = e.dirLight3D->color.r, cg = e.dirLight3D->color.g, cb = e.dirLight3D->color.b;
                    DrawCircle3D(target, viewProj, oPos, {1, 0, 0}, {0, 0, 1}, 0.35f, 12, cr, cg, cb, 0.95f, true);
                    for (int r = 0; r < 4; ++r) {
                        const float ang = kTwoPi * static_cast<float>(r) * 0.25f;
                        const float ox = std::cos(ang) * 0.28f;
                        const float oz = std::sin(ang) * 0.28f;
                        target.DrawLine3D(
                            oPos.x + ox, oPos.y, oPos.z + oz,
                            oPos.x + ox + d.x * 1.8f, oPos.y + d.y * 1.8f, oPos.z + oz + d.z * 1.8f,
                            viewProj, cr, cg, cb, 0.90f, true);
                    }
                }
                if (e.pointLight3D.has_value()) {
                    const float cr = e.pointLight3D->color.r, cg = e.pointLight3D->color.g, cb = e.pointLight3D->color.b;
                    const float rad = std::clamp(e.pointLight3D->range * 0.35f, 0.4f, 4.0f);
                    DrawCircle3D(target, viewProj, oPos, {1, 0, 0}, {0, 1, 0}, rad, 16, cr, cg, cb, 0.85f, true);
                    DrawCircle3D(target, viewProj, oPos, {1, 0, 0}, {0, 0, 1}, rad, 16, cr, cg, cb, 0.85f, true);
                    DrawCircle3D(target, viewProj, oPos, {0, 1, 0}, {0, 0, 1}, rad, 16, cr, cg, cb, 0.85f, true);
                }
                if (e.pointLight2D.has_value()) {
                    const float cr = e.pointLight2D->color.r, cg = e.pointLight2D->color.g, cb = e.pointLight2D->color.b;
                    const float rad = std::clamp(e.pointLight2D->radius, 0.25f, 24.0f);
                    DrawCircle3D(target, viewProj, oPos, {1, 0, 0}, {0, 1, 0}, rad, 24, cr, cg, cb, 0.90f, false);
                }
                if (e.spotLight3D.has_value()) {
                    const float cr = e.spotLight3D->color.r, cg = e.spotLight3D->color.g, cb = e.spotLight3D->color.b;
                    const Float4 dir = wm.TransformVec4(0.0f, -1.0f, 0.0f, 0.0f);
                    const FloatVec3 d = NormalizeVec3(dir.x, dir.y, dir.z, {0.0f, -1.0f, 0.0f});
                    FloatVec3 refUp = std::fabs(d.y) > 0.92f ? FloatVec3{1.0f, 0.0f, 0.0f} : FloatVec3{0.0f, 1.0f, 0.0f};
                    const FloatVec3 u = NormalizeVec3(
                        refUp.y * d.z - refUp.z * d.y,
                        refUp.z * d.x - refUp.x * d.z,
                        refUp.x * d.y - refUp.y * d.x,
                        {1.0f, 0.0f, 0.0f});
                    const FloatVec3 v = NormalizeVec3(
                        d.y * u.z - d.z * u.y,
                        d.z * u.x - d.x * u.z,
                        d.x * u.y - d.y * u.x,
                        {0.0f, 0.0f, 1.0f});
                    const float len = std::clamp(e.spotLight3D->range * 0.45f, 0.8f, 6.0f);
                    const float coneR = len * std::tan(std::clamp(e.spotLight3D->outerConeDeg, 2.0f, 80.0f) * kDegToRad);
                    const FloatVec3 baseCenter{oPos.x + d.x * len, oPos.y + d.y * len, oPos.z + d.z * len};
                    DrawCircle3D(target, viewProj, baseCenter, u, v, coneR, 16, cr, cg, cb, 0.90f, true);
                    for (int k = 0; k < 4; ++k) {
                        const float ang = kTwoPi * static_cast<float>(k) * 0.25f;
                        const float cx = baseCenter.x + (u.x * std::cos(ang) + v.x * std::sin(ang)) * coneR;
                        const float cy = baseCenter.y + (u.y * std::cos(ang) + v.y * std::sin(ang)) * coneR;
                        const float cz = baseCenter.z + (u.z * std::cos(ang) + v.z * std::sin(ang)) * coneR;
                        target.DrawLine3D(oPos.x, oPos.y, oPos.z, cx, cy, cz, viewProj, cr, cg, cb, 0.90f, true);
                    }
                }
            }
        }
    }

    // 4. Multi-Selection Outlines + World/Local Transform Gizmos + Plane/Center/2D Corner Handles
    if (options.drawSelectionOutline) {
        std::set<std::uint64_t> selectedSet;
        if (options.selectedEntityId != 0) selectedSet.insert(options.selectedEntityId);
        for (std::uint64_t sid : options.selectedEntityIds) {
            if (sid != 0) selectedSet.insert(sid);
        }
        const std::uint64_t primarySelectedId = options.selectedEntityId != 0
            ? options.selectedEntityId
            : (options.selectedEntityIds.empty() ? 0u : options.selectedEntityIds.front());

        if (!selectedSet.empty()) {
            bool drewPrimaryGizmo = false;
            std::set<std::uint64_t> outlinedDocs;
            for (std::size_t i = 0; i < entities.size(); ++i) {
                const std::uint64_t docId = entities[i].documentEntityId != 0
                    ? entities[i].documentEntityId
                    : entities[i].resolved.id;
                if (selectedSet.count(docId) == 0u) continue;
                if (options.skipLockedGizmos && entities[i].resolved.locked) continue;
                if (outlinedDocs.count(docId) > 0u) continue;
                outlinedDocs.insert(docId);

                const FloatMat4 wm = worldMatrixOf(i);
                const bool isPrimary = (docId == primarySelectedId);

                // Selection bounding box (bright amber for primary, soft gold for secondary)
                DrawWireBox(
                    target, wm, viewProj,
                    {0.0f, 0.0f, 0.0f}, {0.54f, 0.54f, 0.54f},
                    1.0f, isPrimary ? 0.72f : 0.84f, isPrimary ? 0.16f : 0.42f, 0.95f, false);

                if (!isPrimary || drewPrimaryGizmo) continue;
                drewPrimaryGizmo = true;

                const Float4 origin = wm.TransformVec4(0.0f, 0.0f, 0.0f, 1.0f);
                const FloatVec3 originPos = options.gizmoUseCustomOrigin
                    ? options.gizmoCustomOrigin
                    : FloatVec3{origin.x, origin.y, origin.z};
                const float gizmoLen = ComputeGizmoWorldLength(originPos, camera);
                const bool is2D = (camera.projection == CameraProjectionKind::Orthographic2D);

                FloatVec3 bx{}, by{}, bz{};
                ExtractOrthonormalBasis(options.gizmoLocalSpace ? &wm : nullptr, bx, by, bz);

                auto axisColor = [&](GizmoAxis ax, float& r, float& g, float& b) {
                    if (options.activeGizmoAxis == ax || options.hoveredGizmoAxis == ax) {
                        r = 1.0f; g = 0.92f; b = 0.22f;
                        return;
                    }
                    if (ax == GizmoAxis::X || ax == GizmoAxis::YZ) { r = 0.96f; g = 0.26f; b = 0.28f; }
                    else if (ax == GizmoAxis::Y || ax == GizmoAxis::XZ) { r = 0.24f; g = 0.88f; b = 0.42f; }
                    else if (ax == GizmoAxis::Z || ax == GizmoAxis::XY) { r = 0.24f; g = 0.58f; b = 0.98f; }
                    else { r = 0.92f; g = 0.94f; b = 0.98f; }
                };

                if (options.gizmoMode == TransformGizmoMode::Rotate) {
                    constexpr int kRingSegs = 20;
                    const float ringRadius = gizmoLen * 0.85f;
                    auto drawRing = [&](GizmoAxis ax, const FloatVec3& u, const FloatVec3& v) {
                        float cr = 1.0f, cg = 1.0f, cb = 1.0f;
                        axisColor(ax, cr, cg, cb);
                        DrawCircle3D(target, viewProj, originPos, u, v, ringRadius, kRingSegs, cr, cg, cb, 1.0f, false);
                    };
                    if (!is2D) {
                        drawRing(GizmoAxis::X, by, bz);
                        drawRing(GizmoAxis::Y, bx, bz);
                    }
                    drawRing(GizmoAxis::Z, bx, by);
                } else {
                    const float tipSize = gizmoLen * 0.14f;
                    auto drawAxisHandle = [&](GizmoAxis ax, const FloatVec3& dir, const FloatVec3& p1, const FloatVec3& p2) {
                        float cr = 1.0f, cg = 1.0f, cb = 1.0f;
                        axisColor(ax, cr, cg, cb);
                        const float tx = originPos.x + dir.x * gizmoLen;
                        const float ty = originPos.y + dir.y * gizmoLen;
                        const float tz = originPos.z + dir.z * gizmoLen;
                        target.DrawLine3D(originPos.x, originPos.y, originPos.z, tx, ty, tz, viewProj, cr, cg, cb, 1.0f, false);
                        if (options.gizmoMode == TransformGizmoMode::Translate) {
                            const float bLen = tipSize * 1.4f;
                            const float bx0 = tx - dir.x * bLen;
                            const float by0 = ty - dir.y * bLen;
                            const float bz0 = tz - dir.z * bLen;
                            const float w = tipSize * 0.7f;
                            target.DrawLine3D(tx, ty, tz, bx0 + p1.x * w, by0 + p1.y * w, bz0 + p1.z * w, viewProj, cr, cg, cb, 1.0f, false);
                            target.DrawLine3D(tx, ty, tz, bx0 - p1.x * w, by0 - p1.y * w, bz0 - p1.z * w, viewProj, cr, cg, cb, 1.0f, false);
                            target.DrawLine3D(tx, ty, tz, bx0 + p2.x * w, by0 + p2.y * w, bz0 + p2.z * w, viewProj, cr, cg, cb, 1.0f, false);
                            target.DrawLine3D(tx, ty, tz, bx0 - p2.x * w, by0 - p2.y * w, bz0 - p2.z * w, viewProj, cr, cg, cb, 1.0f, false);
                        } else {
                            target.DrawLine3D(tx - p1.x * tipSize, ty - p1.y * tipSize, tz - p1.z * tipSize,
                                              tx + p1.x * tipSize, ty + p1.y * tipSize, tz + p1.z * tipSize, viewProj, cr, cg, cb, 1.0f, false);
                            target.DrawLine3D(tx - p2.x * tipSize, ty - p2.y * tipSize, tz - p2.z * tipSize,
                                              tx + p2.x * tipSize, ty + p2.y * tipSize, tz + p2.z * tipSize, viewProj, cr, cg, cb, 1.0f, false);
                        }
                    };
                    drawAxisHandle(GizmoAxis::X, bx, by, bz);
                    drawAxisHandle(GizmoAxis::Y, by, bx, bz);
                    if (!is2D) {
                        drawAxisHandle(GizmoAxis::Z, bz, bx, by);
                    }

                    // Plane handles (XY, XZ, YZ)
                    const float pMin = gizmoLen * 0.24f;
                    const float pMax = gizmoLen * 0.44f;
                    auto drawPlaneHandle = [&](GizmoAxis pax, const FloatVec3& u, const FloatVec3& v) {
                        float cr = 1.0f, cg = 1.0f, cb = 1.0f;
                        axisColor(pax, cr, cg, cb);
                        auto pt = [&](float a, float b) -> FloatVec3 {
                            return {originPos.x + u.x * a + v.x * b, originPos.y + u.y * a + v.y * b, originPos.z + u.z * a + v.z * b};
                        };
                        const FloatVec3 q0 = pt(pMin, pMin);
                        const FloatVec3 q1 = pt(pMax, pMin);
                        const FloatVec3 q2 = pt(pMax, pMax);
                        const FloatVec3 q3 = pt(pMin, pMax);
                        target.DrawLine3D(q0.x, q0.y, q0.z, q1.x, q1.y, q1.z, viewProj, cr, cg, cb, 0.92f, false);
                        target.DrawLine3D(q1.x, q1.y, q1.z, q2.x, q2.y, q2.z, viewProj, cr, cg, cb, 0.92f, false);
                        target.DrawLine3D(q2.x, q2.y, q2.z, q3.x, q3.y, q3.z, viewProj, cr, cg, cb, 0.92f, false);
                        target.DrawLine3D(q3.x, q3.y, q3.z, q0.x, q0.y, q0.z, viewProj, cr, cg, cb, 0.92f, false);
                    };
                    drawPlaneHandle(GizmoAxis::XY, bx, by);
                    if (!is2D) {
                        drawPlaneHandle(GizmoAxis::XZ, bx, bz);
                        drawPlaneHandle(GizmoAxis::YZ, by, bz);
                    }

                    // Uniform Center Scale / Pivot Handle
                    float cR = 0.95f, cG = 0.95f, cB = 0.98f;
                    axisColor(GizmoAxis::Center, cR, cG, cB);
                    const float cHalf = gizmoLen * 0.09f;
                    DrawCircle3D(target, viewProj, originPos, bx, by, cHalf, 8, cR, cG, cB, 0.95f, false);
                }

                // 2D Sprite Corner Handles when editing a SpriteRenderer2D in 2D mode
                if (is2D && entities[i].resolved.sprite2D.has_value()) {
                    const auto& sp = *entities[i].resolved.sprite2D;
                    const float hw = sp.size.x * 0.5f;
                    const float hh = sp.size.y * 0.5f;
                    const float cs = gizmoLen * 0.08f;
                    const std::pair<GizmoAxis, FloatVec2> corners[4] = {
                        {GizmoAxis::CornerTL, {-hw,  hh}},
                        {GizmoAxis::CornerTR, { hw,  hh}},
                        {GizmoAxis::CornerBL, {-hw, -hh}},
                        {GizmoAxis::CornerBR, { hw, -hh}},
                    };
                    for (const auto& [cAx, localC] : corners) {
                        const Float4 wc = wm.TransformVec4(localC.x, localC.y, 0.05f, 1.0f);
                        const bool hi = (options.activeGizmoAxis == cAx || options.hoveredGizmoAxis == cAx);
                        const float cr = hi ? 1.0f : 0.95f;
                        const float cg = hi ? 0.92f : 0.95f;
                        const float cb = hi ? 0.22f : 1.0f;
                        target.DrawLine3D(wc.x - cs, wc.y - cs, wc.z, wc.x + cs, wc.y - cs, wc.z, viewProj, cr, cg, cb, 1.0f, false);
                        target.DrawLine3D(wc.x + cs, wc.y - cs, wc.z, wc.x + cs, wc.y + cs, wc.z, viewProj, cr, cg, cb, 1.0f, false);
                        target.DrawLine3D(wc.x + cs, wc.y + cs, wc.z, wc.x - cs, wc.y + cs, wc.z, viewProj, cr, cg, cb, 1.0f, false);
                        target.DrawLine3D(wc.x - cs, wc.y + cs, wc.z, wc.x - cs, wc.y - cs, wc.z, viewProj, cr, cg, cb, 1.0f, false);
                    }
                }
            }
        }
    }

    // 4b. 3D NavMesh Walkable Cell Overlay
    if (options.drawNavMeshGizmos && options.navMesh3D && !options.navMesh3D->Empty()) {
        for (const auto& cell : options.navMesh3D->Cells()) {
            const float h = cell.halfSize * 0.92f;
            const float y = cell.center.y + 0.03f;
            const float x0 = cell.center.x - h, x1 = cell.center.x + h;
            const float z0 = cell.center.z - h, z1 = cell.center.z + h;
            target.DrawLine3D(x0, y, z0, x1, y, z0, viewProj, 0.16f, 0.78f, 0.98f, 0.55f, true);
            target.DrawLine3D(x1, y, z0, x1, y, z1, viewProj, 0.16f, 0.78f, 0.98f, 0.55f, true);
            target.DrawLine3D(x1, y, z1, x0, y, z1, viewProj, 0.16f, 0.78f, 0.98f, 0.55f, true);
            target.DrawLine3D(x0, y, z1, x0, y, z0, viewProj, 0.16f, 0.78f, 0.98f, 0.55f, true);
        }
    }

    // 5. Custom Gizmo Draw List (Plugin OnSceneGui / Authoring Tools)
    if (options.customGizmos && !options.customGizmos->Empty()) {
        const FloatMat4 identityMat = FloatMat4::Identity();
        for (const GizmoDrawCommand& c : options.customGizmos->commands) {
            switch (c.kind) {
            case GizmoCommandKind::Line3D:
                target.DrawLine3D(
                    c.p0.x, c.p0.y, c.p0.z,
                    c.p1.x, c.p1.y, c.p1.z,
                    viewProj,
                    c.color.r, c.color.g, c.color.b, c.color.a,
                    c.depthTest,
                    c.pickId);
                break;
            case GizmoCommandKind::Line2D: {
                const float nx0 = c.p0.x * 2.0f - 1.0f;
                const float ny0 = 1.0f - c.p0.y * 2.0f;
                const float nx1 = c.p1.x * 2.0f - 1.0f;
                const float ny1 = 1.0f - c.p1.y * 2.0f;
                target.DrawLine3D(
                    nx0, ny0, 0.0f,
                    nx1, ny1, 0.0f,
                    identityMat,
                    c.color.r, c.color.g, c.color.b, c.color.a,
                    false,
                    c.pickId);
                break;
            }
            case GizmoCommandKind::WireBox:
                DrawWireBox(
                    target, c.transform, viewProj,
                    c.p0, c.p1,
                    c.color.r, c.color.g, c.color.b, c.color.a,
                    c.depthTest,
                    c.pickId);
                break;
            case GizmoCommandKind::WireCircle:
                DrawCircle3D(
                    target, viewProj,
                    c.p0, c.p1, c.axisV,
                    c.radius, c.segments,
                    c.color.r, c.color.g, c.color.b, c.color.a,
                    c.depthTest,
                    c.pickId);
                break;
            case GizmoCommandKind::WireSphere:
                DrawCircle3D(target, viewProj, c.p0, {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, c.radius, c.segments, c.color.r, c.color.g, c.color.b, c.color.a, c.depthTest, c.pickId);
                DrawCircle3D(target, viewProj, c.p0, {1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, c.radius, c.segments, c.color.r, c.color.g, c.color.b, c.color.a, c.depthTest, c.pickId);
                DrawCircle3D(target, viewProj, c.p0, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, c.radius, c.segments, c.color.r, c.color.g, c.color.b, c.color.a, c.depthTest, c.pickId);
                break;
            case GizmoCommandKind::HandlePoint3D: {
                const float r = std::max(0.01f, c.radius);
                DrawWireBox(
                    target, identityMat, viewProj,
                    c.p0, {r, r, r},
                    c.color.r, c.color.g, c.color.b, c.color.a,
                    c.depthTest,
                    c.pickId);
                target.DrawLine3D(c.p0.x - r * 1.4f, c.p0.y, c.p0.z, c.p0.x + r * 1.4f, c.p0.y, c.p0.z, viewProj, c.color.r, c.color.g, c.color.b, c.color.a, c.depthTest, c.pickId);
                target.DrawLine3D(c.p0.x, c.p0.y - r * 1.4f, c.p0.z, c.p0.x, c.p0.y + r * 1.4f, c.p0.z, viewProj, c.color.r, c.color.g, c.color.b, c.color.a, c.depthTest, c.pickId);
                target.DrawLine3D(c.p0.x, c.p0.y, c.p0.z - r * 1.4f, c.p0.x, c.p0.y, c.p0.z + r * 1.4f, viewProj, c.color.r, c.color.g, c.color.b, c.color.a, c.depthTest, c.pickId);
                break;
            }
            }
        }
    }

    if (options.hudOverlayRgba != nullptr && options.hudOverlayWidth > 0u && options.hudOverlayHeight > 0u) {
        const bool texValid = (hudOverlayTex_ != kInvalidRhiTexture &&
                               hudOverlayTargetGen_ == target.TargetGeneration() &&
                               target.HasTexture(hudOverlayTex_));
        const bool canReuseCached = texValid &&
                                    options.hudOverlayRevision != 0u &&
                                    options.hudOverlayRevision == hudOverlayUploadedRev_ &&
                                    options.hudOverlayWidth == hudOverlayW_ &&
                                    options.hudOverlayHeight == hudOverlayH_;
        if (!canReuseCached) {
            bool updatedInPlace = false;
            if (texValid &&
                options.hudOverlayWidth == hudOverlayW_ &&
                options.hudOverlayHeight == hudOverlayH_) {
                updatedInPlace = target.UpdateTexture2D(
                    hudOverlayTex_,
                    options.hudOverlayWidth,
                    options.hudOverlayHeight,
                    options.hudOverlayRgba);
            }
            if (!updatedInPlace) {
                if (texValid) {
                    target.DestroyTexture(hudOverlayTex_);
                }
                hudOverlayTex_ = target.UploadTexture2D(
                    options.hudOverlayWidth,
                    options.hudOverlayHeight,
                    options.hudOverlayRgba,
                    /*linearFilter=*/false,
                    /*repeatWrap=*/false);
            }
            hudOverlayTargetGen_ = target.TargetGeneration();
            hudOverlayUploadedRev_ = options.hudOverlayRevision;
            hudOverlayW_ = options.hudOverlayWidth;
            hudOverlayH_ = options.hudOverlayHeight;
        }
        if (hudOverlayTex_ != kInvalidRhiTexture) {
            const RhiVertex hudVerts[4] = {
                RhiVertex{-1.0f, -1.0f, -0.98f, 0.0f, 0.0f, 1.0f, 0.0f, 1.0f},
                RhiVertex{ 1.0f, -1.0f, -0.98f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f},
                RhiVertex{ 1.0f,  1.0f, -0.98f, 0.0f, 0.0f, 1.0f, 1.0f, 0.0f},
                RhiVertex{-1.0f,  1.0f, -0.98f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f},
            };
            const std::uint32_t hudIndices[6] = {0u, 1u, 2u, 0u, 2u, 3u};
            RhiMaterial hudMat{};
            hudMat.baseColor[0] = 1.0f;
            hudMat.baseColor[1] = 1.0f;
            hudMat.baseColor[2] = 1.0f;
            hudMat.baseColor[3] = 1.0f;
            hudMat.unlit = true;
            hudMat.alphaBlend = true;
            hudMat.doubleSided = true;
            hudMat.baseColorTex = hudOverlayTex_;
            const FloatMat4 idMat = FloatMat4::Identity();
            target.DrawIndexedTriangles(
                hudVerts, 4u, hudIndices, 6u,
                idMat, idMat, hudMat, sun,
                0.0f, 0.0f, 1.0f, 0u);
        }
    }

    target.EndFrame();
}

bool WorldRenderer::ProjectWorldToScreen(
    const FloatVec3& worldPos,
    const ViewportCamera& camera,
    std::uint32_t viewportWidth,
    std::uint32_t viewportHeight,
    float& outScreenX,
    float& outScreenY) const noexcept {
    if (viewportWidth == 0 || viewportHeight == 0) return false;
    const float aspect = static_cast<float>(viewportWidth) / static_cast<float>(viewportHeight);
    const Float4 clip = camera.ViewProjMatrix(aspect).TransformVec4(worldPos.x, worldPos.y, worldPos.z, 1.0f);
    if (clip.w <= 0.001f) return false;
    const float ndcX = clip.x / clip.w;
    const float ndcY = clip.y / clip.w;
    outScreenX = (ndcX * 0.5f + 0.5f) * static_cast<float>(viewportWidth);
    outScreenY = (0.5f - ndcY * 0.5f) * static_cast<float>(viewportHeight);
    return true;
}

float WorldRenderer::ComputeGizmoWorldLength(
    const FloatVec3& worldPos,
    const ViewportCamera& camera) noexcept {
    if (camera.projection == CameraProjectionKind::Orthographic2D) {
        return std::clamp(camera.orthoHalfHeight * 0.28f, 0.5f, 5.0f);
    }
    const float dx = camera.position.x - worldPos.x;
    const float dy = camera.position.y - worldPos.y;
    const float dz = camera.position.z - worldPos.z;
    const float dist = std::sqrt(dx * dx + dy * dy + dz * dz);
    return std::clamp(dist * 0.16f, 0.6f, 6.0f);
}

GizmoAxis WorldRenderer::HitTestTransformGizmo(
    const FloatVec3& entityWorldPos,
    const ViewportCamera& camera,
    std::uint32_t viewportWidth,
    std::uint32_t viewportHeight,
    float normX,
    float normY,
    TransformGizmoMode mode,
    float hitRadiusPx,
    const FloatMat4* localBasisMatrix,
    bool includePlaneAndCenterHandles) const noexcept {
    if (viewportWidth == 0 || viewportHeight == 0) {
        return GizmoAxis::None;
    }
    const float mx = std::clamp(normX, 0.0f, 1.0f) * static_cast<float>(viewportWidth);
    const float my = std::clamp(normY, 0.0f, 1.0f) * static_cast<float>(viewportHeight);
    const float gizmoLen = ComputeGizmoWorldLength(entityWorldPos, camera);
    const bool is2D = (camera.projection == CameraProjectionKind::Orthographic2D);

    FloatVec3 bx{}, by{}, bz{};
    ExtractOrthonormalBasis(localBasisMatrix, bx, by, bz);

    auto distPointToSeg = [](float px, float py, float ax, float ay, float bx0, float by0) noexcept -> float {
        const float vx = bx0 - ax;
        const float vy = by0 - ay;
        const float lenSq = vx * vx + vy * vy;
        if (lenSq <= 1e-5f) {
            const float dx = px - ax;
            const float dy = py - ay;
            return std::sqrt(dx * dx + dy * dy);
        }
        const float t = std::clamp(((px - ax) * vx + (py - ay) * vy) / lenSq, 0.0f, 1.0f);
        const float cx = ax + t * vx;
        const float cy = ay + t * vy;
        const float dx = px - cx;
        const float dy = py - cy;
        return std::sqrt(dx * dx + dy * dy);
    };

    GizmoAxis bestAxis = GizmoAxis::None;
    float bestDist = hitRadiusPx;

    if (mode == TransformGizmoMode::Rotate) {
        constexpr int kRingSegs = 20;
        const float ringRadius = gizmoLen * 0.85f;
        auto testRing = [&](GizmoAxis ax, const FloatVec3& u, const FloatVec3& v) {
            for (int s = 0; s < kRingSegs; ++s) {
                const float a0 = kTwoPi * static_cast<float>(s) / static_cast<float>(kRingSegs);
                const float a1 = kTwoPi * static_cast<float>(s + 1) / static_cast<float>(kRingSegs);
                const float c0 = std::cos(a0) * ringRadius, s0 = std::sin(a0) * ringRadius;
                const float c1 = std::cos(a1) * ringRadius, s1 = std::sin(a1) * ringRadius;
                const FloatVec3 p0{
                    entityWorldPos.x + u.x * c0 + v.x * s0,
                    entityWorldPos.y + u.y * c0 + v.y * s0,
                    entityWorldPos.z + u.z * c0 + v.z * s0};
                const FloatVec3 p1{
                    entityWorldPos.x + u.x * c1 + v.x * s1,
                    entityWorldPos.y + u.y * c1 + v.y * s1,
                    entityWorldPos.z + u.z * c1 + v.z * s1};
                float sx0 = 0.0f, sy0 = 0.0f, sx1 = 0.0f, sy1 = 0.0f;
                if (ProjectWorldToScreen(p0, camera, viewportWidth, viewportHeight, sx0, sy0) &&
                    ProjectWorldToScreen(p1, camera, viewportWidth, viewportHeight, sx1, sy1)) {
                    const float d = distPointToSeg(mx, my, sx0, sy0, sx1, sy1);
                    if (d <= bestDist) {
                        bestDist = d;
                        bestAxis = ax;
                    }
                }
            }
        };
        if (!is2D) {
            testRing(GizmoAxis::X, by, bz);
            testRing(GizmoAxis::Y, bx, bz);
        }
        testRing(GizmoAxis::Z, bx, by);
        return bestAxis;
    }

    float ox = 0.0f, oy = 0.0f;
    if (!ProjectWorldToScreen(entityWorldPos, camera, viewportWidth, viewportHeight, ox, oy)) {
        return GizmoAxis::None;
    }

    // 1. Center handle check (right at the origin)
    if (includePlaneAndCenterHandles) {
        const float centerDx = mx - ox;
        const float centerDy = my - oy;
        const float centerDist = std::sqrt(centerDx * centerDx + centerDy * centerDy);
        const float centerRadius = std::clamp(hitRadiusPx * 0.65f, 10.0f, 24.0f);
        if (centerDist <= centerRadius) {
            return GizmoAxis::Center;
        }
    }

    // 2. Primary X / Y / Z axis shafts (direct hits take priority over overlapping plane quads)
    auto testAxis = [&](GizmoAxis ax, const FloatVec3& dir) {
        const FloatVec3 start{
            entityWorldPos.x + dir.x * (gizmoLen * 0.14f),
            entityWorldPos.y + dir.y * (gizmoLen * 0.14f),
            entityWorldPos.z + dir.z * (gizmoLen * 0.14f)};
        const FloatVec3 tip{
            entityWorldPos.x + dir.x * gizmoLen,
            entityWorldPos.y + dir.y * gizmoLen,
            entityWorldPos.z + dir.z * gizmoLen};
        float sx = 0.0f, sy = 0.0f, tx = 0.0f, ty = 0.0f;
        if (!ProjectWorldToScreen(start, camera, viewportWidth, viewportHeight, sx, sy) ||
            !ProjectWorldToScreen(tip, camera, viewportWidth, viewportHeight, tx, ty)) {
            return;
        }
        const float d = distPointToSeg(mx, my, sx, sy, tx, ty);
        if (d <= bestDist) {
            bestDist = d;
            bestAxis = ax;
        }
    };
    testAxis(GizmoAxis::X, bx);
    testAxis(GizmoAxis::Y, by);
    if (!is2D) {
        testAxis(GizmoAxis::Z, bz);
    }
    const float directAxisThreshold = std::clamp(hitRadiusPx * 0.65f, 10.0f, 24.0f);
    if (bestAxis != GizmoAxis::None && bestDist <= directAxisThreshold) {
        return bestAxis;
    }

    // 3. Plane handles (XY, XZ, YZ) inside [0.24 .. 0.44] quad
    if (includePlaneAndCenterHandles) {
        const float pMin = gizmoLen * 0.24f;
        const float pMax = gizmoLen * 0.44f;
        auto testPlane = [&](GizmoAxis pax, const FloatVec3& u, const FloatVec3& v) -> bool {
            auto pt = [&](float a, float b) -> FloatVec3 {
                return {entityWorldPos.x + u.x * a + v.x * b,
                        entityWorldPos.y + u.y * a + v.y * b,
                        entityWorldPos.z + u.z * a + v.z * b};
            };
            float x0, y0, x1, y1, x2, y2, x3, y3;
            if (!ProjectWorldToScreen(pt(pMin, pMin), camera, viewportWidth, viewportHeight, x0, y0) ||
                !ProjectWorldToScreen(pt(pMax, pMin), camera, viewportWidth, viewportHeight, x1, y1) ||
                !ProjectWorldToScreen(pt(pMax, pMax), camera, viewportWidth, viewportHeight, x2, y2) ||
                !ProjectWorldToScreen(pt(pMin, pMax), camera, viewportWidth, viewportHeight, x3, y3)) {
                return false;
            }
            const float area2 = std::fabs((x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0));
            if (area2 < 8.0f) return false;
            if (PointInQuad2D(mx, my, x0, y0, x1, y1, x2, y2, x3, y3)) {
                bestAxis = pax;
                return true;
            }
            return false;
        };
        if (testPlane(GizmoAxis::XY, bx, by)) return bestAxis;
        if (!is2D) {
            if (testPlane(GizmoAxis::XZ, bx, bz)) return bestAxis;
            if (testPlane(GizmoAxis::YZ, by, bz)) return bestAxis;
        }
    }

    return bestAxis;
}

GizmoAxis WorldRenderer::HitTestSpriteCornerHandles(
    const FloatMat4& entityWorldMatrix,
    const FloatVec2& spriteSize,
    const ViewportCamera& camera,
    std::uint32_t viewportWidth,
    std::uint32_t viewportHeight,
    float normX,
    float normY,
    float hitRadiusPx) const noexcept {
    if (viewportWidth == 0 || viewportHeight == 0) return GizmoAxis::None;
    const float mx = std::clamp(normX, 0.0f, 1.0f) * static_cast<float>(viewportWidth);
    const float my = std::clamp(normY, 0.0f, 1.0f) * static_cast<float>(viewportHeight);
    const float hw = spriteSize.x * 0.5f;
    const float hh = spriteSize.y * 0.5f;

    const std::pair<GizmoAxis, FloatVec2> corners[4] = {
        {GizmoAxis::CornerTL, {-hw,  hh}},
        {GizmoAxis::CornerTR, { hw,  hh}},
        {GizmoAxis::CornerBL, {-hw, -hh}},
        {GizmoAxis::CornerBR, { hw, -hh}},
    };
    GizmoAxis best = GizmoAxis::None;
    float bestDist = hitRadiusPx;
    for (const auto& [ax, localPos] : corners) {
        const Float4 wp = entityWorldMatrix.TransformVec4(localPos.x, localPos.y, 0.0f, 1.0f);
        float sx = 0.0f, sy = 0.0f;
        if (ProjectWorldToScreen({wp.x, wp.y, wp.z}, camera, viewportWidth, viewportHeight, sx, sy)) {
            const float dx = mx - sx;
            const float dy = my - sy;
            const float dist = std::sqrt(dx * dx + dy * dy);
            if (dist <= bestDist) {
                bestDist = dist;
                best = ax;
            }
        }
    }
    return best;
}

OrientationCubeFace WorldRenderer::HitTestOrientationCube(
    const ViewportCamera& camera,
    std::uint32_t viewportWidth,
    std::uint32_t viewportHeight,
    float normX,
    float normY,
    float widgetSizePx,
    float marginPx) const noexcept {
    if (viewportWidth == 0 || viewportHeight == 0 || widgetSizePx <= 4.0f) {
        return OrientationCubeFace::None;
    }
    const float mx = std::clamp(normX, 0.0f, 1.0f) * static_cast<float>(viewportWidth);
    const float my = std::clamp(normY, 0.0f, 1.0f) * static_cast<float>(viewportHeight);

    const float left = static_cast<float>(viewportWidth) - marginPx - widgetSizePx;
    const float top = marginPx;
    if (mx < left || mx > left + widgetSizePx || my < top || my > top + widgetSizePx) {
        return OrientationCubeFace::None;
    }

    const float cx = left + widgetSizePx * 0.5f;
    const float cy = top + widgetSizePx * 0.5f;
    const float halfScale = widgetSizePx * 0.34f;
    const FloatMat4 view = camera.ViewMatrix();

    auto rotView = [&](const FloatVec3& v) noexcept -> FloatVec3 {
        return {
            view.m[0] * v.x + view.m[1] * v.y + view.m[2] * v.z,
            view.m[4] * v.x + view.m[5] * v.y + view.m[6] * v.z,
            view.m[8] * v.x + view.m[9] * v.y + view.m[10] * v.z};
    };

    struct CubeFaceSpec {
        OrientationCubeFace face;
        FloatVec3 normal;
        FloatVec3 u;
        FloatVec3 v;
    };
    static constexpr CubeFaceSpec kFaces[6] = {
        {OrientationCubeFace::PosX, { 1, 0, 0}, {0, 0, -1}, {0, 1, 0}},
        {OrientationCubeFace::NegX, {-1, 0, 0}, {0, 0,  1}, {0, 1, 0}},
        {OrientationCubeFace::PosY, { 0, 1, 0}, {1, 0,  0}, {0, 0,-1}},
        {OrientationCubeFace::NegY, { 0,-1, 0}, {1, 0,  0}, {0, 0, 1}},
        {OrientationCubeFace::PosZ, { 0, 0, 1}, {1, 0,  0}, {0, 1, 0}},
        {OrientationCubeFace::NegZ, { 0, 0,-1}, {-1,0,  0}, {0, 1, 0}},
    };

    OrientationCubeFace bestFace = OrientationCubeFace::None;
    float bestDepth = -1e9f;

    for (const auto& f : kFaces) {
        const FloatVec3 vn = rotView(f.normal);
        if (vn.z <= 0.05f) continue; // Back-facing in camera view space

        auto projectCorner = [&](float su, float sv, float& sx, float& sy) noexcept {
            const FloatVec3 p{
                f.normal.x + f.u.x * su + f.v.x * sv,
                f.normal.y + f.u.y * su + f.v.y * sv,
                f.normal.z + f.u.z * su + f.v.z * sv};
            const FloatVec3 vp = rotView(p);
            sx = cx + vp.x * halfScale;
            sy = cy - vp.y * halfScale;
        };

        float x0, y0, x1, y1, x2, y2, x3, y3;
        projectCorner(-1.0f, -1.0f, x0, y0);
        projectCorner( 1.0f, -1.0f, x1, y1);
        projectCorner( 1.0f,  1.0f, x2, y2);
        projectCorner(-1.0f,  1.0f, x3, y3);

        if (PointInQuad2D(mx, my, x0, y0, x1, y1, x2, y2, x3, y3) && vn.z > bestDepth) {
            bestDepth = vn.z;
            bestFace = f.face;
        }
    }

    if (bestFace != OrientationCubeFace::None) {
        return bestFace;
    }

    // Fallback: if click is in widget corner slightly outside projected cube face, pick closest visible face center
    float bestDist = widgetSizePx * 0.55f;
    for (const auto& f : kFaces) {
        const FloatVec3 vn = rotView(f.normal);
        if (vn.z <= 0.05f) continue;
        const float fx = cx + vn.x * halfScale;
        const float fy = cy - vn.y * halfScale;
        const float d = std::sqrt((mx - fx) * (mx - fx) + (my - fy) * (my - fy));
        if (d < bestDist) {
            bestDist = d;
            bestFace = f.face;
        }
    }
    return bestFace;
}

} // namespace aero_engine
