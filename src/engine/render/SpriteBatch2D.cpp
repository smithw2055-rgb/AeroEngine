#include "aero_engine/render/SpriteBatch2D.hpp"

#include <algorithm>
#include <cmath>

namespace aero_engine {

namespace {

[[nodiscard]] std::uint64_t MakeSpriteSortKey(
    int sortingOrder,
    float worldY,
    bool ySort,
    RhiTextureHandle tex,
    std::uint64_t pickId) noexcept {
    // Bias sortingOrder [-32768, 32767] -> [0, 65535]
    const auto orderBits = static_cast<std::uint64_t>(
        std::clamp(sortingOrder + 32768, 0, 65535));
    // Higher Y draws first (behind lower Y) in top-down/2.5D Y-sort!
    std::uint64_t yBits = 32768u;
    if (ySort && std::isfinite(worldY)) {
        const int quant = std::clamp(static_cast<int>(std::lround(-worldY * 64.0f)) + 32768, 0, 65535);
        yBits = static_cast<std::uint64_t>(quant);
    }
    const auto texBits = static_cast<std::uint64_t>(tex & 0xFFFFu);
    const auto pickBits = static_cast<std::uint64_t>(pickId & 0xFFFFu);
    return (orderBits << 48u) | (yBits << 32u) | (texBits << 16u) | pickBits;
}

} // namespace

void SpriteBatch2D::Begin(const std::vector<PointLight2DInstance>* lights2D) noexcept {
    items_.clear();
    activeLights_.clear();
    if (lights2D && !lights2D->empty()) {
        activeLights_ = *lights2D;
    }
    lastDrawCalls_ = 0u;
    lastVertexCount_ = 0u;
}

void SpriteBatch2D::EmitSingleQuad(
    const FloatMat4& worldMat,
    float x0, float y0, float x1, float y1,
    float u0, float v0, float u1, float v1,
    const FloatColor& baseColor,
    const FloatColor& maskTint,
    RhiTextureHandle tex,
    RhiTextureHandle normalTex,
    RhiTextureHandle emissiveTex,
    bool packedSpriteMaps,
    int sortingOrder,
    float sortRefY,
    bool ySort,
    bool lit2D,
    std::uint64_t pickId) {
    Float4 wp0 = worldMat.TransformVec4(x0, y0, 0.0f, 1.0f);
    Float4 wp1 = worldMat.TransformVec4(x1, y0, 0.0f, 1.0f);
    Float4 wp2 = worldMat.TransformVec4(x1, y1, 0.0f, 1.0f);
    Float4 wp3 = worldMat.TransformVec4(x0, y1, 0.0f, 1.0f);

    FloatColor finalColor = baseColor;
    if (lit2D && !activeLights_.empty()) {
        const float cx = 0.25f * (wp0.x + wp1.x + wp2.x + wp3.x);
        const float cy = 0.25f * (wp0.y + wp1.y + wp2.y + wp3.y);
        const float cz = 0.25f * (wp0.z + wp1.z + wp2.z + wp3.z);

        // Ambient 2D base + additive normal-mapped point lights (flat sprite normal = +Z)
        float lr = 0.42f;
        float lg = 0.44f;
        float lb = 0.50f;
        for (const auto& pl : activeLights_) {
            const float dx = pl.worldPos.x - cx;
            const float dy = pl.worldPos.y - cy;
            const float dz = pl.worldPos.z - cz;
            const float dist2D = std::sqrt(dx * dx + dy * dy);
            const float rad = std::max(0.05f, pl.radius);
            if (dist2D >= rad) continue;
            const float dist3D = std::max(0.05f, std::sqrt(dx * dx + dy * dy + dz * dz));
            const float ndotl = std::max(0.15f, std::fabs(dz) / dist3D);
            const float t = 1.0f - (dist2D / rad);
            const float atten = t * t * pl.intensity * ndotl;
            lr += pl.color.r * atten;
            lg += pl.color.g * atten;
            lb += pl.color.b * atten;
        }
        finalColor.r = std::clamp(baseColor.r * lr, 0.0f, 2.0f);
        finalColor.g = std::clamp(baseColor.g * lg, 0.0f, 2.0f);
        finalColor.b = std::clamp(baseColor.b * lb, 0.0f, 2.0f);
    }

    QueuedQuad q{};
    q.sortKey = MakeSpriteSortKey(sortingOrder, sortRefY, ySort, tex, pickId);
    q.texture = tex;
    q.normalTexture = normalTex;
    q.emissiveTexture = emissiveTex;
    q.maskTint = maskTint;
    q.packedSpriteMaps = packedSpriteMaps;
    q.pickId = pickId;
    q.modulatedColor = finalColor;
    q.alphaBlend = (tex != kInvalidRhiTexture) || (finalColor.a < 0.999f);

    q.verts[0] = RhiVertex{wp0.x, wp0.y, wp0.z, 0.0f, 0.0f, 1.0f, u0, v1, finalColor.r, finalColor.g, finalColor.b, finalColor.a};
    q.verts[1] = RhiVertex{wp1.x, wp1.y, wp1.z, 0.0f, 0.0f, 1.0f, u1, v1, finalColor.r, finalColor.g, finalColor.b, finalColor.a};
    q.verts[2] = RhiVertex{wp2.x, wp2.y, wp2.z, 0.0f, 0.0f, 1.0f, u1, v0, finalColor.r, finalColor.g, finalColor.b, finalColor.a};
    q.verts[3] = RhiVertex{wp3.x, wp3.y, wp3.z, 0.0f, 0.0f, 1.0f, u0, v0, finalColor.r, finalColor.g, finalColor.b, finalColor.a};
    items_.push_back(q);
}

void SpriteBatch2D::SubmitQuad(const SpriteQuad2DDesc& desc) {
    const float w = std::max(0.001f, desc.size.x);
    const float h = std::max(0.001f, desc.size.y);
    float x0 = -desc.pivot.x * w;
    float y0 = -desc.pivot.y * h;
    float x1 = x0 + w;
    float y1 = y0 + h;

    FloatMat4 wm = desc.worldTransform;
    if (desc.pixelSnap) {
        wm.m[3] = std::round(wm.m[3] * 32.0f) / 32.0f;
        wm.m[7] = std::round(wm.m[7] * 32.0f) / 32.0f;
    }
    const Float4 originW = wm.TransformVec4(0.0f, 0.0f, 0.0f, 1.0f);

    float u0 = desc.flipX ? desc.uvRect.z : desc.uvRect.x;
    float u1 = desc.flipX ? desc.uvRect.x : desc.uvRect.z;
    float v0 = desc.flipY ? desc.uvRect.w : desc.uvRect.y;
    float v1 = desc.flipY ? desc.uvRect.y : desc.uvRect.w;

    const float bL = std::max(0.0f, desc.nineSliceBorders.x);
    const float bT = std::max(0.0f, desc.nineSliceBorders.y);
    const float bR = std::max(0.0f, desc.nineSliceBorders.z);
    const float bB = std::max(0.0f, desc.nineSliceBorders.w);

    if ((bL + bR > 1e-4f || bT + bB > 1e-4f) && w > (bL + bR + 1e-3f) && h > (bT + bB + 1e-3f)) {
        // 9-Slice Sprite Expansion (3x3 grid preserving corner border proportions)
        const float xs[4] = {x0, x0 + bL, x1 - bR, x1};
        const float ys[4] = {y0, y0 + bB, y1 - bT, y1};
        const float uSpan = u1 - u0;
        const float vSpan = v1 - v0;
        const float uFracL = std::clamp(bL / w, 0.0f, 0.45f);
        const float uFracR = std::clamp(bR / w, 0.0f, 0.45f);
        const float vFracT = std::clamp(bT / h, 0.0f, 0.45f);
        const float vFracB = std::clamp(bB / h, 0.0f, 0.45f);
        const float us[4] = {u0, u0 + uSpan * uFracL, u1 - uSpan * uFracR, u1};
        const float vs[4] = {v0, v0 + vSpan * vFracT, v1 - vSpan * vFracB, v1};

        for (int ry = 0; ry < 3; ++ry) {
            for (int rx = 0; rx < 3; ++rx) {
                if (xs[rx + 1] - xs[rx] <= 1e-5f || ys[ry + 1] - ys[ry] <= 1e-5f) continue;
                EmitSingleQuad(
                    wm,
                    xs[rx], ys[ry], xs[rx + 1], ys[ry + 1],
                    us[rx], vs[2 - ry], us[rx + 1], vs[3 - ry],
                    desc.color, desc.maskTint, desc.texture, desc.normalTexture, desc.emissiveTexture,
                    desc.packedSpriteMaps, desc.sortingOrder, originW.y,
                    desc.ySort, desc.lit2D, desc.pickId);
            }
        }
        return;
    }

    EmitSingleQuad(
        wm, x0, y0, x1, y1, u0, v0, u1, v1,
        desc.color, desc.maskTint, desc.texture, desc.normalTexture, desc.emissiveTexture,
        desc.packedSpriteMaps, desc.sortingOrder, originW.y,
        desc.ySort, desc.lit2D, desc.pickId);
}

std::uint32_t SpriteBatch2D::Flush(
    LightRhiTarget& target,
    const FloatMat4& viewProj,
    const RhiDirectionalLight& fallbackSun,
    const FloatVec3& cameraPos) {
    lastDrawCalls_ = 0u;
    lastVertexCount_ = 0u;
    if (items_.empty()) return 0u;

    std::stable_sort(items_.begin(), items_.end(), [](const QueuedQuad& a, const QueuedQuad& b) {
        return a.sortKey < b.sortKey;
    });

    const FloatMat4 identity = FloatMat4::Identity();
    std::size_t i = 0u;
    while (i < items_.size()) {
        const QueuedQuad& head = items_[i];
        std::size_t j = i + 1u;
        while (j < items_.size()) {
            const QueuedQuad& next = items_[j];
            if (next.texture != head.texture ||
                next.normalTexture != head.normalTexture ||
                next.emissiveTexture != head.emissiveTexture ||
                next.packedSpriteMaps != head.packedSpriteMaps ||
                next.alphaBlend != head.alphaBlend ||
                next.pickId != head.pickId ||
                std::fabs(next.maskTint.r - head.maskTint.r) > 1e-3f ||
                std::fabs(next.maskTint.g - head.maskTint.g) > 1e-3f ||
                std::fabs(next.maskTint.b - head.maskTint.b) > 1e-3f ||
                std::fabs(next.maskTint.a - head.maskTint.a) > 1e-3f) {
                break;
            }
            ++j;
        }

        const std::size_t quadCount = j - i;
        batchVertices_.resize(quadCount * 4u);
        batchIndices_.resize(quadCount * 6u);
        for (std::size_t q = 0u; q < quadCount; ++q) {
            const QueuedQuad& src = items_[i + q];
            const auto baseV = static_cast<std::uint32_t>(q * 4u);
            batchVertices_[baseV + 0u] = src.verts[0];
            batchVertices_[baseV + 1u] = src.verts[1];
            batchVertices_[baseV + 2u] = src.verts[2];
            batchVertices_[baseV + 3u] = src.verts[3];

            const std::size_t baseI = q * 6u;
            batchIndices_[baseI + 0u] = baseV + 0u;
            batchIndices_[baseI + 1u] = baseV + 1u;
            batchIndices_[baseI + 2u] = baseV + 2u;
            batchIndices_[baseI + 3u] = baseV + 0u;
            batchIndices_[baseI + 4u] = baseV + 2u;
            batchIndices_[baseI + 5u] = baseV + 3u;
        }

        RhiMaterial mat{};
        mat.baseColor[0] = 1.0f;
        mat.baseColor[1] = 1.0f;
        mat.baseColor[2] = 1.0f;
        mat.baseColor[3] = 1.0f;
        mat.baseColorTex = head.texture;
        mat.normalTex = head.normalTexture;
        mat.emissiveTex = head.emissiveTexture;
        mat.packedSpriteMaps = head.packedSpriteMaps;
        mat.maskTint[0] = head.maskTint.r;
        mat.maskTint[1] = head.maskTint.g;
        mat.maskTint[2] = head.maskTint.b;
        mat.maskTint[3] = head.maskTint.a;
        mat.unlit = true;
        mat.doubleSided = true;
        mat.alphaBlend = head.alphaBlend;

        target.DrawIndexedTriangles(
            batchVertices_.data(),
            batchVertices_.size(),
            batchIndices_.data(),
            batchIndices_.size(),
            identity,
            viewProj,
            mat,
            fallbackSun,
            cameraPos.x,
            cameraPos.y,
            cameraPos.z,
            head.pickId);

        ++lastDrawCalls_;
        lastVertexCount_ += batchVertices_.size();
        i = j;
    }

    items_.clear();
    return lastDrawCalls_;
}

} // namespace aero_engine
