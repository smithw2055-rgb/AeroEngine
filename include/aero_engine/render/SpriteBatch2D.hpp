#pragma once

#include "aero_engine/rhi/LightRhi.hpp"
#include "aero_engine/world/SceneDocument.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace aero_engine {

struct PointLight2DInstance {
    FloatVec3 worldPos{0.0f, 0.0f, 1.0f};
    FloatColor color{1.0f, 0.95f, 0.85f, 1.0f};
    float intensity = 1.5f;
    float radius = 6.0f;
};

struct SpriteQuad2DDesc {
    FloatMat4 worldTransform = FloatMat4::Identity();
    FloatVec2 size{1.0f, 1.0f};
    FloatVec2 pivot{0.5f, 0.5f};
    FloatVec4 uvRect{0.0f, 0.0f, 1.0f, 1.0f}; // u0, v0, u1, v1
    FloatVec4 nineSliceBorders{0.0f, 0.0f, 0.0f, 0.0f}; // left, top, right, bottom (world units)
    FloatColor color{1.0f, 1.0f, 1.0f, 1.0f};
    FloatColor maskTint{0.0f, 0.0f, 0.0f, 0.0f};
    float emissiveIntensity = 1.0f;
    RhiTextureHandle texture = kInvalidRhiTexture;
    RhiTextureHandle normalTexture = kInvalidRhiTexture;
    RhiTextureHandle emissiveTexture = kInvalidRhiTexture;
    bool packedSpriteMaps = false;
    int sortingOrder = 0;
    bool ySort = false;
    bool flipX = false;
    bool flipY = false;
    bool pixelSnap = false;
    float pixelSnapPpu = 32.0f;
    bool lit2D = true;
    RhiBlendMode blendMode = RhiBlendMode::Alpha;
    std::uint64_t pickId = 0u;
};

// High-throughput 64-bit sorted dynamic 2D quad batcher (merges contiguous atlas/material quads into 1 DrawCall)
class SpriteBatch2D {
public:
    void Begin(const std::vector<PointLight2DInstance>* lights2D = nullptr) noexcept;

    void SubmitQuad(const SpriteQuad2DDesc& desc);
    void SubmitTriangle2D(
        const FloatMat4& worldMat,
        const FloatVec2& p0,
        const FloatVec2& p1,
        const FloatVec2& p2,
        const FloatColor& color,
        int sortingOrder,
        bool ySort = false,
        std::uint64_t pickId = 0u);
    void SubmitPolygon2D(
        const FloatMat4& worldMat,
        const FloatVec2* localPts,
        std::size_t ptCount,
        const FloatColor& color,
        int sortingOrder,
        bool ySort = false,
        std::uint64_t pickId = 0u);

    // Flushes sorted batches into target; returns total draw calls issued
    std::uint32_t Flush(
        LightRhiTarget& target,
        const FloatMat4& viewProj,
        const RhiDirectionalLight& fallbackSun,
        const FloatVec3& cameraPos);

    [[nodiscard]] std::size_t QueuedQuadCount() const noexcept { return items_.size(); }
    [[nodiscard]] std::uint32_t LastBatchDrawCalls() const noexcept { return lastDrawCalls_; }
    [[nodiscard]] std::size_t LastSubmittedVertices() const noexcept { return lastVertexCount_; }

private:
    struct QueuedQuad {
        std::uint64_t sortKey = 0u;
        RhiTextureHandle texture = kInvalidRhiTexture;
        RhiTextureHandle normalTexture = kInvalidRhiTexture;
        RhiTextureHandle emissiveTexture = kInvalidRhiTexture;
        FloatColor maskTint{0.0f, 0.0f, 0.0f, 0.0f};
        float emissiveIntensity = 1.0f;
        bool packedSpriteMaps = false;
        std::uint64_t pickId = 0u;
        FloatColor modulatedColor{1.0f, 1.0f, 1.0f, 1.0f};
        bool alphaBlend = true;
        RhiBlendMode blendMode = RhiBlendMode::Alpha;
        bool isSingleTri = false;
        RhiVertex verts[4]{};
    };

    void EmitSingleQuad(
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
        RhiBlendMode blendMode,
        std::uint64_t pickId,
        float emissiveIntensity = 1.0f);

    std::vector<PointLight2DInstance> activeLights_;
    std::vector<QueuedQuad> items_;
    std::vector<RhiVertex> batchVertices_;
    std::vector<std::uint32_t> batchIndices_;
    std::uint32_t lastDrawCalls_ = 0u;
    std::size_t lastVertexCount_ = 0u;
};

} // namespace aero_engine
