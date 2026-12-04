#pragma once

#include "aero_engine/assets/TextureLoader.hpp"
#include "aero_engine/rhi/LightRhi.hpp"

#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

namespace aero_engine {

struct GltfTextureImage {
    std::string name;
    std::string uri;
    TextureImageData image{};
};

struct GltfTextureRef {
    int sourceImageIndex = -1;
    int samplerIndex = -1;
};

struct MeshData {
    std::string name;
    std::vector<RhiVertex> vertices;
    std::vector<std::uint32_t> indices;
    std::vector<RhiSkinInfluence> skinWeights; // Non-empty when mesh has glTF JOINTS_0 + WEIGHTS_0
    std::vector<Float4> tangents;              // Smooth MikkTSpace-style tangent + bitangent sign (w)
    RhiMaterial defaultMaterial{};
    int baseColorTextureIndex = -1;
    int normalTextureIndex = -1;
    int metallicRoughnessTextureIndex = -1;
    int emissiveTextureIndex = -1;
    float boundsMin[3] = {-0.5f, -0.5f, -0.5f};
    float boundsMax[3] = {0.5f, 0.5f, 0.5f};

    [[nodiscard]] bool IsSkinned() const noexcept {
        return !skinWeights.empty() && skinWeights.size() == vertices.size();
    }
    void RecomputeBounds() noexcept;
    void ComputeTangents() noexcept;
};

struct GltfNodeData {
    std::string name;
    int meshIndex = -1;
    int skinIndex = -1;
    int parentIndex = -1;
    float translation[3] = {0.0f, 0.0f, 0.0f};
    float rotationQuat[4] = {0.0f, 0.0f, 0.0f, 1.0f};
    float scale[3] = {1.0f, 1.0f, 1.0f};
    bool hasLocalMatrix = false;
    FloatMat4 localMatrix = FloatMat4::Identity();

    [[nodiscard]] FloatMat4 LocalTransformMatrix() const noexcept;
};

struct GltfSkinData {
    std::string name;
    int skeletonRootNode = -1;
    std::vector<int> jointNodeIndices;
    std::vector<FloatMat4> inverseBindMatrices;
};

enum class GltfAnimTargetPath : std::uint8_t {
    Translation = 0,
    Rotation = 1,
    Scale = 2,
};

enum class GltfAnimInterpolation : std::uint8_t {
    Linear = 0,
    Step = 1,
    CubicSpline = 2,
};

struct GltfAnimSampler {
    GltfAnimInterpolation interpolation = GltfAnimInterpolation::Linear;
    std::vector<float> inputTimes;
    std::vector<Float4> outputValues; // VEC3 stored in xyz, QUAT in xyzw; CubicSpline stores [inTan, val, outTan] per key
};

struct GltfAnimChannel {
    int samplerIndex = -1;
    int targetNodeIndex = -1;
    GltfAnimTargetPath path = GltfAnimTargetPath::Translation;
};

struct GltfAnimationClip {
    std::string name;
    float duration = 0.0f;
    std::vector<GltfAnimSampler> samplers;
    std::vector<GltfAnimChannel> channels;
};

struct GltfSceneAsset {
    std::vector<MeshData> meshes;
    std::vector<GltfNodeData> nodes;
    std::vector<GltfTextureImage> images;
    std::vector<GltfTextureRef> textures;
    std::vector<GltfSkinData> skins;
    std::vector<GltfAnimationClip> animations;

    [[nodiscard]] bool Empty() const noexcept { return meshes.empty(); }
    [[nodiscard]] FloatMat4 ComputeNodeWorldMatrix(std::size_t nodeIndex) const noexcept;
    [[nodiscard]] static FloatMat4 ComputePoseNodeWorldMatrix(
        const std::vector<GltfNodeData>& poseNodes,
        std::size_t nodeIndex) noexcept;
    [[nodiscard]] const GltfTextureImage* ResolveTextureImage(int textureIndex) const noexcept;

    [[nodiscard]] int FindAnimationClipIndex(std::string_view clipName) const noexcept;
    [[nodiscard]] int FindNodeIndexByName(std::string_view nodeName) const noexcept;

    void EvaluateAnimationPose(
        int clipIndex,
        float timeSec,
        bool loop,
        std::vector<GltfNodeData>& outAnimatedNodes) const;

    static void BlendAnimationPoses(
        const std::vector<GltfNodeData>& poseA,
        const std::vector<GltfNodeData>& poseB,
        float alpha,
        std::vector<GltfNodeData>& outBlendedNodes);

    void ComputeSkinMatrixPalette(
        int skinIndex,
        const std::vector<GltfNodeData>& poseNodes,
        std::vector<FloatMat4>& outJointMatrices) const;
};

class GltfLoader {
public:
    [[nodiscard]] static bool LoadFromFile(
        const std::filesystem::path& path,
        GltfSceneAsset& outAsset,
        std::string* outError = nullptr);

    [[nodiscard]] static bool LoadFromMemory(
        const std::uint8_t* bytes,
        std::size_t size,
        const std::filesystem::path& baseDir,
        GltfSceneAsset& outAsset,
        std::string* outError = nullptr);

    // Built-in zero-allocation procedural primitives
    [[nodiscard]] static MeshData MakeCubeMesh(float extent = 1.0f);
    [[nodiscard]] static MeshData MakeSphereMesh(float radius = 0.5f, int rings = 12, int sectors = 20);
    [[nodiscard]] static MeshData MakePlaneMesh(float size = 10.0f);
    [[nodiscard]] static MeshData MakeSpriteQuadMesh(float width = 1.0f, float height = 1.0f);
};

} // namespace aero_engine
