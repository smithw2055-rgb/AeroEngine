#include "aero_engine/assets/GltfLoader.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>

namespace aero_engine {

void MeshData::RecomputeBounds() noexcept {
    if (vertices.empty()) {
        boundsMin[0] = boundsMin[1] = boundsMin[2] = -0.5f;
        boundsMax[0] = boundsMax[1] = boundsMax[2] = 0.5f;
        return;
    }
    boundsMin[0] = boundsMax[0] = vertices[0].px;
    boundsMin[1] = boundsMax[1] = vertices[0].py;
    boundsMin[2] = boundsMax[2] = vertices[0].pz;
    for (const auto& v : vertices) {
        boundsMin[0] = std::min(boundsMin[0], v.px);
        boundsMin[1] = std::min(boundsMin[1], v.py);
        boundsMin[2] = std::min(boundsMin[2], v.pz);
        boundsMax[0] = std::max(boundsMax[0], v.px);
        boundsMax[1] = std::max(boundsMax[1], v.py);
        boundsMax[2] = std::max(boundsMax[2], v.pz);
    }
}

void MeshData::ComputeTangents() noexcept {
    tangents.assign(vertices.size(), Float4{1.0f, 0.0f, 0.0f, 1.0f});
    if (vertices.empty() || indices.size() < 3u) return;

    std::vector<float> tan1(vertices.size() * 3u, 0.0f);
    std::vector<float> tan2(vertices.size() * 3u, 0.0f);

    for (std::size_t t = 0u; t + 2u < indices.size(); t += 3u) {
        const std::uint32_t i0 = indices[t];
        const std::uint32_t i1 = indices[t + 1u];
        const std::uint32_t i2 = indices[t + 2u];
        if (i0 >= vertices.size() || i1 >= vertices.size() || i2 >= vertices.size()) continue;

        const RhiVertex& v0 = vertices[i0];
        const RhiVertex& v1 = vertices[i1];
        const RhiVertex& v2 = vertices[i2];

        const float dx1 = v1.px - v0.px, dy1 = v1.py - v0.py, dz1 = v1.pz - v0.pz;
        const float dx2 = v2.px - v0.px, dy2 = v2.py - v0.py, dz2 = v2.pz - v0.pz;
        const float du1 = v1.u - v0.u, dv1 = v1.v - v0.v;
        const float du2 = v2.u - v0.u, dv2 = v2.v - v0.v;

        const float det = du1 * dv2 - du2 * dv1;
        if (std::fabs(det) < 1e-8f) continue;
        const float r = 1.0f / det;

        const float sx = (dv2 * dx1 - dv1 * dx2) * r;
        const float sy = (dv2 * dy1 - dv1 * dy2) * r;
        const float sz = (dv2 * dz1 - dv1 * dz2) * r;

        const float tx = (du1 * dx2 - du2 * dx1) * r;
        const float ty = (du1 * dy2 - du2 * dy1) * r;
        const float tz = (du1 * dz2 - du2 * dz1) * r;

        const std::uint32_t tri[3] = {i0, i1, i2};
        for (std::uint32_t vi : tri) {
            tan1[vi * 3u + 0u] += sx; tan1[vi * 3u + 1u] += sy; tan1[vi * 3u + 2u] += sz;
            tan2[vi * 3u + 0u] += tx; tan2[vi * 3u + 1u] += ty; tan2[vi * 3u + 2u] += tz;
        }
    }

    for (std::size_t i = 0u; i < vertices.size(); ++i) {
        const RhiVertex& v = vertices[i];
        const float nx = v.nx, ny = v.ny, nz = v.nz;
        const float tx = tan1[i * 3u + 0u], ty = tan1[i * 3u + 1u], tz = tan1[i * 3u + 2u];
        // Gram-Schmidt orthogonalize: T' = normalize(T - N * dot(N, T))
        const float ndt = nx * tx + ny * ty + nz * tz;
        float ox = tx - nx * ndt;
        float oy = ty - ny * ndt;
        float oz = tz - nz * ndt;
        const float olen = std::sqrt(ox * ox + oy * oy + oz * oz);
        if (olen > 1e-6f) {
            ox /= olen; oy /= olen; oz /= olen;
            const float cx = ny * tz - nz * ty;
            const float cy = nz * tx - nx * tz;
            const float cz = nx * ty - ny * tx;
            const float bx = tan2[i * 3u + 0u], by = tan2[i * 3u + 1u], bz = tan2[i * 3u + 2u];
            const float w = ((cx * bx + cy * by + cz * bz) < 0.0f) ? -1.0f : 1.0f;
            tangents[i] = Float4{ox, oy, oz, w};
        } else {
            // Fallback orthogonal basis when UVs are degenerate
            if (std::fabs(ny) < 0.99f) {
                const float lx = nz, ly = 0.0f, lz = -nx;
                const float ll = std::sqrt(lx * lx + lz * lz);
                tangents[i] = (ll > 1e-6f) ? Float4{lx / ll, ly, lz / ll, 1.0f} : Float4{1.0f, 0.0f, 0.0f, 1.0f};
            } else {
                tangents[i] = Float4{1.0f, 0.0f, 0.0f, 1.0f};
            }
        }
    }
}

FloatMat4 GltfNodeData::LocalTransformMatrix() const noexcept {
    if (hasLocalMatrix) {
        return localMatrix;
    }
    return FloatMat4::Trs(
        translation[0], translation[1], translation[2],
        rotationQuat[0], rotationQuat[1], rotationQuat[2], rotationQuat[3],
        scale[0], scale[1], scale[2]);
}

FloatMat4 GltfSceneAsset::ComputeNodeWorldMatrix(std::size_t nodeIndex) const noexcept {
    return ComputePoseNodeWorldMatrix(nodes, nodeIndex);
}

FloatMat4 GltfSceneAsset::ComputePoseNodeWorldMatrix(
    const std::vector<GltfNodeData>& poseNodes,
    std::size_t nodeIndex) noexcept {
    if (nodeIndex >= poseNodes.size()) {
        return FloatMat4::Identity();
    }
    FloatMat4 mat = poseNodes[nodeIndex].LocalTransformMatrix();
    int parent = poseNodes[nodeIndex].parentIndex;
    int guard = 0;
    while (parent >= 0 && static_cast<std::size_t>(parent) < poseNodes.size() && guard++ < 128) {
        mat = poseNodes[static_cast<std::size_t>(parent)].LocalTransformMatrix().Multiply(mat);
        parent = poseNodes[static_cast<std::size_t>(parent)].parentIndex;
    }
    return mat;
}

namespace {

void SlerpQuat4(const float a[4], const float bIn[4], float t, float outQ[4]) noexcept {
    float bx = bIn[0], by = bIn[1], bz = bIn[2], bw = bIn[3];
    float cosHalfTheta = a[0] * bx + a[1] * by + a[2] * bz + a[3] * bw;
    if (cosHalfTheta < 0.0f) {
        bx = -bx; by = -by; bz = -bz; bw = -bw;
        cosHalfTheta = -cosHalfTheta;
    }
    if (cosHalfTheta > 0.9995f) {
        outQ[0] = a[0] + (bx - a[0]) * t;
        outQ[1] = a[1] + (by - a[1]) * t;
        outQ[2] = a[2] + (bz - a[2]) * t;
        outQ[3] = a[3] + (bw - a[3]) * t;
    } else {
        const float halfTheta = std::acos(std::clamp(cosHalfTheta, -1.0f, 1.0f));
        const float sinHalf = std::sqrt(std::max(1.0f - cosHalfTheta * cosHalfTheta, 1e-8f));
        const float ra = std::sin((1.0f - t) * halfTheta) / sinHalf;
        const float rb = std::sin(t * halfTheta) / sinHalf;
        outQ[0] = a[0] * ra + bx * rb;
        outQ[1] = a[1] * ra + by * rb;
        outQ[2] = a[2] * ra + bz * rb;
        outQ[3] = a[3] * ra + bw * rb;
    }
    const float qLen = std::sqrt(outQ[0] * outQ[0] + outQ[1] * outQ[1] + outQ[2] * outQ[2] + outQ[3] * outQ[3]);
    if (qLen > 1e-6f) {
        outQ[0] /= qLen; outQ[1] /= qLen; outQ[2] /= qLen; outQ[3] /= qLen;
    } else {
        outQ[0] = outQ[1] = outQ[2] = 0.0f; outQ[3] = 1.0f;
    }
}

Float4 SampleAnimSampler(const GltfAnimSampler& s, float t, bool isQuat) noexcept {
    if (s.inputTimes.empty() || s.outputValues.empty()) {
        return isQuat ? Float4{0.0f, 0.0f, 0.0f, 1.0f} : Float4{0.0f, 0.0f, 0.0f, 0.0f};
    }
    const std::size_t keyCount = s.inputTimes.size();
    const bool cubic = (s.interpolation == GltfAnimInterpolation::CubicSpline) &&
                       (s.outputValues.size() >= keyCount * 3u);
    auto getVal = [&](std::size_t k) -> Float4 {
        if (cubic) return s.outputValues[k * 3u + 1u];
        return s.outputValues[std::min(k, s.outputValues.size() - 1u)];
    };

    if (keyCount == 1u || t <= s.inputTimes.front()) {
        Float4 v = getVal(0u);
        if (isQuat) {
            float q[4] = {v.x, v.y, v.z, v.w};
            SlerpQuat4(q, q, 0.0f, q);
            return Float4{q[0], q[1], q[2], q[3]};
        }
        return v;
    }
    if (t >= s.inputTimes.back()) {
        Float4 v = getVal(keyCount - 1u);
        if (isQuat) {
            float q[4] = {v.x, v.y, v.z, v.w};
            SlerpQuat4(q, q, 0.0f, q);
            return Float4{q[0], q[1], q[2], q[3]};
        }
        return v;
    }

    auto upper = std::upper_bound(s.inputTimes.begin(), s.inputTimes.end(), t);
    std::size_t k1 = static_cast<std::size_t>(std::distance(s.inputTimes.begin(), upper));
    if (k1 == 0u) k1 = 1u;
    if (k1 >= keyCount) k1 = keyCount - 1u;
    const std::size_t k0 = k1 - 1u;

    const float t0 = s.inputTimes[k0];
    const float t1 = s.inputTimes[k1];
    const float dt = std::max(t1 - t0, 1e-6f);
    const float u = std::clamp((t - t0) / dt, 0.0f, 1.0f);

    if (s.interpolation == GltfAnimInterpolation::Step) {
        return getVal(k0);
    }

    if (cubic) {
        const Float4 p0 = s.outputValues[k0 * 3u + 1u];
        const Float4 m0 = s.outputValues[k0 * 3u + 2u];
        const Float4 m1 = s.outputValues[k1 * 3u + 0u];
        const Float4 p1 = s.outputValues[k1 * 3u + 1u];
        const float u2 = u * u;
        const float u3 = u2 * u;
        const float h00 = 2.0f * u3 - 3.0f * u2 + 1.0f;
        const float h10 = u3 - 2.0f * u2 + u;
        const float h01 = -2.0f * u3 + 3.0f * u2;
        const float h11 = u3 - u2;
        Float4 res{
            h00 * p0.x + h10 * dt * m0.x + h01 * p1.x + h11 * dt * m1.x,
            h00 * p0.y + h10 * dt * m0.y + h01 * p1.y + h11 * dt * m1.y,
            h00 * p0.z + h10 * dt * m0.z + h01 * p1.z + h11 * dt * m1.z,
            h00 * p0.w + h10 * dt * m0.w + h01 * p1.w + h11 * dt * m1.w};
        if (isQuat) {
            const float qLen = std::sqrt(res.x * res.x + res.y * res.y + res.z * res.z + res.w * res.w);
            if (qLen > 1e-6f) { res.x /= qLen; res.y /= qLen; res.z /= qLen; res.w /= qLen; }
            else { res = Float4{0.0f, 0.0f, 0.0f, 1.0f}; }
        }
        return res;
    }

    const Float4 v0 = getVal(k0);
    const Float4 v1 = getVal(k1);
    if (isQuat) {
        const float qa[4] = {v0.x, v0.y, v0.z, v0.w};
        const float qb[4] = {v1.x, v1.y, v1.z, v1.w};
        float qr[4];
        SlerpQuat4(qa, qb, u, qr);
        return Float4{qr[0], qr[1], qr[2], qr[3]};
    }
    return Float4{
        v0.x + (v1.x - v0.x) * u,
        v0.y + (v1.y - v0.y) * u,
        v0.z + (v1.z - v0.z) * u,
        v0.w + (v1.w - v0.w) * u};
}

} // namespace

int GltfSceneAsset::FindAnimationClipIndex(std::string_view clipName) const noexcept {
    if (animations.empty()) return -1;
    if (clipName.empty()) return 0;
    for (std::size_t i = 0u; i < animations.size(); ++i) {
        if (animations[i].name == clipName) return static_cast<int>(i);
    }
    return -1;
}

int GltfSceneAsset::FindNodeIndexByName(std::string_view nodeName) const noexcept {
    if (nodeName.empty()) return -1;
    for (std::size_t i = 0u; i < nodes.size(); ++i) {
        if (nodes[i].name == nodeName) return static_cast<int>(i);
    }
    return -1;
}

void GltfSceneAsset::EvaluateAnimationPose(
    int clipIndex,
    float timeSec,
    bool loop,
    std::vector<GltfNodeData>& outAnimatedNodes) const {
    outAnimatedNodes = nodes;
    if (clipIndex < 0 || static_cast<std::size_t>(clipIndex) >= animations.size()) {
        return;
    }
    const GltfAnimationClip& clip = animations[static_cast<std::size_t>(clipIndex)];
    float evalTime = std::max(0.0f, timeSec);
    if (clip.duration > 1e-5f) {
        if (loop) {
            evalTime = std::fmod(evalTime, clip.duration);
            if (evalTime < 0.0f) evalTime += clip.duration;
        } else {
            evalTime = std::min(evalTime, clip.duration);
        }
    }

    for (const auto& ch : clip.channels) {
        if (ch.samplerIndex < 0 || static_cast<std::size_t>(ch.samplerIndex) >= clip.samplers.size()) continue;
        if (ch.targetNodeIndex < 0 || static_cast<std::size_t>(ch.targetNodeIndex) >= outAnimatedNodes.size()) continue;

        GltfNodeData& nd = outAnimatedNodes[static_cast<std::size_t>(ch.targetNodeIndex)];
        nd.hasLocalMatrix = false;
        const GltfAnimSampler& samp = clip.samplers[static_cast<std::size_t>(ch.samplerIndex)];
        const bool isRot = (ch.path == GltfAnimTargetPath::Rotation);
        const Float4 val = SampleAnimSampler(samp, evalTime, isRot);
        if (ch.path == GltfAnimTargetPath::Translation) {
            nd.translation[0] = val.x; nd.translation[1] = val.y; nd.translation[2] = val.z;
        } else if (ch.path == GltfAnimTargetPath::Rotation) {
            nd.rotationQuat[0] = val.x; nd.rotationQuat[1] = val.y; nd.rotationQuat[2] = val.z; nd.rotationQuat[3] = val.w;
        } else if (ch.path == GltfAnimTargetPath::Scale) {
            nd.scale[0] = val.x; nd.scale[1] = val.y; nd.scale[2] = val.z;
        }
    }
}

void GltfSceneAsset::BlendAnimationPoses(
    const std::vector<GltfNodeData>& poseA,
    const std::vector<GltfNodeData>& poseB,
    float alpha,
    std::vector<GltfNodeData>& outBlendedNodes) {
    const float t = std::clamp(alpha, 0.0f, 1.0f);
    if (poseA.size() != poseB.size()) {
        outBlendedNodes = (t >= 0.5f) ? poseB : poseA;
        return;
    }
    outBlendedNodes = poseA;
    for (std::size_t i = 0u; i < poseA.size(); ++i) {
        GltfNodeData& dst = outBlendedNodes[i];
        const GltfNodeData& a = poseA[i];
        const GltfNodeData& b = poseB[i];
        if (!a.hasLocalMatrix || !b.hasLocalMatrix) {
            dst.hasLocalMatrix = false;
            for (int k = 0; k < 3; ++k) {
                dst.translation[k] = a.translation[k] + (b.translation[k] - a.translation[k]) * t;
                dst.scale[k] = a.scale[k] + (b.scale[k] - a.scale[k]) * t;
            }
            SlerpQuat4(a.rotationQuat, b.rotationQuat, t, dst.rotationQuat);
        }
    }
}

void GltfSceneAsset::ComputeSkinMatrixPalette(
    int skinIndex,
    const std::vector<GltfNodeData>& poseNodes,
    std::vector<FloatMat4>& outJointMatrices) const {
    outJointMatrices.clear();
    if (skinIndex < 0 || static_cast<std::size_t>(skinIndex) >= skins.size()) {
        return;
    }
    const GltfSkinData& skin = skins[static_cast<std::size_t>(skinIndex)];
    const std::size_t jCount = std::min(skin.jointNodeIndices.size(), kMaxRhiSkinJoints);
    outJointMatrices.resize(jCount, FloatMat4::Identity());
    for (std::size_t j = 0u; j < jCount; ++j) {
        const int nodeIdx = skin.jointNodeIndices[j];
        const FloatMat4 jointGlobal = (nodeIdx >= 0 && static_cast<std::size_t>(nodeIdx) < poseNodes.size())
            ? ComputePoseNodeWorldMatrix(poseNodes, static_cast<std::size_t>(nodeIdx))
            : FloatMat4::Identity();
        const FloatMat4 ibm = (j < skin.inverseBindMatrices.size())
            ? skin.inverseBindMatrices[j]
            : FloatMat4::Identity();
        outJointMatrices[j] = jointGlobal.Multiply(ibm);
    }
}

const GltfTextureImage* GltfSceneAsset::ResolveTextureImage(int textureIndex) const noexcept {
    if (textureIndex < 0 || static_cast<std::size_t>(textureIndex) >= textures.size()) {
        return nullptr;
    }
    const int imgIdx = textures[static_cast<std::size_t>(textureIndex)].sourceImageIndex;
    if (imgIdx < 0 || static_cast<std::size_t>(imgIdx) >= images.size()) {
        return nullptr;
    }
    return &images[static_cast<std::size_t>(imgIdx)];
}

namespace {

enum class JsonKind : std::uint8_t { Null, Bool, Number, String, Array, Object };

struct JsonVal {
    JsonKind kind = JsonKind::Null;
    bool boolVal = false;
    double numVal = 0.0;
    std::string strVal;
    std::vector<JsonVal> arrVal;
    std::vector<std::pair<std::string, JsonVal>> objVal;

    [[nodiscard]] const JsonVal* Find(std::string_view key) const noexcept {
        if (kind != JsonKind::Object) return nullptr;
        for (const auto& kv : objVal) {
            if (kv.first == key) return &kv.second;
        }
        return nullptr;
    }

    [[nodiscard]] int AsInt(int fallback = -1) const noexcept {
        return kind == JsonKind::Number ? static_cast<int>(numVal) : fallback;
    }

    [[nodiscard]] std::int64_t AsInt64(std::int64_t fallback = -1) const noexcept {
        if (kind != JsonKind::Number || !std::isfinite(numVal)) return fallback;
        if (numVal < -9223372036854775808.0 || numVal >= 9223372036854775808.0) return fallback;
        return static_cast<std::int64_t>(numVal);
    }

    [[nodiscard]] float AsFloat(float fallback = 0.0f) const noexcept {
        return kind == JsonKind::Number ? static_cast<float>(numVal) : fallback;
    }
};

class MiniJsonParser {
public:
    explicit MiniJsonParser(std::string_view src) : src_(src) {}

    bool Parse(JsonVal& out) {
        SkipWs();
        if (!ParseValue(out)) return false;
        SkipWs();
        return pos_ == src_.size();
    }

private:
    void SkipWs() noexcept {
        while (pos_ < src_.size()) {
            const char c = src_[pos_];
            if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
                ++pos_;
            } else {
                break;
            }
        }
    }

    bool ParseStringRaw(std::string& out) {
        if (pos_ >= src_.size() || src_[pos_] != '"') return false;
        ++pos_;
        out.clear();
        while (pos_ < src_.size()) {
            const char c = src_[pos_++];
            if (c == '"') return true;
            if (c == '\\') {
                if (pos_ >= src_.size()) return false;
                const char esc = src_[pos_++];
                switch (esc) {
                    case '"': out.push_back('"'); break;
                    case '\\': out.push_back('\\'); break;
                    case '/': out.push_back('/'); break;
                    case 'b': out.push_back('\b'); break;
                    case 'f': out.push_back('\f'); break;
                    case 'n': out.push_back('\n'); break;
                    case 'r': out.push_back('\r'); break;
                    case 't': out.push_back('\t'); break;
                    case 'u':
                        if (pos_ + 4 > src_.size()) return false;
                        pos_ += 4;
                        out.push_back('?');
                        break;
                    default: out.push_back(esc); break;
                }
            } else {
                out.push_back(c);
            }
        }
        return false;
    }

    bool ParseValue(JsonVal& out) {
        SkipWs();
        if (pos_ >= src_.size()) return false;
        const char c = src_[pos_];
        if (c == '"') {
            out.kind = JsonKind::String;
            return ParseStringRaw(out.strVal);
        }
        if (c == '{') {
            out.kind = JsonKind::Object;
            ++pos_;
            SkipWs();
            if (pos_ < src_.size() && src_[pos_] == '}') {
                ++pos_;
                return true;
            }
            while (pos_ < src_.size()) {
                std::string key;
                SkipWs();
                if (!ParseStringRaw(key)) return false;
                SkipWs();
                if (pos_ >= src_.size() || src_[pos_] != ':') return false;
                ++pos_;
                JsonVal val;
                if (!ParseValue(val)) return false;
                out.objVal.emplace_back(std::move(key), std::move(val));
                SkipWs();
                if (pos_ < src_.size() && src_[pos_] == ',') {
                    ++pos_;
                    continue;
                }
                if (pos_ < src_.size() && src_[pos_] == '}') {
                    ++pos_;
                    return true;
                }
                return false;
            }
            return false;
        }
        if (c == '[') {
            out.kind = JsonKind::Array;
            ++pos_;
            SkipWs();
            if (pos_ < src_.size() && src_[pos_] == ']') {
                ++pos_;
                return true;
            }
            while (pos_ < src_.size()) {
                JsonVal item;
                if (!ParseValue(item)) return false;
                out.arrVal.push_back(std::move(item));
                SkipWs();
                if (pos_ < src_.size() && src_[pos_] == ',') {
                    ++pos_;
                    continue;
                }
                if (pos_ < src_.size() && src_[pos_] == ']') {
                    ++pos_;
                    return true;
                }
                return false;
            }
            return false;
        }
        if (src_.substr(pos_, 4) == "true") {
            out.kind = JsonKind::Bool;
            out.boolVal = true;
            pos_ += 4;
            return true;
        }
        if (src_.substr(pos_, 5) == "false") {
            out.kind = JsonKind::Bool;
            out.boolVal = false;
            pos_ += 5;
            return true;
        }
        if (src_.substr(pos_, 4) == "null") {
            out.kind = JsonKind::Null;
            pos_ += 4;
            return true;
        }
        if (c == '-' || (c >= '0' && c <= '9')) {
            const char* begin = src_.data() + pos_;
            char* endPtr = nullptr;
            const double num = std::strtod(begin, &endPtr);
            if (endPtr == begin) return false;
            pos_ += static_cast<std::size_t>(endPtr - begin);
            out.kind = JsonKind::Number;
            out.numVal = num;
            return true;
        }
        return false;
    }

    std::string_view src_;
    std::size_t pos_ = 0;
};

struct ParsedGltfMaterial {
    RhiMaterial rhiMat{};
    int baseColorTexIdx = -1;
    int normalTexIdx = -1;
    int metallicRoughnessTexIdx = -1;
    int emissiveTexIdx = -1;
};

[[nodiscard]] bool ReadFileBytes(const std::filesystem::path& path, std::vector<std::uint8_t>& out) {
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in.is_open()) return false;
    const auto sz = in.tellg();
    if (sz < 0) return false;
    out.resize(static_cast<std::size_t>(sz));
    in.seekg(0, std::ios::beg);
    if (!out.empty()) {
        in.read(reinterpret_cast<char*>(out.data()), sz);
    }
    return in.good() || in.eof();
}

} // namespace

bool GltfLoader::LoadFromFile(
    const std::filesystem::path& path,
    GltfSceneAsset& outAsset,
    std::string* outError) {
    std::vector<std::uint8_t> bytes;
    if (!ReadFileBytes(path, bytes)) {
        if (outError) *outError = "Failed to open glTF file: " + path.string();
        return false;
    }
    if (!LoadFromMemory(bytes.data(), bytes.size(), path.parent_path(), outAsset, outError)) {
        return false;
    }

    // Honour optional <file>.glb.import / <file>.gltf.import sidecar `scale=<float>`
    const std::filesystem::path importPath(path.string() + ".import");
    std::vector<std::uint8_t> impBytes;
    if (ReadFileBytes(importPath, impBytes) && !impBytes.empty()) {
        std::string_view sv(reinterpret_cast<const char*>(impBytes.data()), impBytes.size());
        float importScale = 1.0f;
        std::size_t pos = 0u;
        while (pos <= sv.size()) {
            const std::size_t nl = sv.find('\n', pos);
            std::string_view line = (nl == std::string_view::npos) ? sv.substr(pos) : sv.substr(pos, nl - pos);
            pos = (nl == std::string_view::npos) ? sv.size() + 1u : nl + 1u;
            while (!line.empty() && (line.front() == ' ' || line.front() == '\t' || line.front() == '\r')) line.remove_prefix(1u);
            while (!line.empty() && (line.back() == ' ' || line.back() == '\t' || line.back() == '\r')) line.remove_suffix(1u);
            if (line.empty() || line.front() == '#') continue;
            const std::size_t eq = line.find('=');
            if (eq == std::string_view::npos) continue;
            std::string_view k = line.substr(0u, eq);
            std::string_view v = line.substr(eq + 1u);
            while (!k.empty() && (k.back() == ' ' || k.back() == '\t')) k.remove_suffix(1u);
            while (!v.empty() && (v.front() == ' ' || v.front() == '\t' || v.front() == '"')) v.remove_prefix(1u);
            while (!v.empty() && (v.back() == ' ' || v.back() == '\t' || v.back() == '"')) v.remove_suffix(1u);
            if (k == "scale" && !v.empty()) {
                const std::string numStr(v);
                char* endp = nullptr;
                const float parsed = std::strtof(numStr.c_str(), &endp);
                if (endp != numStr.c_str() && std::isfinite(parsed) && parsed > 1e-5f) {
                    importScale = parsed;
                }
            }
        }
        if (std::fabs(importScale - 1.0f) > 1e-5f) {
            for (auto& m : outAsset.meshes) {
                for (auto& vert : m.vertices) {
                    vert.px *= importScale;
                    vert.py *= importScale;
                    vert.pz *= importScale;
                }
                m.RecomputeBounds();
            }
            for (auto& nd : outAsset.nodes) {
                nd.translation[0] *= importScale;
                nd.translation[1] *= importScale;
                nd.translation[2] *= importScale;
                if (nd.hasLocalMatrix) {
                    nd.localMatrix.m[3] *= importScale;
                    nd.localMatrix.m[7] *= importScale;
                    nd.localMatrix.m[11] *= importScale;
                }
            }
            for (auto& sk : outAsset.skins) {
                for (auto& ibm : sk.inverseBindMatrices) {
                    ibm.m[3] *= importScale;
                    ibm.m[7] *= importScale;
                    ibm.m[11] *= importScale;
                }
            }
            for (auto& clip : outAsset.animations) {
                std::vector<bool> scaledSampler(clip.samplers.size(), false);
                for (const auto& ch : clip.channels) {
                    if (ch.path == GltfAnimTargetPath::Translation &&
                        ch.samplerIndex >= 0 &&
                        static_cast<std::size_t>(ch.samplerIndex) < clip.samplers.size() &&
                        !scaledSampler[static_cast<std::size_t>(ch.samplerIndex)]) {
                        scaledSampler[static_cast<std::size_t>(ch.samplerIndex)] = true;
                        for (auto& ov : clip.samplers[static_cast<std::size_t>(ch.samplerIndex)].outputValues) {
                            ov.x *= importScale;
                            ov.y *= importScale;
                            ov.z *= importScale;
                        }
                    }
                }
            }
        }
    }
    return true;
}

bool GltfLoader::LoadFromMemory(
    const std::uint8_t* bytes,
    std::size_t size,
    const std::filesystem::path& baseDir,
    GltfSceneAsset& outAsset,
    std::string* outError) {
    outAsset = GltfSceneAsset{};
    if (!bytes || size < 4u) {
        if (outError) *outError = "glTF buffer is empty";
        return false;
    }

    std::string_view jsonText;
    std::vector<std::uint8_t> glbBinChunk;

    std::uint32_t magic = 0;
    std::memcpy(&magic, bytes, 4u);
    if (magic == 0x46546C67u) {
        if (size < 20u) {
            if (outError) *outError = "Truncated GLB header";
            return false;
        }
        std::uint32_t version = 0;
        std::memcpy(&version, bytes + 4u, 4u);
        if (version != 2u) {
            if (outError) *outError = "Unsupported GLB version (expected 2)";
            return false;
        }
        std::size_t offset = 12u;
        while (offset + 8u <= size) {
            std::uint32_t chunkLen = 0, chunkType = 0;
            std::memcpy(&chunkLen, bytes + offset, 4u);
            std::memcpy(&chunkType, bytes + offset + 4u, 4u);
            offset += 8u;
            if (offset + chunkLen > size) {
                if (outError) *outError = "Truncated GLB chunk";
                return false;
            }
            if (chunkType == 0x4E4F534Au) {
                jsonText = std::string_view(reinterpret_cast<const char*>(bytes + offset), chunkLen);
            } else if (chunkType == 0x004E4942u) {
                glbBinChunk.assign(bytes + offset, bytes + offset + chunkLen);
            }
            offset += chunkLen;
        }
    } else {
        jsonText = std::string_view(reinterpret_cast<const char*>(bytes), size);
    }

    JsonVal root;
    MiniJsonParser parser(jsonText);
    if (!parser.Parse(root) || root.kind != JsonKind::Object) {
        if (outError) *outError = "Invalid glTF 2.0 JSON structure";
        return false;
    }

    // Resolve buffers
    std::vector<std::vector<std::uint8_t>> buffers;
    if (const JsonVal* bufsNode = root.Find("buffers"); bufsNode && bufsNode->kind == JsonKind::Array) {
        buffers.resize(bufsNode->arrVal.size());
        for (std::size_t i = 0; i < bufsNode->arrVal.size(); ++i) {
            const JsonVal& b = bufsNode->arrVal[i];
            if (const JsonVal* uriNode = b.Find("uri"); uriNode && uriNode->kind == JsonKind::String) {
                const std::string_view uri = uriNode->strVal;
                const std::size_t commaPos = uri.find(";base64,");
                if (uri.substr(0, 5) == "data:" && commaPos != std::string_view::npos) {
                    buffers[i] = TextureLoader::DecodeBase64(uri.substr(commaPos + 8u));
                } else {
                    if (!ReadFileBytes(baseDir / std::string(uri), buffers[i])) {
                        if (outError) *outError = "Failed to read external glTF buffer: " + std::string(uri);
                        return false;
                    }
                }
            } else if (i == 0 && !glbBinChunk.empty()) {
                buffers[0] = std::move(glbBinChunk);
            }
        }
    }

    const JsonVal* viewsNode = root.Find("bufferViews");
    const JsonVal* accsNode = root.Find("accessors");

    // Parse images (embedded data URI, bufferView, or external relative file)
    if (const JsonVal* imgsNode = root.Find("images"); imgsNode && imgsNode->kind == JsonKind::Array) {
        outAsset.images.resize(imgsNode->arrVal.size());
        for (std::size_t i = 0; i < imgsNode->arrVal.size(); ++i) {
            const JsonVal& im = imgsNode->arrVal[i];
            GltfTextureImage texImg{};
            if (const JsonVal* nm = im.Find("name"); nm && nm->kind == JsonKind::String) {
                texImg.name = nm->strVal;
            }
            if (const JsonVal* uriNode = im.Find("uri"); uriNode && uriNode->kind == JsonKind::String) {
                texImg.uri = uriNode->strVal;
                const std::string_view uriSv = texImg.uri;
                if (uriSv.substr(0, 5) == "data:") {
                    (void)TextureLoader::LoadFromDataUri(uriSv, texImg.image, nullptr);
                } else if (!uriSv.empty()) {
                    const std::filesystem::path imgPath = baseDir.empty()
                        ? std::filesystem::path(texImg.uri)
                        : (baseDir / texImg.uri);
                    (void)TextureLoader::LoadFromFile(imgPath, texImg.image, nullptr);
                }
            } else if (const JsonVal* bvNode = im.Find("bufferView"); bvNode && viewsNode && viewsNode->kind == JsonKind::Array) {
                const int bvIdx = bvNode->AsInt(-1);
                if (bvIdx >= 0 && static_cast<std::size_t>(bvIdx) < viewsNode->arrVal.size()) {
                    const JsonVal& bv = viewsNode->arrVal[static_cast<std::size_t>(bvIdx)];
                    const int bufIdx = bv.Find("buffer") ? bv.Find("buffer")->AsInt(-1) : -1;
                    const std::size_t byteOffset = static_cast<std::size_t>(bv.Find("byteOffset") ? bv.Find("byteOffset")->AsInt(0) : 0);
                    const std::size_t byteLength = static_cast<std::size_t>(bv.Find("byteLength") ? bv.Find("byteLength")->AsInt(0) : 0);
                    if (bufIdx >= 0 && static_cast<std::size_t>(bufIdx) < buffers.size()) {
                        const auto& buf = buffers[static_cast<std::size_t>(bufIdx)];
                        if (byteLength > 0u && byteOffset + byteLength <= buf.size()) {
                            (void)TextureLoader::LoadFromMemory(buf.data() + byteOffset, byteLength, texImg.image, nullptr);
                        }
                    }
                }
            }
            outAsset.images[i] = std::move(texImg);
        }
    }

    // Parse textures
    if (const JsonVal* texsNode = root.Find("textures"); texsNode && texsNode->kind == JsonKind::Array) {
        outAsset.textures.resize(texsNode->arrVal.size());
        for (std::size_t i = 0; i < texsNode->arrVal.size(); ++i) {
            const JsonVal& tx = texsNode->arrVal[i];
            GltfTextureRef ref{};
            if (const JsonVal* src = tx.Find("source")) ref.sourceImageIndex = src->AsInt(-1);
            if (const JsonVal* smp = tx.Find("sampler")) ref.samplerIndex = smp->AsInt(-1);
            outAsset.textures[i] = ref;
        }
    }

    // Parse materials
    std::vector<ParsedGltfMaterial> materials;
    if (const JsonVal* matsNode = root.Find("materials"); matsNode && matsNode->kind == JsonKind::Array) {
        materials.resize(matsNode->arrVal.size());
        for (std::size_t i = 0; i < matsNode->arrVal.size(); ++i) {
            const JsonVal& m = matsNode->arrVal[i];
            ParsedGltfMaterial pm{};
            if (const JsonVal* pbr = m.Find("pbrMetallicRoughness"); pbr && pbr->kind == JsonKind::Object) {
                if (const JsonVal* bcf = pbr->Find("baseColorFactor"); bcf && bcf->kind == JsonKind::Array && bcf->arrVal.size() >= 4u) {
                    for (int k = 0; k < 4; ++k) pm.rhiMat.baseColor[k] = bcf->arrVal[static_cast<std::size_t>(k)].AsFloat(1.0f);
                }
                if (const JsonVal* mf = pbr->Find("metallicFactor")) pm.rhiMat.metallic = mf->AsFloat(0.1f);
                if (const JsonVal* rf = pbr->Find("roughnessFactor")) pm.rhiMat.roughness = rf->AsFloat(0.6f);
                if (const JsonVal* bct = pbr->Find("baseColorTexture"); bct && bct->kind == JsonKind::Object) {
                    if (const JsonVal* idx = bct->Find("index")) pm.baseColorTexIdx = idx->AsInt(-1);
                }
                if (const JsonVal* mrt = pbr->Find("metallicRoughnessTexture"); mrt && mrt->kind == JsonKind::Object) {
                    if (const JsonVal* idx = mrt->Find("index")) pm.metallicRoughnessTexIdx = idx->AsInt(-1);
                }
            }
            if (const JsonVal* nt = m.Find("normalTexture"); nt && nt->kind == JsonKind::Object) {
                if (const JsonVal* idx = nt->Find("index")) pm.normalTexIdx = idx->AsInt(-1);
            }
            if (const JsonVal* et = m.Find("emissiveTexture"); et && et->kind == JsonKind::Object) {
                if (const JsonVal* idx = et->Find("index")) pm.emissiveTexIdx = idx->AsInt(-1);
            }
            if (const JsonVal* ef = m.Find("emissiveFactor"); ef && ef->kind == JsonKind::Array && ef->arrVal.size() >= 3u) {
                for (int k = 0; k < 3; ++k) pm.rhiMat.emissiveColor[k] = ef->arrVal[static_cast<std::size_t>(k)].AsFloat(0.0f);
            }
            if (const JsonVal* am = m.Find("alphaMode"); am && am->kind == JsonKind::String) {
                if (am->strVal == "BLEND") pm.rhiMat.alphaBlend = true;
            }
            if (const JsonVal* ds = m.Find("doubleSided"); ds && ds->kind == JsonKind::Bool) {
                pm.rhiMat.doubleSided = ds->boolVal;
            }
            materials[i] = std::move(pm);
        }
    }

    auto getAccessorSpan = [&](int accIdx, const std::uint8_t*& outPtr, std::size_t& outStride, std::size_t& outCount, int& outCompType, int* outNumComps = nullptr) -> bool {
        if (!viewsNode || !accsNode || accIdx < 0 || static_cast<std::size_t>(accIdx) >= accsNode->arrVal.size()) {
            return false;
        }
        const JsonVal& acc = accsNode->arrVal[static_cast<std::size_t>(accIdx)];
        const int viewIdx = acc.Find("bufferView") ? acc.Find("bufferView")->AsInt(-1) : -1;
        if (viewIdx < 0 || static_cast<std::size_t>(viewIdx) >= viewsNode->arrVal.size()) return false;
        const JsonVal& view = viewsNode->arrVal[static_cast<std::size_t>(viewIdx)];
        const int bufIdx = view.Find("buffer") ? view.Find("buffer")->AsInt(-1) : -1;
        if (bufIdx < 0 || static_cast<std::size_t>(bufIdx) >= buffers.size()) return false;

        const std::int64_t rawViewOffset = view.Find("byteOffset") ? view.Find("byteOffset")->AsInt64(0) : 0;
        const std::int64_t rawAccOffset = acc.Find("byteOffset") ? acc.Find("byteOffset")->AsInt64(0) : 0;
        const std::int64_t rawCount = acc.Find("count") ? acc.Find("count")->AsInt64(0) : 0;
        const std::int64_t rawStride = view.Find("byteStride") ? view.Find("byteStride")->AsInt64(0) : 0;
        if (rawViewOffset < 0 || rawAccOffset < 0 || rawCount <= 0 || rawStride < 0) {
            return false;
        }

        const std::size_t viewOffset = static_cast<std::size_t>(rawViewOffset);
        const std::size_t accOffset = static_cast<std::size_t>(rawAccOffset);
        outCount = static_cast<std::size_t>(rawCount);
        outCompType = acc.Find("componentType") ? acc.Find("componentType")->AsInt(0) : 0;

        const std::string typeStr = acc.Find("type") ? acc.Find("type")->strVal : "SCALAR";
        std::size_t compBytes = 4u;
        if (outCompType == 5121 || outCompType == 5120) compBytes = 1u;
        else if (outCompType == 5123 || outCompType == 5122) compBytes = 2u;
        std::size_t numComps = 1u;
        if (typeStr == "VEC2") numComps = 2u;
        else if (typeStr == "VEC3") numComps = 3u;
        else if (typeStr == "VEC4" || typeStr == "MAT2") numComps = 4u;
        else if (typeStr == "MAT3") numComps = 9u;
        else if (typeStr == "MAT4") numComps = 16u;
        if (outNumComps) *outNumComps = static_cast<int>(numComps);
        const std::size_t elemSize = compBytes * numComps;

        outStride = static_cast<std::size_t>(rawStride);
        if (outStride == 0) outStride = elemSize;

        const auto& buf = buffers[static_cast<std::size_t>(bufIdx)];
        if (viewOffset > buf.size() || accOffset > buf.size() - viewOffset) return false;
        const std::size_t start = viewOffset + accOffset;
        const std::size_t avail = buf.size() - start;
        if (elemSize == 0 || elemSize > avail) return false;
        if (outCount - 1u > (avail - elemSize) / outStride) return false;
        outPtr = buf.data() + start;
        return true;
    };

    // Parse meshes
    if (const JsonVal* meshesNode = root.Find("meshes"); meshesNode && meshesNode->kind == JsonKind::Array) {
        for (const auto& m : meshesNode->arrVal) {
            MeshData mesh;
            if (const JsonVal* n = m.Find("name"); n && n->kind == JsonKind::String) {
                mesh.name = n->strVal;
            }
            const JsonVal* prims = m.Find("primitives");
            if (!prims || prims->kind != JsonKind::Array) continue;

            for (const auto& prim : prims->arrVal) {
                const JsonVal* attrs = prim.Find("attributes");
                if (!attrs || attrs->kind != JsonKind::Object) continue;
                const int posAcc = attrs->Find("POSITION") ? attrs->Find("POSITION")->AsInt(-1) : -1;
                const int nrmAcc = attrs->Find("NORMAL") ? attrs->Find("NORMAL")->AsInt(-1) : -1;
                const int tanAcc = attrs->Find("TANGENT") ? attrs->Find("TANGENT")->AsInt(-1) : -1;
                const int uvAcc = attrs->Find("TEXCOORD_0") ? attrs->Find("TEXCOORD_0")->AsInt(-1) : -1;
                const int colAcc = attrs->Find("COLOR_0") ? attrs->Find("COLOR_0")->AsInt(-1) : -1;
                const int jntAcc = attrs->Find("JOINTS_0") ? attrs->Find("JOINTS_0")->AsInt(-1) : -1;
                const int wgtAcc = attrs->Find("WEIGHTS_0") ? attrs->Find("WEIGHTS_0")->AsInt(-1) : -1;
                const int idxAcc = prim.Find("indices") ? prim.Find("indices")->AsInt(-1) : -1;
                const int matIdx = prim.Find("material") ? prim.Find("material")->AsInt(-1) : -1;

                if (matIdx >= 0 && static_cast<std::size_t>(matIdx) < materials.size()) {
                    const auto& pm = materials[static_cast<std::size_t>(matIdx)];
                    mesh.defaultMaterial = pm.rhiMat;
                    mesh.baseColorTextureIndex = pm.baseColorTexIdx;
                    mesh.normalTextureIndex = pm.normalTexIdx;
                    mesh.metallicRoughnessTextureIndex = pm.metallicRoughnessTexIdx;
                    mesh.emissiveTextureIndex = pm.emissiveTexIdx;
                }

                const std::uint8_t* posPtr = nullptr;
                std::size_t posStride = 0, vCount = 0;
                int posComp = 0;
                if (!getAccessorSpan(posAcc, posPtr, posStride, vCount, posComp) || posComp != 5126) {
                    continue;
                }

                const std::uint8_t* nrmPtr = nullptr;
                std::size_t nrmStride = 0, nrmCount = 0;
                int nrmComp = 0;
                const bool hasNrm = getAccessorSpan(nrmAcc, nrmPtr, nrmStride, nrmCount, nrmComp) && nrmComp == 5126 && nrmCount == vCount;

                const std::uint8_t* uvPtr = nullptr;
                std::size_t uvStride = 0, uvCount = 0;
                int uvComp = 0;
                const bool hasUv = getAccessorSpan(uvAcc, uvPtr, uvStride, uvCount, uvComp) && uvComp == 5126 && uvCount == vCount;

                const std::uint8_t* colPtr = nullptr;
                std::size_t colStride = 0, colCount = 0;
                int colComp = 0, colNumComps = 0;
                const bool hasCol = getAccessorSpan(colAcc, colPtr, colStride, colCount, colComp, &colNumComps) &&
                                    colComp == 5126 && colCount == vCount && (colNumComps == 3 || colNumComps == 4);

                const std::uint8_t* tanPtr = nullptr;
                std::size_t tanStride = 0, tanCount = 0;
                int tanComp = 0, tanNumComps = 0;
                const bool hasTan = getAccessorSpan(tanAcc, tanPtr, tanStride, tanCount, tanComp, &tanNumComps) &&
                                    tanComp == 5126 && tanCount == vCount && tanNumComps == 4;

                const std::uint8_t* jntPtr = nullptr;
                std::size_t jntStride = 0, jntCount = 0;
                int jntComp = 0, jntNumComps = 0;
                const bool hasJnt = getAccessorSpan(jntAcc, jntPtr, jntStride, jntCount, jntComp, &jntNumComps) &&
                                    jntCount == vCount && jntNumComps == 4 &&
                                    (jntComp == 5121 || jntComp == 5123 || jntComp == 5125);

                const std::uint8_t* wgtPtr = nullptr;
                std::size_t wgtStride = 0, wgtCount = 0;
                int wgtComp = 0, wgtNumComps = 0;
                const bool hasWgt = getAccessorSpan(wgtAcc, wgtPtr, wgtStride, wgtCount, wgtComp, &wgtNumComps) &&
                                    wgtCount == vCount && wgtNumComps == 4 &&
                                    (wgtComp == 5126 || wgtComp == 5121 || wgtComp == 5123);

                const std::uint32_t baseVertex = static_cast<std::uint32_t>(mesh.vertices.size());
                mesh.vertices.resize(baseVertex + vCount);
                if (hasTan || !mesh.tangents.empty()) {
                    mesh.tangents.resize(baseVertex + vCount, Float4{1.0f, 0.0f, 0.0f, 1.0f});
                }
                if ((hasJnt && hasWgt) || !mesh.skinWeights.empty()) {
                    mesh.skinWeights.resize(baseVertex + vCount);
                }
                for (std::size_t vi = 0; vi < vCount; ++vi) {
                    RhiVertex rv{};
                    float p[3];
                    std::memcpy(p, posPtr + vi * posStride, 12u);
                    rv.px = p[0]; rv.py = p[1]; rv.pz = p[2];
                    if (hasNrm) {
                        float n[3];
                        std::memcpy(n, nrmPtr + vi * nrmStride, 12u);
                        rv.nx = n[0]; rv.ny = n[1]; rv.nz = n[2];
                    }
                    if (hasUv) {
                        float t[2];
                        std::memcpy(t, uvPtr + vi * uvStride, 8u);
                        rv.u = t[0]; rv.v = t[1];
                    }
                    if (hasCol) {
                        float c[4] = {1.0f, 1.0f, 1.0f, 1.0f};
                        std::memcpy(c, colPtr + vi * colStride, static_cast<std::size_t>(colNumComps) * 4u);
                        rv.r = c[0]; rv.g = c[1]; rv.b = c[2]; rv.a = c[3];
                    }
                    if (hasTan) {
                        float tg[4];
                        std::memcpy(tg, tanPtr + vi * tanStride, 16u);
                        mesh.tangents[baseVertex + vi] = Float4{tg[0], tg[1], tg[2], tg[3]};
                    }
                    if (hasJnt && hasWgt) {
                        RhiSkinInfluence inf{};
                        const std::uint8_t* jp = jntPtr + vi * jntStride;
                        for (int k = 0; k < 4; ++k) {
                            if (jntComp == 5121) {
                                inf.joints[k] = static_cast<std::uint16_t>(jp[k]);
                            } else if (jntComp == 5123) {
                                std::uint16_t u16 = 0;
                                std::memcpy(&u16, jp + k * 2, 2u);
                                inf.joints[k] = u16;
                            } else {
                                std::uint32_t u32 = 0;
                                std::memcpy(&u32, jp + k * 4, 4u);
                                inf.joints[k] = static_cast<std::uint16_t>(std::min<std::uint32_t>(u32, 65535u));
                            }
                        }
                        const std::uint8_t* wp = wgtPtr + vi * wgtStride;
                        float wSum = 0.0f;
                        for (int k = 0; k < 4; ++k) {
                            float wk = 0.0f;
                            if (wgtComp == 5126) {
                                std::memcpy(&wk, wp + k * 4, 4u);
                            } else if (wgtComp == 5121) {
                                wk = static_cast<float>(wp[k]) / 255.0f;
                            } else if (wgtComp == 5123) {
                                std::uint16_t u16 = 0;
                                std::memcpy(&u16, wp + k * 2, 2u);
                                wk = static_cast<float>(u16) / 65535.0f;
                            }
                            wk = std::max(0.0f, wk);
                            inf.weights[k] = wk;
                            wSum += wk;
                        }
                        if (wSum > 1e-6f) {
                            for (int k = 0; k < 4; ++k) inf.weights[k] /= wSum;
                        } else {
                            inf.weights[0] = 1.0f;
                        }
                        mesh.skinWeights[baseVertex + vi] = inf;
                    }
                    mesh.vertices[baseVertex + vi] = rv;
                }

                const std::uint8_t* idxPtr = nullptr;
                std::size_t idxStride = 0, idxCount = 0;
                int idxComp = 0;
                const std::size_t prevIdxCount = mesh.indices.size();
                if (getAccessorSpan(idxAcc, idxPtr, idxStride, idxCount, idxComp)) {
                    std::vector<std::uint32_t> primIndices;
                    primIndices.reserve(idxCount);
                    for (std::size_t ii = 0; ii < idxCount; ++ii) {
                        std::uint32_t idxVal = 0;
                        if (idxComp == 5121) {
                            idxVal = *(idxPtr + ii * idxStride);
                        } else if (idxComp == 5123) {
                            std::uint16_t u16 = 0;
                            std::memcpy(&u16, idxPtr + ii * idxStride, 2u);
                            idxVal = u16;
                        } else if (idxComp == 5125) {
                            std::memcpy(&idxVal, idxPtr + ii * idxStride, 4u);
                        } else {
                            continue;
                        }
                        primIndices.push_back(idxVal);
                    }
                    for (std::size_t t = 0; t + 2 < primIndices.size(); t += 3) {
                        const std::uint32_t i0 = primIndices[t];
                        const std::uint32_t i1 = primIndices[t + 1];
                        const std::uint32_t i2 = primIndices[t + 2];
                        if (static_cast<std::size_t>(i0) >= vCount ||
                            static_cast<std::size_t>(i1) >= vCount ||
                            static_cast<std::size_t>(i2) >= vCount) {
                            continue;
                        }
                        mesh.indices.push_back(baseVertex + i0);
                        mesh.indices.push_back(baseVertex + i1);
                        mesh.indices.push_back(baseVertex + i2);
                    }
                } else {
                    for (std::size_t ii = 0; ii < vCount; ++ii) {
                        mesh.indices.push_back(baseVertex + static_cast<std::uint32_t>(ii));
                    }
                }

                if (!hasNrm) {
                    for (std::size_t t = prevIdxCount; t + 2 < mesh.indices.size(); t += 3) {
                        const std::uint32_t aIdx = mesh.indices[t];
                        const std::uint32_t bIdx = mesh.indices[t + 1];
                        const std::uint32_t cIdx = mesh.indices[t + 2];
                        if (aIdx >= mesh.vertices.size() ||
                            bIdx >= mesh.vertices.size() ||
                            cIdx >= mesh.vertices.size()) {
                            continue;
                        }
                        RhiVertex& a = mesh.vertices[aIdx];
                        RhiVertex& b = mesh.vertices[bIdx];
                        RhiVertex& c = mesh.vertices[cIdx];
                        const float ux = b.px - a.px, uy = b.py - a.py, uz = b.pz - a.pz;
                        const float vx = c.px - a.px, vy = c.py - a.py, vz = c.pz - a.pz;
                        float nx = uy * vz - uz * vy;
                        float ny = uz * vx - ux * vz;
                        float nz = ux * vy - uy * vx;
                        const float len = std::sqrt(nx * nx + ny * ny + nz * nz);
                        if (len > 1e-6f) { nx /= len; ny /= len; nz /= len; }
                        a.nx = b.nx = c.nx = nx;
                        a.ny = b.ny = c.ny = ny;
                        a.nz = b.nz = c.nz = nz;
                    }
                }
            }
            if (mesh.tangents.size() != mesh.vertices.size()) {
                mesh.ComputeTangents();
            }
            mesh.RecomputeBounds();
            outAsset.meshes.push_back(std::move(mesh));
        }
    }

    // Parse nodes + hierarchy
    if (const JsonVal* nodesNode = root.Find("nodes"); nodesNode && nodesNode->kind == JsonKind::Array) {
        outAsset.nodes.resize(nodesNode->arrVal.size());
        for (std::size_t i = 0; i < nodesNode->arrVal.size(); ++i) {
            const JsonVal& n = nodesNode->arrVal[i];
            GltfNodeData nd{};
            if (const JsonVal* nm = n.Find("name"); nm && nm->kind == JsonKind::String) nd.name = nm->strVal;
            if (const JsonVal* mi = n.Find("mesh")) nd.meshIndex = mi->AsInt(-1);
            if (const JsonVal* si = n.Find("skin")) nd.skinIndex = si->AsInt(-1);
            if (const JsonVal* matNode = n.Find("matrix"); matNode && matNode->kind == JsonKind::Array && matNode->arrVal.size() >= 16u) {
                // glTF 2.0 stores matrices in column-major order; transpose to our row-major FloatMat4
                nd.hasLocalMatrix = true;
                for (int col = 0; col < 4; ++col) {
                    for (int row = 0; row < 4; ++row) {
                        nd.localMatrix.m[static_cast<std::size_t>(row * 4 + col)] =
                            matNode->arrVal[static_cast<std::size_t>(col * 4 + row)].AsFloat(row == col ? 1.0f : 0.0f);
                    }
                }
                nd.translation[0] = nd.localMatrix.m[3];
                nd.translation[1] = nd.localMatrix.m[7];
                nd.translation[2] = nd.localMatrix.m[11];
            } else {
                if (const JsonVal* tr = n.Find("translation"); tr && tr->kind == JsonKind::Array && tr->arrVal.size() >= 3u) {
                    for (int k = 0; k < 3; ++k) nd.translation[k] = tr->arrVal[static_cast<std::size_t>(k)].AsFloat(0.0f);
                }
                if (const JsonVal* rot = n.Find("rotation"); rot && rot->kind == JsonKind::Array && rot->arrVal.size() >= 4u) {
                    for (int k = 0; k < 4; ++k) nd.rotationQuat[k] = rot->arrVal[static_cast<std::size_t>(k)].AsFloat(k == 3 ? 1.0f : 0.0f);
                }
                if (const JsonVal* sc = n.Find("scale"); sc && sc->kind == JsonKind::Array && sc->arrVal.size() >= 3u) {
                    for (int k = 0; k < 3; ++k) nd.scale[k] = sc->arrVal[static_cast<std::size_t>(k)].AsFloat(1.0f);
                }
            }
            outAsset.nodes[i] = std::move(nd);
        }
        for (std::size_t i = 0; i < nodesNode->arrVal.size(); ++i) {
            if (const JsonVal* ch = nodesNode->arrVal[i].Find("children"); ch && ch->kind == JsonKind::Array) {
                for (const auto& c : ch->arrVal) {
                    const int cIdx = c.AsInt(-1);
                    if (cIdx >= 0 && static_cast<std::size_t>(cIdx) < outAsset.nodes.size()) {
                        outAsset.nodes[static_cast<std::size_t>(cIdx)].parentIndex = static_cast<int>(i);
                    }
                }
            }
        }
    }

    // Parse skins (joint hierarchies + inverseBindMatrices)
    if (const JsonVal* skinsNode = root.Find("skins"); skinsNode && skinsNode->kind == JsonKind::Array) {
        outAsset.skins.reserve(skinsNode->arrVal.size());
        for (const auto& sk : skinsNode->arrVal) {
            GltfSkinData skin{};
            if (const JsonVal* nm = sk.Find("name"); nm && nm->kind == JsonKind::String) {
                skin.name = nm->strVal;
            }
            if (const JsonVal* skRoot = sk.Find("skeleton")) {
                skin.skeletonRootNode = skRoot->AsInt(-1);
            }
            if (const JsonVal* jnts = sk.Find("joints"); jnts && jnts->kind == JsonKind::Array) {
                skin.jointNodeIndices.reserve(jnts->arrVal.size());
                for (const auto& jv : jnts->arrVal) {
                    skin.jointNodeIndices.push_back(jv.AsInt(-1));
                }
            }
            const int ibmAcc = sk.Find("inverseBindMatrices") ? sk.Find("inverseBindMatrices")->AsInt(-1) : -1;
            const std::uint8_t* ibmPtr = nullptr;
            std::size_t ibmStride = 0, ibmCount = 0;
            int ibmComp = 0, ibmNumComps = 0;
            if (getAccessorSpan(ibmAcc, ibmPtr, ibmStride, ibmCount, ibmComp, &ibmNumComps) &&
                ibmComp == 5126 && ibmNumComps == 16) {
                skin.inverseBindMatrices.resize(ibmCount, FloatMat4::Identity());
                for (std::size_t ji = 0u; ji < ibmCount; ++ji) {
                    float colMajor[16];
                    std::memcpy(colMajor, ibmPtr + ji * ibmStride, 64u);
                    FloatMat4 rm{};
                    for (int col = 0; col < 4; ++col) {
                        for (int row = 0; row < 4; ++row) {
                            rm.m[static_cast<std::size_t>(row * 4 + col)] = colMajor[col * 4 + row];
                        }
                    }
                    skin.inverseBindMatrices[ji] = rm;
                }
            } else {
                skin.inverseBindMatrices.assign(skin.jointNodeIndices.size(), FloatMat4::Identity());
            }
            outAsset.skins.push_back(std::move(skin));
        }
    }

    // Parse animations (samplers + channels)
    if (const JsonVal* animsNode = root.Find("animations"); animsNode && animsNode->kind == JsonKind::Array) {
        outAsset.animations.reserve(animsNode->arrVal.size());
        for (const auto& an : animsNode->arrVal) {
            GltfAnimationClip clip{};
            if (const JsonVal* nm = an.Find("name"); nm && nm->kind == JsonKind::String) {
                clip.name = nm->strVal;
            } else {
                clip.name = "Clip_" + std::to_string(outAsset.animations.size());
            }
            if (const JsonVal* samps = an.Find("samplers"); samps && samps->kind == JsonKind::Array) {
                clip.samplers.reserve(samps->arrVal.size());
                for (const auto& sp : samps->arrVal) {
                    GltfAnimSampler samp{};
                    if (const JsonVal* interp = sp.Find("interpolation"); interp && interp->kind == JsonKind::String) {
                        if (interp->strVal == "STEP") samp.interpolation = GltfAnimInterpolation::Step;
                        else if (interp->strVal == "CUBICSPLINE") samp.interpolation = GltfAnimInterpolation::CubicSpline;
                    }
                    const int inAcc = sp.Find("input") ? sp.Find("input")->AsInt(-1) : -1;
                    const int outAcc = sp.Find("output") ? sp.Find("output")->AsInt(-1) : -1;

                    const std::uint8_t* inPtr = nullptr;
                    std::size_t inStride = 0, inCount = 0;
                    int inComp = 0;
                    if (getAccessorSpan(inAcc, inPtr, inStride, inCount, inComp) && inComp == 5126) {
                        samp.inputTimes.resize(inCount, 0.0f);
                        for (std::size_t ki = 0u; ki < inCount; ++ki) {
                            float t = 0.0f;
                            std::memcpy(&t, inPtr + ki * inStride, 4u);
                            samp.inputTimes[ki] = t;
                            clip.duration = std::max(clip.duration, t);
                        }
                    }

                    const std::uint8_t* outPtr = nullptr;
                    std::size_t outStride = 0, outCount = 0;
                    int outComp = 0, outNumComps = 0;
                    if (getAccessorSpan(outAcc, outPtr, outStride, outCount, outComp, &outNumComps) &&
                        outComp == 5126 && (outNumComps == 3 || outNumComps == 4)) {
                        samp.outputValues.resize(outCount);
                        for (std::size_t oi = 0u; oi < outCount; ++oi) {
                            float v[4] = {0.0f, 0.0f, 0.0f, 1.0f};
                            std::memcpy(v, outPtr + oi * outStride, static_cast<std::size_t>(outNumComps) * 4u);
                            samp.outputValues[oi] = Float4{v[0], v[1], v[2], v[3]};
                        }
                    }
                    clip.samplers.push_back(std::move(samp));
                }
            }
            if (const JsonVal* chans = an.Find("channels"); chans && chans->kind == JsonKind::Array) {
                for (const auto& chNode : chans->arrVal) {
                    GltfAnimChannel ch{};
                    ch.samplerIndex = chNode.Find("sampler") ? chNode.Find("sampler")->AsInt(-1) : -1;
                    if (const JsonVal* tgt = chNode.Find("target"); tgt && tgt->kind == JsonKind::Object) {
                        ch.targetNodeIndex = tgt->Find("node") ? tgt->Find("node")->AsInt(-1) : -1;
                        if (const JsonVal* pth = tgt->Find("path"); pth && pth->kind == JsonKind::String) {
                            if (pth->strVal == "translation") ch.path = GltfAnimTargetPath::Translation;
                            else if (pth->strVal == "rotation") ch.path = GltfAnimTargetPath::Rotation;
                            else if (pth->strVal == "scale") ch.path = GltfAnimTargetPath::Scale;
                            else continue;
                        } else {
                            continue;
                        }
                    } else {
                        continue;
                    }
                    if (ch.samplerIndex >= 0 && ch.targetNodeIndex >= 0) {
                        clip.channels.push_back(ch);
                    }
                }
            }
            outAsset.animations.push_back(std::move(clip));
        }
    }

    return !outAsset.meshes.empty();
}

MeshData GltfLoader::MakeCubeMesh(float extent) {
    const float h = extent * 0.5f;
    MeshData m;
    m.name = "Cube";
    auto addFace = [&](float nx, float ny, float nz,
                       float p0x, float p0y, float p0z,
                       float p1x, float p1y, float p1z,
                       float p2x, float p2y, float p2z,
                       float p3x, float p3y, float p3z) {
        const std::uint32_t base = static_cast<std::uint32_t>(m.vertices.size());
        m.vertices.push_back(RhiVertex{p0x, p0y, p0z, nx, ny, nz, 0.0f, 0.0f});
        m.vertices.push_back(RhiVertex{p1x, p1y, p1z, nx, ny, nz, 1.0f, 0.0f});
        m.vertices.push_back(RhiVertex{p2x, p2y, p2z, nx, ny, nz, 1.0f, 1.0f});
        m.vertices.push_back(RhiVertex{p3x, p3y, p3z, nx, ny, nz, 0.0f, 1.0f});
        m.indices.insert(m.indices.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
    };
    addFace(0, 0, 1,  -h, -h,  h,   h, -h,  h,   h,  h,  h,  -h,  h,  h);
    addFace(0, 0, -1,  h, -h, -h,  -h, -h, -h,  -h,  h, -h,   h,  h, -h);
    addFace(0, 1, 0,  -h,  h,  h,   h,  h,  h,   h,  h, -h,  -h,  h, -h);
    addFace(0, -1, 0, -h, -h, -h,   h, -h, -h,   h, -h,  h,  -h, -h,  h);
    addFace(1, 0, 0,   h, -h,  h,   h, -h, -h,   h,  h, -h,   h,  h,  h);
    addFace(-1, 0, 0, -h, -h, -h,  -h, -h,  h,  -h,  h,  h,  -h,  h, -h);
    m.RecomputeBounds();
    return m;
}

MeshData GltfLoader::MakeSphereMesh(float radius, int rings, int sectors) {
    MeshData m;
    m.name = "Sphere";
    constexpr float kPi = 3.1415926535f;
    rings = std::max(4, rings);
    sectors = std::max(6, sectors);
    for (int r = 0; r <= rings; ++r) {
        const float v = static_cast<float>(r) / static_cast<float>(rings);
        const float phi = v * kPi;
        const float sinPhi = std::sin(phi);
        const float cosPhi = std::cos(phi);
        for (int s = 0; s <= sectors; ++s) {
            const float u = static_cast<float>(s) / static_cast<float>(sectors);
            const float theta = u * 2.0f * kPi;
            const float nx = sinPhi * std::cos(theta);
            const float ny = cosPhi;
            const float nz = sinPhi * std::sin(theta);
            m.vertices.push_back(RhiVertex{nx * radius, ny * radius, nz * radius, nx, ny, nz, u, v});
        }
    }
    const int stride = sectors + 1;
    for (int r = 0; r < rings; ++r) {
        for (int s = 0; s < sectors; ++s) {
            const std::uint32_t i0 = static_cast<std::uint32_t>(r * stride + s);
            const std::uint32_t i1 = i0 + 1u;
            const std::uint32_t i2 = static_cast<std::uint32_t>((r + 1) * stride + s);
            const std::uint32_t i3 = i2 + 1u;
            m.indices.insert(m.indices.end(), {i0, i1, i2, i1, i3, i2});
        }
    }
    m.RecomputeBounds();
    return m;
}

MeshData GltfLoader::MakePlaneMesh(float size) {
    const float h = size * 0.5f;
    MeshData m;
    m.name = "Plane";
    m.vertices = {
        RhiVertex{-h, 0.0f,  h, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f},
        RhiVertex{ h, 0.0f,  h, 0.0f, 1.0f, 0.0f, 1.0f, 1.0f},
        RhiVertex{ h, 0.0f, -h, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f},
        RhiVertex{-h, 0.0f, -h, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f},
    };
    m.indices = {0, 1, 2, 0, 2, 3};
    m.RecomputeBounds();
    return m;
}

MeshData GltfLoader::MakeSpriteQuadMesh(float width, float height) {
    const float hw = width * 0.5f;
    const float hh = height * 0.5f;
    MeshData m;
    m.name = "SpriteQuad";
    m.defaultMaterial.unlit = true;
    m.defaultMaterial.alphaBlend = true;
    m.defaultMaterial.doubleSided = true;
    m.vertices = {
        RhiVertex{-hw, -hh, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 1.0f},
        RhiVertex{ hw, -hh, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f},
        RhiVertex{ hw,  hh, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0.0f},
        RhiVertex{-hw,  hh, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f},
    };
    m.indices = {0, 1, 2, 0, 2, 3};
    m.RecomputeBounds();
    return m;
}

} // namespace aero_engine
