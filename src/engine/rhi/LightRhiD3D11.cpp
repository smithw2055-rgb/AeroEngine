#include "aero_engine/rhi/LightRhi.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <unordered_set>
#include <vector>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <d3d11.h>
#include <dxgi.h>
#include <d3dcompiler.h>
#endif

namespace aero_engine {

#ifdef _WIN32
namespace {

constexpr float kD3DEpsilon = 1e-6f;
constexpr float kD3DDegToRad = 3.14159265359f / 180.0f;
constexpr std::uint32_t kD3DShadowMapRes = 2048u;

template <typename T>
void SafeReleaseCom(T*& ptr) noexcept {
    if (ptr != nullptr) {
        ptr->Release();
        ptr = nullptr;
    }
}

[[nodiscard]] std::array<float, 9> ComputeNormalMat3x3D3D(const FloatMat4& m) noexcept {
    const float a00 = m.m[0], a01 = m.m[1], a02 = m.m[2];
    const float a10 = m.m[4], a11 = m.m[5], a12 = m.m[6];
    const float a20 = m.m[8], a21 = m.m[9], a22 = m.m[10];

    const float c00 = a11 * a22 - a12 * a21;
    const float c01 = -(a10 * a22 - a12 * a20);
    const float c02 = a10 * a21 - a11 * a20;

    const float c10 = -(a01 * a22 - a02 * a21);
    const float c11 = a00 * a22 - a02 * a20;
    const float c12 = -(a00 * a21 - a01 * a20);

    const float c20 = a01 * a12 - a02 * a11;
    const float c21 = -(a00 * a12 - a02 * a10);
    const float c22 = a00 * a11 - a01 * a10;

    const float det = a00 * c00 + a01 * c01 + a02 * c02;
    if (std::fabs(det) < 1e-8f) {
        return {1.0f, 0.0f, 0.0f,
                0.0f, 1.0f, 0.0f,
                0.0f, 0.0f, 1.0f};
    }
    const float invDet = 1.0f / det;
    return {
        c00 * invDet, c01 * invDet, c02 * invDet,
        c10 * invDet, c11 * invDet, c12 * invDet,
        c20 * invDet, c21 * invDet, c22 * invDet};
}

struct alignas(16) D3DSkyCb {
    float topColor[4];
    float horizonColor[4];
    float bottomColor[4];
    float params[4]; // x = useProceduralSky, y = linearHdrOutput
};
static_assert(sizeof(D3DSkyCb) == 64u, "D3DSkyCb must be 64 bytes");

struct alignas(16) D3DShadowCb {
    FloatMat4 model;
    FloatMat4 lightViewProj;
};
static_assert(sizeof(D3DShadowCb) == 128u, "D3DShadowCb must be 128 bytes");

struct alignas(16) D3DSkinCb {
    FloatMat4 joints[kMaxRhiSkinJoints];
};
static_assert(sizeof(D3DSkinCb) == kMaxRhiSkinJoints * 64u, "D3DSkinCb must match joint palette");

struct alignas(16) D3DPostCb {
    float params0[4];   // x=exposure, y=bloomThreshold, z=bloomIntensity, w=enableBloom
    float params1[4];   // x=enableSsao, y=ssaoIntensity, z=enableFxaa, w=ssaoRadius
    float texelSize[4]; // x=invW, y=invH, z=invBloomW, w=invBloomH
    float extra[4];     // x=enableTonemap, y=time, z=0, w=0
};
static_assert(sizeof(D3DPostCb) == 64u, "D3DPostCb must be 64 bytes");

struct alignas(16) D3DMeshCb {
    FloatMat4 model;
    FloatMat4 viewProj;
    FloatMat4 lightViewProj;
    FloatMat4 lightViewProjCascade1;
    float normalRow0[4];
    float normalRow1[4];
    float normalRow2[4];
    float baseColor[4];
    float emissiveColor[4];
    float matParams[4];       // x=metallic, y=roughness, z=unlit, w=alphaBlend
    float toonParams[4];      // x=stylizedToon, y=toonSteps, z=rimStrength, w=iblIntensity
    float hasTextures[4];     // x=base, y=normal, z=metRough, w=emissive
    float lightDir[4];
    float lightColorInt[4];
    float ambient[4];
    float cameraPos[4];
    std::uint32_t entityId[4]; // x=lo, y=hi
    float shadowParams[4];     // x=enabled, y=bias, z=invRes, w=cascadeCount
    float lightCounts[4];      // x=pointCount, y=spotCount
    float pointPosRange[kMaxRhiPointLights][4];
    float pointColorInt[kMaxRhiPointLights][4];
    float spotPosRange[kMaxRhiSpotLights][4];
    float spotDirInner[kMaxRhiSpotLights][4];
    float spotColorInt[kMaxRhiSpotLights][4];
    float spotOuterCos[kMaxRhiSpotLights][4];
    float skyTop[4];
    float skyHorizon[4];
    float groundColor[4];
    float fogColorDensity[4];
    float envParams[4];        // x=exposure, y=enableTonemap, z=shadingMode, w=time
    float postFlags[4];        // x=linearHdrOutput, y=packedSpriteMaps
    float spriteMaskTint[4];   // rgb=maskTintColor, w=maskBlendWeight
};
static_assert((sizeof(D3DMeshCb) % 16u) == 0u, "D3DMeshCb must be 16-byte aligned");

struct alignas(16) D3DLineCb {
    FloatMat4 viewProj;
};
static_assert(sizeof(D3DLineCb) == 64u, "D3DLineCb must be 64 bytes");

struct D3DLineVertex {
    float px = 0.0f;
    float py = 0.0f;
    float pz = 0.0f;
    float r = 1.0f;
    float g = 1.0f;
    float b = 1.0f;
    float a = 1.0f;
    std::uint32_t idLo = 0u;
    std::uint32_t idHi = 0u;
};

struct CachedD3DMesh {
    std::uintptr_t verticesPtr = 0u;
    std::size_t vertexCount = 0u;
    std::uintptr_t indicesPtr = 0u;
    std::size_t indexCount = 0u;
    float checksum = 0.0f;
    ID3D11Buffer* vb = nullptr;
    ID3D11Buffer* ib = nullptr;
};

struct D3DLineBatchRun {
    FloatMat4 viewProj{};
    bool depthTest = true;
    std::vector<D3DLineVertex> verts;
};

struct D3DSavedContextState {
    ID3D11RenderTargetView* rtvs[2] = {nullptr, nullptr};
    ID3D11DepthStencilView* dsv = nullptr;
    D3D11_VIEWPORT viewports[D3D11_VIEWPORT_AND_SCISSORRECT_OBJECT_COUNT_PER_PIPELINE]{};
    UINT numViewports = 0u;
    D3D11_RECT scissors[D3D11_VIEWPORT_AND_SCISSORRECT_OBJECT_COUNT_PER_PIPELINE]{};
    UINT numScissors = 0u;
    ID3D11RasterizerState* rs = nullptr;
    ID3D11BlendState* bs = nullptr;
    FLOAT blendFactor[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    UINT sampleMask = 0xFFFFFFFFu;
    ID3D11DepthStencilState* dss = nullptr;
    UINT stencilRef = 0u;
    D3D11_PRIMITIVE_TOPOLOGY topology = D3D11_PRIMITIVE_TOPOLOGY_UNDEFINED;
    ID3D11InputLayout* inputLayout = nullptr;
    ID3D11VertexShader* vs = nullptr;
    ID3D11PixelShader* ps = nullptr;
    ID3D11Buffer* vsCbs[2] = {nullptr, nullptr};
    ID3D11Buffer* psCbs[2] = {nullptr, nullptr};
    ID3D11ShaderResourceView* psSrvs[6] = {};
    ID3D11SamplerState* psSamplers[6] = {};
    ID3D11Buffer* vbs[2] = {nullptr, nullptr};
    UINT vbStrides[2] = {0u, 0u};
    UINT vbOffsets[2] = {0u, 0u};
    ID3D11Buffer* ib = nullptr;
    DXGI_FORMAT ibFormat = DXGI_FORMAT_UNKNOWN;
    UINT ibOffset = 0u;
    bool valid = false;

    void Capture(ID3D11DeviceContext* ctx) noexcept {
        if (!ctx) return;
        ReleaseCaptured();
        ctx->OMGetRenderTargets(2u, rtvs, &dsv);
        numViewports = D3D11_VIEWPORT_AND_SCISSORRECT_OBJECT_COUNT_PER_PIPELINE;
        ctx->RSGetViewports(&numViewports, viewports);
        numScissors = D3D11_VIEWPORT_AND_SCISSORRECT_OBJECT_COUNT_PER_PIPELINE;
        ctx->RSGetScissorRects(&numScissors, scissors);
        ctx->RSGetState(&rs);
        ctx->OMGetBlendState(&bs, blendFactor, &sampleMask);
        ctx->OMGetDepthStencilState(&dss, &stencilRef);
        ctx->IAGetPrimitiveTopology(&topology);
        ctx->IAGetInputLayout(&inputLayout);
        ctx->VSGetShader(&vs, nullptr, nullptr);
        ctx->PSGetShader(&ps, nullptr, nullptr);
        ctx->VSGetConstantBuffers(0u, 2u, vsCbs);
        ctx->PSGetConstantBuffers(0u, 2u, psCbs);
        ctx->PSGetShaderResources(0u, 6u, psSrvs);
        ctx->PSGetSamplers(0u, 6u, psSamplers);
        ctx->IAGetVertexBuffers(0u, 2u, vbs, vbStrides, vbOffsets);
        ctx->IAGetIndexBuffer(&ib, &ibFormat, &ibOffset);
        valid = true;
    }

    void Restore(ID3D11DeviceContext* ctx) noexcept {
        if (!valid || !ctx) {
            ReleaseCaptured();
            return;
        }
        ID3D11ShaderResourceView* nullSrvs[6] = {};
        ctx->PSSetShaderResources(0u, 6u, nullSrvs);
        ctx->OMSetRenderTargets(2u, rtvs, dsv);
        if (numViewports > 0u) ctx->RSSetViewports(numViewports, viewports);
        if (numScissors > 0u) ctx->RSSetScissorRects(numScissors, scissors);
        ctx->RSSetState(rs);
        ctx->OMSetBlendState(bs, blendFactor, sampleMask);
        ctx->OMSetDepthStencilState(dss, stencilRef);
        ctx->IASetPrimitiveTopology(topology);
        ctx->IASetInputLayout(inputLayout);
        ctx->VSSetShader(vs, nullptr, 0u);
        ctx->PSSetShader(ps, nullptr, 0u);
        ctx->VSSetConstantBuffers(0u, 2u, vsCbs);
        ctx->PSSetConstantBuffers(0u, 2u, psCbs);
        ctx->PSSetShaderResources(0u, 6u, psSrvs);
        ctx->PSSetSamplers(0u, 6u, psSamplers);
        ctx->IASetVertexBuffers(0u, 2u, vbs, vbStrides, vbOffsets);
        ctx->IASetIndexBuffer(ib, ibFormat, ibOffset);
        ReleaseCaptured();
    }

    void ReleaseCaptured() noexcept {
        for (auto*& p : rtvs) SafeReleaseCom(p);
        SafeReleaseCom(dsv);
        SafeReleaseCom(rs);
        SafeReleaseCom(bs);
        SafeReleaseCom(dss);
        SafeReleaseCom(inputLayout);
        SafeReleaseCom(vs);
        SafeReleaseCom(ps);
        for (auto*& p : vsCbs) SafeReleaseCom(p);
        for (auto*& p : psCbs) SafeReleaseCom(p);
        for (auto*& p : psSrvs) SafeReleaseCom(p);
        for (auto*& p : psSamplers) SafeReleaseCom(p);
        for (auto*& p : vbs) SafeReleaseCom(p);
        SafeReleaseCom(ib);
        valid = false;
    }

    ~D3DSavedContextState() noexcept {
        ReleaseCaptured();
    }
};

constexpr const char* kD3DSkyHlsl = R"HLSL(
cbuffer SkyCb : register(b0) {
    float4 uTopColor;
    float4 uHorizonColor;
    float4 uBottomColor;
    float4 uParams;
};

struct VSOut {
    float4 pos : SV_Position;
    float2 uv  : TEXCOORD0;
};

VSOut VSMain(uint vid : SV_VertexID) {
    VSOut o;
    float2 p = float2(float((vid & 1u) << 2u) - 1.0, float((vid & 2u) << 1u) - 1.0);
    o.uv = p * 0.5 + 0.5;
    o.pos = float4(p, 0.9999, 1.0);
    return o;
}

struct PSOut {
    float4 color    : SV_Target0;
    uint2  entityId : SV_Target1;
};

PSOut PSMain(VSOut i) {
    PSOut o;
    float t = saturate(1.0 - i.uv.y);
    float3 col;
    if (uParams.x > 0.5) {
        if (t < 0.55) {
            col = lerp(uTopColor.rgb, uHorizonColor.rgb, smoothstep(0.0, 0.55, t));
        } else {
            col = lerp(uHorizonColor.rgb, uBottomColor.rgb, smoothstep(0.55, 1.0, t));
        }
    } else {
        col = lerp(uTopColor.rgb, uBottomColor.rgb, t);
    }
    if (uParams.y > 0.5) {
        col = pow(max(saturate(col), 1e-5), 2.2);
    }
    o.color = float4(col, 1.0);
    o.entityId = uint2(0u, 0u);
    return o;
}
)HLSL";

constexpr const char* kD3DShadowHlsl = R"HLSL(
cbuffer ShadowCb : register(b0) {
    row_major float4x4 uModel;
    row_major float4x4 uLightViewProj;
};

cbuffer SkinCb : register(b1) {
    row_major float4x4 uJoints[128];
};

struct VSIn {
    float3 pos    : POSITION;
    float3 normal : NORMAL;
    float2 uv     : TEXCOORD0;
    float4 color  : COLOR0;
};

struct VSInSkinned {
    float3 pos     : POSITION;
    float3 normal  : NORMAL;
    float2 uv      : TEXCOORD0;
    float4 color   : COLOR0;
    uint4  joints  : BLENDINDICES0;
    float4 weights : BLENDWEIGHT0;
};

float4 VSMain(VSIn i) : SV_Position {
    float4 wp = mul(uModel, float4(i.pos, 1.0));
    float4 c = mul(uLightViewProj, wp);
    c.z = c.z * 0.5 + c.w * 0.5;
    return c;
}

float4 VSMainSkinned(VSInSkinned i) : SV_Position {
    float wSum = i.weights.x + i.weights.y + i.weights.z + i.weights.w;
    float3 skinnedPos = i.pos;
    if (wSum > 1e-5) {
        float4 p = float4(i.pos, 1.0);
        float4 sp =
            mul(uJoints[min(i.joints.x, 127u)], p) * i.weights.x +
            mul(uJoints[min(i.joints.y, 127u)], p) * i.weights.y +
            mul(uJoints[min(i.joints.z, 127u)], p) * i.weights.z +
            mul(uJoints[min(i.joints.w, 127u)], p) * i.weights.w;
        skinnedPos = sp.xyz / wSum;
    }
    float4 wp = mul(uModel, float4(skinnedPos, 1.0));
    float4 c = mul(uLightViewProj, wp);
    c.z = c.z * 0.5 + c.w * 0.5;
    return c;
}
)HLSL";

constexpr const char* kD3DMeshHlsl = R"HLSL(
cbuffer MeshCb : register(b0) {
    row_major float4x4 uModel;
    row_major float4x4 uViewProj;
    row_major float4x4 uLightViewProj;
    row_major float4x4 uLightViewProjCascade1;
    float4 uNormalRow0;
    float4 uNormalRow1;
    float4 uNormalRow2;
    float4 uBaseColor;
    float4 uEmissiveColor;
    float4 uMatParams;
    float4 uToonParams;
    float4 uHasTextures;
    float4 uLightDir;
    float4 uLightColorInt;
    float4 uAmbient;
    float4 uCameraPos;
    uint4  uEntityId;
    float4 uShadowParams;
    float4 uLightCounts;
    float4 uPointPosRange[8];
    float4 uPointColorInt[8];
    float4 uSpotPosRange[4];
    float4 uSpotDirInner[4];
    float4 uSpotColorInt[4];
    float4 uSpotOuterCos[4];
    float4 uSkyTop;
    float4 uSkyHorizon;
    float4 uGroundColor;
    float4 uFogColorDensity;
    float4 uEnvParams;
    float4 uPostFlags;
    float4 uSpriteMaskTint;
};

cbuffer SkinCb : register(b1) {
    row_major float4x4 uJoints[128];
};

Texture2D<float4> tBaseColor : register(t0);
Texture2D<float4> tNormal    : register(t1);
Texture2D<float4> tMetRough  : register(t2);
Texture2D<float4> tEmissive  : register(t3);
Texture2D<float>  tShadowMap : register(t4);

SamplerState sBaseColor : register(s0);
SamplerState sNormal    : register(s1);
SamplerState sMetRough  : register(s2);
SamplerState sEmissive  : register(s3);
SamplerState sShadow    : register(s4);

struct VSIn {
    float3 pos    : POSITION;
    float3 normal : NORMAL;
    float2 uv     : TEXCOORD0;
    float4 color  : COLOR0;
};

struct VSInSkinned {
    float3 pos     : POSITION;
    float3 normal  : NORMAL;
    float2 uv      : TEXCOORD0;
    float4 color   : COLOR0;
    uint4  joints  : BLENDINDICES0;
    float4 weights : BLENDWEIGHT0;
};

struct VSOut {
    float4 pos            : SV_Position;
    float3 worldPos       : TEXCOORD0;
    float3 worldNormal    : TEXCOORD1;
    float2 uv             : TEXCOORD2;
    float4 color          : COLOR0;
    float4 lightSpacePos  : TEXCOORD3;
    float4 lightSpacePos1 : TEXCOORD4;
};

VSOut VSMain(VSIn i) {
    VSOut o;
    float4 wp = mul(uModel, float4(i.pos, 1.0));
    o.worldPos = wp.xyz;
    float3 wn = float3(
        dot(uNormalRow0.xyz, i.normal),
        dot(uNormalRow1.xyz, i.normal),
        dot(uNormalRow2.xyz, i.normal));
    o.worldNormal = normalize(wn);
    o.uv = i.uv;
    o.color = i.color;
    o.lightSpacePos = mul(uLightViewProj, wp);
    o.lightSpacePos1 = mul(uLightViewProjCascade1, wp);
    float4 clipPos = mul(uViewProj, wp);
    clipPos.z = clipPos.z * 0.5 + clipPos.w * 0.5;
    o.pos = clipPos;
    return o;
}

VSOut VSMainSkinned(VSInSkinned i) {
    VSOut o;
    float wSum = i.weights.x + i.weights.y + i.weights.z + i.weights.w;
    float3 skinnedPos = i.pos;
    float3 skinnedNrm = i.normal;
    if (wSum > 1e-5) {
        float invW = 1.0 / wSum;
        float4 p = float4(i.pos, 1.0);
        float4 n = float4(i.normal, 0.0);
        uint j0 = min(i.joints.x, 127u);
        uint j1 = min(i.joints.y, 127u);
        uint j2 = min(i.joints.z, 127u);
        uint j3 = min(i.joints.w, 127u);
        skinnedPos = (
            mul(uJoints[j0], p).xyz * i.weights.x +
            mul(uJoints[j1], p).xyz * i.weights.y +
            mul(uJoints[j2], p).xyz * i.weights.z +
            mul(uJoints[j3], p).xyz * i.weights.w) * invW;
        skinnedNrm = normalize(
            mul(uJoints[j0], n).xyz * i.weights.x +
            mul(uJoints[j1], n).xyz * i.weights.y +
            mul(uJoints[j2], n).xyz * i.weights.z +
            mul(uJoints[j3], n).xyz * i.weights.w);
    }
    float4 wp = mul(uModel, float4(skinnedPos, 1.0));
    o.worldPos = wp.xyz;
    float3 wn = float3(
        dot(uNormalRow0.xyz, skinnedNrm),
        dot(uNormalRow1.xyz, skinnedNrm),
        dot(uNormalRow2.xyz, skinnedNrm));
    o.worldNormal = normalize(wn);
    o.uv = i.uv;
    o.color = i.color;
    o.lightSpacePos = mul(uLightViewProj, wp);
    o.lightSpacePos1 = mul(uLightViewProjCascade1, wp);
    float4 clipPos = mul(uViewProj, wp);
    clipPos.z = clipPos.z * 0.5 + clipPos.w * 0.5;
    o.pos = clipPos;
    return o;
}

static const float PI = 3.14159265359;

float3 AcesFilmic(float3 x) {
    return saturate((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14));
}

float DistributionGgx(float3 N, float3 H, float roughness) {
    float a = roughness * roughness;
    float a2 = a * a;
    float NdotH = max(dot(N, H), 0.0);
    float denom = (NdotH * NdotH * (a2 - 1.0) + 1.0);
    return a2 / max(PI * denom * denom, 0.0001);
}

float GeometrySchlickGgx(float NdotV, float roughness) {
    float r = roughness + 1.0;
    float k = (r * r) * 0.125;
    return NdotV / max(NdotV * (1.0 - k) + k, 0.0001);
}

float3 EvalPbrDirect(float3 N, float3 V, float3 L, float3 radiance, float3 albedoLin, float metallic, float roughness) {
    float NdotL = max(dot(N, L), 0.0);
    if (NdotL <= 0.0001) return float3(0.0, 0.0, 0.0);
    float3 H = normalize(V + L);
    float3 F0 = lerp(float3(0.04, 0.04, 0.04), albedoLin, metallic);
    float3 F = F0 + (1.0 - F0) * pow(saturate(1.0 - max(dot(H, V), 0.0)), 5.0);
    float NDF = DistributionGgx(N, H, roughness);
    float NdotV = max(dot(N, V), 0.001);
    float G = GeometrySchlickGgx(NdotV, roughness) * GeometrySchlickGgx(NdotL, roughness);
    float3 spec = (NDF * G * F) / max(4.0 * NdotV * NdotL, 0.001);
    float3 kD = (float3(1.0, 1.0, 1.0) - F) * (1.0 - metallic);
    return (kD * albedoLin / PI + spec) * radiance * NdotL * 2.2;
}

float3 PerturbNormal(float3 N, float3 worldPos, float2 uv, float3 mapN) {
    float3 dp1 = ddx(worldPos);
    float3 dp2 = ddy(worldPos);
    float2 duv1 = ddx(uv);
    float2 duv2 = ddy(uv);
    float3 dp2perp = cross(dp2, N);
    float3 dp1perp = cross(N, dp1);
    float3 T = dp2perp * duv1.x + dp1perp * duv2.x;
    float3 B = dp2perp * duv1.y + dp1perp * duv2.y;
    float invMax = rsqrt(max(dot(T, T), dot(B, B)) + 1e-6);
    return normalize(T * (invMax * mapN.x) + B * (invMax * mapN.y) + N * mapN.z);
}

float SampleShadowCascadeAtlas(float4 lightSpacePos, int cascadeIdx, float bias, out float outMaxNdc) {
    float3 ndc = lightSpacePos.xyz / max(lightSpacePos.w, 0.0001);
    outMaxNdc = max(abs(ndc.x), max(abs(ndc.y), abs(ndc.z)));
    float2 localUv = float2(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5);
    float curZ = ndc.z * 0.5 + 0.5;
    if (curZ > 1.0 || curZ < 0.0 || localUv.x < 0.0 || localUv.x > 1.0 || localUv.y < 0.0 || localUv.y > 1.0) {
        return -1.0;
    }
    float texel = uShadowParams.z;
    float minU = float(cascadeIdx) * 0.5 + texel * 0.5;
    float maxU = float(cascadeIdx + 1) * 0.5 - texel * 0.5;
    float2 atlasUv = float2((localUv.x + float(cascadeIdx)) * 0.5, localUv.y);
    float2 atlasTexel = float2(texel * 0.5, texel);
    float shadow = 0.0;
    [unroll]
    for (int x = -1; x <= 1; ++x) {
        [unroll]
        for (int y = -1; y <= 1; ++y) {
            float2 sUv = atlasUv + float2(float(x), float(y)) * atlasTexel;
            sUv.x = clamp(sUv.x, minU, maxU);
            sUv.y = clamp(sUv.y, texel, 1.0 - texel);
            float pcfDepth = tShadowMap.SampleLevel(sShadow, sUv, 0.0);
            shadow += (curZ - bias > pcfDepth) ? 1.0 : 0.0;
        }
    }
    return shadow / 9.0;
}

float ComputeShadowPcf(float4 lsPos0, float4 lsPos1, float3 N, float3 L) {
    if (uShadowParams.x < 0.5) return 0.0;
    float bias0 = max(uShadowParams.y * (1.0 - max(dot(N, L), 0.0)), uShadowParams.y * 0.4);
    float maxNdc0 = 2.0;
    float s0 = SampleShadowCascadeAtlas(lsPos0, 0, bias0, maxNdc0);
    if (uShadowParams.w < 1.5) {
        return max(s0, 0.0);
    }
    if (s0 >= 0.0 && maxNdc0 < 0.80) {
        return s0;
    }
    float maxNdc1 = 2.0;
    float s1 = SampleShadowCascadeAtlas(lsPos1, 1, bias0 * 1.45, maxNdc1);
    if (s0 >= 0.0 && s1 >= 0.0 && maxNdc0 < 0.96) {
        return lerp(s0, s1, smoothstep(0.80, 0.96, maxNdc0));
    }
    if (s1 >= 0.0) return s1;
    return max(s0, 0.0);
}

float2 EnvBrdfKaris(float roughness, float NdotV) {
    const float4 c0 = float4(-1.0, -0.0275, -0.572, 0.022);
    const float4 c1 = float4(1.0, 0.0425, 1.04, -0.04);
    float4 r = roughness * c0 + c1;
    float a004 = min(r.x * r.x, exp2(-9.28 * NdotV)) * r.x + r.y;
    return float2(-1.04, 1.04) * a004 + r.zw;
}

float3 SampleProceduralSkyIbl(float3 dir, float roughness, float3 sunDir, float3 sunCol) {
    float3 sky = (dir.y >= 0.0)
        ? lerp(uSkyHorizon.rgb, uSkyTop.rgb, pow(saturate(dir.y), lerp(0.55, 1.0, roughness)))
        : lerp(uSkyHorizon.rgb, uGroundColor.rgb, pow(saturate(-dir.y), 0.65));
    float sunAlign = max(dot(dir, sunDir), 0.0);
    float sunExp = lerp(128.0, 4.0, roughness * roughness);
    float sunLobe = pow(sunAlign, sunExp) * (1.0 - roughness * 0.82) * 0.65;
    return sky + sunCol * sunLobe;
}

float3 HashEntityColor(uint2 id) {
    if (id.x == 0u && id.y == 0u) return float3(0.14, 0.15, 0.18);
    uint h = id.x ^ id.y;
    h = (h ^ 61u) ^ (h >> 16u);
    h = h + (h << 3u);
    h = h ^ (h >> 4u);
    h = h * 0x27d4eb2du;
    h = h ^ (h >> 15u);
    return float3(
        0.25 + 0.72 * float(h & 0xFFu) / 255.0,
        0.25 + 0.72 * float((h >> 8u) & 0xFFu) / 255.0,
        0.25 + 0.72 * float((h >> 16u) & 0xFFu) / 255.0);
}

struct PSOut {
    float4 color    : SV_Target0;
    uint2  entityId : SV_Target1;
};

PSOut PSMain(VSOut i) {
    PSOut o;
    int mode = int(uEnvParams.z + 0.5);
    float4 baseCol = saturate(i.color * uBaseColor);
    if (uHasTextures.x > 0.5) {
        baseCol *= tBaseColor.Sample(sBaseColor, i.uv);
    }
    if (uMatParams.w > 0.5 && baseCol.a <= 0.01) {
        discard;
    }

    float3 N = normalize(i.worldNormal);
    bool packedSprite = (uPostFlags.y > 0.5);
    if (packedSprite) {
        if (uHasTextures.y > 0.5) {
            float4 nta = tNormal.Sample(sNormal, i.uv);
            float2 nxy = nta.rg * 2.0 - 1.0;
            float nz = sqrt(saturate(1.0 - dot(nxy, nxy)));
            N = normalize(float3(nxy.x, nxy.y, nz));
            float maskW = nta.b * saturate(uSpriteMaskTint.w);
            if (maskW > 0.005) {
                float luma = clamp(dot(baseCol.rgb, float3(0.299, 0.587, 0.114)), 0.28, 1.0);
                float3 tinted = saturate(uSpriteMaskTint.rgb * (luma * 1.45));
                baseCol.rgb = lerp(baseCol.rgb, tinted, maskW);
            }
            baseCol.rgb *= (0.72 + 0.28 * nta.a);
            float relief = clamp(0.84 + 0.26 * dot(N, normalize(float3(-0.35, 0.55, 0.76))), 0.70, 1.16);
            baseCol.rgb = saturate(baseCol.rgb * relief);
        } else if (uSpriteMaskTint.w > 0.005) {
            baseCol.rgb = lerp(baseCol.rgb, saturate(baseCol.rgb * uSpriteMaskTint.rgb), saturate(uSpriteMaskTint.w));
        }
    } else if (uHasTextures.y > 0.5) {
        float3 mapN = tNormal.Sample(sNormal, i.uv).xyz * 2.0 - 1.0;
        N = PerturbNormal(N, i.worldPos, i.uv, mapN);
    }

    if (mode == 3) {
        o.color = float4(N * 0.5 + 0.5, 1.0);
        o.entityId = uEntityId.xy;
        return o;
    }
    if (mode == 4) {
        o.color = float4(HashEntityColor(uEntityId.xy), 1.0);
        o.entityId = uEntityId.xy;
        return o;
    }

    float3 emissiveSrgb = uEmissiveColor.rgb;
    if (packedSprite) {
        if (uHasTextures.w > 0.5) {
            float4 se = tEmissive.Sample(sEmissive, i.uv);
            float spec = pow(max(dot(N, normalize(float3(-0.25, 0.45, 0.86))), 0.0), 16.0) * se.r * 0.28;
            emissiveSrgb += se.gba * 0.75 + float3(spec, spec, spec);
        }
    } else if (uHasTextures.w > 0.5) {
        float3 eTex = tEmissive.Sample(sEmissive, i.uv).rgb;
        float eMag = max(emissiveSrgb.r, max(emissiveSrgb.g, emissiveSrgb.b));
        emissiveSrgb = (eMag > 0.001) ? (emissiveSrgb * eTex) : eTex;
    }

    bool hdrLinearOut = (uPostFlags.x > 0.5);
    if (mode == 1 || mode == 2 || uMatParams.z > 0.5) {
        if (hdrLinearOut) {
            float3 linBase = pow(max(saturate(baseCol.rgb), 1e-5), 2.2);
            float3 linEm = pow(max(emissiveSrgb, 0.0), 2.2);
            o.color = float4(linBase + linEm, baseCol.a);
        } else {
            o.color = float4(saturate(baseCol.rgb + emissiveSrgb), baseCol.a);
        }
        o.entityId = uEntityId.xy;
        return o;
    }

    float metallic = saturate(uMatParams.x);
    float roughness = clamp(uMatParams.y, 0.06, 1.0);
    if (uHasTextures.z > 0.5) {
        float4 mrSample = tMetRough.Sample(sMetRough, i.uv);
        roughness = clamp(roughness * mrSample.g, 0.06, 1.0);
        metallic = saturate(metallic * mrSample.b);
    }

    bool doTonemap = (uEnvParams.y > 0.5);
    float3 albedoLin = doTonemap ? pow(max(saturate(baseCol.rgb), 1e-5), 2.2) : baseCol.rgb;
    float3 emissiveLin = doTonemap ? pow(max(emissiveSrgb, 1e-5), 2.2) : emissiveSrgb;
    if (emissiveSrgb.r <= 0.0001 && emissiveSrgb.g <= 0.0001 && emissiveSrgb.b <= 0.0001) {
        emissiveLin = float3(0.0, 0.0, 0.0);
    }

    float3 V = normalize(uCameraPos.xyz - i.worldPos);
    float3 L = normalize(uLightDir.xyz);
    float shadow = ComputeShadowPcf(i.lightSpacePos, i.lightSpacePos1, N, L);

    float3 dirRad = uLightColorInt.rgb * uLightColorInt.w * (1.0 - shadow * 0.85);
    float3 Lo = float3(0.0, 0.0, 0.0);
    if (uToonParams.x > 0.5) {
        float rawNdl = max(dot(N, L), 0.0) * (1.0 - shadow * 0.85);
        float steps = max(uToonParams.y, 2.0);
        float cel = floor(rawNdl * steps + 0.35) / steps;
        float ndv = max(dot(N, V), 0.001);
        float rim = pow(saturate(1.0 - ndv), 3.0) * uToonParams.z * saturate(rawNdl + 0.25);
        float3 H = normalize(V + L);
        float toonSpec = smoothstep(0.92, 0.96, pow(max(dot(N, H), 0.0), lerp(64.0, 8.0, roughness))) * (1.0 - roughness) * 0.35;
        Lo = (albedoLin * (0.25 + 0.85 * cel) + rim + toonSpec) * uLightColorInt.rgb * uLightColorInt.w;
    } else {
        Lo = EvalPbrDirect(N, V, L, dirRad, albedoLin, metallic, roughness);
    }

    int ptCount = int(uLightCounts.x + 0.5);
    for (int pi = 0; pi < ptCount && pi < 8; ++pi) {
        float3 toL = uPointPosRange[pi].xyz - i.worldPos;
        float dist = length(toL);
        float range = max(uPointPosRange[pi].w, 0.01);
        if (dist < range) {
            float ratio = saturate(dist / range);
            float r4 = ratio * ratio * ratio * ratio;
            float win = saturate(1.0 - r4);
            float atten = (win * win) / (dist * dist + 0.5);
            float3 pRad = uPointColorInt[pi].rgb * uPointColorInt[pi].w * atten;
            Lo += EvalPbrDirect(N, V, toL / max(dist, 0.0001), pRad, albedoLin, metallic, roughness);
        }
    }

    int spCount = int(uLightCounts.y + 0.5);
    for (int si = 0; si < spCount && si < 4; ++si) {
        float3 toL = uSpotPosRange[si].xyz - i.worldPos;
        float dist = length(toL);
        float range = max(uSpotPosRange[si].w, 0.01);
        if (dist < range) {
            float3 Ldir = toL / max(dist, 0.0001);
            float cosTheta = dot(-Ldir, normalize(uSpotDirInner[si].xyz));
            float innerCos = uSpotDirInner[si].w;
            float outerCos = uSpotOuterCos[si].x;
            float spot = smoothstep(outerCos, max(innerCos, outerCos + 0.001), cosTheta);
            if (spot > 0.001) {
                float ratio = saturate(dist / range);
                float r4 = ratio * ratio * ratio * ratio;
                float win = saturate(1.0 - r4);
                float atten = ((win * win) / (dist * dist + 0.5)) * spot;
                float3 sRad = uSpotColorInt[si].rgb * uSpotColorInt[si].w * atten;
                Lo += EvalPbrDirect(N, V, Ldir, sRad, albedoLin, metallic, roughness);
            }
        }
    }

    float hemi = saturate(N.y * 0.5 + 0.5);
    float3 skyTopLin = doTonemap ? pow(max(uSkyTop.rgb, 1e-5), 2.2) : uSkyTop.rgb;
    float3 skyHorLin = doTonemap ? pow(max(uSkyHorizon.rgb, 1e-5), 2.2) : uSkyHorizon.rgb;
    float3 groundLin = doTonemap ? pow(max(uGroundColor.rgb, 1e-5), 2.2) : uGroundColor.rgb;
    float3 envAmb = lerp(groundLin, lerp(skyHorLin, skyTopLin, hemi), hemi);
    float iblMul = max(uToonParams.w, 0.0);
    float3 ambCol = lerp(uAmbient.rgb, envAmb, 0.45) * iblMul;
    float3 diffuseIbl = ambCol * (0.65 + 0.45 * hemi) * albedoLin * (1.0 - metallic * 0.88);

    float NdotV = max(dot(N, V), 0.001);
    float3 R = reflect(-V, N);
    float3 F0 = lerp(float3(0.04, 0.04, 0.04), albedoLin, metallic);
    float2 brdf = EnvBrdfKaris(roughness, NdotV);
    float3 prefilteredEnv = SampleProceduralSkyIbl(R, roughness, L, uLightColorInt.rgb * min(uLightColorInt.w, 2.0));
    if (doTonemap) {
        prefilteredEnv = pow(max(prefilteredEnv, 1e-5), 2.2);
    }
    float3 specIbl = prefilteredEnv * (F0 * brdf.x + brdf.y) * iblMul;

    float3 color = diffuseIbl + specIbl + Lo + emissiveLin;

    if (uFogColorDensity.w > 0.0001) {
        float camDist = length(uCameraPos.xyz - i.worldPos);
        float fogExp = camDist * uFogColorDensity.w;
        float fogF = saturate(exp(-(fogExp * fogExp)));
        float3 fogLin = doTonemap ? pow(max(saturate(uFogColorDensity.rgb), 1e-5), 2.2) : uFogColorDensity.rgb;
        color = lerp(fogLin, color, fogF);
    }

    if (!hdrLinearOut) {
        if (doTonemap) {
            color = AcesFilmic(color * max(uEnvParams.x, 0.01));
            color = pow(max(saturate(color), 1e-6), 1.0 / 2.2);
        } else {
            color = saturate(color);
        }
    }

    o.color = float4(color, baseCol.a);
    o.entityId = uEntityId.xy;
    return o;
}
)HLSL";

constexpr const char* kD3DPostHlsl = R"HLSL(
cbuffer PostCb : register(b0) {
    float4 uParams0;   // x=exposure, y=bloomThreshold, z=bloomIntensity, w=enableBloom
    float4 uParams1;   // x=enableSsao, y=ssaoIntensity, z=enableFxaa, w=ssaoRadius
    float4 uTexelSize; // x=invW, y=invH, z=invBloomW, w=invBloomH
    float4 uExtra;     // x=enableTonemap, y=time
};

Texture2D<float4> tHdrScene : register(t0);
Texture2D<float4> tBloom    : register(t1);
Texture2D<float>  tDepth    : register(t2);

SamplerState sLinearClamp : register(s0);
SamplerState sPointClamp  : register(s1);

struct VSOut {
    float4 pos : SV_Position;
    float2 uv  : TEXCOORD0;
};

VSOut VSMain(uint vid : SV_VertexID) {
    VSOut o;
    float2 p = float2(float((vid & 1u) << 2u) - 1.0, float((vid & 2u) << 1u) - 1.0);
    o.uv = float2(p.x * 0.5 + 0.5, 0.5 - p.y * 0.5);
    o.pos = float4(p, 0.0, 1.0);
    return o;
}

float3 AcesFilmicPost(float3 x) {
    return saturate((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14));
}

float4 PSBloomPrefilter(VSOut i) : SV_Target0 {
    float2 d = uTexelSize.xy;
    float3 c0 = tHdrScene.SampleLevel(sLinearClamp, i.uv + float2(-d.x, -d.y), 0.0).rgb;
    float3 c1 = tHdrScene.SampleLevel(sLinearClamp, i.uv + float2( d.x, -d.y), 0.0).rgb;
    float3 c2 = tHdrScene.SampleLevel(sLinearClamp, i.uv + float2(-d.x,  d.y), 0.0).rgb;
    float3 c3 = tHdrScene.SampleLevel(sLinearClamp, i.uv + float2( d.x,  d.y), 0.0).rgb;
    float3 c = max((c0 + c1 + c2 + c3) * 0.25, 0.0);
    float br = max(c.r, max(c.g, c.b));
    float thr = max(uParams0.y, 0.05);
    float knee = thr * 0.5;
    float soft = clamp(br - thr + knee, 0.0, 2.0 * knee);
    soft = (soft * soft) / max(4.0 * knee, 1e-4);
    float contrib = max(soft, br - thr) / max(br, 1e-4);
    return float4(c * contrib, 1.0);
}

float4 PSBloomBlur(VSOut i) : SV_Target0 {
    float2 d = uTexelSize.zw * 1.5;
    float3 sum = tHdrScene.SampleLevel(sLinearClamp, i.uv, 0.0).rgb * 4.0;
    sum += tHdrScene.SampleLevel(sLinearClamp, i.uv + float2(-d.x, -d.y), 0.0).rgb * 2.0;
    sum += tHdrScene.SampleLevel(sLinearClamp, i.uv + float2( d.x, -d.y), 0.0).rgb * 2.0;
    sum += tHdrScene.SampleLevel(sLinearClamp, i.uv + float2(-d.x,  d.y), 0.0).rgb * 2.0;
    sum += tHdrScene.SampleLevel(sLinearClamp, i.uv + float2( d.x,  d.y), 0.0).rgb * 2.0;
    sum += tHdrScene.SampleLevel(sLinearClamp, i.uv + float2(-2.0 * d.x, 0.0), 0.0).rgb;
    sum += tHdrScene.SampleLevel(sLinearClamp, i.uv + float2( 2.0 * d.x, 0.0), 0.0).rgb;
    sum += tHdrScene.SampleLevel(sLinearClamp, i.uv + float2(0.0, -2.0 * d.y), 0.0).rgb;
    sum += tHdrScene.SampleLevel(sLinearClamp, i.uv + float2(0.0,  2.0 * d.y), 0.0).rgb;
    return float4(sum / 16.0, 1.0);
}

float ComputePairedDepthSsao(float2 uv) {
    if (uParams1.x < 0.5 || uParams1.y <= 0.001) return 1.0;
    float dC = tDepth.SampleLevel(sPointClamp, uv, 0.0);
    if (dC >= 0.9995) return 1.0;
    float2 rad = uTexelSize.xy * clamp(uParams1.w * 8.0, 1.5, 14.0);
    const float2 dirs[4] = {
        float2(1.0, 0.0),
        float2(0.0, 1.0),
        float2(0.7071, 0.7071),
        float2(-0.7071, 0.7071)
    };
    float occ = 0.0;
    [unroll]
    for (int k = 0; k < 4; ++k) {
        float2 off = dirs[k] * rad * (1.0 + 0.35 * float(k));
        float dP = tDepth.SampleLevel(sPointClamp, saturate(uv + off), 0.0);
        float dM = tDepth.SampleLevel(sPointClamp, saturate(uv - off), 0.0);
        float avgD = 0.5 * (dP + dM);
        float diff = dC - avgD;
        float rangeOk = smoothstep(0.035, 0.002, abs(dP - dC)) * smoothstep(0.035, 0.002, abs(dM - dC));
        occ += saturate((diff - 0.00025) * 420.0) * rangeOk;
    }
    return saturate(1.0 - (occ * 0.25) * uParams1.y);
}

float3 MapHdrToSrgb(float3 hdrLin, float ao) {
    float3 c = max(hdrLin, 0.0) * ao;
    if (uExtra.x > 0.5) {
        c = AcesFilmicPost(c * max(uParams0.x, 0.01));
        return pow(max(saturate(c), 1e-6), 1.0 / 2.2);
    }
    return saturate(c);
}

float LumaSrgb(float3 c) {
    return dot(c, float3(0.299, 0.587, 0.114));
}

float4 PSComposite(VSOut i) : SV_Target0 {
    float ao = ComputePairedDepthSsao(i.uv);
    float3 bloomAdd = (uParams0.w > 0.5)
        ? (tBloom.SampleLevel(sLinearClamp, i.uv, 0.0).rgb * max(uParams0.z, 0.0))
        : float3(0.0, 0.0, 0.0);

    float3 hdrC = tHdrScene.SampleLevel(sLinearClamp, i.uv, 0.0).rgb;
    float3 colC = MapHdrToSrgb(hdrC + bloomAdd / max(ao, 0.25), ao);
    if (uParams1.z < 0.5) {
        return float4(colC, 1.0);
    }

    float2 px = uTexelSize.xy;
    float3 colN = MapHdrToSrgb(tHdrScene.SampleLevel(sLinearClamp, i.uv + float2(0.0, -px.y), 0.0).rgb + bloomAdd, ao);
    float3 colS = MapHdrToSrgb(tHdrScene.SampleLevel(sLinearClamp, i.uv + float2(0.0,  px.y), 0.0).rgb + bloomAdd, ao);
    float3 colW = MapHdrToSrgb(tHdrScene.SampleLevel(sLinearClamp, i.uv + float2(-px.x, 0.0), 0.0).rgb + bloomAdd, ao);
    float3 colE = MapHdrToSrgb(tHdrScene.SampleLevel(sLinearClamp, i.uv + float2( px.x, 0.0), 0.0).rgb + bloomAdd, ao);

    float lumM = LumaSrgb(colC);
    float lumN = LumaSrgb(colN);
    float lumS = LumaSrgb(colS);
    float lumW = LumaSrgb(colW);
    float lumE = LumaSrgb(colE);
    float lumMin = min(lumM, min(min(lumN, lumS), min(lumW, lumE)));
    float lumMax = max(lumM, max(max(lumN, lumS), max(lumW, lumE)));
    float contrast = lumMax - lumMin;
    if (contrast < max(0.05, lumMax * 0.125)) {
        return float4(colC, 1.0);
    }

    float2 dir = float2(-((lumN + lumS) - 2.0 * lumM), ((lumW + lumE) - 2.0 * lumM));
    float dirReduce = max((lumN + lumS + lumW + lumE) * 0.03125, 1e-4);
    float rcpDirMin = 1.0 / (min(abs(dir.x), abs(dir.y)) + dirReduce);
    dir = clamp(dir * rcpDirMin, float2(-4.0, -4.0), float2(4.0, 4.0)) * px;

    float3 rgbA = 0.5 * (
        MapHdrToSrgb(tHdrScene.SampleLevel(sLinearClamp, i.uv + dir * (1.0 / 3.0 - 0.5), 0.0).rgb + bloomAdd, ao) +
        MapHdrToSrgb(tHdrScene.SampleLevel(sLinearClamp, i.uv + dir * (2.0 / 3.0 - 0.5), 0.0).rgb + bloomAdd, ao));
    float3 rgbB = rgbA * 0.5 + 0.25 * (
        MapHdrToSrgb(tHdrScene.SampleLevel(sLinearClamp, i.uv + dir * -0.5, 0.0).rgb + bloomAdd, ao) +
        MapHdrToSrgb(tHdrScene.SampleLevel(sLinearClamp, i.uv + dir *  0.5, 0.0).rgb + bloomAdd, ao));
    float lumB = LumaSrgb(rgbB);
    float3 fxaaOut = (lumB < lumMin || lumB > lumMax) ? rgbA : rgbB;
    return float4(lerp(colC, fxaaOut, 0.75), 1.0);
}
)HLSL";

constexpr const char* kD3DLineHlsl = R"HLSL(
cbuffer LineCb : register(b0) {
    row_major float4x4 uViewProj;
};

struct VSIn {
    float3 pos   : POSITION;
    float4 color : COLOR0;
    uint2  id    : BLENDINDICES0;
};

struct VSOut {
    float4 pos                : SV_Position;
    float4 color              : COLOR0;
    nointerpolation uint2 id  : BLENDINDICES0;
};

VSOut VSMain(VSIn i) {
    VSOut o;
    o.color = i.color;
    o.id = i.id;
    float4 c = mul(uViewProj, float4(i.pos, 1.0));
    c.z = c.z * 0.5 + c.w * 0.5;
    o.pos = c;
    return o;
}

struct PSOut {
    float4 color    : SV_Target0;
    uint2  entityId : SV_Target1;
};

PSOut PSMain(VSOut i) {
    if (i.color.a <= 0.005) discard;
    PSOut o;
    o.color = i.color;
    o.entityId = i.id;
    return o;
}
)HLSL";

bool CompileHlslBlob(const char* source, const char* entryPoint, const char* targetProfile, ID3DBlob** outBlob) noexcept {
    if (!source || !entryPoint || !targetProfile || !outBlob) return false;
    *outBlob = nullptr;
    ID3DBlob* errBlob = nullptr;
    const HRESULT hr = D3DCompile(
        source,
        std::strlen(source),
        nullptr,
        nullptr,
        nullptr,
        entryPoint,
        targetProfile,
        D3DCOMPILE_OPTIMIZATION_LEVEL3,
        0u,
        outBlob,
        &errBlob);
    SafeReleaseCom(errBlob);
    return SUCCEEDED(hr) && (*outBlob != nullptr);
}

void UploadDynamicConstantBuffer(ID3D11DeviceContext* ctx, ID3D11Buffer* buf, const void* data, std::size_t bytes) noexcept {
    if (!ctx || !buf || !data) return;
    D3D11_MAPPED_SUBRESOURCE mapped{};
    if (SUCCEEDED(ctx->Map(buf, 0u, D3D11_MAP_WRITE_DISCARD, 0u, &mapped)) && mapped.pData) {
        std::memcpy(mapped.pData, data, bytes);
        ctx->Unmap(buf, 0u);
    }
}

} // namespace
#endif // _WIN32

struct LightRhiTarget::D3D11PipelineState {
#ifdef _WIN32
    ID3D11Device* device = nullptr;
    ID3D11DeviceContext* ctx = nullptr;

    ID3D11Texture2D* colorTex = nullptr;
    ID3D11RenderTargetView* colorRtv = nullptr;
    ID3D11ShaderResourceView* colorSrv = nullptr;
    HANDLE colorSharedHandle = nullptr;

    ID3D11Texture2D* hdrColorTex = nullptr;
    ID3D11RenderTargetView* hdrColorRtv = nullptr;
    ID3D11ShaderResourceView* hdrColorSrv = nullptr;

    ID3D11Texture2D* bloomTexA = nullptr;
    ID3D11RenderTargetView* bloomRtvA = nullptr;
    ID3D11ShaderResourceView* bloomSrvA = nullptr;
    ID3D11Texture2D* bloomTexB = nullptr;
    ID3D11RenderTargetView* bloomRtvB = nullptr;
    ID3D11ShaderResourceView* bloomSrvB = nullptr;
    std::uint32_t bloomW = 0u;
    std::uint32_t bloomH = 0u;

    ID3D11Texture2D* pickTex = nullptr;
    ID3D11RenderTargetView* pickRtv = nullptr;

    ID3D11Texture2D* depthTex = nullptr;
    ID3D11DepthStencilView* depthDsv = nullptr;
    ID3D11ShaderResourceView* depthSrv = nullptr;

    ID3D11Texture2D* shadowTex = nullptr;
    ID3D11DepthStencilView* shadowDsv = nullptr;
    ID3D11ShaderResourceView* shadowSrv = nullptr;

    ID3D11Texture2D* stagingColorTex = nullptr;
    std::uint32_t stagingColorW = 0u;
    std::uint32_t stagingColorH = 0u;

    ID3D11Texture2D* stagingPickTex = nullptr;
    std::uint32_t stagingPickW = 0u;
    std::uint32_t stagingPickH = 0u;

    ID3D11Texture2D* whiteTex = nullptr;
    ID3D11ShaderResourceView* whiteSrv = nullptr;

    ID3D11VertexShader* skyVs = nullptr;
    ID3D11PixelShader* skyPs = nullptr;
    ID3D11Buffer* skyCb = nullptr;

    ID3D11VertexShader* shadowVs = nullptr;
    ID3D11VertexShader* skinnedShadowVs = nullptr;
    ID3D11Buffer* shadowCb = nullptr;

    ID3D11VertexShader* meshVs = nullptr;
    ID3D11VertexShader* skinnedMeshVs = nullptr;
    ID3D11PixelShader* meshPs = nullptr;
    ID3D11InputLayout* meshLayout = nullptr;
    ID3D11InputLayout* skinnedMeshLayout = nullptr;
    ID3D11Buffer* meshCb = nullptr;
    ID3D11Buffer* skinCb = nullptr;

    ID3D11VertexShader* postVs = nullptr;
    ID3D11PixelShader* bloomPrefilterPs = nullptr;
    ID3D11PixelShader* bloomBlurPs = nullptr;
    ID3D11PixelShader* postCompositePs = nullptr;
    ID3D11Buffer* postCb = nullptr;

    ID3D11VertexShader* lineVs = nullptr;
    ID3D11PixelShader* linePs = nullptr;
    ID3D11InputLayout* lineLayout = nullptr;
    ID3D11Buffer* lineCb = nullptr;
    ID3D11Buffer* lineVb = nullptr;
    std::size_t lineVbCapBytes = 0u;

    ID3D11Buffer* dynMeshVb = nullptr;
    std::size_t dynMeshVbCapBytes = 0u;
    ID3D11Buffer* dynMeshIb = nullptr;
    std::size_t dynMeshIbCapBytes = 0u;
    ID3D11Buffer* dynSkinVb = nullptr;
    std::size_t dynSkinVbCapBytes = 0u;
    std::vector<CachedD3DMesh> meshCache;

    ID3D11RasterizerState* rsCullBack = nullptr;
    ID3D11RasterizerState* rsCullNone = nullptr;
    ID3D11RasterizerState* rsWireframe = nullptr;
    ID3D11RasterizerState* rsShadow = nullptr;

    ID3D11DepthStencilState* dssDisabled = nullptr;
    ID3D11DepthStencilState* dssDepthLessWrite = nullptr;
    ID3D11DepthStencilState* dssDepthLessReadOnly = nullptr;
    ID3D11DepthStencilState* dssDepthLequalReadOnly = nullptr;

    ID3D11BlendState* bsOpaque = nullptr;
    ID3D11BlendState* bsAlpha = nullptr;

    ID3D11SamplerState* samplers[4] = {}; // [linear*2 + wrap]
    ID3D11SamplerState* shadowSampler = nullptr;

    bool inHdrScenePass = false;
    bool hasLineViewProj = false;
    FloatMat4 lineViewProj{};
    std::vector<D3DLineVertex> depthLines;
    std::vector<D3DLineVertex> overlayLines;
    std::vector<D3DLineBatchRun> lineRuns;

    D3DSavedContextState shadowSavedState{};
    D3DSavedContextState frameSavedState{};

    void ReleaseAttachments() noexcept {
        colorSharedHandle = nullptr;
        inHdrScenePass = false;
        SafeReleaseCom(colorSrv);
        SafeReleaseCom(colorRtv);
        SafeReleaseCom(colorTex);
        SafeReleaseCom(hdrColorSrv);
        SafeReleaseCom(hdrColorRtv);
        SafeReleaseCom(hdrColorTex);
        SafeReleaseCom(bloomSrvA);
        SafeReleaseCom(bloomRtvA);
        SafeReleaseCom(bloomTexA);
        SafeReleaseCom(bloomSrvB);
        SafeReleaseCom(bloomRtvB);
        SafeReleaseCom(bloomTexB);
        bloomW = 0u;
        bloomH = 0u;
        SafeReleaseCom(pickRtv);
        SafeReleaseCom(pickTex);
        SafeReleaseCom(depthSrv);
        SafeReleaseCom(depthDsv);
        SafeReleaseCom(depthTex);
        SafeReleaseCom(stagingColorTex);
        stagingColorW = 0u;
        stagingColorH = 0u;
        SafeReleaseCom(stagingPickTex);
        stagingPickW = 0u;
        stagingPickH = 0u;
    }

    ~D3D11PipelineState() noexcept {
        shadowSavedState.ReleaseCaptured();
        frameSavedState.ReleaseCaptured();
        ReleaseAttachments();
        for (auto& cm : meshCache) {
            SafeReleaseCom(cm.vb);
            SafeReleaseCom(cm.ib);
        }
        meshCache.clear();
        SafeReleaseCom(dynSkinVb);
        SafeReleaseCom(dynMeshVb);
        SafeReleaseCom(dynMeshIb);
        SafeReleaseCom(lineVb);
        SafeReleaseCom(lineCb);
        SafeReleaseCom(lineLayout);
        SafeReleaseCom(linePs);
        SafeReleaseCom(lineVs);
        SafeReleaseCom(postCb);
        SafeReleaseCom(postCompositePs);
        SafeReleaseCom(bloomBlurPs);
        SafeReleaseCom(bloomPrefilterPs);
        SafeReleaseCom(postVs);
        SafeReleaseCom(skinCb);
        SafeReleaseCom(meshCb);
        SafeReleaseCom(skinnedMeshLayout);
        SafeReleaseCom(meshLayout);
        SafeReleaseCom(meshPs);
        SafeReleaseCom(skinnedMeshVs);
        SafeReleaseCom(meshVs);
        SafeReleaseCom(shadowCb);
        SafeReleaseCom(skinnedShadowVs);
        SafeReleaseCom(shadowVs);
        SafeReleaseCom(skyCb);
        SafeReleaseCom(skyPs);
        SafeReleaseCom(skyVs);
        SafeReleaseCom(shadowSrv);
        SafeReleaseCom(shadowDsv);
        SafeReleaseCom(shadowTex);
        SafeReleaseCom(whiteSrv);
        SafeReleaseCom(whiteTex);
        SafeReleaseCom(rsCullBack);
        SafeReleaseCom(rsCullNone);
        SafeReleaseCom(rsWireframe);
        SafeReleaseCom(rsShadow);
        SafeReleaseCom(dssDisabled);
        SafeReleaseCom(dssDepthLessWrite);
        SafeReleaseCom(dssDepthLessReadOnly);
        SafeReleaseCom(dssDepthLequalReadOnly);
        SafeReleaseCom(bsOpaque);
        SafeReleaseCom(bsAlpha);
        for (auto*& s : samplers) SafeReleaseCom(s);
        SafeReleaseCom(shadowSampler);
        SafeReleaseCom(ctx);
        SafeReleaseCom(device);
    }
#else
    int unused = 0;
#endif
};

void* LightRhiTarget::D3D11ColorSrv() const noexcept {
#ifdef _WIN32
    return d3d11_ ? static_cast<void*>(d3d11_->colorSrv) : nullptr;
#else
    return nullptr;
#endif
}

void* LightRhiTarget::D3D11SharedTextureHandle() const noexcept {
#ifdef _WIN32
    return d3d11_ ? static_cast<void*>(d3d11_->colorSharedHandle) : nullptr;
#else
    return nullptr;
#endif
}

bool LightRhiTarget::TryResizeD3D11Attachments(std::uint32_t newWidth, std::uint32_t newHeight) {
#ifdef _WIN32
    if (!d3d11_ || !d3d11_->device || newWidth == 0u || newHeight == 0u) {
        return false;
    }
    ID3D11Device* dev = d3d11_->device;
    if (d3d11_->ctx) {
        ID3D11ShaderResourceView* nullSrvs[5] = {};
        d3d11_->ctx->PSSetShaderResources(0u, 5u, nullSrvs);
    }
    d3d11_->ReleaseAttachments();

    D3D11_TEXTURE2D_DESC colDesc{};
    colDesc.Width = newWidth;
    colDesc.Height = newHeight;
    colDesc.MipLevels = 1u;
    colDesc.ArraySize = 1u;
    colDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    colDesc.SampleDesc.Count = 1u;
    colDesc.Usage = D3D11_USAGE_DEFAULT;
    colDesc.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
    colDesc.MiscFlags = D3D11_RESOURCE_MISC_SHARED;
    HRESULT colHr = dev->CreateTexture2D(&colDesc, nullptr, &d3d11_->colorTex);
    if (FAILED(colHr)) {
        colDesc.MiscFlags = 0u;
        colHr = dev->CreateTexture2D(&colDesc, nullptr, &d3d11_->colorTex);
    }
    if (FAILED(colHr) ||
        FAILED(dev->CreateRenderTargetView(d3d11_->colorTex, nullptr, &d3d11_->colorRtv)) ||
        FAILED(dev->CreateShaderResourceView(d3d11_->colorTex, nullptr, &d3d11_->colorSrv))) {
        d3d11_->ReleaseAttachments();
        return false;
    }
    if ((colDesc.MiscFlags & D3D11_RESOURCE_MISC_SHARED) != 0u && d3d11_->colorTex != nullptr) {
        IDXGIResource* dxgiRes = nullptr;
        if (SUCCEEDED(d3d11_->colorTex->QueryInterface(__uuidof(IDXGIResource), reinterpret_cast<void**>(&dxgiRes))) && dxgiRes) {
            HANDLE sharedH = nullptr;
            if (SUCCEEDED(dxgiRes->GetSharedHandle(&sharedH))) {
                d3d11_->colorSharedHandle = sharedH;
            }
            dxgiRes->Release();
        }
    }

    D3D11_TEXTURE2D_DESC pickDesc = colDesc;
    pickDesc.MiscFlags = 0u;
    pickDesc.Format = DXGI_FORMAT_R32G32_UINT;
    pickDesc.BindFlags = D3D11_BIND_RENDER_TARGET;
    if (FAILED(dev->CreateTexture2D(&pickDesc, nullptr, &d3d11_->pickTex)) ||
        FAILED(dev->CreateRenderTargetView(d3d11_->pickTex, nullptr, &d3d11_->pickRtv))) {
        d3d11_->ReleaseAttachments();
        return false;
    }

    // HDR R16G16B16A16_FLOAT scene target + Half-Res Dual-Pass Bloom targets
    D3D11_TEXTURE2D_DESC hdrDesc = colDesc;
    hdrDesc.MiscFlags = 0u;
    hdrDesc.Format = DXGI_FORMAT_R16G16B16A16_FLOAT;
    hdrDesc.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
    if (SUCCEEDED(dev->CreateTexture2D(&hdrDesc, nullptr, &d3d11_->hdrColorTex))) {
        if (FAILED(dev->CreateRenderTargetView(d3d11_->hdrColorTex, nullptr, &d3d11_->hdrColorRtv)) ||
            FAILED(dev->CreateShaderResourceView(d3d11_->hdrColorTex, nullptr, &d3d11_->hdrColorSrv))) {
            SafeReleaseCom(d3d11_->hdrColorSrv);
            SafeReleaseCom(d3d11_->hdrColorRtv);
            SafeReleaseCom(d3d11_->hdrColorTex);
        }
    }

    d3d11_->bloomW = std::max<std::uint32_t>(1u, newWidth / 2u);
    d3d11_->bloomH = std::max<std::uint32_t>(1u, newHeight / 2u);
    D3D11_TEXTURE2D_DESC bloomDesc = hdrDesc;
    bloomDesc.Width = d3d11_->bloomW;
    bloomDesc.Height = d3d11_->bloomH;
    if (d3d11_->hdrColorRtv != nullptr &&
        SUCCEEDED(dev->CreateTexture2D(&bloomDesc, nullptr, &d3d11_->bloomTexA)) &&
        SUCCEEDED(dev->CreateRenderTargetView(d3d11_->bloomTexA, nullptr, &d3d11_->bloomRtvA)) &&
        SUCCEEDED(dev->CreateShaderResourceView(d3d11_->bloomTexA, nullptr, &d3d11_->bloomSrvA)) &&
        SUCCEEDED(dev->CreateTexture2D(&bloomDesc, nullptr, &d3d11_->bloomTexB)) &&
        SUCCEEDED(dev->CreateRenderTargetView(d3d11_->bloomTexB, nullptr, &d3d11_->bloomRtvB)) &&
        SUCCEEDED(dev->CreateShaderResourceView(d3d11_->bloomTexB, nullptr, &d3d11_->bloomSrvB))) {
        // Ready for HDR Dual-Pass Bloom
    } else {
        SafeReleaseCom(d3d11_->bloomSrvA); SafeReleaseCom(d3d11_->bloomRtvA); SafeReleaseCom(d3d11_->bloomTexA);
        SafeReleaseCom(d3d11_->bloomSrvB); SafeReleaseCom(d3d11_->bloomRtvB); SafeReleaseCom(d3d11_->bloomTexB);
    }

    // Typeless DepthStencil so SSAO can bind R24_UNORM_X8_TYPELESS SRV
    D3D11_TEXTURE2D_DESC depthDesc = colDesc;
    depthDesc.MiscFlags = 0u;
    depthDesc.Format = DXGI_FORMAT_R24G8_TYPELESS;
    depthDesc.BindFlags = D3D11_BIND_DEPTH_STENCIL | D3D11_BIND_SHADER_RESOURCE;
    if (SUCCEEDED(dev->CreateTexture2D(&depthDesc, nullptr, &d3d11_->depthTex))) {
        D3D11_DEPTH_STENCIL_VIEW_DESC dsvDesc{};
        dsvDesc.Format = DXGI_FORMAT_D24_UNORM_S8_UINT;
        dsvDesc.ViewDimension = D3D11_DSV_DIMENSION_TEXTURE2D;
        D3D11_SHADER_RESOURCE_VIEW_DESC dsrvDesc{};
        dsrvDesc.Format = DXGI_FORMAT_R24_UNORM_X8_TYPELESS;
        dsrvDesc.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
        dsrvDesc.Texture2D.MipLevels = 1u;
        if (FAILED(dev->CreateDepthStencilView(d3d11_->depthTex, &dsvDesc, &d3d11_->depthDsv))) {
            d3d11_->ReleaseAttachments();
            return false;
        }
        (void)dev->CreateShaderResourceView(d3d11_->depthTex, &dsrvDesc, &d3d11_->depthSrv);
    } else {
        depthDesc.Format = DXGI_FORMAT_D24_UNORM_S8_UINT;
        depthDesc.BindFlags = D3D11_BIND_DEPTH_STENCIL;
        if (FAILED(dev->CreateTexture2D(&depthDesc, nullptr, &d3d11_->depthTex)) ||
            FAILED(dev->CreateDepthStencilView(d3d11_->depthTex, nullptr, &d3d11_->depthDsv))) {
            d3d11_->ReleaseAttachments();
            return false;
        }
    }

    return true;
#else
    (void)newWidth;
    (void)newHeight;
    return false;
#endif
}

bool LightRhiTarget::TryInitD3D11Target(void* externalDevice, void* externalImmediateContext) {
#ifdef _WIN32
    DestroyD3D11Target();
    auto* st = new D3D11PipelineState();

    if (externalDevice != nullptr) {
        st->device = static_cast<ID3D11Device*>(externalDevice);
        st->device->AddRef();
        if (externalImmediateContext != nullptr) {
            st->ctx = static_cast<ID3D11DeviceContext*>(externalImmediateContext);
            st->ctx->AddRef();
        } else {
            st->device->GetImmediateContext(&st->ctx);
        }
    } else {
        const D3D_FEATURE_LEVEL levels[] = {
            D3D_FEATURE_LEVEL_11_1,
            D3D_FEATURE_LEVEL_11_0,
            D3D_FEATURE_LEVEL_10_1,
            D3D_FEATURE_LEVEL_10_0};
        D3D_FEATURE_LEVEL chosen{};
        HRESULT hr = D3D11CreateDevice(
            nullptr,
            D3D_DRIVER_TYPE_HARDWARE,
            nullptr,
            D3D11_CREATE_DEVICE_BGRA_SUPPORT,
            levels,
            static_cast<UINT>(std::size(levels)),
            D3D11_SDK_VERSION,
            &st->device,
            &chosen,
            &st->ctx);
        if (FAILED(hr)) {
            hr = D3D11CreateDevice(
                nullptr,
                D3D_DRIVER_TYPE_WARP,
                nullptr,
                D3D11_CREATE_DEVICE_BGRA_SUPPORT,
                levels,
                static_cast<UINT>(std::size(levels)),
                D3D11_SDK_VERSION,
                &st->device,
                &chosen,
                &st->ctx);
        }
        if (FAILED(hr) || !st->device || !st->ctx) {
            delete st;
            return false;
        }
    }

    ID3D11Device* dev = st->device;
    D3DSavedContextState initGuard;
    initGuard.Capture(st->ctx);

    auto makeDynamicCb = [&](UINT byteWidth, ID3D11Buffer** outBuf) -> bool {
        D3D11_BUFFER_DESC bd{};
        bd.ByteWidth = byteWidth;
        bd.Usage = D3D11_USAGE_DYNAMIC;
        bd.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
        bd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
        return SUCCEEDED(dev->CreateBuffer(&bd, nullptr, outBuf));
    };

    ID3DBlob* skyVsBlob = nullptr;
    ID3DBlob* skyPsBlob = nullptr;
    ID3DBlob* shadowVsBlob = nullptr;
    ID3DBlob* skinnedShadowVsBlob = nullptr;
    ID3DBlob* meshVsBlob = nullptr;
    ID3DBlob* skinnedMeshVsBlob = nullptr;
    ID3DBlob* meshPsBlob = nullptr;
    ID3DBlob* postVsBlob = nullptr;
    ID3DBlob* bloomPrefilterPsBlob = nullptr;
    ID3DBlob* bloomBlurPsBlob = nullptr;
    ID3DBlob* postCompositePsBlob = nullptr;
    ID3DBlob* lineVsBlob = nullptr;
    ID3DBlob* linePsBlob = nullptr;

    const bool shadersCompiled =
        CompileHlslBlob(kD3DSkyHlsl, "VSMain", "vs_4_0", &skyVsBlob) &&
        CompileHlslBlob(kD3DSkyHlsl, "PSMain", "ps_4_0", &skyPsBlob) &&
        CompileHlslBlob(kD3DShadowHlsl, "VSMain", "vs_4_0", &shadowVsBlob) &&
        CompileHlslBlob(kD3DShadowHlsl, "VSMainSkinned", "vs_4_0", &skinnedShadowVsBlob) &&
        CompileHlslBlob(kD3DMeshHlsl, "VSMain", "vs_4_0", &meshVsBlob) &&
        CompileHlslBlob(kD3DMeshHlsl, "VSMainSkinned", "vs_4_0", &skinnedMeshVsBlob) &&
        CompileHlslBlob(kD3DMeshHlsl, "PSMain", "ps_4_0", &meshPsBlob) &&
        CompileHlslBlob(kD3DPostHlsl, "VSMain", "vs_4_0", &postVsBlob) &&
        CompileHlslBlob(kD3DPostHlsl, "PSBloomPrefilter", "ps_4_0", &bloomPrefilterPsBlob) &&
        CompileHlslBlob(kD3DPostHlsl, "PSBloomBlur", "ps_4_0", &bloomBlurPsBlob) &&
        CompileHlslBlob(kD3DPostHlsl, "PSComposite", "ps_4_0", &postCompositePsBlob) &&
        CompileHlslBlob(kD3DLineHlsl, "VSMain", "vs_4_0", &lineVsBlob) &&
        CompileHlslBlob(kD3DLineHlsl, "PSMain", "ps_4_0", &linePsBlob);

    bool pipelineOk = shadersCompiled;
    if (pipelineOk) {
        pipelineOk =
            SUCCEEDED(dev->CreateVertexShader(skyVsBlob->GetBufferPointer(), skyVsBlob->GetBufferSize(), nullptr, &st->skyVs)) &&
            SUCCEEDED(dev->CreatePixelShader(skyPsBlob->GetBufferPointer(), skyPsBlob->GetBufferSize(), nullptr, &st->skyPs)) &&
            SUCCEEDED(dev->CreateVertexShader(shadowVsBlob->GetBufferPointer(), shadowVsBlob->GetBufferSize(), nullptr, &st->shadowVs)) &&
            SUCCEEDED(dev->CreateVertexShader(skinnedShadowVsBlob->GetBufferPointer(), skinnedShadowVsBlob->GetBufferSize(), nullptr, &st->skinnedShadowVs)) &&
            SUCCEEDED(dev->CreateVertexShader(meshVsBlob->GetBufferPointer(), meshVsBlob->GetBufferSize(), nullptr, &st->meshVs)) &&
            SUCCEEDED(dev->CreateVertexShader(skinnedMeshVsBlob->GetBufferPointer(), skinnedMeshVsBlob->GetBufferSize(), nullptr, &st->skinnedMeshVs)) &&
            SUCCEEDED(dev->CreatePixelShader(meshPsBlob->GetBufferPointer(), meshPsBlob->GetBufferSize(), nullptr, &st->meshPs)) &&
            SUCCEEDED(dev->CreateVertexShader(postVsBlob->GetBufferPointer(), postVsBlob->GetBufferSize(), nullptr, &st->postVs)) &&
            SUCCEEDED(dev->CreatePixelShader(bloomPrefilterPsBlob->GetBufferPointer(), bloomPrefilterPsBlob->GetBufferSize(), nullptr, &st->bloomPrefilterPs)) &&
            SUCCEEDED(dev->CreatePixelShader(bloomBlurPsBlob->GetBufferPointer(), bloomBlurPsBlob->GetBufferSize(), nullptr, &st->bloomBlurPs)) &&
            SUCCEEDED(dev->CreatePixelShader(postCompositePsBlob->GetBufferPointer(), postCompositePsBlob->GetBufferSize(), nullptr, &st->postCompositePs)) &&
            SUCCEEDED(dev->CreateVertexShader(lineVsBlob->GetBufferPointer(), lineVsBlob->GetBufferSize(), nullptr, &st->lineVs)) &&
            SUCCEEDED(dev->CreatePixelShader(linePsBlob->GetBufferPointer(), linePsBlob->GetBufferSize(), nullptr, &st->linePs));
    }

    if (pipelineOk) {
        const D3D11_INPUT_ELEMENT_DESC meshElems[] = {
            {"POSITION", 0u, DXGI_FORMAT_R32G32B32_FLOAT, 0u, static_cast<UINT>(offsetof(RhiVertex, px)), D3D11_INPUT_PER_VERTEX_DATA, 0u},
            {"NORMAL",   0u, DXGI_FORMAT_R32G32B32_FLOAT, 0u, static_cast<UINT>(offsetof(RhiVertex, nx)), D3D11_INPUT_PER_VERTEX_DATA, 0u},
            {"TEXCOORD", 0u, DXGI_FORMAT_R32G32_FLOAT,    0u, static_cast<UINT>(offsetof(RhiVertex, u)),  D3D11_INPUT_PER_VERTEX_DATA, 0u},
            {"COLOR",    0u, DXGI_FORMAT_R32G32B32A32_FLOAT, 0u, static_cast<UINT>(offsetof(RhiVertex, r)), D3D11_INPUT_PER_VERTEX_DATA, 0u},
        };
        const D3D11_INPUT_ELEMENT_DESC skinnedMeshElems[] = {
            {"POSITION",     0u, DXGI_FORMAT_R32G32B32_FLOAT,    0u, static_cast<UINT>(offsetof(RhiVertex, px)),               D3D11_INPUT_PER_VERTEX_DATA, 0u},
            {"NORMAL",       0u, DXGI_FORMAT_R32G32B32_FLOAT,    0u, static_cast<UINT>(offsetof(RhiVertex, nx)),               D3D11_INPUT_PER_VERTEX_DATA, 0u},
            {"TEXCOORD",     0u, DXGI_FORMAT_R32G32_FLOAT,       0u, static_cast<UINT>(offsetof(RhiVertex, u)),                D3D11_INPUT_PER_VERTEX_DATA, 0u},
            {"COLOR",        0u, DXGI_FORMAT_R32G32B32A32_FLOAT, 0u, static_cast<UINT>(offsetof(RhiVertex, r)),                D3D11_INPUT_PER_VERTEX_DATA, 0u},
            {"BLENDINDICES", 0u, DXGI_FORMAT_R16G16B16A16_UINT,  1u, static_cast<UINT>(offsetof(RhiSkinInfluence, joints)),    D3D11_INPUT_PER_VERTEX_DATA, 0u},
            {"BLENDWEIGHT",  0u, DXGI_FORMAT_R32G32B32A32_FLOAT, 1u, static_cast<UINT>(offsetof(RhiSkinInfluence, weights)),   D3D11_INPUT_PER_VERTEX_DATA, 0u},
        };
        const D3D11_INPUT_ELEMENT_DESC lineElems[] = {
            {"POSITION",     0u, DXGI_FORMAT_R32G32B32_FLOAT,    0u, static_cast<UINT>(offsetof(D3DLineVertex, px)),   D3D11_INPUT_PER_VERTEX_DATA, 0u},
            {"COLOR",        0u, DXGI_FORMAT_R32G32B32A32_FLOAT, 0u, static_cast<UINT>(offsetof(D3DLineVertex, r)),    D3D11_INPUT_PER_VERTEX_DATA, 0u},
            {"BLENDINDICES", 0u, DXGI_FORMAT_R32G32_UINT,        0u, static_cast<UINT>(offsetof(D3DLineVertex, idLo)), D3D11_INPUT_PER_VERTEX_DATA, 0u},
        };
        pipelineOk =
            SUCCEEDED(dev->CreateInputLayout(meshElems, 4u, meshVsBlob->GetBufferPointer(), meshVsBlob->GetBufferSize(), &st->meshLayout)) &&
            SUCCEEDED(dev->CreateInputLayout(skinnedMeshElems, 6u, skinnedMeshVsBlob->GetBufferPointer(), skinnedMeshVsBlob->GetBufferSize(), &st->skinnedMeshLayout)) &&
            SUCCEEDED(dev->CreateInputLayout(lineElems, 3u, lineVsBlob->GetBufferPointer(), lineVsBlob->GetBufferSize(), &st->lineLayout));
    }

    SafeReleaseCom(skyVsBlob);
    SafeReleaseCom(skyPsBlob);
    SafeReleaseCom(shadowVsBlob);
    SafeReleaseCom(skinnedShadowVsBlob);
    SafeReleaseCom(meshVsBlob);
    SafeReleaseCom(skinnedMeshVsBlob);
    SafeReleaseCom(meshPsBlob);
    SafeReleaseCom(postVsBlob);
    SafeReleaseCom(bloomPrefilterPsBlob);
    SafeReleaseCom(bloomBlurPsBlob);
    SafeReleaseCom(postCompositePsBlob);
    SafeReleaseCom(lineVsBlob);
    SafeReleaseCom(linePsBlob);

    if (pipelineOk) {
        pipelineOk =
            makeDynamicCb(sizeof(D3DSkyCb), &st->skyCb) &&
            makeDynamicCb(sizeof(D3DShadowCb), &st->shadowCb) &&
            makeDynamicCb(sizeof(D3DMeshCb), &st->meshCb) &&
            makeDynamicCb(sizeof(D3DSkinCb), &st->skinCb) &&
            makeDynamicCb(sizeof(D3DPostCb), &st->postCb) &&
            makeDynamicCb(sizeof(D3DLineCb), &st->lineCb);
    }

    // 1x1 White Default Texture
    if (pipelineOk) {
        const std::uint8_t whitePx[4] = {255u, 255u, 255u, 255u};
        D3D11_TEXTURE2D_DESC td{};
        td.Width = 1u;
        td.Height = 1u;
        td.MipLevels = 1u;
        td.ArraySize = 1u;
        td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
        td.SampleDesc.Count = 1u;
        td.Usage = D3D11_USAGE_IMMUTABLE;
        td.BindFlags = D3D11_BIND_SHADER_RESOURCE;
        D3D11_SUBRESOURCE_DATA initData{whitePx, 4u, 4u};
        pipelineOk =
            SUCCEEDED(dev->CreateTexture2D(&td, &initData, &st->whiteTex)) &&
            SUCCEEDED(dev->CreateShaderResourceView(st->whiteTex, nullptr, &st->whiteSrv));
    }

    // 4096x2048 2-Cascade CSM Shadow Map Depth Atlas + DSV + SRV
    if (pipelineOk) {
        D3D11_TEXTURE2D_DESC sd{};
        sd.Width = kD3DShadowMapRes * kMaxRhiShadowCascades;
        sd.Height = kD3DShadowMapRes;
        sd.MipLevels = 1u;
        sd.ArraySize = 1u;
        sd.Format = DXGI_FORMAT_R32_TYPELESS;
        sd.SampleDesc.Count = 1u;
        sd.Usage = D3D11_USAGE_DEFAULT;
        sd.BindFlags = D3D11_BIND_DEPTH_STENCIL | D3D11_BIND_SHADER_RESOURCE;
        D3D11_DEPTH_STENCIL_VIEW_DESC dsvDesc{};
        dsvDesc.Format = DXGI_FORMAT_D32_FLOAT;
        dsvDesc.ViewDimension = D3D11_DSV_DIMENSION_TEXTURE2D;
        D3D11_SHADER_RESOURCE_VIEW_DESC srvDesc{};
        srvDesc.Format = DXGI_FORMAT_R32_FLOAT;
        srvDesc.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
        srvDesc.Texture2D.MipLevels = 1u;
        pipelineOk =
            SUCCEEDED(dev->CreateTexture2D(&sd, nullptr, &st->shadowTex)) &&
            SUCCEEDED(dev->CreateDepthStencilView(st->shadowTex, &dsvDesc, &st->shadowDsv)) &&
            SUCCEEDED(dev->CreateShaderResourceView(st->shadowTex, &srvDesc, &st->shadowSrv));
    }

    // Rasterizer, DepthStencil, Blend & Sampler States
    if (pipelineOk) {
        D3D11_RASTERIZER_DESC rd{};
        rd.FillMode = D3D11_FILL_SOLID;
        rd.CullMode = D3D11_CULL_BACK;
        rd.FrontCounterClockwise = TRUE;
        rd.DepthClipEnable = TRUE;
        pipelineOk = SUCCEEDED(dev->CreateRasterizerState(&rd, &st->rsCullBack));

        rd.CullMode = D3D11_CULL_NONE;
        pipelineOk = pipelineOk && SUCCEEDED(dev->CreateRasterizerState(&rd, &st->rsCullNone));

        rd.FillMode = D3D11_FILL_WIREFRAME;
        pipelineOk = pipelineOk && SUCCEEDED(dev->CreateRasterizerState(&rd, &st->rsWireframe));

        D3D11_RASTERIZER_DESC srd{};
        srd.FillMode = D3D11_FILL_SOLID;
        srd.CullMode = D3D11_CULL_NONE;
        srd.FrontCounterClockwise = TRUE;
        srd.DepthClipEnable = TRUE;
        pipelineOk = pipelineOk && SUCCEEDED(dev->CreateRasterizerState(&srd, &st->rsShadow));

        D3D11_DEPTH_STENCIL_DESC dsd{};
        dsd.DepthEnable = FALSE;
        dsd.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO;
        dsd.DepthFunc = D3D11_COMPARISON_ALWAYS;
        pipelineOk = pipelineOk && SUCCEEDED(dev->CreateDepthStencilState(&dsd, &st->dssDisabled));

        dsd.DepthEnable = TRUE;
        dsd.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL;
        dsd.DepthFunc = D3D11_COMPARISON_LESS;
        pipelineOk = pipelineOk && SUCCEEDED(dev->CreateDepthStencilState(&dsd, &st->dssDepthLessWrite));

        dsd.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO;
        dsd.DepthFunc = D3D11_COMPARISON_LESS;
        pipelineOk = pipelineOk && SUCCEEDED(dev->CreateDepthStencilState(&dsd, &st->dssDepthLessReadOnly));

        dsd.DepthFunc = D3D11_COMPARISON_LESS_EQUAL;
        pipelineOk = pipelineOk && SUCCEEDED(dev->CreateDepthStencilState(&dsd, &st->dssDepthLequalReadOnly));

        D3D11_BLEND_DESC bdOpaque{};
        bdOpaque.IndependentBlendEnable = TRUE;
        bdOpaque.RenderTarget[0].BlendEnable = FALSE;
        bdOpaque.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
        bdOpaque.RenderTarget[1].BlendEnable = FALSE;
        bdOpaque.RenderTarget[1].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
        pipelineOk = pipelineOk && SUCCEEDED(dev->CreateBlendState(&bdOpaque, &st->bsOpaque));

        D3D11_BLEND_DESC bdAlpha = bdOpaque;
        bdAlpha.RenderTarget[0].BlendEnable = TRUE;
        bdAlpha.RenderTarget[0].SrcBlend = D3D11_BLEND_SRC_ALPHA;
        bdAlpha.RenderTarget[0].DestBlend = D3D11_BLEND_INV_SRC_ALPHA;
        bdAlpha.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
        bdAlpha.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE;
        bdAlpha.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_INV_SRC_ALPHA;
        bdAlpha.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
        pipelineOk = pipelineOk && SUCCEEDED(dev->CreateBlendState(&bdAlpha, &st->bsAlpha));

        for (int lin = 0; lin <= 1; ++lin) {
            for (int wrap = 0; wrap <= 1; ++wrap) {
                D3D11_SAMPLER_DESC samp{};
                samp.Filter = lin ? D3D11_FILTER_MIN_MAG_MIP_LINEAR : D3D11_FILTER_MIN_MAG_MIP_POINT;
                const D3D11_TEXTURE_ADDRESS_MODE addr = wrap ? D3D11_TEXTURE_ADDRESS_WRAP : D3D11_TEXTURE_ADDRESS_CLAMP;
                samp.AddressU = addr;
                samp.AddressV = addr;
                samp.AddressW = addr;
                samp.MaxLOD = D3D11_FLOAT32_MAX;
                pipelineOk = pipelineOk && SUCCEEDED(dev->CreateSamplerState(&samp, &st->samplers[lin * 2 + wrap]));
            }
        }

        D3D11_SAMPLER_DESC shSamp{};
        shSamp.Filter = D3D11_FILTER_MIN_MAG_MIP_POINT;
        shSamp.AddressU = D3D11_TEXTURE_ADDRESS_BORDER;
        shSamp.AddressV = D3D11_TEXTURE_ADDRESS_BORDER;
        shSamp.AddressW = D3D11_TEXTURE_ADDRESS_BORDER;
        shSamp.BorderColor[0] = 1.0f;
        shSamp.BorderColor[1] = 1.0f;
        shSamp.BorderColor[2] = 1.0f;
        shSamp.BorderColor[3] = 1.0f;
        shSamp.MaxLOD = D3D11_FLOAT32_MAX;
        pipelineOk = pipelineOk && SUCCEEDED(dev->CreateSamplerState(&shSamp, &st->shadowSampler));
    }

    d3d11_ = st;
    if (!pipelineOk || !TryResizeD3D11Attachments(width_, height_)) {
        initGuard.Restore(st->ctx);
        DestroyD3D11Target();
        return false;
    }

    // Upload any pre-existing CPU texture records
    for (auto& [h, rec] : textures_) {
        (void)h;
        if (!rec.rgba.empty()) UploadD3D11TextureRecord(rec, rec.rgba.data());
    }

    initGuard.Restore(st->ctx);
    return true;
#else
    (void)externalDevice;
    (void)externalImmediateContext;
    return false;
#endif
}

void LightRhiTarget::DestroyD3D11Target() noexcept {
#ifdef _WIN32
    if (d3d11_ != nullptr) {
        delete d3d11_;
        d3d11_ = nullptr;
    }
#endif
}

void LightRhiTarget::UploadD3D11TextureRecord(CpuTextureRecord& rec, const std::uint8_t* rgbaPixels) {
#ifdef _WIN32
    DestroyD3D11TextureRecord(rec);
    if (!d3d11_ || !d3d11_->device || rec.width == 0u || rec.height == 0u || !rgbaPixels) {
        return;
    }
    D3D11_TEXTURE2D_DESC td{};
    td.Width = rec.width;
    td.Height = rec.height;
    td.MipLevels = 1u;
    td.ArraySize = 1u;
    td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    td.SampleDesc.Count = 1u;
    td.Usage = D3D11_USAGE_DEFAULT;
    td.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    D3D11_SUBRESOURCE_DATA sub{};
    sub.pSysMem = rgbaPixels;
    sub.SysMemPitch = rec.width * 4u;
    ID3D11Texture2D* tex = nullptr;
    ID3D11ShaderResourceView* srv = nullptr;
    if (SUCCEEDED(d3d11_->device->CreateTexture2D(&td, &sub, &tex)) &&
        SUCCEEDED(d3d11_->device->CreateShaderResourceView(tex, nullptr, &srv))) {
        rec.d3dTexture2D = tex;
        rec.d3dSrv = srv;
    } else {
        SafeReleaseCom(srv);
        SafeReleaseCom(tex);
    }
#else
    (void)rec;
    (void)rgbaPixels;
#endif
}

bool LightRhiTarget::UpdateD3D11TextureRecord(CpuTextureRecord& rec, const std::uint8_t* rgbaPixels) {
#ifdef _WIN32
    if (!d3d11_ || !d3d11_->ctx || !rec.d3dTexture2D || !rgbaPixels || rec.width == 0u || rec.height == 0u) {
        return false;
    }
    d3d11_->ctx->UpdateSubresource(
        static_cast<ID3D11Texture2D*>(rec.d3dTexture2D),
        0u,
        nullptr,
        rgbaPixels,
        rec.width * 4u,
        0u);
    return true;
#else
    (void)rec;
    (void)rgbaPixels;
    return false;
#endif
}

void LightRhiTarget::DestroyD3D11TextureRecord(CpuTextureRecord& rec) noexcept {
#ifdef _WIN32
    if (rec.d3dSrv != nullptr) {
        static_cast<ID3D11ShaderResourceView*>(rec.d3dSrv)->Release();
        rec.d3dSrv = nullptr;
    }
    if (rec.d3dTexture2D != nullptr) {
        static_cast<ID3D11Texture2D*>(rec.d3dTexture2D)->Release();
        rec.d3dTexture2D = nullptr;
    }
#else
    (void)rec;
#endif
}

static bool EnsureDynamicBufferCapacityD3D(
    void* devVoid,
    void** ioBufVoid,
    std::size_t& ioCapBytes,
    std::size_t requiredBytes,
    unsigned int bindFlags) noexcept {
#ifdef _WIN32
    auto* dev = static_cast<ID3D11Device*>(devVoid);
    auto** ioBuf = reinterpret_cast<ID3D11Buffer**>(ioBufVoid);
    if (!dev || !ioBuf || requiredBytes == 0u) return false;
    if (*ioBuf != nullptr && ioCapBytes >= requiredBytes) {
        return true;
    }
    SafeReleaseCom(*ioBuf);
    const std::size_t allocBytes = std::max<std::size_t>(requiredBytes * 2u, 4096u);
    D3D11_BUFFER_DESC bd{};
    bd.ByteWidth = static_cast<UINT>(allocBytes);
    bd.Usage = D3D11_USAGE_DYNAMIC;
    bd.BindFlags = bindFlags;
    bd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    if (SUCCEEDED(dev->CreateBuffer(&bd, nullptr, ioBuf))) {
        ioCapBytes = allocBytes;
        return true;
    }
    ioCapBytes = 0u;
    return false;
#else
    (void)devVoid; (void)ioBufVoid; (void)ioCapBytes; (void)requiredBytes; (void)bindFlags;
    return false;
#endif
}

void LightRhiTarget::BeginD3D11ShadowPass() {
#ifdef _WIN32
    if (!d3d11_ || !d3d11_->ctx || !d3d11_->shadowDsv) return;
    ID3D11DeviceContext* ctx = d3d11_->ctx;
    if (!d3d11_->shadowSavedState.valid) {
        d3d11_->shadowSavedState.Capture(ctx);
    }
    shadowMapRes_ = kD3DShadowMapRes;
    ID3D11ShaderResourceView* nullSrv = nullptr;
    ctx->PSSetShaderResources(4u, 1u, &nullSrv);
    ctx->OMSetRenderTargets(0u, nullptr, d3d11_->shadowDsv);
    if (activeShadowCascade_ == 0u) {
        ctx->ClearDepthStencilView(d3d11_->shadowDsv, D3D11_CLEAR_DEPTH, 1.0f, 0u);
    }

    D3D11_VIEWPORT vp{};
    vp.TopLeftX = static_cast<FLOAT>(activeShadowCascade_ * kD3DShadowMapRes);
    vp.TopLeftY = 0.0f;
    vp.Width = static_cast<FLOAT>(kD3DShadowMapRes);
    vp.Height = static_cast<FLOAT>(kD3DShadowMapRes);
    vp.MinDepth = 0.0f;
    vp.MaxDepth = 1.0f;
    ctx->RSSetViewports(1u, &vp);
    ctx->RSSetState(d3d11_->rsShadow);
    ctx->OMSetDepthStencilState(d3d11_->dssDepthLessWrite, 0u);
    ctx->OMSetBlendState(d3d11_->bsOpaque, nullptr, 0xFFFFFFFFu);
    ctx->IASetInputLayout(d3d11_->meshLayout);
    ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ctx->VSSetShader(d3d11_->shadowVs, nullptr, 0u);
    ctx->PSSetShader(nullptr, nullptr, 0u);
    ctx->VSSetConstantBuffers(0u, 1u, &d3d11_->shadowCb);
#endif
}

void LightRhiTarget::DrawD3D11ShadowCaster(
    const RhiVertex* vertices,
    std::size_t vertexCount,
    const std::uint32_t* indices,
    std::size_t indexCount,
    const FloatMat4& modelMatrix) {
#ifdef _WIN32
    if (!d3d11_ || !d3d11_->ctx || !d3d11_->device) return;
    ID3D11DeviceContext* ctx = d3d11_->ctx;

    D3DShadowCb cb{};
    cb.model = modelMatrix;
    cb.lightViewProj = (activeShadowCascade_ == 0u) ? lightViewProj_ : lightViewProjCascade1_;
    UploadDynamicConstantBuffer(ctx, d3d11_->shadowCb, &cb, sizeof(cb));
    ctx->IASetInputLayout(d3d11_->meshLayout);
    ctx->VSSetShader(d3d11_->shadowVs, nullptr, 0u);

    ID3D11Buffer* vb = nullptr;
    ID3D11Buffer* ib = nullptr;
    const std::uintptr_t vPtr = reinterpret_cast<std::uintptr_t>(vertices);
    const std::uintptr_t iPtr = reinterpret_cast<std::uintptr_t>(indices);
    const float checksum = vertices[0].px + vertices[vertexCount - 1u].pz * 13.0f + static_cast<float>(indices[0]);
    for (const auto& cm : d3d11_->meshCache) {
        if (cm.verticesPtr == vPtr && cm.vertexCount == vertexCount &&
            cm.indicesPtr == iPtr && cm.indexCount == indexCount &&
            cm.checksum == checksum) {
            vb = cm.vb;
            ib = cm.ib;
            break;
        }
    }
    if (!vb || !ib) {
        const std::size_t vBytes = vertexCount * sizeof(RhiVertex);
        const std::size_t iBytes = indexCount * sizeof(std::uint32_t);
        if (!EnsureDynamicBufferCapacityD3D(d3d11_->device, reinterpret_cast<void**>(&d3d11_->dynMeshVb), d3d11_->dynMeshVbCapBytes, vBytes, D3D11_BIND_VERTEX_BUFFER) ||
            !EnsureDynamicBufferCapacityD3D(d3d11_->device, reinterpret_cast<void**>(&d3d11_->dynMeshIb), d3d11_->dynMeshIbCapBytes, iBytes, D3D11_BIND_INDEX_BUFFER)) {
            return;
        }
        UploadDynamicConstantBuffer(ctx, d3d11_->dynMeshVb, vertices, vBytes);
        UploadDynamicConstantBuffer(ctx, d3d11_->dynMeshIb, indices, iBytes);
        vb = d3d11_->dynMeshVb;
        ib = d3d11_->dynMeshIb;
    }

    const UINT stride = sizeof(RhiVertex);
    const UINT offset = 0u;
    ctx->IASetVertexBuffers(0u, 1u, &vb, &stride, &offset);
    ctx->IASetIndexBuffer(ib, DXGI_FORMAT_R32_UINT, 0u);
    ctx->DrawIndexed(static_cast<UINT>(indexCount), 0u, 0);
#else
    (void)vertices; (void)vertexCount; (void)indices; (void)indexCount; (void)modelMatrix;
#endif
}

void LightRhiTarget::DrawD3D11SkinnedShadowCaster(
    const RhiVertex* vertices,
    const RhiSkinInfluence* skinInfluences,
    std::size_t vertexCount,
    const std::uint32_t* indices,
    std::size_t indexCount,
    const FloatMat4& modelMatrix,
    const FloatMat4* jointMatrices,
    std::size_t jointCount) {
#ifdef _WIN32
    if (!d3d11_ || !d3d11_->ctx || !d3d11_->device || !skinInfluences || !jointMatrices || jointCount == 0u) return;
    ID3D11DeviceContext* ctx = d3d11_->ctx;

    D3DShadowCb cb{};
    cb.model = modelMatrix;
    cb.lightViewProj = (activeShadowCascade_ == 0u) ? lightViewProj_ : lightViewProjCascade1_;
    UploadDynamicConstantBuffer(ctx, d3d11_->shadowCb, &cb, sizeof(cb));

    D3DSkinCb skinCbData{};
    const std::size_t copyJoints = std::min(jointCount, kMaxRhiSkinJoints);
    std::memcpy(skinCbData.joints, jointMatrices, copyJoints * sizeof(FloatMat4));
    for (std::size_t j = copyJoints; j < kMaxRhiSkinJoints; ++j) {
        skinCbData.joints[j] = FloatMat4::Identity();
    }
    UploadDynamicConstantBuffer(ctx, d3d11_->skinCb, &skinCbData, sizeof(skinCbData));

    const std::size_t vBytes = vertexCount * sizeof(RhiVertex);
    const std::size_t sBytes = vertexCount * sizeof(RhiSkinInfluence);
    const std::size_t iBytes = indexCount * sizeof(std::uint32_t);
    if (!EnsureDynamicBufferCapacityD3D(d3d11_->device, reinterpret_cast<void**>(&d3d11_->dynMeshVb), d3d11_->dynMeshVbCapBytes, vBytes, D3D11_BIND_VERTEX_BUFFER) ||
        !EnsureDynamicBufferCapacityD3D(d3d11_->device, reinterpret_cast<void**>(&d3d11_->dynSkinVb), d3d11_->dynSkinVbCapBytes, sBytes, D3D11_BIND_VERTEX_BUFFER) ||
        !EnsureDynamicBufferCapacityD3D(d3d11_->device, reinterpret_cast<void**>(&d3d11_->dynMeshIb), d3d11_->dynMeshIbCapBytes, iBytes, D3D11_BIND_INDEX_BUFFER)) {
        return;
    }
    UploadDynamicConstantBuffer(ctx, d3d11_->dynMeshVb, vertices, vBytes);
    UploadDynamicConstantBuffer(ctx, d3d11_->dynSkinVb, skinInfluences, sBytes);
    UploadDynamicConstantBuffer(ctx, d3d11_->dynMeshIb, indices, iBytes);

    ID3D11Buffer* cbs[2] = {d3d11_->shadowCb, d3d11_->skinCb};
    ctx->VSSetConstantBuffers(0u, 2u, cbs);
    ctx->IASetInputLayout(d3d11_->skinnedMeshLayout);
    ctx->VSSetShader(d3d11_->skinnedShadowVs, nullptr, 0u);

    ID3D11Buffer* vbs[2] = {d3d11_->dynMeshVb, d3d11_->dynSkinVb};
    const UINT strides[2] = {sizeof(RhiVertex), sizeof(RhiSkinInfluence)};
    const UINT offsets[2] = {0u, 0u};
    ctx->IASetVertexBuffers(0u, 2u, vbs, strides, offsets);
    ctx->IASetIndexBuffer(d3d11_->dynMeshIb, DXGI_FORMAT_R32_UINT, 0u);
    ctx->DrawIndexed(static_cast<UINT>(indexCount), 0u, 0);
#else
    (void)vertices; (void)skinInfluences; (void)vertexCount;
    (void)indices; (void)indexCount; (void)modelMatrix; (void)jointMatrices; (void)jointCount;
#endif
}

void LightRhiTarget::EndD3D11ShadowPass() {
#ifdef _WIN32
    if (!d3d11_ || !d3d11_->ctx) return;
    if (d3d11_->shadowSavedState.valid) {
        d3d11_->shadowSavedState.Restore(d3d11_->ctx);
    }
#endif
}

void LightRhiTarget::BeginD3D11Frame(
    float clearTopR, float clearTopG, float clearTopB,
    float clearBottomR, float clearBottomG, float clearBottomB) {
#ifdef _WIN32
    if (!d3d11_ || !d3d11_->ctx || !d3d11_->colorRtv || !d3d11_->pickRtv || !d3d11_->depthDsv) return;
    ID3D11DeviceContext* ctx = d3d11_->ctx;
    if (!d3d11_->frameSavedState.valid) {
        d3d11_->frameSavedState.Capture(ctx);
    }

    d3d11_->depthLines.clear();
    d3d11_->overlayLines.clear();
    d3d11_->lineRuns.clear();
    d3d11_->hasLineViewProj = false;

    // Unbind any SRVs that may still reference colorSrv/depthSrv from UI or previous post-process
    ID3D11ShaderResourceView* nullSrvs[6] = {};
    ctx->PSSetShaderResources(0u, 6u, nullSrvs);

    d3d11_->inHdrScenePass = (
        d3d11_->hdrColorRtv != nullptr &&
        d3d11_->hdrColorSrv != nullptr &&
        d3d11_->postCompositePs != nullptr &&
        env_.enableTonemapping &&
        shadingMode_ == RhiShadingMode::Lit);

    ID3D11RenderTargetView* sceneColorRtv = d3d11_->inHdrScenePass ? d3d11_->hdrColorRtv : d3d11_->colorRtv;
    ID3D11RenderTargetView* rtvs[2] = {sceneColorRtv, d3d11_->pickRtv};
    ctx->OMSetRenderTargets(2u, rtvs, d3d11_->depthDsv);
    ctx->ClearDepthStencilView(d3d11_->depthDsv, D3D11_CLEAR_DEPTH | D3D11_CLEAR_STENCIL, 1.0f, 0u);

    D3D11_VIEWPORT vp{};
    vp.TopLeftX = 0.0f;
    vp.TopLeftY = 0.0f;
    vp.Width = static_cast<FLOAT>(width_);
    vp.Height = static_cast<FLOAT>(height_);
    vp.MinDepth = 0.0f;
    vp.MaxDepth = 1.0f;
    ctx->RSSetViewports(1u, &vp);
    ctx->RSSetState(d3d11_->rsCullNone);
    ctx->OMSetDepthStencilState(d3d11_->dssDisabled, 0u);
    ctx->OMSetBlendState(d3d11_->bsOpaque, nullptr, 0xFFFFFFFFu);

    D3DSkyCb skyCb{};
    if (env_.useProceduralSky) {
        skyCb.topColor[0] = env_.skyTop[0]; skyCb.topColor[1] = env_.skyTop[1]; skyCb.topColor[2] = env_.skyTop[2]; skyCb.topColor[3] = 1.0f;
        skyCb.horizonColor[0] = env_.skyHorizon[0]; skyCb.horizonColor[1] = env_.skyHorizon[1]; skyCb.horizonColor[2] = env_.skyHorizon[2]; skyCb.horizonColor[3] = 1.0f;
        skyCb.bottomColor[0] = env_.groundColor[0]; skyCb.bottomColor[1] = env_.groundColor[1]; skyCb.bottomColor[2] = env_.groundColor[2]; skyCb.bottomColor[3] = 1.0f;
        skyCb.params[0] = 1.0f;
    } else {
        skyCb.topColor[0] = clearTopR; skyCb.topColor[1] = clearTopG; skyCb.topColor[2] = clearTopB; skyCb.topColor[3] = 1.0f;
        skyCb.horizonColor[0] = (clearTopR + clearBottomR) * 0.5f;
        skyCb.horizonColor[1] = (clearTopG + clearBottomG) * 0.5f;
        skyCb.horizonColor[2] = (clearTopB + clearBottomB) * 0.5f;
        skyCb.horizonColor[3] = 1.0f;
        skyCb.bottomColor[0] = clearBottomR; skyCb.bottomColor[1] = clearBottomG; skyCb.bottomColor[2] = clearBottomB; skyCb.bottomColor[3] = 1.0f;
        skyCb.params[0] = 0.0f;
    }
    skyCb.params[1] = d3d11_->inHdrScenePass ? 1.0f : 0.0f;
    UploadDynamicConstantBuffer(ctx, d3d11_->skyCb, &skyCb, sizeof(skyCb));

    ctx->IASetInputLayout(nullptr);
    ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ctx->VSSetShader(d3d11_->skyVs, nullptr, 0u);
    ctx->PSSetShader(d3d11_->skyPs, nullptr, 0u);
    ctx->PSSetConstantBuffers(0u, 1u, &d3d11_->skyCb);
    ctx->Draw(3u, 0u);
#else
    (void)clearTopR; (void)clearTopG; (void)clearTopB;
    (void)clearBottomR; (void)clearBottomG; (void)clearBottomB;
#endif
}

void LightRhiTarget::DrawD3D11IndexedTriangles(
    const RhiVertex* vertices,
    std::size_t vertexCount,
    const std::uint32_t* indices,
    std::size_t indexCount,
    const FloatMat4& modelMatrix,
    const FloatMat4& viewProjMatrix,
    const RhiMaterial& material,
    const RhiDirectionalLight& light,
    float cameraPosX,
    float cameraPosY,
    float cameraPosZ,
    std::uint64_t entityId) {
#ifdef _WIN32
    if (!d3d11_ || !d3d11_->ctx || !d3d11_->device) return;
    ID3D11DeviceContext* ctx = d3d11_->ctx;
    ++drawCalls_;
    triangles_ += static_cast<std::uint32_t>(indexCount / 3u);

    float ldx = -light.dirX;
    float ldy = -light.dirY;
    float ldz = -light.dirZ;
    const float llen = std::sqrt(ldx * ldx + ldy * ldy + ldz * ldz);
    if (llen > kD3DEpsilon) {
        ldx /= llen; ldy /= llen; ldz /= llen;
    } else {
        ldx = 0.3f; ldy = 0.85f; ldz = 0.4f;
    }

    auto resolveTex = [&](RhiTextureHandle h, bool& outHas, ID3D11SamplerState*& outSamp) -> ID3D11ShaderResourceView* {
        if (h != kInvalidRhiTexture) {
            const auto it = textures_.find(h);
            if (it != textures_.end() && it->second.d3dSrv != nullptr) {
                outHas = true;
                const int idx = (it->second.linearFilter ? 2 : 0) + (it->second.repeatWrap ? 1 : 0);
                outSamp = d3d11_->samplers[idx];
                return static_cast<ID3D11ShaderResourceView*>(it->second.d3dSrv);
            }
        }
        outHas = false;
        outSamp = d3d11_->samplers[3];
        return d3d11_->whiteSrv;
    };

    bool hasBase = false, hasNormal = false, hasMetRough = false, hasEmissive = false;
    ID3D11SamplerState* samps[5] = {
        d3d11_->samplers[3], d3d11_->samplers[3], d3d11_->samplers[3], d3d11_->samplers[3], d3d11_->shadowSampler};
    ID3D11ShaderResourceView* srvs[5] = {};
    srvs[0] = resolveTex(material.baseColorTex, hasBase, samps[0]);
    srvs[1] = resolveTex(material.normalTex, hasNormal, samps[1]);
    srvs[2] = resolveTex(material.metallicRoughnessTex, hasMetRough, samps[2]);
    srvs[3] = resolveTex(material.emissiveTex, hasEmissive, samps[3]);
    srvs[4] = d3d11_->shadowSrv;

    const std::array<float, 9> nMat = ComputeNormalMat3x3D3D(modelMatrix);

    D3DMeshCb cb{};
    cb.model = modelMatrix;
    cb.viewProj = viewProjMatrix;
    cb.lightViewProj = lightViewProj_;
    cb.lightViewProjCascade1 = lightViewProjCascade1_;
    cb.normalRow0[0] = nMat[0]; cb.normalRow0[1] = nMat[1]; cb.normalRow0[2] = nMat[2];
    cb.normalRow1[0] = nMat[3]; cb.normalRow1[1] = nMat[4]; cb.normalRow1[2] = nMat[5];
    cb.normalRow2[0] = nMat[6]; cb.normalRow2[1] = nMat[7]; cb.normalRow2[2] = nMat[8];

    cb.baseColor[0] = material.baseColor[0];
    cb.baseColor[1] = material.baseColor[1];
    cb.baseColor[2] = material.baseColor[2];
    cb.baseColor[3] = material.baseColor[3];
    cb.emissiveColor[0] = material.emissiveColor[0];
    cb.emissiveColor[1] = material.emissiveColor[1];
    cb.emissiveColor[2] = material.emissiveColor[2];
    cb.matParams[0] = material.metallic;
    cb.matParams[1] = material.roughness;
    cb.matParams[2] = material.unlit ? 1.0f : 0.0f;
    cb.matParams[3] = material.alphaBlend ? 1.0f : 0.0f;
    cb.toonParams[0] = material.stylizedToon ? 1.0f : 0.0f;
    cb.toonParams[1] = material.toonSteps;
    cb.toonParams[2] = material.rimStrength;
    cb.toonParams[3] = env_.iblIntensity;
    cb.hasTextures[0] = hasBase ? 1.0f : 0.0f;
    cb.hasTextures[1] = hasNormal ? 1.0f : 0.0f;
    cb.hasTextures[2] = hasMetRough ? 1.0f : 0.0f;
    cb.hasTextures[3] = hasEmissive ? 1.0f : 0.0f;

    cb.lightDir[0] = ldx; cb.lightDir[1] = ldy; cb.lightDir[2] = ldz;
    cb.lightColorInt[0] = light.colorR; cb.lightColorInt[1] = light.colorG; cb.lightColorInt[2] = light.colorB; cb.lightColorInt[3] = light.intensity;
    cb.ambient[0] = light.ambientR; cb.ambient[1] = light.ambientG; cb.ambient[2] = light.ambientB;
    cb.cameraPos[0] = cameraPosX; cb.cameraPos[1] = cameraPosY; cb.cameraPos[2] = cameraPosZ;
    cb.entityId[0] = static_cast<std::uint32_t>(entityId & 0xFFFFFFFFull);
    cb.entityId[1] = static_cast<std::uint32_t>((entityId >> 32u) & 0xFFFFFFFFull);
    cb.shadowParams[0] = (light.castShadows && shadowMapValid_) ? 1.0f : 0.0f;
    cb.shadowParams[1] = light.shadowBias;
    cb.shadowParams[2] = 1.0f / static_cast<float>(kD3DShadowMapRes);
    cb.shadowParams[3] = static_cast<float>(shadowCascadeCount_);

    const std::size_t ptCount = std::min(pointLights_.size(), kMaxRhiPointLights);
    const std::size_t spCount = std::min(spotLights_.size(), kMaxRhiSpotLights);
    cb.lightCounts[0] = static_cast<float>(ptCount);
    cb.lightCounts[1] = static_cast<float>(spCount);

    for (std::size_t i = 0u; i < ptCount; ++i) {
        cb.pointPosRange[i][0] = pointLights_[i].posX;
        cb.pointPosRange[i][1] = pointLights_[i].posY;
        cb.pointPosRange[i][2] = pointLights_[i].posZ;
        cb.pointPosRange[i][3] = pointLights_[i].range;
        cb.pointColorInt[i][0] = pointLights_[i].colorR;
        cb.pointColorInt[i][1] = pointLights_[i].colorG;
        cb.pointColorInt[i][2] = pointLights_[i].colorB;
        cb.pointColorInt[i][3] = pointLights_[i].intensity;
    }
    for (std::size_t i = 0u; i < spCount; ++i) {
        const auto& sl = spotLights_[i];
        cb.spotPosRange[i][0] = sl.posX;
        cb.spotPosRange[i][1] = sl.posY;
        cb.spotPosRange[i][2] = sl.posZ;
        cb.spotPosRange[i][3] = sl.range;
        cb.spotDirInner[i][0] = sl.dirX;
        cb.spotDirInner[i][1] = sl.dirY;
        cb.spotDirInner[i][2] = sl.dirZ;
        cb.spotDirInner[i][3] = std::cos(std::clamp(sl.innerConeDeg, 0.5f, 89.0f) * kD3DDegToRad);
        cb.spotColorInt[i][0] = sl.colorR;
        cb.spotColorInt[i][1] = sl.colorG;
        cb.spotColorInt[i][2] = sl.colorB;
        cb.spotColorInt[i][3] = sl.intensity;
        cb.spotOuterCos[i][0] = std::cos(std::clamp(std::max(sl.outerConeDeg, sl.innerConeDeg + 0.5f), 1.0f, 89.5f) * kD3DDegToRad);
    }

    cb.skyTop[0] = env_.skyTop[0]; cb.skyTop[1] = env_.skyTop[1]; cb.skyTop[2] = env_.skyTop[2];
    cb.skyHorizon[0] = env_.skyHorizon[0]; cb.skyHorizon[1] = env_.skyHorizon[1]; cb.skyHorizon[2] = env_.skyHorizon[2];
    cb.groundColor[0] = env_.groundColor[0]; cb.groundColor[1] = env_.groundColor[1]; cb.groundColor[2] = env_.groundColor[2];
    cb.fogColorDensity[0] = env_.fogColor[0]; cb.fogColorDensity[1] = env_.fogColor[1]; cb.fogColorDensity[2] = env_.fogColor[2];
    cb.fogColorDensity[3] = env_.fogDensity;
    cb.envParams[0] = env_.exposure;
    cb.envParams[1] = env_.enableTonemapping ? 1.0f : 0.0f;
    cb.envParams[2] = static_cast<float>(static_cast<int>(shadingMode_));
    cb.envParams[3] = elapsedTime_;
    cb.postFlags[0] = d3d11_->inHdrScenePass ? 1.0f : 0.0f;
    cb.postFlags[1] = material.packedSpriteMaps ? 1.0f : 0.0f;
    cb.spriteMaskTint[0] = material.maskTint[0];
    cb.spriteMaskTint[1] = material.maskTint[1];
    cb.spriteMaskTint[2] = material.maskTint[2];
    cb.spriteMaskTint[3] = material.maskTint[3];

    UploadDynamicConstantBuffer(ctx, d3d11_->meshCb, &cb, sizeof(cb));

    ID3D11RenderTargetView* sceneColorRtv = d3d11_->inHdrScenePass ? d3d11_->hdrColorRtv : d3d11_->colorRtv;
    if (entityId != 0u) {
        ID3D11RenderTargetView* rtvs[2] = {sceneColorRtv, d3d11_->pickRtv};
        ctx->OMSetRenderTargets(2u, rtvs, d3d11_->depthDsv);
    } else {
        ctx->OMSetRenderTargets(1u, &sceneColorRtv, d3d11_->depthDsv);
    }

    if (shadingMode_ == RhiShadingMode::Wireframe) {
        ctx->RSSetState(d3d11_->rsWireframe);
    } else if (material.doubleSided) {
        ctx->RSSetState(d3d11_->rsCullNone);
    } else {
        ctx->RSSetState(d3d11_->rsCullBack);
    }

    if (material.alphaBlend) {
        ctx->OMSetBlendState(d3d11_->bsAlpha, nullptr, 0xFFFFFFFFu);
        ctx->OMSetDepthStencilState(d3d11_->dssDepthLessReadOnly, 0u);
    } else {
        ctx->OMSetBlendState(d3d11_->bsOpaque, nullptr, 0xFFFFFFFFu);
        ctx->OMSetDepthStencilState(d3d11_->dssDepthLessWrite, 0u);
    }

    ctx->IASetInputLayout(d3d11_->meshLayout);
    ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ctx->VSSetShader(d3d11_->meshVs, nullptr, 0u);
    ctx->PSSetShader(d3d11_->meshPs, nullptr, 0u);
    ctx->VSSetConstantBuffers(0u, 1u, &d3d11_->meshCb);
    ctx->PSSetConstantBuffers(0u, 1u, &d3d11_->meshCb);
    ctx->PSSetShaderResources(0u, 5u, srvs);
    ctx->PSSetSamplers(0u, 5u, samps);

    ID3D11Buffer* vb = nullptr;
    ID3D11Buffer* ib = nullptr;
    const std::uintptr_t vPtr = reinterpret_cast<std::uintptr_t>(vertices);
    const std::uintptr_t iPtr = reinterpret_cast<std::uintptr_t>(indices);
    const float checksum = vertices[0].px + vertices[vertexCount - 1u].pz * 13.0f + static_cast<float>(indices[0]);
    if (!material.dynamicGeometry) {
        for (const auto& cm : d3d11_->meshCache) {
            if (cm.verticesPtr == vPtr && cm.vertexCount == vertexCount &&
                cm.indicesPtr == iPtr && cm.indexCount == indexCount &&
                cm.checksum == checksum) {
                vb = cm.vb;
                ib = cm.ib;
                break;
            }
        }
    }

    if (!vb || !ib) {
        const std::size_t vBytes = vertexCount * sizeof(RhiVertex);
        const std::size_t iBytes = indexCount * sizeof(std::uint32_t);
        if (!material.dynamicGeometry && d3d11_->meshCache.size() < 256u) {
            D3D11_BUFFER_DESC vbd{};
            vbd.ByteWidth = static_cast<UINT>(vBytes);
            vbd.Usage = D3D11_USAGE_IMMUTABLE;
            vbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
            D3D11_SUBRESOURCE_DATA vsd{vertices, 0u, 0u};

            D3D11_BUFFER_DESC ibd{};
            ibd.ByteWidth = static_cast<UINT>(iBytes);
            ibd.Usage = D3D11_USAGE_IMMUTABLE;
            ibd.BindFlags = D3D11_BIND_INDEX_BUFFER;
            D3D11_SUBRESOURCE_DATA isd{indices, 0u, 0u};

            CachedD3DMesh cm{};
            cm.verticesPtr = vPtr;
            cm.vertexCount = vertexCount;
            cm.indicesPtr = iPtr;
            cm.indexCount = indexCount;
            cm.checksum = checksum;
            if (SUCCEEDED(d3d11_->device->CreateBuffer(&vbd, &vsd, &cm.vb)) &&
                SUCCEEDED(d3d11_->device->CreateBuffer(&ibd, &isd, &cm.ib))) {
                vb = cm.vb;
                ib = cm.ib;
                d3d11_->meshCache.push_back(cm);
            } else {
                SafeReleaseCom(cm.vb);
                SafeReleaseCom(cm.ib);
            }
        }
        if (!vb || !ib) {
            if (!EnsureDynamicBufferCapacityD3D(d3d11_->device, reinterpret_cast<void**>(&d3d11_->dynMeshVb), d3d11_->dynMeshVbCapBytes, vBytes, D3D11_BIND_VERTEX_BUFFER) ||
                !EnsureDynamicBufferCapacityD3D(d3d11_->device, reinterpret_cast<void**>(&d3d11_->dynMeshIb), d3d11_->dynMeshIbCapBytes, iBytes, D3D11_BIND_INDEX_BUFFER)) {
                return;
            }
            UploadDynamicConstantBuffer(ctx, d3d11_->dynMeshVb, vertices, vBytes);
            UploadDynamicConstantBuffer(ctx, d3d11_->dynMeshIb, indices, iBytes);
            vb = d3d11_->dynMeshVb;
            ib = d3d11_->dynMeshIb;
        }
    }

    const UINT stride = sizeof(RhiVertex);
    const UINT offset = 0u;
    ctx->IASetVertexBuffers(0u, 1u, &vb, &stride, &offset);
    ctx->IASetIndexBuffer(ib, DXGI_FORMAT_R32_UINT, 0u);
    ctx->DrawIndexed(static_cast<UINT>(indexCount), 0u, 0);
#else
    (void)vertices; (void)vertexCount; (void)indices; (void)indexCount;
    (void)modelMatrix; (void)viewProjMatrix; (void)material; (void)light;
    (void)cameraPosX; (void)cameraPosY; (void)cameraPosZ; (void)entityId;
#endif
}

void LightRhiTarget::DrawD3D11SkinnedIndexedTriangles(
    const RhiVertex* vertices,
    const RhiSkinInfluence* skinInfluences,
    std::size_t vertexCount,
    const std::uint32_t* indices,
    std::size_t indexCount,
    const FloatMat4& modelMatrix,
    const FloatMat4& viewProjMatrix,
    const RhiMaterial& material,
    const RhiDirectionalLight& light,
    float cameraPosX,
    float cameraPosY,
    float cameraPosZ,
    std::uint64_t entityId,
    const FloatMat4* jointMatrices,
    std::size_t jointCount) {
#ifdef _WIN32
    if (!d3d11_ || !d3d11_->ctx || !d3d11_->device || !skinInfluences || !jointMatrices || jointCount == 0u) return;
    ID3D11DeviceContext* ctx = d3d11_->ctx;
    ++drawCalls_;
    triangles_ += static_cast<std::uint32_t>(indexCount / 3u);

    float ldx = -light.dirX, ldy = -light.dirY, ldz = -light.dirZ;
    const float llen = std::sqrt(ldx * ldx + ldy * ldy + ldz * ldz);
    if (llen > kD3DEpsilon) { ldx /= llen; ldy /= llen; ldz /= llen; }
    else { ldx = 0.3f; ldy = 0.85f; ldz = 0.4f; }

    auto resolveTex = [&](RhiTextureHandle h, bool& outHas, ID3D11SamplerState*& outSamp) -> ID3D11ShaderResourceView* {
        if (h != kInvalidRhiTexture) {
            const auto it = textures_.find(h);
            if (it != textures_.end() && it->second.d3dSrv != nullptr) {
                outHas = true;
                const int idx = (it->second.linearFilter ? 2 : 0) + (it->second.repeatWrap ? 1 : 0);
                outSamp = d3d11_->samplers[idx];
                return static_cast<ID3D11ShaderResourceView*>(it->second.d3dSrv);
            }
        }
        outHas = false;
        outSamp = d3d11_->samplers[3];
        return d3d11_->whiteSrv;
    };

    bool hasBase = false, hasNormal = false, hasMetRough = false, hasEmissive = false;
    ID3D11SamplerState* samps[5] = {
        d3d11_->samplers[3], d3d11_->samplers[3], d3d11_->samplers[3], d3d11_->samplers[3], d3d11_->shadowSampler};
    ID3D11ShaderResourceView* srvs[5] = {};
    srvs[0] = resolveTex(material.baseColorTex, hasBase, samps[0]);
    srvs[1] = resolveTex(material.normalTex, hasNormal, samps[1]);
    srvs[2] = resolveTex(material.metallicRoughnessTex, hasMetRough, samps[2]);
    srvs[3] = resolveTex(material.emissiveTex, hasEmissive, samps[3]);
    srvs[4] = d3d11_->shadowSrv;

    const std::array<float, 9> nMat = ComputeNormalMat3x3D3D(modelMatrix);

    D3DMeshCb cb{};
    cb.model = modelMatrix;
    cb.viewProj = viewProjMatrix;
    cb.lightViewProj = lightViewProj_;
    cb.lightViewProjCascade1 = lightViewProjCascade1_;
    cb.normalRow0[0] = nMat[0]; cb.normalRow0[1] = nMat[1]; cb.normalRow0[2] = nMat[2];
    cb.normalRow1[0] = nMat[3]; cb.normalRow1[1] = nMat[4]; cb.normalRow1[2] = nMat[5];
    cb.normalRow2[0] = nMat[6]; cb.normalRow2[1] = nMat[7]; cb.normalRow2[2] = nMat[8];
    cb.baseColor[0] = material.baseColor[0]; cb.baseColor[1] = material.baseColor[1];
    cb.baseColor[2] = material.baseColor[2]; cb.baseColor[3] = material.baseColor[3];
    cb.emissiveColor[0] = material.emissiveColor[0]; cb.emissiveColor[1] = material.emissiveColor[1]; cb.emissiveColor[2] = material.emissiveColor[2];
    cb.matParams[0] = material.metallic; cb.matParams[1] = material.roughness;
    cb.matParams[2] = material.unlit ? 1.0f : 0.0f; cb.matParams[3] = material.alphaBlend ? 1.0f : 0.0f;
    cb.toonParams[0] = material.stylizedToon ? 1.0f : 0.0f; cb.toonParams[1] = material.toonSteps;
    cb.toonParams[2] = material.rimStrength; cb.toonParams[3] = env_.iblIntensity;
    cb.hasTextures[0] = hasBase ? 1.0f : 0.0f; cb.hasTextures[1] = hasNormal ? 1.0f : 0.0f;
    cb.hasTextures[2] = hasMetRough ? 1.0f : 0.0f; cb.hasTextures[3] = hasEmissive ? 1.0f : 0.0f;
    cb.lightDir[0] = ldx; cb.lightDir[1] = ldy; cb.lightDir[2] = ldz;
    cb.lightColorInt[0] = light.colorR; cb.lightColorInt[1] = light.colorG; cb.lightColorInt[2] = light.colorB; cb.lightColorInt[3] = light.intensity;
    cb.ambient[0] = light.ambientR; cb.ambient[1] = light.ambientG; cb.ambient[2] = light.ambientB;
    cb.cameraPos[0] = cameraPosX; cb.cameraPos[1] = cameraPosY; cb.cameraPos[2] = cameraPosZ;
    cb.entityId[0] = static_cast<std::uint32_t>(entityId & 0xFFFFFFFFull);
    cb.entityId[1] = static_cast<std::uint32_t>((entityId >> 32u) & 0xFFFFFFFFull);
    cb.shadowParams[0] = (light.castShadows && shadowMapValid_) ? 1.0f : 0.0f;
    cb.shadowParams[1] = light.shadowBias;
    cb.shadowParams[2] = 1.0f / static_cast<float>(kD3DShadowMapRes);
    cb.shadowParams[3] = static_cast<float>(shadowCascadeCount_);

    const std::size_t ptCount = std::min(pointLights_.size(), kMaxRhiPointLights);
    const std::size_t spCount = std::min(spotLights_.size(), kMaxRhiSpotLights);
    cb.lightCounts[0] = static_cast<float>(ptCount);
    cb.lightCounts[1] = static_cast<float>(spCount);
    for (std::size_t i = 0u; i < ptCount; ++i) {
        cb.pointPosRange[i][0] = pointLights_[i].posX; cb.pointPosRange[i][1] = pointLights_[i].posY;
        cb.pointPosRange[i][2] = pointLights_[i].posZ; cb.pointPosRange[i][3] = pointLights_[i].range;
        cb.pointColorInt[i][0] = pointLights_[i].colorR; cb.pointColorInt[i][1] = pointLights_[i].colorG;
        cb.pointColorInt[i][2] = pointLights_[i].colorB; cb.pointColorInt[i][3] = pointLights_[i].intensity;
    }
    for (std::size_t i = 0u; i < spCount; ++i) {
        const auto& sl = spotLights_[i];
        cb.spotPosRange[i][0] = sl.posX; cb.spotPosRange[i][1] = sl.posY; cb.spotPosRange[i][2] = sl.posZ; cb.spotPosRange[i][3] = sl.range;
        cb.spotDirInner[i][0] = sl.dirX; cb.spotDirInner[i][1] = sl.dirY; cb.spotDirInner[i][2] = sl.dirZ;
        cb.spotDirInner[i][3] = std::cos(std::clamp(sl.innerConeDeg, 0.5f, 89.0f) * kD3DDegToRad);
        cb.spotColorInt[i][0] = sl.colorR; cb.spotColorInt[i][1] = sl.colorG; cb.spotColorInt[i][2] = sl.colorB; cb.spotColorInt[i][3] = sl.intensity;
        cb.spotOuterCos[i][0] = std::cos(std::clamp(std::max(sl.outerConeDeg, sl.innerConeDeg + 0.5f), 1.0f, 89.5f) * kD3DDegToRad);
    }
    cb.skyTop[0] = env_.skyTop[0]; cb.skyTop[1] = env_.skyTop[1]; cb.skyTop[2] = env_.skyTop[2];
    cb.skyHorizon[0] = env_.skyHorizon[0]; cb.skyHorizon[1] = env_.skyHorizon[1]; cb.skyHorizon[2] = env_.skyHorizon[2];
    cb.groundColor[0] = env_.groundColor[0]; cb.groundColor[1] = env_.groundColor[1]; cb.groundColor[2] = env_.groundColor[2];
    cb.fogColorDensity[0] = env_.fogColor[0]; cb.fogColorDensity[1] = env_.fogColor[1]; cb.fogColorDensity[2] = env_.fogColor[2]; cb.fogColorDensity[3] = env_.fogDensity;
    cb.envParams[0] = env_.exposure; cb.envParams[1] = env_.enableTonemapping ? 1.0f : 0.0f;
    cb.envParams[2] = static_cast<float>(static_cast<int>(shadingMode_)); cb.envParams[3] = elapsedTime_;
    cb.postFlags[0] = d3d11_->inHdrScenePass ? 1.0f : 0.0f;
    cb.postFlags[1] = material.packedSpriteMaps ? 1.0f : 0.0f;
    cb.spriteMaskTint[0] = material.maskTint[0];
    cb.spriteMaskTint[1] = material.maskTint[1];
    cb.spriteMaskTint[2] = material.maskTint[2];
    cb.spriteMaskTint[3] = material.maskTint[3];
    UploadDynamicConstantBuffer(ctx, d3d11_->meshCb, &cb, sizeof(cb));

    D3DSkinCb skinCbData{};
    const std::size_t copyJoints = std::min(jointCount, kMaxRhiSkinJoints);
    std::memcpy(skinCbData.joints, jointMatrices, copyJoints * sizeof(FloatMat4));
    for (std::size_t j = copyJoints; j < kMaxRhiSkinJoints; ++j) {
        skinCbData.joints[j] = FloatMat4::Identity();
    }
    UploadDynamicConstantBuffer(ctx, d3d11_->skinCb, &skinCbData, sizeof(skinCbData));

    ID3D11RenderTargetView* sceneColorRtv = d3d11_->inHdrScenePass ? d3d11_->hdrColorRtv : d3d11_->colorRtv;
    if (entityId != 0u) {
        ID3D11RenderTargetView* rtvs[2] = {sceneColorRtv, d3d11_->pickRtv};
        ctx->OMSetRenderTargets(2u, rtvs, d3d11_->depthDsv);
    } else {
        ctx->OMSetRenderTargets(1u, &sceneColorRtv, d3d11_->depthDsv);
    }

    if (shadingMode_ == RhiShadingMode::Wireframe) ctx->RSSetState(d3d11_->rsWireframe);
    else if (material.doubleSided) ctx->RSSetState(d3d11_->rsCullNone);
    else ctx->RSSetState(d3d11_->rsCullBack);

    if (material.alphaBlend) {
        ctx->OMSetBlendState(d3d11_->bsAlpha, nullptr, 0xFFFFFFFFu);
        ctx->OMSetDepthStencilState(d3d11_->dssDepthLessReadOnly, 0u);
    } else {
        ctx->OMSetBlendState(d3d11_->bsOpaque, nullptr, 0xFFFFFFFFu);
        ctx->OMSetDepthStencilState(d3d11_->dssDepthLessWrite, 0u);
    }

    ctx->IASetInputLayout(d3d11_->skinnedMeshLayout);
    ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ctx->VSSetShader(d3d11_->skinnedMeshVs, nullptr, 0u);
    ctx->PSSetShader(d3d11_->meshPs, nullptr, 0u);
    ID3D11Buffer* vsCbs[2] = {d3d11_->meshCb, d3d11_->skinCb};
    ctx->VSSetConstantBuffers(0u, 2u, vsCbs);
    ctx->PSSetConstantBuffers(0u, 1u, &d3d11_->meshCb);
    ctx->PSSetShaderResources(0u, 5u, srvs);
    ctx->PSSetSamplers(0u, 5u, samps);

    const std::size_t vBytes = vertexCount * sizeof(RhiVertex);
    const std::size_t sBytes = vertexCount * sizeof(RhiSkinInfluence);
    const std::size_t iBytes = indexCount * sizeof(std::uint32_t);
    if (!EnsureDynamicBufferCapacityD3D(d3d11_->device, reinterpret_cast<void**>(&d3d11_->dynMeshVb), d3d11_->dynMeshVbCapBytes, vBytes, D3D11_BIND_VERTEX_BUFFER) ||
        !EnsureDynamicBufferCapacityD3D(d3d11_->device, reinterpret_cast<void**>(&d3d11_->dynSkinVb), d3d11_->dynSkinVbCapBytes, sBytes, D3D11_BIND_VERTEX_BUFFER) ||
        !EnsureDynamicBufferCapacityD3D(d3d11_->device, reinterpret_cast<void**>(&d3d11_->dynMeshIb), d3d11_->dynMeshIbCapBytes, iBytes, D3D11_BIND_INDEX_BUFFER)) {
        return;
    }
    UploadDynamicConstantBuffer(ctx, d3d11_->dynMeshVb, vertices, vBytes);
    UploadDynamicConstantBuffer(ctx, d3d11_->dynSkinVb, skinInfluences, sBytes);
    UploadDynamicConstantBuffer(ctx, d3d11_->dynMeshIb, indices, iBytes);

    ID3D11Buffer* vbs[2] = {d3d11_->dynMeshVb, d3d11_->dynSkinVb};
    const UINT strides[2] = {sizeof(RhiVertex), sizeof(RhiSkinInfluence)};
    const UINT offsets[2] = {0u, 0u};
    ctx->IASetVertexBuffers(0u, 2u, vbs, strides, offsets);
    ctx->IASetIndexBuffer(d3d11_->dynMeshIb, DXGI_FORMAT_R32_UINT, 0u);
    ctx->DrawIndexed(static_cast<UINT>(indexCount), 0u, 0);
#else
    (void)vertices; (void)skinInfluences; (void)vertexCount; (void)indices; (void)indexCount;
    (void)modelMatrix; (void)viewProjMatrix; (void)material; (void)light;
    (void)cameraPosX; (void)cameraPosY; (void)cameraPosZ; (void)entityId;
    (void)jointMatrices; (void)jointCount;
#endif
}

void LightRhiTarget::DrawD3D11Line3D(
    float x0, float y0, float z0,
    float x1, float y1, float z1,
    const FloatMat4& viewProjMatrix,
    float r, float g, float b, float a,
    bool depthTest,
    std::uint64_t entityId) {
#ifdef _WIN32
    if (!d3d11_) return;
    if (d3d11_->lineRuns.empty() ||
        d3d11_->lineRuns.back().depthTest != depthTest ||
        std::memcmp(d3d11_->lineRuns.back().viewProj.m.data(), viewProjMatrix.m.data(), sizeof(viewProjMatrix.m)) != 0) {
        D3DLineBatchRun run{};
        run.viewProj = viewProjMatrix;
        run.depthTest = depthTest;
        d3d11_->lineRuns.push_back(std::move(run));
    }

    const std::uint32_t idLo = static_cast<std::uint32_t>(entityId & 0xFFFFFFFFull);
    const std::uint32_t idHi = static_cast<std::uint32_t>((entityId >> 32u) & 0xFFFFFFFFull);
    auto& dst = d3d11_->lineRuns.back().verts;
    dst.push_back(D3DLineVertex{x0, y0, z0, r, g, b, a, idLo, idHi});
    dst.push_back(D3DLineVertex{x1, y1, z1, r, g, b, a, idLo, idHi});
#else
    (void)x0; (void)y0; (void)z0; (void)x1; (void)y1; (void)z1;
    (void)viewProjMatrix; (void)r; (void)g; (void)b; (void)a;
    (void)depthTest; (void)entityId;
#endif
}

void LightRhiTarget::FlushD3D11LineBatches() {
#ifdef _WIN32
    if (!d3d11_ || !d3d11_->ctx || !d3d11_->device || d3d11_->lineRuns.empty()) return;

    ID3D11DeviceContext* ctx = d3d11_->ctx;
    ctx->RSSetState(d3d11_->rsCullNone);
    ctx->OMSetBlendState(d3d11_->bsAlpha, nullptr, 0xFFFFFFFFu);
    ctx->IASetInputLayout(d3d11_->lineLayout);
    ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_LINELIST);
    ctx->VSSetShader(d3d11_->lineVs, nullptr, 0u);
    ctx->PSSetShader(d3d11_->linePs, nullptr, 0u);
    ctx->VSSetConstantBuffers(0u, 1u, &d3d11_->lineCb);

    ID3D11RenderTargetView* targetRtv = d3d11_->inHdrScenePass ? d3d11_->hdrColorRtv : d3d11_->colorRtv;

    auto emitPass = [&](bool wantDepthPass) {
        for (const auto& run : d3d11_->lineRuns) {
            if (run.depthTest != wantDepthPass || run.verts.empty()) continue;
            D3DLineCb cb{run.viewProj};
            UploadDynamicConstantBuffer(ctx, d3d11_->lineCb, &cb, sizeof(cb));

            const std::size_t bytes = run.verts.size() * sizeof(D3DLineVertex);
            if (!EnsureDynamicBufferCapacityD3D(d3d11_->device, reinterpret_cast<void**>(&d3d11_->lineVb), d3d11_->lineVbCapBytes, bytes, D3D11_BIND_VERTEX_BUFFER)) {
                continue;
            }
            UploadDynamicConstantBuffer(ctx, d3d11_->lineVb, run.verts.data(), bytes);
            ctx->OMSetDepthStencilState(wantDepthPass ? d3d11_->dssDepthLequalReadOnly : d3d11_->dssDisabled, 0u);
            const UINT stride = sizeof(D3DLineVertex);
            const UINT offset = 0u;
            ctx->IASetVertexBuffers(0u, 1u, &d3d11_->lineVb, &stride, &offset);

            std::size_t idx = 0u;
            while (idx + 1u < run.verts.size()) {
                const bool wantPick = (run.verts[idx].idLo != 0u || run.verts[idx].idHi != 0u);
                std::size_t end = idx + 2u;
                while (end + 1u < run.verts.size()) {
                    const bool segPick = (run.verts[end].idLo != 0u || run.verts[end].idHi != 0u);
                    if (segPick != wantPick) break;
                    end += 2u;
                }
                if (wantPick) {
                    ID3D11RenderTargetView* rtvs[2] = {targetRtv, d3d11_->pickRtv};
                    ctx->OMSetRenderTargets(2u, rtvs, d3d11_->depthDsv);
                } else {
                    ctx->OMSetRenderTargets(1u, &targetRtv, d3d11_->depthDsv);
                }
                ctx->Draw(static_cast<UINT>(end - idx), static_cast<UINT>(idx));
                ++drawCalls_;
                idx = end;
            }
        }
    };

    emitPass(true);
    emitPass(false);
    d3d11_->lineRuns.clear();
#endif
}

void LightRhiTarget::ResolveD3D11PostProcess() {
#ifdef _WIN32
    if (!d3d11_ || !d3d11_->ctx || !d3d11_->inHdrScenePass || !d3d11_->hdrColorSrv || !d3d11_->colorRtv) {
        return;
    }
    ID3D11DeviceContext* ctx = d3d11_->ctx;

    ID3D11ShaderResourceView* nullSrvs[6] = {};
    ctx->PSSetShaderResources(0u, 6u, nullSrvs);
    ctx->OMSetRenderTargets(0u, nullptr, nullptr);

    const bool doBloom = env_.enableBloom && env_.bloomIntensity > 0.001f &&
                         d3d11_->bloomRtvA != nullptr && d3d11_->bloomRtvB != nullptr &&
                         d3d11_->bloomSrvA != nullptr && d3d11_->bloomSrvB != nullptr;
    const bool doSsao = env_.enableSsao && env_.ssaoIntensity > 0.001f && d3d11_->depthSrv != nullptr;

    D3DPostCb pcb{};
    pcb.params0[0] = env_.exposure;
    pcb.params0[1] = env_.bloomThreshold;
    pcb.params0[2] = env_.bloomIntensity;
    pcb.params0[3] = doBloom ? 1.0f : 0.0f;
    pcb.params1[0] = doSsao ? 1.0f : 0.0f;
    pcb.params1[1] = env_.ssaoIntensity;
    pcb.params1[2] = env_.enableFxaa ? 1.0f : 0.0f;
    pcb.params1[3] = env_.ssaoRadius;
    pcb.texelSize[0] = 1.0f / static_cast<float>(std::max<std::uint32_t>(width_, 1u));
    pcb.texelSize[1] = 1.0f / static_cast<float>(std::max<std::uint32_t>(height_, 1u));
    pcb.texelSize[2] = 1.0f / static_cast<float>(std::max<std::uint32_t>(d3d11_->bloomW, 1u));
    pcb.texelSize[3] = 1.0f / static_cast<float>(std::max<std::uint32_t>(d3d11_->bloomH, 1u));
    pcb.extra[0] = env_.enableTonemapping ? 1.0f : 0.0f;
    pcb.extra[1] = elapsedTime_;
    UploadDynamicConstantBuffer(ctx, d3d11_->postCb, &pcb, sizeof(pcb));

    ctx->IASetInputLayout(nullptr);
    ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ctx->RSSetState(d3d11_->rsCullNone);
    ctx->OMSetDepthStencilState(d3d11_->dssDisabled, 0u);
    ctx->OMSetBlendState(d3d11_->bsOpaque, nullptr, 0xFFFFFFFFu);
    ctx->VSSetShader(d3d11_->postVs, nullptr, 0u);
    ctx->PSSetConstantBuffers(0u, 1u, &d3d11_->postCb);

    ID3D11SamplerState* postSamps[2] = {d3d11_->samplers[2], d3d11_->samplers[0]}; // [0]=linear-clamp, [1]=point-clamp
    ctx->PSSetSamplers(0u, 2u, postSamps);

    if (doBloom) {
        D3D11_VIEWPORT bvp{};
        bvp.Width = static_cast<FLOAT>(d3d11_->bloomW);
        bvp.Height = static_cast<FLOAT>(d3d11_->bloomH);
        bvp.MaxDepth = 1.0f;
        ctx->RSSetViewports(1u, &bvp);

        ctx->OMSetRenderTargets(1u, &d3d11_->bloomRtvA, nullptr);
        ctx->PSSetShader(d3d11_->bloomPrefilterPs, nullptr, 0u);
        ctx->PSSetShaderResources(0u, 1u, &d3d11_->hdrColorSrv);
        ctx->Draw(3u, 0u);

        ctx->PSSetShaderResources(0u, 1u, nullSrvs);
        ctx->OMSetRenderTargets(1u, &d3d11_->bloomRtvB, nullptr);
        ctx->PSSetShader(d3d11_->bloomBlurPs, nullptr, 0u);
        ctx->PSSetShaderResources(0u, 1u, &d3d11_->bloomSrvA);
        ctx->Draw(3u, 0u);
        ctx->PSSetShaderResources(0u, 1u, nullSrvs);
    }

    D3D11_VIEWPORT fvp{};
    fvp.Width = static_cast<FLOAT>(width_);
    fvp.Height = static_cast<FLOAT>(height_);
    fvp.MaxDepth = 1.0f;
    ctx->RSSetViewports(1u, &fvp);

    ctx->OMSetRenderTargets(1u, &d3d11_->colorRtv, nullptr);
    ctx->PSSetShader(d3d11_->postCompositePs, nullptr, 0u);
    ID3D11ShaderResourceView* compSrvs[3] = {
        d3d11_->hdrColorSrv,
        doBloom ? d3d11_->bloomSrvB : d3d11_->whiteSrv,
        doSsao ? d3d11_->depthSrv : d3d11_->shadowSrv};
    ctx->PSSetShaderResources(0u, 3u, compSrvs);
    ctx->Draw(3u, 0u);

    ctx->PSSetShaderResources(0u, 3u, nullSrvs);
    d3d11_->inHdrScenePass = false;
#endif
}

void LightRhiTarget::EndD3D11Frame() {
#ifdef _WIN32
    if (!d3d11_ || !d3d11_->ctx) return;
    ResolveD3D11PostProcess();
    FlushD3D11LineBatches();
    if (d3d11_->frameSavedState.valid) {
        d3d11_->frameSavedState.Restore(d3d11_->ctx);
    }
    if (d3d11_->colorSharedHandle != nullptr) {
        d3d11_->ctx->Flush();
    }
#endif
}

bool LightRhiTarget::ReadbackColorRgbaD3D11(std::vector<std::uint8_t>& outRgba) const {
#ifdef _WIN32
    if (!d3d11_ || !d3d11_->device || !d3d11_->ctx || !d3d11_->colorTex || width_ == 0u || height_ == 0u) {
        outRgba.clear();
        return false;
    }
    if (!d3d11_->stagingColorTex || d3d11_->stagingColorW != width_ || d3d11_->stagingColorH != height_) {
        SafeReleaseCom(d3d11_->stagingColorTex);
        D3D11_TEXTURE2D_DESC td{};
        td.Width = width_;
        td.Height = height_;
        td.MipLevels = 1u;
        td.ArraySize = 1u;
        td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
        td.SampleDesc.Count = 1u;
        td.Usage = D3D11_USAGE_STAGING;
        td.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
        if (FAILED(d3d11_->device->CreateTexture2D(&td, nullptr, &d3d11_->stagingColorTex))) {
            return false;
        }
        d3d11_->stagingColorW = width_;
        d3d11_->stagingColorH = height_;
    }

    d3d11_->ctx->CopyResource(d3d11_->stagingColorTex, d3d11_->colorTex);
    D3D11_MAPPED_SUBRESOURCE mapped{};
    if (FAILED(d3d11_->ctx->Map(d3d11_->stagingColorTex, 0u, D3D11_MAP_READ, 0u, &mapped)) || !mapped.pData) {
        return false;
    }
    const std::size_t rowBytes = static_cast<std::size_t>(width_) * 4u;
    outRgba.resize(rowBytes * static_cast<std::size_t>(height_));
    const auto* srcBytes = static_cast<const std::uint8_t*>(mapped.pData);
    for (std::uint32_t y = 0u; y < height_; ++y) {
        std::memcpy(
            outRgba.data() + static_cast<std::size_t>(y) * rowBytes,
            srcBytes + static_cast<std::size_t>(y) * mapped.RowPitch,
            rowBytes);
    }
    d3d11_->ctx->Unmap(d3d11_->stagingColorTex, 0u);
    return true;
#else
    (void)outRgba;
    return false;
#endif
}

std::uint64_t LightRhiTarget::PickEntityAtD3D11(std::uint32_t x, std::uint32_t y) const noexcept {
#ifdef _WIN32
    if (!d3d11_ || !d3d11_->device || !d3d11_->ctx || !d3d11_->pickTex || x >= width_ || y >= height_) {
        return 0u;
    }
    if (!d3d11_->stagingPickTex || d3d11_->stagingPickW < 1u || d3d11_->stagingPickH < 1u) {
        SafeReleaseCom(d3d11_->stagingPickTex);
        D3D11_TEXTURE2D_DESC td{};
        td.Width = std::max<std::uint32_t>(width_, 1u);
        td.Height = std::max<std::uint32_t>(height_, 1u);
        td.MipLevels = 1u;
        td.ArraySize = 1u;
        td.Format = DXGI_FORMAT_R32G32_UINT;
        td.SampleDesc.Count = 1u;
        td.Usage = D3D11_USAGE_STAGING;
        td.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
        if (FAILED(d3d11_->device->CreateTexture2D(&td, nullptr, &d3d11_->stagingPickTex))) {
            return 0u;
        }
        d3d11_->stagingPickW = td.Width;
        d3d11_->stagingPickH = td.Height;
    }

    D3D11_BOX srcBox{x, y, 0u, x + 1u, y + 1u, 1u};
    d3d11_->ctx->CopySubresourceRegion(d3d11_->stagingPickTex, 0u, 0u, 0u, 0u, d3d11_->pickTex, 0u, &srcBox);
    D3D11_MAPPED_SUBRESOURCE mapped{};
    if (FAILED(d3d11_->ctx->Map(d3d11_->stagingPickTex, 0u, D3D11_MAP_READ, 0u, &mapped)) || !mapped.pData) {
        return 0u;
    }
    const auto* pair = static_cast<const std::uint32_t*>(mapped.pData);
    const std::uint64_t id = (static_cast<std::uint64_t>(pair[1]) << 32u) | static_cast<std::uint64_t>(pair[0]);
    d3d11_->ctx->Unmap(d3d11_->stagingPickTex, 0u);
    return id;
#else
    (void)x; (void)y;
    return 0u;
#endif
}

std::vector<std::uint64_t> LightRhiTarget::PickEntitiesInRectD3D11(
    std::uint32_t minX,
    std::uint32_t minY,
    std::uint32_t maxX,
    std::uint32_t maxY) const {
    std::vector<std::uint64_t> out;
#ifdef _WIN32
    if (!d3d11_ || !d3d11_->device || !d3d11_->ctx || !d3d11_->pickTex) {
        return out;
    }
    const std::uint32_t rectW = maxX - minX + 1u;
    const std::uint32_t rectH = maxY - minY + 1u;
    if (rectW == 0u || rectH == 0u) return out;

    if (!d3d11_->stagingPickTex || d3d11_->stagingPickW < rectW || d3d11_->stagingPickH < rectH) {
        SafeReleaseCom(d3d11_->stagingPickTex);
        D3D11_TEXTURE2D_DESC td{};
        td.Width = std::max<std::uint32_t>(width_, rectW);
        td.Height = std::max<std::uint32_t>(height_, rectH);
        td.MipLevels = 1u;
        td.ArraySize = 1u;
        td.Format = DXGI_FORMAT_R32G32_UINT;
        td.SampleDesc.Count = 1u;
        td.Usage = D3D11_USAGE_STAGING;
        td.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
        if (FAILED(d3d11_->device->CreateTexture2D(&td, nullptr, &d3d11_->stagingPickTex))) {
            return out;
        }
        d3d11_->stagingPickW = td.Width;
        d3d11_->stagingPickH = td.Height;
    }

    D3D11_BOX srcBox{minX, minY, 0u, maxX + 1u, maxY + 1u, 1u};
    d3d11_->ctx->CopySubresourceRegion(d3d11_->stagingPickTex, 0u, 0u, 0u, 0u, d3d11_->pickTex, 0u, &srcBox);
    D3D11_MAPPED_SUBRESOURCE mapped{};
    if (FAILED(d3d11_->ctx->Map(d3d11_->stagingPickTex, 0u, D3D11_MAP_READ, 0u, &mapped)) || !mapped.pData) {
        return out;
    }

    std::unordered_set<std::uint64_t> seen;
    const auto* baseBytes = static_cast<const std::uint8_t*>(mapped.pData);
    for (std::uint32_t ry = 0u; ry < rectH; ++ry) {
        const auto* rowPairs = reinterpret_cast<const std::uint32_t*>(baseBytes + static_cast<std::size_t>(ry) * mapped.RowPitch);
        for (std::uint32_t rx = 0u; rx < rectW; ++rx) {
            const std::uint64_t id =
                (static_cast<std::uint64_t>(rowPairs[rx * 2u + 1u]) << 32u) |
                static_cast<std::uint64_t>(rowPairs[rx * 2u]);
            if (id != 0u && seen.insert(id).second) {
                out.push_back(id);
            }
        }
    }
    d3d11_->ctx->Unmap(d3d11_->stagingPickTex, 0u);
#else
    (void)minX; (void)minY; (void)maxX; (void)maxY;
#endif
    return out;
}

} // namespace aero_engine
