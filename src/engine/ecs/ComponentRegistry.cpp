#include "aero_engine/ecs/ComponentRegistry.hpp"

#include <cstddef>
#include <cstring>
#include <sstream>

#if defined(_CPPRTTI) || defined(__GXX_RTTI)
// ComponentRegistry is compiled inside aero_engine (/GR-), but header remains safe everywhere.
#endif

namespace aero_engine::ecs {

namespace {

constexpr char kBase64Table[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

void AppendRawLe32(std::vector<std::uint8_t>& out, std::uint32_t v) {
    out.push_back(static_cast<std::uint8_t>(v & 0xFFu));
    out.push_back(static_cast<std::uint8_t>((v >> 8u) & 0xFFu));
    out.push_back(static_cast<std::uint8_t>((v >> 16u) & 0xFFu));
    out.push_back(static_cast<std::uint8_t>((v >> 24u) & 0xFFu));
}

bool ReadRawLe32(const std::vector<std::uint8_t>& in, std::size_t& off, std::uint32_t& out) noexcept {
    if (off + 4u > in.size()) return false;
    out = static_cast<std::uint32_t>(in[off]) |
          (static_cast<std::uint32_t>(in[off + 1u]) << 8u) |
          (static_cast<std::uint32_t>(in[off + 2u]) << 16u) |
          (static_cast<std::uint32_t>(in[off + 3u]) << 24u);
    off += 4u;
    return true;
}

std::string Base64Encode(const std::vector<std::uint8_t>& bytes) {
    std::string out;
    out.reserve(((bytes.size() + 2u) / 3u) * 4u);
    for (std::size_t i = 0; i < bytes.size(); i += 3u) {
        const std::uint32_t b0 = bytes[i];
        const std::uint32_t b1 = (i + 1u < bytes.size()) ? bytes[i + 1u] : 0u;
        const std::uint32_t b2 = (i + 2u < bytes.size()) ? bytes[i + 2u] : 0u;
        const std::uint32_t triple = (b0 << 16u) | (b1 << 8u) | b2;
        out.push_back(kBase64Table[(triple >> 18u) & 0x3Fu]);
        out.push_back(kBase64Table[(triple >> 12u) & 0x3Fu]);
        out.push_back((i + 1u < bytes.size()) ? kBase64Table[(triple >> 6u) & 0x3Fu] : '=');
        out.push_back((i + 2u < bytes.size()) ? kBase64Table[triple & 0x3Fu] : '=');
    }
    return out;
}

int Base64Digit(char ch) noexcept {
    if (ch >= 'A' && ch <= 'Z') return ch - 'A';
    if (ch >= 'a' && ch <= 'z') return ch - 'a' + 26;
    if (ch >= '0' && ch <= '9') return ch - '0' + 52;
    if (ch == '+') return 62;
    if (ch == '/') return 63;
    return -1;
}

bool Base64Decode(std::string_view sv, std::vector<std::uint8_t>& outBytes) {
    outBytes.clear();
    std::uint32_t val = 0u;
    int bits = -8;
    for (char ch : sv) {
        if (ch == '=' || ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n') {
            if (ch == '=') break;
            continue;
        }
        const int d = Base64Digit(ch);
        if (d < 0) return false;
        val = (val << 6u) | static_cast<std::uint32_t>(d);
        bits += 6;
        if (bits >= 0) {
            outBytes.push_back(static_cast<std::uint8_t>((val >> static_cast<unsigned>(bits)) & 0xFFu));
            bits -= 8;
        }
    }
    return true;
}

template <typename T>
void DefaultConstructThunk(void* dst) noexcept {
    new (dst) T();
}

template <typename T>
void DestructThunk(void* dst) noexcept {
    static_cast<T*>(dst)->~T();
}

template <typename T>
bool PatchPodFieldThunk(
    void* dstComp,
    std::uint16_t fieldOffset,
    const void* srcBytes,
    std::uint16_t byteSize) noexcept {
    if (!dstComp || !srcBytes || byteSize == 0u) return false;
    if (static_cast<std::size_t>(fieldOffset) + static_cast<std::size_t>(byteSize) > sizeof(T)) {
        return false;
    }
    std::memcpy(static_cast<std::uint8_t*>(dstComp) + fieldOffset, srcBytes, byteSize);
    return true;
}

const char* KindName(SchemaFieldKind k) noexcept {
    switch (k) {
        case SchemaFieldKind::Bool: return "Bool";
        case SchemaFieldKind::Int: return "Int";
        case SchemaFieldKind::Float: return "Float";
        case SchemaFieldKind::String: return "String";
        case SchemaFieldKind::Enum: return "Enum";
        case SchemaFieldKind::Vector2: return "Vector2";
        case SchemaFieldKind::Vector3: return "Vector3";
        case SchemaFieldKind::Color: return "Color";
        case SchemaFieldKind::ColorHDR: return "ColorHDR";
        case SchemaFieldKind::AssetRef: return "AssetRef";
        case SchemaFieldKind::EntityRef: return "EntityRef";
        case SchemaFieldKind::BlobChunk: return "String";
    }
    return "String";
}

// Compile-time static field tables (/GR- safe)
const CardActionDescriptor kTransformActions[] = {
    {"ResetTransform", "Reset Transform"},
};
const FieldDescriptor kTransformFields[] = {
    {"Position", "Position", SchemaFieldKind::Vector3, static_cast<std::uint16_t>(offsetof(FloatTransform3D, position)), sizeof(FloatVec3), "0,0,0", -1e6, 1e6, 0.1, "m", "", "", ""},
    {"Rotation", "Rotation", SchemaFieldKind::Vector3, static_cast<std::uint16_t>(offsetof(FloatTransform3D, rotationEulerDeg)), sizeof(FloatVec3), "0,0,0", -360.0, 360.0, 1.0, "deg", "", "", ""},
    {"Scale", "Scale", SchemaFieldKind::Vector3, static_cast<std::uint16_t>(offsetof(FloatTransform3D, scale)), sizeof(FloatVec3), "1,1,1", 0.001, 1e4, 0.05, "", "", "", ""},
};

const CardActionDescriptor kCameraActions[] = {
    {"AlignWithView", "Align With Viewport Camera"},
};
const FieldDescriptor kCameraFields[] = {
    {"Projection", "Projection", SchemaFieldKind::Enum, static_cast<std::uint16_t>(offsetof(CameraComponent, projection)), sizeof(CameraProjectionKind), "Perspective3D", 0, 1, 1, "", "", "", "Perspective3D,Orthographic2D"},
    {"FovDegrees", "FOV", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(CameraComponent, fovDegrees)), sizeof(float), "60", 10.0, 140.0, 1.0, "deg", "Projection==Perspective3D", "", ""},
    {"OrthoHalfHeight", "Ortho Size", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(CameraComponent, orthoHalfHeight)), sizeof(float), "6", 0.1, 200.0, 0.5, "", "Projection==Orthographic2D", "", ""},
    {"NearPlane", "Near Plane", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(CameraComponent, nearPlane)), sizeof(float), "0.1", 0.001, 100.0, 0.05, "m", "", "", ""},
    {"FarPlane", "Far Plane", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(CameraComponent, farPlane)), sizeof(float), "500", 1.0, 10000.0, 10.0, "m", "", "", ""},
    {"IsPrimary", "Primary Camera", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(CameraComponent, isPrimary)), sizeof(bool), "true", 0, 1, 1, "", "", "", ""},
    {"FollowTargetId", "Follow Target", SchemaFieldKind::EntityRef, static_cast<std::uint16_t>(offsetof(CameraComponent, followTargetId)), sizeof(std::uint64_t), "0", 0, 0, 1, "", "Projection==Perspective3D", "", ""},
    {"ArmLength", "Spring Arm Length", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(CameraComponent, armLength)), sizeof(float), "5.5", 0.0, 200.0, 0.25, "m", "Projection==Perspective3D", "", ""},
    {"SocketOffset", "Socket Offset", SchemaFieldKind::Vector3, static_cast<std::uint16_t>(offsetof(CameraComponent, socketOffset)), sizeof(FloatVec3), "0,1.6,0", -100.0, 100.0, 0.1, "m", "Projection==Perspective3D", "", ""},
    {"SpringCollision", "Spring Collision", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(CameraComponent, springCollision)), sizeof(bool), "true", 0, 1, 1, "", "Projection==Perspective3D", "", ""},
    {"PositionSmoothing", "Position Smoothing", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(CameraComponent, positionSmoothingSpeed)), sizeof(float), "0.0", 0.0, 100.0, 0.5, "", "", "", ""},
    {"DeadzoneExtents", "Deadzone Extents", SchemaFieldKind::Vector2, static_cast<std::uint16_t>(offsetof(CameraComponent, deadzoneHalfExtents)), sizeof(FloatVec2), "0,0", 0.0, 50.0, 0.1, "m", "Projection==Orthographic2D", "", ""},
    {"UseWorldLimits", "Use World Limits", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(CameraComponent, useWorldLimits)), sizeof(bool), "false", 0, 1, 1, "", "Projection==Orthographic2D", "", ""},
    {"LimitMin", "World Limit Min", SchemaFieldKind::Vector2, static_cast<std::uint16_t>(offsetof(CameraComponent, limitMin)), sizeof(FloatVec2), "-100,-100", -1e5, 1e5, 1.0, "m", "UseWorldLimits==true", "", ""},
    {"LimitMax", "World Limit Max", SchemaFieldKind::Vector2, static_cast<std::uint16_t>(offsetof(CameraComponent, limitMax)), sizeof(FloatVec2), "100,100", -1e5, 1e5, 1.0, "m", "UseWorldLimits==true", "", ""},
    {"Trauma", "Camera Trauma", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(CameraComponent, trauma)), sizeof(float), "0.0", 0.0, 1.0, 0.05, "", "", "", ""},
};

const FieldDescriptor kMesh3DFields[] = {
    {"Primitive", "Primitive", SchemaFieldKind::Enum, static_cast<std::uint16_t>(offsetof(MeshRenderer3D, primitive)), sizeof(MeshPrimitiveKind), "Cube", 0, 3, 1, "", "", "", "Cube,Sphere,Plane,ExternalGltf"},
    {"MeshPath", "Mesh Asset", SchemaFieldKind::AssetRef, 0u, 0u, "", 0, 0, 0, "", "Primitive==ExternalGltf", ".gltf,.glb", ""},
    {"MaterialPath", "Material", SchemaFieldKind::AssetRef, 0u, 0u, "", 0, 0, 0, "", "", ".amat", ""},
    {"Albedo", "Base Color", SchemaFieldKind::Color, static_cast<std::uint16_t>(offsetof(MeshRenderer3D, albedo)), sizeof(FloatColor), "#FFD9E0EB", 0, 1, 0.01, "", "", "", ""},
    {"Metallic", "Metallic", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(MeshRenderer3D, metallic)), sizeof(float), "0.15", 0.0, 1.0, 0.02, "", "", "", ""},
    {"Roughness", "Roughness", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(MeshRenderer3D, roughness)), sizeof(float), "0.5", 0.04, 1.0, 0.02, "", "", "", ""},
    {"Unlit", "Unlit", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(MeshRenderer3D, unlit)), sizeof(bool), "false", 0, 1, 1, "", "", "", ""},
    {"StylizedToon", "Stylized Toon", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(MeshRenderer3D, stylizedToon)), sizeof(bool), "false", 0, 1, 1, "", "", "", ""},
    {"ToonSteps", "Toon Bands", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(MeshRenderer3D, toonSteps)), sizeof(float), "3.0", 2.0, 8.0, 1.0, "", "StylizedToon==true", "", ""},
    {"RimStrength", "Rim Light", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(MeshRenderer3D, rimStrength)), sizeof(float), "0.30", 0.0, 2.0, 0.05, "", "StylizedToon==true", "", ""},
};

const FieldDescriptor kDirLightFields[] = {
    {"Color", "Color", SchemaFieldKind::ColorHDR, static_cast<std::uint16_t>(offsetof(DirectionalLight3D, color)), sizeof(FloatColor), "#FFFFFAF0", 0, 1, 0.01, "", "", "", ""},
    {"Intensity", "Intensity", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(DirectionalLight3D, intensity)), sizeof(float), "1.2", 0.0, 20.0, 0.05, "lx", "", "", ""},
    {"CastShadows", "Cast Shadows", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(DirectionalLight3D, castShadows)), sizeof(bool), "true", 0, 1, 1, "", "", "", ""},
    {"CsmCascades", "CSM Cascades", SchemaFieldKind::Int, static_cast<std::uint16_t>(offsetof(DirectionalLight3D, csmCascades)), sizeof(int), "2", 1, 2, 1, "", "CastShadows==true", "", ""},
    {"ShadowOrthoExtent", "Shadow Extent", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(DirectionalLight3D, shadowOrthoExtent)), sizeof(float), "18.0", 4.0, 200.0, 1.0, "m", "CastShadows==true", "", ""},
};

const FieldDescriptor kPointLightFields[] = {
    {"Color", "Color", SchemaFieldKind::ColorHDR, static_cast<std::uint16_t>(offsetof(PointLight3D, color)), sizeof(FloatColor), "#FFFFF2D9", 0, 1, 0.01, "", "", "", ""},
    {"Intensity", "Intensity", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(PointLight3D, intensity)), sizeof(float), "2.0", 0.0, 50.0, 0.1, "lm", "", "", ""},
    {"Range", "Range", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(PointLight3D, range)), sizeof(float), "12.0", 0.1, 200.0, 0.5, "m", "", "", ""},
    {"CastShadows", "Cast Shadows", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(PointLight3D, castShadows)), sizeof(bool), "false", 0, 1, 1, "", "", "", ""},
};

const FieldDescriptor kSpotLightFields[] = {
    {"Color", "Color", SchemaFieldKind::ColorHDR, static_cast<std::uint16_t>(offsetof(SpotLight3D, color)), sizeof(FloatColor), "#FFF8EBFF", 0, 1, 0.01, "", "", "", ""},
    {"Intensity", "Intensity", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(SpotLight3D, intensity)), sizeof(float), "3.0", 0.0, 50.0, 0.1, "lm", "", "", ""},
    {"Range", "Range", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(SpotLight3D, range)), sizeof(float), "16.0", 0.1, 200.0, 0.5, "m", "", "", ""},
    {"InnerConeDeg", "Inner Angle", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(SpotLight3D, innerConeDeg)), sizeof(float), "20.0", 1.0, 89.0, 1.0, "deg", "", "", ""},
    {"OuterConeDeg", "Outer Angle", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(SpotLight3D, outerConeDeg)), sizeof(float), "35.0", 1.0, 89.5, 1.0, "deg", "", "", ""},
};

const FieldDescriptor kSprite2DFields[] = {
    {"TexturePath", "Sprite", SchemaFieldKind::AssetRef, 0u, 0u, "", 0, 0, 0, "", "", ".png,.tga,.bmp", ""},
    {"NormalMapPath", "Normal / Mask Map", SchemaFieldKind::AssetRef, 0u, 0u, "", 0, 0, 0, "", "", ".png,.tga,.bmp", ""},
    {"EmissiveMapPath", "Emissive / Spec Map", SchemaFieldKind::AssetRef, 0u, 0u, "", 0, 0, 0, "", "", ".png,.tga,.bmp", ""},
    {"SliceName", "Atlas Slice", SchemaFieldKind::String, 0u, 0u, "", 0, 0, 0, "", "", "", ""},
    {"Color", "Tint", SchemaFieldKind::Color, static_cast<std::uint16_t>(offsetof(SpriteRenderer2D, color)), sizeof(FloatColor), "#FFFFFFFF", 0, 1, 0.01, "", "", "", ""},
    {"MaskTint", "Mask Tint", SchemaFieldKind::Color, static_cast<std::uint16_t>(offsetof(SpriteRenderer2D, maskTint)), sizeof(FloatColor), "#00000000", 0, 1, 0.01, "", "", "", ""},
    {"Size", "Size", SchemaFieldKind::Vector2, static_cast<std::uint16_t>(offsetof(SpriteRenderer2D, size)), sizeof(FloatVec2), "1,1", 0.01, 512.0, 0.1, "", "", "", ""},
    {"Pivot", "Pivot", SchemaFieldKind::Vector2, static_cast<std::uint16_t>(offsetof(SpriteRenderer2D, pivot)), sizeof(FloatVec2), "0.5,0.5", 0.0, 1.0, 0.05, "", "", "", ""},
    {"UvRect", "UV Rect", SchemaFieldKind::String, 0u, 0u, "0,0,1,1", 0, 0, 0, "", "", "", ""},
    {"NineSliceBorders", "9-Slice Borders", SchemaFieldKind::String, 0u, 0u, "0,0,0,0", 0, 0, 0, "", "", "", ""},
    {"FlipX", "Flip X", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(SpriteRenderer2D, flipX)), sizeof(bool), "false", 0, 1, 1, "", "", "", ""},
    {"FlipY", "Flip Y", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(SpriteRenderer2D, flipY)), sizeof(bool), "false", 0, 1, 1, "", "", "", ""},
    {"YSort", "Y-Sort", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(SpriteRenderer2D, ySortEnabled)), sizeof(bool), "false", 0, 1, 1, "", "", "", ""},
    {"PixelSnap", "Pixel Snap", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(SpriteRenderer2D, pixelSnap)), sizeof(bool), "false", 0, 1, 1, "", "", "", ""},
    {"BillboardMode", "HD-2D Billboard", SchemaFieldKind::Enum, static_cast<std::uint16_t>(offsetof(SpriteRenderer2D, billboardMode)), sizeof(int), "None", 0, 2, 1, "", "", "", "None,YAxisBillboard,CameraBillboard"},
    {"SortingOrder", "Order in Layer", SchemaFieldKind::Int, static_cast<std::uint16_t>(offsetof(SpriteRenderer2D, sortingOrder)), sizeof(int), "0", -1000, 1000, 1, "", "", "", ""},
};

const FieldDescriptor kTilemap2DFields[] = {
    {"TilesetPath", "Tileset", SchemaFieldKind::AssetRef, 0u, 0u, "", 0, 0, 0, "", "", ".png,.tga", ""},
    {"Width", "Grid Width", SchemaFieldKind::Int, static_cast<std::uint16_t>(offsetof(Tilemap2D, width)), sizeof(int), "8", 1, 512, 1, "", "", "", ""},
    {"Height", "Grid Height", SchemaFieldKind::Int, static_cast<std::uint16_t>(offsetof(Tilemap2D, height)), sizeof(int), "4", 1, 512, 1, "", "", "", ""},
    {"TileSize", "Tile Size", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(Tilemap2D, tileSize)), sizeof(float), "1.0", 0.1, 64.0, 0.1, "m", "", "", ""},
    {"TilesetCols", "Tileset Columns", SchemaFieldKind::Int, static_cast<std::uint16_t>(offsetof(Tilemap2D, tilesetCols)), sizeof(int), "4", 1, 64, 1, "", "", "", ""},
    {"TilesetRows", "Tileset Rows", SchemaFieldKind::Int, static_cast<std::uint16_t>(offsetof(Tilemap2D, tilesetRows)), sizeof(int), "4", 1, 64, 1, "", "", "", ""},
    {"AutoTile", "AutoTile Bitmask", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(Tilemap2D, autoTileEnabled)), sizeof(bool), "false", 0, 1, 1, "", "", "", ""},
    {"CollisionEnabled", "Bake Colliders", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(Tilemap2D, collisionEnabled)), sizeof(bool), "true", 0, 1, 1, "", "", "", ""},
    {"OneWayPlatform", "One-Way Platform", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(Tilemap2D, oneWayPlatform)), sizeof(bool), "false", 0, 1, 1, "", "", "", ""},
    {"CollisionLayer", "Collision Layer", SchemaFieldKind::Int, static_cast<std::uint16_t>(offsetof(Tilemap2D, collisionLayer)), sizeof(std::uint32_t), "1", 0, 65535, 1, "", "", "", ""},
    {"Color", "Tint", SchemaFieldKind::Color, static_cast<std::uint16_t>(offsetof(Tilemap2D, tileColor)), sizeof(FloatColor), "#FF38A673", 0, 1, 0.01, "", "", "", ""},
};

const FieldDescriptor kRigidBody2DFields[] = {
    {"BodyType", "Body Type", SchemaFieldKind::Enum, static_cast<std::uint16_t>(offsetof(RigidBody2DData, bodyType)), sizeof(int), "Dynamic", 0, 2, 1, "", "", "", "Static,Dynamic,Kinematic"},
    {"Mass", "Mass", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(RigidBody2DData, mass)), sizeof(float), "1.0", 0.01, 10000.0, 0.1, "kg", "", "", ""},
    {"GravityScale", "Gravity Scale", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(RigidBody2DData, gravityScale)), sizeof(float), "1.0", -10.0, 10.0, 0.1, "", "", "", ""},
    {"LinearDamping", "Linear Damping", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(RigidBody2DData, linearDamping)), sizeof(float), "0.05", 0.0, 50.0, 0.05, "", "", "", ""},
    {"Restitution", "Restitution", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(RigidBody2DData, restitution)), sizeof(float), "0.2", 0.0, 1.0, 0.05, "", "", "", ""},
    {"Friction", "Friction", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(RigidBody2DData, friction)), sizeof(float), "0.5", 0.0, 10.0, 0.05, "", "", "", ""},
    {"FixedRotation", "Fixed Rotation", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(RigidBody2DData, fixedRotation)), sizeof(bool), "false", 0, 1, 1, "", "", "", ""},
};

const FieldDescriptor kRigidBody3DFields[] = {
    {"BodyType", "Body Type", SchemaFieldKind::Enum, static_cast<std::uint16_t>(offsetof(RigidBody3DData, bodyType)), sizeof(int), "Dynamic", 0, 2, 1, "", "", "", "Static,Dynamic,Kinematic"},
    {"Mass", "Mass", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(RigidBody3DData, mass)), sizeof(float), "1.0", 0.01, 10000.0, 0.1, "kg", "", "", ""},
    {"GravityScale", "Gravity Scale", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(RigidBody3DData, gravityScale)), sizeof(float), "1.0", -10.0, 10.0, 0.1, "", "", "", ""},
    {"LinearDamping", "Linear Damping", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(RigidBody3DData, linearDamping)), sizeof(float), "0.05", 0.0, 50.0, 0.05, "", "", "", ""},
    {"Restitution", "Restitution", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(RigidBody3DData, restitution)), sizeof(float), "0.2", 0.0, 1.0, 0.05, "", "", "", ""},
    {"Friction", "Friction", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(RigidBody3DData, friction)), sizeof(float), "0.5", 0.0, 10.0, 0.05, "", "", "", ""},
    {"FreezeRotation", "Freeze Rotation", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(RigidBody3DData, freezeRotation)), sizeof(bool), "false", 0, 1, 1, "", "", "", ""},
};

const FieldDescriptor kCollider2DFields[] = {
    {"HalfExtents", "Half Extents", SchemaFieldKind::Vector2, static_cast<std::uint16_t>(offsetof(Collider2DData, halfExtents)), sizeof(FloatVec2), "0.5,0.5", 0.01, 500.0, 0.05, "m", "", "", ""},
    {"Offset", "Offset", SchemaFieldKind::Vector2, static_cast<std::uint16_t>(offsetof(Collider2DData, offset)), sizeof(FloatVec2), "0,0", -500.0, 500.0, 0.05, "m", "", "", ""},
    {"IsTrigger", "Is Trigger", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(Collider2DData, isTrigger)), sizeof(bool), "false", 0, 1, 1, "", "", "", ""},
    {"LayerMask", "Layer Mask", SchemaFieldKind::Int, static_cast<std::uint16_t>(offsetof(Collider2DData, layerMask)), sizeof(std::uint32_t), "1", 0, 65535, 1, "", "", "", ""},
};

const FieldDescriptor kCollider3DFields[] = {
    {"Shape", "Shape", SchemaFieldKind::Enum, static_cast<std::uint16_t>(offsetof(Collider3DData, shapeKind)), sizeof(int), "Box", 0, 2, 1, "", "", "", "Box,Sphere,Capsule"},
    {"HalfExtents", "Half Extents", SchemaFieldKind::Vector3, static_cast<std::uint16_t>(offsetof(Collider3DData, halfExtents)), sizeof(FloatVec3), "0.5,0.5,0.5", 0.01, 500.0, 0.05, "m", "", "", ""},
    {"Offset", "Offset", SchemaFieldKind::Vector3, static_cast<std::uint16_t>(offsetof(Collider3DData, offset)), sizeof(FloatVec3), "0,0,0", -500.0, 500.0, 0.05, "m", "", "", ""},
    {"IsTrigger", "Is Trigger", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(Collider3DData, isTrigger)), sizeof(bool), "false", 0, 1, 1, "", "", "", ""},
    {"LayerMask", "Layer Mask", SchemaFieldKind::Int, static_cast<std::uint16_t>(offsetof(Collider3DData, layerMask)), sizeof(std::uint32_t), "1", 0, 65535, 1, "", "", "", ""},
};

const FieldDescriptor kAudioSourceFields[] = {
    {"ClipPath", "Audio Clip", SchemaFieldKind::AssetRef, 0u, 0u, "", 0, 0, 0, "", "", ".wav,.ogg", ""},
    {"Volume", "Volume", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(AudioSourceData, volume)), sizeof(float), "1.0", 0.0, 2.0, 0.05, "", "", "", ""},
    {"Pitch", "Pitch", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(AudioSourceData, pitch)), sizeof(float), "1.0", 0.1, 4.0, 0.05, "", "", "", ""},
    {"Loop", "Loop", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(AudioSourceData, loop)), sizeof(bool), "false", 0, 1, 1, "", "", "", ""},
    {"PlayOnStart", "Play On Start", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(AudioSourceData, playOnStart)), sizeof(bool), "false", 0, 1, 1, "", "", "", ""},
    {"Spatial3D", "Spatial 3D", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(AudioSourceData, spatial3D)), sizeof(bool), "true", 0, 1, 1, "", "", "", ""},
    {"MaxDistance", "Max Distance", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(AudioSourceData, maxDistance)), sizeof(float), "25.0", 0.5, 500.0, 0.5, "m", "Spatial3D==true", "", ""},
};

const CardActionDescriptor kUiMountActions[] = {
    {"EditXaml", "Edit .xaml"},
};
const FieldDescriptor kUiMountFields[] = {
    {"XamlPath", "XAML View", SchemaFieldKind::AssetRef, 0u, 0u, "ui/MainHud.xaml", 0, 0, 0, "", "", ".xaml", ""},
    {"ControllerClass", "Script Class", SchemaFieldKind::String, 0u, 0u, "", 0, 0, 0, "", "", "", ""},
    {"WorldSpace", "World Space 3D", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(UiDocumentMountData, worldSpace)), sizeof(bool), "false", 0, 1, 1, "", "", "", ""},
    {"WorldSize", "World Size", SchemaFieldKind::Vector2, static_cast<std::uint16_t>(offsetof(UiDocumentMountData, worldSize)), sizeof(FloatVec2), "2.0,1.125", 0.05, 100.0, 0.05, "m", "", "", ""},
    {"PixelsPerUnit", "Pixels / Unit", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(UiDocumentMountData, pixelsPerUnit)), sizeof(float), "400", 10.0, 4096.0, 10.0, "", "", "", ""},
    {"DepthOcclude", "Depth Occlude", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(UiDocumentMountData, depthOcclude)), sizeof(bool), "true", 0, 1, 1, "", "WorldSpace==true", "", ""},
    {"Interactable", "Interactable", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(UiDocumentMountData, interactable)), sizeof(bool), "true", 0, 1, 1, "", "", "", ""},
};

const CardActionDescriptor kMotionActions[] = {
    {"EditMotion", "Edit .amob"},
};
const FieldDescriptor kMotionFields[] = {
    {"Source", "Motion Asset", SchemaFieldKind::AssetRef, 0u, 0u, "", 0, 0, 0, "", "", ".amob,.riv", ""},
    {"StateMachine", "State Machine", SchemaFieldKind::String, 0u, 0u, "", 0, 0, 0, "", "", "", ""},
    {"AutoPlay", "Auto Play", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(MotionSceneData, autoPlay)), sizeof(bool), "true", 0, 1, 1, "", "", "", ""},
    {"Speed", "Speed", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(MotionSceneData, speed)), sizeof(float), "1.0", 0.0, 10.0, 0.05, "", "", "", ""},
    {"WorldSpace3D", "HD-2D 3D Space", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(MotionSceneData, worldSpace3D)), sizeof(bool), "false", 0, 1, 1, "", "", "", ""},
    {"SyncHitboxes", "Sync Hitboxes", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(MotionSceneData, syncHitboxesToPhysics)), sizeof(bool), "true", 0, 1, 1, "", "", "", ""},
};

const FieldDescriptor kCharacterBody2DFields[] = {
    {"MaxSlopeAngle", "Max Slope Angle", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(CharacterBody2DData, maxSlopeAngleDeg)), sizeof(float), "46.0", 5.0, 85.0, 1.0, "deg", "", "", ""},
    {"FloorSnapLength", "Floor Snap", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(CharacterBody2DData, floorSnapLength)), sizeof(float), "0.15", 0.0, 2.0, 0.02, "m", "", "", ""},
    {"CoyoteTime", "Coyote Time", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(CharacterBody2DData, coyoteTimeSec)), sizeof(float), "0.10", 0.0, 1.0, 0.01, "s", "", "", ""},
    {"OneWayCollision", "One-Way Platforms", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(CharacterBody2DData, oneWayCollision)), sizeof(bool), "true", 0, 1, 1, "", "", "", ""},
};

const FieldDescriptor kPointLight2DFields[] = {
    {"Color", "Light Color", SchemaFieldKind::ColorHDR, static_cast<std::uint16_t>(offsetof(PointLight2DData, color)), sizeof(FloatColor), "#FFFFEBC0", 0, 1, 0.01, "", "", "", ""},
    {"Intensity", "Intensity", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(PointLight2DData, intensity)), sizeof(float), "1.5", 0.0, 20.0, 0.05, "", "", "", ""},
    {"Radius", "Radius", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(PointLight2DData, radius)), sizeof(float), "6.0", 0.1, 100.0, 0.25, "m", "", "", ""},
    {"HeightZ", "Normal Height Z", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(PointLight2DData, heightZ)), sizeof(float), "1.2", 0.05, 20.0, 0.1, "m", "", "", ""},
};

const FieldDescriptor kParticleEmitter2DFields[] = {
    {"StartColor", "Start Color", SchemaFieldKind::Color, static_cast<std::uint16_t>(offsetof(ParticleEmitter2DData, startColor)), sizeof(FloatColor), "#FFFFD959", 0, 1, 0.01, "", "", "", ""},
    {"EndColor", "End Color", SchemaFieldKind::Color, static_cast<std::uint16_t>(offsetof(ParticleEmitter2DData, endColor)), sizeof(FloatColor), "#00FF4019", 0, 1, 0.01, "", "", "", ""},
    {"EmissionRate", "Emission Rate", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(ParticleEmitter2DData, emissionRate)), sizeof(float), "24.0", 0.0, 2000.0, 1.0, "/s", "", "", ""},
    {"Lifetime", "Lifetime", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(ParticleEmitter2DData, lifetime)), sizeof(float), "1.0", 0.05, 30.0, 0.05, "s", "", "", ""},
    {"Speed", "Initial Speed", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(ParticleEmitter2DData, speed)), sizeof(float), "3.0", 0.0, 100.0, 0.1, "m/s", "", "", ""},
    {"SpreadDeg", "Spread Angle", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(ParticleEmitter2DData, spreadDeg)), sizeof(float), "45.0", 0.0, 360.0, 1.0, "deg", "", "", ""},
    {"StartSize", "Start Size", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(ParticleEmitter2DData, startSize)), sizeof(float), "0.22", 0.01, 20.0, 0.02, "m", "", "", ""},
    {"EndSize", "End Size", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(ParticleEmitter2DData, endSize)), sizeof(float), "0.04", 0.0, 20.0, 0.02, "m", "", "", ""},
    {"GravityY", "Gravity Y", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(ParticleEmitter2DData, gravityY)), sizeof(float), "-2.0", -100.0, 100.0, 0.1, "m/s2", "", "", ""},
    {"Emitting", "Emitting", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(ParticleEmitter2DData, emitting)), sizeof(bool), "true", 0, 1, 1, "", "", "", ""},
};

const FieldDescriptor kParticleEmitter3DFields[] = {
    {"StartColor", "Start Color", SchemaFieldKind::Color, static_cast<std::uint16_t>(offsetof(ParticleEmitter3DData, startColor)), sizeof(FloatColor), "#FFFFD959", 0, 1, 0.01, "", "", "", ""},
    {"EndColor", "End Color", SchemaFieldKind::Color, static_cast<std::uint16_t>(offsetof(ParticleEmitter3DData, endColor)), sizeof(FloatColor), "#00FF4019", 0, 1, 0.01, "", "", "", ""},
    {"EmissionRate", "Emission Rate", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(ParticleEmitter3DData, emissionRate)), sizeof(float), "32.0", 0.0, 2000.0, 1.0, "/s", "", "", ""},
    {"Lifetime", "Lifetime", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(ParticleEmitter3DData, lifetime)), sizeof(float), "0.8", 0.05, 30.0, 0.05, "s", "", "", ""},
    {"Speed", "Initial Speed", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(ParticleEmitter3DData, speed)), sizeof(float), "4.0", 0.0, 100.0, 0.1, "m/s", "", "", ""},
    {"SpreadDeg", "Spread Angle", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(ParticleEmitter3DData, spreadDeg)), sizeof(float), "35.0", 0.0, 360.0, 1.0, "deg", "", "", ""},
    {"StartSize", "Start Size", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(ParticleEmitter3DData, startSize)), sizeof(float), "0.20", 0.01, 20.0, 0.02, "m", "", "", ""},
    {"EndSize", "End Size", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(ParticleEmitter3DData, endSize)), sizeof(float), "0.03", 0.0, 20.0, 0.02, "m", "", "", ""},
    {"GravityY", "Gravity Y", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(ParticleEmitter3DData, gravityY)), sizeof(float), "-2.0", -100.0, 100.0, 0.1, "m/s2", "", "", ""},
    {"WorldSpace", "World Space", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(ParticleEmitter3DData, worldSpace)), sizeof(bool), "true", 0, 1, 1, "", "", "", ""},
    {"Emitting", "Emitting", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(ParticleEmitter3DData, emitting)), sizeof(bool), "true", 0, 1, 1, "", "", "", ""},
};

const FieldDescriptor kSequencerPlayerFields[] = {
    {"ClipPath", "Timeline Clip", SchemaFieldKind::AssetRef, 0u, 0u, "", 0, 0, 0, "", "", ".aseq", ""},
    {"PlayOnStart", "Play On Start", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(SequencerPlayerData, playOnStart)), sizeof(bool), "false", 0, 1, 1, "", "", "", ""},
    {"Loop", "Loop", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(SequencerPlayerData, loop)), sizeof(bool), "true", 0, 1, 1, "", "", "", ""},
    {"Speed", "Playback Speed", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(SequencerPlayerData, speed)), sizeof(float), "1.0", 0.0, 16.0, 0.05, "x", "", "", ""},
};

const FieldDescriptor kWorldEnvFields[] = {
    {"SkyTop", "Sky Top", SchemaFieldKind::Color, static_cast<std::uint16_t>(offsetof(WorldEnvironment, skyTop)), sizeof(FloatColor), "#FF142442", 0, 1, 0.01, "", "", "", ""},
    {"SkyHorizon", "Sky Horizon", SchemaFieldKind::Color, static_cast<std::uint16_t>(offsetof(WorldEnvironment, skyHorizon)), sizeof(FloatColor), "#FF384D6B", 0, 1, 0.01, "", "", "", ""},
    {"GroundColor", "Ground Bounce", SchemaFieldKind::Color, static_cast<std::uint16_t>(offsetof(WorldEnvironment, groundColor)), sizeof(FloatColor), "#FF1A1C21", 0, 1, 0.01, "", "", "", ""},
    {"Exposure", "Exposure", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(WorldEnvironment, exposure)), sizeof(float), "1.0", 0.05, 16.0, 0.05, "EV", "", "", ""},
    {"IblIntensity", "IBL Reflections", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(WorldEnvironment, iblIntensity)), sizeof(float), "1.0", 0.0, 8.0, 0.05, "", "", "", ""},
    {"EnableBloom", "HDR Bloom", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(WorldEnvironment, enableBloom)), sizeof(bool), "true", 0, 1, 1, "", "", "", ""},
    {"BloomThreshold", "Bloom Threshold", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(WorldEnvironment, bloomThreshold)), sizeof(float), "1.05", 0.1, 10.0, 0.05, "", "EnableBloom==true", "", ""},
    {"BloomIntensity", "Bloom Intensity", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(WorldEnvironment, bloomIntensity)), sizeof(float), "0.28", 0.0, 4.0, 0.02, "", "EnableBloom==true", "", ""},
    {"EnableSsao", "Screen-Space AO", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(WorldEnvironment, enableSsao)), sizeof(bool), "true", 0, 1, 1, "", "", "", ""},
    {"SsaoIntensity", "SSAO Strength", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(WorldEnvironment, ssaoIntensity)), sizeof(float), "0.45", 0.0, 2.0, 0.05, "", "EnableSsao==true", "", ""},
    {"EnableFxaa", "FXAA Anti-Alias", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(WorldEnvironment, enableFxaa)), sizeof(bool), "true", 0, 1, 1, "", "", "", ""},
    {"FogDensity", "Fog Density", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(WorldEnvironment, fogDensity)), sizeof(float), "0.0", 0.0, 1.0, 0.005, "", "", "", ""},
    {"FogColor", "Fog Color", SchemaFieldKind::Color, static_cast<std::uint16_t>(offsetof(WorldEnvironment, fogColor)), sizeof(FloatColor), "#FF334561", 0, 1, 0.01, "", "", "", ""},
};

const FieldDescriptor kAnimator3DFields[] = {
    {"ClipName", "Animation Clip", SchemaFieldKind::String, 0u, 0u, "", 0, 0, 0, "", "", "", ""},
    {"Speed", "Playback Speed", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(Animator3DData, speed)), sizeof(float), "1.0", 0.0, 10.0, 0.05, "x", "", "", ""},
    {"Playing", "Playing", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(Animator3DData, playing)), sizeof(bool), "true", 0, 1, 1, "", "", "", ""},
    {"Loop", "Loop", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(Animator3DData, loop)), sizeof(bool), "true", 0, 1, 1, "", "", "", ""},
    {"BlendDuration", "CrossFade Time", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(Animator3DData, blendDuration)), sizeof(float), "0.20", 0.0, 5.0, 0.02, "s", "", "", ""},
    {"AttachBoneName", "Socket Bone", SchemaFieldKind::String, 0u, 0u, "", 0, 0, 0, "", "", "", ""},
    {"AttachChildEntityId", "Socket Target", SchemaFieldKind::EntityRef, static_cast<std::uint16_t>(offsetof(Animator3DData, attachChildEntityId)), sizeof(std::uint64_t), "0", 0, 0, 1, "", "", "", ""},
};

const FieldDescriptor kCharacterBody3DFields[] = {
    {"Radius", "Capsule Radius", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(CharacterBody3DData, radius)), sizeof(float), "0.40", 0.05, 10.0, 0.05, "m", "", "", ""},
    {"Height", "Capsule Height", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(CharacterBody3DData, height)), sizeof(float), "1.80", 0.20, 20.0, 0.05, "m", "", "", ""},
    {"MaxSlopeAngle", "Max Slope Angle", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(CharacterBody3DData, maxSlopeAngleDeg)), sizeof(float), "46.0", 5.0, 85.0, 1.0, "deg", "", "", ""},
    {"StepHeight", "Stair Step Height", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(CharacterBody3DData, stepHeight)), sizeof(float), "0.35", 0.0, 2.0, 0.02, "m", "", "", ""},
    {"FloorSnapLength", "Floor Snap", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(CharacterBody3DData, floorSnapLength)), sizeof(float), "0.20", 0.0, 2.0, 0.02, "m", "", "", ""},
    {"CoyoteTime", "Coyote Time", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(CharacterBody3DData, coyoteTimeSec)), sizeof(float), "0.10", 0.0, 1.0, 0.01, "s", "", "", ""},
};

const CardActionDescriptor kNavAgent3DActions[] = {
    {"BakeNavMesh", "Bake 3D NavMesh"},
};
const FieldDescriptor kNavAgent3DFields[] = {
    {"TargetPosition", "Target Position", SchemaFieldKind::Vector3, static_cast<std::uint16_t>(offsetof(NavAgent3DData, targetPosition)), sizeof(FloatVec3), "0,0,0", -1e6, 1e6, 0.25, "m", "", "", ""},
    {"MoveSpeed", "Move Speed", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(NavAgent3DData, moveSpeed)), sizeof(float), "4.5", 0.0, 100.0, 0.1, "m/s", "", "", ""},
    {"Acceleration", "Acceleration", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(NavAgent3DData, acceleration)), sizeof(float), "16.0", 0.1, 200.0, 0.5, "m/s2", "", "", ""},
    {"StoppingDistance", "Stop Distance", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(NavAgent3DData, stoppingDistance)), sizeof(float), "0.25", 0.01, 20.0, 0.05, "m", "", "", ""},
    {"AvoidanceRadius", "RVO Radius", SchemaFieldKind::Float, static_cast<std::uint16_t>(offsetof(NavAgent3DData, avoidanceRadius)), sizeof(float), "0.50", 0.05, 10.0, 0.05, "m", "", "", ""},
    {"AutoRepath", "Auto Repath", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(NavAgent3DData, autoRepath)), sizeof(bool), "true", 0, 1, 1, "", "", "", ""},
    {"Enabled", "Enabled", SchemaFieldKind::Bool, static_cast<std::uint16_t>(offsetof(NavAgent3DData, enabled)), sizeof(bool), "true", 0, 1, 1, "", "", "", ""},
};

} // namespace

std::string BlobChunkCodec::EncodeIntGridRleBase64(const std::vector<int>& cells) {
    std::vector<std::uint8_t> raw;
    raw.reserve(4u + cells.size() * 2u);
    AppendRawLe32(raw, static_cast<std::uint32_t>(cells.size()));
    std::size_t i = 0u;
    while (i < cells.size()) {
        const int val = cells[i];
        std::uint32_t run = 1u;
        while (i + run < cells.size() && cells[i + run] == val && run < 0xFFFFu) {
            ++run;
        }
        AppendRawLe32(raw, run);
        AppendRawLe32(raw, static_cast<std::uint32_t>(val));
        i += run;
    }
    return "rle64:" + Base64Encode(raw);
}

bool BlobChunkCodec::DecodeIntGridRleBase64(std::string_view encoded, std::vector<int>& outCells) {
    if (encoded.rfind("rle64:", 0) == 0) {
        encoded.remove_prefix(6u);
    }
    std::vector<std::uint8_t> raw;
    if (!Base64Decode(encoded, raw) || raw.size() < 4u) return false;
    std::size_t off = 0u;
    std::uint32_t totalCount = 0u;
    if (!ReadRawLe32(raw, off, totalCount) || totalCount > 1024u * 1024u) return false;
    outCells.clear();
    outCells.reserve(totalCount);
    while (off < raw.size() && outCells.size() < totalCount) {
        std::uint32_t run = 0u, valU32 = 0u;
        if (!ReadRawLe32(raw, off, run) || !ReadRawLe32(raw, off, valU32) || run == 0u) return false;
        const std::size_t capRun = std::min<std::size_t>(run, totalCount - outCells.size());
        outCells.insert(outCells.end(), capRun, static_cast<int>(valU32));
    }
    return outCells.size() == totalCount;
}

const ComponentRegistry& ComponentRegistry::Global() noexcept {
    static const ComponentRegistry instance;
    return instance;
}

ComponentRegistry::ComponentRegistry() {
    RegisterBuiltIns();
}

void ComponentRegistry::RegisterBuiltIns() {
    auto reg = [this](
                   const char* canonicalName,
                   const char* displayName,
                   const char* category,
                   const char* iconKey,
                   std::uint32_t sz,
                   std::uint16_t al,
                   bool removable,
                   const FieldDescriptor* fields,
                   std::size_t fieldCnt,
                   const CardActionDescriptor* actions,
                   std::size_t actionCnt,
                   void (*ctor)(void*) noexcept,
                   void (*dtor)(void*) noexcept,
                   bool (*patchFn)(void*, std::uint16_t, const void*, std::uint16_t) noexcept) {
        ComponentTypeDesc d{};
        d.typeId = HashComponentType(canonicalName);
        d.canonicalName = canonicalName;
        d.displayName = displayName;
        d.category = category;
        d.iconKey = iconKey;
        d.structSize = sz;
        d.structAlign = al;
        d.removable = removable;
        d.fields = fields;
        d.fieldCount = static_cast<std::uint32_t>(fieldCnt);
        d.actions = actions;
        d.actionCount = static_cast<std::uint32_t>(actionCnt);
        d.constructDefault = ctor;
        d.destruct = dtor;
        d.patchPodField = patchFn;
        descriptors_.push_back(d);
    };

    reg("Transform", "Transform", "Spatial", "transform", sizeof(FloatTransform3D), alignof(FloatTransform3D), false,
        kTransformFields, std::size(kTransformFields), kTransformActions, std::size(kTransformActions),
        &DefaultConstructThunk<FloatTransform3D>, &DestructThunk<FloatTransform3D>, &PatchPodFieldThunk<FloatTransform3D>);

    reg("CameraComponent", "Camera", "Rendering", "camera", sizeof(CameraComponent), alignof(CameraComponent), true,
        kCameraFields, std::size(kCameraFields), kCameraActions, std::size(kCameraActions),
        &DefaultConstructThunk<CameraComponent>, &DestructThunk<CameraComponent>, &PatchPodFieldThunk<CameraComponent>);

    reg("MeshRenderer3D", "Mesh Renderer 3D", "Rendering", "mesh_cube", sizeof(MeshRenderer3D), alignof(MeshRenderer3D), true,
        kMesh3DFields, std::size(kMesh3DFields), nullptr, 0u,
        &DefaultConstructThunk<MeshRenderer3D>, &DestructThunk<MeshRenderer3D>, &PatchPodFieldThunk<MeshRenderer3D>);

    reg("DirectionalLight3D", "Directional Light", "Lighting", "light_sun", sizeof(DirectionalLight3D), alignof(DirectionalLight3D), true,
        kDirLightFields, std::size(kDirLightFields), nullptr, 0u,
        &DefaultConstructThunk<DirectionalLight3D>, &DestructThunk<DirectionalLight3D>, &PatchPodFieldThunk<DirectionalLight3D>);

    reg("PointLight3D", "Point Light", "Lighting", "light_point", sizeof(PointLight3D), alignof(PointLight3D), true,
        kPointLightFields, std::size(kPointLightFields), nullptr, 0u,
        &DefaultConstructThunk<PointLight3D>, &DestructThunk<PointLight3D>, &PatchPodFieldThunk<PointLight3D>);

    reg("SpotLight3D", "Spot Light", "Lighting", "light_spot", sizeof(SpotLight3D), alignof(SpotLight3D), true,
        kSpotLightFields, std::size(kSpotLightFields), nullptr, 0u,
        &DefaultConstructThunk<SpotLight3D>, &DestructThunk<SpotLight3D>, &PatchPodFieldThunk<SpotLight3D>);

    reg("SpriteRenderer2D", "Sprite Renderer 2D", "2D", "sprite", sizeof(SpriteRenderer2D), alignof(SpriteRenderer2D), true,
        kSprite2DFields, std::size(kSprite2DFields), nullptr, 0u,
        &DefaultConstructThunk<SpriteRenderer2D>, &DestructThunk<SpriteRenderer2D>, &PatchPodFieldThunk<SpriteRenderer2D>);

    reg("Tilemap2D", "Tilemap 2D", "2D", "tilemap", sizeof(Tilemap2D), alignof(Tilemap2D), true,
        kTilemap2DFields, std::size(kTilemap2DFields), nullptr, 0u,
        &DefaultConstructThunk<Tilemap2D>, &DestructThunk<Tilemap2D>, &PatchPodFieldThunk<Tilemap2D>);

    reg("RigidBody2D", "RigidBody 2D", "Physics", "physics_2d", sizeof(RigidBody2DData), alignof(RigidBody2DData), true,
        kRigidBody2DFields, std::size(kRigidBody2DFields), nullptr, 0u,
        &DefaultConstructThunk<RigidBody2DData>, &DestructThunk<RigidBody2DData>, &PatchPodFieldThunk<RigidBody2DData>);

    reg("RigidBody3D", "RigidBody 3D", "Physics", "physics_3d", sizeof(RigidBody3DData), alignof(RigidBody3DData), true,
        kRigidBody3DFields, std::size(kRigidBody3DFields), nullptr, 0u,
        &DefaultConstructThunk<RigidBody3DData>, &DestructThunk<RigidBody3DData>, &PatchPodFieldThunk<RigidBody3DData>);

    reg("Collider2D", "Collider 2D", "Physics", "collider_2d", sizeof(Collider2DData), alignof(Collider2DData), true,
        kCollider2DFields, std::size(kCollider2DFields), nullptr, 0u,
        &DefaultConstructThunk<Collider2DData>, &DestructThunk<Collider2DData>, &PatchPodFieldThunk<Collider2DData>);

    reg("Collider3D", "Collider 3D", "Physics", "collider", sizeof(Collider3DData), alignof(Collider3DData), true,
        kCollider3DFields, std::size(kCollider3DFields), nullptr, 0u,
        &DefaultConstructThunk<Collider3DData>, &DestructThunk<Collider3DData>, &PatchPodFieldThunk<Collider3DData>);

    reg("AudioSource", "Audio Source", "Audio", "audio", sizeof(AudioSourceData), alignof(AudioSourceData), true,
        kAudioSourceFields, std::size(kAudioSourceFields), nullptr, 0u,
        &DefaultConstructThunk<AudioSourceData>, &DestructThunk<AudioSourceData>, &PatchPodFieldThunk<AudioSourceData>);

    reg("UiDocumentMount", "WorldSpaceUI Host", "UI", "xaml", sizeof(UiDocumentMountData), alignof(UiDocumentMountData), true,
        kUiMountFields, std::size(kUiMountFields), kUiMountActions, std::size(kUiMountActions),
        &DefaultConstructThunk<UiDocumentMountData>, &DestructThunk<UiDocumentMountData>, &PatchPodFieldThunk<UiDocumentMountData>);

    reg("MotionScene", "Motion Actor", "Animation", "autokey", sizeof(MotionSceneData), alignof(MotionSceneData), true,
        kMotionFields, std::size(kMotionFields), kMotionActions, std::size(kMotionActions),
        &DefaultConstructThunk<MotionSceneData>, &DestructThunk<MotionSceneData>, &PatchPodFieldThunk<MotionSceneData>);

    reg("CharacterBody2D", "CharacterBody 2D", "Physics", "physics_2d", sizeof(CharacterBody2DData), alignof(CharacterBody2DData), true,
        kCharacterBody2DFields, std::size(kCharacterBody2DFields), nullptr, 0u,
        &DefaultConstructThunk<CharacterBody2DData>, &DestructThunk<CharacterBody2DData>, &PatchPodFieldThunk<CharacterBody2DData>);

    reg("PointLight2D", "Point Light 2D", "2D", "light_point", sizeof(PointLight2DData), alignof(PointLight2DData), true,
        kPointLight2DFields, std::size(kPointLight2DFields), nullptr, 0u,
        &DefaultConstructThunk<PointLight2DData>, &DestructThunk<PointLight2DData>, &PatchPodFieldThunk<PointLight2DData>);

    reg("ParticleEmitter2D", "Particle Emitter 2D", "2D", "sparkle", sizeof(ParticleEmitter2DData), alignof(ParticleEmitter2DData), true,
        kParticleEmitter2DFields, std::size(kParticleEmitter2DFields), nullptr, 0u,
        &DefaultConstructThunk<ParticleEmitter2DData>, &DestructThunk<ParticleEmitter2DData>, &PatchPodFieldThunk<ParticleEmitter2DData>);

    reg("ParticleEmitter3D", "Particle Emitter 3D", "Rendering", "sparkle", sizeof(ParticleEmitter3DData), alignof(ParticleEmitter3DData), true,
        kParticleEmitter3DFields, std::size(kParticleEmitter3DFields), nullptr, 0u,
        &DefaultConstructThunk<ParticleEmitter3DData>, &DestructThunk<ParticleEmitter3DData>, &PatchPodFieldThunk<ParticleEmitter3DData>);

    reg("WorldEnvironment", "World Environment", "Lighting", "globe", sizeof(WorldEnvironment), alignof(WorldEnvironment), true,
        kWorldEnvFields, std::size(kWorldEnvFields), nullptr, 0u,
        &DefaultConstructThunk<WorldEnvironment>, &DestructThunk<WorldEnvironment>, &PatchPodFieldThunk<WorldEnvironment>);

    reg("Animator3D", "Animator 3D", "Animation", "autokey", sizeof(Animator3DData), alignof(Animator3DData), true,
        kAnimator3DFields, std::size(kAnimator3DFields), nullptr, 0u,
        &DefaultConstructThunk<Animator3DData>, &DestructThunk<Animator3DData>, &PatchPodFieldThunk<Animator3DData>);

    reg("CharacterBody3D", "CharacterBody 3D", "Physics", "physics_3d", sizeof(CharacterBody3DData), alignof(CharacterBody3DData), true,
        kCharacterBody3DFields, std::size(kCharacterBody3DFields), nullptr, 0u,
        &DefaultConstructThunk<CharacterBody3DData>, &DestructThunk<CharacterBody3DData>, &PatchPodFieldThunk<CharacterBody3DData>);

    reg("NavAgent3D", "NavAgent 3D", "Navigation", "compass", sizeof(NavAgent3DData), alignof(NavAgent3DData), true,
        kNavAgent3DFields, std::size(kNavAgent3DFields), kNavAgent3DActions, std::size(kNavAgent3DActions),
        &DefaultConstructThunk<NavAgent3DData>, &DestructThunk<NavAgent3DData>, &PatchPodFieldThunk<NavAgent3DData>);

    reg("SequencerPlayer", "Sequencer Player", "Animation", "autokey", sizeof(SequencerPlayerData), alignof(SequencerPlayerData), true,
        kSequencerPlayerFields, std::size(kSequencerPlayerFields), nullptr, 0u,
        &DefaultConstructThunk<SequencerPlayerData>, &DestructThunk<SequencerPlayerData>, &PatchPodFieldThunk<SequencerPlayerData>);
}

const ComponentTypeDesc* ComponentRegistry::FindById(ComponentTypeId typeId) const noexcept {
    for (const auto& d : descriptors_) {
        if (d.typeId == typeId) return &d;
    }
    return nullptr;
}

const ComponentTypeDesc* ComponentRegistry::FindByName(std::string_view name) const noexcept {
    for (const auto& d : descriptors_) {
        if (name == d.canonicalName) return &d;
    }
    if (name == "Camera") return FindByName("CameraComponent");
    if (name == "BoxCollider2D") return FindByName("Collider2D");
    if (name == "BoxCollider3D") return FindByName("Collider3D");
    return nullptr;
}

const FieldDescriptor* ComponentRegistry::FindField(
    ComponentTypeId typeId,
    std::string_view fieldName) const noexcept {
    const ComponentTypeDesc* desc = FindById(typeId);
    if (!desc || !desc->fields) return nullptr;
    for (std::uint32_t i = 0; i < desc->fieldCount; ++i) {
        if (fieldName == desc->fields[i].name) return &desc->fields[i];
    }
    return nullptr;
}

std::string ComponentRegistry::ExportSchemasJson() const {
    std::ostringstream os;
    os << "[";
    for (std::size_t i = 0; i < descriptors_.size(); ++i) {
        if (i > 0u) os << ",";
        const auto& d = descriptors_[i];
        os << "{\"typeId\":\"" << d.canonicalName << "\""
           << ",\"typeHash\":" << d.typeId
           << ",\"displayName\":\"" << d.displayName << "\""
           << ",\"category\":\"" << d.category << "\""
           << ",\"icon\":\"" << d.iconKey << "\""
           << ",\"removable\":" << (d.removable ? "true" : "false");
        if (d.actions && d.actionCount > 0u) {
            os << ",\"actions\":[";
            for (std::uint32_t a = 0; a < d.actionCount; ++a) {
                if (a > 0u) os << ",";
                os << "{\"id\":\"" << d.actions[a].id << "\",\"label\":\"" << d.actions[a].label << "\"}";
            }
            os << "]";
        }
        os << ",\"fields\":[";
        for (std::uint32_t f = 0; f < d.fieldCount; ++f) {
            if (f > 0u) os << ",";
            const auto& fd = d.fields[f];
            os << "{\"path\":\"" << fd.name << "\""
               << ",\"label\":\"" << fd.label << "\""
               << ",\"kind\":\"" << KindName(fd.kind) << "\""
               << ",\"byteOffset\":" << fd.byteOffset
               << ",\"byteSize\":" << fd.byteSize
               << ",\"default\":\"" << (fd.defaultLiteral ? fd.defaultLiteral : "") << "\"";
            if (fd.kind == SchemaFieldKind::Float || fd.kind == SchemaFieldKind::Int) {
                os << ",\"min\":" << fd.minVal << ",\"max\":" << fd.maxVal << ",\"step\":" << fd.step;
            }
            if (fd.unit && fd.unit[0] != '\0') os << ",\"unit\":\"" << fd.unit << "\"";
            if (fd.visibleWhen && fd.visibleWhen[0] != '\0') os << ",\"visibleWhen\":\"" << fd.visibleWhen << "\"";
            if (fd.assetFilterExt && fd.assetFilterExt[0] != '\0') os << ",\"filterExt\":\"" << fd.assetFilterExt << "\"";
            if (fd.enumCsv && fd.enumCsv[0] != '\0') {
                os << ",\"options\":[";
                std::string_view csv(fd.enumCsv);
                std::size_t pos = 0u;
                bool firstOpt = true;
                while (pos <= csv.size()) {
                    const std::size_t comma = csv.find(',', pos);
                    const std::string_view opt = (comma == std::string_view::npos) ? csv.substr(pos) : csv.substr(pos, comma - pos);
                    if (!firstOpt) os << ",";
                    firstOpt = false;
                    os << "\"" << opt << "\"";
                    if (comma == std::string_view::npos) break;
                    pos = comma + 1u;
                }
                os << "]";
            }
            os << "}";
        }
        os << "]}";
    }
    os << "]";
    return os.str();
}

} // namespace aero_engine::ecs
