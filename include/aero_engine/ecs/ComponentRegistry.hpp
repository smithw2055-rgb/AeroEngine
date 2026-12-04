#pragma once

#include "aero_engine/world/SceneDocument.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace aero_engine::ecs {

using ComponentTypeId = std::uint32_t;

[[nodiscard]] constexpr ComponentTypeId HashComponentType(std::string_view canonicalName) noexcept {
    std::uint32_t h = 2166136261u;
    for (unsigned char c : canonicalName) {
        h ^= static_cast<std::uint32_t>(c);
        h *= 16777619u;
    }
    return h == 0u ? 1u : h;
}

enum class SchemaFieldKind : std::uint8_t {
    Bool = 0,
    Int = 1,
    Float = 2,
    String = 3,
    Enum = 4,
    Vector2 = 5,
    Vector3 = 6,
    Color = 7,
    ColorHDR = 8,
    AssetRef = 9,
    EntityRef = 10,
    BlobChunk = 11,
};

struct FieldDescriptor {
    const char* name = "";
    const char* label = "";
    SchemaFieldKind kind = SchemaFieldKind::String;
    std::uint16_t byteOffset = 0u;
    std::uint16_t byteSize = 0u;
    const char* defaultLiteral = "";
    double minVal = -1e9;
    double maxVal = 1e9;
    double step = 0.1;
    const char* unit = "";
    const char* visibleWhen = "";
    const char* assetFilterExt = "";
    const char* enumCsv = "";
};

struct CardActionDescriptor {
    const char* id = "";
    const char* label = "";
};

// Zero-RTTI (/GR- safe) compile-time component reflection descriptor.
struct ComponentTypeDesc {
    ComponentTypeId typeId = 0u;
    const char* canonicalName = "";
    const char* displayName = "";
    const char* category = "General";
    const char* iconKey = "component";
    std::uint32_t structSize = 0u;
    std::uint16_t structAlign = 1u;
    bool removable = true;
    const FieldDescriptor* fields = nullptr;
    std::uint32_t fieldCount = 0u;
    const CardActionDescriptor* actions = nullptr;
    std::uint32_t actionCount = 0u;

    void (*constructDefault)(void* dst) noexcept = nullptr;
    void (*destruct)(void* dst) noexcept = nullptr;
    bool (*patchPodField)(void* dstComp, std::uint16_t fieldOffset, const void* srcBytes, std::uint16_t byteSize) noexcept = nullptr;
};

// Compact RLE + Base64 codec for large integer/byte arrays (e.g. Tilemap2D chunks in .ascene v2)
class BlobChunkCodec {
public:
    [[nodiscard]] static std::string EncodeIntGridRleBase64(const std::vector<int>& cells);
    [[nodiscard]] static bool DecodeIntGridRleBase64(std::string_view encoded, std::vector<int>& outCells);
};

class ComponentRegistry {
public:
    [[nodiscard]] static const ComponentRegistry& Global() noexcept;

    [[nodiscard]] const ComponentTypeDesc* FindById(ComponentTypeId typeId) const noexcept;
    [[nodiscard]] const ComponentTypeDesc* FindByName(std::string_view name) const noexcept;
    [[nodiscard]] const FieldDescriptor* FindField(
        ComponentTypeId typeId,
        std::string_view fieldName) const noexcept;

    [[nodiscard]] const std::vector<ComponentTypeDesc>& AllDescriptors() const noexcept { return descriptors_; }

    // Exports complete Tier-1 ComponentSchema JSON manifest for AeroStudio handshake
    [[nodiscard]] std::string ExportSchemasJson() const;

private:
    ComponentRegistry();
    void RegisterBuiltIns();

    std::vector<ComponentTypeDesc> descriptors_;
};

} // namespace aero_engine::ecs
