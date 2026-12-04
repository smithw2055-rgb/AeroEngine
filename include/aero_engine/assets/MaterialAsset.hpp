#pragma once

#include "aero_engine/world/SceneDocument.hpp"
#include "realscript/text/AssetGuid.h"

#include <filesystem>
#include <string>
#include <string_view>

namespace aero_engine {

struct MaterialAsset {
    realscript::text::AssetGuid guid{};
    std::string name = "DefaultMaterial";
    FloatColor albedo{0.85f, 0.88f, 0.92f, 1.0f};
    float metallic = 0.1f;
    float roughness = 0.55f;
    FloatColor emissive{0.0f, 0.0f, 0.0f, 1.0f};
    std::string baseColorTexPath;
    std::string normalTexPath;
    std::string metallicRoughnessTexPath;
    std::string emissiveTexPath;
    std::string customShaderGraphPath;
    bool doubleSided = false;
    bool alphaBlend = false;
    bool unlit = false;

    MaterialAsset();

    [[nodiscard]] std::string SerializeToText() const;
    [[nodiscard]] bool ParseFromText(std::string_view text, std::string* outError = nullptr);
    [[nodiscard]] bool SaveToFile(const std::filesystem::path& path, std::string* outError = nullptr) const;
    [[nodiscard]] bool LoadFromFile(const std::filesystem::path& path, std::string* outError = nullptr);
};

} // namespace aero_engine
