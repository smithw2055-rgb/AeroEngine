#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace aero_engine {

struct TextureImageData {
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::vector<std::uint8_t> rgba; // width * height * 4, top-left origin, RGBA8

    [[nodiscard]] bool Valid() const noexcept {
        return width > 0u && height > 0u &&
               rgba.size() == static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4u;
    }
};

struct TextureAtlasSlice {
    std::string name;
    std::uint64_t nameHash64 = 0u;
    int pxX = 0;
    int pxY = 0;
    int pxW = 0;
    int pxH = 0;
    float u0 = 0.0f;
    float v0 = 0.0f;
    float u1 = 1.0f;
    float v1 = 1.0f;
    float pivotX = 0.5f;
    float pivotY = 0.5f;
    bool hasPixelRect = false;
    bool hasExplicitUv = false;
    bool hasPivot = false;
    bool hasNineSlice = false;
    float nineSliceBordersPx[4]{0.0f, 0.0f, 0.0f, 0.0f}; // L, T, R, B in pixels
};

enum class TileCollisionKind : int {
    Inherit = 0,
    None = 1,
    FullRect = 2,
    CustomRect = 3,
    SlopeLeft = 4,
    SlopeRight = 5,
    Polygon = 6,
};

struct TileImportMetadata {
    int tileId = 0;
    std::string name;
    TileCollisionKind collisionKind = TileCollisionKind::Inherit;
    float colBox[4]{0.0f, 0.0f, 1.0f, 1.0f}; // normalized x, y, w, h (0..1, bottom-left origin)
    std::vector<float> colPolygon;
    bool oneWay = false;
    std::uint32_t collisionLayer = 0u; // 0 = inherit layer
    bool walkable = true;
    bool buildable = true;
    bool blocksVision = false;
    bool hazard = false;
    bool liquid = false;
    bool ramp = false;
    float moveCost = 1.0f;
    std::string terrainTag;
    int terrainSet = 0;
    int bitmask = 0;
};

struct TextureImportMetadata {
    bool valid = false;
    bool nearestFilter = false;
    bool clampWrap = false;
    bool srgb = true;
    float pixelsPerUnit = 100.0f;
    int texW = 0;
    int texH = 0;
    int gridCols = 0;
    int gridRows = 0;
    bool hasNineSlice = false;
    float nineSliceBordersPx[4]{0.0f, 0.0f, 0.0f, 0.0f}; // L, T, R, B in pixels
    std::vector<TextureAtlasSlice> slices;
    std::unordered_map<std::uint64_t, std::size_t> sliceIndexByHash;
    std::vector<TileImportMetadata> tiles;

    void RebuildSliceIndex();
    [[nodiscard]] const TextureAtlasSlice* FindSlice(std::string_view sliceName) const noexcept;
    [[nodiscard]] const TextureAtlasSlice* FindSliceByHash(std::uint64_t hash64, std::string_view sliceName = {}) const noexcept;
    [[nodiscard]] const TileImportMetadata* FindTile(int tileId) const noexcept;
};

class TextureLoader {
public:
    // Loads PNG (8-bit Gray/RGB/Palette/GrayAlpha/RGBA, stored/fixed/dynamic DEFLATE),
    // BMP (24/32-bit), TGA (24/32-bit uncompressed/RLE & 8-bit gray), and PPM/PGM (P3/P5/P6).
    [[nodiscard]] static bool LoadFromFile(
        const std::filesystem::path& path,
        TextureImageData& outImage,
        std::string* outError = nullptr);

    [[nodiscard]] static bool ParseImportMetadata(
        std::string_view text,
        TextureImportMetadata& outMeta);

    [[nodiscard]] static bool LoadImportMetadataForTexture(
        const std::filesystem::path& texturePath,
        TextureImportMetadata& outMeta);

    [[nodiscard]] static bool LoadFromMemory(
        const std::uint8_t* bytes,
        std::size_t size,
        TextureImageData& outImage,
        std::string* outError = nullptr);

    [[nodiscard]] static bool LoadFromDataUri(
        std::string_view dataUri,
        TextureImageData& outImage,
        std::string* outError = nullptr);

    [[nodiscard]] static std::vector<std::uint8_t> DecodeBase64(std::string_view encoded);

    // Deterministic procedural textures & fallback generators
    [[nodiscard]] static TextureImageData MakeSolidColor(
        std::uint32_t width,
        std::uint32_t height,
        std::uint8_t r,
        std::uint8_t g,
        std::uint8_t b,
        std::uint8_t a = 255u);

    [[nodiscard]] static TextureImageData MakeCheckerboard(
        std::uint32_t width = 64u,
        std::uint32_t height = 64u,
        std::uint32_t cellSize = 8u);

    // Deterministic zero-dep RGBA8 PNG encoder (uncompressed zlib blocks + CRC32 + Adler32)
    [[nodiscard]] static bool EncodePng(
        const TextureImageData& image,
        std::vector<std::uint8_t>& outBytes);
};

} // namespace aero_engine
