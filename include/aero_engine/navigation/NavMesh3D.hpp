#pragma once

#include "aero_engine/world/SceneDocument.hpp"

#include <cstdint>
#include <filesystem>
#include <vector>

namespace aero_engine {

struct NavMeshBakeSettings {
    float cellSize = 0.5f;
    float agentRadius = 0.35f;
    float agentHeight = 1.8f;
    float agentMaxClimb = 0.45f;
    float agentMaxSlopeDeg = 46.0f;
};

struct NavSpanCell {
    std::uint32_t id = 0u;
    int gx = 0;
    int gz = 0;
    FloatVec3 center{0.0f, 0.0f, 0.0f};
    float halfSize = 0.25f;
    std::vector<std::uint32_t> neighbors;
};

class NavMesh3D {
public:
    NavMesh3D() = default;

    void Clear() noexcept;
    [[nodiscard]] bool Empty() const noexcept { return cells_.empty(); }
    [[nodiscard]] std::size_t WalkableCellCount() const noexcept { return cells_.size(); }
    [[nodiscard]] const std::vector<NavSpanCell>& Cells() const noexcept { return cells_; }
    [[nodiscard]] const NavMeshBakeSettings& Settings() const noexcept { return settings_; }

    bool BakeFromScene(
        const SceneDocument& doc,
        const NavMeshBakeSettings& settings = {},
        const std::filesystem::path& assetRootDir = {});

    [[nodiscard]] bool SampleNearestPoint(
        const FloatVec3& queryPos,
        float maxSearchRadius,
        FloatVec3& outNavPoint,
        std::uint32_t* outCellId = nullptr) const noexcept;

    [[nodiscard]] bool FindPath(
        const FloatVec3& startPos,
        const FloatVec3& goalPos,
        std::vector<FloatVec3>& outWaypoints) const;

private:
    struct SolidInterval {
        float minY = 0.0f;
        float maxY = 0.0f;
    };

    [[nodiscard]] const NavSpanCell* FindCellInColumn(int gx, int gz, float refY, float maxVertDiff) const noexcept;
    [[nodiscard]] bool HasDirectWalkableSight(const NavSpanCell& a, const NavSpanCell& b) const noexcept;

    NavMeshBakeSettings settings_{};
    float originX_ = 0.0f;
    float originZ_ = 0.0f;
    int gridW_ = 0;
    int gridH_ = 0;
    std::vector<NavSpanCell> cells_;
    std::vector<std::vector<std::uint32_t>> columnCells_; // [gz * gridW_ + gx] -> cell indices
};

} // namespace aero_engine
