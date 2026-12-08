#include "aero_engine/assets/TileSetAsset.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>

namespace aero_engine {

namespace {

[[nodiscard]] std::string_view TrimSv(std::string_view s) noexcept {
    while (!s.empty() && (s.front() == ' ' || s.front() == '\t' || s.front() == '\r' || s.front() == '\n')) {
        s.remove_prefix(1);
    }
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r' || s.back() == '\n')) {
        s.remove_suffix(1);
    }
    return s;
}

[[nodiscard]] std::string EscapeStr(std::string_view s) {
    std::string out;
    out.reserve(s.size() + 2u);
    out.push_back('"');
    for (char c : s) {
        if (c == '"') out += "\\\"";
        else if (c == '\\') out += "\\\\";
        else if (c == '\n') out += "\\n";
        else if (c == '\r') out += "\\r";
        else out.push_back(c);
    }
    out.push_back('"');
    return out;
}

[[nodiscard]] std::string ExtractAttr(std::string_view line, std::string_view key) {
    std::size_t pos = 0u;
    while (pos < line.size()) {
        const std::size_t found = line.find(key, pos);
        if (found == std::string_view::npos) break;
        const bool leftOk = (found == 0u || line[found - 1u] == ' ' || line[found - 1u] == '\t');
        const std::size_t eqPos = found + key.size();
        if (leftOk && eqPos < line.size() && line[eqPos] == '=') {
            std::size_t valStart = eqPos + 1u;
            if (valStart < line.size() && line[valStart] == '"') {
                ++valStart;
                std::string out;
                while (valStart < line.size()) {
                    const char ch = line[valStart++];
                    if (ch == '\\' && valStart < line.size()) {
                        const char esc = line[valStart++];
                        if (esc == 'n') out.push_back('\n');
                        else if (esc == 'r') out.push_back('\r');
                        else out.push_back(esc);
                    } else if (ch == '"') {
                        break;
                    } else {
                        out.push_back(ch);
                    }
                }
                return out;
            }
            std::size_t valEnd = valStart;
            while (valEnd < line.size() && line[valEnd] != ' ' && line[valEnd] != '\t' &&
                   line[valEnd] != '\r' && line[valEnd] != '\n' && line[valEnd] != ']') {
                ++valEnd;
            }
            return std::string(line.substr(valStart, valEnd - valStart));
        }
        pos = found + 1u;
    }
    return {};
}

[[nodiscard]] std::string UnquoteValue(std::string_view sv) {
    sv = TrimSv(sv);
    if (sv.size() >= 2u && sv.front() == '"' && sv.back() == '"') {
        std::string out;
        out.reserve(sv.size() - 2u);
        for (std::size_t i = 1u; i + 1u < sv.size(); ++i) {
            if (sv[i] == '\\' && i + 2u < sv.size()) {
                const char n = sv[++i];
                if (n == 'n') out.push_back('\n');
                else if (n == 'r') out.push_back('\r');
                else out.push_back(n);
            } else {
                out.push_back(sv[i]);
            }
        }
        return out;
    }
    return std::string(sv);
}

[[nodiscard]] bool ParseInt(std::string_view sv, int& out) noexcept {
    const std::string tmp = UnquoteValue(sv);
    if (tmp.empty()) return false;
    char* endPtr = nullptr;
    const long v = std::strtol(tmp.c_str(), &endPtr, 10);
    if (endPtr == tmp.c_str()) return false;
    out = static_cast<int>(v);
    return true;
}

[[nodiscard]] bool ParseFloat(std::string_view sv, float& out) noexcept {
    const std::string tmp = UnquoteValue(sv);
    if (tmp.empty()) return false;
    char* endPtr = nullptr;
    const float v = std::strtof(tmp.c_str(), &endPtr);
    if (endPtr == tmp.c_str() || !std::isfinite(v)) return false;
    out = v;
    return true;
}

[[nodiscard]] bool ParseBool(std::string_view sv, bool defVal = false) noexcept {
    const std::string tmp = UnquoteValue(sv);
    if (tmp.empty()) return defVal;
    return tmp == "true" || tmp == "True" || tmp == "1";
}

[[nodiscard]] std::vector<int> ParseIntCsv(std::string_view sv) {
    const std::string clean = UnquoteValue(sv);
    std::vector<int> out;
    std::size_t pos = 0u;
    while (pos <= clean.size()) {
        const std::size_t cm = clean.find(',', pos);
        const std::string tok = (cm == std::string::npos) ? clean.substr(pos) : clean.substr(pos, cm - pos);
        int v = 0;
        if (ParseInt(tok, v)) out.push_back(v);
        if (cm == std::string::npos) break;
        pos = cm + 1u;
    }
    return out;
}

[[nodiscard]] std::vector<float> ParseFloatCsv(std::string_view sv) {
    const std::string clean = UnquoteValue(sv);
    std::vector<float> out;
    std::size_t pos = 0u;
    while (pos <= clean.size()) {
        const std::size_t cm = clean.find(',', pos);
        const std::string tok = (cm == std::string::npos) ? clean.substr(pos) : clean.substr(pos, cm - pos);
        float v = 0.0f;
        if (ParseFloat(tok, v)) out.push_back(v);
        if (cm == std::string::npos) break;
        pos = cm + 1u;
    }
    return out;
}

[[nodiscard]] std::string FmtFloat(float v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.4f", static_cast<double>(std::isfinite(v) ? v : 0.0f));
    return std::string(buf);
}

[[nodiscard]] const char* ColKindToStr(TileSetCollisionKind k) noexcept {
    switch (k) {
    case TileSetCollisionKind::None: return "none";
    case TileSetCollisionKind::FullRect: return "full";
    case TileSetCollisionKind::CustomRect: return "custom";
    case TileSetCollisionKind::SlopeLeft: return "slope_l";
    case TileSetCollisionKind::SlopeRight: return "slope_r";
    case TileSetCollisionKind::Polygon: return "poly";
    case TileSetCollisionKind::Inherit:
    default: return "inherit";
    }
}

[[nodiscard]] TileSetCollisionKind ParseColKind(std::string_view s) noexcept {
    std::string low;
    low.reserve(s.size());
    for (char c : s) {
        low.push_back((c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c);
    }
    if (low == "none") return TileSetCollisionKind::None;
    if (low == "full" || low == "fullrect") return TileSetCollisionKind::FullRect;
    if (low == "custom" || low == "customrect" || low == "box") return TileSetCollisionKind::CustomRect;
    if (low == "slope_l" || low == "slopeleft") return TileSetCollisionKind::SlopeLeft;
    if (low == "slope_r" || low == "sloperight") return TileSetCollisionKind::SlopeRight;
    if (low == "poly" || low == "polygon") return TileSetCollisionKind::Polygon;
    return TileSetCollisionKind::Inherit;
}

[[nodiscard]] const char* TerrainModeToStr(TileSetTerrainMode m) noexcept {
    switch (m) {
    case TileSetTerrainMode::WangCorner: return "WangCorner";
    case TileSetTerrainMode::WangEdge: return "WangEdge";
    case TileSetTerrainMode::ElevationCliff: return "ElevationCliff";
    case TileSetTerrainMode::RuleList: return "RuleList";
    case TileSetTerrainMode::Blob47:
    default: return "Blob47";
    }
}

[[nodiscard]] TileSetTerrainMode ParseTerrainMode(std::string_view s) noexcept {
    if (s == "WangCorner") return TileSetTerrainMode::WangCorner;
    if (s == "WangEdge") return TileSetTerrainMode::WangEdge;
    if (s == "ElevationCliff") return TileSetTerrainMode::ElevationCliff;
    if (s == "RuleList") return TileSetTerrainMode::RuleList;
    return TileSetTerrainMode::Blob47;
}

void Rotate3x3Cw(std::array<std::int8_t, 9>& m) noexcept {
    // 0 1 2      6 3 0
    // 3 4 5  ->  7 4 1
    // 6 7 8      8 5 2
    const auto old = m;
    m[0] = old[6]; m[1] = old[3]; m[2] = old[0];
    m[3] = old[7]; m[4] = old[4]; m[5] = old[1];
    m[6] = old[8]; m[7] = old[5]; m[8] = old[2];
}

void FlipH3x3(std::array<std::int8_t, 9>& m) noexcept {
    std::swap(m[0], m[2]);
    std::swap(m[3], m[5]);
    std::swap(m[6], m[8]);
}

void FlipV3x3(std::array<std::int8_t, 9>& m) noexcept {
    std::swap(m[0], m[6]);
    std::swap(m[1], m[7]);
    std::swap(m[2], m[8]);
}

} // namespace

const TileSetTerrainEntry* TileSetTerrainSet::FindTerrain(int terrainId) const noexcept {
    for (const auto& t : terrains) {
        if (t.id == terrainId) return &t;
    }
    return nullptr;
}

TileSetAsset::TileSetAsset() {
    guid = realscript::text::AssetGuid::fromCanonicalName("tileset", "DefaultTileSet");
}

void TileSetAsset::RebuildIndexIfNeeded() const {
    if (!tileIndexDirty_) return;
    tileIndexCache_.clear();
    tileIndexCache_.reserve(tiles.size());
    for (std::size_t i = 0u; i < tiles.size(); ++i) {
        tileIndexCache_[tiles[i].id] = i;
    }
    tileIndexDirty_ = false;
}

const TileSetSource* TileSetAsset::FindSource(int sourceId) const noexcept {
    for (const auto& s : sources) {
        if (s.id == sourceId) return &s;
    }
    return sources.empty() ? nullptr : &sources.front();
}

TileSetSource* TileSetAsset::FindSourceMutable(int sourceId) noexcept {
    for (auto& s : sources) {
        if (s.id == sourceId) return &s;
    }
    return nullptr;
}

const TileSetTileDef* TileSetAsset::FindTile(int tileId) const noexcept {
    RebuildIndexIfNeeded();
    const auto it = tileIndexCache_.find(tileId);
    if (it != tileIndexCache_.end() && it->second < tiles.size()) {
        return &tiles[it->second];
    }
    return nullptr;
}

TileSetTileDef* TileSetAsset::FindTileMutable(int tileId) noexcept {
    RebuildIndexIfNeeded();
    const auto it = tileIndexCache_.find(tileId);
    if (it != tileIndexCache_.end() && it->second < tiles.size()) {
        return &tiles[it->second];
    }
    return nullptr;
}

TileSetTileDef& TileSetAsset::EnsureTile(int tileId) {
    if (auto* existing = FindTileMutable(tileId)) {
        return *existing;
    }
    TileSetTileDef def{};
    def.id = tileId;
    if (!sources.empty()) {
        const auto& src = sources.front();
        const int cols = std::max(1, src.cols);
        const int zero = std::max(0, tileId - 1);
        def.sourceId = src.id;
        def.atlasCol = zero % cols;
        def.atlasRow = zero / cols;
    }
    tiles.push_back(std::move(def));
    tileIndexDirty_ = true;
    return tiles.back();
}

const TileSetTerrainSet* TileSetAsset::FindTerrainSet(int terrainSetId) const noexcept {
    for (const auto& ts : terrainSets) {
        if (ts.id == terrainSetId) return &ts;
    }
    return nullptr;
}

const TileSetAnimDef* TileSetAsset::FindAnimation(int tileId) const noexcept {
    for (const auto& a : animations) {
        if (a.tileId == tileId) return &a;
    }
    return nullptr;
}

const TileSetDoodadDef* TileSetAsset::FindDoodad(int doodadId) const noexcept {
    for (const auto& d : doodads) {
        if (d.id == doodadId) return &d;
    }
    return nullptr;
}

int TileSetAsset::ResolveAnimatedTileId(int tileId, double elapsedSeconds) const noexcept {
    const TileSetAnimDef* anim = FindAnimation(tileId);
    if (!anim || anim->frames.empty()) return tileId;
    const double fps = std::max(0.1, static_cast<double>(anim->fps));
    const std::size_t idx = static_cast<std::size_t>(std::floor(std::max(0.0, elapsedSeconds) * fps)) % anim->frames.size();
    return anim->frames[idx];
}

bool TileSetAsset::ResolveTileUv(
    int tileId,
    int sourceOverride,
    int texW,
    int texH,
    int& outSourceId,
    float outUv[4]) const noexcept {
    const TileSetTileDef* def = FindTile(tileId);
    const int targetSourceId = (sourceOverride >= 0) ? sourceOverride : (def ? def->sourceId : 0);
    const TileSetSource* src = FindSource(targetSourceId);
    if (!src) return false;
    outSourceId = src->id;

    const int cols = std::max(1, src->cols);
    const int rows = std::max(1, src->rows);
    int col = 0;
    int row = 0;
    if (def && sourceOverride < 0) {
        col = std::max(0, def->atlasCol);
        row = std::max(0, def->atlasRow);
        if (col == 0 && row == 0 && tileId > 1) {
            const int zero = tileId - 1;
            col = zero % cols;
            row = (zero / cols) % rows;
        }
    } else {
        const int zero = std::max(0, tileId - 1);
        col = zero % cols;
        row = (zero / cols) % rows;
    }

    if (texW > 0 && texH > 0 && src->tileW > 0 && src->tileH > 0 && (src->margin > 0 || src->spacing > 0)) {
        const float px0 = static_cast<float>(src->margin + col * (src->tileW + src->spacing));
        const float py0 = static_cast<float>(src->margin + row * (src->tileH + src->spacing));
        const float du = 0.5f / static_cast<float>(texW);
        const float dv = 0.5f / static_cast<float>(texH);
        outUv[0] = px0 / static_cast<float>(texW) + du;
        outUv[1] = py0 / static_cast<float>(texH) + dv;
        outUv[2] = (px0 + static_cast<float>(src->tileW)) / static_cast<float>(texW) - du;
        outUv[3] = (py0 + static_cast<float>(src->tileH)) / static_cast<float>(texH) - dv;
        return true;
    }

    const float du = (texW > 0) ? (0.5f / static_cast<float>(texW)) : 0.0f;
    const float dv = (texH > 0) ? (0.5f / static_cast<float>(texH)) : 0.0f;
    outUv[0] = static_cast<float>(col) / static_cast<float>(cols) + du;
    outUv[1] = static_cast<float>(row) / static_cast<float>(rows) + dv;
    outUv[2] = static_cast<float>(col + 1) / static_cast<float>(cols) - du;
    outUv[3] = static_cast<float>(row + 1) / static_cast<float>(rows) - dv;
    return true;
}

TileSetAsset::TerrainSolveResult TileSetAsset::SolveTerrainCell(
    int terrainSetId,
    int centerTerrainId,
    const std::array<int, 9>& neighborTerrains,
    const std::array<int, 9>& neighborElevations,
    std::uint32_t seedHash) const noexcept {
    TerrainSolveResult best{};
    const TileSetTerrainSet* tset = FindTerrainSet(terrainSetId);
    if (!tset) return best;
    const TileSetTerrainEntry* entry = tset->FindTerrain(centerTerrainId);
    if (entry) {
        best.tileId = entry->baseTileId;
    }

    const int centerElev = neighborElevations[4];

    // 1. Evaluate explicit RuleTile entries first (sorted by priority descending)
    int bestPriority = std::numeric_limits<int>::min();
    struct WeightedCandidate {
        TerrainSolveResult res;
        float weight;
    };
    std::vector<WeightedCandidate> ruleMatches;

    auto testMatch = [&](const std::array<std::int8_t, 9>& pattern) -> bool {
        for (int i = 0; i < 9; ++i) {
            const std::int8_t req = pattern[static_cast<std::size_t>(i)];
            if (req == 0) continue;
            const bool same = (neighborTerrains[static_cast<std::size_t>(i)] == centerTerrainId);
            if (req > 0 && !same) return false;
            if (req < 0 && same) return false;
        }
        return true;
    };

    for (const auto& rule : rules) {
        if (rule.terrainSetId != terrainSetId) continue;
        if (rule.terrainId != centerTerrainId) continue;
        if (centerElev < rule.minElevation || centerElev > rule.maxElevation) continue;
        if (rule.priority < bestPriority) continue;

        bool matched = false;
        TerrainSolveResult cand{};
        cand.tileId = rule.outputTileId;
        const int maxRot = rule.allowRotate90 ? 4 : 1;
        for (int fh = 0; fh < (rule.allowFlipH ? 2 : 1) && !matched; ++fh) {
            for (int fv = 0; fv < (rule.allowFlipV ? 2 : 1) && !matched; ++fv) {
                for (int r = 0; r < maxRot; ++r) {
                    auto pat = rule.match3x3;
                    if (fh) FlipH3x3(pat);
                    if (fv) FlipV3x3(pat);
                    for (int k = 0; k < r; ++k) Rotate3x3Cw(pat);
                    if (testMatch(pat)) {
                        cand.flipH = (fh != 0);
                        cand.flipV = (fv != 0);
                        cand.rot90 = static_cast<std::uint8_t>(r & 3);
                        matched = true;
                        break;
                    }
                }
            }
        }
        if (matched) {
            if (rule.priority > bestPriority) {
                bestPriority = rule.priority;
                ruleMatches.clear();
            }
            ruleMatches.push_back(WeightedCandidate{cand, std::max(0.001f, rule.weight)});
        }
    }

    if (!ruleMatches.empty()) {
        float totalW = 0.0f;
        for (const auto& c : ruleMatches) totalW += c.weight;
        const float pick = static_cast<float>(seedHash % 10007u) / 10007.0f * totalW;
        float acc = 0.0f;
        for (const auto& c : ruleMatches) {
            acc += c.weight;
            if (pick <= acc) return c.res;
        }
        return ruleMatches.back().res;
    }

    // 2. ElevationCliff mode: if south neighbor (index 7) has lower elevation, prefer cliff or ramp tile
    if (tset->mode == TileSetTerrainMode::ElevationCliff && entry) {
        const bool southDrop = (neighborElevations[7] < centerElev);
        if (southDrop && entry->cliffTileId > 0) {
            best.tileId = entry->cliffTileId;
        }
    }

    // 3. Peering-bit matching across tiles in this TerrainSet (Blob47 / WangCorner / WangEdge)
    int bestScore = -1;
    std::vector<WeightedCandidate> peerMatches;
    for (const auto& td : tiles) {
        if (td.terrainSetId != terrainSetId) continue;
        if (td.terrainId != centerTerrainId && td.peering[4] != centerTerrainId) continue;
        if (tset->mode == TileSetTerrainMode::ElevationCliff && td.elevation != centerElev) continue;

        int score = 0;
        bool mismatch = false;
        for (int i = 0; i < 9; ++i) {
            const int expected = td.peering[static_cast<std::size_t>(i)];
            if (expected < 0) continue;
            // In Blob47 mode, diagonal corner only matters when both adjacent orthogonal edges also match center
            if (tset->mode == TileSetTerrainMode::Blob47 && (i == 0 || i == 2 || i == 6 || i == 8)) {
                const int adjA = (i == 0 || i == 2) ? 1 : 7;
                const int adjB = (i == 0 || i == 6) ? 3 : 5;
                if (neighborTerrains[static_cast<std::size_t>(adjA)] != centerTerrainId ||
                    neighborTerrains[static_cast<std::size_t>(adjB)] != centerTerrainId) {
                    continue;
                }
            }
            if (neighborTerrains[static_cast<std::size_t>(i)] == expected) {
                score += (i == 1 || i == 3 || i == 5 || i == 7) ? 4 : 2;
            } else {
                mismatch = true;
                break;
            }
        }
        if (mismatch) continue;
        if (score > bestScore) {
            bestScore = score;
            peerMatches.clear();
        }
        if (score == bestScore) {
            TerrainSolveResult r{};
            r.tileId = td.id;
            peerMatches.push_back(WeightedCandidate{r, std::max(0.001f, td.weight)});
        }
    }

    if (!peerMatches.empty()) {
        float totalW = 0.0f;
        for (const auto& c : peerMatches) totalW += c.weight;
        const float pick = static_cast<float>(seedHash % 10007u) / 10007.0f * totalW;
        float acc = 0.0f;
        for (const auto& c : peerMatches) {
            acc += c.weight;
            if (pick <= acc) return c.res;
        }
        return peerMatches.back().res;
    }

    return best;
}

std::string TileSetAsset::SerializeToText() const {
    std::string out;
    out.reserve(4096u);
    out += "@aero-tileset-asset guid=" + guid.toString() + " version=1 name=" + EscapeStr(name) + "\n";
    out += "tile_px=" + std::to_string(std::max(1, tilePxW)) + "," + std::to_string(std::max(1, tilePxH)) + "\n\n";

    for (const auto& s : sources) {
        out += "[source id=" + std::to_string(s.id) + "]\n";
        out += "path=" + EscapeStr(s.path) + "\n";
        out += "cols=" + std::to_string(std::max(1, s.cols)) + "\n";
        out += "rows=" + std::to_string(std::max(1, s.rows)) + "\n";
        out += "tile_w=" + std::to_string(std::max(1, s.tileW)) + "\n";
        out += "tile_h=" + std::to_string(std::max(1, s.tileH)) + "\n";
        if (s.margin != 0) out += "margin=" + std::to_string(s.margin) + "\n";
        if (s.spacing != 0) out += "spacing=" + std::to_string(s.spacing) + "\n";
        if (s.nearestFilter) out += "nearest=true\n";
        out.push_back('\n');
    }

    for (const auto& ts : terrainSets) {
        out += "[terrain_set id=" + std::to_string(ts.id) + " name=" + EscapeStr(ts.name) +
               " mode=" + EscapeStr(TerrainModeToStr(ts.mode)) + "]\n";
        for (const auto& t : ts.terrains) {
            out += "terrain id=" + std::to_string(t.id) +
                   " name=" + EscapeStr(t.name) +
                   " color=" + EscapeStr(t.colorHex) +
                   " base_tile=" + std::to_string(t.baseTileId) +
                   " elevation=" + std::to_string(t.elevation);
            if (t.cliffTileId > 0) out += " cliff_tile=" + std::to_string(t.cliffTileId);
            if (t.rampTileId > 0) out += " ramp_tile=" + std::to_string(t.rampTileId);
            out.push_back('\n');
        }
        out.push_back('\n');
    }

    for (const auto& r : rules) {
        out += "[rule id=" + std::to_string(r.id) + " tset=" + std::to_string(r.terrainSetId) +
               " terrain=" + std::to_string(r.terrainId) + "]\n";
        out += "priority=" + std::to_string(r.priority) + "\n";
        out += "output_tile=" + std::to_string(r.outputTileId) + "\n";
        out += "weight=" + FmtFloat(r.weight) + "\n";
        if (r.allowFlipH) out += "flip_h=true\n";
        if (r.allowFlipV) out += "flip_v=true\n";
        if (r.allowRotate90) out += "rot90=true\n";
        if (r.minElevation != -128 || r.maxElevation != 127) {
            out += "elev_range=" + std::to_string(r.minElevation) + "," + std::to_string(r.maxElevation) + "\n";
        }
        out += "match=\"";
        for (int i = 0; i < 9; ++i) {
            if (i > 0) out.push_back(',');
            out += std::to_string(static_cast<int>(r.match3x3[static_cast<std::size_t>(i)]));
        }
        out += "\"\n\n";
    }

    for (const auto& t : tiles) {
        out += "[tile id=" + std::to_string(t.id) + " source=" + std::to_string(t.sourceId) +
               " col=" + std::to_string(t.atlasCol) + " row=" + std::to_string(t.atlasRow) + "]\n";
        if (!t.name.empty()) out += "name=" + EscapeStr(t.name) + "\n";
        out += "col=" + EscapeStr(ColKindToStr(t.collisionKind)) + "\n";
        if (t.collisionKind == TileSetCollisionKind::CustomRect) {
            out += "box=" + FmtFloat(t.colBox[0]) + "," + FmtFloat(t.colBox[1]) + "," +
                   FmtFloat(t.colBox[2]) + "," + FmtFloat(t.colBox[3]) + "\n";
        }
        if (!t.colPolygon.empty()) {
            out += "poly=\"";
            for (std::size_t i = 0u; i < t.colPolygon.size(); ++i) {
                if (i > 0u) out.push_back(',');
                out += FmtFloat(t.colPolygon[i]);
            }
            out += "\"\n";
        }
        if (t.oneWay) out += "oneway=true\n";
        if (t.collisionLayer > 0u) out += "clayer=" + std::to_string(t.collisionLayer) + "\n";
        out += "walk=" + std::string(t.walkable ? "true" : "false") + "\n";
        out += "build=" + std::string(t.buildable ? "true" : "false") + "\n";
        if (t.blocksVision) out += "vis=true\n";
        if (t.hazard) out += "haz=true\n";
        if (t.liquid) out += "liq=true\n";
        if (t.ramp) out += "ramp=true\n";
        if (std::fabs(t.moveCost - 1.0f) > 1e-4f) out += "cost=" + FmtFloat(t.moveCost) + "\n";
        if (t.elevation != 0) out += "elevation=" + std::to_string(t.elevation) + "\n";
        if (std::fabs(t.yOffset) > 1e-4f) out += "y_offset=" + FmtFloat(t.yOffset) + "\n";
        if (std::fabs(t.weight - 1.0f) > 1e-4f) out += "weight=" + FmtFloat(t.weight) + "\n";
        if (!t.terrainTag.empty()) out += "tag=" + EscapeStr(t.terrainTag) + "\n";
        if (t.terrainSetId > 0) out += "tset=" + std::to_string(t.terrainSetId) + "\n";
        if (t.terrainId >= 0) out += "terrain=" + std::to_string(t.terrainId) + "\n";
        if (t.bitmask != 0u) out += "bits=" + std::to_string(t.bitmask) + "\n";
        bool hasPeering = false;
        for (int p : t.peering) {
            if (p >= 0) { hasPeering = true; break; }
        }
        if (hasPeering) {
            out += "peering=\"";
            for (int i = 0; i < 9; ++i) {
                if (i > 0) out.push_back(',');
                out += std::to_string(t.peering[static_cast<std::size_t>(i)]);
            }
            out += "\"\n";
        }
        for (const auto& kv : t.customData) {
            out += "data." + kv.first + "=" + EscapeStr(kv.second) + "\n";
        }
        out.push_back('\n');
    }

    for (const auto& a : animations) {
        out += "[anim id=" + std::to_string(a.tileId) + " source=" + std::to_string(a.sourceId) +
               " fps=" + FmtFloat(a.fps) + "]\n";
        out += "frames=\"";
        for (std::size_t i = 0u; i < a.frames.size(); ++i) {
            if (i > 0u) out.push_back(',');
            out += std::to_string(a.frames[i]);
        }
        out += "\"\n\n";
    }

    for (const auto& d : doodads) {
        out += "[doodad id=" + std::to_string(d.id) + " name=" + EscapeStr(d.name) + "]\n";
        out += "prefab=" + EscapeStr(d.prefabPath) + "\n";
        out += "icon_source=" + std::to_string(d.iconSourceId) + "\n";
        out += "icon_tile=" + std::to_string(d.iconTileId) + "\n";
        out += "footprint=" + std::to_string(std::max(1, d.footprintW)) + "," + std::to_string(std::max(1, d.footprintH)) + "\n";
        if (std::fabs(d.yOffset) > 1e-4f) out += "y_offset=" + FmtFloat(d.yOffset) + "\n";
        if (std::fabs(d.weight - 1.0f) > 1e-4f) out += "weight=" + FmtFloat(d.weight) + "\n";
        out += "requires_walkable=" + std::string(d.requiresWalkable ? "true" : "false") + "\n";
        out += "blocks_build=" + std::string(d.blocksBuild ? "true" : "false") + "\n\n";
    }

    return out;
}

bool TileSetAsset::ParseFromText(std::string_view text, std::string* outError) {
    TileSetAsset parsed{};
    enum class SectionKind { None, Source, TerrainSet, Rule, Tile, Anim, Doodad };
    SectionKind sec = SectionKind::None;
    bool sawHeader = false;

    std::size_t pos = 0u;
    while (pos <= text.size()) {
        const std::size_t nl = text.find('\n', pos);
        std::string_view line = (nl == std::string_view::npos) ? text.substr(pos) : text.substr(pos, nl - pos);
        pos = (nl == std::string_view::npos) ? text.size() + 1u : nl + 1u;
        line = TrimSv(line);
        if (line.empty() || line.front() == '#' || line.rfind("//", 0) == 0) continue;

        if (line.rfind("@aero-tileset-asset", 0) == 0) {
            sawHeader = true;
            if (const std::string gs = ExtractAttr(line, "guid"); !gs.empty()) {
                if (auto g = realscript::text::AssetGuid::parse(gs)) parsed.guid = *g;
            }
            if (const std::string ns = ExtractAttr(line, "name"); !ns.empty()) {
                parsed.name = ns;
            }
            continue;
        }
        if (line.rfind("[source", 0) == 0) {
            sec = SectionKind::Source;
            TileSetSource s{};
            int id = 0;
            if (ParseInt(ExtractAttr(line, "id"), id)) s.id = id;
            parsed.sources.push_back(std::move(s));
            continue;
        }
        if (line.rfind("[terrain_set", 0) == 0) {
            sec = SectionKind::TerrainSet;
            TileSetTerrainSet ts{};
            int id = 1;
            if (ParseInt(ExtractAttr(line, "id"), id)) ts.id = id;
            if (const std::string nm = ExtractAttr(line, "name"); !nm.empty()) ts.name = nm;
            if (const std::string md = ExtractAttr(line, "mode"); !md.empty()) ts.mode = ParseTerrainMode(md);
            parsed.terrainSets.push_back(std::move(ts));
            continue;
        }
        if (line.rfind("[rule", 0) == 0) {
            sec = SectionKind::Rule;
            TileSetRuleEntry r{};
            (void)ParseInt(ExtractAttr(line, "id"), r.id);
            (void)ParseInt(ExtractAttr(line, "tset"), r.terrainSetId);
            (void)ParseInt(ExtractAttr(line, "terrain"), r.terrainId);
            parsed.rules.push_back(std::move(r));
            continue;
        }
        if (line.rfind("[tile", 0) == 0) {
            sec = SectionKind::Tile;
            TileSetTileDef td{};
            (void)ParseInt(ExtractAttr(line, "id"), td.id);
            (void)ParseInt(ExtractAttr(line, "source"), td.sourceId);
            (void)ParseInt(ExtractAttr(line, "col"), td.atlasCol);
            (void)ParseInt(ExtractAttr(line, "row"), td.atlasRow);
            parsed.tiles.push_back(std::move(td));
            continue;
        }
        if (line.rfind("[anim", 0) == 0) {
            sec = SectionKind::Anim;
            TileSetAnimDef a{};
            (void)ParseInt(ExtractAttr(line, "id"), a.tileId);
            (void)ParseInt(ExtractAttr(line, "source"), a.sourceId);
            (void)ParseFloat(ExtractAttr(line, "fps"), a.fps);
            parsed.animations.push_back(std::move(a));
            continue;
        }
        if (line.rfind("[doodad", 0) == 0) {
            sec = SectionKind::Doodad;
            TileSetDoodadDef d{};
            (void)ParseInt(ExtractAttr(line, "id"), d.id);
            if (const std::string nm = ExtractAttr(line, "name"); !nm.empty()) d.name = nm;
            parsed.doodads.push_back(std::move(d));
            continue;
        }
        if (sec == SectionKind::TerrainSet && line.rfind("terrain ", 0) == 0 && !parsed.terrainSets.empty()) {
            TileSetTerrainEntry te{};
            (void)ParseInt(ExtractAttr(line, "id"), te.id);
            if (const std::string nm = ExtractAttr(line, "name"); !nm.empty()) te.name = nm;
            if (const std::string cl = ExtractAttr(line, "color"); !cl.empty()) te.colorHex = cl;
            (void)ParseInt(ExtractAttr(line, "base_tile"), te.baseTileId);
            (void)ParseInt(ExtractAttr(line, "elevation"), te.elevation);
            (void)ParseInt(ExtractAttr(line, "cliff_tile"), te.cliffTileId);
            (void)ParseInt(ExtractAttr(line, "ramp_tile"), te.rampTileId);
            parsed.terrainSets.back().terrains.push_back(std::move(te));
            continue;
        }

        const std::size_t eq = line.find('=');
        if (eq == std::string_view::npos) continue;
        const std::string_view key = TrimSv(line.substr(0u, eq));
        const std::string_view valSv = TrimSv(line.substr(eq + 1u));

        if (sec == SectionKind::None) {
            if (key == "tile_px") {
                const auto ints = ParseIntCsv(valSv);
                if (ints.size() >= 2u) {
                    parsed.tilePxW = std::max(1, ints[0]);
                    parsed.tilePxH = std::max(1, ints[1]);
                }
            }
        } else if (sec == SectionKind::Source && !parsed.sources.empty()) {
            auto& s = parsed.sources.back();
            if (key == "path") s.path = UnquoteValue(valSv);
            else if (key == "cols") (void)ParseInt(valSv, s.cols);
            else if (key == "rows") (void)ParseInt(valSv, s.rows);
            else if (key == "tile_w") (void)ParseInt(valSv, s.tileW);
            else if (key == "tile_h") (void)ParseInt(valSv, s.tileH);
            else if (key == "margin") (void)ParseInt(valSv, s.margin);
            else if (key == "spacing") (void)ParseInt(valSv, s.spacing);
            else if (key == "nearest") s.nearestFilter = ParseBool(valSv, false);
        } else if (sec == SectionKind::Rule && !parsed.rules.empty()) {
            auto& r = parsed.rules.back();
            if (key == "priority") (void)ParseInt(valSv, r.priority);
            else if (key == "output_tile") (void)ParseInt(valSv, r.outputTileId);
            else if (key == "weight") (void)ParseFloat(valSv, r.weight);
            else if (key == "flip_h") r.allowFlipH = ParseBool(valSv, false);
            else if (key == "flip_v") r.allowFlipV = ParseBool(valSv, false);
            else if (key == "rot90") r.allowRotate90 = ParseBool(valSv, false);
            else if (key == "elev_range") {
                const auto ints = ParseIntCsv(valSv);
                if (ints.size() >= 2u) {
                    r.minElevation = ints[0];
                    r.maxElevation = ints[1];
                }
            } else if (key == "match") {
                const auto ints = ParseIntCsv(valSv);
                for (std::size_t i = 0u; i < 9u && i < ints.size(); ++i) {
                    r.match3x3[i] = static_cast<std::int8_t>(std::clamp(ints[i], -1, 1));
                }
            }
        } else if (sec == SectionKind::Tile && !parsed.tiles.empty()) {
            auto& t = parsed.tiles.back();
            if (key == "name") t.name = UnquoteValue(valSv);
            else if (key == "col") t.collisionKind = ParseColKind(UnquoteValue(valSv));
            else if (key == "box") {
                const auto fl = ParseFloatCsv(valSv);
                for (std::size_t i = 0u; i < 4u && i < fl.size(); ++i) t.colBox[i] = fl[i];
            } else if (key == "poly") {
                t.colPolygon = ParseFloatCsv(valSv);
            } else if (key == "oneway") t.oneWay = ParseBool(valSv, false);
            else if (key == "clayer") {
                int cl = 0;
                if (ParseInt(valSv, cl)) t.collisionLayer = static_cast<std::uint32_t>(std::max(0, cl));
            } else if (key == "walk") t.walkable = ParseBool(valSv, true);
            else if (key == "build") t.buildable = ParseBool(valSv, true);
            else if (key == "vis") t.blocksVision = ParseBool(valSv, false);
            else if (key == "haz") t.hazard = ParseBool(valSv, false);
            else if (key == "liq") t.liquid = ParseBool(valSv, false);
            else if (key == "ramp") t.ramp = ParseBool(valSv, false);
            else if (key == "cost") (void)ParseFloat(valSv, t.moveCost);
            else if (key == "elevation") (void)ParseInt(valSv, t.elevation);
            else if (key == "y_offset") (void)ParseFloat(valSv, t.yOffset);
            else if (key == "weight") (void)ParseFloat(valSv, t.weight);
            else if (key == "tag") t.terrainTag = UnquoteValue(valSv);
            else if (key == "tset") (void)ParseInt(valSv, t.terrainSetId);
            else if (key == "terrain") (void)ParseInt(valSv, t.terrainId);
            else if (key == "bits") {
                int b = 0;
                if (ParseInt(valSv, b)) t.bitmask = static_cast<std::uint16_t>(std::clamp(b, 0, 65535));
            } else if (key == "peering") {
                const auto ints = ParseIntCsv(valSv);
                for (std::size_t i = 0u; i < 9u && i < ints.size(); ++i) {
                    t.peering[i] = ints[i];
                }
            } else if (key.rfind("data.", 0) == 0 && key.size() > 5u) {
                t.customData.emplace_back(std::string(key.substr(5u)), UnquoteValue(valSv));
            }
        } else if (sec == SectionKind::Anim && !parsed.animations.empty()) {
            auto& a = parsed.animations.back();
            if (key == "frames") a.frames = ParseIntCsv(valSv);
            else if (key == "fps") (void)ParseFloat(valSv, a.fps);
        } else if (sec == SectionKind::Doodad && !parsed.doodads.empty()) {
            auto& d = parsed.doodads.back();
            if (key == "prefab") d.prefabPath = UnquoteValue(valSv);
            else if (key == "icon_source") (void)ParseInt(valSv, d.iconSourceId);
            else if (key == "icon_tile") (void)ParseInt(valSv, d.iconTileId);
            else if (key == "footprint") {
                const auto ints = ParseIntCsv(valSv);
                if (ints.size() >= 2u) {
                    d.footprintW = std::max(1, ints[0]);
                    d.footprintH = std::max(1, ints[1]);
                }
            } else if (key == "y_offset") (void)ParseFloat(valSv, d.yOffset);
            else if (key == "weight") (void)ParseFloat(valSv, d.weight);
            else if (key == "requires_walkable") d.requiresWalkable = ParseBool(valSv, true);
            else if (key == "blocks_build") d.blocksBuild = ParseBool(valSv, true);
        }
    }

    if (!sawHeader) {
        if (outError) *outError = "Missing @aero-tileset-asset header";
        return false;
    }
    *this = std::move(parsed);
    tileIndexDirty_ = true;
    return true;
}

bool TileSetAsset::SaveToFile(const std::filesystem::path& path, std::string* outError) const {
    std::error_code ec;
    if (path.has_parent_path()) {
        std::filesystem::create_directories(path.parent_path(), ec);
    }
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out.is_open()) {
        if (outError) *outError = "Failed to open tileset asset for writing: " + path.string();
        return false;
    }
    const std::string text = SerializeToText();
    out.write(text.data(), static_cast<std::streamsize>(text.size()));
    return out.good();
}

bool TileSetAsset::LoadFromFile(const std::filesystem::path& path, std::string* outError) {
    std::ifstream in(path, std::ios::binary);
    if (!in.is_open()) {
        if (outError) *outError = "Failed to open tileset asset: " + path.string();
        return false;
    }
    std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    return ParseFromText(content, outError);
}

} // namespace aero_engine
