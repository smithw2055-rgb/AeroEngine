#include "aero_engine/anim2d/Anim2DAsset.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace aero_engine::anim2d {
namespace {

[[nodiscard]] std::string_view TrimSv(std::string_view sv) noexcept {
    while (!sv.empty() && (sv.front() == ' ' || sv.front() == '\t' || sv.front() == '\r' || sv.front() == '\n')) {
        sv.remove_prefix(1u);
    }
    while (!sv.empty() && (sv.back() == ' ' || sv.back() == '\t' || sv.back() == '\r' || sv.back() == '\n')) {
        sv.remove_suffix(1u);
    }
    return sv;
}

[[nodiscard]] bool ParseBoolSv(std::string_view s, bool fallback = false) noexcept {
    s = TrimSv(s);
    if (s == "true" || s == "1") return true;
    if (s == "false" || s == "0") return false;
    return fallback;
}

[[nodiscard]] float ParseFloatSv(std::string_view s, float fallback = 0.0f) noexcept {
    s = TrimSv(s);
    if (s.empty()) return fallback;
    std::string tmp(s);
    char* endp = nullptr;
    const float v = std::strtof(tmp.c_str(), &endp);
    if (endp == tmp.c_str() || !std::isfinite(v)) return fallback;
    return v;
}

[[nodiscard]] std::int32_t ParseIntSv(std::string_view s, std::int32_t fallback = 0) noexcept {
    s = TrimSv(s);
    if (s.empty()) return fallback;
    std::string tmp(s);
    char* endp = nullptr;
    const long v = std::strtol(tmp.c_str(), &endp, 10);
    if (endp == tmp.c_str()) return fallback;
    return static_cast<std::int32_t>(v);
}

[[nodiscard]] std::vector<std::string> SplitDelimited(std::string_view text, char delim) {
    std::vector<std::string> out;
    std::size_t pos = 0u;
    while (pos <= text.size()) {
        const std::size_t next = text.find(delim, pos);
        if (next == std::string_view::npos) {
            out.emplace_back(TrimSv(text.substr(pos)));
            break;
        }
        out.emplace_back(TrimSv(text.substr(pos, next - pos)));
        pos = next + 1u;
    }
    return out;
}

[[nodiscard]] std::string EscapeQuoted(std::string_view s) {
    std::string out;
    out.reserve(s.size() + 4u);
    out.push_back('"');
    for (const char ch : s) {
        if (ch == '"' || ch == '\\') out.push_back('\\');
        out.push_back(ch);
    }
    out.push_back('"');
    return out;
}

[[nodiscard]] std::string FormatFloatClean(float v) {
    char buf[48]{};
    std::snprintf(buf, sizeof(buf), "%.4f", static_cast<double>(v));
    std::string s(buf);
    while (s.size() > 2u && s.back() == '0' && s[s.size() - 2u] != '.') {
        s.pop_back();
    }
    return s;
}

struct KvToken {
    std::string key;
    std::string val;
};

void ParseLineKvTokens(
    std::string_view line,
    std::string& outCmd,
    std::vector<KvToken>& outKvs) {
    outCmd.clear();
    outKvs.clear();
    line = TrimSv(line);
    if (line.empty() || line.front() == '#') return;

    std::size_t i = 0u;
    while (i < line.size() && !std::isspace(static_cast<unsigned char>(line[i]))) {
        outCmd.push_back(line[i]);
        ++i;
    }

    while (i < line.size()) {
        while (i < line.size() && std::isspace(static_cast<unsigned char>(line[i]))) ++i;
        if (i >= line.size()) break;

        const std::size_t kStart = i;
        while (i < line.size() && line[i] != '=' && !std::isspace(static_cast<unsigned char>(line[i]))) ++i;
        const std::string key(line.substr(kStart, i - kStart));
        if (i >= line.size() || line[i] != '=') {
            if (!key.empty()) outKvs.push_back({key, "true"});
            continue;
        }
        ++i; // skip '='

        std::string val;
        if (i < line.size() && line[i] == '"') {
            ++i;
            while (i < line.size()) {
                const char ch = line[i++];
                if (ch == '\\' && i < line.size()) {
                    val.push_back(line[i++]);
                } else if (ch == '"') {
                    break;
                } else {
                    val.push_back(ch);
                }
            }
        } else {
            const std::size_t vStart = i;
            while (i < line.size() && !std::isspace(static_cast<unsigned char>(line[i]))) ++i;
            val.assign(line.substr(vStart, i - vStart));
        }
        outKvs.push_back({key, std::move(val)});
    }
}

[[nodiscard]] bool TryParseCondExpr(std::string_view expr, Anim2DSmCondDef& outCond) {
    expr = TrimSv(expr);
    if (expr.empty()) return false;

    static constexpr struct {
        std::string_view tok;
        Anim2DCondOp op;
    } kOps[] = {
        {"<=", Anim2DCondOp::LessOrEqual},
        {">=", Anim2DCondOp::GreaterOrEqual},
        {"!=", Anim2DCondOp::NotEqual},
        {"==", Anim2DCondOp::Equal},
        {"<", Anim2DCondOp::Less},
        {">", Anim2DCondOp::Greater},
    };

    for (const auto& entry : kOps) {
        const std::size_t p = expr.find(entry.tok);
        if (p != std::string_view::npos) {
            outCond.paramName = std::string(TrimSv(expr.substr(0u, p)));
            const std::string_view rhs = TrimSv(expr.substr(p + entry.tok.size()));
            outCond.op = entry.op;
            if (rhs == "true") outCond.threshold = 1.0f;
            else if (rhs == "false") outCond.threshold = 0.0f;
            else outCond.threshold = ParseFloatSv(rhs, 0.0f);
            return !outCond.paramName.empty();
        }
    }

    // Bare name => TriggerFired
    outCond.paramName = std::string(expr);
    outCond.op = Anim2DCondOp::TriggerFired;
    outCond.threshold = 0.0f;
    return !outCond.paramName.empty();
}

} // namespace

const char* DirectionModeToString(Anim2DDirectionMode m) noexcept {
    switch (m) {
    case Anim2DDirectionMode::Single: return "Single";
    case Anim2DDirectionMode::FlipX2Way: return "FlipX2Way";
    case Anim2DDirectionMode::Way4: return "Way4";
    case Anim2DDirectionMode::Way8: return "Way8";
    case Anim2DDirectionMode::Way17FlipX: return "Way17FlipX";
    case Anim2DDirectionMode::Way32: return "Way32";
    default: return "Single";
    }
}

Anim2DDirectionMode DirectionModeFromString(std::string_view s) noexcept {
    if (s == "FlipX2Way" || s == "2") return Anim2DDirectionMode::FlipX2Way;
    if (s == "Way4" || s == "4") return Anim2DDirectionMode::Way4;
    if (s == "Way8" || s == "8") return Anim2DDirectionMode::Way8;
    if (s == "Way17FlipX" || s == "17") return Anim2DDirectionMode::Way17FlipX;
    if (s == "Way32" || s == "32") return Anim2DDirectionMode::Way32;
    return Anim2DDirectionMode::Single;
}

const char* LoopModeToString(Anim2DLoopMode m) noexcept {
    switch (m) {
    case Anim2DLoopMode::OneShot: return "OneShot";
    case Anim2DLoopMode::Loop: return "Loop";
    case Anim2DLoopMode::PingPong: return "PingPong";
    default: return "Loop";
    }
}

Anim2DLoopMode LoopModeFromString(std::string_view s) noexcept {
    if (s == "OneShot" || s == "0") return Anim2DLoopMode::OneShot;
    if (s == "PingPong" || s == "2") return Anim2DLoopMode::PingPong;
    return Anim2DLoopMode::Loop;
}

const char* BlendModeToString(Anim2DBlendMode m) noexcept {
    switch (m) {
    case Anim2DBlendMode::Additive: return "Additive";
    case Anim2DBlendMode::Multiply: return "Multiply";
    default: return "Alpha";
    }
}

Anim2DBlendMode BlendModeFromString(std::string_view s) noexcept {
    if (s == "Additive" || s == "1") return Anim2DBlendMode::Additive;
    if (s == "Multiply" || s == "2") return Anim2DBlendMode::Multiply;
    return Anim2DBlendMode::Alpha;
}

const char* ParamKindToString(Anim2DParamKind k) noexcept {
    switch (k) {
    case Anim2DParamKind::Int: return "Int";
    case Anim2DParamKind::Bool: return "Bool";
    case Anim2DParamKind::Trigger: return "Trigger";
    default: return "Float";
    }
}

Anim2DParamKind ParamKindFromString(std::string_view s) noexcept {
    if (s == "Int" || s == "int") return Anim2DParamKind::Int;
    if (s == "Bool" || s == "bool") return Anim2DParamKind::Bool;
    if (s == "Trigger" || s == "trigger") return Anim2DParamKind::Trigger;
    return Anim2DParamKind::Float;
}

const char* CondOpToString(Anim2DCondOp op) noexcept {
    switch (op) {
    case Anim2DCondOp::Equal: return "==";
    case Anim2DCondOp::NotEqual: return "!=";
    case Anim2DCondOp::LessOrEqual: return "<=";
    case Anim2DCondOp::GreaterOrEqual: return ">=";
    case Anim2DCondOp::Less: return "<";
    case Anim2DCondOp::Greater: return ">";
    case Anim2DCondOp::TriggerFired: return "trigger";
    default: return "==";
    }
}

Anim2DCondOp CondOpFromString(std::string_view s) noexcept {
    if (s == "!=") return Anim2DCondOp::NotEqual;
    if (s == "<=") return Anim2DCondOp::LessOrEqual;
    if (s == ">=") return Anim2DCondOp::GreaterOrEqual;
    if (s == "<") return Anim2DCondOp::Less;
    if (s == ">") return Anim2DCondOp::Greater;
    if (s == "trigger" || s == "TriggerFired") return Anim2DCondOp::TriggerFired;
    return Anim2DCondOp::Equal;
}

const char* ScriptActionKindToString(Anim2DScriptActionKind k) noexcept {
    switch (k) {
    case Anim2DScriptActionKind::SpawnFX: return "SpawnFX";
    case Anim2DScriptActionKind::SetVelocity: return "SetVelocity";
    case Anim2DScriptActionKind::CallMethod: return "CallMethod";
    default: return "PlaySound";
    }
}

Anim2DScriptActionKind ScriptActionKindFromString(std::string_view s) noexcept {
    if (s == "SpawnFX" || s == "1") return Anim2DScriptActionKind::SpawnFX;
    if (s == "SetVelocity" || s == "2") return Anim2DScriptActionKind::SetVelocity;
    if (s == "CallMethod" || s == "3") return Anim2DScriptActionKind::CallMethod;
    return Anim2DScriptActionKind::PlaySound;
}

const char* LayerBlendModeToString(Anim2DLayerBlendMode m) noexcept {
    return (m == Anim2DLayerBlendMode::Additive) ? "Additive" : "Override";
}

Anim2DLayerBlendMode LayerBlendModeFromString(std::string_view s) noexcept {
    if (s == "Additive" || s == "1") return Anim2DLayerBlendMode::Additive;
    return Anim2DLayerBlendMode::Override;
}

const char* PartKindToString(Anim2DPartKind k) noexcept {
    switch (k) {
    case Anim2DPartKind::Root: return "Root";
    case Anim2DPartKind::AnimatedSprite: return "AnimatedSprite2D";
    case Anim2DPartKind::Socket: return "Socket2D";
    case Anim2DPartKind::Hitbox: return "Collision2D";
    case Anim2DPartKind::AnimationPlayer: return "AnimationPlayer";
    case Anim2DPartKind::AnimationTree: return "AnimationTree";
    default: return "Sprite2D";
    }
}

Anim2DPartKind PartKindFromString(std::string_view s) noexcept {
    if (s == "Root" || s == "0") return Anim2DPartKind::Root;
    if (s == "AnimatedSprite2D" || s == "AnimatedSprite" || s == "AnimationSprite2D" || s == "2") return Anim2DPartKind::AnimatedSprite;
    if (s == "Socket2D" || s == "Socket" || s == "3") return Anim2DPartKind::Socket;
    if (s == "Collision2D" || s == "Hitbox" || s == "Collider2D" || s == "4") return Anim2DPartKind::Hitbox;
    if (s == "AnimationPlayer" || s == "5") return Anim2DPartKind::AnimationPlayer;
    if (s == "AnimationTree" || s == "6") return Anim2DPartKind::AnimationTree;
    return Anim2DPartKind::Sprite;
}

std::uint32_t Anim2DControllerAsset::ExpectedDirSlotCount(Anim2DDirectionMode mode) noexcept {
    switch (mode) {
    case Anim2DDirectionMode::Single: return 1u;
    case Anim2DDirectionMode::FlipX2Way: return 1u;
    case Anim2DDirectionMode::Way4: return 4u;
    case Anim2DDirectionMode::Way8: return 8u;
    case Anim2DDirectionMode::Way17FlipX: return 17u;
    case Anim2DDirectionMode::Way32: return 32u;
    default: return 1u;
    }
}

void Anim2DControllerAsset::MapDir32ToSlot(
    Anim2DDirectionMode mode,
    std::int32_t dir32,
    std::uint32_t availableSlots,
    std::uint32_t& outSlotIdx,
    bool& outMirrorX) noexcept {
    outSlotIdx = 0u;
    outMirrorX = false;
    if (availableSlots == 0u) return;

    const std::uint32_t d = static_cast<std::uint32_t>((dir32 % 32 + 32) % 32);
    switch (mode) {
    case Anim2DDirectionMode::Single:
        outSlotIdx = 0u;
        outMirrorX = false;
        break;
    case Anim2DDirectionMode::FlipX2Way:
        // d in 0..15 -> East/North/South right side; d in 17..31 (and 16) -> mirror if left-facing
        if (d > 16u) {
            outSlotIdx = (availableSlots >= 2u) ? 1u : 0u;
            outMirrorX = (availableSlots < 2u);
        } else {
            outSlotIdx = 0u;
            outMirrorX = false;
        }
        break;
    case Anim2DDirectionMode::Way4:
        // Quantize 32 dirs around N(0), E(8), S(16), W(24)
        outSlotIdx = ((d + 4u) / 8u) % 4u;
        outMirrorX = false;
        break;
    case Anim2DDirectionMode::Way8:
        outSlotIdx = ((d + 2u) / 4u) % 8u;
        outMirrorX = false;
        break;
    case Anim2DDirectionMode::Way17FlipX:
        if (d <= 16u) {
            outSlotIdx = d;
            outMirrorX = false;
        } else {
            outSlotIdx = 32u - d;
            outMirrorX = true;
        }
        break;
    case Anim2DDirectionMode::Way32:
        outSlotIdx = d;
        outMirrorX = false;
        break;
    }
    if (outSlotIdx >= availableSlots) {
        outSlotIdx = availableSlots - 1u;
    }
}

void Anim2DControllerAsset::RebuildLookup() {
    materialIndexByHash.clear();
    for (std::uint32_t i = 0u; i < static_cast<std::uint32_t>(materials.size()); ++i) {
        materialIndexByHash[HashName64(materials[i].name)] = i;
    }

    paramIndexByHash.clear();
    for (std::uint32_t pi = 0u; pi < static_cast<std::uint32_t>(params.size()); ++pi) {
        paramIndexByHash[HashName64(params[pi].name)] = pi;
    }

    auto computeFramesTiming = [&](std::vector<Anim2DFrameDef>& frames, float fps, std::vector<float>& outEnds, float& outDur) {
        const float fallbackDur = 1.0f / std::max(0.1f, fps > 0.0f ? fps : defaultFps);
        float total = 0.0f;
        outEnds.resize(frames.size());
        for (std::size_t fi = 0u; fi < frames.size(); ++fi) {
            const float d = (frames[fi].durationSec > 1e-5f) ? frames[fi].durationSec : fallbackDur;
            total += d;
            outEnds[fi] = total;
        }
        outDur = std::max(total, 1e-4f);
    };

    partIndexByHash.clear();
    for (std::uint32_t pi = 0u; pi < static_cast<std::uint32_t>(parts.size()); ++pi) {
        partIndexByHash[HashName64(parts[pi].name)] = pi;
    }
    for (std::uint32_t pi = 0u; pi < static_cast<std::uint32_t>(parts.size()); ++pi) {
        auto& pt = parts[pi];
        pt.compiledParentIdx = (!pt.parentName.empty() && pt.parentName != pt.name) ? FindPartIndex(pt.parentName) : kInvalidIndex;
        pt.compiledDirParamIdx = pt.dirSourceParam.empty() ? kInvalidIndex : FindParamIndex(pt.dirSourceParam);
        pt.seqIndexByHash.clear();
        for (std::uint32_t si = 0u; si < static_cast<std::uint32_t>(pt.spriteFrames.size()); ++si) {
            auto& seq = pt.spriteFrames[si];
            computeFramesTiming(seq.frames, seq.fps, seq.frameEndTimesSec, seq.cachedDurationSec);
            pt.seqIndexByHash[HashName64(seq.name)] = si;
        }
        if (!pt.defaultSeqName.empty()) {
            const auto sit = pt.seqIndexByHash.find(HashName64(pt.defaultSeqName));
            pt.compiledDefaultSeqIdx = (sit != pt.seqIndexByHash.end()) ? sit->second : kInvalidIndex;
        } else {
            pt.compiledDefaultSeqIdx = pt.spriteFrames.empty() ? kInvalidIndex : 0u;
        }
        std::sort(pt.dirAnchors.begin(), pt.dirAnchors.end(), [](const Anim2DSocketDirAnchor& a, const Anim2DSocketDirAnchor& b) {
            return a.dir32 < b.dir32;
        });
    }

    clipIndexByHash.clear();
    for (std::uint32_t ci = 0u; ci < static_cast<std::uint32_t>(clips.size()); ++ci) {
        auto& c = clips[ci];
        clipIndexByHash[HashName64(c.name)] = ci;
        computeFramesTiming(c.frames, c.fps, c.frameEndTimesSec, c.cachedDurationSec);
        float maxPartDur = c.frames.empty() ? 0.0f : c.cachedDurationSec;
        for (auto& ptTr : c.partTracks) {
            ptTr.compiledPartIdx = FindPartIndex(ptTr.partName);
            ptTr.compiledSeqIdx = kInvalidIndex;
            if (ptTr.compiledPartIdx < parts.size() && !ptTr.spriteSeqName.empty()) {
                const auto& partSeqs = parts[ptTr.compiledPartIdx].seqIndexByHash;
                const auto sit = partSeqs.find(HashName64(ptTr.spriteSeqName));
                if (sit != partSeqs.end()) ptTr.compiledSeqIdx = sit->second;
            }
            std::sort(ptTr.keys.begin(), ptTr.keys.end(), [](const Anim2DPartKeyframe& a, const Anim2DPartKeyframe& b) {
                return a.timeSec < b.timeSec;
            });
            if (ptTr.endTimeSec > 0.0f) maxPartDur = std::max(maxPartDur, ptTr.endTimeSec);
            if (!ptTr.keys.empty()) maxPartDur = std::max(maxPartDur, ptTr.keys.back().timeSec);
            if (c.frames.empty() && ptTr.compiledPartIdx < parts.size() &&
                ptTr.compiledSeqIdx < parts[ptTr.compiledPartIdx].spriteFrames.size()) {
                maxPartDur = std::max(
                    maxPartDur,
                    ptTr.startTimeSec + parts[ptTr.compiledPartIdx].spriteFrames[ptTr.compiledSeqIdx].cachedDurationSec);
            }
        }
        if (c.frames.empty()) {
            for (const auto& ov : c.overlays) {
                if (ov.endTimeSec > 0.0f) maxPartDur = std::max(maxPartDur, ov.endTimeSec);
            }
            for (const auto& ev : c.events) {
                maxPartDur = std::max(maxPartDur, ev.timeSec);
            }
            c.cachedDurationSec = std::max({c.cachedDurationSec, maxPartDur, 1.0f / std::max(0.1f, c.fps)});
        } else {
            c.cachedDurationSec = std::max(c.cachedDurationSec, maxPartDur);
        }
    }

    for (auto& layer : layers) {
        layer.compiledPartMaskHashes.clear();
        layer.compiledPartMaskHashes.reserve(layer.partMask.size());
        for (const auto& pm : layer.partMask) {
            if (!pm.empty()) {
                layer.compiledPartMaskHashes.push_back(HashName64(pm));
            }
        }
        layer.compiledEntryStateIdx = kInvalidIndex;
        layer.compiledAnyStateIdx = kInvalidIndex;
        std::unordered_map<std::uint64_t, std::uint32_t> stateIdxMap;
        for (std::uint32_t si = 0u; si < static_cast<std::uint32_t>(layer.states.size()); ++si) {
            auto& st = layer.states[si];
            st.compiledClipIdx = FindClipIndex(st.clipName);
            st.compiledBlendParamXIdx = st.blendParamX.empty() ? kInvalidIndex : FindParamIndex(st.blendParamX);
            st.compiledBlendParamYIdx = st.blendParamY.empty() ? kInvalidIndex : FindParamIndex(st.blendParamY);
            for (auto& bp : st.blendPoints) {
                bp.compiledClipIdx = FindClipIndex(bp.clipName);
            }
            st.compiledOutgoingTransitions.clear();
            stateIdxMap[HashName64(st.name)] = si;
            if (st.kind == Anim2DSmStateKind::AnyState || st.name == "AnyState" || st.name == "*") {
                st.kind = Anim2DSmStateKind::AnyState;
                layer.compiledAnyStateIdx = si;
            }
            if (st.name == layer.entryState) {
                layer.compiledEntryStateIdx = si;
            }
        }
        if (layer.compiledEntryStateIdx == kInvalidIndex) {
            if (const auto it = stateIdxMap.find(HashName64(defaultState)); it != stateIdxMap.end()) {
                layer.compiledEntryStateIdx = it->second;
            } else if (!layer.states.empty()) {
                for (std::uint32_t si = 0u; si < static_cast<std::uint32_t>(layer.states.size()); ++si) {
                    if (layer.states[si].kind == Anim2DSmStateKind::Clip ||
                        layer.states[si].kind == Anim2DSmStateKind::BlendSpace2D ||
                        layer.states[si].kind == Anim2DSmStateKind::Empty) {
                        layer.compiledEntryStateIdx = si;
                        break;
                    }
                }
            }
        }
        // Pass 1: explicit fromState transitions first (so exit-time transitions run before wildcards)
        for (std::uint32_t ti = 0u; ti < static_cast<std::uint32_t>(layer.transitions.size()); ++ti) {
            auto& tr = layer.transitions[ti];
            const auto toIt = stateIdxMap.find(HashName64(tr.toState));
            tr.compiledToStateIdx = (toIt != stateIdxMap.end()) ? toIt->second : kInvalidIndex;
            for (auto& cond : tr.conditions) {
                cond.compiledParamIdx = FindParamIndex(cond.paramName);
            }
            if (tr.fromState != "*" && tr.fromState != "AnyState") {
                const auto fromIt = stateIdxMap.find(HashName64(tr.fromState));
                if (fromIt != stateIdxMap.end()) {
                    layer.states[fromIt->second].compiledOutgoingTransitions.push_back(ti);
                }
            }
        }
        // Pass 2: AnyState / '*' wildcard transitions second
        for (std::uint32_t ti = 0u; ti < static_cast<std::uint32_t>(layer.transitions.size()); ++ti) {
            const auto& tr = layer.transitions[ti];
            if (tr.fromState == "*" || tr.fromState == "AnyState") {
                if (layer.compiledAnyStateIdx != kInvalidIndex) {
                    layer.states[layer.compiledAnyStateIdx].compiledOutgoingTransitions.push_back(ti);
                } else {
                    for (auto& st : layer.states) {
                        if (st.kind == Anim2DSmStateKind::Clip ||
                            st.kind == Anim2DSmStateKind::BlendSpace2D ||
                            st.kind == Anim2DSmStateKind::Empty) {
                            st.compiledOutgoingTransitions.push_back(ti);
                        }
                    }
                }
            }
        }
    }
}

std::uint32_t Anim2DControllerAsset::FindMaterialIndex(std::string_view matName) const noexcept {
    if (matName.empty()) return materials.empty() ? kInvalidIndex : 0u;
    const auto it = materialIndexByHash.find(HashName64(matName));
    return (it != materialIndexByHash.end()) ? it->second : (materials.empty() ? kInvalidIndex : 0u);
}

std::uint32_t Anim2DControllerAsset::FindPartIndex(std::string_view partName) const noexcept {
    if (partName.empty()) return kInvalidIndex;
    const auto it = partIndexByHash.find(HashName64(partName));
    return (it != partIndexByHash.end()) ? it->second : kInvalidIndex;
}

bool Anim2DControllerAsset::LayerAffectsPart(std::uint32_t layerIdx, std::string_view partName) const noexcept {
    if (layerIdx >= layers.size()) return false;
    const auto& hashes = layers[layerIdx].compiledPartMaskHashes;
    if (hashes.empty()) return true;
    const std::uint64_t ph = HashName64(partName);
    for (const std::uint64_t h : hashes) {
        if (h == ph) return true;
    }
    return false;
}

std::uint32_t Anim2DControllerAsset::FindClipIndex(std::string_view clipName) const noexcept {
    const auto it = clipIndexByHash.find(HashName64(clipName));
    return (it != clipIndexByHash.end()) ? it->second : kInvalidIndex;
}

std::uint32_t Anim2DControllerAsset::FindParamIndex(std::string_view paramName) const noexcept {
    const auto it = paramIndexByHash.find(HashName64(paramName));
    return (it != paramIndexByHash.end()) ? it->second : kInvalidIndex;
}

bool Anim2DControllerAsset::ParseFromText(
    std::string_view text,
    Anim2DControllerAsset& outAsset,
    std::string* outError) {
    outAsset = Anim2DControllerAsset{};
    bool sawHeader = false;
    Anim2DClipDef* activeClip = nullptr;
    Anim2DSmLayerDef* activeLayer = nullptr;
    Anim2DPartDef* activePart = nullptr;
    Anim2DSpriteFramesSeqDef* activePartSeq = nullptr;

    std::string cmd;
    std::vector<KvToken> kvs;
    auto findKv = [&](std::string_view k) -> std::string_view {
        for (const auto& kv : kvs) {
            if (kv.key == k) return kv.val;
        }
        return {};
    };
    auto hasKv = [&](std::string_view k) -> bool {
        for (const auto& kv : kvs) {
            if (kv.key == k) return true;
        }
        return false;
    };

    std::size_t lineStart = 0u;
    while (lineStart <= text.size()) {
        std::size_t lineEnd = text.find('\n', lineStart);
        if (lineEnd == std::string_view::npos) lineEnd = text.size();
        const std::string_view line = TrimSv(text.substr(lineStart, lineEnd - lineStart));
        lineStart = lineEnd + 1u;
        if (line.empty() || line.front() == '#') continue;

        ParseLineKvTokens(line, cmd, kvs);
        if (cmd.empty()) continue;

        if (cmd == "@aero-anim2d") {
            sawHeader = true;
            if (hasKv("guid")) outAsset.guid = std::string(findKv("guid"));
            continue;
        }
        if (cmd == "actor") {
            activeClip = nullptr;
            activeLayer = nullptr;
            activePart = nullptr;
            activePartSeq = nullptr;
            if (hasKv("name")) outAsset.name = std::string(findKv("name"));
            if (hasKv("default_state")) outAsset.defaultState = std::string(findKv("default_state"));
            if (hasKv("default_material")) outAsset.defaultMaterial = std::string(findKv("default_material"));
            if (hasKv("controller")) outAsset.controllerScript = std::string(findKv("controller"));
            if (hasKv("ppu")) outAsset.pixelsPerUnit = std::max(1.0f, ParseFloatSv(findKv("ppu"), 100.0f));
            if (hasKv("default_fps")) outAsset.defaultFps = std::max(0.1f, ParseFloatSv(findKv("default_fps"), 12.0f));
            if (hasKv("ysort")) outAsset.ySortDefault = ParseBoolSv(findKv("ysort"), false);
            continue;
        }
        if (cmd == "material") {
            activePart = nullptr;
            activePartSeq = nullptr;
            Anim2DMaterialDef mat{};
            mat.name = std::string(findKv("name"));
            if (mat.name.empty()) mat.name = "mat_" + std::to_string(outAsset.materials.size());
            mat.baseColorPath = std::string(findKv("base"));
            mat.normalMapPath = std::string(findKv("normal"));
            mat.emissiveMapPath = std::string(findKv("emissive"));
            mat.maskMapPath = std::string(findKv("mask"));
            if (hasKv("packed_maps")) mat.packedSpriteMaps = ParseBoolSv(findKv("packed_maps"), true);
            if (hasKv("lit2d")) mat.lit2D = ParseBoolSv(findKv("lit2d"), true);
            if (hasKv("use_mask_tint")) mat.useMaskTint = ParseBoolSv(findKv("use_mask_tint"), true);
            if (hasKv("blend")) mat.blendMode = BlendModeFromString(findKv("blend"));
            outAsset.materials.push_back(std::move(mat));
            if (outAsset.defaultMaterial.empty()) {
                outAsset.defaultMaterial = outAsset.materials.back().name;
            }
            continue;
        }
        if (cmd == "socket_default") {
            Anim2DSocketKey sk{};
            sk.socketName = std::string(findKv("name"));
            sk.frameIndex = hasKv("frame") ? ParseIntSv(findKv("frame"), -1) : -1;
            sk.dirIndex = hasKv("dir") ? ParseIntSv(findKv("dir"), -1) : -1;
            sk.x = ParseFloatSv(findKv("x"), 0.0f);
            sk.y = ParseFloatSv(findKv("y"), 0.0f);
            sk.rotationDeg = ParseFloatSv(findKv("rot"), 0.0f);
            sk.scaleX = hasKv("sx") ? ParseFloatSv(findKv("sx"), 1.0f) : 1.0f;
            sk.scaleY = hasKv("sy") ? ParseFloatSv(findKv("sy"), 1.0f) : 1.0f;
            sk.sortingOrderOffset = ParseIntSv(findKv("order"), 0);
            sk.visible = hasKv("visible") ? ParseBoolSv(findKv("visible"), true) : true;
            sk.inheritFlipX = hasKv("inherit_flipx") ? ParseBoolSv(findKv("inherit_flipx"), true) : true;
            sk.locked = hasKv("locked") ? ParseBoolSv(findKv("locked"), false) : false;
            if (!sk.socketName.empty()) {
                outAsset.defaultSockets.push_back(std::move(sk));
            }
            continue;
        }
        auto parseCollider = [&]() -> Anim2DColliderDef {
            Anim2DColliderDef col{};
            col.name = hasKv("name") ? std::string(findKv("name")) : "Hitbox";
            col.socketName = std::string(findKv("socket"));
            const auto roleSv = findKv("role");
            if (roleSv == "Hurtbox") col.role = Anim2DColliderRole::Hurtbox;
            else if (roleSv == "Trigger") col.role = Anim2DColliderRole::Trigger;
            else col.role = Anim2DColliderRole::Hitbox;
            const auto shapeSv = findKv("shape");
            if (shapeSv == "Aabb") col.shape = Anim2DColliderShape::Aabb;
            else if (shapeSv == "Circle") col.shape = Anim2DColliderShape::Circle;
            else col.shape = Anim2DColliderShape::Obb;
            col.offsetX = ParseFloatSv(findKv("x"), 0.0f);
            col.offsetY = ParseFloatSv(findKv("y"), 0.0f);
            col.halfW = std::max(0.01f, ParseFloatSv(findKv("hw"), 0.35f));
            col.halfH = std::max(0.01f, ParseFloatSv(findKv("hh"), 0.35f));
            col.rotationDeg = ParseFloatSv(findKv("rot"), 0.0f);
            if (hasKv("mask")) col.layerMask = static_cast<std::uint16_t>(std::max(0, ParseIntSv(findKv("mask"), 1)));
            col.startTimeSec = hasKv("start") ? std::max(0.0f, ParseFloatSv(findKv("start"), 0.0f)) : 0.0f;
            col.endTimeSec = hasKv("end") ? ParseFloatSv(findKv("end"), -1.0f) : -1.0f;
            col.visible = hasKv("visible") ? ParseBoolSv(findKv("visible"), true) : true;
            col.locked = hasKv("locked") ? ParseBoolSv(findKv("locked"), false) : false;
            return col;
        };
        if (cmd == "hitbox_default") {
            outAsset.defaultColliders.push_back(parseCollider());
            continue;
        }
        if (cmd == "param") {
            Anim2DSmParamDef p{};
            p.name = std::string(findKv("name"));
            p.kind = ParamKindFromString(findKv("kind"));
            if (hasKv("default")) {
                const auto dv = findKv("default");
                if (dv == "true") p.defaultValue = 1.0f;
                else if (dv == "false") p.defaultValue = 0.0f;
                else p.defaultValue = ParseFloatSv(dv, 0.0f);
            }
            if (!p.name.empty()) {
                outAsset.params.push_back(std::move(p));
            }
            continue;
        }
        if (cmd == "part") {
            activeClip = nullptr;
            activeLayer = nullptr;
            activePartSeq = nullptr;
            Anim2DPartDef pt{};
            pt.name = std::string(findKv("name"));
            if (pt.name.empty()) pt.name = "Part_" + std::to_string(outAsset.parts.size());
            pt.parentName = std::string(findKv("parent"));
            if (hasKv("kind")) pt.kind = PartKindFromString(findKv("kind"));
            pt.materialName = std::string(findKv("mat"));
            if (pt.materialName.empty() && hasKv("material")) pt.materialName = std::string(findKv("material"));
            pt.defaultSliceName = std::string(findKv("slice"));
            pt.defaultSeqName = std::string(findKv("seq"));
            pt.dirSourceParam = std::string(findKv("dir_param"));
            if (hasKv("dir_mode")) pt.dirMode = DirectionModeFromString(findKv("dir_mode"));
            pt.x = ParseFloatSv(findKv("x"), 0.0f);
            pt.y = ParseFloatSv(findKv("y"), 0.0f);
            pt.rotationDeg = ParseFloatSv(findKv("rot"), 0.0f);
            pt.scaleX = hasKv("sx") ? ParseFloatSv(findKv("sx"), 1.0f) : 1.0f;
            pt.scaleY = hasKv("sy") ? ParseFloatSv(findKv("sy"), 1.0f) : 1.0f;
            pt.pivotX = hasKv("px") ? ParseFloatSv(findKv("px"), 0.5f) : 0.5f;
            pt.pivotY = hasKv("py") ? ParseFloatSv(findKv("py"), 0.5f) : 0.5f;
            pt.worldWidth = ParseFloatSv(findKv("w"), 0.0f);
            pt.worldHeight = ParseFloatSv(findKv("h"), 0.0f);
            pt.sortingOrderOffset = ParseIntSv(findKv("order"), 0);
            pt.visible = hasKv("visible") ? ParseBoolSv(findKv("visible"), true) : true;
            pt.inheritFlipX = hasKv("inherit_flipx") ? ParseBoolSv(findKv("inherit_flipx"), true) : true;
            pt.locked = hasKv("locked") ? ParseBoolSv(findKv("locked"), false) : false;
            if (hasKv("shape")) {
                const std::string_view sh = findKv("shape");
                if (sh == "Obb" || sh == "OBB") pt.colliderShape = Anim2DColliderShape::Obb;
                else if (sh == "Circle") pt.colliderShape = Anim2DColliderShape::Circle;
                else pt.colliderShape = Anim2DColliderShape::Aabb;
            }
            if (hasKv("role")) {
                const std::string_view rl = findKv("role");
                if (rl == "Hurtbox") pt.colliderRole = Anim2DColliderRole::Hurtbox;
                else if (rl == "Trigger") pt.colliderRole = Anim2DColliderRole::Trigger;
                else pt.colliderRole = Anim2DColliderRole::Hitbox;
            }
            if (hasKv("hw")) pt.halfW = std::max(0.01f, ParseFloatSv(findKv("hw"), 0.4f));
            if (hasKv("hh")) pt.halfH = std::max(0.01f, ParseFloatSv(findKv("hh"), 0.4f));
            if (hasKv("disabled")) pt.disabled = ParseBoolSv(findKv("disabled"), false);
            if (hasKv("trigger")) pt.isTrigger = ParseBoolSv(findKv("trigger"), false);
            if (hasKv("mask")) pt.layerMask = static_cast<std::uint16_t>(std::max(0, ParseIntSv(findKv("mask"), 1)));
            pt.assignedClip = std::string(findKv("assigned_clip"));
            pt.autoplayClip = std::string(findKv("autoplay"));
            if (hasKv("speed_scale")) pt.speedScale = std::max(0.0f, ParseFloatSv(findKv("speed_scale"), 1.0f));
            pt.rootNodeName = std::string(findKv("root_node"));
            pt.targetPlayerName = std::string(findKv("anim_player"));
            if (hasKv("tree_active")) pt.treeActive = ParseBoolSv(findKv("tree_active"), true);
            pt.targetLayerName = std::string(findKv("target_layer"));
            outAsset.parts.push_back(std::move(pt));
            activePart = &outAsset.parts.back();
            continue;
        }
        if (cmd == "sprite_seq" && activePart) {
            Anim2DSpriteFramesSeqDef seq{};
            seq.name = std::string(findKv("name"));
            if (seq.name.empty()) seq.name = "seq_" + std::to_string(activePart->spriteFrames.size());
            seq.materialName = hasKv("mat") ? std::string(findKv("mat")) : std::string(findKv("material"));
            if (hasKv("dir_mode")) seq.dirMode = DirectionModeFromString(findKv("dir_mode"));
            else seq.dirMode = activePart->dirMode;
            if (hasKv("loop")) seq.loopMode = LoopModeFromString(findKv("loop"));
            seq.fps = hasKv("fps") ? std::max(0.1f, ParseFloatSv(findKv("fps"), outAsset.defaultFps)) : outAsset.defaultFps;
            activePart->spriteFrames.push_back(std::move(seq));
            activePartSeq = &activePart->spriteFrames.back();
            continue;
        }
        if (cmd == "dir_anchor" && activePart) {
            Anim2DSocketDirAnchor anc{};
            anc.dir32 = std::clamp(ParseIntSv(findKv("dir"), 0), 0, 31);
            anc.x = ParseFloatSv(findKv("x"), 0.0f);
            anc.y = ParseFloatSv(findKv("y"), 0.0f);
            anc.rotationDeg = ParseFloatSv(findKv("rot"), 0.0f);
            anc.sortingOrderOffset = ParseIntSv(findKv("order"), activePart->sortingOrderOffset);
            activePart->dirAnchors.push_back(std::move(anc));
            continue;
        }
        if (cmd == "clip") {
            activeLayer = nullptr;
            activePart = nullptr;
            activePartSeq = nullptr;
            Anim2DClipDef clip{};
            clip.name = std::string(findKv("name"));
            if (clip.name.empty()) clip.name = "Clip_" + std::to_string(outAsset.clips.size());
            clip.groupName = std::string(findKv("group"));
            clip.materialName = std::string(findKv("material"));
            if (hasKv("dir_mode")) clip.dirMode = DirectionModeFromString(findKv("dir_mode"));
            if (hasKv("loop")) clip.loopMode = LoopModeFromString(findKv("loop"));
            if (hasKv("fps")) clip.fps = std::max(0.1f, ParseFloatSv(findKv("fps"), outAsset.defaultFps));
            else clip.fps = outAsset.defaultFps;
            outAsset.clips.push_back(std::move(clip));
            activeClip = &outAsset.clips.back();
            continue;
        }
        if (cmd == "dir_row" && (activePartSeq || activeClip)) {
            std::vector<Anim2DFrameDef>& targetFrames = activePartSeq ? activePartSeq->frames : activeClip->frames;
            const std::string& defaultMat = activePartSeq
                ? (!activePartSeq->materialName.empty() ? activePartSeq->materialName : activePart->materialName)
                : activeClip->materialName;
            const std::size_t frameIdx = static_cast<std::size_t>(std::max(0, ParseIntSv(findKv("frame"), static_cast<std::int32_t>(targetFrames.size()))));
            if (targetFrames.size() <= frameIdx) targetFrames.resize(frameIdx + 1u);
            auto& fr = targetFrames[frameIdx];
            if (hasKv("dur")) fr.durationSec = ParseFloatSv(findKv("dur"), 0.0f);
            const std::string matName = hasKv("mat") ? std::string(findKv("mat")) : defaultMat;
            const float px = hasKv("px") ? ParseFloatSv(findKv("px"), 0.5f) : 0.5f;
            const float py = hasKv("py") ? ParseFloatSv(findKv("py"), 0.5f) : 0.5f;
            const float ww = ParseFloatSv(findKv("w"), 0.0f);
            const float wh = ParseFloatSv(findKv("h"), 0.0f);
            const auto sliceList = SplitDelimited(findKv("slices"), ',');
            fr.dirs.clear();
            fr.dirs.reserve(sliceList.size());
            for (const auto& sl : sliceList) {
                Anim2DSpriteSample smp{};
                smp.materialName = matName;
                smp.sliceName = sl;
                smp.pivotX = px;
                smp.pivotY = py;
                smp.worldWidth = ww;
                smp.worldHeight = wh;
                fr.dirs.push_back(std::move(smp));
            }
            continue;
        }
        if (cmd == "dir_slice" && (activePartSeq || activeClip)) {
            std::vector<Anim2DFrameDef>& targetFrames = activePartSeq ? activePartSeq->frames : activeClip->frames;
            const std::string& defaultMat = activePartSeq
                ? (!activePartSeq->materialName.empty() ? activePartSeq->materialName : activePart->materialName)
                : activeClip->materialName;
            const std::size_t frameIdx = static_cast<std::size_t>(std::max(0, ParseIntSv(findKv("frame"), 0)));
            const std::size_t dirIdx = static_cast<std::size_t>(std::max(0, ParseIntSv(findKv("dir"), 0)));
            if (targetFrames.size() <= frameIdx) targetFrames.resize(frameIdx + 1u);
            auto& fr = targetFrames[frameIdx];
            if (hasKv("dur")) fr.durationSec = ParseFloatSv(findKv("dur"), 0.0f);
            if (fr.dirs.size() <= dirIdx) fr.dirs.resize(dirIdx + 1u);
            auto& smp = fr.dirs[dirIdx];
            smp.materialName = hasKv("mat") ? std::string(findKv("mat")) : defaultMat;
            smp.sliceName = std::string(findKv("slice"));
            smp.flipX = ParseBoolSv(findKv("flipx"), false);
            smp.flipY = ParseBoolSv(findKv("flipy"), false);
            if (hasKv("px")) smp.pivotX = ParseFloatSv(findKv("px"), 0.5f);
            if (hasKv("py")) smp.pivotY = ParseFloatSv(findKv("py"), 0.5f);
            if (hasKv("w")) smp.worldWidth = ParseFloatSv(findKv("w"), 0.0f);
            if (hasKv("h")) smp.worldHeight = ParseFloatSv(findKv("h"), 0.0f);
            continue;
        }
        if (cmd == "part_track" && activeClip) {
            Anim2DClipPartTrackDef ptTr{};
            ptTr.partName = std::string(findKv("part"));
            ptTr.spriteSeqName = std::string(findKv("seq"));
            ptTr.startTimeSec = hasKv("start") ? std::max(0.0f, ParseFloatSv(findKv("start"), 0.0f)) : 0.0f;
            ptTr.endTimeSec = hasKv("end") ? ParseFloatSv(findKv("end"), -1.0f) : -1.0f;
            if (hasKv("visible")) {
                ptTr.hasVisible = true;
                ptTr.visible = ParseBoolSv(findKv("visible"), true);
            }
            ptTr.offsetX = ParseFloatSv(findKv("x"), 0.0f);
            ptTr.offsetY = ParseFloatSv(findKv("y"), 0.0f);
            ptTr.rotationDeg = ParseFloatSv(findKv("rot"), 0.0f);
            ptTr.scaleX = hasKv("sx") ? ParseFloatSv(findKv("sx"), 1.0f) : 1.0f;
            ptTr.scaleY = hasKv("sy") ? ParseFloatSv(findKv("sy"), 1.0f) : 1.0f;
            ptTr.sortingOrderOffset = ParseIntSv(findKv("order"), 0);
            if (!ptTr.partName.empty()) {
                activeClip->partTracks.push_back(std::move(ptTr));
            }
            continue;
        }
        if (cmd == "part_key" && activeClip) {
            const std::string pName = std::string(findKv("part"));
            if (!pName.empty()) {
                Anim2DClipPartTrackDef* targetTr = nullptr;
                for (auto& tr : activeClip->partTracks) {
                    if (tr.partName == pName) { targetTr = &tr; break; }
                }
                if (!targetTr) {
                    Anim2DClipPartTrackDef np{};
                    np.partName = pName;
                    activeClip->partTracks.push_back(std::move(np));
                    targetTr = &activeClip->partTracks.back();
                }
                Anim2DPartKeyframe pk{};
                pk.timeSec = std::max(0.0f, ParseFloatSv(findKv("t"), 0.0f));
                if (hasKv("visible")) { pk.hasVisible = true; pk.visible = ParseBoolSv(findKv("visible"), true); }
                if (hasKv("x") || hasKv("y")) { pk.hasPos = true; pk.x = ParseFloatSv(findKv("x"), 0.0f); pk.y = ParseFloatSv(findKv("y"), 0.0f); }
                if (hasKv("rot")) { pk.hasRot = true; pk.rotationDeg = ParseFloatSv(findKv("rot"), 0.0f); }
                pk.seqName = std::string(findKv("seq"));
                targetTr->keys.push_back(std::move(pk));
            }
            continue;
        }
        if (cmd == "socket" && activeClip) {
            Anim2DSocketKey sk{};
            sk.socketName = std::string(findKv("name"));
            sk.frameIndex = hasKv("frame") ? ParseIntSv(findKv("frame"), -1) : -1;
            sk.dirIndex = hasKv("dir") ? ParseIntSv(findKv("dir"), -1) : -1;
            sk.x = ParseFloatSv(findKv("x"), 0.0f);
            sk.y = ParseFloatSv(findKv("y"), 0.0f);
            sk.rotationDeg = ParseFloatSv(findKv("rot"), 0.0f);
            sk.scaleX = hasKv("sx") ? ParseFloatSv(findKv("sx"), 1.0f) : 1.0f;
            sk.scaleY = hasKv("sy") ? ParseFloatSv(findKv("sy"), 1.0f) : 1.0f;
            sk.sortingOrderOffset = ParseIntSv(findKv("order"), 0);
            sk.visible = hasKv("visible") ? ParseBoolSv(findKv("visible"), true) : true;
            sk.inheritFlipX = hasKv("inherit_flipx") ? ParseBoolSv(findKv("inherit_flipx"), true) : true;
            sk.locked = hasKv("locked") ? ParseBoolSv(findKv("locked"), false) : false;
            if (!sk.socketName.empty()) {
                activeClip->sockets.push_back(std::move(sk));
            }
            continue;
        }
        if (cmd == "overlay" && activeClip) {
            Anim2DOverlayDef ov{};
            ov.name = hasKv("name") ? std::string(findKv("name")) : "fx_overlay";
            ov.socketName = std::string(findKv("socket"));
            ov.texturePath = std::string(findKv("tex"));
            ov.sliceName = std::string(findKv("slice"));
            ov.startTimeSec = hasKv("start") ? std::max(0.0f, ParseFloatSv(findKv("start"), 0.0f)) : 0.0f;
            ov.endTimeSec = hasKv("end") ? ParseFloatSv(findKv("end"), -1.0f) : -1.0f;
            ov.offsetX = ParseFloatSv(findKv("x"), 0.0f);
            ov.offsetY = ParseFloatSv(findKv("y"), 0.0f);
            ov.rotationDeg = ParseFloatSv(findKv("rot"), 0.0f);
            ov.width = std::max(0.02f, hasKv("w") ? ParseFloatSv(findKv("w"), 0.55f) : 0.55f);
            ov.height = std::max(0.02f, hasKv("h") ? ParseFloatSv(findKv("h"), 0.55f) : 0.55f);
            ov.sortingOrderOffset = hasKv("order") ? ParseIntSv(findKv("order"), 2) : 2;
            ov.blendMode = hasKv("blend") ? BlendModeFromString(findKv("blend")) : Anim2DBlendMode::Additive;
            ov.inheritFlipX = hasKv("inherit_flipx") ? ParseBoolSv(findKv("inherit_flipx"), true) : true;
            ov.visible = hasKv("visible") ? ParseBoolSv(findKv("visible"), true) : true;
            ov.locked = hasKv("locked") ? ParseBoolSv(findKv("locked"), false) : false;
            activeClip->overlays.push_back(std::move(ov));
            continue;
        }
        if (cmd == "script" && activeClip) {
            Anim2DScriptActionDef sa{};
            sa.kind = hasKv("kind") ? ScriptActionKindFromString(findKv("kind")) : Anim2DScriptActionKind::PlaySound;
            sa.name = hasKv("name") ? std::string(findKv("name")) : std::string(ScriptActionKindToString(sa.kind));
            sa.eventName = std::string(findKv("event"));
            sa.timeSec = std::max(0.0f, ParseFloatSv(findKv("time"), 0.0f));
            sa.target = std::string(findKv("target"));
            sa.argX = hasKv("x") ? ParseFloatSv(findKv("x"), (sa.kind == Anim2DScriptActionKind::PlaySound ? 1.0f : 0.0f))
                                 : (sa.kind == Anim2DScriptActionKind::PlaySound ? 1.0f : 0.0f);
            sa.argY = ParseFloatSv(findKv("y"), 0.0f);
            sa.argStr = std::string(findKv("str"));
            activeClip->scriptActions.push_back(std::move(sa));
            continue;
        }
        if (cmd == "event" && activeClip) {
            Anim2DEventKey ev{};
            ev.name = std::string(findKv("name"));
            ev.timeSec = ParseFloatSv(findKv("time"), 0.0f);
            ev.intArg = ParseIntSv(findKv("int"), 0);
            ev.floatArg = ParseFloatSv(findKv("float"), 0.0f);
            ev.stringArg = std::string(findKv("str"));
            if (!ev.name.empty()) {
                activeClip->events.push_back(std::move(ev));
            }
            continue;
        }
        if (cmd == "hitbox" && activeClip) {
            activeClip->colliders.push_back(parseCollider());
            continue;
        }
        if (cmd == "layer") {
            activeClip = nullptr;
            activePart = nullptr;
            activePartSeq = nullptr;
            Anim2DSmLayerDef lay{};
            lay.name = hasKv("name") ? std::string(findKv("name")) : "Base";
            lay.entryState = std::string(findKv("entry"));
            lay.defaultWeight = hasKv("weight") ? std::clamp(ParseFloatSv(findKv("weight"), 1.0f), 0.0f, 1.0f) : 1.0f;
            lay.enabled = hasKv("enabled") ? ParseBoolSv(findKv("enabled"), true) : true;
            if (hasKv("blend")) lay.blendMode = LayerBlendModeFromString(findKv("blend"));
            if (hasKv("mask")) {
                for (const auto& item : SplitDelimited(findKv("mask"), ',')) {
                    if (!item.empty()) lay.partMask.push_back(item);
                }
            }
            outAsset.layers.push_back(std::move(lay));
            activeLayer = &outAsset.layers.back();
            continue;
        }
        if (cmd == "state") {
            if (!activeLayer) {
                outAsset.layers.push_back(Anim2DSmLayerDef{});
                activeLayer = &outAsset.layers.back();
            }
            Anim2DSmStateDef st{};
            st.name = std::string(findKv("name"));
            st.groupName = std::string(findKv("group"));
            const auto ksv = findKv("kind");
            if (ksv == "Entry") st.kind = Anim2DSmStateKind::Entry;
            else if (ksv == "AnyState") st.kind = Anim2DSmStateKind::AnyState;
            else if (ksv == "Exit") st.kind = Anim2DSmStateKind::Exit;
            else if (ksv == "BlendSpace2D" || ksv == "Blend2D") st.kind = Anim2DSmStateKind::BlendSpace2D;
            else if (ksv == "Empty") st.kind = Anim2DSmStateKind::Empty;
            else st.kind = Anim2DSmStateKind::Clip;
            if (st.kind == Anim2DSmStateKind::Clip) {
                st.clipName = hasKv("clip") ? std::string(findKv("clip")) : st.name;
            } else if (hasKv("clip")) {
                st.clipName = std::string(findKv("clip"));
            }
            if (hasKv("param_x")) st.blendParamX = std::string(findKv("param_x"));
            if (hasKv("param_y")) st.blendParamY = std::string(findKv("param_y"));
            if (hasKv("pos")) {
                const auto p = SplitDelimited(findKv("pos"), ',');
                if (p.size() >= 2u) {
                    st.editorX = ParseFloatSv(p[0], 120.0f);
                    st.editorY = ParseFloatSv(p[1], 120.0f);
                }
            }
            if (!st.name.empty()) {
                activeLayer->states.push_back(std::move(st));
            }
            continue;
        }
        if (cmd == "blend_point" && activeLayer && !activeLayer->states.empty()) {
            auto& st = activeLayer->states.back();
            Anim2DBlendPoint2D bp{};
            bp.clipName = std::string(findKv("clip"));
            bp.x = ParseFloatSv(findKv("x"), 0.0f);
            bp.y = ParseFloatSv(findKv("y"), 0.0f);
            bp.flipX = ParseBoolSv(findKv("flipx"), false);
            if (!bp.clipName.empty()) {
                st.blendPoints.push_back(std::move(bp));
            }
            continue;
        }
        if (cmd == "transition") {
            if (!activeLayer) {
                outAsset.layers.push_back(Anim2DSmLayerDef{});
                activeLayer = &outAsset.layers.back();
            }
            Anim2DSmTransitionDef tr{};
            tr.fromState = std::string(findKv("from"));
            tr.toState = std::string(findKv("to"));
            tr.durationSec = ParseFloatSv(findKv("dur"), 0.0f);
            tr.hasExitTime = ParseBoolSv(findKv("has_exit"), false);
            tr.exitTimeNormalized = hasKv("exit_time") ? ParseFloatSv(findKv("exit_time"), 1.0f) : 1.0f;
            tr.canInterrupt = hasKv("interrupt") ? ParseBoolSv(findKv("interrupt"), true) : true;
            if (hasKv("cond")) {
                const auto parts = SplitDelimited(findKv("cond"), '&');
                for (const auto& part : parts) {
                    Anim2DSmCondDef c{};
                    if (TryParseCondExpr(part, c)) {
                        tr.conditions.push_back(std::move(c));
                    }
                }
            }
            if (!tr.toState.empty()) {
                activeLayer->transitions.push_back(std::move(tr));
            }
            continue;
        }
    }

    if (!sawHeader) {
        if (outError) *outError = "Missing @aero-anim2d header";
        return false;
    }

    outAsset.RebuildLookup();
    return true;
}

bool Anim2DControllerAsset::LoadFromFile(
    const std::filesystem::path& filePath,
    Anim2DControllerAsset& outAsset,
    std::string* outError) {
    std::ifstream in(filePath, std::ios::binary);
    if (!in.is_open()) {
        if (outError) *outError = "Failed to open .anim2d file";
        return false;
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    return ParseFromText(ss.str(), outAsset, outError);
}

std::string Anim2DControllerAsset::SerializeToText() const {
    std::string out;
    out.reserve(4096u);
    out += "@aero-anim2d version=1";
    if (!guid.empty()) {
        out += " guid=" + EscapeQuoted(guid);
    }
    out += "\n";

    out += "actor name=" + EscapeQuoted(name) +
           " default_state=" + EscapeQuoted(defaultState) +
           " default_material=" + EscapeQuoted(defaultMaterial);
    if (!controllerScript.empty()) out += " controller=" + EscapeQuoted(controllerScript);
    out += " ppu=" + FormatFloatClean(pixelsPerUnit) +
           " default_fps=" + FormatFloatClean(defaultFps) +
           " ysort=" + (ySortDefault ? "true" : "false") + "\n\n";

    for (const auto& mat : materials) {
        out += "material name=" + EscapeQuoted(mat.name) +
               " base=" + EscapeQuoted(mat.baseColorPath);
        if (!mat.normalMapPath.empty()) out += " normal=" + EscapeQuoted(mat.normalMapPath);
        if (!mat.emissiveMapPath.empty()) out += " emissive=" + EscapeQuoted(mat.emissiveMapPath);
        if (!mat.maskMapPath.empty()) out += " mask=" + EscapeQuoted(mat.maskMapPath);
        out += std::string(" packed_maps=") + (mat.packedSpriteMaps ? "true" : "false") +
               " lit2d=" + (mat.lit2D ? "true" : "false") +
               " use_mask_tint=" + (mat.useMaskTint ? "true" : "false") +
               " blend=" + BlendModeToString(mat.blendMode) + "\n";
    }
    if (!materials.empty()) out += "\n";

    auto writeSocket = [&](const char* cmd, const char* indent, const Anim2DSocketKey& sk) {
        out += indent;
        out += cmd;
        out += " name=" + EscapeQuoted(sk.socketName);
        if (sk.frameIndex >= 0) out += " frame=" + std::to_string(sk.frameIndex);
        if (sk.dirIndex >= 0) out += " dir=" + std::to_string(sk.dirIndex);
        out += " x=" + FormatFloatClean(sk.x) +
               " y=" + FormatFloatClean(sk.y) +
               " rot=" + FormatFloatClean(sk.rotationDeg) +
               " sx=" + FormatFloatClean(sk.scaleX) +
               " sy=" + FormatFloatClean(sk.scaleY) +
               " order=" + std::to_string(sk.sortingOrderOffset) +
               " visible=" + (sk.visible ? "true" : "false") +
               " inherit_flipx=" + (sk.inheritFlipX ? "true" : "false");
        if (sk.locked) out += " locked=true";
        out += "\n";
    };

    auto writeCollider = [&](const char* cmd, const char* indent, const Anim2DColliderDef& col) {
        const char* roleStr = (col.role == Anim2DColliderRole::Hurtbox)
            ? "Hurtbox"
            : (col.role == Anim2DColliderRole::Trigger ? "Trigger" : "Hitbox");
        const char* shapeStr = (col.shape == Anim2DColliderShape::Aabb)
            ? "Aabb"
            : (col.shape == Anim2DColliderShape::Circle ? "Circle" : "Obb");
        out += indent;
        out += cmd;
        out += " name=" + EscapeQuoted(col.name);
        if (!col.socketName.empty()) out += " socket=" + EscapeQuoted(col.socketName);
        out += std::string(" role=") + roleStr +
               " shape=" + shapeStr +
               " x=" + FormatFloatClean(col.offsetX) +
               " y=" + FormatFloatClean(col.offsetY) +
               " hw=" + FormatFloatClean(col.halfW) +
               " hh=" + FormatFloatClean(col.halfH) +
               " rot=" + FormatFloatClean(col.rotationDeg) +
               " mask=" + std::to_string(col.layerMask);
        if (col.startTimeSec > 1e-5f) out += " start=" + FormatFloatClean(col.startTimeSec);
        if (col.endTimeSec >= 0.0f) out += " end=" + FormatFloatClean(col.endTimeSec);
        if (!col.visible) out += " visible=false";
        if (col.locked) out += " locked=true";
        out += "\n";
    };

    for (const auto& sk : defaultSockets) {
        writeSocket("socket_default", "", sk);
    }
    if (!defaultSockets.empty()) out += "\n";

    for (const auto& col : defaultColliders) {
        writeCollider("hitbox_default", "", col);
    }
    if (!defaultColliders.empty()) out += "\n";

    for (const auto& p : params) {
        out += "param name=" + EscapeQuoted(p.name) +
               " kind=" + ParamKindToString(p.kind);
        if (p.kind == Anim2DParamKind::Bool) {
            out += std::string(" default=") + (p.defaultValue > 0.5f ? "true" : "false");
        } else {
            out += " default=" + FormatFloatClean(p.defaultValue);
        }
        out += "\n";
    }
    if (!params.empty()) out += "\n";

    auto writeFrames = [&](const char* indent, const std::vector<Anim2DFrameDef>& frames, const std::string& parentMat) {
        for (std::size_t fi = 0u; fi < frames.size(); ++fi) {
            const auto& fr = frames[fi];
            if (fr.dirs.empty()) continue;

            bool uniform = true;
            const auto& first = fr.dirs[0];
            for (const auto& d : fr.dirs) {
                if (d.materialName != first.materialName ||
                    std::fabs(d.pivotX - first.pivotX) > 1e-4f ||
                    std::fabs(d.pivotY - first.pivotY) > 1e-4f ||
                    std::fabs(d.worldWidth - first.worldWidth) > 1e-4f ||
                    std::fabs(d.worldHeight - first.worldHeight) > 1e-4f ||
                    d.flipX || d.flipY) {
                    uniform = false;
                    break;
                }
            }
            if (uniform) {
                std::string joined;
                for (std::size_t di = 0u; di < fr.dirs.size(); ++di) {
                    if (di > 0u) joined.push_back(',');
                    joined += fr.dirs[di].sliceName;
                }
                out += indent;
                out += "dir_row frame=" + std::to_string(fi);
                if (fr.durationSec > 1e-5f) out += " dur=" + FormatFloatClean(fr.durationSec);
                if (!first.materialName.empty() && first.materialName != parentMat) {
                    out += " mat=" + EscapeQuoted(first.materialName);
                }
                if (std::fabs(first.pivotX - 0.5f) > 1e-4f) out += " px=" + FormatFloatClean(first.pivotX);
                if (std::fabs(first.pivotY - 0.5f) > 1e-4f) out += " py=" + FormatFloatClean(first.pivotY);
                if (first.worldWidth > 0.0f) out += " w=" + FormatFloatClean(first.worldWidth);
                if (first.worldHeight > 0.0f) out += " h=" + FormatFloatClean(first.worldHeight);
                out += " slices=" + EscapeQuoted(joined) + "\n";
            } else {
                for (std::size_t di = 0u; di < fr.dirs.size(); ++di) {
                    const auto& d = fr.dirs[di];
                    out += indent;
                    out += "dir_slice frame=" + std::to_string(fi) + " dir=" + std::to_string(di);
                    if (di == 0u && fr.durationSec > 1e-5f) out += " dur=" + FormatFloatClean(fr.durationSec);
                    if (!d.materialName.empty() && d.materialName != parentMat) {
                        out += " mat=" + EscapeQuoted(d.materialName);
                    }
                    out += " slice=" + EscapeQuoted(d.sliceName);
                    if (d.flipX) out += " flipx=true";
                    if (d.flipY) out += " flipy=true";
                    if (std::fabs(d.pivotX - 0.5f) > 1e-4f) out += " px=" + FormatFloatClean(d.pivotX);
                    if (std::fabs(d.pivotY - 0.5f) > 1e-4f) out += " py=" + FormatFloatClean(d.pivotY);
                    if (d.worldWidth > 0.0f) out += " w=" + FormatFloatClean(d.worldWidth);
                    if (d.worldHeight > 0.0f) out += " h=" + FormatFloatClean(d.worldHeight);
                    out += "\n";
                }
            }
        }
    };

    for (const auto& pt : parts) {
        out += "part name=" + EscapeQuoted(pt.name);
        if (!pt.parentName.empty()) out += " parent=" + EscapeQuoted(pt.parentName);
        out += std::string(" kind=") + PartKindToString(pt.kind);
        if (!pt.materialName.empty()) out += " mat=" + EscapeQuoted(pt.materialName);
        if (!pt.defaultSliceName.empty()) out += " slice=" + EscapeQuoted(pt.defaultSliceName);
        if (!pt.defaultSeqName.empty()) out += " seq=" + EscapeQuoted(pt.defaultSeqName);
        if (!pt.dirSourceParam.empty()) out += " dir_param=" + EscapeQuoted(pt.dirSourceParam);
        if (pt.dirMode != Anim2DDirectionMode::Single) out += std::string(" dir_mode=") + DirectionModeToString(pt.dirMode);
        if (std::fabs(pt.x) > 1e-5f) out += " x=" + FormatFloatClean(pt.x);
        if (std::fabs(pt.y) > 1e-5f) out += " y=" + FormatFloatClean(pt.y);
        if (std::fabs(pt.rotationDeg) > 1e-4f) out += " rot=" + FormatFloatClean(pt.rotationDeg);
        if (std::fabs(pt.scaleX - 1.0f) > 1e-4f) out += " sx=" + FormatFloatClean(pt.scaleX);
        if (std::fabs(pt.scaleY - 1.0f) > 1e-4f) out += " sy=" + FormatFloatClean(pt.scaleY);
        if (std::fabs(pt.pivotX - 0.5f) > 1e-4f) out += " px=" + FormatFloatClean(pt.pivotX);
        if (std::fabs(pt.pivotY - 0.5f) > 1e-4f) out += " py=" + FormatFloatClean(pt.pivotY);
        if (pt.worldWidth > 0.0f) out += " w=" + FormatFloatClean(pt.worldWidth);
        if (pt.worldHeight > 0.0f) out += " h=" + FormatFloatClean(pt.worldHeight);
        if (pt.sortingOrderOffset != 0) out += " order=" + std::to_string(pt.sortingOrderOffset);
        if (!pt.visible) out += " visible=false";
        if (!pt.inheritFlipX) out += " inherit_flipx=false";
        if (pt.locked) out += " locked=true";
        if (pt.kind == Anim2DPartKind::Hitbox) {
            const char* sh = (pt.colliderShape == Anim2DColliderShape::Obb) ? "Obb" : (pt.colliderShape == Anim2DColliderShape::Circle ? "Circle" : "Aabb");
            const char* rl = (pt.colliderRole == Anim2DColliderRole::Hurtbox) ? "Hurtbox" : (pt.colliderRole == Anim2DColliderRole::Trigger ? "Trigger" : "Hitbox");
            out += std::string(" shape=") + sh + " role=" + rl +
                   " hw=" + FormatFloatClean(pt.halfW) + " hh=" + FormatFloatClean(pt.halfH);
            if (pt.disabled) out += " disabled=true";
            if (pt.isTrigger) out += " trigger=true";
            if (pt.layerMask != 1u) out += " mask=" + std::to_string(pt.layerMask);
        }
        if (pt.kind == Anim2DPartKind::AnimationPlayer) {
            if (!pt.assignedClip.empty()) out += " assigned_clip=" + EscapeQuoted(pt.assignedClip);
            if (!pt.autoplayClip.empty()) out += " autoplay=" + EscapeQuoted(pt.autoplayClip);
            if (std::fabs(pt.speedScale - 1.0f) > 1e-4f) out += " speed_scale=" + FormatFloatClean(pt.speedScale);
            if (!pt.rootNodeName.empty()) out += " root_node=" + EscapeQuoted(pt.rootNodeName);
        }
        if (pt.kind == Anim2DPartKind::AnimationTree) {
            if (!pt.targetPlayerName.empty()) out += " anim_player=" + EscapeQuoted(pt.targetPlayerName);
            if (!pt.treeActive) out += " tree_active=false";
            if (!pt.targetLayerName.empty()) out += " target_layer=" + EscapeQuoted(pt.targetLayerName);
        }
        out += "\n";

        for (const auto& anc : pt.dirAnchors) {
            out += "  dir_anchor dir=" + std::to_string(anc.dir32) +
                   " x=" + FormatFloatClean(anc.x) +
                   " y=" + FormatFloatClean(anc.y) +
                   " rot=" + FormatFloatClean(anc.rotationDeg);
            if (anc.sortingOrderOffset != pt.sortingOrderOffset) {
                out += " order=" + std::to_string(anc.sortingOrderOffset);
            }
            out += "\n";
        }
        for (const auto& seq : pt.spriteFrames) {
            out += "  sprite_seq name=" + EscapeQuoted(seq.name);
            if (!seq.materialName.empty() && seq.materialName != pt.materialName) {
                out += " mat=" + EscapeQuoted(seq.materialName);
            }
            out += std::string(" dir_mode=") + DirectionModeToString(seq.dirMode) +
                   " loop=" + LoopModeToString(seq.loopMode) +
                   " fps=" + FormatFloatClean(seq.fps) + "\n";
            const std::string effSeqMat = !seq.materialName.empty() ? seq.materialName : pt.materialName;
            writeFrames("    ", seq.frames, effSeqMat);
        }
    }
    if (!parts.empty()) out += "\n";

    for (const auto& clip : clips) {
        out += "clip name=" + EscapeQuoted(clip.name);
        if (!clip.groupName.empty()) out += " group=" + EscapeQuoted(clip.groupName);
        if (!clip.materialName.empty()) out += " material=" + EscapeQuoted(clip.materialName);
        out += std::string(" dir_mode=") + DirectionModeToString(clip.dirMode) +
               " loop=" + LoopModeToString(clip.loopMode) +
               " fps=" + FormatFloatClean(clip.fps) + "\n";

        writeFrames("  ", clip.frames, clip.materialName);

        for (const auto& ptTr : clip.partTracks) {
            out += "  part_track part=" + EscapeQuoted(ptTr.partName);
            if (!ptTr.spriteSeqName.empty()) out += " seq=" + EscapeQuoted(ptTr.spriteSeqName);
            if (ptTr.startTimeSec > 1e-5f) out += " start=" + FormatFloatClean(ptTr.startTimeSec);
            if (ptTr.endTimeSec >= 0.0f) out += " end=" + FormatFloatClean(ptTr.endTimeSec);
            if (ptTr.hasVisible) out += std::string(" visible=") + (ptTr.visible ? "true" : "false");
            if (std::fabs(ptTr.offsetX) > 1e-5f) out += " x=" + FormatFloatClean(ptTr.offsetX);
            if (std::fabs(ptTr.offsetY) > 1e-5f) out += " y=" + FormatFloatClean(ptTr.offsetY);
            if (std::fabs(ptTr.rotationDeg) > 1e-4f) out += " rot=" + FormatFloatClean(ptTr.rotationDeg);
            if (std::fabs(ptTr.scaleX - 1.0f) > 1e-4f) out += " sx=" + FormatFloatClean(ptTr.scaleX);
            if (std::fabs(ptTr.scaleY - 1.0f) > 1e-4f) out += " sy=" + FormatFloatClean(ptTr.scaleY);
            if (ptTr.sortingOrderOffset != 0) out += " order=" + std::to_string(ptTr.sortingOrderOffset);
            out += "\n";
            for (const auto& pk : ptTr.keys) {
                out += "    part_key part=" + EscapeQuoted(ptTr.partName) + " t=" + FormatFloatClean(pk.timeSec);
                if (pk.hasVisible) out += std::string(" visible=") + (pk.visible ? "true" : "false");
                if (pk.hasPos) out += " x=" + FormatFloatClean(pk.x) + " y=" + FormatFloatClean(pk.y);
                if (pk.hasRot) out += " rot=" + FormatFloatClean(pk.rotationDeg);
                if (!pk.seqName.empty()) out += " seq=" + EscapeQuoted(pk.seqName);
                out += "\n";
            }
        }

        for (const auto& sk : clip.sockets) {
            writeSocket("socket", "  ", sk);
        }
        for (const auto& ov : clip.overlays) {
            out += "  overlay name=" + EscapeQuoted(ov.name);
            if (!ov.socketName.empty()) out += " socket=" + EscapeQuoted(ov.socketName);
            if (!ov.texturePath.empty()) out += " tex=" + EscapeQuoted(ov.texturePath);
            if (!ov.sliceName.empty()) out += " slice=" + EscapeQuoted(ov.sliceName);
            out += " start=" + FormatFloatClean(ov.startTimeSec);
            if (ov.endTimeSec >= 0.0f) out += " end=" + FormatFloatClean(ov.endTimeSec);
            out += " x=" + FormatFloatClean(ov.offsetX) +
                   " y=" + FormatFloatClean(ov.offsetY) +
                   " rot=" + FormatFloatClean(ov.rotationDeg) +
                   " w=" + FormatFloatClean(ov.width) +
                   " h=" + FormatFloatClean(ov.height) +
                   " order=" + std::to_string(ov.sortingOrderOffset) +
                   " blend=" + BlendModeToString(ov.blendMode) +
                   " inherit_flipx=" + (ov.inheritFlipX ? "true" : "false") +
                   " visible=" + (ov.visible ? "true" : "false");
            if (ov.locked) out += " locked=true";
            out += "\n";
        }
        for (const auto& ev : clip.events) {
            out += "  event time=" + FormatFloatClean(ev.timeSec) +
                   " name=" + EscapeQuoted(ev.name);
            if (ev.intArg != 0) out += " int=" + std::to_string(ev.intArg);
            if (ev.floatArg != 0.0f) out += " float=" + FormatFloatClean(ev.floatArg);
            if (!ev.stringArg.empty()) out += " str=" + EscapeQuoted(ev.stringArg);
            out += "\n";
        }
        for (const auto& sa : clip.scriptActions) {
            out += "  script time=" + FormatFloatClean(sa.timeSec) +
                   " kind=" + ScriptActionKindToString(sa.kind) +
                   " name=" + EscapeQuoted(sa.name);
            if (!sa.eventName.empty()) out += " event=" + EscapeQuoted(sa.eventName);
            if (!sa.target.empty()) out += " target=" + EscapeQuoted(sa.target);
            if (std::fabs(sa.argX) > 1e-5f) out += " x=" + FormatFloatClean(sa.argX);
            if (std::fabs(sa.argY) > 1e-5f) out += " y=" + FormatFloatClean(sa.argY);
            if (!sa.argStr.empty()) out += " str=" + EscapeQuoted(sa.argStr);
            out += "\n";
        }
        for (const auto& col : clip.colliders) {
            writeCollider("hitbox", "  ", col);
        }
        out += "\n";
    }

    for (const auto& layer : layers) {
        out += "layer name=" + EscapeQuoted(layer.name) +
               " entry=" + EscapeQuoted(layer.entryState) +
               " weight=" + FormatFloatClean(layer.defaultWeight) +
               " enabled=" + (layer.enabled ? "true" : "false") +
               " blend=" + LayerBlendModeToString(layer.blendMode);
        if (!layer.partMask.empty()) {
            std::string joined;
            for (std::size_t mi = 0u; mi < layer.partMask.size(); ++mi) {
                if (mi > 0u) joined.push_back(',');
                joined += layer.partMask[mi];
            }
            out += " mask=" + EscapeQuoted(joined);
        }
        out += "\n";
        for (const auto& st : layer.states) {
            const char* kStr = "Clip";
            switch (st.kind) {
            case Anim2DSmStateKind::Entry: kStr = "Entry"; break;
            case Anim2DSmStateKind::AnyState: kStr = "AnyState"; break;
            case Anim2DSmStateKind::Exit: kStr = "Exit"; break;
            case Anim2DSmStateKind::BlendSpace2D: kStr = "BlendSpace2D"; break;
            case Anim2DSmStateKind::Empty: kStr = "Empty"; break;
            case Anim2DSmStateKind::Clip:
            default: kStr = "Clip"; break;
            }
            out += "  state name=" + EscapeQuoted(st.name);
            if (!st.groupName.empty()) out += " group=" + EscapeQuoted(st.groupName);
            out += std::string(" kind=") + kStr;
            if (!st.clipName.empty() && st.kind == Anim2DSmStateKind::Clip) {
                out += " clip=" + EscapeQuoted(st.clipName);
            }
            if (st.kind == Anim2DSmStateKind::BlendSpace2D) {
                if (!st.blendParamX.empty()) out += " param_x=" + EscapeQuoted(st.blendParamX);
                if (!st.blendParamY.empty()) out += " param_y=" + EscapeQuoted(st.blendParamY);
            }
            out += " pos=\"" + FormatFloatClean(st.editorX) + "," + FormatFloatClean(st.editorY) + "\"\n";
            if (st.kind == Anim2DSmStateKind::BlendSpace2D) {
                for (const auto& bp : st.blendPoints) {
                    out += "    blend_point clip=" + EscapeQuoted(bp.clipName) +
                           " x=" + FormatFloatClean(bp.x) +
                           " y=" + FormatFloatClean(bp.y);
                    if (bp.flipX) out += " flipx=true";
                    out += "\n";
                }
            }
        }
        for (const auto& tr : layer.transitions) {
            out += "  transition from=" + EscapeQuoted(tr.fromState) +
                   " to=" + EscapeQuoted(tr.toState) +
                   " dur=" + FormatFloatClean(tr.durationSec) +
                   " has_exit=" + (tr.hasExitTime ? "true" : "false");
            if (tr.hasExitTime) out += " exit_time=" + FormatFloatClean(tr.exitTimeNormalized);
            if (!tr.canInterrupt) out += " interrupt=false";
            if (!tr.conditions.empty()) {
                std::string condJoined;
                for (std::size_t ci = 0u; ci < tr.conditions.size(); ++ci) {
                    if (ci > 0u) condJoined += " & ";
                    const auto& c = tr.conditions[ci];
                    if (c.op == Anim2DCondOp::TriggerFired) {
                        condJoined += c.paramName;
                    } else {
                        condJoined += c.paramName + CondOpToString(c.op) + FormatFloatClean(c.threshold);
                    }
                }
                out += " cond=" + EscapeQuoted(condJoined);
            }
            out += "\n";
        }
        out += "\n";
    }

    return out;
}

bool Anim2DControllerAsset::SaveToFile(const std::filesystem::path& filePath, std::string* outError) const {
    std::error_code ec;
    if (filePath.has_parent_path()) {
        std::filesystem::create_directories(filePath.parent_path(), ec);
    }
    std::ofstream out(filePath, std::ios::binary | std::ios::trunc);
    if (!out.is_open()) {
        if (outError) *outError = "Failed to open .anim2d file for writing";
        return false;
    }
    const std::string text = SerializeToText();
    out.write(text.data(), static_cast<std::streamsize>(text.size()));
    if (!out.good()) {
        if (outError) *outError = "Failed writing .anim2d file";
        return false;
    }
    return true;
}

} // namespace aero_engine::anim2d
