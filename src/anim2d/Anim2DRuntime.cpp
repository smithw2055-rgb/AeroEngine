#include "aero_engine/anim2d/Anim2DRuntime.hpp"

#include <algorithm>
#include <cmath>

namespace aero_engine::anim2d {
namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kDegToRad = kPi / 180.0f;

[[nodiscard]] float ShortestAngleLerpDeg(float aDeg, float bDeg, float t) noexcept {
    const float diff = std::fmod(bDeg - aDeg + 540.0f, 360.0f) - 180.0f;
    return aDeg + diff * t;
}

[[nodiscard]] bool TagMatchesCsv(std::string_view csv, std::string_view want) noexcept {
    if (want.empty()) return true;
    std::size_t pos = 0u;
    while (pos <= csv.size()) {
        const std::size_t comma = csv.find(',', pos);
        std::string_view item = (comma == std::string_view::npos) ? csv.substr(pos) : csv.substr(pos, comma - pos);
        while (!item.empty() && item.front() == ' ') item.remove_prefix(1u);
        while (!item.empty() && item.back() == ' ') item.remove_suffix(1u);
        if (item == want) return true;
        if (comma == std::string_view::npos) break;
        pos = comma + 1u;
    }
    return false;
}

[[nodiscard]] bool IsWindowActiveOnClip(
    const Anim2DClipDef* clip,
    float sampleTimeSec,
    Anim2DWindowKind kind,
    std::string_view tag) noexcept {
    if (!clip) return false;
    for (const auto& w : clip->windows) {
        if (!w.visible) continue;
        if (w.kind != kind) continue;
        if (sampleTimeSec + 1e-5f < w.startTimeSec) continue;
        if (w.endTimeSec >= 0.0f && sampleTimeSec > w.endTimeSec + 1e-5f) continue;
        if (TagMatchesCsv(w.tag, tag)) return true;
    }
    return false;
}

[[nodiscard]] bool EvaluateCondition(
    const Anim2DSmCondDef& cond,
    const std::vector<float>& paramValues,
    const std::vector<std::uint8_t>& triggerPending,
    const Anim2DClipDef* activeClip = nullptr,
    float activeClipTimeSec = 0.0f) noexcept {
    if (cond.op == Anim2DCondOp::WindowActive) {
        return IsWindowActiveOnClip(activeClip, activeClipTimeSec, cond.compiledWindowKind, cond.windowTag);
    }
    const std::uint32_t pi = cond.compiledParamIdx;
    if (pi == kInvalidIndex || pi >= paramValues.size()) return false;
    if (cond.op == Anim2DCondOp::TriggerFired) {
        return pi < triggerPending.size() && triggerPending[pi] != 0u;
    }
    const float v = paramValues[pi];
    const float t = cond.threshold;
    switch (cond.op) {
    case Anim2DCondOp::Equal:          return std::fabs(v - t) <= 1e-4f;
    case Anim2DCondOp::NotEqual:       return std::fabs(v - t) > 1e-4f;
    case Anim2DCondOp::LessOrEqual:    return v <= t + 1e-5f;
    case Anim2DCondOp::GreaterOrEqual: return v >= t - 1e-5f;
    case Anim2DCondOp::Less:           return v < t - 1e-5f;
    case Anim2DCondOp::Greater:        return v > t + 1e-5f;
    default:                           return false;
    }
}

[[nodiscard]] float SampleClipRootMotionChannel(
    const Anim2DClipDef& clip,
    Anim2DCurveChannel ch,
    float timeSec) noexcept {
    for (const auto& ct : clip.rootMotionCurves) {
        if (ct.channel == ch) {
            return EvaluateCurveTrack(ct, timeSec, 0.0f);
        }
    }
    return 0.0f;
}

[[nodiscard]] float WrapLoopTime(
    Anim2DLoopMode loopMode,
    float durationSec,
    float rawTimeSec,
    bool& outFinished) noexcept {
    outFinished = false;
    const float dur = std::max(durationSec, 1e-4f);
    if (loopMode == Anim2DLoopMode::OneShot) {
        if (rawTimeSec >= dur) {
            outFinished = true;
            return dur;
        }
        return std::max(0.0f, rawTimeSec);
    }
    if (loopMode == Anim2DLoopMode::PingPong) {
        const float span2 = dur * 2.0f;
        const float w = std::fmod(std::max(0.0f, rawTimeSec), span2);
        return (w <= dur) ? w : (span2 - w);
    }
    return std::fmod(std::max(0.0f, rawTimeSec), dur);
}

[[nodiscard]] const Anim2DVisualFrameDef* SampleVisualTrackFrame(
    const Anim2DVisualTrackDef& vt,
    float sampleTimeSec,
    std::uint32_t& outFrameIdx) noexcept {
    outFrameIdx = 0u;
    if (vt.frames.empty()) return nullptr;
    // Binary search by startTimeSec
    auto it = std::upper_bound(
        vt.frames.begin(),
        vt.frames.end(),
        sampleTimeSec + 1e-5f,
        [](float t, const Anim2DVisualFrameDef& f) { return t < f.startTimeSec; });
    if (it != vt.frames.begin()) {
        --it;
        const std::uint32_t idx = static_cast<std::uint32_t>(it - vt.frames.begin());
        const float endT = it->startTimeSec + std::max(1e-4f, it->durationSec);
        if (sampleTimeSec <= endT + 1e-4f) {
            outFrameIdx = idx;
            return &(*it);
        }
    }
    // Check inclusive right boundary for OneShot at exact clip end
    const auto& last = vt.frames.back();
    const float lastEnd = last.startTimeSec + std::max(1e-4f, last.durationSec);
    if (sampleTimeSec >= last.startTimeSec - 1e-5f && sampleTimeSec <= lastEnd + 1e-4f) {
        outFrameIdx = static_cast<std::uint32_t>(vt.frames.size() - 1u);
        return &last;
    }
    return nullptr;
}

struct ResolvedMountTransform {
    float x = 0.0f;
    float y = 0.0f;
    float rotationDeg = 0.0f;
    float halfW = 0.35f;
    float halfH = 0.35f;
    float scaleX = 1.0f;
    float scaleY = 1.0f;
    std::int32_t sortingOrderOffset = 0;
    bool visible = true;
    bool isKeyDir = false;
};

[[nodiscard]] ResolvedMountTransform EvaluateMountLocal(
    const Anim2DMountDef& m,
    Anim2DDirectionMode dirMode,
    std::uint32_t dirSlot,
    float sampleTimeSec) noexcept {
    ResolvedMountTransform out{};
    out.x = m.x;
    out.y = m.y;
    out.rotationDeg = m.rotationDeg;
    out.halfW = m.halfW;
    out.halfH = m.halfH;
    out.sortingOrderOffset = m.sortingOrderOffset;
    out.visible = m.visible;

    if (m.byDir && !m.dirKeys.empty()) {
        const std::int32_t q = static_cast<std::int32_t>(dirSlot);
        const auto& keys = m.dirKeys;
        const std::uint32_t expectedSlots = std::max(1u, Anim2DControllerAsset::ExpectedDirSlotCount(dirMode));

        // Exact match check
        for (const auto& dk : keys) {
            if (dk.dirIndex == q) {
                out.x = dk.x;
                out.y = dk.y;
                out.rotationDeg = dk.rotationDeg;
                if (dk.halfW > 1e-4f) out.halfW = dk.halfW;
                if (dk.halfH > 1e-4f) out.halfH = dk.halfH;
                if (dk.hasOrder) out.sortingOrderOffset = dk.sortingOrderOffset;
                out.visible = dk.visible;
                out.isKeyDir = true;
                break;
            }
        }

        if (!out.isKeyDir) {
            const bool circularWrap = (dirMode == Anim2DDirectionMode::Way4 ||
                                       dirMode == Anim2DDirectionMode::Way8 ||
                                       dirMode == Anim2DDirectionMode::Way32);
            if (keys.size() == 1u) {
                const auto& k = keys.front();
                out.x = k.x; out.y = k.y; out.rotationDeg = k.rotationDeg;
                if (k.halfW > 1e-4f) out.halfW = k.halfW;
                if (k.halfH > 1e-4f) out.halfH = k.halfH;
                if (k.hasOrder) out.sortingOrderOffset = k.sortingOrderOffset;
                out.visible = k.visible;
            } else if (!circularWrap) {
                if (q <= keys.front().dirIndex) {
                    const auto& k = keys.front();
                    out.x = k.x; out.y = k.y; out.rotationDeg = k.rotationDeg;
                    if (k.halfW > 1e-4f) out.halfW = k.halfW;
                    if (k.halfH > 1e-4f) out.halfH = k.halfH;
                    if (k.hasOrder) out.sortingOrderOffset = k.sortingOrderOffset;
                    out.visible = k.visible;
                } else if (q >= keys.back().dirIndex) {
                    const auto& k = keys.back();
                    out.x = k.x; out.y = k.y; out.rotationDeg = k.rotationDeg;
                    if (k.halfW > 1e-4f) out.halfW = k.halfW;
                    if (k.halfH > 1e-4f) out.halfH = k.halfH;
                    if (k.hasOrder) out.sortingOrderOffset = k.sortingOrderOffset;
                    out.visible = k.visible;
                } else {
                    for (std::size_t i = 0u; i + 1u < keys.size(); ++i) {
                        const auto& a = keys[i];
                        const auto& b = keys[i + 1u];
                        if (q >= a.dirIndex && q <= b.dirIndex) {
                            const float span = static_cast<float>(std::max(1, b.dirIndex - a.dirIndex));
                            const float t = static_cast<float>(q - a.dirIndex) / span;
                            out.x = a.x + (b.x - a.x) * t;
                            out.y = a.y + (b.y - a.y) * t;
                            out.rotationDeg = ShortestAngleLerpDeg(a.rotationDeg, b.rotationDeg, t);
                            const float hwA = (a.halfW > 1e-4f) ? a.halfW : m.halfW;
                            const float hwB = (b.halfW > 1e-4f) ? b.halfW : m.halfW;
                            const float hhA = (a.halfH > 1e-4f) ? a.halfH : m.halfH;
                            const float hhB = (b.halfH > 1e-4f) ? b.halfH : m.halfH;
                            out.halfW = hwA + (hwB - hwA) * t;
                            out.halfH = hhA + (hhB - hhA) * t;
                            out.sortingOrderOffset = (t < 0.5f)
                                ? (a.hasOrder ? a.sortingOrderOffset : m.sortingOrderOffset)
                                : (b.hasOrder ? b.sortingOrderOffset : m.sortingOrderOffset);
                            out.visible = (t < 0.5f) ? a.visible : b.visible;
                            break;
                        }
                    }
                }
            } else {
                std::size_t lo = keys.size() - 1u;
                std::size_t hi = 0u;
                for (std::size_t i = 0u; i < keys.size(); ++i) {
                    if (keys[i].dirIndex < q) {
                        lo = i;
                        hi = (i + 1u) % keys.size();
                    }
                }
                const auto& a = keys[lo];
                const auto& b = keys[hi];
                const std::int32_t N = static_cast<std::int32_t>(expectedSlots);
                const std::int32_t spanInt = (b.dirIndex > a.dirIndex) ? (b.dirIndex - a.dirIndex) : (b.dirIndex + N - a.dirIndex);
                const std::int32_t stepInt = (q >= a.dirIndex) ? (q - a.dirIndex) : (q + N - a.dirIndex);
                const float t = (spanInt > 0) ? (static_cast<float>(stepInt) / static_cast<float>(spanInt)) : 0.0f;
                out.x = a.x + (b.x - a.x) * t;
                out.y = a.y + (b.y - a.y) * t;
                out.rotationDeg = ShortestAngleLerpDeg(a.rotationDeg, b.rotationDeg, t);
                const float hwA = (a.halfW > 1e-4f) ? a.halfW : m.halfW;
                const float hwB = (b.halfW > 1e-4f) ? b.halfW : m.halfW;
                const float hhA = (a.halfH > 1e-4f) ? a.halfH : m.halfH;
                const float hhB = (b.halfH > 1e-4f) ? b.halfH : m.halfH;
                out.halfW = hwA + (hwB - hwA) * t;
                out.halfH = hhA + (hhB - hhA) * t;
                out.sortingOrderOffset = (t < 0.5f)
                    ? (a.hasOrder ? a.sortingOrderOffset : m.sortingOrderOffset)
                    : (b.hasOrder ? b.sortingOrderOffset : m.sortingOrderOffset);
                out.visible = (t < 0.5f) ? a.visible : b.visible;
            }
        }
    }

    if (!m.keyframes.empty()) {
        const bool hasDirBase = (m.byDir && !m.dirKeys.empty());
        Anim2DTrackKeyframe fallback{};
        fallback.x = hasDirBase ? 0.0f : out.x;
        fallback.y = hasDirBase ? 0.0f : out.y;
        fallback.rotationDeg = hasDirBase ? 0.0f : out.rotationDeg;
        const Anim2DTrackKeyframe kf = EvaluateTrackKeyframes(m.keyframes, sampleTimeSec, fallback);
        if (hasDirBase) {
            out.x += kf.x;
            out.y += kf.y;
            out.rotationDeg += kf.rotationDeg;
        } else {
            out.x = kf.x;
            out.y = kf.y;
            out.rotationDeg = kf.rotationDeg;
        }
        out.scaleX = kf.scaleX;
        out.scaleY = kf.scaleY;
    }
    if (!m.curves.empty()) {
        const bool hasDirBase = (m.byDir && !m.dirKeys.empty());
        for (const auto& ct : m.curves) {
            switch (ct.channel) {
            case Anim2DCurveChannel::PosX:
                out.x = hasDirBase ? (out.x + EvaluateCurveTrack(ct, sampleTimeSec, 0.0f)) : EvaluateCurveTrack(ct, sampleTimeSec, out.x);
                break;
            case Anim2DCurveChannel::PosY:
                out.y = hasDirBase ? (out.y + EvaluateCurveTrack(ct, sampleTimeSec, 0.0f)) : EvaluateCurveTrack(ct, sampleTimeSec, out.y);
                break;
            case Anim2DCurveChannel::RotationDeg:
                out.rotationDeg = hasDirBase ? (out.rotationDeg + EvaluateCurveTrack(ct, sampleTimeSec, 0.0f)) : EvaluateCurveTrack(ct, sampleTimeSec, out.rotationDeg);
                break;
            case Anim2DCurveChannel::ScaleX:
                out.scaleX = EvaluateCurveTrack(ct, sampleTimeSec, out.scaleX);
                break;
            case Anim2DCurveChannel::ScaleY:
                out.scaleY = EvaluateCurveTrack(ct, sampleTimeSec, out.scaleY);
                break;
            default: break;
            }
        }
    }
    return out;
}

void ResolveSlotMaterial(
    const Anim2DControllerAsset& asset,
    std::string_view slotName,
    std::string_view activeSkin,
    const std::unordered_map<std::uint64_t, std::string>* slotTexOverrides,
    Anim2DEvaluatedVisual& dst) noexcept {
    const std::string_view effSlot = !slotName.empty() ? slotName : std::string_view(asset.defaultSlot);
    dst.slotName = effSlot;
    const std::uint32_t sIdx = asset.FindSlotIndex(effSlot);
    dst.compiledSlotIdx = sIdx;
    if (sIdx < asset.slots.size()) {
        const auto& s = asset.slots[sIdx];
        dst.baseColorPath = s.baseColorPath;
        dst.normalMapPath = s.normalMapPath;
        dst.emissiveMapPath = s.emissiveMapPath;
        dst.maskMapPath = s.maskMapPath;
        dst.texturePathHash64 = s.compiledTexHash64;
        dst.normalPathHash64 = s.compiledNormHash64;
        dst.emissivePathHash64 = s.compiledEmisHash64;
        dst.packedSpriteMaps = s.packedSpriteMaps;
        dst.lit2D = s.lit2D;
        dst.useMaskTint = s.useMaskTint;
        dst.blendMode = s.blendMode;
    }
    const std::string_view effSkin = !activeSkin.empty() ? activeSkin : std::string_view(asset.defaultSkin);
    if (!effSkin.empty()) {
        const std::uint32_t skinIdx = asset.FindSkinIndex(effSkin);
        if (skinIdx < asset.skins.size()) {
            const std::uint64_t slotHash = (sIdx < asset.slots.size() && asset.slots[sIdx].nameHash64 != 0u)
                ? asset.slots[sIdx].nameHash64
                : HashName64(effSlot);
            for (const auto& ov : asset.skins[skinIdx].overrides) {
                const bool match = (ov.compiledSlotHash64 != 0u) ? (ov.compiledSlotHash64 == slotHash) : (ov.slotName == effSlot);
                if (match) {
                    if (!ov.baseColorPath.empty()) {
                        dst.baseColorPath = ov.baseColorPath;
                        dst.texturePathHash64 = ov.compiledTexHash64 ? ov.compiledTexHash64 : HashName64(ov.baseColorPath);
                    }
                    if (!ov.normalMapPath.empty()) {
                        dst.normalMapPath = ov.normalMapPath;
                        dst.normalPathHash64 = ov.compiledNormHash64 ? ov.compiledNormHash64 : HashName64(ov.normalMapPath);
                    }
                    if (!ov.emissiveMapPath.empty()) {
                        dst.emissiveMapPath = ov.emissiveMapPath;
                        dst.emissivePathHash64 = ov.compiledEmisHash64 ? ov.compiledEmisHash64 : HashName64(ov.emissiveMapPath);
                    }
                    if (ov.hasTint) {
                        dst.tintR *= ov.tintR;
                        dst.tintG *= ov.tintG;
                        dst.tintB *= ov.tintB;
                        dst.opacity *= ov.tintA;
                    }
                    break;
                }
            }
        }
    }
    if (slotTexOverrides && !effSlot.empty()) {
        const std::uint64_t slotHash = (sIdx < asset.slots.size() && asset.slots[sIdx].nameHash64 != 0u)
            ? asset.slots[sIdx].nameHash64
            : HashName64(effSlot);
        const auto it = slotTexOverrides->find(slotHash);
        if (it != slotTexOverrides->end() && !it->second.empty()) {
            dst.baseColorPath = it->second;
            dst.texturePathHash64 = HashName64(dst.baseColorPath);
        }
    }
    if (dst.texturePathHash64 == 0u && !dst.baseColorPath.empty()) {
        dst.texturePathHash64 = HashName64(dst.baseColorPath);
    }
    if (dst.normalPathHash64 == 0u && !dst.normalMapPath.empty()) {
        dst.normalPathHash64 = HashName64(dst.normalMapPath);
    }
    if (dst.emissivePathHash64 == 0u && !dst.emissiveMapPath.empty()) {
        dst.emissivePathHash64 = HashName64(dst.emissiveMapPath);
    }
}

struct BlendSpaceSample {
    std::uint32_t clipIdx = kInvalidIndex;
    bool flipX = false;
    float weight = 0.0f;
};

std::uint32_t ResolveBlendSpaceSamples(
    const Anim2DControllerAsset& doc,
    const std::vector<float>& paramValues,
    const Anim2DSmStateDef& st,
    BlendSpaceSample (&outSamples)[3]) noexcept {
    if (st.kind == Anim2DSmStateKind::Empty ||
        st.kind == Anim2DSmStateKind::Entry ||
        st.kind == Anim2DSmStateKind::AnyState ||
        st.kind == Anim2DSmStateKind::Exit ||
        st.kind == Anim2DSmStateKind::SubStateMachine) {
        return 0u;
    }

    if (st.kind == Anim2DSmStateKind::BlendSpace1D) {
        const float px = (st.compiledBlendParamXIdx < paramValues.size()) ? paramValues[st.compiledBlendParamXIdx] : 0.0f;
        const Anim2DBlendPoint2D* lo = nullptr;
        const Anim2DBlendPoint2D* hi = nullptr;
        float bestLoDist = 1e30f;
        float bestHiDist = 1e30f;
        for (const auto& bp : st.blendPoints) {
            if (bp.compiledClipIdx >= doc.clips.size()) continue;
            if (bp.x <= px) {
                const float d = px - bp.x;
                if (d < bestLoDist) { bestLoDist = d; lo = &bp; }
            }
            if (bp.x >= px) {
                const float d = bp.x - px;
                if (d < bestHiDist) { bestHiDist = d; hi = &bp; }
            }
        }
        if (lo && hi && lo != hi && (hi->x - lo->x) > 1e-5f) {
            const float t = std::clamp((px - lo->x) / (hi->x - lo->x), 0.0f, 1.0f);
            const float wLo = 1.0f - t;
            const float wHi = t;
            if (wLo >= wHi) {
                outSamples[0] = {lo->compiledClipIdx, lo->flipX, wLo};
                outSamples[1] = {hi->compiledClipIdx, hi->flipX, wHi};
            } else {
                outSamples[0] = {hi->compiledClipIdx, hi->flipX, wHi};
                outSamples[1] = {lo->compiledClipIdx, lo->flipX, wLo};
            }
            return 2u;
        }
        if (lo) {
            outSamples[0] = {lo->compiledClipIdx, lo->flipX, 1.0f};
            return 1u;
        }
        if (hi) {
            outSamples[0] = {hi->compiledClipIdx, hi->flipX, 1.0f};
            return 1u;
        }
        if (st.compiledClipIdx < doc.clips.size()) {
            outSamples[0] = {st.compiledClipIdx, false, 1.0f};
            return 1u;
        }
        return 0u;
    }

    if (st.kind == Anim2DSmStateKind::BlendSpace2D) {
        const float px = (st.compiledBlendParamXIdx < paramValues.size()) ? paramValues[st.compiledBlendParamXIdx] : 0.0f;
        const float py = (st.compiledBlendParamYIdx < paramValues.size()) ? paramValues[st.compiledBlendParamYIdx] : 0.0f;
        struct Cand { std::uint32_t clipIdx; bool flipX; float d2; };
        Cand top[3] = {{kInvalidIndex, false, 1e30f}, {kInvalidIndex, false, 1e30f}, {kInvalidIndex, false, 1e30f}};
        std::uint32_t count = 0u;
        for (const auto& bp : st.blendPoints) {
            if (bp.compiledClipIdx >= doc.clips.size()) continue;
            const float dx = bp.x - px;
            const float dy = bp.y - py;
            const float d2 = dx * dx + dy * dy;
            if (d2 <= 1e-6f) {
                outSamples[0] = {bp.compiledClipIdx, bp.flipX, 1.0f};
                return 1u;
            }
            if (count < 3u) {
                top[count++] = {bp.compiledClipIdx, bp.flipX, d2};
            } else {
                std::uint32_t worst = 0u;
                if (top[1].d2 > top[worst].d2) worst = 1u;
                if (top[2].d2 > top[worst].d2) worst = 2u;
                if (d2 < top[worst].d2) {
                    top[worst] = {bp.compiledClipIdx, bp.flipX, d2};
                }
            }
        }
        if (count == 0u) {
            if (st.compiledClipIdx < doc.clips.size()) {
                outSamples[0] = {st.compiledClipIdx, false, 1.0f};
                return 1u;
            }
            return 0u;
        }
        // Sort ascending by distance (nearest = highest weight first)
        for (std::uint32_t i = 0u; i < count; ++i) {
            for (std::uint32_t j = i + 1u; j < count; ++j) {
                if (top[j].d2 < top[i].d2) std::swap(top[i], top[j]);
            }
        }
        float invSum = 0.0f;
        float ws[3]{};
        for (std::uint32_t i = 0u; i < count; ++i) {
            ws[i] = 1.0f / (std::sqrt(top[i].d2) + 1e-4f);
            invSum += ws[i];
        }
        const float norm = (invSum > 1e-6f) ? (1.0f / invSum) : 1.0f;
        for (std::uint32_t i = 0u; i < count; ++i) {
            outSamples[i] = {top[i].clipIdx, top[i].flipX, ws[i] * norm};
        }
        return count;
    }

    if (st.compiledClipIdx < doc.clips.size()) {
        outSamples[0] = {st.compiledClipIdx, false, 1.0f};
        return 1u;
    }
    return 0u;
}

void ResolveStateClipAndFlip(
    const Anim2DControllerAsset& doc,
    const std::vector<float>& paramValues,
    const Anim2DSmStateDef& st,
    std::uint32_t& outClipIdx,
    bool& outFlipX) noexcept {
    BlendSpaceSample samples[3]{};
    const std::uint32_t n = ResolveBlendSpaceSamples(doc, paramValues, st, samples);
    if (n > 0u) {
        outClipIdx = samples[0].clipIdx;
        outFlipX = samples[0].flipX;
    } else {
        outClipIdx = kInvalidIndex;
        outFlipX = false;
    }
}

[[nodiscard]] const Anim2DEvaluatedSocket* FindSocketByHash(
    const std::vector<Anim2DEvaluatedSocket>& sockets,
    std::uint64_t nameHash64) noexcept {
    if (nameHash64 == 0u) return nullptr;
    for (const auto& sk : sockets) {
        if (sk.nameHash64 == nameHash64) return &sk;
    }
    return nullptr;
}

[[nodiscard]] const Anim2DEvaluatedSocket* FindSocketInList(
    const std::vector<Anim2DEvaluatedSocket>& sockets,
    std::string_view name) noexcept {
    if (name.empty()) return nullptr;
    return FindSocketByHash(sockets, HashName64(name));
}

void UpsertSocket(std::vector<Anim2DEvaluatedSocket>& sockets, const Anim2DEvaluatedSocket& s) {
    for (auto& existing : sockets) {
        if (existing.nameHash64 == s.nameHash64) {
            existing = s;
            return;
        }
    }
    sockets.push_back(s);
}

void BlendPoseInto(
    Anim2DEvaluatedPose& dst,
    const Anim2DEvaluatedPose& src,
    float srcWeight,
    bool swapDiscreteAtHalf,
    bool appendUnmatchedSrc,
    bool mergeMeta) {
    const float w = std::clamp(srcWeight, 0.0f, 1.0f);
    if (w <= 1e-4f) return;
    const float invW = 1.0f - w;

    for (const auto& srcV : src.visuals) {
        bool matched = false;
        for (auto& dstV : dst.visuals) {
            if (dstV.nameHash64 == srcV.nameHash64 && dstV.isEquip == srcV.isEquip) {
                dstV.localX = dstV.localX * invW + srcV.localX * w;
                dstV.localY = dstV.localY * invW + srcV.localY * w;
                dstV.rotationDeg = ShortestAngleLerpDeg(dstV.rotationDeg, srcV.rotationDeg, w);
                dstV.scaleX = dstV.scaleX * invW + srcV.scaleX * w;
                dstV.scaleY = dstV.scaleY * invW + srcV.scaleY * w;
                dstV.tintR = dstV.tintR * invW + srcV.tintR * w;
                dstV.tintG = dstV.tintG * invW + srcV.tintG * w;
                dstV.tintB = dstV.tintB * invW + srcV.tintB * w;
                dstV.opacity = dstV.opacity * invW + srcV.opacity * w;
                dstV.emissiveIntensity = dstV.emissiveIntensity * invW + srcV.emissiveIntensity * w;
                if (swapDiscreteAtHalf && w >= 0.5f) {
                    dstV.slotName = srcV.slotName;
                    dstV.attachMountName = srcV.attachMountName;
                    dstV.baseColorPath = srcV.baseColorPath;
                    dstV.normalMapPath = srcV.normalMapPath;
                    dstV.emissiveMapPath = srcV.emissiveMapPath;
                    dstV.maskMapPath = srcV.maskMapPath;
                    dstV.sliceName = srcV.sliceName;
                    dstV.frameIndex = srcV.frameIndex;
                    dstV.compiledSlotIdx = srcV.compiledSlotIdx;
                    dstV.texturePathHash64 = srcV.texturePathHash64;
                    dstV.normalPathHash64 = srcV.normalPathHash64;
                    dstV.emissivePathHash64 = srcV.emissivePathHash64;
                    dstV.sliceNameHash64 = srcV.sliceNameHash64;
                    dstV.pivotX = srcV.pivotX;
                    dstV.pivotY = srcV.pivotY;
                    dstV.worldWidth = srcV.worldWidth;
                    dstV.worldHeight = srcV.worldHeight;
                    dstV.sortingOrderOffset = srcV.sortingOrderOffset;
                    dstV.blendMode = srcV.blendMode;
                    dstV.packedSpriteMaps = srcV.packedSpriteMaps;
                    dstV.lit2D = srcV.lit2D;
                    dstV.useMaskTint = srcV.useMaskTint;
                    dstV.flipX = srcV.flipX;
                    dstV.flipY = srcV.flipY;
                    dstV.hasDirOverride = srcV.hasDirOverride;
                    dstV.localTimeSec = srcV.localTimeSec;
                }
                matched = true;
                break;
            }
        }
        if (!matched && appendUnmatchedSrc) {
            Anim2DEvaluatedVisual v = srcV;
            v.opacity *= w;
            dst.visuals.push_back(v);
        }
    }

    for (const auto& srcS : src.sockets) {
        bool matched = false;
        for (auto& dstS : dst.sockets) {
            if (dstS.nameHash64 == srcS.nameHash64) {
                dstS.localX = dstS.localX * invW + srcS.localX * w;
                dstS.localY = dstS.localY * invW + srcS.localY * w;
                dstS.rotationDeg = ShortestAngleLerpDeg(dstS.rotationDeg, srcS.rotationDeg, w);
                dstS.scaleX = dstS.scaleX * invW + srcS.scaleX * w;
                dstS.scaleY = dstS.scaleY * invW + srcS.scaleY * w;
                if (swapDiscreteAtHalf && w >= 0.5f) {
                    dstS.sortingOrderOffset = srcS.sortingOrderOffset;
                    dstS.visible = srcS.visible;
                    dstS.flipX = srcS.flipX;
                }
                matched = true;
                break;
            }
        }
        if (!matched && appendUnmatchedSrc) {
            dst.sockets.push_back(srcS);
        }
    }

    if (mergeMeta) {
        for (const auto& a : src.activeAudios) dst.activeAudios.push_back(a);
        for (const auto& win : src.activeWindows) dst.activeWindows.push_back(win);
    }
}

void AddPoseInto(
    Anim2DEvaluatedPose& dst,
    const Anim2DEvaluatedPose& add,
    float weight) {
    const float w = std::clamp(weight, 0.0f, 1.0f);
    if (w <= 1e-4f) return;

    for (const auto& addV : add.visuals) {
        bool matched = false;
        if (!addV.isEquip) {
            for (auto& dstV : dst.visuals) {
                if (dstV.nameHash64 == addV.nameHash64 && !dstV.isEquip) {
                    dstV.localX += addV.localX * w;
                    dstV.localY += addV.localY * w;
                    dstV.rotationDeg += addV.rotationDeg * w;
                    dstV.scaleX *= (1.0f + (addV.scaleX - 1.0f) * w);
                    dstV.scaleY *= (1.0f + (addV.scaleY - 1.0f) * w);
                    dstV.tintR = std::clamp(dstV.tintR * (1.0f + (addV.tintR - 1.0f) * w), 0.0f, 4.0f);
                    dstV.tintG = std::clamp(dstV.tintG * (1.0f + (addV.tintG - 1.0f) * w), 0.0f, 4.0f);
                    dstV.tintB = std::clamp(dstV.tintB * (1.0f + (addV.tintB - 1.0f) * w), 0.0f, 4.0f);
                    dstV.emissiveIntensity = std::max(0.0f, dstV.emissiveIntensity + (addV.emissiveIntensity - 1.0f) * w);
                    matched = true;
                    break;
                }
            }
        }
        if (!matched) {
            Anim2DEvaluatedVisual v = addV;
            v.opacity *= w;
            dst.visuals.push_back(v);
        }
    }

    for (const auto& addS : add.sockets) {
        bool matched = false;
        for (auto& dstS : dst.sockets) {
            if (dstS.nameHash64 == addS.nameHash64) {
                dstS.localX += addS.localX * w;
                dstS.localY += addS.localY * w;
                dstS.rotationDeg += addS.rotationDeg * w;
                dstS.scaleX *= (1.0f + (addS.scaleX - 1.0f) * w);
                dstS.scaleY *= (1.0f + (addS.scaleY - 1.0f) * w);
                matched = true;
                break;
            }
        }
        if (!matched) {
            dst.sockets.push_back(addS);
        }
    }

    for (const auto& a : add.activeAudios) dst.activeAudios.push_back(a);
    for (const auto& win : add.activeWindows) dst.activeWindows.push_back(win);
}

void EvaluateClipIntoPose(
    const Anim2DControllerAsset& asset,
    const Anim2DClipDef& clip,
    std::uint32_t clipIdx,
    float timeSec,
    std::int32_t dir32,
    bool forceMirrorX,
    std::string_view stateName,
    std::string_view activeSkin,
    const std::unordered_map<std::uint64_t, std::string>* slotTexOverrides,
    const std::unordered_map<std::uint64_t, bool>* trackVisibleOverrides,
    const std::unordered_map<std::uint64_t, Anim2DEquipDef>* equipOverrides,
    std::uint32_t filterLayerIdx,
    bool appendMode,
    bool replaceMasked,
    Anim2DEvaluatedPose& outPose) {
    bool finished = false;
    const float t = WrapLoopTime(clip.loopMode, clip.cachedDurationSec, timeSec, finished);
    const std::int32_t normDir32 = ((dir32 % 32) + 32) % 32;
    std::uint32_t dirSlot = 0u;
    bool dirMirror = false;
    Anim2DControllerAsset::MapDir32ToSlot(
        clip.dirMode, normDir32, Anim2DControllerAsset::ExpectedDirSlotCount(clip.dirMode), dirSlot, dirMirror);
    const bool mirrorX = dirMirror ^ forceMirrorX;

    if (!appendMode) {
        outPose.clipIndex = clipIdx;
        outPose.frameIndex = 0u;
        outPose.dirSlotIndex = dirSlot;
        outPose.dir32 = normDir32;
        outPose.mirrorX = mirrorX;
        outPose.clipTimeSec = t;
        outPose.clipDurationSec = clip.cachedDurationSec;
        outPose.currentStateName = stateName.empty() ? std::string_view(clip.name) : stateName;
        outPose.clipName = clip.name;
        outPose.overlayStateName = {};
        outPose.overlayClipName = {};
        outPose.overlayActive = false;
        outPose.visuals.clear();
        outPose.sockets.clear();
        outPose.activeAudios.clear();
        outPose.activeWindows.clear();
    }

    auto trackAllowedHash = [&](std::uint64_t trackHash, std::string_view trackName) noexcept -> bool {
        if (filterLayerIdx == kInvalidIndex) return true;
        if (trackHash != 0u) return asset.LayerAffectsTrackHash(filterLayerIdx, trackHash);
        return asset.LayerAffectsTrack(filterLayerIdx, trackName);
    };

    // 1. Evaluate AnchorPoint mounts -> sockets (two passes so child mounts can attach to parent mounts)
    auto evalAnchorMount = [&](const Anim2DMountDef& m) {
        if (!m.visible || m.kind != Anim2DMountKind::AnchorPoint) return;
        const std::uint64_t mHash = m.nameHash64 ? m.nameHash64 : HashName64(m.name);
        if (!trackAllowedHash(mHash, m.name)) return;
        if (t + 1e-5f < m.startTimeSec) return;
        if (m.endTimeSec >= 0.0f && t > m.endTimeSec + 1e-5f) return;

        const ResolvedMountTransform rm = EvaluateMountLocal(m, clip.dirMode, dirSlot, t);
        const bool effFlip = mirrorX && m.inheritFlipX;

        Anim2DEvaluatedSocket sk{};
        sk.nameHash64 = mHash;
        sk.name = m.name;
        sk.localX = effFlip ? -rm.x : rm.x;
        sk.localY = rm.y;
        sk.rotationDeg = effFlip ? -rm.rotationDeg : rm.rotationDeg;
        sk.scaleX = rm.scaleX;
        sk.scaleY = rm.scaleY;
        sk.sortingOrderOffset = rm.sortingOrderOffset;
        sk.visible = rm.visible;
        sk.flipX = effFlip;
        sk.isKeyDir = rm.isKeyDir;

        if (!m.attachMountName.empty()) {
            const std::uint64_t pHash = m.compiledAttachMountHash64 ? m.compiledAttachMountHash64 : HashName64(m.attachMountName);
            if (const auto* parent = FindSocketByHash(outPose.sockets, pHash)) {
                const float pr = parent->rotationDeg * kDegToRad;
                const float c = std::cos(pr);
                const float s = std::sin(pr);
                const float lx = sk.localX * parent->scaleX;
                const float ly = sk.localY * parent->scaleY;
                sk.localX = parent->localX + (lx * c - ly * s);
                sk.localY = parent->localY + (lx * s + ly * c);
                sk.rotationDeg = parent->rotationDeg + sk.rotationDeg;
                sk.scaleX *= parent->scaleX;
                sk.scaleY *= parent->scaleY;
                sk.sortingOrderOffset += parent->sortingOrderOffset;
                sk.visible = parent->visible && sk.visible;
            }
        }
        UpsertSocket(outPose.sockets, sk);
    };

    for (const auto& m : clip.mounts) {
        if (m.attachMountName.empty()) evalAnchorMount(m);
    }
    for (const auto& m : clip.mounts) {
        if (!m.attachMountName.empty()) evalAnchorMount(m);
    }

    // 2. Evaluate all Visual Tracks equally (ZERO heap allocations!)
    bool capturedPrimaryFrame = false;
    for (const auto& vt : clip.visualTracks) {
        const std::uint64_t vtHash = vt.nameHash64 ? vt.nameHash64 : HashName64(vt.name);
        if (!trackAllowedHash(vtHash, vt.name)) continue;

        bool effVisible = vt.visible;
        if (trackVisibleOverrides) {
            if (const auto it = trackVisibleOverrides->find(vtHash); it != trackVisibleOverrides->end()) {
                effVisible = it->second;
            }
        }
        if (!effVisible) continue;

        std::uint32_t frameIdx = 0u;
        const Anim2DVisualFrameDef* vf = SampleVisualTrackFrame(vt, t, frameIdx);
        if (!vf && vt.slicePattern.empty()) continue;
        if (!appendMode && !capturedPrimaryFrame) {
            outPose.frameIndex = frameIdx;
            capturedPrimaryFrame = true;
        }

        // Resolve slice name via zero-alloc string_view into pre-compiled asset tables
        std::string_view slice = vf ? std::string_view(vf->sliceName) : std::string_view{};
        std::uint64_t sliceHash = vf ? vf->compiledSliceHash64 : 0u;
        if (!vt.slicePattern.empty()) {
            const std::size_t patIdx = static_cast<std::size_t>(frameIdx) * vt.compiledDirSlotCount + dirSlot;
            if (vt.compiledDirSlotCount > 0u && dirSlot < vt.compiledDirSlotCount && patIdx < vt.compiledPatternSlices.size()) {
                slice = vt.compiledPatternSlices[patIdx];
                sliceHash = vt.compiledPatternHashes[patIdx];
            }
        }

        float lx = vf ? vf->x : 0.0f;
        float ly = vf ? vf->y : 0.0f;
        float lrot = vf ? vf->rotationDeg : 0.0f;
        std::int32_t orderOff = vt.sortingOrderOffset;
        bool dirVis = true;
        bool hasDirOv = false;
        bool hasDirOffset = false;
        bool hasDirRot = false;

        // Apply sparse per-direction overrides (dir-wide first, then exact frame)
        for (int pass = 0; pass < 2; ++pass) {
            for (const auto& ov : vt.dirOverrides) {
                if (ov.dirIndex != static_cast<std::int32_t>(dirSlot)) continue;
                const bool match = (pass == 0) ? (ov.frameIndex < 0) : (ov.frameIndex == static_cast<std::int32_t>(frameIdx));
                if (!match) continue;
                hasDirOv = true;
                if (!ov.sliceName.empty()) {
                    slice = ov.sliceName;
                    sliceHash = ov.compiledSliceHash64;
                }
                if (ov.hasOffset) { lx = ov.x; ly = ov.y; hasDirOffset = true; }
                if (ov.hasRot) { lrot = ov.rotationDeg; hasDirRot = true; }
                if (ov.hasOrder) orderOff = ov.sortingOrderOffset;
                if (ov.hasVisible) dirVis = ov.visible;
            }
        }
        if (!dirVis) continue;

        float evX = lx;
        float evY = ly;
        float evRot = lrot;
        float evScaleX = 1.0f;
        float evScaleY = 1.0f;
        std::string_view evSlice = slice;
        std::uint64_t evSliceHash = sliceHash;

        // Deprecated legacy TrackKeyframe fallback (only when an in-memory asset has unmigrated keyframes)
        if (!vt.keyframes.empty()) {
            Anim2DTrackKeyframe kfFallback{};
            kfFallback.x = hasDirOffset ? 0.0f : lx;
            kfFallback.y = hasDirOffset ? 0.0f : ly;
            kfFallback.rotationDeg = hasDirRot ? 0.0f : lrot;
            const Anim2DTrackKeyframe sampled = EvaluateTrackKeyframes(vt.keyframes, t, kfFallback);
            evX = hasDirOffset ? (lx + sampled.x) : sampled.x;
            evY = hasDirOffset ? (ly + sampled.y) : sampled.y;
            evRot = hasDirRot ? (lrot + sampled.rotationDeg) : sampled.rotationDeg;
            evScaleX = sampled.scaleX;
            evScaleY = sampled.scaleY;
            if (!sampled.sliceName.empty()) {
                // Borrow directly from vt.keyframes so string_view stays lifetime-safe
                auto itKf = std::upper_bound(vt.keyframes.begin(), vt.keyframes.end(), t,
                    [](float tv, const Anim2DTrackKeyframe& k) { return tv < k.timeSec; });
                const Anim2DTrackKeyframe& srcKf = (itKf == vt.keyframes.begin()) ? vt.keyframes.front() : *(itKf - 1);
                if (!srcKf.sliceName.empty()) {
                    evSlice = srcKf.sliceName;
                    evSliceHash = HashName64(evSlice);
                }
            }
        }

        float evTintR = vt.tintR;
        float evTintG = vt.tintG;
        float evTintB = vt.tintB;
        float evOpacity = vt.opacity;
        float evEmissive = vt.emissiveIntensity;
        for (const auto& ct : vt.curves) {
            switch (ct.channel) {
            case Anim2DCurveChannel::PosX:
                evX = hasDirOffset ? (lx + EvaluateCurveTrack(ct, t, 0.0f)) : EvaluateCurveTrack(ct, t, evX);
                break;
            case Anim2DCurveChannel::PosY:
                evY = hasDirOffset ? (ly + EvaluateCurveTrack(ct, t, 0.0f)) : EvaluateCurveTrack(ct, t, evY);
                break;
            case Anim2DCurveChannel::RotationDeg:
                evRot = hasDirRot ? (lrot + EvaluateCurveTrack(ct, t, 0.0f)) : EvaluateCurveTrack(ct, t, evRot);
                break;
            case Anim2DCurveChannel::ScaleX:            evScaleX = EvaluateCurveTrack(ct, t, evScaleX); break;
            case Anim2DCurveChannel::ScaleY:            evScaleY = EvaluateCurveTrack(ct, t, evScaleY); break;
            case Anim2DCurveChannel::Opacity:           evOpacity = std::clamp(EvaluateCurveTrack(ct, t, evOpacity), 0.0f, 1.0f); break;
            case Anim2DCurveChannel::TintR:             evTintR = std::clamp(EvaluateCurveTrack(ct, t, evTintR), 0.0f, 4.0f); break;
            case Anim2DCurveChannel::TintG:             evTintG = std::clamp(EvaluateCurveTrack(ct, t, evTintG), 0.0f, 4.0f); break;
            case Anim2DCurveChannel::TintB:             evTintB = std::clamp(EvaluateCurveTrack(ct, t, evTintB), 0.0f, 4.0f); break;
            case Anim2DCurveChannel::EmissiveIntensity: evEmissive = std::max(0.0f, EvaluateCurveTrack(ct, t, evEmissive)); break;
            default: break;
            }
        }

        const bool effMirror = mirrorX && vt.inheritFlipX;
        Anim2DEvaluatedVisual ev{};
        ev.nameHash64 = vtHash;
        ev.name = vt.name;
        ev.attachMountName = vt.attachMountName;
        ev.frameIndex = frameIdx;
        ev.sliceName = evSlice;
        ev.sliceNameHash64 = (evSliceHash != 0u) ? evSliceHash : (evSlice.empty() ? 0u : HashName64(evSlice));
        ev.pivotX = vf ? (effMirror ? (1.0f - vf->pivotX) : vf->pivotX) : 0.5f;
        ev.pivotY = vf ? vf->pivotY : 0.5f;
        ev.worldWidth = vf ? vf->worldWidth : 0.0f;
        ev.worldHeight = vf ? vf->worldHeight : 0.0f;
        ev.scaleX = evScaleX;
        ev.scaleY = evScaleY;
        ev.tintR = evTintR;
        ev.tintG = evTintG;
        ev.tintB = evTintB;
        ev.opacity = evOpacity;
        ev.emissiveIntensity = evEmissive;
        ev.flipX = (vf ? vf->flipX : false) ^ effMirror;
        ev.flipY = vf ? vf->flipY : false;
        ev.sortingOrderOffset = orderOff;
        ev.hasDirOverride = hasDirOv;
        ev.localTimeSec = vf ? std::max(0.0f, t - vf->startTimeSec) : t;

        const std::string_view slotRef = !vt.slotName.empty() ? std::string_view(vt.slotName) : std::string_view(clip.defaultSlot);
        ResolveSlotMaterial(asset, slotRef, activeSkin, slotTexOverrides, ev);
        if (vf && !vf->texturePath.empty()) {
            ev.baseColorPath = vf->texturePath;
            ev.texturePathHash64 = vf->compiledTexHash64 ? vf->compiledTexHash64 : HashName64(ev.baseColorPath);
        }
        if (vt.blendMode != Anim2DBlendMode::Alpha) {
            ev.blendMode = vt.blendMode;
        }

        if (!vt.attachMountName.empty()) {
            const std::uint64_t aHash = vt.compiledAttachMountHash64 ? vt.compiledAttachMountHash64 : HashName64(vt.attachMountName);
            if (const auto* sk = FindSocketByHash(outPose.sockets, aHash)) {
                if (!sk->visible) continue;
                const float ox = effMirror ? -evX : evX;
                const float oy = evY;
                const float pr = sk->rotationDeg * kDegToRad;
                const float c = std::cos(pr);
                const float s = std::sin(pr);
                ev.localX = sk->localX + (ox * c - oy * s) * sk->scaleX;
                ev.localY = sk->localY + (ox * s + oy * c) * sk->scaleY;
                ev.rotationDeg = sk->rotationDeg + (effMirror ? -evRot : evRot);
                ev.scaleX *= sk->scaleX;
                ev.scaleY *= sk->scaleY;
                ev.sortingOrderOffset = sk->sortingOrderOffset + orderOff;
                ev.flipX = (vf ? vf->flipX : false) ^ (sk->flipX && vt.inheritFlipX);
            } else {
                ev.localX = effMirror ? -evX : evX;
                ev.localY = evY;
                ev.rotationDeg = effMirror ? -evRot : evRot;
            }
        } else {
            ev.localX = effMirror ? -evX : evX;
            ev.localY = evY;
            ev.rotationDeg = effMirror ? -evRot : evRot;
        }

        if (replaceMasked) {
            bool replaced = false;
            for (auto& existing : outPose.visuals) {
                if (existing.nameHash64 == ev.nameHash64 && !existing.isEquip) {
                    existing = ev;
                    replaced = true;
                    break;
                }
            }
            if (!replaced) outPose.visuals.push_back(ev);
        } else {
            outPose.visuals.push_back(ev);
        }
    }

    // 3. Evaluate attached equipment (actor default equips + per-instance equip overrides, ZERO alloc!)
    if (!appendMode) {
        auto emitEquip = [&](const Anim2DEquipDef& eq) {
            if (!eq.visible || eq.assetPath.empty() || eq.mountName.empty()) return;
            const std::uint64_t mh = eq.compiledMountHash64 ? eq.compiledMountHash64 : HashName64(eq.mountName);
            const auto* sk = FindSocketByHash(outPose.sockets, mh);
            if (!sk || !sk->visible) return;
            Anim2DEvaluatedVisual ev{};
            ev.name = eq.mountName;
            ev.nameHash64 = mh ^ 0x9E3779B97F4A7C15ULL;
            ev.attachMountName = eq.mountName;
            ev.baseColorPath = eq.assetPath;
            ev.texturePathHash64 = eq.compiledTexHash64 ? eq.compiledTexHash64 : HashName64(eq.assetPath);
            ev.sliceName = eq.sliceName;
            ev.sliceNameHash64 = eq.compiledSliceHash64 ? eq.compiledSliceHash64 : (eq.sliceName.empty() ? 0u : HashName64(eq.sliceName));
            const float ox = sk->flipX ? -eq.offsetX : eq.offsetX;
            const float oy = eq.offsetY;
            const float pr = sk->rotationDeg * kDegToRad;
            const float c = std::cos(pr);
            const float s = std::sin(pr);
            ev.localX = sk->localX + (ox * c - oy * s) * sk->scaleX;
            ev.localY = sk->localY + (ox * s + oy * c) * sk->scaleY;
            ev.rotationDeg = sk->rotationDeg + (sk->flipX ? -eq.rotationDeg : eq.rotationDeg);
            ev.scaleX = sk->scaleX;
            ev.scaleY = sk->scaleY;
            ev.sortingOrderOffset = sk->sortingOrderOffset + eq.sortingOrderOffset;
            ev.flipX = sk->flipX;
            ev.isEquip = true;
            ev.localTimeSec = t;
            outPose.visuals.push_back(ev);
        };

        for (const auto& eq : asset.equips) {
            const std::uint64_t mh = eq.compiledMountHash64 ? eq.compiledMountHash64 : HashName64(eq.mountName);
            if (equipOverrides) {
                if (const auto it = equipOverrides->find(mh); it != equipOverrides->end()) {
                    emitEquip(it->second);
                    continue;
                }
            }
            emitEquip(eq);
        }
        if (equipOverrides) {
            for (const auto& [mh, eq] : *equipOverrides) {
                bool handled = false;
                for (const auto& defEq : asset.equips) {
                    const std::uint64_t dmh = defEq.compiledMountHash64 ? defEq.compiledMountHash64 : HashName64(defEq.mountName);
                    if (dmh == mh) { handled = true; break; }
                }
                if (!handled) emitEquip(eq);
            }
        }
    }

    // 4. Evaluate Active Audios (for editor timeline scrubber)
    for (const auto& a : clip.audios) {
        if (!a.visible) continue;
        const float dur = std::max(0.01f, a.durationSec);
        if (t + 1e-5f < a.timeSec || t > a.timeSec + dur + 1e-5f) continue;
        float aVol = a.volume;
        if (!a.keyframes.empty()) {
            Anim2DTrackKeyframe akf{};
            akf.volume = a.volume;
            akf = EvaluateTrackKeyframes(a.keyframes, t, akf);
            aVol = akf.volume;
        }
        float aPitch = a.pitch;
        for (const auto& ct : a.curves) {
            if (ct.channel == Anim2DCurveChannel::Volume) aVol = EvaluateCurveTrack(ct, t, aVol);
            else if (ct.channel == Anim2DCurveChannel::Pitch) aPitch = EvaluateCurveTrack(ct, t, aPitch);
        }
        Anim2DEvaluatedAudio ea{};
        ea.name = a.name;
        ea.audioPath = a.audioPath;
        ea.startTimeSec = a.timeSec;
        ea.durationSec = dur;
        ea.volume = std::clamp(aVol, 0.0f, 2.0f);
        ea.pitch = std::clamp(aPitch, 0.1f, 4.0f);
        ea.localTimeSec = std::max(0.0f, t - a.timeSec);
        outPose.activeAudios.push_back(ea);
    }

    // 5. Evaluate Active Combat Windows
    for (const auto& w : clip.windows) {
        if (!w.visible) continue;
        if (t + 1e-5f < w.startTimeSec) continue;
        if (w.endTimeSec >= 0.0f && t > w.endTimeSec + 1e-5f) continue;
        Anim2DEvaluatedWindow ew{};
        ew.nameHash64 = w.nameHash64 ? w.nameHash64 : HashName64(w.name);
        ew.name = w.name;
        ew.kind = w.kind;
        ew.tag = w.tag;
        ew.startTimeSec = w.startTimeSec;
        ew.endTimeSec = (w.endTimeSec >= 0.0f) ? w.endTimeSec : clip.cachedDurationSec;
        outPose.activeWindows.push_back(ew);
    }
}

} // namespace

// ============================================================================
// Lifecycle & Lookups
// ============================================================================

Anim2DInstanceHandle Anim2DRuntime::CreateInstance(
    std::shared_ptr<const Anim2DControllerAsset> asset,
    std::string_view initialStateOverride) {
    if (!asset) return {};

    std::uint32_t slotIdx = kInvalidIndex;
    if (!freeList_.empty()) {
        slotIdx = freeList_.back();
        freeList_.pop_back();
    } else {
        slotIdx = static_cast<std::uint32_t>(instances_.size());
        instances_.emplace_back();
    }

    auto& inst = instances_[slotIdx];
    inst.alive = true;
    inst.pendingDestroy = false;
    inst.poseDirty = true;
    inst.asset = std::move(asset);
    inst.dir32 = 8; // East-facing default (slot 0 for FlipX2Way, right-facing for side-scrollers)
    inst.paused = false;
    inst.speed = 1.0f;
    inst.hitstopTicks = 0;
    inst.hasForcedFrame = false;
    inst.forcedClipIdx = kInvalidIndex;
    inst.forcedFrameIdx = 0u;
    inst.activeSkin = inst.asset->defaultSkin;
    inst.slotTexOverrides.clear();
    inst.trackVisibleOverrides.clear();
    inst.equipOverrides.clear();

    const auto& doc = *inst.asset;
    inst.paramValues.resize(doc.params.size());
    inst.triggerPending.assign(doc.params.size(), 0u);
    inst.triggerTimerSec.assign(doc.params.size(), 0.0f);
    for (std::size_t i = 0u; i < doc.params.size(); ++i) {
        inst.paramValues[i] = doc.params[i].defaultValue;
    }

    inst.layers.resize(doc.layers.size());
    for (std::size_t li = 0u; li < doc.layers.size(); ++li) {
        auto& lr = inst.layers[li];
        std::uint32_t entryIdx = doc.layers[li].compiledEntryStateIdx;
        if (!initialStateOverride.empty() && li == 0u) {
            for (std::uint32_t si = 0u; si < static_cast<std::uint32_t>(doc.layers[li].states.size()); ++si) {
                if (doc.layers[li].states[si].name == initialStateOverride) {
                    entryIdx = si;
                    break;
                }
            }
        }
        int hopGuard = 0;
        while (entryIdx < doc.layers[li].states.size() &&
               doc.layers[li].states[entryIdx].kind == Anim2DSmStateKind::SubStateMachine &&
               doc.layers[li].states[entryIdx].compiledSubSmEntryIdx < doc.layers[li].states.size() &&
               hopGuard++ < 8) {
            entryIdx = doc.layers[li].states[entryIdx].compiledSubSmEntryIdx;
        }
        lr.currentStateIdx = entryIdx;
        lr.previousStateIdx = kInvalidIndex;
        lr.activeTransitionIdx = kInvalidIndex;
        lr.directClipIdx = kInvalidIndex;
        lr.lastResolvedClipIdx = kInvalidIndex;
        lr.lastResolvedFlipX = false;
        lr.stateTimeSec = 0.0f;
        lr.totalStateTimeSec = 0.0f;
        lr.previousStateTimeSec = 0.0f;
        lr.transitionElapsedSec = 0.0f;
        lr.transitionDurationSec = 0.0f;
        lr.weight = std::clamp(doc.layers[li].defaultWeight, 0.0f, 1.0f);
        lr.stateFinished = false;
        lr.stateEpoch = 1u;
        lr.entryTriggersEmitted = false;
    }
    inst.idleState = Anim2DIdleState::Active;
    inst.rootMotionDeltaX = 0.0f;
    inst.rootMotionDeltaY = 0.0f;

    if (inst.layers.empty() && !doc.clips.empty()) {
        LayerRuntime lr{};
        lr.directClipIdx = 0u;
        if (!initialStateOverride.empty()) {
            const std::uint32_t ci = doc.FindClipIndex(initialStateOverride);
            if (ci != kInvalidIndex) lr.directClipIdx = ci;
        }
        inst.layers.push_back(lr);
    }

    if (!initialStateOverride.empty() && !inst.layers.empty() &&
        inst.layers[0].currentStateIdx == kInvalidIndex) {
        const std::uint32_t ci = doc.FindClipIndex(initialStateOverride);
        if (ci != kInvalidIndex) inst.layers[0].directClipIdx = ci;
    }

    EvaluateInstancePose(inst);
    return Anim2DInstanceHandle{slotIdx, inst.generation};
}

void Anim2DRuntime::DestroyInstanceDeferred(Anim2DInstanceHandle handle) {
    auto* inst = ResolveMutable(handle);
    if (!inst || inst->pendingDestroy) return;
    inst->pendingDestroy = true;
    pendingDestroyList_.push_back(handle);
}

void Anim2DRuntime::FlushDeferredDestroys() noexcept {
    for (const auto& h : pendingDestroyList_) {
        if (h.index < instances_.size()) {
            auto& inst = instances_[h.index];
            if (inst.generation == h.generation && inst.alive) {
                inst.alive = false;
                inst.pendingDestroy = false;
                inst.asset.reset();
                inst.generation = (inst.generation + 1u == 0u) ? 1u : (inst.generation + 1u);
                freeList_.push_back(h.index);
            }
        }
    }
    pendingDestroyList_.clear();
}

Anim2DRuntime::InstanceSlot* Anim2DRuntime::ResolveMutable(Anim2DInstanceHandle handle) noexcept {
    if (!handle.IsValid() || handle.index >= instances_.size()) return nullptr;
    auto& inst = instances_[handle.index];
    if (!inst.alive || inst.generation != handle.generation) return nullptr;
    return &inst;
}

const Anim2DRuntime::InstanceSlot* Anim2DRuntime::ResolveConst(Anim2DInstanceHandle handle) const noexcept {
    if (!handle.IsValid() || handle.index >= instances_.size()) return nullptr;
    const auto& inst = instances_[handle.index];
    if (!inst.alive || inst.generation != handle.generation) return nullptr;
    return &inst;
}

bool Anim2DRuntime::IsAlive(Anim2DInstanceHandle handle) const noexcept {
    return ResolveConst(handle) != nullptr;
}

Anim2DIdleState Anim2DRuntime::GetIdleState(Anim2DInstanceHandle handle) const noexcept {
    const auto* inst = ResolveConst(handle);
    return inst ? inst->idleState : Anim2DIdleState::Sleeping;
}

bool Anim2DRuntime::IsPoseDirty(Anim2DInstanceHandle handle) const noexcept {
    const auto* inst = ResolveConst(handle);
    return inst ? inst->poseDirty : false;
}

bool Anim2DRuntime::ConsumeRootMotionDelta(Anim2DInstanceHandle handle, float& outDx, float& outDy) noexcept {
    outDx = 0.0f;
    outDy = 0.0f;
    auto* inst = ResolveMutable(handle);
    if (!inst) return false;
    outDx = inst->rootMotionDeltaX;
    outDy = inst->rootMotionDeltaY;
    inst->rootMotionDeltaX = 0.0f;
    inst->rootMotionDeltaY = 0.0f;
    return true;
}

bool Anim2DRuntime::SetLayerWeight(Anim2DInstanceHandle handle, std::uint32_t layerIdx, float weight) {
    auto* inst = ResolveMutable(handle);
    if (!inst || layerIdx >= inst->layers.size()) return false;
    inst->layers[layerIdx].weight = std::clamp(weight, 0.0f, 1.0f);
    inst->poseDirty = true;
    inst->idleState = Anim2DIdleState::Active;
    return true;
}

float Anim2DRuntime::GetLayerWeight(Anim2DInstanceHandle handle, std::uint32_t layerIdx) const noexcept {
    const auto* inst = ResolveConst(handle);
    if (!inst || layerIdx >= inst->layers.size()) return 0.0f;
    return inst->layers[layerIdx].weight;
}

const Anim2DControllerAsset* Anim2DRuntime::GetAsset(Anim2DInstanceHandle handle) const noexcept {
    const auto* inst = ResolveConst(handle);
    return (inst && inst->asset) ? inst->asset.get() : nullptr;
}

const Anim2DEvaluatedPose* Anim2DRuntime::GetEvaluatedPose(Anim2DInstanceHandle handle) const {
    const auto* inst = ResolveConst(handle);
    if (!inst) return nullptr;
    if (inst->poseDirty) {
        EvaluateInstancePose(*inst);
    }
    return &inst->evaluatedPose;
}

bool Anim2DRuntime::FindEvaluatedSocket(
    Anim2DInstanceHandle handle,
    std::string_view socketName,
    Anim2DEvaluatedSocket& outSocket) const {
    const auto* pose = GetEvaluatedPose(handle);
    if (!pose) return false;
    if (const auto* sk = FindSocketInList(pose->sockets, socketName)) {
        outSocket = *sk;
        return true;
    }
    return false;
}

// ============================================================================
// Controls, Overrides & Parameters (Dirty-Flag Deferred Evaluation)
// ============================================================================

bool Anim2DRuntime::SetPaused(Anim2DInstanceHandle handle, bool paused) {
    auto* inst = ResolveMutable(handle);
    if (!inst) return false;
    inst->paused = paused;
    if (!paused) inst->idleState = Anim2DIdleState::Active;
    return true;
}

bool Anim2DRuntime::SetSpeed(Anim2DInstanceHandle handle, float speed) {
    auto* inst = ResolveMutable(handle);
    if (!inst) return false;
    inst->speed = std::max(0.0f, speed);
    inst->idleState = Anim2DIdleState::Active;
    return true;
}

bool Anim2DRuntime::SetHitstopTicks(Anim2DInstanceHandle handle, std::int32_t ticks) {
    auto* inst = ResolveMutable(handle);
    if (!inst) return false;
    inst->hitstopTicks = std::max(0, ticks);
    inst->idleState = Anim2DIdleState::Active;
    return true;
}

std::int32_t Anim2DRuntime::GetHitstopTicks(Anim2DInstanceHandle handle) const noexcept {
    const auto* inst = ResolveConst(handle);
    return inst ? inst->hitstopTicks : 0;
}

bool Anim2DRuntime::SetDirectionIndex(Anim2DInstanceHandle handle, std::int32_t dir32) {
    auto* inst = ResolveMutable(handle);
    if (!inst) return false;
    const std::int32_t norm = ((dir32 % 32) + 32) % 32;
    if (inst->dir32 != norm) {
        inst->dir32 = norm;
        inst->poseDirty = true;
    }
    return true;
}

bool Anim2DRuntime::SetDirectionAngleDeg(Anim2DInstanceHandle handle, float angleDeg) {
    float norm = std::fmod(angleDeg, 360.0f);
    if (norm < 0.0f) norm += 360.0f;
    // 0 deg = North (dir 0), 90 deg = East (dir 8), 180 deg = South (dir 16)
    const std::int32_t d = static_cast<std::int32_t>(std::lround(norm / 11.25f)) % 32;
    return SetDirectionIndex(handle, d);
}

std::int32_t Anim2DRuntime::GetDirectionIndex(Anim2DInstanceHandle handle) const noexcept {
    const auto* inst = ResolveConst(handle);
    return inst ? inst->dir32 : 0;
}

bool Anim2DRuntime::SetSkin(Anim2DInstanceHandle handle, std::string_view skinName) {
    auto* inst = ResolveMutable(handle);
    if (!inst) return false;
    inst->activeSkin = std::string(skinName);
    inst->poseDirty = true;
    return true;
}

bool Anim2DRuntime::SetSlotTexture(Anim2DInstanceHandle handle, std::string_view slotName, std::string_view baseColorPath) {
    auto* inst = ResolveMutable(handle);
    if (!inst || slotName.empty()) return false;
    const std::uint64_t h = HashName64(slotName);
    if (baseColorPath.empty()) inst->slotTexOverrides.erase(h);
    else inst->slotTexOverrides[h] = std::string(baseColorPath);
    inst->poseDirty = true;
    return true;
}

bool Anim2DRuntime::SetTrackVisible(Anim2DInstanceHandle handle, std::string_view trackName, bool visible) {
    auto* inst = ResolveMutable(handle);
    if (!inst || trackName.empty()) return false;
    inst->trackVisibleOverrides[HashName64(trackName)] = visible;
    inst->poseDirty = true;
    return true;
}

bool Anim2DRuntime::SetEquip(
    Anim2DInstanceHandle handle,
    std::string_view mountName,
    std::string_view assetPath,
    std::string_view sliceName) {
    auto* inst = ResolveMutable(handle);
    if (!inst || mountName.empty()) return false;
    Anim2DEquipDef eq{};
    eq.mountName = std::string(mountName);
    eq.assetPath = std::string(assetPath);
    eq.sliceName = std::string(sliceName);
    eq.visible = !assetPath.empty();
    eq.compiledMountHash64 = HashName64(mountName);
    eq.compiledTexHash64 = assetPath.empty() ? 0u : HashName64(assetPath);
    eq.compiledSliceHash64 = sliceName.empty() ? 0u : HashName64(sliceName);
    inst->equipOverrides[eq.compiledMountHash64] = std::move(eq);
    inst->poseDirty = true;
    return true;
}

bool Anim2DRuntime::ClearEquip(Anim2DInstanceHandle handle, std::string_view mountName) {
    auto* inst = ResolveMutable(handle);
    if (!inst || mountName.empty()) return false;
    Anim2DEquipDef hidden{};
    hidden.mountName = std::string(mountName);
    hidden.visible = false;
    hidden.compiledMountHash64 = HashName64(mountName);
    inst->equipOverrides[hidden.compiledMountHash64] = std::move(hidden);
    inst->poseDirty = true;
    return true;
}

bool Anim2DRuntime::SetFloat(Anim2DInstanceHandle handle, std::string_view name, float value) {
    auto* inst = ResolveMutable(handle);
    if (!inst || !inst->asset) return false;
    const std::uint32_t pi = inst->asset->FindParamIndex(name);
    if (pi == kInvalidIndex || pi >= inst->paramValues.size()) return false;
    if (std::fabs(inst->paramValues[pi] - value) > 1e-6f) {
        inst->paramValues[pi] = value;
        inst->poseDirty = true;
        inst->idleState = Anim2DIdleState::Active;
    }
    return true;
}

bool Anim2DRuntime::SetInt(Anim2DInstanceHandle handle, std::string_view name, std::int32_t value) {
    return SetFloat(handle, name, static_cast<float>(value));
}

bool Anim2DRuntime::SetBool(Anim2DInstanceHandle handle, std::string_view name, bool value) {
    return SetFloat(handle, name, value ? 1.0f : 0.0f);
}

bool Anim2DRuntime::FireTrigger(Anim2DInstanceHandle handle, std::string_view name) {
    auto* inst = ResolveMutable(handle);
    if (!inst || !inst->asset) return false;
    const std::uint32_t pi = inst->asset->FindParamIndex(name);
    if (pi == kInvalidIndex || pi >= inst->triggerPending.size()) return false;
    inst->triggerPending[pi] = 1u;
    if (pi < inst->triggerTimerSec.size()) {
        inst->triggerTimerSec[pi] = std::max(0.0f, inst->asset->params[pi].triggerBufferSec);
    }
    inst->idleState = Anim2DIdleState::Active;
    return true;
}

bool Anim2DRuntime::ResetTrigger(Anim2DInstanceHandle handle, std::string_view name) {
    auto* inst = ResolveMutable(handle);
    if (!inst || !inst->asset) return false;
    const std::uint32_t pi = inst->asset->FindParamIndex(name);
    if (pi == kInvalidIndex || pi >= inst->triggerPending.size()) return false;
    inst->triggerPending[pi] = 0u;
    if (pi < inst->triggerTimerSec.size()) {
        inst->triggerTimerSec[pi] = 0.0f;
    }
    return true;
}

float Anim2DRuntime::GetParamValue(Anim2DInstanceHandle handle, std::string_view name, float fallback) const noexcept {
    const auto* inst = ResolveConst(handle);
    if (!inst || !inst->asset) return fallback;
    const std::uint32_t pi = inst->asset->FindParamIndex(name);
    if (pi == kInvalidIndex || pi >= inst->paramValues.size()) return fallback;
    return inst->paramValues[pi];
}

std::uint32_t Anim2DRuntime::GetStateEpoch(Anim2DInstanceHandle handle, std::uint32_t layerIdx) const noexcept {
    const auto* inst = ResolveConst(handle);
    if (!inst || layerIdx >= inst->layers.size()) return 0u;
    return inst->layers[layerIdx].stateEpoch;
}

bool Anim2DRuntime::IsInWindow(Anim2DInstanceHandle handle, Anim2DWindowKind kind, std::string_view tag) const {
    const auto* pose = GetEvaluatedPose(handle);
    if (!pose) return false;
    for (const auto& w : pose->activeWindows) {
        if (w.kind == kind && TagMatchesCsv(w.tag, tag)) return true;
    }
    return false;
}

bool Anim2DRuntime::IsInWindowByName(Anim2DInstanceHandle handle, std::string_view windowName) const {
    const auto* pose = GetEvaluatedPose(handle);
    if (!pose) return false;
    const std::uint64_t h = HashName64(windowName);
    for (const auto& w : pose->activeWindows) {
        if (w.nameHash64 == h) return true;
    }
    return false;
}

bool Anim2DRuntime::PlayState(Anim2DInstanceHandle handle, std::string_view stateOrClipName, float startTimeSec) {
    return PlayLayerState(handle, 0u, stateOrClipName, startTimeSec);
}

bool Anim2DRuntime::PlayLayerState(
    Anim2DInstanceHandle handle,
    std::uint32_t layerIdx,
    std::string_view stateOrClipName,
    float startTimeSec) {
    auto* inst = ResolveMutable(handle);
    if (!inst || !inst->asset) return false;
    const auto& doc = *inst->asset;
    if (layerIdx >= inst->layers.size()) {
        if (layerIdx == 0u) inst->layers.resize(1u);
        else return false;
    }
    auto& lr = inst->layers[layerIdx];
    inst->hasForcedFrame = false;

    if (layerIdx < doc.layers.size()) {
        const auto& layDef = doc.layers[layerIdx];
        for (std::uint32_t si = 0u; si < static_cast<std::uint32_t>(layDef.states.size()); ++si) {
            if (layDef.states[si].name == stateOrClipName) {
                std::uint32_t targetSi = si;
                int hopGuard = 0;
                while (targetSi < layDef.states.size() &&
                       layDef.states[targetSi].kind == Anim2DSmStateKind::SubStateMachine &&
                       layDef.states[targetSi].compiledSubSmEntryIdx < layDef.states.size() &&
                       hopGuard++ < 8) {
                    targetSi = layDef.states[targetSi].compiledSubSmEntryIdx;
                }
                lr.currentStateIdx = targetSi;
                lr.previousStateIdx = kInvalidIndex;
                lr.activeTransitionIdx = kInvalidIndex;
                lr.transitionElapsedSec = 0.0f;
                lr.transitionDurationSec = 0.0f;
                lr.directClipIdx = kInvalidIndex;
                lr.lastResolvedClipIdx = kInvalidIndex;
                lr.stateTimeSec = std::max(0.0f, startTimeSec);
                lr.totalStateTimeSec = lr.stateTimeSec;
                lr.stateFinished = false;
                ++lr.stateEpoch;
                lr.entryTriggersEmitted = false;
                inst->poseDirty = true;
                inst->idleState = Anim2DIdleState::Active;
                return true;
            }
        }
    }

    const std::uint32_t ci = doc.FindClipIndex(stateOrClipName);
    if (ci != kInvalidIndex) {
        lr.currentStateIdx = kInvalidIndex;
        lr.previousStateIdx = kInvalidIndex;
        lr.activeTransitionIdx = kInvalidIndex;
        lr.transitionElapsedSec = 0.0f;
        lr.transitionDurationSec = 0.0f;
        lr.directClipIdx = ci;
        lr.lastResolvedClipIdx = ci;
        lr.stateTimeSec = std::max(0.0f, startTimeSec);
        lr.totalStateTimeSec = lr.stateTimeSec;
        lr.stateFinished = false;
        ++lr.stateEpoch;
        lr.entryTriggersEmitted = false;
        inst->poseDirty = true;
        inst->idleState = Anim2DIdleState::Active;
        return true;
    }
    return false;
}

bool Anim2DRuntime::ForceFrame(Anim2DInstanceHandle handle, std::string_view clipName, std::uint32_t frameIdx) {
    auto* inst = ResolveMutable(handle);
    if (!inst || !inst->asset) return false;
    const std::uint32_t ci = inst->asset->FindClipIndex(clipName);
    if (ci == kInvalidIndex) return false;
    inst->hasForcedFrame = true;
    inst->forcedClipIdx = ci;
    inst->forcedFrameIdx = frameIdx;
    inst->poseDirty = true;
    inst->idleState = Anim2DIdleState::Active;
    return true;
}

std::string_view Anim2DRuntime::GetCurrentStateName(Anim2DInstanceHandle handle) const noexcept {
    const auto* inst = ResolveConst(handle);
    if (!inst || !inst->asset || inst->layers.empty()) return {};
    const auto& lr = inst->layers[0];
    if (!inst->asset->layers.empty() && lr.currentStateIdx < inst->asset->layers[0].states.size()) {
        return inst->asset->layers[0].states[lr.currentStateIdx].name;
    }
    if (lr.directClipIdx < inst->asset->clips.size()) {
        return inst->asset->clips[lr.directClipIdx].name;
    }
    return {};
}

bool Anim2DRuntime::EvaluateClipAt(Anim2DInstanceHandle handle, std::uint32_t clipIdx, float timeSec) {
    auto* inst = ResolveMutable(handle);
    if (!inst || !inst->asset || clipIdx >= inst->asset->clips.size()) return false;
    if (inst->layers.empty()) inst->layers.resize(1u);
    inst->hasForcedFrame = false;
    inst->layers[0].currentStateIdx = kInvalidIndex;
    inst->layers[0].directClipIdx = clipIdx;
    inst->layers[0].stateTimeSec = std::max(0.0f, timeSec);
    inst->layers[0].stateFinished = false;
    inst->poseDirty = true;
    EvaluateInstancePose(*inst);
    return true;
}

bool Anim2DRuntime::SwapAsset(Anim2DInstanceHandle handle, std::shared_ptr<const Anim2DControllerAsset> newAsset) {
    auto* inst = ResolveMutable(handle);
    if (!inst || !newAsset) return false;
    const std::string prevState = std::string(GetCurrentStateName(handle));
    inst->asset = std::move(newAsset);
    const auto& doc = *inst->asset;
    inst->paramValues.assign(doc.params.size(), 0.0f);
    inst->triggerPending.assign(doc.params.size(), 0u);
    inst->triggerTimerSec.assign(doc.params.size(), 0.0f);
    for (std::size_t i = 0u; i < doc.params.size(); ++i) {
        inst->paramValues[i] = doc.params[i].defaultValue;
    }
    inst->layers.resize(doc.layers.size());
    for (std::size_t li = 0u; li < doc.layers.size(); ++li) {
        inst->layers[li].currentStateIdx = doc.layers[li].compiledEntryStateIdx;
        inst->layers[li].directClipIdx = kInvalidIndex;
        inst->layers[li].lastResolvedClipIdx = kInvalidIndex;
        inst->layers[li].stateTimeSec = 0.0f;
        inst->layers[li].totalStateTimeSec = 0.0f;
        inst->layers[li].stateFinished = false;
        ++inst->layers[li].stateEpoch;
        inst->layers[li].entryTriggersEmitted = false;
    }
    if (inst->layers.empty() && !doc.clips.empty()) {
        LayerRuntime lr{};
        lr.directClipIdx = 0u;
        inst->layers.push_back(lr);
    }
    if (!prevState.empty()) {
        (void)PlayState(handle, prevState, 0.0f);
    }
    inst->poseDirty = true;
    inst->idleState = Anim2DIdleState::Active;
    return true;
}

// ============================================================================
// Deterministic Stepping, Event/Audio Emission & Snapshots
// ============================================================================

void Anim2DRuntime::EmitClipTriggersInRange(
    Anim2DInstanceHandle srcHandle,
    const Anim2DClipDef& clip,
    float prevTimeSec,
    float newTimeSec,
    bool wrapped,
    bool allowZeroEdge) {
    auto timeHit = [&](float tEv) -> bool {
        if (wrapped) {
            return (tEv > prevTimeSec + 1e-6f && tEv <= clip.cachedDurationSec + 1e-5f) ||
                   (tEv >= -1e-6f && tEv <= newTimeSec + 1e-5f);
        }
        const bool startEdge = allowZeroEdge && (prevTimeSec <= 1e-6f && tEv <= 1e-6f && newTimeSec > 1e-6f);
        return startEdge || (tEv > prevTimeSec + 1e-6f && tEv <= newTimeSec + 1e-5f);
    };

    for (const auto& ev : clip.events) {
        if (!ev.visible) continue;
        if (timeHit(ev.timeSec)) {
            Anim2DFiredEvent fe{};
            fe.source = srcHandle;
            fe.name = ev.name;
            fe.callMethod = ev.callMethod;
            fe.timeSec = ev.timeSec;
            fe.intArg = ev.intArg;
            fe.floatArg = ev.floatArg;
            fe.stringArg = ev.stringArg;
            fe.spawnAsset = ev.spawnAsset;
            fe.spawnMount = ev.spawnMount;
            firedEvents_.push_back(std::move(fe));
        }
    }

    for (const auto& a : clip.audios) {
        if (!a.visible || a.audioPath.empty()) continue;
        if (timeHit(a.timeSec)) {
            Anim2DFiredAudio fa{};
            fa.source = srcHandle;
            fa.name = a.name;
            fa.audioPath = a.audioPath;
            fa.timeSec = a.timeSec;
            float vol = a.volume;
            float pitch = a.pitch;
            if (!a.keyframes.empty()) {
                Anim2DTrackKeyframe akf{};
                akf.volume = vol;
                akf = EvaluateTrackKeyframes(a.keyframes, a.timeSec, akf);
                vol = akf.volume;
            }
            for (const auto& ct : a.curves) {
                if (ct.channel == Anim2DCurveChannel::Volume) vol = EvaluateCurveTrack(ct, a.timeSec, vol);
                else if (ct.channel == Anim2DCurveChannel::Pitch) pitch = EvaluateCurveTrack(ct, a.timeSec, pitch);
            }
            fa.volume = std::clamp(vol, 0.0f, 2.0f);
            fa.pitch = std::clamp(pitch, 0.1f, 4.0f);
            firedAudios_.push_back(std::move(fa));
        }
    }
}

void Anim2DRuntime::EmitClipZeroTimeTriggers(
    Anim2DInstanceHandle srcHandle,
    const Anim2DClipDef& clip) {
    for (const auto& ev : clip.events) {
        if (!ev.visible) continue;
        if (ev.timeSec <= 1e-6f) {
            Anim2DFiredEvent fe{};
            fe.source = srcHandle;
            fe.name = ev.name;
            fe.callMethod = ev.callMethod;
            fe.timeSec = ev.timeSec;
            fe.intArg = ev.intArg;
            fe.floatArg = ev.floatArg;
            fe.stringArg = ev.stringArg;
            fe.spawnAsset = ev.spawnAsset;
            fe.spawnMount = ev.spawnMount;
            firedEvents_.push_back(std::move(fe));
        }
    }
    for (const auto& a : clip.audios) {
        if (!a.visible || a.audioPath.empty()) continue;
        if (a.timeSec <= 1e-6f) {
            Anim2DFiredAudio fa{};
            fa.source = srcHandle;
            fa.name = a.name;
            fa.audioPath = a.audioPath;
            fa.timeSec = a.timeSec;
            float vol = a.volume;
            float pitch = a.pitch;
            if (!a.keyframes.empty()) {
                Anim2DTrackKeyframe akf{};
                akf.volume = vol;
                akf = EvaluateTrackKeyframes(a.keyframes, a.timeSec, akf);
                vol = akf.volume;
            }
            for (const auto& ct : a.curves) {
                if (ct.channel == Anim2DCurveChannel::Volume) vol = EvaluateCurveTrack(ct, a.timeSec, vol);
                else if (ct.channel == Anim2DCurveChannel::Pitch) pitch = EvaluateCurveTrack(ct, a.timeSec, pitch);
            }
            fa.volume = std::clamp(vol, 0.0f, 2.0f);
            fa.pitch = std::clamp(pitch, 0.1f, 4.0f);
            firedAudios_.push_back(std::move(fa));
        }
    }
}

bool Anim2DRuntime::StepDeterministic(float fixedDtSec) {
    const float dt = std::max(0.0f, fixedDtSec);
    for (std::uint32_t slotIdx = 0u; slotIdx < static_cast<std::uint32_t>(instances_.size()); ++slotIdx) {
        auto& inst = instances_[slotIdx];
        if (!inst.alive || !inst.asset || inst.paused) continue;
        if (inst.idleState == Anim2DIdleState::Sleeping) continue;
        if (inst.hitstopTicks > 0) {
            --inst.hitstopTicks;
            continue;
        }
        const auto& doc = *inst.asset;
        const Anim2DInstanceHandle h{slotIdx, inst.generation};
        const float scaledDt = dt * inst.speed;
        bool anyLayerActiveOrAnimated = false;
        bool anyPoseChanged = false;

        for (std::size_t li = 0u; li < inst.layers.size(); ++li) {
            auto& lr = inst.layers[li];
            if (li < doc.layers.size() && !doc.layers[li].enabled) continue;

            // Advance active crossfade transition timer
            if (lr.transitionDurationSec > 1e-5f) {
                lr.transitionElapsedSec += scaledDt;
                lr.previousStateTimeSec += scaledDt;
                anyPoseChanged = true;
                if (lr.transitionElapsedSec >= lr.transitionDurationSec) {
                    lr.previousStateIdx = kInvalidIndex;
                    lr.activeTransitionIdx = kInvalidIndex;
                    lr.transitionElapsedSec = 0.0f;
                    lr.transitionDurationSec = 0.0f;
                } else {
                    anyLayerActiveOrAnimated = true;
                }
            }

            if (li < doc.layers.size() && lr.currentStateIdx < doc.layers[li].states.size()) {
                const auto& layDef = doc.layers[li];
                const auto& curSt = layDef.states[lr.currentStateIdx];
                std::uint32_t resolvedClipIdx = kInvalidIndex;
                bool resolvedFlipX = false;
                ResolveStateClipAndFlip(doc, inst.paramValues, curSt, resolvedClipIdx, resolvedFlipX);

                // Phase-sync BlendSpace1D/2D when switching dominant clips
                if ((curSt.kind == Anim2DSmStateKind::BlendSpace2D || curSt.kind == Anim2DSmStateKind::BlendSpace1D) &&
                    lr.lastResolvedClipIdx != kInvalidIndex &&
                    resolvedClipIdx != kInvalidIndex &&
                    lr.lastResolvedClipIdx != resolvedClipIdx &&
                    lr.lastResolvedClipIdx < doc.clips.size() &&
                    resolvedClipIdx < doc.clips.size()) {
                    const float oldDur = std::max(doc.clips[lr.lastResolvedClipIdx].cachedDurationSec, 1e-4f);
                    const float newDur = std::max(doc.clips[resolvedClipIdx].cachedDurationSec, 1e-4f);
                    lr.stateTimeSec = std::fmod(lr.stateTimeSec, oldDur) * (newDur / oldDur);
                    anyPoseChanged = true;
                }
                lr.lastResolvedClipIdx = resolvedClipIdx;
                lr.lastResolvedFlipX = resolvedFlipX;

                // Per-state speed multiplier * optional speed parameter
                float stateSpeed = curSt.speedMultiplier;
                if (curSt.compiledSpeedParamIdx < inst.paramValues.size()) {
                    stateSpeed *= inst.paramValues[curSt.compiledSpeedParamIdx];
                }
                const float layerDt = std::max(0.0f, scaledDt * std::max(0.0f, stateSpeed));

                const Anim2DClipDef* curClip = (resolvedClipIdx < doc.clips.size()) ? &doc.clips[resolvedClipIdx] : nullptr;
                const float curDur = curClip ? std::max(curClip->cachedDurationSec, 1e-4f) : 1.0f;
                const float cycleDur = (curClip && curClip->loopMode == Anim2DLoopMode::PingPong) ? (curDur * 2.0f) : curDur;
                const bool wasFinished = lr.stateFinished;
                const bool allowZeroEdge = !lr.entryTriggersEmitted;
                const float prevRawT = lr.stateTimeSec;
                const float nextRawT = prevRawT + layerDt;
                lr.totalStateTimeSec += layerDt;
                const float normBeforeWrap = std::clamp(nextRawT / cycleDur, 0.0f, 1.0f);
                const float totalCyclesAfterStep = (cycleDur > 1e-4f) ? (lr.totalStateTimeSec / cycleDur) : 0.0f;
                const bool crossedCycleEnd = (prevRawT < cycleDur && nextRawT >= cycleDur);

                bool hasTimeDependentExit = false;
                for (const std::uint32_t ti : curSt.compiledOutgoingTransitions) {
                    if (ti < layDef.transitions.size() && layDef.transitions[ti].hasExitTime) {
                        hasTimeDependentExit = true;
                        break;
                    }
                }
                if (curClip && (!curClip->compiledStaticSingleFrame || hasTimeDependentExit)) {
                    anyLayerActiveOrAnimated = true;
                }

                // Root Motion delta extraction (Base layer 0)
                auto accumulateRootMotion = [&](float t0, float t1, bool wrappedCycle) {
                    if (li != 0u || !curClip || !curClip->hasRootMotion || curClip->rootMotionCurves.empty()) return;
                    std::uint32_t ds = 0u;
                    bool dm = false;
                    Anim2DControllerAsset::MapDir32ToSlot(
                        curClip->dirMode, inst.dir32, Anim2DControllerAsset::ExpectedDirSlotCount(curClip->dirMode), ds, dm);
                    const bool mirror = dm ^ resolvedFlipX;
                    const float signX = mirror ? -1.0f : 1.0f;
                    float dx = 0.0f, dy = 0.0f;
                    if (wrappedCycle) {
                        const float x0 = SampleClipRootMotionChannel(*curClip, Anim2DCurveChannel::RootX, t0);
                        const float xEnd = SampleClipRootMotionChannel(*curClip, Anim2DCurveChannel::RootX, curDur);
                        const float xStart = SampleClipRootMotionChannel(*curClip, Anim2DCurveChannel::RootX, 0.0f);
                        const float x1 = SampleClipRootMotionChannel(*curClip, Anim2DCurveChannel::RootX, t1);
                        dx = (xEnd - x0) + (x1 - xStart);
                        const float y0 = SampleClipRootMotionChannel(*curClip, Anim2DCurveChannel::RootY, t0);
                        const float yEnd = SampleClipRootMotionChannel(*curClip, Anim2DCurveChannel::RootY, curDur);
                        const float yStart = SampleClipRootMotionChannel(*curClip, Anim2DCurveChannel::RootY, 0.0f);
                        const float y1 = SampleClipRootMotionChannel(*curClip, Anim2DCurveChannel::RootY, t1);
                        dy = (yEnd - y0) + (y1 - yStart);
                    } else {
                        dx = SampleClipRootMotionChannel(*curClip, Anim2DCurveChannel::RootX, t1) -
                             SampleClipRootMotionChannel(*curClip, Anim2DCurveChannel::RootX, t0);
                        dy = SampleClipRootMotionChannel(*curClip, Anim2DCurveChannel::RootY, t1) -
                             SampleClipRootMotionChannel(*curClip, Anim2DCurveChannel::RootY, t0);
                    }
                    inst.rootMotionDeltaX += dx * signX;
                    inst.rootMotionDeltaY += dy;
                };

                float activeSampleTime = lr.stateTimeSec;
                if (curClip) {
                    if (curClip->loopMode == Anim2DLoopMode::OneShot) {
                        lr.stateTimeSec = std::min(nextRawT, curDur);
                        activeSampleTime = lr.stateTimeSec;
                        if (nextRawT >= curDur) lr.stateFinished = true;
                        if (!wasFinished) {
                            if (layerDt > 0.0f) anyPoseChanged = true;
                            accumulateRootMotion(std::clamp(prevRawT, 0.0f, curDur), lr.stateTimeSec, false);
                            EmitClipTriggersInRange(h, *curClip, std::clamp(prevRawT, 0.0f, curDur), lr.stateTimeSec, false, allowZeroEdge);
                            lr.entryTriggersEmitted = true;
                        }
                    } else if (curClip->loopMode == Anim2DLoopMode::PingPong) {
                        const float span2 = curDur * 2.0f;
                        const float prevFolded = WrapLoopTime(Anim2DLoopMode::PingPong, curDur, prevRawT, lr.stateFinished);
                        lr.stateTimeSec = std::fmod(nextRawT, span2);
                        const float nextFolded = WrapLoopTime(Anim2DLoopMode::PingPong, curDur, lr.stateTimeSec, lr.stateFinished);
                        activeSampleTime = nextFolded;
                        if (layerDt > 0.0f && !curClip->compiledStaticSingleFrame) anyPoseChanged = true;
                        accumulateRootMotion(prevFolded, nextFolded, false);
                        if (crossedCycleEnd) ++lr.stateEpoch;
                        if (nextFolded >= prevFolded) {
                            EmitClipTriggersInRange(h, *curClip, prevFolded, nextFolded, false, allowZeroEdge);
                        } else {
                            EmitClipTriggersInRange(h, *curClip, nextFolded, prevFolded, false, false);
                        }
                        lr.entryTriggersEmitted = true;
                    } else {
                        const float prevMod = std::fmod(prevRawT, curDur);
                        const float nextMod = std::fmod(nextRawT, curDur);
                        const bool wrapped = crossedCycleEnd || (nextMod < prevMod);
                        lr.stateTimeSec = nextMod;
                        activeSampleTime = nextMod;
                        if (layerDt > 0.0f && !curClip->compiledStaticSingleFrame) anyPoseChanged = true;
                        accumulateRootMotion(prevMod, nextMod, wrapped);
                        if (wrapped) ++lr.stateEpoch;
                        EmitClipTriggersInRange(h, *curClip, prevMod, nextMod, wrapped, allowZeroEdge);
                        lr.entryTriggersEmitted = true;
                    }
                } else {
                    lr.stateTimeSec = nextRawT;
                }

                // Transition evaluation with unified priority, multi-loop ExitTime, crossfade, interruptSource, window(...) & SubSM!
                auto executeTransition = [&](std::uint32_t ti, const Anim2DSmTransitionDef& tr, std::uint32_t destStateIdx) {
                    for (const auto& c : tr.conditions) {
                        if (c.op == Anim2DCondOp::TriggerFired && c.compiledParamIdx < inst.triggerPending.size()) {
                            inst.triggerPending[c.compiledParamIdx] = 0u;
                            if (c.compiledParamIdx < inst.triggerTimerSec.size()) {
                                inst.triggerTimerSec[c.compiledParamIdx] = 0.0f;
                            }
                        }
                    }
                    int hopGuard = 0;
                    while (destStateIdx < layDef.states.size() &&
                           layDef.states[destStateIdx].kind == Anim2DSmStateKind::SubStateMachine &&
                           layDef.states[destStateIdx].compiledSubSmEntryIdx < layDef.states.size() &&
                           hopGuard++ < 8) {
                        destStateIdx = layDef.states[destStateIdx].compiledSubSmEntryIdx;
                    }
                    if (tr.durationSec > 1e-4f) {
                        lr.previousStateIdx = lr.currentStateIdx;
                        lr.previousStateTimeSec = lr.stateTimeSec;
                        lr.activeTransitionIdx = ti;
                        lr.transitionElapsedSec = 0.0f;
                        lr.transitionDurationSec = tr.durationSec;
                    } else {
                        lr.previousStateIdx = kInvalidIndex;
                        lr.activeTransitionIdx = kInvalidIndex;
                        lr.transitionElapsedSec = 0.0f;
                        lr.transitionDurationSec = 0.0f;
                    }
                    lr.currentStateIdx = destStateIdx;
                    lr.lastResolvedClipIdx = kInvalidIndex;
                    lr.stateTimeSec = 0.0f;
                    lr.totalStateTimeSec = 0.0f;
                    lr.stateFinished = false;
                    ++lr.stateEpoch;
                    std::uint32_t newClipIdx = kInvalidIndex;
                    bool newFlipX = false;
                    ResolveStateClipAndFlip(doc, inst.paramValues, layDef.states[lr.currentStateIdx], newClipIdx, newFlipX);
                    if (newClipIdx < doc.clips.size()) {
                        EmitClipZeroTimeTriggers(h, doc.clips[newClipIdx]);
                    }
                    lr.entryTriggersEmitted = true;
                    anyLayerActiveOrAnimated = true;
                    anyPoseChanged = true;
                };

                auto trySingleTransition = [&](std::uint32_t ti) -> bool {
                    if (ti >= layDef.transitions.size()) return false;
                    const auto& tr = layDef.transitions[ti];
                    if (tr.hasExitTime) {
                        const bool exitReached = (tr.exitTimeNormalized > 1.0001f)
                            ? ((totalCyclesAfterStep >= tr.exitTimeNormalized - 1e-4f) || lr.stateFinished)
                            : ((normBeforeWrap >= tr.exitTimeNormalized - 1e-4f) || crossedCycleEnd || lr.stateFinished);
                        if (!exitReached) return false;
                    }
                    for (const auto& c : tr.conditions) {
                        if (!EvaluateCondition(c, inst.paramValues, inst.triggerPending, curClip, activeSampleTime)) {
                            return false;
                        }
                    }

                    if (tr.compiledToSubSmExit && curSt.compiledParentSubSmIdx < layDef.states.size()) {
                        const auto& parentSub = layDef.states[curSt.compiledParentSubSmIdx];
                        for (const std::uint32_t pti : parentSub.compiledOutgoingTransitions) {
                            if (pti >= layDef.transitions.size()) continue;
                            const auto& ptr = layDef.transitions[pti];
                            if (ptr.compiledToStateIdx >= layDef.states.size()) continue;
                            bool pOk = true;
                            for (const auto& pc : ptr.conditions) {
                                if (!EvaluateCondition(pc, inst.paramValues, inst.triggerPending, curClip, activeSampleTime)) {
                                    pOk = false;
                                    break;
                                }
                            }
                            if (pOk) {
                                executeTransition(pti, ptr, ptr.compiledToStateIdx);
                                return true;
                            }
                        }
                        return false;
                    }

                    if (tr.compiledToStateIdx == kInvalidIndex || tr.compiledToStateIdx >= layDef.states.size()) return false;
                    if ((tr.fromState == "*" || tr.fromState == "AnyState") && tr.compiledToStateIdx == lr.currentStateIdx) return false;
                    executeTransition(ti, tr, tr.compiledToStateIdx);
                    return true;
                };

                auto tryCheckTransitionList = [&](const std::vector<std::uint32_t>& trIndices) -> bool {
                    for (const std::uint32_t ti : trIndices) {
                        if (trySingleTransition(ti)) return true;
                    }
                    return false;
                };

                // Priority-unified merge check across outgoing + AnyState (ties prefer outgoing)
                auto tryCheckMergedTransitions = [&](
                    const std::vector<std::uint32_t>& outgoing,
                    const std::vector<std::uint32_t>& anyState) -> bool {
                    std::size_t io = 0u;
                    std::size_t ia = 0u;
                    while (io < outgoing.size() || ia < anyState.size()) {
                        bool pickOut = false;
                        if (io < outgoing.size() && ia < anyState.size()) {
                            const std::int32_t po = (outgoing[io] < layDef.transitions.size()) ? layDef.transitions[outgoing[io]].priority : -1000000;
                            const std::int32_t pa = (anyState[ia] < layDef.transitions.size()) ? layDef.transitions[anyState[ia]].priority : -1000000;
                            pickOut = (po >= pa);
                        } else {
                            pickOut = (io < outgoing.size());
                        }
                        const std::uint32_t ti = pickOut ? outgoing[io++] : anyState[ia++];
                        if (trySingleTransition(ti)) return true;
                    }
                    return false;
                };

                const bool inTransition = (lr.transitionDurationSec > 1e-5f);
                Anim2DInterruptSource activeInterrupt = Anim2DInterruptSource::Both;
                if (inTransition && lr.activeTransitionIdx < layDef.transitions.size()) {
                    const auto& actTr = layDef.transitions[lr.activeTransitionIdx];
                    activeInterrupt = actTr.canInterrupt ? actTr.interruptSource : Anim2DInterruptSource::None;
                }
                bool transitioned = false;
                if (!inTransition) {
                    transitioned = tryCheckMergedTransitions(curSt.compiledOutgoingTransitions, layDef.compiledAnyStateTransitions);
                } else {
                    if ((activeInterrupt == Anim2DInterruptSource::Source || activeInterrupt == Anim2DInterruptSource::Both) &&
                        lr.previousStateIdx < layDef.states.size()) {
                        transitioned = tryCheckTransitionList(layDef.states[lr.previousStateIdx].compiledOutgoingTransitions);
                    }
                    if (!transitioned && (activeInterrupt == Anim2DInterruptSource::Destination || activeInterrupt == Anim2DInterruptSource::Both)) {
                        transitioned = tryCheckMergedTransitions(curSt.compiledOutgoingTransitions, layDef.compiledAnyStateTransitions);
                    }
                }
                (void)transitioned;
            } else if (lr.directClipIdx < doc.clips.size()) {
                const auto& clip = doc.clips[lr.directClipIdx];
                const float dur = std::max(clip.cachedDurationSec, 1e-4f);
                const bool wasFinished = lr.stateFinished;
                const float prevRawT = lr.stateTimeSec;
                const float nextRawT = prevRawT + scaledDt;
                lr.totalStateTimeSec += scaledDt;
                if (!clip.compiledStaticSingleFrame) anyLayerActiveOrAnimated = true;
                if (clip.loopMode == Anim2DLoopMode::OneShot) {
                    lr.stateTimeSec = std::min(nextRawT, dur);
                    if (nextRawT >= dur) lr.stateFinished = true;
                    if (!wasFinished) {
                        if (scaledDt > 0.0f) anyPoseChanged = true;
                        EmitClipTriggersInRange(h, clip, std::clamp(prevRawT, 0.0f, dur), lr.stateTimeSec, false);
                    }
                } else if (clip.loopMode == Anim2DLoopMode::PingPong) {
                    const float span2 = dur * 2.0f;
                    bool dummy = false;
                    const float prevFolded = WrapLoopTime(Anim2DLoopMode::PingPong, dur, prevRawT, dummy);
                    lr.stateTimeSec = std::fmod(nextRawT, span2);
                    const float nextFolded = WrapLoopTime(Anim2DLoopMode::PingPong, dur, lr.stateTimeSec, dummy);
                    if (scaledDt > 0.0f && !clip.compiledStaticSingleFrame) anyPoseChanged = true;
                    if (nextFolded >= prevFolded) EmitClipTriggersInRange(h, clip, prevFolded, nextFolded, false);
                    else EmitClipTriggersInRange(h, clip, nextFolded, prevFolded, false);
                } else {
                    const float prevMod = std::fmod(prevRawT, dur);
                    const float nextMod = std::fmod(nextRawT, dur);
                    const bool wrapped = (prevRawT < dur && nextRawT >= dur) || (nextMod < prevMod);
                    lr.stateTimeSec = nextMod;
                    if (scaledDt > 0.0f && !clip.compiledStaticSingleFrame) anyPoseChanged = true;
                    EmitClipTriggersInRange(h, clip, prevMod, nextMod, wrapped);
                }
            }
        }

        // Decay unconsumed buffered Triggers instead of blindly wiping them every tick
        bool anyTriggerArmed = false;
        for (std::size_t pi = 0u; pi < inst.triggerPending.size(); ++pi) {
            if (inst.triggerPending[pi] == 0u) continue;
            if (pi < inst.triggerTimerSec.size()) {
                inst.triggerTimerSec[pi] -= dt;
                if (inst.triggerTimerSec[pi] <= 1e-5f) {
                    inst.triggerPending[pi] = 0u;
                    inst.triggerTimerSec[pi] = 0.0f;
                } else {
                    anyTriggerArmed = true;
                }
            } else {
                inst.triggerPending[pi] = 0u;
            }
        }
        if (anyPoseChanged) {
            inst.poseDirty = true;
        }
        if (!anyLayerActiveOrAnimated && !anyTriggerArmed && inst.layers.size() <= 1u) {
            inst.idleState = Anim2DIdleState::Sleeping;
        }
    }
    return true;
}

Anim2DRuntimeSnapshot Anim2DRuntime::CaptureSnapshot() const {
    Anim2DRuntimeSnapshot snap{};
    for (std::uint32_t i = 0u; i < static_cast<std::uint32_t>(instances_.size()); ++i) {
        const auto& inst = instances_[i];
        if (!inst.alive) continue;
        Anim2DInstanceSnapshot is{};
        is.handle = Anim2DInstanceHandle{i, inst.generation};
        is.dir32 = inst.dir32;
        is.paused = inst.paused;
        is.speed = inst.speed;
        is.hitstopTicks = inst.hitstopTicks;
        is.idleState = inst.idleState;
        is.rootMotionDeltaX = inst.rootMotionDeltaX;
        is.rootMotionDeltaY = inst.rootMotionDeltaY;
        is.hasForcedFrame = inst.hasForcedFrame;
        is.forcedClipIdx = inst.forcedClipIdx;
        is.forcedFrameIdx = inst.forcedFrameIdx;
        is.activeSkin = inst.activeSkin;
        is.paramValues = inst.paramValues;
        is.triggerPending = inst.triggerPending;
        is.triggerTimerSec = inst.triggerTimerSec;
        is.layers.reserve(inst.layers.size());
        for (const auto& lr : inst.layers) {
            is.layers.push_back({
                lr.currentStateIdx, lr.previousStateIdx, lr.activeTransitionIdx,
                lr.directClipIdx, lr.lastResolvedClipIdx,
                lr.lastResolvedFlipX, lr.stateTimeSec, lr.totalStateTimeSec, lr.previousStateTimeSec,
                lr.transitionElapsedSec, lr.transitionDurationSec, lr.weight,
                lr.stateFinished, lr.stateEpoch, lr.entryTriggersEmitted
            });
        }
        snap.instances.push_back(std::move(is));
    }
    return snap;
}

bool Anim2DRuntime::RestoreSnapshot(const Anim2DRuntimeSnapshot& snap) {
    for (const auto& is : snap.instances) {
        auto* inst = ResolveMutable(is.handle);
        if (!inst) continue;
        inst->dir32 = is.dir32;
        inst->paused = is.paused;
        inst->speed = is.speed;
        inst->hitstopTicks = is.hitstopTicks;
        inst->idleState = is.idleState;
        inst->rootMotionDeltaX = is.rootMotionDeltaX;
        inst->rootMotionDeltaY = is.rootMotionDeltaY;
        inst->hasForcedFrame = is.hasForcedFrame;
        inst->forcedClipIdx = is.forcedClipIdx;
        inst->forcedFrameIdx = is.forcedFrameIdx;
        inst->activeSkin = is.activeSkin;
        inst->paramValues = is.paramValues;
        inst->triggerPending = is.triggerPending;
        inst->triggerTimerSec = is.triggerTimerSec;
        inst->layers.resize(is.layers.size());
        for (std::size_t li = 0u; li < is.layers.size(); ++li) {
            inst->layers[li].currentStateIdx = is.layers[li].currentStateIdx;
            inst->layers[li].previousStateIdx = is.layers[li].previousStateIdx;
            inst->layers[li].activeTransitionIdx = is.layers[li].activeTransitionIdx;
            inst->layers[li].directClipIdx = is.layers[li].directClipIdx;
            inst->layers[li].lastResolvedClipIdx = is.layers[li].lastResolvedClipIdx;
            inst->layers[li].lastResolvedFlipX = is.layers[li].lastResolvedFlipX;
            inst->layers[li].stateTimeSec = is.layers[li].stateTimeSec;
            inst->layers[li].totalStateTimeSec = is.layers[li].totalStateTimeSec;
            inst->layers[li].previousStateTimeSec = is.layers[li].previousStateTimeSec;
            inst->layers[li].transitionElapsedSec = is.layers[li].transitionElapsedSec;
            inst->layers[li].transitionDurationSec = is.layers[li].transitionDurationSec;
            inst->layers[li].weight = is.layers[li].weight;
            inst->layers[li].stateFinished = is.layers[li].stateFinished;
            inst->layers[li].stateEpoch = is.layers[li].stateEpoch;
            inst->layers[li].entryTriggersEmitted = is.layers[li].entryTriggersEmitted;
        }
        inst->poseDirty = true;
    }
    return true;
}

// ============================================================================
// Pose Evaluation & Collider Collection
// ============================================================================

bool Anim2DRuntime::EvaluateClipPose(
    const Anim2DControllerAsset& asset,
    std::uint32_t clipIdx,
    float timeSec,
    std::int32_t dir32,
    std::string_view stateName,
    Anim2DEvaluatedPose& outPose,
    std::string_view activeSkin,
    const std::unordered_map<std::uint64_t, std::string>* slotTexOverrides,
    const std::unordered_map<std::uint64_t, bool>* trackVisibleOverrides,
    const std::unordered_map<std::uint64_t, Anim2DEquipDef>* equipOverrides) {
    if (clipIdx >= asset.clips.size()) return false;
    EvaluateClipIntoPose(
        asset, asset.clips[clipIdx], clipIdx, timeSec, dir32, false, stateName,
        activeSkin, slotTexOverrides, trackVisibleOverrides, equipOverrides,
        kInvalidIndex, false, false, outPose);
    std::stable_sort(outPose.visuals.begin(), outPose.visuals.end(),
        [](const Anim2DEvaluatedVisual& a, const Anim2DEvaluatedVisual& b) {
            return a.sortingOrderOffset < b.sortingOrderOffset;
        });
    return true;
}

void Anim2DRuntime::EvaluateInstancePose(const InstanceSlot& inst) {
    inst.poseDirty = false;
    ++inst.poseVersion;
    if (!inst.asset) return;
    const auto& doc = *inst.asset;

    if (inst.hasForcedFrame && inst.forcedClipIdx < doc.clips.size()) {
        const auto& clip = doc.clips[inst.forcedClipIdx];
        float sampleTimeSec = 0.0f;
        if (!clip.visualTracks.empty() && !clip.visualTracks[0].frames.empty()) {
            const auto& frames = clip.visualTracks[0].frames;
            const std::uint32_t fi = std::min<std::uint32_t>(inst.forcedFrameIdx, static_cast<std::uint32_t>(frames.size() - 1u));
            sampleTimeSec = frames[fi].startTimeSec + 0.5f * std::max(1e-4f, frames[fi].durationSec);
        } else {
            sampleTimeSec = static_cast<float>(inst.forcedFrameIdx) / std::max(0.1f, clip.fps) + 1e-4f;
        }
        (void)EvaluateClipPose(
            doc, inst.forcedClipIdx, sampleTimeSec, inst.dir32, clip.name, inst.evaluatedPose,
            inst.activeSkin, &inst.slotTexOverrides, &inst.trackVisibleOverrides, &inst.equipOverrides);
        return;
    }

    // Evaluates a single state (supporting Clip and weighted BlendSpace1D/2D blending) into outPose
    auto evaluateStatePose = [&](
        const Anim2DSmStateDef& st,
        float stateTimeSec,
        std::uint32_t filterLayerIdx,
        bool extraMirrorX,
        Anim2DEvaluatedPose& outPose) -> bool {
        BlendSpaceSample samples[3]{};
        const std::uint32_t count = ResolveBlendSpaceSamples(doc, inst.paramValues, st, samples);
        if (count == 0u || samples[0].clipIdx >= doc.clips.size()) return false;

        const auto& primaryClip = doc.clips[samples[0].clipIdx];
        EvaluateClipIntoPose(
            doc, primaryClip, samples[0].clipIdx, stateTimeSec, inst.dir32,
            samples[0].flipX ^ extraMirrorX, st.name,
            inst.activeSkin, &inst.slotTexOverrides, &inst.trackVisibleOverrides, &inst.equipOverrides,
            filterLayerIdx, false, false, outPose);

        if (count > 1u) {
            const float primaryDur = std::max(primaryClip.cachedDurationSec, 1e-4f);
            bool dummyFin = false;
            const float primaryWrapped = WrapLoopTime(primaryClip.loopMode, primaryDur, stateTimeSec, dummyFin);
            const float normPhase = std::clamp(primaryWrapped / primaryDur, 0.0f, 1.0f);
            float accumWeight = samples[0].weight;
            for (std::uint32_t si = 1u; si < count; ++si) {
                if (samples[si].weight <= 0.01f || samples[si].clipIdx >= doc.clips.size()) continue;
                const auto& secClip = doc.clips[samples[si].clipIdx];
                const float secTime = normPhase * std::max(secClip.cachedDurationSec, 1e-4f);
                EvaluateClipIntoPose(
                    doc, secClip, samples[si].clipIdx, secTime, inst.dir32,
                    samples[si].flipX ^ extraMirrorX, st.name,
                    inst.activeSkin, &inst.slotTexOverrides, &inst.trackVisibleOverrides, &inst.equipOverrides,
                    filterLayerIdx, false, false, inst.scratchBsPose);
                const float nextAccum = accumWeight + samples[si].weight;
                const float blendRatio = (nextAccum > 1e-5f) ? (samples[si].weight / nextAccum) : 0.0f;
                BlendPoseInto(outPose, inst.scratchBsPose, blendRatio, false, false, false);
                accumWeight = nextAccum;
            }
        }
        return true;
    };

    // Evaluates any layer (including weighted BlendSpace + Crossfade transition) into outPose
    auto evaluateLayerPose = [&](
        std::size_t li,
        std::uint32_t filterLayerIdx,
        bool extraMirrorX,
        Anim2DEvaluatedPose& outPose,
        std::string_view& outStateName,
        std::string_view& outClipName) -> bool {
        outStateName = {};
        outClipName = {};
        if (li >= inst.layers.size()) return false;
        const auto& lr = inst.layers[li];

        bool ok = false;
        if (li < doc.layers.size() && lr.currentStateIdx < doc.layers[li].states.size()) {
            const auto& st = doc.layers[li].states[lr.currentStateIdx];
            outStateName = st.name;
            ok = evaluateStatePose(st, lr.stateTimeSec, filterLayerIdx, extraMirrorX, outPose);
            if (ok) outClipName = outPose.clipName;

            // Crossfade blending for ANY layer with active transition
            if (ok && lr.transitionDurationSec > 1e-5f && lr.previousStateIdx < doc.layers[li].states.size()) {
                const float alpha = std::clamp(lr.transitionElapsedSec / lr.transitionDurationSec, 0.0f, 1.0f);
                const float prevWeight = 1.0f - alpha;
                if (prevWeight > 1e-3f) {
                    const auto& prevSt = doc.layers[li].states[lr.previousStateIdx];
                    if (evaluateStatePose(prevSt, lr.previousStateTimeSec, filterLayerIdx, extraMirrorX, inst.scratchBlendPose)) {
                        BlendPoseInto(outPose, inst.scratchBlendPose, prevWeight, false, false, false);
                    }
                }
            }
        } else if (lr.directClipIdx < doc.clips.size()) {
            const auto& clip = doc.clips[lr.directClipIdx];
            outStateName = clip.name;
            outClipName = clip.name;
            EvaluateClipIntoPose(
                doc, clip, lr.directClipIdx, lr.stateTimeSec, inst.dir32, extraMirrorX, clip.name,
                inst.activeSkin, &inst.slotTexOverrides, &inst.trackVisibleOverrides, &inst.equipOverrides,
                filterLayerIdx, false, false, outPose);
            ok = true;
        }
        return ok;
    };

    // 1. Evaluate Base Layer (layer 0)
    bool hasBasePose = false;
    if (doc.layers.empty() || doc.layers[0].enabled) {
        std::string_view baseSt, baseClip;
        hasBasePose = evaluateLayerPose(0u, kInvalidIndex, false, inst.evaluatedPose, baseSt, baseClip);
    }
    if (!hasBasePose && !doc.clips.empty()) {
        EvaluateClipIntoPose(
            doc, doc.clips[0], 0u, 0.0f, inst.dir32, false, doc.clips[0].name,
            inst.activeSkin, &inst.slotTexOverrides, &inst.trackVisibleOverrides, &inst.equipOverrides,
            kInvalidIndex, false, false, inst.evaluatedPose);
        hasBasePose = true;
    }
    if (!hasBasePose) {
        inst.evaluatedPose.clipIndex = kInvalidIndex;
        inst.evaluatedPose.visuals.clear();
        inst.evaluatedPose.sockets.clear();
        inst.evaluatedPose.activeAudios.clear();
        inst.evaluatedPose.activeWindows.clear();
    }
    inst.evaluatedPose.rootMotionDeltaX = inst.rootMotionDeltaX;
    inst.evaluatedPose.rootMotionDeltaY = inst.rootMotionDeltaY;

    // 2. Compose Overlay Layers (li = 1 .. N-1) with true continuous weight, trackMask, Additive delta & Crossfade!
    for (std::size_t li = 1u; li < inst.layers.size() && li < doc.layers.size(); ++li) {
        const auto& layDef = doc.layers[li];
        const float effWeight = std::clamp(inst.layers[li].weight, 0.0f, 1.0f);
        if (!layDef.enabled || effWeight <= 1e-3f) continue;

        const bool hasTrackMask = !layDef.compiledTrackMaskHashes.empty();
        const std::uint32_t filterIdx = hasTrackMask ? static_cast<std::uint32_t>(li) : kInvalidIndex;

        // Check if an Additive Single-direction overlay should inherit base layer mirrorX
        bool inheritBaseMirror = false;
        if (layDef.blendMode == Anim2DLayerBlendMode::Additive && inst.evaluatedPose.mirrorX) {
            std::uint32_t ovCi = kInvalidIndex;
            bool ovFl = false;
            if (inst.layers[li].currentStateIdx < layDef.states.size()) {
                ResolveStateClipAndFlip(doc, inst.paramValues, layDef.states[inst.layers[li].currentStateIdx], ovCi, ovFl);
            } else {
                ovCi = inst.layers[li].directClipIdx;
            }
            if (ovCi < doc.clips.size() && doc.clips[ovCi].dirMode == Anim2DDirectionMode::Single) {
                inheritBaseMirror = true;
            }
        }

        std::string_view ovStateName;
        std::string_view ovClipName;
        if (!evaluateLayerPose(li, filterIdx, inheritBaseMirror, inst.scratchLayerPose, ovStateName, ovClipName)) {
            continue;
        }

        if (layDef.blendMode == Anim2DLayerBlendMode::Additive) {
            AddPoseInto(inst.evaluatedPose, inst.scratchLayerPose, effWeight);
        } else {
            // Override mode: true fractional weight interpolation or full unmasked override
            if (!hasTrackMask && effWeight >= 0.999f) {
                inst.evaluatedPose.visuals = inst.scratchLayerPose.visuals;
                inst.evaluatedPose.sockets = inst.scratchLayerPose.sockets;
                inst.evaluatedPose.activeAudios = inst.scratchLayerPose.activeAudios;
                inst.evaluatedPose.activeWindows = inst.scratchLayerPose.activeWindows;
            } else {
                BlendPoseInto(inst.evaluatedPose, inst.scratchLayerPose, effWeight, true, true, true);
            }
        }

        inst.evaluatedPose.overlayActive = true;
        if (inst.evaluatedPose.overlayStateName.empty()) {
            inst.evaluatedPose.overlayStateName = ovStateName;
            inst.evaluatedPose.overlayClipName = ovClipName;
        }
    }

    std::stable_sort(inst.evaluatedPose.visuals.begin(), inst.evaluatedPose.visuals.end(),
        [](const Anim2DEvaluatedVisual& a, const Anim2DEvaluatedVisual& b) {
            return a.sortingOrderOffset < b.sortingOrderOffset;
        });
}

std::vector<Anim2DLayerRuntimeState> Anim2DRuntime::QueryLayerStates(Anim2DInstanceHandle handle) const {
    std::vector<Anim2DLayerRuntimeState> out;
    const auto* inst = ResolveConst(handle);
    if (!inst || !inst->asset) return out;
    const auto& doc = *inst->asset;
    for (std::size_t li = 0u; li < inst->layers.size(); ++li) {
        Anim2DLayerRuntimeState st{};
        st.layerIndex = static_cast<std::uint32_t>(li);
        st.currentStateIndex = inst->layers[li].currentStateIdx;
        st.stateTimeSec = inst->layers[li].stateTimeSec;
        st.stateFinished = inst->layers[li].stateFinished;
        if (li < doc.layers.size()) {
            st.layerName = doc.layers[li].name;
            st.enabled = doc.layers[li].enabled;
            st.weight = inst->layers[li].weight;
            if (st.currentStateIndex < doc.layers[li].states.size()) {
                const auto& stDef = doc.layers[li].states[st.currentStateIndex];
                st.currentStateName = stDef.name;
                std::uint32_t rClip = kInvalidIndex;
                bool rFlip = false;
                ResolveStateClipAndFlip(doc, inst->paramValues, stDef, rClip, rFlip);
                if (rClip < doc.clips.size()) st.resolvedClipName = doc.clips[rClip].name;
            }
        }
        out.push_back(std::move(st));
    }
    return out;
}

void Anim2DRuntime::CollectWorldColliders(
    Anim2DInstanceHandle handle,
    float entityWorldX,
    float entityWorldY,
    float entityRotRad,
    float entityScaleX,
    float entityScaleY,
    std::vector<Anim2DWorldCollider>& outColliders) const {
    const auto* inst = ResolveConst(handle);
    if (!inst || !inst->asset) return;
    if (inst->poseDirty) EvaluateInstancePose(*inst);
    const auto& doc = *inst->asset;
    const auto& pose = inst->evaluatedPose;
    const float cs = std::cos(entityRotRad);
    const float sn = std::sin(entityRotRad);

    auto collectFromClip = [&](const Anim2DClipDef& clip, float sampleT, bool forceMirror, std::uint32_t filterLayerIdx) {
        std::uint32_t dirSlot = 0u;
        bool dirMirror = false;
        Anim2DControllerAsset::MapDir32ToSlot(
            clip.dirMode, inst->dir32, Anim2DControllerAsset::ExpectedDirSlotCount(clip.dirMode), dirSlot, dirMirror);
        const bool mirrorX = dirMirror ^ forceMirror;

        for (const auto& m : clip.mounts) {
            if (!m.visible || m.kind == Anim2DMountKind::AnchorPoint) continue;
            if (filterLayerIdx != kInvalidIndex && !doc.LayerAffectsTrack(filterLayerIdx, m.name)) continue;
            if (sampleT + 1e-5f < m.startTimeSec) continue;
            if (m.endTimeSec >= 0.0f && sampleT > m.endTimeSec + 1e-5f) continue;

            const ResolvedMountTransform rm = EvaluateMountLocal(m, clip.dirMode, dirSlot, sampleT);
            if (!rm.visible) continue;

            const bool effFlip = mirrorX && m.inheritFlipX;
            float lx = effFlip ? -rm.x : rm.x;
            float ly = rm.y;
            float lrotDeg = effFlip ? -rm.rotationDeg : rm.rotationDeg;
            float lscaleX = rm.scaleX;
            float lscaleY = rm.scaleY;

            if (!m.attachMountName.empty()) {
                if (const auto* sk = FindSocketInList(pose.sockets, m.attachMountName)) {
                    if (!sk->visible) continue;
                    const float pr = sk->rotationDeg * kDegToRad;
                    const float pc = std::cos(pr);
                    const float ps = std::sin(pr);
                    const float ox = lx * sk->scaleX;
                    const float oy = ly * sk->scaleY;
                    lx = sk->localX + (ox * pc - oy * ps);
                    ly = sk->localY + (ox * ps + oy * pc);
                    lrotDeg = sk->rotationDeg + lrotDeg;
                    lscaleX *= sk->scaleX;
                    lscaleY *= sk->scaleY;
                }
            }

            const float sx = lx * entityScaleX;
            const float sy = ly * entityScaleY;
            Anim2DWorldCollider wc{};
            wc.name = m.name;
            wc.shape = m.shape;
            wc.role = (m.kind == Anim2DMountKind::Hurtbox)
                ? Anim2DColliderRole::Hurtbox
                : (m.kind == Anim2DMountKind::Trigger ? Anim2DColliderRole::Trigger : Anim2DColliderRole::Hitbox);
            wc.layerMask = m.layerMask;
            wc.centerX = entityWorldX + (sx * cs - sy * sn);
            wc.centerY = entityWorldY + (sx * sn + sy * cs);
            wc.rotationRad = entityRotRad + lrotDeg * kDegToRad;
            wc.halfW = std::max(0.01f, rm.halfW * std::fabs(entityScaleX * lscaleX));
            wc.halfH = std::max(0.01f, rm.halfH * std::fabs(entityScaleY * lscaleY));
            wc.damageTag = m.damageTag;
            wc.hitGroup = m.hitGroup;
            wc.hitstopTicks = m.hitstopTicks;
            wc.knockbackX = effFlip ? -m.knockbackX : m.knockbackX;
            wc.knockbackY = m.knockbackY;
            outColliders.push_back(std::move(wc));
        }
    };

    if (pose.clipIndex < doc.clips.size()) {
        collectFromClip(doc.clips[pose.clipIndex], pose.clipTimeSec, pose.mirrorX, kInvalidIndex);
    }

    for (std::size_t li = 1u; li < inst->layers.size() && li < doc.layers.size(); ++li) {
        const auto& layDef = doc.layers[li];
        if (!layDef.enabled || inst->layers[li].weight <= 0.01f) continue;
        const auto& lr = inst->layers[li];
        if (lr.currentStateIdx >= layDef.states.size()) continue;
        std::uint32_t ovCi = kInvalidIndex;
        bool ovFlip = false;
        ResolveStateClipAndFlip(doc, inst->paramValues, layDef.states[lr.currentStateIdx], ovCi, ovFlip);
        if (ovCi < doc.clips.size() && ovCi != pose.clipIndex) {
            bool dummyFin = false;
            const float ovT = WrapLoopTime(doc.clips[ovCi].loopMode, doc.clips[ovCi].cachedDurationSec, lr.stateTimeSec, dummyFin);
            const bool effOvFlip = ovFlip ||
                (layDef.blendMode == Anim2DLayerBlendMode::Additive &&
                 doc.clips[ovCi].dirMode == Anim2DDirectionMode::Single &&
                 pose.mirrorX);
            const bool hasMask = !layDef.compiledTrackMaskHashes.empty();
            collectFromClip(doc.clips[ovCi], ovT, effOvFlip, hasMask ? static_cast<std::uint32_t>(li) : kInvalidIndex);
        }
    }
}

} // namespace aero_engine::anim2d
