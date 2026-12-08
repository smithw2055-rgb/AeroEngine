#include "aero_engine/anim2d/Anim2DRuntime.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace aero_engine::anim2d {
namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kDegToRad = kPi / 180.0f;

[[nodiscard]] bool EvaluateCondition(
    const Anim2DSmCondDef& cond,
    const std::vector<float>& paramValues,
    const std::vector<std::uint8_t>& triggerPending) noexcept {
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

void ApplySocketKeyToSlot(
    const Anim2DSocketKey& sk,
    std::vector<Anim2DEvaluatedSocket>& outSockets,
    std::unordered_map<std::uint64_t, std::size_t>& indexByHash) {
    const std::uint64_t h = HashName64(sk.socketName);
    auto it = indexByHash.find(h);
    if (it == indexByHash.end()) {
        indexByHash[h] = outSockets.size();
        Anim2DEvaluatedSocket es{};
        es.nameHash64 = h;
        es.name = sk.socketName;
        outSockets.push_back(std::move(es));
        it = indexByHash.find(h);
    }
    auto& dst = outSockets[it->second];
    dst.localX = sk.x;
    dst.localY = sk.y;
    dst.rotationDeg = sk.rotationDeg;
    dst.scaleX = sk.scaleX;
    dst.scaleY = sk.scaleY;
    dst.sortingOrderOffset = sk.sortingOrderOffset;
    dst.visible = sk.visible;
    dst.flipX = sk.inheritFlipX;
}

void ResolveClipSockets(
    const Anim2DControllerAsset& asset,
    const Anim2DClipDef* clip,
    std::uint32_t frameIdx,
    std::uint32_t dirSlotIdx,
    bool mirrorX,
    std::vector<Anim2DEvaluatedSocket>& outSockets) {
    outSockets.clear();
    std::unordered_map<std::uint64_t, std::size_t> indexByHash;

    auto applyList = [&](const std::vector<Anim2DSocketKey>& list) {
        // Specificity order:
        // 0: dir=-1, frame=-1
        // 1: dir=dirSlotIdx, frame=-1
        // 2: dir=-1, frame=frameIdx
        // 3: dir=dirSlotIdx, frame=frameIdx
        const std::int32_t wantDir = static_cast<std::int32_t>(dirSlotIdx);
        const std::int32_t wantFrame = static_cast<std::int32_t>(frameIdx);
        for (int pass = 0; pass < 4; ++pass) {
            for (const auto& sk : list) {
                if (sk.socketName.empty()) continue;
                const bool anyDir = (sk.dirIndex < 0);
                const bool anyFrame = (sk.frameIndex < 0);
                bool match = false;
                if (pass == 0) match = anyDir && anyFrame;
                else if (pass == 1) match = (!anyDir && sk.dirIndex == wantDir) && anyFrame;
                else if (pass == 2) match = anyDir && (!anyFrame && sk.frameIndex == wantFrame);
                else match = (!anyDir && sk.dirIndex == wantDir) && (!anyFrame && sk.frameIndex == wantFrame);
                if (match) {
                    ApplySocketKeyToSlot(sk, outSockets, indexByHash);
                }
            }
        }
    };

    applyList(asset.defaultSockets);
    if (clip) {
        applyList(clip->sockets);
    }

    for (auto& sk : outSockets) {
        if (mirrorX && sk.flipX) {
            sk.localX = -sk.localX;
            sk.rotationDeg = -sk.rotationDeg;
            sk.flipX = true;
        } else {
            sk.flipX = false;
        }
    }
}

[[nodiscard]] float WrapTimedLoop(
    Anim2DLoopMode loopMode,
    float cachedDurationSec,
    float rawTimeSec,
    bool& outFinished) noexcept {
    outFinished = false;
    const float dur = std::max(cachedDurationSec, 1e-4f);
    if (loopMode == Anim2DLoopMode::OneShot) {
        if (rawTimeSec >= dur) {
            outFinished = true;
            return dur;
        }
        return std::max(0.0f, rawTimeSec);
    }
    if (loopMode == Anim2DLoopMode::PingPong) {
        const float span2 = dur * 2.0f;
        float w = std::fmod(std::max(0.0f, rawTimeSec), span2);
        return (w <= dur) ? w : (span2 - w);
    }
    float w = std::fmod(std::max(0.0f, rawTimeSec), dur);
    return w;
}

[[nodiscard]] float WrapClipTime(
    const Anim2DClipDef& clip,
    float rawTimeSec,
    bool& outFinished) noexcept {
    return WrapTimedLoop(clip.loopMode, clip.cachedDurationSec, rawTimeSec, outFinished);
}

[[nodiscard]] std::uint32_t SampleFrameIndexForTiming(
    std::size_t frameCount,
    const std::vector<float>& frameEndTimesSec,
    float fps,
    float wrappedTimeSec) noexcept {
    if (frameCount == 0u) return 0u;
    if (frameEndTimesSec.size() != frameCount) {
        const float effFps = std::max(0.1f, fps);
        const std::uint32_t idx = static_cast<std::uint32_t>(std::floor(wrappedTimeSec * effFps));
        return std::min<std::uint32_t>(idx, static_cast<std::uint32_t>(frameCount - 1u));
    }
    for (std::uint32_t fi = 0u; fi < static_cast<std::uint32_t>(frameEndTimesSec.size()); ++fi) {
        if (wrappedTimeSec < frameEndTimesSec[fi] - 1e-6f) {
            return fi;
        }
    }
    return static_cast<std::uint32_t>(frameCount - 1u);
}

[[nodiscard]] std::uint32_t SampleFrameIndexForTime(
    const Anim2DClipDef& clip,
    float wrappedTimeSec) noexcept {
    return SampleFrameIndexForTiming(clip.frames.size(), clip.frameEndTimesSec, clip.fps, wrappedTimeSec);
}

[[nodiscard]] float ShortestAngleLerpDeg(float aDeg, float bDeg, float t) noexcept {
    float diff = std::fmod(bDeg - aDeg + 540.0f, 360.0f) - 180.0f;
    return aDeg + diff * t;
}

bool ResolvePartDirAnchor(
    const Anim2DPartDef& part,
    std::int32_t dir32,
    float& outX,
    float& outY,
    float& outRotDeg,
    std::int32_t& outOrderOff,
    bool& outMirrorX) noexcept {
    if (part.dirAnchors.empty()) return false;
    const std::int32_t d = ((dir32 % 32) + 32) % 32;
    std::int32_t maxAnchorDir = 0;
    for (const auto& anc : part.dirAnchors) {
        if (anc.dir32 > maxAnchorDir) maxAnchorDir = anc.dir32;
    }

    const bool halfCircleMirrored = (maxAnchorDir <= 16) && part.inheritFlipX;
    if (halfCircleMirrored) {
        const bool mirror = (d > 16);
        const std::int32_t q = mirror ? (32 - d) : d;
        outMirrorX = mirror;

        const auto& anchors = part.dirAnchors;
        if (anchors.size() == 1u || q <= anchors.front().dir32) {
            outX = mirror ? -anchors.front().x : anchors.front().x;
            outY = anchors.front().y;
            outRotDeg = mirror ? -anchors.front().rotationDeg : anchors.front().rotationDeg;
            outOrderOff = anchors.front().sortingOrderOffset;
            return true;
        }
        if (q >= anchors.back().dir32) {
            outX = mirror ? -anchors.back().x : anchors.back().x;
            outY = anchors.back().y;
            outRotDeg = mirror ? -anchors.back().rotationDeg : anchors.back().rotationDeg;
            outOrderOff = anchors.back().sortingOrderOffset;
            return true;
        }
        for (std::size_t i = 0u; i + 1u < anchors.size(); ++i) {
            const auto& a0 = anchors[i];
            const auto& a1 = anchors[i + 1u];
            if (q >= a0.dir32 && q <= a1.dir32) {
                const float span = static_cast<float>(std::max(1, a1.dir32 - a0.dir32));
                const float t = static_cast<float>(q - a0.dir32) / span;
                const float lx = a0.x + (a1.x - a0.x) * t;
                const float ly = a0.y + (a1.y - a0.y) * t;
                const float lrot = ShortestAngleLerpDeg(a0.rotationDeg, a1.rotationDeg, t);
                outX = mirror ? -lx : lx;
                outY = ly;
                outRotDeg = mirror ? -lrot : lrot;
                outOrderOff = (t < 0.5f) ? a0.sortingOrderOffset : a1.sortingOrderOffset;
                return true;
            }
        }
        return false;
    }

    // Full 0..31 circular wrap interpolation
    outMirrorX = false;
    const auto& anchors = part.dirAnchors;
    if (anchors.size() == 1u) {
        outX = anchors[0].x;
        outY = anchors[0].y;
        outRotDeg = anchors[0].rotationDeg;
        outOrderOff = anchors[0].sortingOrderOffset;
        return true;
    }
    std::size_t lo = anchors.size() - 1u;
    std::size_t hi = 0u;
    for (std::size_t i = 0u; i < anchors.size(); ++i) {
        if (anchors[i].dir32 == d) {
            outX = anchors[i].x;
            outY = anchors[i].y;
            outRotDeg = anchors[i].rotationDeg;
            outOrderOff = anchors[i].sortingOrderOffset;
            return true;
        }
        if (anchors[i].dir32 < d) {
            lo = i;
            hi = (i + 1u) % anchors.size();
        }
    }
    const auto& a0 = anchors[lo];
    const auto& a1 = anchors[hi];
    const std::int32_t spanInt = (a1.dir32 > a0.dir32) ? (a1.dir32 - a0.dir32) : (a1.dir32 + 32 - a0.dir32);
    const std::int32_t stepInt = (d >= a0.dir32) ? (d - a0.dir32) : (d + 32 - a0.dir32);
    const float t = (spanInt > 0) ? (static_cast<float>(stepInt) / static_cast<float>(spanInt)) : 0.0f;
    outX = a0.x + (a1.x - a0.x) * t;
    outY = a0.y + (a1.y - a0.y) * t;
    outRotDeg = ShortestAngleLerpDeg(a0.rotationDeg, a1.rotationDeg, t);
    outOrderOff = (t < 0.5f) ? a0.sortingOrderOffset : a1.sortingOrderOffset;
    return true;
}

void ApplyMaterialToEvaluatedPart(
    const Anim2DControllerAsset& asset,
    std::string_view matName,
    Anim2DEvaluatedPart& outPart) {
    const std::uint32_t matIdx = asset.FindMaterialIndex(matName);
    if (matIdx < asset.materials.size()) {
        const auto& m = asset.materials[matIdx];
        outPart.baseColorPath = m.baseColorPath;
        outPart.normalMapPath = m.normalMapPath;
        outPart.emissiveMapPath = m.emissiveMapPath;
        outPart.maskMapPath = m.maskMapPath;
        outPart.packedSpriteMaps = m.packedSpriteMaps;
        outPart.lit2D = m.lit2D;
        outPart.useMaskTint = m.useMaskTint;
        outPart.blendMode = m.blendMode;
    }
}

void SampleSpriteFramesSeqToPart(
    const Anim2DControllerAsset& asset,
    const Anim2DPartDef& part,
    const Anim2DSpriteFramesSeqDef& seq,
    float timeSec,
    std::int32_t effDir32,
    Anim2DEvaluatedPart& outPart) {
    bool fin = false;
    const float wrappedT = WrapTimedLoop(seq.loopMode, seq.cachedDurationSec, timeSec, fin);
    const std::uint32_t frameIdx = SampleFrameIndexForTiming(seq.frames.size(), seq.frameEndTimesSec, seq.fps, wrappedT);
    outPart.seqName = seq.name;
    outPart.frameIndex = frameIdx;
    outPart.dir32 = ((effDir32 % 32) + 32) % 32;
    if (frameIdx < seq.frames.size()) {
        const auto& fr = seq.frames[frameIdx];
        const std::uint32_t avail = static_cast<std::uint32_t>(fr.dirs.size());
        std::uint32_t dirSlot = 0u;
        bool dirMirror = false;
        Anim2DControllerAsset::MapDir32ToSlot(seq.dirMode, outPart.dir32, avail, dirSlot, dirMirror);
        outPart.dirSlotIndex = dirSlot;
        outPart.mirrorX = dirMirror;
        if (dirSlot < fr.dirs.size()) {
            const auto& smp = fr.dirs[dirSlot];
            outPart.sliceName = smp.sliceName;
            outPart.flipX = smp.flipX ^ dirMirror;
            outPart.flipY = smp.flipY;
            outPart.pivotX = smp.pivotX;
            outPart.pivotY = smp.pivotY;
            if (smp.worldWidth > 0.0f) outPart.worldWidth = smp.worldWidth;
            if (smp.worldHeight > 0.0f) outPart.worldHeight = smp.worldHeight;
            const std::string_view effMat = !smp.materialName.empty()
                ? std::string_view(smp.materialName)
                : (!seq.materialName.empty() ? std::string_view(seq.materialName)
                                             : (!part.materialName.empty() ? std::string_view(part.materialName) : std::string_view(asset.defaultMaterial)));
            ApplyMaterialToEvaluatedPart(asset, effMat, outPart);
        }
    }
}

void ResolveStateClipAndFlip(
    const Anim2DControllerAsset& doc,
    const std::vector<float>& paramValues,
    const Anim2DSmStateDef& st,
    std::uint32_t& outClipIdx,
    bool& outFlipX) noexcept {
    outClipIdx = kInvalidIndex;
    outFlipX = false;
    if (st.kind == Anim2DSmStateKind::Empty ||
        st.kind == Anim2DSmStateKind::Entry ||
        st.kind == Anim2DSmStateKind::AnyState ||
        st.kind == Anim2DSmStateKind::Exit) {
        return;
    }
    if (st.kind == Anim2DSmStateKind::BlendSpace2D) {
        const float px = (st.compiledBlendParamXIdx < paramValues.size()) ? paramValues[st.compiledBlendParamXIdx] : 0.0f;
        const float py = (st.compiledBlendParamYIdx < paramValues.size()) ? paramValues[st.compiledBlendParamYIdx] : 0.0f;
        float bestDist2 = 1e30f;
        for (const auto& bp : st.blendPoints) {
            if (bp.compiledClipIdx >= doc.clips.size()) continue;
            const float dx = bp.x - px;
            const float dy = bp.y - py;
            const float d2 = dx * dx + dy * dy;
            if (d2 < bestDist2) {
                bestDist2 = d2;
                outClipIdx = bp.compiledClipIdx;
                outFlipX = bp.flipX;
            }
        }
        if (outClipIdx == kInvalidIndex && st.compiledClipIdx < doc.clips.size()) {
            outClipIdx = st.compiledClipIdx;
        }
        return;
    }
    outClipIdx = st.compiledClipIdx;
}

[[nodiscard]] bool EvaluateClipPoseInternal(
    const Anim2DControllerAsset& asset,
    std::uint32_t clipIdx,
    float timeSec,
    std::int32_t dir32,
    bool forceMirrorX,
    std::string_view stateName,
    Anim2DEvaluatedPose& outPose) {
    outPose = Anim2DEvaluatedPose{};
    if (clipIdx >= asset.clips.size()) return false;
    const auto& clip = asset.clips[clipIdx];

    bool fin = false;
    const float wrappedT = WrapClipTime(clip, timeSec, fin);
    const std::uint32_t frameIdx = SampleFrameIndexForTime(clip, wrappedT);

    outPose.clipIndex = clipIdx;
    outPose.frameIndex = frameIdx;
    outPose.dir32 = ((dir32 % 32) + 32) % 32;
    outPose.clipTimeSec = wrappedT;
    outPose.clipDurationSec = clip.cachedDurationSec;
    outPose.currentStateName = stateName.empty() ? clip.name : std::string(stateName);
    outPose.clipName = clip.name;

    std::uint32_t dirSlot = 0u;
    bool mirrorX = forceMirrorX;
    if (frameIdx < clip.frames.size()) {
        const auto& fr = clip.frames[frameIdx];
        const std::uint32_t avail = static_cast<std::uint32_t>(fr.dirs.size());
        bool dirMirror = false;
        Anim2DControllerAsset::MapDir32ToSlot(clip.dirMode, outPose.dir32, avail, dirSlot, dirMirror);
        mirrorX = forceMirrorX ^ dirMirror;
        outPose.dirSlotIndex = dirSlot;
        outPose.mirrorX = mirrorX;
        if (dirSlot < fr.dirs.size()) {
            const auto& smp = fr.dirs[dirSlot];
            outPose.sliceName = smp.sliceName;
            outPose.flipX = smp.flipX ^ mirrorX;
            outPose.flipY = smp.flipY;
            outPose.pivotX = smp.pivotX;
            outPose.pivotY = smp.pivotY;
            outPose.worldWidth = smp.worldWidth;
            outPose.worldHeight = smp.worldHeight;

            const std::string_view effMat = !smp.materialName.empty()
                ? std::string_view(smp.materialName)
                : (!clip.materialName.empty() ? std::string_view(clip.materialName) : std::string_view(asset.defaultMaterial));
            const std::uint32_t matIdx = asset.FindMaterialIndex(effMat);
            if (matIdx < asset.materials.size()) {
                const auto& m = asset.materials[matIdx];
                outPose.baseColorPath = m.baseColorPath;
                outPose.normalMapPath = m.normalMapPath;
                outPose.emissiveMapPath = m.emissiveMapPath;
                outPose.maskMapPath = m.maskMapPath;
                outPose.packedSpriteMaps = m.packedSpriteMaps;
                outPose.lit2D = m.lit2D;
                outPose.useMaskTint = m.useMaskTint;
                outPose.blendMode = m.blendMode;
            }
        }
    }

    ResolveClipSockets(asset, &clip, frameIdx, dirSlot, mirrorX, outPose.sockets);

    outPose.activeOverlays.clear();
    for (const auto& ov : clip.overlays) {
        if (!ov.visible) continue;
        if (wrappedT + 1e-5f < ov.startTimeSec) continue;
        if (ov.endTimeSec >= 0.0f && wrappedT > ov.endTimeSec + 1e-5f) continue;

        float ox = ov.offsetX;
        float oy = ov.offsetY;
        float orot = ov.rotationDeg;
        int orderOff = ov.sortingOrderOffset;
        bool skFlipX = mirrorX && ov.inheritFlipX;

        if (!ov.socketName.empty()) {
            const std::uint64_t sh = HashName64(ov.socketName);
            const Anim2DEvaluatedSocket* foundSk = nullptr;
            for (const auto& sk : outPose.sockets) {
                if (sk.nameHash64 == sh) {
                    foundSk = &sk;
                    break;
                }
            }
            if (foundSk) {
                if (!foundSk->visible) continue;
                ox = foundSk->localX + (skFlipX ? -ov.offsetX : ov.offsetX);
                oy = foundSk->localY + ov.offsetY;
                orot = foundSk->rotationDeg + (skFlipX ? -ov.rotationDeg : ov.rotationDeg);
                orderOff = foundSk->sortingOrderOffset + ov.sortingOrderOffset;
                skFlipX = foundSk->flipX && ov.inheritFlipX;
            }
        } else if (skFlipX) {
            ox = -ox;
            orot = -orot;
        }

        Anim2DEvaluatedOverlay eo{};
        eo.name = ov.name;
        eo.socketName = ov.socketName;
        eo.texturePath = ov.texturePath;
        eo.sliceName = ov.sliceName;
        eo.localX = ox;
        eo.localY = oy;
        eo.rotationDeg = orot;
        eo.width = ov.width;
        eo.height = ov.height;
        eo.sortingOrderOffset = orderOff;
        eo.blendMode = ov.blendMode;
        eo.flipX = skFlipX;
        outPose.activeOverlays.push_back(std::move(eo));
    }
    return true;
}

} // namespace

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
    inst.asset = std::move(asset);
    inst.dir32 = 16; // South-facing default for 2D top-down readability
    inst.paused = false;
    inst.speed = 1.0f;
    inst.hasForcedFrame = false;
    inst.forcedClipIdx = kInvalidIndex;
    inst.forcedFrameIdx = 0u;

    const auto& doc = *inst.asset;
    inst.paramValues.resize(doc.params.size());
    inst.triggerPending.assign(doc.params.size(), 0u);
    for (std::size_t i = 0u; i < doc.params.size(); ++i) {
        inst.paramValues[i] = doc.params[i].defaultValue;
    }

    inst.layers.resize(doc.layers.size());
    for (std::size_t li = 0u; li < doc.layers.size(); ++li) {
        auto& lr = inst.layers[li];
        lr.currentStateIdx = doc.layers[li].compiledEntryStateIdx;
        lr.directClipIdx = kInvalidIndex;
        lr.stateTimeSec = 0.0f;
        lr.stateFinished = false;

        if (!initialStateOverride.empty() && li == 0u) {
            for (std::uint32_t si = 0u; si < static_cast<std::uint32_t>(doc.layers[li].states.size()); ++si) {
                if (doc.layers[li].states[si].name == initialStateOverride) {
                    lr.currentStateIdx = si;
                    break;
                }
            }
        }
    }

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
        if (ci != kInvalidIndex) {
            inst.layers[0].directClipIdx = ci;
        }
    }

    EvaluateInstancePose(inst);
    return Anim2DInstanceHandle{slotIdx, inst.generation};
}

void Anim2DRuntime::DestroyInstanceDeferred(Anim2DInstanceHandle handle) {
    InstanceSlot* inst = ResolveMutable(handle);
    if (!inst || inst->pendingDestroy) return;
    inst->pendingDestroy = true;
    pendingDestroyList_.push_back(handle);
}

void Anim2DRuntime::FlushDeferredDestroys() noexcept {
    for (const auto h : pendingDestroyList_) {
        if (h.index >= instances_.size()) continue;
        auto& inst = instances_[h.index];
        if (!inst.alive || inst.generation != h.generation) continue;
        inst.alive = false;
        inst.pendingDestroy = false;
        inst.generation += 1u;
        if (inst.generation == 0u) inst.generation = 1u;
        inst.asset.reset();
        inst.paramValues.clear();
        inst.triggerPending.clear();
        inst.layers.clear();
        inst.evaluatedPose = Anim2DEvaluatedPose{};
        freeList_.push_back(h.index);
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

const Anim2DControllerAsset* Anim2DRuntime::GetAsset(Anim2DInstanceHandle handle) const noexcept {
    const auto* inst = ResolveConst(handle);
    return inst ? inst->asset.get() : nullptr;
}

const Anim2DEvaluatedPose* Anim2DRuntime::GetEvaluatedPose(Anim2DInstanceHandle handle) const noexcept {
    const auto* inst = ResolveConst(handle);
    return inst ? &inst->evaluatedPose : nullptr;
}

bool Anim2DRuntime::FindEvaluatedSocket(
    Anim2DInstanceHandle handle,
    std::string_view socketName,
    Anim2DEvaluatedSocket& outSocket) const noexcept {
    const auto* inst = ResolveConst(handle);
    if (!inst) return false;
    const std::uint64_t h = HashName64(socketName);
    for (const auto& sk : inst->evaluatedPose.sockets) {
        if (sk.nameHash64 == h) {
            outSocket = sk;
            return true;
        }
    }
    return false;
}

bool Anim2DRuntime::FindEvaluatedPart(
    Anim2DInstanceHandle handle,
    std::string_view partName,
    Anim2DEvaluatedPart& outPart) const noexcept {
    const auto* inst = ResolveConst(handle);
    if (!inst) return false;
    const std::uint64_t h = HashName64(partName);
    for (const auto& pt : inst->evaluatedPose.parts) {
        if (pt.nameHash64 == h) {
            outPart = pt;
            return true;
        }
    }
    return false;
}

bool Anim2DRuntime::SetPaused(Anim2DInstanceHandle handle, bool paused) {
    auto* inst = ResolveMutable(handle);
    if (!inst) return false;
    inst->paused = paused;
    return true;
}

bool Anim2DRuntime::SetSpeed(Anim2DInstanceHandle handle, float speed) {
    auto* inst = ResolveMutable(handle);
    if (!inst) return false;
    inst->speed = std::clamp(speed, 0.0f, 16.0f);
    return true;
}

bool Anim2DRuntime::SetDirectionIndex(Anim2DInstanceHandle handle, std::int32_t dir32) {
    auto* inst = ResolveMutable(handle);
    if (!inst) return false;
    const std::int32_t wrapped = ((dir32 % 32) + 32) % 32;
    if (inst->dir32 != wrapped) {
        inst->dir32 = wrapped;
        EvaluateInstancePose(*inst);
    }
    return true;
}

bool Anim2DRuntime::SetDirectionAngleDeg(Anim2DInstanceHandle handle, float angleDeg) {
    const std::int32_t dir32 = static_cast<std::int32_t>(std::lround(angleDeg / 11.25f));
    return SetDirectionIndex(handle, dir32);
}

std::int32_t Anim2DRuntime::GetDirectionIndex(Anim2DInstanceHandle handle) const noexcept {
    const auto* inst = ResolveConst(handle);
    return inst ? inst->dir32 : 0;
}

bool Anim2DRuntime::SetFloat(Anim2DInstanceHandle handle, std::string_view name, float value) {
    auto* inst = ResolveMutable(handle);
    if (!inst || !inst->asset) return false;
    const std::uint32_t pi = inst->asset->FindParamIndex(name);
    if (pi == kInvalidIndex || pi >= inst->paramValues.size()) return false;
    inst->paramValues[pi] = value;
    EvaluateInstancePose(*inst);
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
    return true;
}

float Anim2DRuntime::GetParamValue(Anim2DInstanceHandle handle, std::string_view name, float fallback) const noexcept {
    const auto* inst = ResolveConst(handle);
    if (!inst || !inst->asset) return fallback;
    const std::uint32_t pi = inst->asset->FindParamIndex(name);
    if (pi == kInvalidIndex || pi >= inst->paramValues.size()) return fallback;
    return inst->paramValues[pi];
}

bool Anim2DRuntime::PlayState(Anim2DInstanceHandle handle, std::string_view stateOrClipName, float startTimeSec) {
    if (PlayLayerState(handle, 0u, stateOrClipName, startTimeSec)) return true;
    auto* inst = ResolveMutable(handle);
    if (!inst || !inst->asset) return false;
    const auto& doc = *inst->asset;
    for (std::uint32_t li = 1u; li < static_cast<std::uint32_t>(doc.layers.size()); ++li) {
        const auto& states = doc.layers[li].states;
        for (std::uint32_t si = 0u; si < static_cast<std::uint32_t>(states.size()); ++si) {
            if (states[si].name == stateOrClipName) {
                return PlayLayerState(handle, li, stateOrClipName, startTimeSec);
            }
        }
    }
    return false;
}

bool Anim2DRuntime::PlayLayerState(Anim2DInstanceHandle handle, std::uint32_t layerIdx, std::string_view stateOrClipName, float startTimeSec) {
    auto* inst = ResolveMutable(handle);
    if (!inst || !inst->asset) return false;
    inst->hasForcedFrame = false;
    const auto& doc = *inst->asset;
    if (layerIdx < doc.layers.size() && layerIdx < inst->layers.size()) {
        const auto& states = doc.layers[layerIdx].states;
        for (std::uint32_t si = 0u; si < static_cast<std::uint32_t>(states.size()); ++si) {
            if (states[si].name == stateOrClipName) {
                inst->layers[layerIdx].currentStateIdx = si;
                inst->layers[layerIdx].directClipIdx = kInvalidIndex;
                inst->layers[layerIdx].lastResolvedClipIdx = kInvalidIndex;
                inst->layers[layerIdx].stateTimeSec = std::max(0.0f, startTimeSec);
                inst->layers[layerIdx].stateFinished = false;
                EvaluateInstancePose(*inst);
                return true;
            }
        }
    }
    if (layerIdx == 0u) {
        const std::uint32_t ci = doc.FindClipIndex(stateOrClipName);
        if (ci != kInvalidIndex) {
            if (inst->layers.empty()) inst->layers.emplace_back();
            inst->layers[0].currentStateIdx = kInvalidIndex;
            inst->layers[0].directClipIdx = ci;
            inst->layers[0].lastResolvedClipIdx = ci;
            inst->layers[0].stateTimeSec = std::max(0.0f, startTimeSec);
            inst->layers[0].stateFinished = false;
            EvaluateInstancePose(*inst);
            return true;
        }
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
    EvaluateInstancePose(*inst);
    return true;
}

std::string_view Anim2DRuntime::GetCurrentStateName(Anim2DInstanceHandle handle) const noexcept {
    const auto* inst = ResolveConst(handle);
    if (!inst) return {};
    return inst->evaluatedPose.currentStateName;
}

bool Anim2DRuntime::EvaluateClipAt(Anim2DInstanceHandle handle, std::uint32_t clipIdx, float timeSec) {
    auto* inst = ResolveMutable(handle);
    if (!inst || !inst->asset || clipIdx >= inst->asset->clips.size()) return false;
    inst->hasForcedFrame = false;
    if (inst->layers.empty()) inst->layers.emplace_back();
    inst->layers[0].currentStateIdx = kInvalidIndex;
    inst->layers[0].directClipIdx = clipIdx;
    inst->layers[0].stateTimeSec = std::max(0.0f, timeSec);
    inst->layers[0].stateFinished = false;
    EvaluateInstancePose(*inst);
    return true;
}

bool Anim2DRuntime::SwapAsset(Anim2DInstanceHandle handle, std::shared_ptr<const Anim2DControllerAsset> newAsset) {
    auto* inst = ResolveMutable(handle);
    if (!inst || !newAsset) return false;
    std::string prevState = inst->evaluatedPose.currentStateName;
    inst->asset = std::move(newAsset);
    const auto& doc = *inst->asset;
    inst->paramValues.assign(doc.params.size(), 0.0f);
    for (std::size_t i = 0u; i < doc.params.size(); ++i) {
        inst->paramValues[i] = doc.params[i].defaultValue;
    }
    inst->triggerPending.assign(doc.params.size(), 0u);
    inst->layers.resize(doc.layers.size());
    for (std::size_t li = 0u; li < doc.layers.size(); ++li) {
        inst->layers[li].currentStateIdx = doc.layers[li].compiledEntryStateIdx;
        inst->layers[li].directClipIdx = kInvalidIndex;
        inst->layers[li].stateTimeSec = 0.0f;
        inst->layers[li].stateFinished = false;
    }
    if (!prevState.empty()) {
        (void)PlayState(handle, prevState, 0.0f);
    } else {
        EvaluateInstancePose(*inst);
    }
    return true;
}

void Anim2DRuntime::EmitClipEventsInRange(
    Anim2DInstanceHandle srcHandle,
    const Anim2DClipDef& clip,
    float prevTimeSec,
    float newTimeSec,
    bool wrapped) {
    const float dur = std::max(clip.cachedDurationSec, 1e-4f);
    auto timeHit = [&](float rawT) -> std::pair<bool, float> {
        const float et = std::clamp(rawT, 0.0f, dur);
        bool hit = false;
        if (!wrapped) {
            hit = (et >= prevTimeSec && et < newTimeSec) ||
                  (newTimeSec >= dur - 1e-5f && prevTimeSec < dur - 1e-5f && et >= prevTimeSec);
        } else {
            hit = (et >= prevTimeSec && et <= dur) || (et >= 0.0f && et < newTimeSec);
        }
        return {hit, et};
    };

    for (const auto& ev : clip.events) {
        const auto [hit, et] = timeHit(ev.timeSec);
        if (hit) {
            Anim2DFiredEvent fe{};
            fe.source = srcHandle;
            fe.name = ev.name;
            fe.timeSec = et;
            fe.intArg = ev.intArg;
            fe.floatArg = ev.floatArg;
            fe.stringArg = ev.stringArg;
            firedEvents_.push_back(std::move(fe));
        }
    }
    for (const auto& sa : clip.scriptActions) {
        const auto [hit, et] = timeHit(sa.timeSec);
        if (hit) {
            Anim2DFiredScriptAction fsa{};
            fsa.source = srcHandle;
            fsa.action = sa;
            fsa.action.timeSec = et;
            firedScriptActions_.push_back(std::move(fsa));
        }
    }
}

bool Anim2DRuntime::StepDeterministic(float fixedDtSec) {
    const float dt = std::max(0.0f, fixedDtSec);
    for (std::uint32_t slotIdx = 0u; slotIdx < static_cast<std::uint32_t>(instances_.size()); ++slotIdx) {
        auto& inst = instances_[slotIdx];
        if (!inst.alive || !inst.asset || inst.paused) continue;
        const auto& doc = *inst.asset;
        const Anim2DInstanceHandle h{slotIdx, inst.generation};
        const float scaledDt = dt * inst.speed;

        // Evaluate state transitions & advance layer timers
        for (std::size_t li = 0u; li < inst.layers.size(); ++li) {
            auto& lr = inst.layers[li];
            if (li < doc.layers.size() && !doc.layers[li].enabled) {
                continue;
            }
            if (li < doc.layers.size() && lr.currentStateIdx < doc.layers[li].states.size()) {
                const auto& layDef = doc.layers[li];
                const auto& curSt = layDef.states[lr.currentStateIdx];
                std::uint32_t resolvedClipIdx = kInvalidIndex;
                bool resolvedFlipX = false;
                ResolveStateClipAndFlip(doc, inst.paramValues, curSt, resolvedClipIdx, resolvedFlipX);
                if (curSt.kind == Anim2DSmStateKind::BlendSpace2D &&
                    lr.lastResolvedClipIdx != kInvalidIndex &&
                    resolvedClipIdx != kInvalidIndex &&
                    lr.lastResolvedClipIdx != resolvedClipIdx &&
                    lr.lastResolvedClipIdx < doc.clips.size() &&
                    resolvedClipIdx < doc.clips.size()) {
                    const float oldDur = std::max(doc.clips[lr.lastResolvedClipIdx].cachedDurationSec, 1e-4f);
                    const float newDur = std::max(doc.clips[resolvedClipIdx].cachedDurationSec, 1e-4f);
                    lr.stateTimeSec = std::fmod(lr.stateTimeSec, oldDur) * (newDur / oldDur);
                }
                lr.lastResolvedClipIdx = resolvedClipIdx;
                lr.lastResolvedFlipX = resolvedFlipX;
                const Anim2DClipDef* curClip = (resolvedClipIdx < doc.clips.size())
                    ? &doc.clips[resolvedClipIdx]
                    : nullptr;

                const float prevT = lr.stateTimeSec;
                lr.stateTimeSec += scaledDt;

                float curDur = curClip ? std::max(curClip->cachedDurationSec, 1e-4f) : 1.0f;
                bool wrapped = false;
                if (curClip) {
                    if (curClip->loopMode == Anim2DLoopMode::OneShot) {
                        if (lr.stateTimeSec >= curDur) {
                            lr.stateTimeSec = curDur;
                            lr.stateFinished = true;
                        }
                    } else if (curClip->loopMode == Anim2DLoopMode::Loop) {
                        if (prevT < curDur && lr.stateTimeSec >= curDur) wrapped = true;
                        const float modT = std::fmod(lr.stateTimeSec, curDur);
                        if (modT < prevT) wrapped = true;
                        lr.stateTimeSec = modT;
                    }
                    EmitClipEventsInRange(h, *curClip, std::fmod(prevT, curDur), lr.stateTimeSec, wrapped);
                }

                // Check transitions: first state's outgoing, then AnyState's outgoing
                auto tryCheckTransitionList = [&](const std::vector<std::uint32_t>& trIndices) -> bool {
                    const float normTime = std::clamp(lr.stateTimeSec / curDur, 0.0f, 1.0f);
                    for (const std::uint32_t ti : trIndices) {
                        if (ti >= layDef.transitions.size()) continue;
                        const auto& tr = layDef.transitions[ti];
                        if (tr.compiledToStateIdx == kInvalidIndex ||
                            tr.compiledToStateIdx >= layDef.states.size()) {
                            continue;
                        }
                        if ((tr.fromState == "*" || tr.fromState == "AnyState") &&
                            tr.compiledToStateIdx == lr.currentStateIdx) {
                            continue;
                        }
                        if (tr.hasExitTime) {
                            if (normTime < tr.exitTimeNormalized - 1e-4f && !lr.stateFinished) {
                                continue;
                            }
                        }
                        bool allOk = true;
                        for (const auto& c : tr.conditions) {
                            if (!EvaluateCondition(c, inst.paramValues, inst.triggerPending)) {
                                allOk = false;
                                break;
                            }
                        }
                        if (allOk) {
                            // Consume triggers used
                            for (const auto& c : tr.conditions) {
                                if (c.op == Anim2DCondOp::TriggerFired &&
                                    c.compiledParamIdx < inst.triggerPending.size()) {
                                    inst.triggerPending[c.compiledParamIdx] = 0u;
                                }
                            }
                            lr.currentStateIdx = tr.compiledToStateIdx;
                            lr.lastResolvedClipIdx = kInvalidIndex;
                            lr.stateTimeSec = 0.0f;
                            lr.stateFinished = false;
                            return true;
                        }
                    }
                    return false;
                };

                if (!tryCheckTransitionList(curSt.compiledOutgoingTransitions) &&
                    layDef.compiledAnyStateIdx != kInvalidIndex &&
                    layDef.compiledAnyStateIdx != lr.currentStateIdx) {
                    (void)tryCheckTransitionList(layDef.states[layDef.compiledAnyStateIdx].compiledOutgoingTransitions);
                }
            } else if (lr.directClipIdx < doc.clips.size()) {
                const auto& clip = doc.clips[lr.directClipIdx];
                const float dur = std::max(clip.cachedDurationSec, 1e-4f);
                const float prevT = std::fmod(lr.stateTimeSec, dur);
                lr.stateTimeSec += scaledDt;
                bool dummyFin = false;
                const float nextT = WrapClipTime(clip, lr.stateTimeSec, dummyFin);
                const bool wrapped = (clip.loopMode == Anim2DLoopMode::Loop) && (nextT < prevT);
                EmitClipEventsInRange(h, clip, prevT, nextT, wrapped);
                if (clip.loopMode == Anim2DLoopMode::OneShot && lr.stateTimeSec >= dur) {
                    lr.stateTimeSec = dur;
                    lr.stateFinished = true;
                }
            }
        }

        // Clear any unconsumed one-frame triggers at end of tick
        std::fill(inst.triggerPending.begin(), inst.triggerPending.end(), std::uint8_t{0u});
        EvaluateInstancePose(inst);
    }
    return true;
}

bool Anim2DRuntime::EvaluateClipPose(
    const Anim2DControllerAsset& asset,
    std::uint32_t clipIdx,
    float timeSec,
    std::int32_t dir32,
    std::string_view stateName,
    Anim2DEvaluatedPose& outPose) {
    return EvaluateClipPoseInternal(asset, clipIdx, timeSec, dir32, false, stateName, outPose);
}

void Anim2DRuntime::EvaluateInstancePose(InstanceSlot& inst) {
    if (!inst.asset) return;
    const auto& doc = *inst.asset;
    if (inst.hasForcedFrame && inst.forcedClipIdx < doc.clips.size()) {
        const auto& clip = doc.clips[inst.forcedClipIdx];
        const std::uint32_t fi = std::min<std::uint32_t>(
            inst.forcedFrameIdx,
            clip.frames.empty() ? 0u : static_cast<std::uint32_t>(clip.frames.size() - 1u));
        const float fps = std::max(0.1f, clip.fps);
        (void)EvaluateClipPose(doc, inst.forcedClipIdx, static_cast<float>(fi) / fps + 1e-4f, inst.dir32, clip.name, inst.evaluatedPose);
        return;
    }

    auto resolveLayerClip = [&](std::size_t li, std::uint32_t& outClipIdx, bool& outFlipX, float& outTimeSec, std::string_view& outStateName) {
        outClipIdx = kInvalidIndex;
        outFlipX = false;
        outTimeSec = 0.0f;
        outStateName = {};
        if (li >= inst.layers.size()) return;
        const auto& lr = inst.layers[li];
        outTimeSec = lr.stateTimeSec;
        if (li < doc.layers.size() && lr.currentStateIdx < doc.layers[li].states.size()) {
            const auto& st = doc.layers[li].states[lr.currentStateIdx];
            outStateName = st.name;
            ResolveStateClipAndFlip(doc, inst.paramValues, st, outClipIdx, outFlipX);
        } else if (lr.directClipIdx < doc.clips.size()) {
            outClipIdx = lr.directClipIdx;
            outStateName = doc.clips[outClipIdx].name;
        }
    };

    std::uint32_t baseClipIdx = kInvalidIndex;
    bool baseFlipX = false;
    float baseTimeSec = 0.0f;
    std::string_view baseStateName;
    if (doc.layers.empty() || doc.layers[0].enabled) {
        resolveLayerClip(0u, baseClipIdx, baseFlipX, baseTimeSec, baseStateName);
    }

    if (baseClipIdx == kInvalidIndex && !doc.clips.empty()) {
        baseClipIdx = 0u;
    }
    if (baseClipIdx < doc.clips.size()) {
        (void)EvaluateClipPoseInternal(doc, baseClipIdx, baseTimeSec, inst.dir32, baseFlipX, baseStateName, inst.evaluatedPose);
    } else {
        inst.evaluatedPose = Anim2DEvaluatedPose{};
        ResolveClipSockets(doc, nullptr, 0u, 0u, false, inst.evaluatedPose.sockets);
    }

    // Initialize Part Tree from doc.parts
    auto initPartsFromDoc = [&](float defaultSeqTimeSec) {
        inst.evaluatedPose.parts.clear();
        if (doc.parts.empty()) return;
        inst.evaluatedPose.parts.reserve(doc.parts.size());
        for (const auto& pt : doc.parts) {
            Anim2DEvaluatedPart ep{};
            ep.nameHash64 = HashName64(pt.name);
            ep.name = pt.name;
            ep.parentName = pt.parentName;
            ep.kind = pt.kind;
            ep.parentIndex = pt.compiledParentIdx;
            std::int32_t effDir = inst.dir32;
            if (pt.compiledDirParamIdx < inst.paramValues.size()) {
                effDir = static_cast<std::int32_t>(std::lround(inst.paramValues[pt.compiledDirParamIdx]));
            }
            ep.dir32 = ((effDir % 32) + 32) % 32;
            ep.visible = pt.visible;
            ep.localX = pt.x;
            ep.localY = pt.y;
            ep.rotationDeg = pt.rotationDeg;
            ep.scaleX = pt.scaleX;
            ep.scaleY = pt.scaleY;
            ep.sortingOrderOffset = pt.sortingOrderOffset;
            ep.pivotX = pt.pivotX;
            ep.pivotY = pt.pivotY;
            ep.worldWidth = pt.worldWidth;
            ep.worldHeight = pt.worldHeight;
            ep.sliceName = pt.defaultSliceName;

            const std::string_view effMat = !pt.materialName.empty()
                ? std::string_view(pt.materialName)
                : std::string_view(doc.defaultMaterial);
            ApplyMaterialToEvaluatedPart(doc, effMat, ep);

            bool anchorMirror = false;
            if (!pt.dirAnchors.empty()) {
                (void)ResolvePartDirAnchor(
                    pt, ep.dir32, ep.localX, ep.localY, ep.rotationDeg, ep.sortingOrderOffset, anchorMirror);
                ep.mirrorX = anchorMirror;
            } else if (pt.dirMode != Anim2DDirectionMode::Single) {
                std::uint32_t slotDummy = 0u;
                bool dirMirror = false;
                Anim2DControllerAsset::MapDir32ToSlot(
                    pt.dirMode, ep.dir32, Anim2DControllerAsset::ExpectedDirSlotCount(pt.dirMode), slotDummy, dirMirror);
                ep.mirrorX = dirMirror;
                ep.flipX = dirMirror;
                if (dirMirror && pt.inheritFlipX) {
                    ep.localX = -ep.localX;
                    ep.rotationDeg = -ep.rotationDeg;
                }
            }

            if (pt.compiledDefaultSeqIdx < pt.spriteFrames.size()) {
                SampleSpriteFramesSeqToPart(
                    doc, pt, pt.spriteFrames[pt.compiledDefaultSeqIdx], defaultSeqTimeSec, ep.dir32, ep);
            }
            inst.evaluatedPose.parts.push_back(std::move(ep));
        }
    };

    auto applyClipToParts = [&](std::uint32_t layerIdx, const Anim2DClipDef& clip, float clipTimeSec, bool forceMirrorX, bool useLayerMask) {
        if (inst.evaluatedPose.parts.empty()) return;
        bool fin = false;
        const float wrappedT = WrapClipTime(clip, clipTimeSec, fin);

        for (const auto& ptTr : clip.partTracks) {
            const std::uint32_t pi = ptTr.compiledPartIdx;
            if (pi >= inst.evaluatedPose.parts.size() || pi >= doc.parts.size()) continue;
            if (useLayerMask && !doc.LayerAffectsPart(layerIdx, doc.parts[pi].name)) continue;

            const auto& ptDef = doc.parts[pi];
            auto& ep = inst.evaluatedPose.parts[pi];
            const bool inSpan = (wrappedT + 1e-5f >= ptTr.startTimeSec) &&
                                (ptTr.endTimeSec < 0.0f || wrappedT <= ptTr.endTimeSec + 1e-5f);

            std::string activeSeq = ptTr.spriteSeqName;
            bool vis = ep.visible;
            if (ptTr.hasVisible) {
                vis = inSpan ? ptTr.visible : false;
            }
            float offX = inSpan ? ptTr.offsetX : 0.0f;
            float offY = inSpan ? ptTr.offsetY : 0.0f;
            float offRot = inSpan ? ptTr.rotationDeg : 0.0f;
            float offSx = inSpan ? ptTr.scaleX : 1.0f;
            float offSy = inSpan ? ptTr.scaleY : 1.0f;
            std::int32_t offOrd = inSpan ? ptTr.sortingOrderOffset : 0;

            for (const auto& pk : ptTr.keys) {
                if (pk.timeSec <= wrappedT + 1e-5f) {
                    if (pk.hasVisible) vis = pk.visible;
                    if (pk.hasPos) { offX = pk.x; offY = pk.y; }
                    if (pk.hasRot) offRot = pk.rotationDeg;
                    if (!pk.seqName.empty()) activeSeq = pk.seqName;
                }
            }

            ep.visible = vis;
            ep.localX += (ep.mirrorX && ptDef.inheritFlipX) ? -offX : offX;
            ep.localY += offY;
            ep.rotationDeg += (ep.mirrorX && ptDef.inheritFlipX) ? -offRot : offRot;
            ep.scaleX *= offSx;
            ep.scaleY *= offSy;
            ep.sortingOrderOffset += offOrd;

            if (inSpan && !activeSeq.empty()) {
                const auto sit = ptDef.seqIndexByHash.find(HashName64(activeSeq));
                if (sit != ptDef.seqIndexByHash.end() && sit->second < ptDef.spriteFrames.size()) {
                    SampleSpriteFramesSeqToPart(
                        doc, ptDef, ptDef.spriteFrames[sit->second], wrappedT - ptTr.startTimeSec, ep.dir32, ep);
                }
            }
            if (forceMirrorX) {
                ep.flipX = !ep.flipX;
            }
        }

        // If a masked layer > 0 plays a simple clip without partTracks, map its frames onto masked parts
        if (useLayerMask && clip.partTracks.empty() && !clip.frames.empty() && layerIdx < doc.layers.size() &&
            !doc.layers[layerIdx].compiledPartMaskHashes.empty()) {
            Anim2DEvaluatedPose tmp{};
            if (EvaluateClipPoseInternal(doc, doc.FindClipIndex(clip.name), clipTimeSec, inst.dir32, forceMirrorX, clip.name, tmp)) {
                for (std::size_t pi = 0u; pi < inst.evaluatedPose.parts.size(); ++pi) {
                    auto& ep = inst.evaluatedPose.parts[pi];
                    if (!doc.LayerAffectsPart(layerIdx, ep.name)) continue;
                    if (ep.kind == Anim2DPartKind::Sprite || ep.kind == Anim2DPartKind::AnimatedSprite) {
                        ep.sliceName = tmp.sliceName;
                        ep.frameIndex = tmp.frameIndex;
                        ep.flipX = tmp.flipX;
                        ep.flipY = tmp.flipY;
                        ep.pivotX = tmp.pivotX;
                        ep.pivotY = tmp.pivotY;
                        if (tmp.worldWidth > 0.0f) ep.worldWidth = tmp.worldWidth;
                        if (tmp.worldHeight > 0.0f) ep.worldHeight = tmp.worldHeight;
                        ep.baseColorPath = tmp.baseColorPath;
                        ep.normalMapPath = tmp.normalMapPath;
                        ep.emissiveMapPath = tmp.emissiveMapPath;
                        ep.maskMapPath = tmp.maskMapPath;
                        ep.packedSpriteMaps = tmp.packedSpriteMaps;
                        ep.lit2D = tmp.lit2D;
                        ep.useMaskTint = tmp.useMaskTint;
                        ep.blendMode = tmp.blendMode;
                    }
                }
            }
        }
    };

    initPartsFromDoc(baseTimeSec);
    if (baseClipIdx < doc.clips.size()) {
        applyClipToParts(0u, doc.clips[baseClipIdx], baseTimeSec, baseFlipX, false);
    }

    // Compose dynamic N Layers (li = 1 .. layers.size()-1)
    for (std::size_t li = 1u; li < inst.layers.size() && li < doc.layers.size(); ++li) {
        const auto& layDef = doc.layers[li];
        if (!layDef.enabled || layDef.defaultWeight <= 0.01f) continue;

        std::uint32_t ovClipIdx = kInvalidIndex;
        bool ovFlipX = false;
        float ovTimeSec = 0.0f;
        std::string_view ovStateName;
        resolveLayerClip(li, ovClipIdx, ovFlipX, ovTimeSec, ovStateName);
        if (ovClipIdx >= doc.clips.size()) continue;

        const bool hasPartMask = !layDef.compiledPartMaskHashes.empty();
        if (hasPartMask) {
            applyClipToParts(static_cast<std::uint32_t>(li), doc.clips[ovClipIdx], ovTimeSec, ovFlipX, true);
            inst.evaluatedPose.overlayActive = true;
            if (inst.evaluatedPose.overlayStateName.empty()) {
                inst.evaluatedPose.overlayStateName = std::string(ovStateName);
                inst.evaluatedPose.overlayClipName = doc.clips[ovClipIdx].name;
            }
            continue;
        }

        // Legacy unmasked Layer composition (preserves Layer 1 Override / Additive behavior)
        Anim2DEvaluatedPose ovPose{};
        if (EvaluateClipPoseInternal(doc, ovClipIdx, ovTimeSec, inst.dir32, ovFlipX, ovStateName, ovPose)) {
            applyClipToParts(static_cast<std::uint32_t>(li), doc.clips[ovClipIdx], ovTimeSec, ovFlipX, false);
            inst.evaluatedPose.overlayActive = true;
            inst.evaluatedPose.overlayStateName = std::string(ovStateName);
            inst.evaluatedPose.overlayClipName = ovPose.clipName;

            auto mergeSockets = [&](bool overwriteExisting) {
                for (const auto& osk : ovPose.sockets) {
                    bool replaced = false;
                    for (auto& bsk : inst.evaluatedPose.sockets) {
                        if (bsk.nameHash64 == osk.nameHash64) {
                            if (overwriteExisting) bsk = osk;
                            replaced = true;
                            break;
                        }
                    }
                    if (!replaced) {
                        inst.evaluatedPose.sockets.push_back(osk);
                    }
                }
            };

            if (layDef.blendMode == Anim2DLayerBlendMode::Override && layDef.defaultWeight >= 0.5f) {
                inst.evaluatedPose.clipIndex = ovPose.clipIndex;
                inst.evaluatedPose.frameIndex = ovPose.frameIndex;
                inst.evaluatedPose.dirSlotIndex = ovPose.dirSlotIndex;
                inst.evaluatedPose.mirrorX = ovPose.mirrorX;
                inst.evaluatedPose.flipX = ovPose.flipX;
                inst.evaluatedPose.flipY = ovPose.flipY;
                inst.evaluatedPose.clipTimeSec = ovPose.clipTimeSec;
                inst.evaluatedPose.clipDurationSec = ovPose.clipDurationSec;
                inst.evaluatedPose.pivotX = ovPose.pivotX;
                inst.evaluatedPose.pivotY = ovPose.pivotY;
                inst.evaluatedPose.worldWidth = ovPose.worldWidth;
                inst.evaluatedPose.worldHeight = ovPose.worldHeight;
                inst.evaluatedPose.clipName = ovPose.clipName;
                inst.evaluatedPose.sliceName = ovPose.sliceName;
                inst.evaluatedPose.baseColorPath = ovPose.baseColorPath;
                inst.evaluatedPose.normalMapPath = ovPose.normalMapPath;
                inst.evaluatedPose.emissiveMapPath = ovPose.emissiveMapPath;
                inst.evaluatedPose.maskMapPath = ovPose.maskMapPath;
                inst.evaluatedPose.packedSpriteMaps = ovPose.packedSpriteMaps;
                inst.evaluatedPose.lit2D = ovPose.lit2D;
                inst.evaluatedPose.useMaskTint = ovPose.useMaskTint;
                inst.evaluatedPose.blendMode = ovPose.blendMode;
                mergeSockets(true);
                for (auto& eo : ovPose.activeOverlays) {
                    inst.evaluatedPose.activeOverlays.push_back(std::move(eo));
                }
            } else {
                mergeSockets(false);
                for (auto& eo : ovPose.activeOverlays) {
                    inst.evaluatedPose.activeOverlays.push_back(std::move(eo));
                }
                if (ovPose.activeOverlays.empty() && !ovPose.sliceName.empty()) {
                    Anim2DEvaluatedOverlay synth{};
                    synth.name = ovPose.clipName;
                    synth.texturePath = ovPose.baseColorPath;
                    synth.sliceName = ovPose.sliceName;
                    synth.width = (ovPose.worldWidth > 0.01f) ? ovPose.worldWidth : 1.0f;
                    synth.height = (ovPose.worldHeight > 0.01f) ? ovPose.worldHeight : 1.0f;
                    synth.sortingOrderOffset = 2;
                    synth.blendMode = ovPose.blendMode;
                    synth.flipX = ovPose.flipX;
                    inst.evaluatedPose.activeOverlays.push_back(std::move(synth));
                }
            }
        }
    }

    // Propagate Part Tree parent -> child transforms and expose Socket parts into evaluatedPose.sockets
    const std::size_t partCount = inst.evaluatedPose.parts.size();
    if (partCount > 0u) {
        std::vector<std::uint8_t> resolved(partCount, 0u);
        for (std::size_t pass = 0u; pass < partCount; ++pass) {
            bool anyProgress = false;
            for (std::size_t pi = 0u; pi < partCount; ++pi) {
                if (resolved[pi] != 0u) continue;
                auto& ep = inst.evaluatedPose.parts[pi];
                if (ep.parentIndex == kInvalidIndex || ep.parentIndex >= partCount || ep.parentIndex == pi) {
                    ep.worldX = ep.localX;
                    ep.worldY = ep.localY;
                    ep.worldRotationDeg = ep.rotationDeg;
                    ep.worldScaleX = ep.scaleX;
                    ep.worldScaleY = ep.scaleY;
                    resolved[pi] = 1u;
                    anyProgress = true;
                } else if (resolved[ep.parentIndex] != 0u) {
                    const auto& par = inst.evaluatedPose.parts[ep.parentIndex];
                    const float pr = par.worldRotationDeg * kDegToRad;
                    const float c = std::cos(pr);
                    const float s = std::sin(pr);
                    const float sx = ep.localX * par.worldScaleX;
                    const float sy = ep.localY * par.worldScaleY;
                    ep.worldX = par.worldX + (sx * c - sy * s);
                    ep.worldY = par.worldY + (sx * s + sy * c);
                    ep.worldRotationDeg = par.worldRotationDeg + ep.rotationDeg;
                    ep.worldScaleX = par.worldScaleX * ep.scaleX;
                    ep.worldScaleY = par.worldScaleY * ep.scaleY;
                    ep.visible = par.visible && ep.visible;
                    ep.sortingOrderOffset = par.sortingOrderOffset + ep.sortingOrderOffset;
                    resolved[pi] = 1u;
                    anyProgress = true;
                }
            }
            if (!anyProgress) break;
        }
        // Fallback for any cycle
        for (std::size_t pi = 0u; pi < partCount; ++pi) {
            if (resolved[pi] == 0u) {
                auto& ep = inst.evaluatedPose.parts[pi];
                ep.worldX = ep.localX;
                ep.worldY = ep.localY;
                ep.worldRotationDeg = ep.rotationDeg;
                ep.worldScaleX = ep.scaleX;
                ep.worldScaleY = ep.scaleY;
            }
        }

        // Mirror Socket parts into evaluatedPose.sockets so SocketMount & FindEvaluatedSocket work seamlessly
        for (const auto& ep : inst.evaluatedPose.parts) {
            if (ep.kind != Anim2DPartKind::Socket) continue;
            Anim2DEvaluatedSocket* targetSk = nullptr;
            for (auto& existing : inst.evaluatedPose.sockets) {
                if (existing.nameHash64 == ep.nameHash64) {
                    targetSk = &existing;
                    break;
                }
            }
            if (!targetSk) {
                inst.evaluatedPose.sockets.emplace_back();
                targetSk = &inst.evaluatedPose.sockets.back();
                targetSk->nameHash64 = ep.nameHash64;
                targetSk->name = ep.name;
            }
            targetSk->localX = ep.worldX;
            targetSk->localY = ep.worldY;
            targetSk->rotationDeg = ep.worldRotationDeg;
            targetSk->scaleX = ep.worldScaleX;
            targetSk->scaleY = ep.worldScaleY;
            targetSk->sortingOrderOffset = ep.sortingOrderOffset;
            targetSk->visible = ep.visible;
            targetSk->flipX = ep.flipX;
        }
    }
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
            st.weight = doc.layers[li].defaultWeight;
            if (st.currentStateIndex < doc.layers[li].states.size()) {
                const auto& stDef = doc.layers[li].states[st.currentStateIndex];
                st.currentStateName = stDef.name;
                std::uint32_t rClip = kInvalidIndex;
                bool rFlip = false;
                ResolveStateClipAndFlip(doc, inst->paramValues, stDef, rClip, rFlip);
                if (rClip < doc.clips.size()) {
                    st.resolvedClipName = doc.clips[rClip].name;
                }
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
    const auto& doc = *inst->asset;
    const float cs = std::cos(entityRotRad);
    const float sn = std::sin(entityRotRad);

    auto collectOne = [&](const Anim2DColliderDef& c, float clipTime, bool mirrorX) {
        if (!c.visible) return;
        if (clipTime + 1e-5f < c.startTimeSec) return;
        if (c.endTimeSec >= 0.0f && clipTime > c.endTimeSec + 1e-5f) return;

        float lx = c.offsetX;
        float ly = c.offsetY;
        float lrotDeg = c.rotationDeg;
        if (!c.socketName.empty()) {
            Anim2DEvaluatedSocket sk{};
            if (FindEvaluatedSocket(handle, c.socketName, sk)) {
                if (!sk.visible) return;
                lx = sk.localX + c.offsetX;
                ly = sk.localY + c.offsetY;
                lrotDeg += sk.rotationDeg;
            }
        }
        if (mirrorX) {
            lx = -lx;
            lrotDeg = -lrotDeg;
        }
        const float sx = lx * entityScaleX;
        const float sy = ly * entityScaleY;
        Anim2DWorldCollider wc{};
        wc.name = c.name;
        wc.shape = c.shape;
        wc.role = c.role;
        wc.layerMask = c.layerMask;
        wc.centerX = entityWorldX + (sx * cs - sy * sn);
        wc.centerY = entityWorldY + (sx * sn + sy * cs);
        wc.rotationRad = entityRotRad + lrotDeg * kDegToRad;
        wc.halfW = std::max(0.01f, c.halfW * std::fabs(entityScaleX));
        wc.halfH = std::max(0.01f, c.halfH * std::fabs(entityScaleY));
        outColliders.push_back(std::move(wc));
    };

    for (const auto& c : doc.defaultColliders) {
        collectOne(c, inst->evaluatedPose.clipTimeSec, inst->evaluatedPose.mirrorX);
    }

    const std::uint32_t baseCi = inst->evaluatedPose.clipIndex;
    if (baseCi < doc.clips.size()) {
        for (const auto& c : doc.clips[baseCi].colliders) {
            collectOne(c, inst->evaluatedPose.clipTimeSec, inst->evaluatedPose.mirrorX);
        }
    }

    // Also collect active Overlay layer clip colliders when Overlay is active in Additive mode
    if (inst->layers.size() > 1u && doc.layers.size() > 1u &&
        doc.layers[1].enabled && doc.layers[1].defaultWeight > 0.01f &&
        doc.layers[1].blendMode == Anim2DLayerBlendMode::Additive) {
        const auto& ovLr = inst->layers[1];
        if (ovLr.currentStateIdx < doc.layers[1].states.size()) {
            std::uint32_t ovCi = kInvalidIndex;
            bool ovFlip = false;
            ResolveStateClipAndFlip(doc, inst->paramValues, doc.layers[1].states[ovLr.currentStateIdx], ovCi, ovFlip);
            if (ovCi < doc.clips.size() && ovCi != baseCi) {
                bool dummyFin = false;
                const float ovTime = WrapClipTime(doc.clips[ovCi], ovLr.stateTimeSec, dummyFin);
                for (const auto& c : doc.clips[ovCi].colliders) {
                    collectOne(c, ovTime, ovFlip);
                }
            }
        }
    }

    // Collect active Collision2D (Hitbox) nodes from the Godot-style Part Tree
    for (std::size_t pi = 0u; pi < doc.parts.size() && pi < inst->evaluatedPose.parts.size(); ++pi) {
        const auto& ptDef = doc.parts[pi];
        const auto& ep = inst->evaluatedPose.parts[pi];
        if (ptDef.kind != Anim2DPartKind::Hitbox || ptDef.disabled || !ep.visible) continue;
        const float cs = std::cos(entityRotRad);
        const float sn = std::sin(entityRotRad);
        const float sx = ep.worldX * entityScaleX;
        const float sy = ep.worldY * entityScaleY;
        Anim2DWorldCollider wc{};
        wc.name = ptDef.name;
        wc.shape = ptDef.colliderShape;
        wc.role = ptDef.colliderRole;
        wc.layerMask = ptDef.layerMask;
        wc.centerX = entityWorldX + (sx * cs - sy * sn);
        wc.centerY = entityWorldY + (sx * sn + sy * cs);
        wc.rotationRad = entityRotRad + ep.worldRotationDeg * kDegToRad;
        wc.halfW = std::max(0.01f, ptDef.halfW * std::fabs(entityScaleX * ep.worldScaleX));
        wc.halfH = std::max(0.01f, ptDef.halfH * std::fabs(entityScaleY * ep.worldScaleY));
        outColliders.push_back(std::move(wc));
    }
}

} // namespace aero_engine::anim2d
