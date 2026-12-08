#pragma once

#include "aero_engine/world/SceneDocument.hpp"

#include <algorithm>
#include <charconv>
#include <cstdio>
#include <cmath>
#include <type_traits>
#include <utility>

namespace aero_engine::scene_animation {
namespace detail {

template <typename T>
[[nodiscard]] bool ParseNumber(std::string_view text, T& value) {
    const auto start = text.find_first_not_of(" \t\r\n");
    if (start == std::string_view::npos) return false;
    text = text.substr(start, text.find_last_not_of(" \t\r\n") - start + 1u);
    if (text.front() == '+') text.remove_prefix(1u);
    const auto* end = text.data() + text.size();
    const auto result = std::from_chars(text.data(), end, value);
    if (result.ec != std::errc{} || result.ptr != end) return false;
    if constexpr (std::is_floating_point_v<T>) return std::isfinite(value);
    return true;
}

[[nodiscard]] inline std::string FormatFloat4(double value) {
    char buffer[64]{};
    std::snprintf(buffer, sizeof(buffer), "%.4f", value);
    return buffer;
}

} // namespace detail

inline std::vector<AnimatedSprite2DSequence> ParseSequences(std::string_view spriteFramesSpec) {
    std::vector<AnimatedSprite2DSequence> out;
    if (spriteFramesSpec.empty()) return out;
    std::size_t pos = 0u;
    while (pos <= spriteFramesSpec.size()) {
        std::size_t sep = spriteFramesSpec.find(";;", pos);
        const std::string_view block = (sep == std::string_view::npos)
            ? std::string_view(spriteFramesSpec).substr(pos)
            : std::string_view(spriteFramesSpec).substr(pos, sep - pos);
        pos = (sep == std::string_view::npos) ? (spriteFramesSpec.size() + 1u) : (sep + 2u);
        if (block.empty()) continue;

        AnimatedSprite2DSequence seq{};
        std::size_t sPos = 0u;
        bool hasSeqHdr = false;
        while (sPos <= block.size()) {
            const std::size_t semi = block.find(';', sPos);
            const std::string_view part = (semi == std::string_view::npos)
                ? block.substr(sPos)
                : block.substr(sPos, semi - sPos);
            sPos = (semi == std::string_view::npos) ? (block.size() + 1u) : (semi + 1u);
            if (part.rfind("seq:", 0) == 0) {
                hasSeqHdr = true;
                const std::string_view rest = part.substr(4u);
                std::vector<std::string_view> tok;
                std::size_t p = 0u;
                while (p <= rest.size()) {
                    const std::size_t b = rest.find('|', p);
                    tok.push_back(b == std::string_view::npos ? rest.substr(p) : rest.substr(p, b - p));
                    if (b == std::string_view::npos) break;
                    p = b + 1u;
                }
                if (!tok.empty() && !tok[0].empty()) seq.name = std::string(tok[0]);
                if (tok.size() >= 2u) { double fv = 12.0; if (detail::ParseNumber(tok[1], fv)) seq.fps = static_cast<float>(std::max(0.1, fv)); }
                if (tok.size() >= 3u) { std::int64_t iv = 1; if (detail::ParseNumber(tok[2], iv)) seq.loopMode = std::clamp(static_cast<int>(iv), 0, 2); }
                if (tok.size() >= 4u) { std::int64_t iv = 0; if (detail::ParseNumber(tok[3], iv)) seq.dirMode = std::clamp(static_cast<int>(iv), 0, 5); }
            } else if (part.rfind("f:", 0) == 0) {
                const std::string_view rest = part.substr(2u);
                std::vector<std::string_view> tok;
                std::size_t p = 0u;
                while (p <= rest.size()) {
                    const std::size_t b = rest.find('|', p);
                    tok.push_back(b == std::string_view::npos ? rest.substr(p) : rest.substr(p, b - p));
                    if (b == std::string_view::npos) break;
                    p = b + 1u;
                }
                AnimatedSprite2DFrameItem fr{};
                if (!tok.empty()) fr.sliceName = std::string(tok[0]);
                if (tok.size() >= 2u) { double fv = 1.0; if (detail::ParseNumber(tok[1], fv)) fr.durationScale = static_cast<float>(std::max(0.05, fv)); }
                if (tok.size() >= 3u) fr.flipX = (tok[2] == "1" || tok[2] == "true");
                if (tok.size() >= 4u) fr.flipY = (tok[3] == "1" || tok[3] == "true");
                if (tok.size() >= 5u) fr.atlasPathOverride = std::string(tok[4]);
                seq.frames.push_back(std::move(fr));
            }
        }
        if (hasSeqHdr || !seq.frames.empty()) {
            out.push_back(std::move(seq));
        }
    }
    return out;
}

inline std::string SerializeSequences(const std::vector<AnimatedSprite2DSequence>& seqs) {
    std::string out;
    for (std::size_t si = 0u; si < seqs.size(); ++si) {
        if (si > 0u) out += ";;";
        const auto& s = seqs[si];
        out += "seq:" + s.name + "|" + detail::FormatFloat4(s.fps) + "|" + std::to_string(s.loopMode) + "|" + std::to_string(s.dirMode);
        for (const auto& f : s.frames) {
            out += ";f:" + f.sliceName + "|" + detail::FormatFloat4(f.durationScale) + "|" +
                   (f.flipX ? "1" : "0") + "|" + (f.flipY ? "1" : "0");
            if (!f.atlasPathOverride.empty()) out += "|" + f.atlasPathOverride;
        }
    }
    return out;
}

inline std::vector<AnimationPlayerClip> ParseClips(std::string_view animationsSpec) {
    std::vector<AnimationPlayerClip> out;
    if (animationsSpec.empty()) return out;
    std::size_t pos = 0u;
    while (pos <= animationsSpec.size()) {
        std::size_t sep = animationsSpec.find(";;", pos);
        const std::string_view block = (sep == std::string_view::npos)
            ? std::string_view(animationsSpec).substr(pos)
            : std::string_view(animationsSpec).substr(pos, sep - pos);
        pos = (sep == std::string_view::npos) ? (animationsSpec.size() + 1u) : (sep + 2u);
        if (block.empty()) continue;

        AnimationPlayerClip clip{};
        bool hasHdr = false;
        std::size_t sPos = 0u;
        while (sPos <= block.size()) {
            const std::size_t semi = block.find(';', sPos);
            const std::string_view part = (semi == std::string_view::npos)
                ? block.substr(sPos)
                : block.substr(sPos, semi - sPos);
            sPos = (semi == std::string_view::npos) ? (block.size() + 1u) : (semi + 1u);
            if (part.rfind("clip:", 0) == 0) {
                hasHdr = true;
                const std::string_view rest = part.substr(5u);
                std::vector<std::string_view> tok;
                std::size_t p = 0u;
                while (p <= rest.size()) {
                    const std::size_t b = rest.find('|', p);
                    tok.push_back(b == std::string_view::npos ? rest.substr(p) : rest.substr(p, b - p));
                    if (b == std::string_view::npos) break;
                    p = b + 1u;
                }
                if (!tok.empty() && !tok[0].empty()) clip.name = std::string(tok[0]);
                if (tok.size() >= 2u) { double fv = 1.0; if (detail::ParseNumber(tok[1], fv)) clip.durationSec = static_cast<float>(std::max(0.01, fv)); }
                if (tok.size() >= 3u) { std::int64_t iv = 1; if (detail::ParseNumber(tok[2], iv)) clip.loopMode = std::clamp(static_cast<int>(iv), 0, 2); }
            } else if (part.rfind("trk:", 0) == 0) {
                const std::string_view rest = part.substr(4u);
                const std::size_t bar = rest.find('|');
                const std::string_view targetSv = (bar == std::string_view::npos) ? rest : rest.substr(0u, bar);
                const std::string_view keysSv = (bar == std::string_view::npos) ? std::string_view{} : rest.substr(bar + 1u);
                const std::size_t colon = targetSv.find(':');
                if (colon == std::string_view::npos) continue;
                AnimationPlayerTrack trk{};
                trk.nodePath = std::string(targetSv.substr(0u, colon));
                trk.propPath = std::string(targetSv.substr(colon + 1u));
                std::size_t kp = 0u;
                while (kp <= keysSv.size() && !keysSv.empty()) {
                    std::size_t cm = keysSv.find(',', kp);
                    // A comma inside a vector value is part of the key unless it starts another time=value pair.
                    while (cm != std::string_view::npos) {
                        const std::size_t separator = keysSv.find_first_of(",=", cm + 1u);
                        double nextTime = 0.0;
                        if (separator != std::string_view::npos && keysSv[separator] == '=' &&
                            detail::ParseNumber(keysSv.substr(cm + 1u, separator - cm - 1u), nextTime)) break;
                        cm = keysSv.find(',', cm + 1u);
                    }
                    const std::string_view kv = (cm == std::string_view::npos) ? keysSv.substr(kp) : keysSv.substr(kp, cm - kp);
                    kp = (cm == std::string_view::npos) ? (keysSv.size() + 1u) : (cm + 1u);
                    const std::size_t eq = kv.find('=');
                    if (eq == std::string_view::npos) continue;
                    double t = 0.0;
                    if (detail::ParseNumber(kv.substr(0u, eq), t)) {
                        trk.keys.push_back(AnimationPlayerTrackKey{static_cast<float>(std::max(0.0, t)), std::string(kv.substr(eq + 1u))});
                    }
                }
                clip.tracks.push_back(std::move(trk));
            }
        }
        if (hasHdr) out.push_back(std::move(clip));
    }
    return out;
}

inline std::string SerializeClips(const std::vector<AnimationPlayerClip>& clips) {
    std::string out;
    for (std::size_t ci = 0u; ci < clips.size(); ++ci) {
        if (ci > 0u) out += ";;";
        const auto& c = clips[ci];
        out += "clip:" + c.name + "|" + detail::FormatFloat4(c.durationSec) + "|" + std::to_string(c.loopMode);
        for (const auto& t : c.tracks) {
            out += ";trk:" + t.nodePath + ":" + t.propPath + "|";
            for (std::size_t ki = 0u; ki < t.keys.size(); ++ki) {
                if (ki > 0u) out += ",";
                out += detail::FormatFloat4(t.keys[ki].timeSec) + "=" + t.keys[ki].value;
            }
        }
    }
    return out;
}

} // namespace aero_engine::scene_animation
