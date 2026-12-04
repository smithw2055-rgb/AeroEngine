#pragma once

#include "aero_engine/runtime/EngineWorld.hpp"
#include "aero_engine/world/SceneDocument.hpp"
#include "realscript/text/AssetGuid.h"

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace aero_engine {

enum class KeyframeInterpMode : std::uint8_t {
    Linear = 0,
    Step = 1,
    CubicBezier = 2,
};

struct FloatKeyframe {
    double time = 0.0;
    float value = 0.0f;
    float outTangent = 0.0f;
    float inTangent = 0.0f;
    KeyframeInterpMode mode = KeyframeInterpMode::Linear;
};

struct FloatCurveTrack {
    std::uint64_t targetEntityId = 0;
    std::string componentPropPath; // e.g. "Transform/Position.X"
    std::vector<FloatKeyframe> keys;

    [[nodiscard]] float Evaluate(double time) const noexcept;
};

struct SpriteFrameKey {
    double time = 0.0;
    std::string spritePath;
};

struct SpriteSequenceTrack {
    std::uint64_t targetEntityId = 0;
    std::vector<SpriteFrameKey> keys;

    [[nodiscard]] std::string Evaluate(double time) const;
};

struct HitboxWindowKey {
    double startTime = 0.0;
    double endTime = 0.1;
    bool active = true;
};

struct HitboxToggleTrack {
    std::uint64_t targetEntityId = 0;
    std::vector<HitboxWindowKey> windows;

    [[nodiscard]] bool Evaluate(double time) const noexcept;
};

struct ScriptEventKey {
    double time = 0.0;
    std::uint64_t targetEntityId = 0;
    std::string scriptTypeName;
    std::string methodName;
    std::string stringArg;
};

class SequencerClip {
public:
    SequencerClip();

    [[nodiscard]] realscript::text::AssetGuid Guid() const noexcept { return guid_; }
    void SetGuid(realscript::text::AssetGuid g) noexcept { guid_ = g; }

    [[nodiscard]] const std::string& Name() const noexcept { return name_; }
    void SetName(std::string n) { name_ = std::move(n); }

    [[nodiscard]] double Duration() const noexcept { return duration_; }
    void SetDuration(double d) noexcept { duration_ = d > 0.001 ? d : 0.001; }

    [[nodiscard]] bool Looping() const noexcept { return looping_; }
    void SetLooping(bool l) noexcept { looping_ = l; }

    std::vector<FloatCurveTrack> floatTracks;
    std::vector<SpriteSequenceTrack> spriteTracks;
    std::vector<HitboxToggleTrack> hitboxTracks;
    std::vector<ScriptEventKey> eventKeys;

    [[nodiscard]] std::string SerializeToText() const;
    [[nodiscard]] bool ParseFromText(std::string_view text, std::string* outError = nullptr);

private:
    realscript::text::AssetGuid guid_{};
    std::string name_ = "UntitledClip";
    double duration_ = 2.0;
    bool looping_ = false;
};

class SequencerPlayer {
public:
    void SetClip(const SequencerClip* clip) noexcept;
    void Play() noexcept { playing_ = true; }
    void Pause() noexcept { playing_ = false; }
    void Stop() noexcept { playing_ = false; currentTime_ = 0.0; }
    void Seek(double timeSeconds, SceneDocument* editDoc = nullptr, EngineWorld* liveWorld = nullptr);

    // Advances playback, evaluates Bezier curves / sprite frames / hitbox toggles, and fires crossed script events!
    std::size_t Advance(
        double deltaSeconds,
        SceneDocument* editDoc,
        EngineWorld* liveWorld,
        std::vector<std::string>* outFiredEventNames = nullptr);

    [[nodiscard]] double CurrentTime() const noexcept { return currentTime_; }
    [[nodiscard]] bool IsPlaying() const noexcept { return playing_; }

private:
    void ApplySampleAtTime(double t, SceneDocument* editDoc, EngineWorld* liveWorld);

    const SequencerClip* clip_ = nullptr;
    double currentTime_ = 0.0;
    bool playing_ = false;
};

} // namespace aero_engine
