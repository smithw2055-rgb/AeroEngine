#include "aero_engine/anim/Sequencer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace aero_engine {

namespace {

[[nodiscard]] std::string_view TrimSeq(std::string_view s) noexcept {
    while (!s.empty() && (s.front() == ' ' || s.front() == '\t' || s.front() == '\r' || s.front() == '\n')) s.remove_prefix(1);
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r' || s.back() == '\n')) s.remove_suffix(1);
    return s;
}

[[nodiscard]] std::string ExtractQuoted(std::string_view line, std::string_view key) {
    const std::string pat = std::string(key) + "=\"";
    const std::size_t p = line.find(pat);
    if (p == std::string_view::npos) return {};
    const std::size_t s = p + pat.size();
    const std::size_t e = line.find('"', s);
    return e == std::string_view::npos ? std::string{} : std::string(line.substr(s, e - s));
}

[[nodiscard]] double ExtractNum(std::string_view line, std::string_view key, double defVal = 0.0) {
    const std::string pat = std::string(key) + "=";
    const std::size_t p = line.find(pat);
    if (p == std::string_view::npos) return defVal;
    std::string_view rest = line.substr(p + pat.size());
    const std::size_t sp = rest.find(' ');
    if (sp != std::string_view::npos) rest = rest.substr(0, sp);
    char buf[64]{};
    std::memcpy(buf, rest.data(), std::min<std::size_t>(rest.size(), 63u));
    return std::atof(buf);
}

} // namespace

float FloatCurveTrack::Evaluate(double time) const noexcept {
    if (keys.empty()) return 0.0f;
    if (time <= keys.front().time || keys.size() == 1u) return keys.front().value;
    if (time >= keys.back().time) return keys.back().value;

    for (std::size_t i = 0; i + 1 < keys.size(); ++i) {
        const FloatKeyframe& k0 = keys[i];
        const FloatKeyframe& k1 = keys[i + 1];
        if (time >= k0.time && time <= k1.time) {
            if (k0.mode == KeyframeInterpMode::Step) {
                return k0.value;
            }
            const double span = k1.time - k0.time;
            if (span <= 1e-9) return k1.value;
            const float u = static_cast<float>((time - k0.time) / span);
            if (k0.mode == KeyframeInterpMode::Linear) {
                return k0.value + (k1.value - k0.value) * u;
            }
            // Cubic Hermite / Bezier tangent interpolation
            const float u2 = u * u;
            const float u3 = u2 * u;
            const float dt = static_cast<float>(span);
            const float h00 = 2.0f * u3 - 3.0f * u2 + 1.0f;
            const float h10 = u3 - 2.0f * u2 + u;
            const float h01 = -2.0f * u3 + 3.0f * u2;
            const float h11 = u3 - u2;
            return h00 * k0.value + h10 * (k0.outTangent * dt) + h01 * k1.value + h11 * (k1.inTangent * dt);
        }
    }
    return keys.back().value;
}

std::string SpriteSequenceTrack::Evaluate(double time) const {
    if (keys.empty()) return {};
    std::string chosen = keys.front().spritePath;
    for (const auto& k : keys) {
        if (time >= k.time) chosen = k.spritePath;
        else break;
    }
    return chosen;
}

bool HitboxToggleTrack::Evaluate(double time) const noexcept {
    for (const auto& w : windows) {
        if (time >= w.startTime && time <= w.endTime) {
            return w.active;
        }
    }
    return false;
}

SequencerClip::SequencerClip() {
    guid_ = realscript::text::AssetGuid::fromCanonicalName("aseq", "UntitledClip");
}

std::string SequencerClip::SerializeToText() const {
    char hdr[256];
    std::snprintf(
        hdr, sizeof(hdr),
        "@aero-seq guid=%s name=\"%s\" duration=%.4f loop=%s\n",
        guid_.toString().c_str(),
        name_.c_str(),
        duration_,
        looping_ ? "true" : "false");
    std::string out = hdr;

    for (const auto& ft : floatTracks) {
        out += "\n[float_track entity=" + std::to_string(ft.targetEntityId) + " path=\"" + ft.componentPropPath + "\"]\n";
        for (const auto& k : ft.keys) {
            char line[192];
            std::snprintf(
                line, sizeof(line),
                "key t=%.4f v=%.4f in=%.4f out=%.4f mode=%d\n",
                k.time, k.value, k.inTangent, k.outTangent, static_cast<int>(k.mode));
            out += line;
        }
    }
    for (const auto& st : spriteTracks) {
        out += "\n[sprite_track entity=" + std::to_string(st.targetEntityId) + "]\n";
        for (const auto& k : st.keys) {
            char line[96];
            std::snprintf(line, sizeof(line), "frame t=%.4f ", k.time);
            out += std::string(line) + "sprite=\"" + k.spritePath + "\"\n";
        }
    }
    for (const auto& ht : hitboxTracks) {
        out += "\n[hitbox_track entity=" + std::to_string(ht.targetEntityId) + "]\n";
        for (const auto& w : ht.windows) {
            char line[128];
            std::snprintf(line, sizeof(line), "window start=%.4f end=%.4f active=%s\n",
                          w.startTime, w.endTime, w.active ? "true" : "false");
            out += line;
        }
    }
    if (!eventKeys.empty()) {
        out += "\n[event_track]\n";
        for (const auto& ev : eventKeys) {
            char line[96];
            std::snprintf(line, sizeof(line), "event t=%.4f entity=%llu ", ev.time, static_cast<unsigned long long>(ev.targetEntityId));
            out += std::string(line) + "type=\"" + ev.scriptTypeName + "\" method=\"" + ev.methodName + "\" arg=\"" + ev.stringArg + "\"\n";
        }
    }
    return out;
}

bool SequencerClip::ParseFromText(std::string_view text, std::string* outError) {
    floatTracks.clear();
    spriteTracks.clear();
    hitboxTracks.clear();
    eventKeys.clear();
    bool sawHdr = false;
    int activeSection = 0; // 1=float, 2=sprite, 3=hitbox, 4=event

    std::size_t pos = 0;
    while (pos <= text.size()) {
        const std::size_t nl = text.find('\n', pos);
        std::string_view line = nl == std::string_view::npos ? text.substr(pos) : text.substr(pos, nl - pos);
        pos = nl == std::string_view::npos ? text.size() + 1u : nl + 1u;
        line = TrimSeq(line);
        if (line.empty() || line.front() == '#') continue;

        if (line.rfind("@aero-seq", 0) == 0) {
            sawHdr = true;
            const std::size_t gp = line.find("guid=");
            if (gp != std::string_view::npos && gp + 41u <= line.size()) {
                if (auto g = realscript::text::AssetGuid::parse(line.substr(gp + 5u, 36u))) guid_ = *g;
            }
            name_ = ExtractQuoted(line, "name");
            duration_ = ExtractNum(line, "duration", 2.0);
            looping_ = (line.find("loop=true") != std::string_view::npos);
            continue;
        }
        if (line.rfind("[float_track", 0) == 0) {
            activeSection = 1;
            FloatCurveTrack tr{};
            tr.targetEntityId = static_cast<std::uint64_t>(ExtractNum(line, "entity", 0));
            tr.componentPropPath = ExtractQuoted(line, "path");
            floatTracks.push_back(std::move(tr));
            continue;
        }
        if (line.rfind("[sprite_track", 0) == 0) {
            activeSection = 2;
            SpriteSequenceTrack tr{};
            tr.targetEntityId = static_cast<std::uint64_t>(ExtractNum(line, "entity", 0));
            spriteTracks.push_back(std::move(tr));
            continue;
        }
        if (line.rfind("[hitbox_track", 0) == 0) {
            activeSection = 3;
            HitboxToggleTrack tr{};
            tr.targetEntityId = static_cast<std::uint64_t>(ExtractNum(line, "entity", 0));
            hitboxTracks.push_back(std::move(tr));
            continue;
        }
        if (line.rfind("[event_track", 0) == 0) {
            activeSection = 4;
            continue;
        }

        if (activeSection == 1 && !floatTracks.empty() && line.rfind("key ", 0) == 0) {
            FloatKeyframe k{};
            k.time = ExtractNum(line, "t", 0.0);
            k.value = static_cast<float>(ExtractNum(line, "v", 0.0));
            k.inTangent = static_cast<float>(ExtractNum(line, "in", 0.0));
            k.outTangent = static_cast<float>(ExtractNum(line, "out", 0.0));
            k.mode = static_cast<KeyframeInterpMode>(static_cast<int>(ExtractNum(line, "mode", 0.0)));
            floatTracks.back().keys.push_back(k);
        } else if (activeSection == 2 && !spriteTracks.empty() && line.rfind("frame ", 0) == 0) {
            SpriteFrameKey fk{};
            fk.time = ExtractNum(line, "t", 0.0);
            fk.spritePath = ExtractQuoted(line, "sprite");
            spriteTracks.back().keys.push_back(std::move(fk));
        } else if (activeSection == 3 && !hitboxTracks.empty() && line.rfind("window ", 0) == 0) {
            HitboxWindowKey wk{};
            wk.startTime = ExtractNum(line, "start", 0.0);
            wk.endTime = ExtractNum(line, "end", 0.1);
            wk.active = (line.find("active=true") != std::string_view::npos);
            hitboxTracks.back().windows.push_back(wk);
        } else if (activeSection == 4 && line.rfind("event ", 0) == 0) {
            ScriptEventKey ek{};
            ek.time = ExtractNum(line, "t", 0.0);
            ek.targetEntityId = static_cast<std::uint64_t>(ExtractNum(line, "entity", 0.0));
            ek.scriptTypeName = ExtractQuoted(line, "type");
            ek.methodName = ExtractQuoted(line, "method");
            ek.stringArg = ExtractQuoted(line, "arg");
            eventKeys.push_back(std::move(ek));
        }
    }
    if (!sawHdr) {
        if (outError) *outError = "Missing @aero-seq header";
        return false;
    }
    return true;
}

void SequencerPlayer::SetClip(const SequencerClip* clip) noexcept {
    clip_ = clip;
    currentTime_ = 0.0;
}

void SequencerPlayer::Seek(double timeSeconds, SceneDocument* editDoc, EngineWorld* liveWorld) {
    if (!clip_) return;
    currentTime_ = std::clamp(timeSeconds, 0.0, clip_->Duration());
    ApplySampleAtTime(currentTime_, editDoc, liveWorld);
}

void SequencerPlayer::ApplySampleAtTime(double t, SceneDocument* editDoc, EngineWorld* liveWorld) {
    if (!clip_) return;
    for (const auto& ft : clip_->floatTracks) {
        const float val = ft.Evaluate(t);
        const ScenePropertyValue propVal(static_cast<double>(val));
        if (editDoc) {
            if (auto* ent = editDoc->FindEntity(ft.targetEntityId)) {
                (void)SceneDocument::SetEntityProperty(*ent, ft.componentPropPath, propVal);
            }
        }
        if (liveWorld) {
            (void)liveWorld->SetLiveEntityProperty(ft.targetEntityId, ft.componentPropPath, propVal);
        }
    }
    for (const auto& st : clip_->spriteTracks) {
        const std::string sp = st.Evaluate(t);
        if (!sp.empty()) {
            if (editDoc) {
                if (auto* ent = editDoc->FindEntity(st.targetEntityId); ent && ent->sprite2D.has_value()) {
                    ent->sprite2D->texturePath = sp;
                }
            }
            if (liveWorld) {
                (void)liveWorld->SetLiveEntityProperty(st.targetEntityId, "Sprite2D/TexturePath", ScenePropertyValue(sp));
            }
        }
    }
    for (const auto& ht : clip_->hitboxTracks) {
        const bool hitOn = ht.Evaluate(t);
        if (editDoc) {
            if (auto* ent = editDoc->FindEntity(ht.targetEntityId); ent && ent->collision2D.has_value()) {
                ent->collision2D->disabled = !hitOn;
                ent->collision2D->isTrigger = !hitOn;
            }
        }
        if (liveWorld && liveWorld->SceneRuntime()) {
            const auto reid = liveWorld->LookupRuntimeEntity(ht.targetEntityId);
            if (reid != 0) {
                if (auto c2 = liveWorld->SceneRuntime()->getEntityCollider2D(reid)) {
                    c2->collisionMask = hitOn ? 0xFFFFFFFFu : 0u;
                    liveWorld->SceneRuntime()->setEntityCollider2D(reid, *c2);
                }
                if (auto c3 = liveWorld->SceneRuntime()->getEntityCollider3D(reid)) {
                    c3->collisionMask = hitOn ? 0xFFFFFFFFu : 0u;
                    liveWorld->SceneRuntime()->setEntityCollider3D(reid, *c3);
                }
            }
        }
    }
}

std::size_t SequencerPlayer::Advance(
    double deltaSeconds,
    SceneDocument* editDoc,
    EngineWorld* liveWorld,
    std::vector<std::string>* outFiredEventNames) {
    if (!clip_ || !playing_) return 0;
    const double prevTime = currentTime_;
    double nextTime = prevTime + deltaSeconds;
    const double dur = clip_->Duration();

    bool wrapped = false;
    if (nextTime >= dur) {
        if (clip_->Looping()) {
            nextTime = std::fmod(nextTime, dur);
            wrapped = true;
        } else {
            nextTime = dur;
            playing_ = false;
        }
    }
    currentTime_ = nextTime;
    ApplySampleAtTime(currentTime_, editDoc, liveWorld);

    std::size_t fired = 0;
    for (const auto& ev : clip_->eventKeys) {
        const bool crossed = wrapped
            ? (ev.time > prevTime || ev.time <= currentTime_)
            : (ev.time > prevTime && ev.time <= currentTime_);
        if (!crossed) continue;
        ++fired;
        if (outFiredEventNames) outFiredEventNames->push_back(ev.methodName);
        if (liveWorld && liveWorld->SceneRuntime()) {
            const auto reid = liveWorld->LookupRuntimeEntity(ev.targetEntityId);
            if (reid != 0 && !ev.methodName.empty()) {
                std::vector<realscript::runtime::Value> args;
                if (!ev.stringArg.empty()) {
                    args.emplace_back(ev.stringArg);
                }
                if (!ev.scriptTypeName.empty()) {
                    (void)liveWorld->SceneRuntime()->invokeComponent(reid, ev.scriptTypeName, ev.methodName, args);
                } else {
                    (void)liveWorld->SceneRuntime()->invoke(reid, ev.methodName, args);
                }
            }
        }
    }
    return fired;
}

} // namespace aero_engine
