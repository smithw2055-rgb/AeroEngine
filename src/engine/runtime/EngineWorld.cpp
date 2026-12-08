#include "aero_engine/runtime/EngineWorld.hpp"
#include "aero_engine/anim/Sequencer.hpp"
#include "aero_engine/assets/TextureLoader.hpp"

#include "aero/motion/MotionBinaryCodec.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <limits>
#include <queue>
#include <sstream>

namespace aero_engine {

namespace {

thread_local EngineWorld* gActiveWorld = nullptr;
thread_local double gActiveDeltaTime = 0.016;
thread_local std::int64_t gActiveEntityId = 0;

struct ScopedActiveWorld {
    EngineWorld* prevWorld = nullptr;
    double prevDt = 0.016;
    ScopedActiveWorld(EngineWorld* w, double dt) noexcept
        : prevWorld(gActiveWorld), prevDt(gActiveDeltaTime) {
        gActiveWorld = w;
        gActiveDeltaTime = dt;
    }
    ~ScopedActiveWorld() noexcept {
        gActiveWorld = prevWorld;
        gActiveDeltaTime = prevDt;
    }
};

struct ScopedActiveEntity {
    std::int64_t prevId = 0;
    explicit ScopedActiveEntity(std::int64_t id) noexcept : prevId(gActiveEntityId) {
        gActiveEntityId = id;
    }
    ~ScopedActiveEntity() noexcept {
        gActiveEntityId = prevId;
    }
};

[[nodiscard]] realscript::game::Fixed DoubleToFixed(double v) noexcept {
    return realscript::game::Fixed::fromRaw(static_cast<std::int32_t>(std::lround(v * 256.0)));
}

[[nodiscard]] double FixedToDouble(realscript::game::Fixed f) noexcept {
    return static_cast<double>(f.raw) / 256.0;
}

[[nodiscard]] std::string NormalizeUniqueNameKey(std::string_view raw) {
    if (!raw.empty() && raw.front() == '%') {
        raw.remove_prefix(1u);
    }
    return std::string(raw);
}

[[nodiscard]] RigidBodyType ToRigidBodyType(int bodyType) noexcept {
    if (bodyType == 0) return RigidBodyType::Static;
    if (bodyType == 2) return RigidBodyType::Kinematic;
    return RigidBodyType::Dynamic;
}

[[nodiscard]] AudioVec3 RotateAudioVecByQuat(float qx, float qy, float qz, float qw, AudioVec3 v) noexcept {
    const float lenSq = qx * qx + qy * qy + qz * qz + qw * qw;
    if (lenSq < 1e-8f) {
        return v;
    }
    const float invLen = 1.0f / std::sqrt(lenSq);
    qx *= invLen;
    qy *= invLen;
    qz *= invLen;
    qw *= invLen;
    const float tx = 2.0f * (qy * v.z - qz * v.y);
    const float ty = 2.0f * (qz * v.x - qx * v.z);
    const float tz = 2.0f * (qx * v.y - qy * v.x);
    return AudioVec3{
        v.x + qw * tx + (qy * tz - qz * ty),
        v.y + qw * ty + (qz * tx - qx * tz),
        v.z + qw * tz + (qx * ty - qy * tx)
    };
}

void ApplyListenerWorldTransform(AudioEngine& audio, const realscript::game::Transform3D& tr) noexcept {
    const AudioVec3 pos{
        static_cast<float>(FixedToDouble(tr.position.x)),
        static_cast<float>(FixedToDouble(tr.position.y)),
        static_cast<float>(FixedToDouble(tr.position.z))};
    const float qx = static_cast<float>(FixedToDouble(tr.rotation.x));
    const float qy = static_cast<float>(FixedToDouble(tr.rotation.y));
    const float qz = static_cast<float>(FixedToDouble(tr.rotation.z));
    const float qw = static_cast<float>(FixedToDouble(tr.rotation.w));
    const AudioVec3 forward = RotateAudioVecByQuat(qx, qy, qz, qw, AudioVec3{0.0f, 0.0f, -1.0f});
    const AudioVec3 up = RotateAudioVecByQuat(qx, qy, qz, qw, AudioVec3{0.0f, 1.0f, 0.0f});
    audio.SetListenerTransform(pos, forward, up);
}

} // namespace

// ============================================================================
// InputMap
// ============================================================================

InputMap::InputMap() {
    ResetDefaultBindings();
}

std::uint32_t InputMap::NormalizeKeyCode(std::uint32_t keyCode) noexcept {
    if (keyCode >= static_cast<std::uint32_t>('a') && keyCode <= static_cast<std::uint32_t>('z')) {
        return keyCode - static_cast<std::uint32_t>('a') + static_cast<std::uint32_t>('A');
    }
    return keyCode;
}

std::uint32_t InputMap::FromAeroKeyCode(std::uint16_t aeroKeyCode) noexcept {
    switch (aeroKeyCode) {
        case 1u: return InputKey::Tab;
        case 2u: return InputKey::Enter;
        case 3u: return InputKey::Space;
        case 4u: return InputKey::Escape;
        case 7u: return InputKey::Left;
        case 8u: return InputKey::Right;
        case 9u: return InputKey::Up;
        case 10u: return InputKey::Down;
        default: break;
    }
    if (aeroKeyCode >= 15u && aeroKeyCode <= 40u) {
        return static_cast<std::uint32_t>('A' + (aeroKeyCode - 15u));
    }
    if (aeroKeyCode >= 41u && aeroKeyCode <= 50u) {
        return static_cast<std::uint32_t>('0' + (aeroKeyCode - 41u));
    }
    return static_cast<std::uint32_t>(aeroKeyCode);
}

void InputMap::ResetDefaultBindings() {
    actionKeyBindings_.clear();
    axisBindings_.clear();
    actionAxisBindings_.clear();

    BindKey("Jump", InputKey::Space);
    BindKey("Fire", InputKey::Enter);
    BindKey("Fire", InputKey::F);
    BindKey("Attack", InputKey::J);
    BindKey("Attack", InputKey::Enter);
    BindKey("Pause", InputKey::P);
    BindKey("Cancel", InputKey::Escape);
    BindKey("MoveLeft", InputKey::A);
    BindKey("MoveLeft", InputKey::Left);
    BindKey("MoveRight", InputKey::D);
    BindKey("MoveRight", InputKey::Right);
    BindKey("MoveUp", InputKey::W);
    BindKey("MoveUp", InputKey::Up);
    BindKey("MoveDown", InputKey::S);
    BindKey("MoveDown", InputKey::Down);

    BindAxis2D("Move", InputKey::A, InputKey::D, InputKey::S, InputKey::W);
    BindAxis2D("Move", InputKey::Left, InputKey::Right, InputKey::Down, InputKey::Up);
    BindAxis2D("Horizontal", InputKey::A, InputKey::D, 0u, 0u);
    BindAxis2D("Horizontal", InputKey::Left, InputKey::Right, 0u, 0u);
}

void InputMap::ClearState() noexcept {
    keyStates_.clear();
    mouseButtonStates_.clear();
    mouseDeltaX_ = 0.0;
    mouseDeltaY_ = 0.0;
    manualActionStates_.clear();
    manualAxisStates_.clear();
    previousActionStates_.clear();
}

void InputMap::BindKey(const std::string& action, std::uint32_t keyCode) {
    if (action.empty() || keyCode == 0u) return;
    const std::uint32_t norm = NormalizeKeyCode(keyCode);
    auto& keys = actionKeyBindings_[action];
    if (std::find(keys.begin(), keys.end(), norm) == keys.end()) {
        keys.push_back(norm);
    }
}

void InputMap::BindMouseButton(const std::string& action, int btn) {
    if (action.empty() || btn < 0 || btn > 4) return;
    auto& btns = actionMouseBindings_[action];
    if (std::find(btns.begin(), btns.end(), btn) == btns.end()) {
        btns.push_back(btn);
    }
}

bool InputMap::UnbindKey(const std::string& action, std::uint32_t keyCode) {
    const auto it = actionKeyBindings_.find(action);
    if (it == actionKeyBindings_.end()) return false;
    const std::uint32_t norm = NormalizeKeyCode(keyCode);
    auto& keys = it->second;
    const auto kIt = std::find(keys.begin(), keys.end(), norm);
    if (kIt == keys.end()) return false;
    keys.erase(kIt);
    return true;
}

void InputMap::ClearActionBindings(const std::string& action) {
    actionKeyBindings_.erase(action);
    actionMouseBindings_.erase(action);
}

void InputMap::BindAxis2D(
    const std::string& axisName,
    std::uint32_t negX,
    std::uint32_t posX,
    std::uint32_t negY,
    std::uint32_t posY) {
    if (axisName.empty()) return;
    axisBindings_[axisName].push_back(InputAxis2DBinding{
        NormalizeKeyCode(negX),
        NormalizeKeyCode(posX),
        NormalizeKeyCode(negY),
        NormalizeKeyCode(posY)});
}

void InputMap::BindActionToAxis2D(
    const std::string& axisName,
    const std::string& actionName,
    double scaleX,
    double scaleY) {
    if (axisName.empty() || actionName.empty()) return;
    auto& vec = actionAxisBindings_[axisName];
    for (auto& existing : vec) {
        if (existing.actionName == actionName) {
            existing.scaleX = scaleX;
            existing.scaleY = scaleY;
            return;
        }
    }
    vec.push_back(InputActionAxisContribution{actionName, scaleX, scaleY});
}

void InputMap::ClearAxis2DBindings(const std::string& axisName) {
    axisBindings_.erase(axisName);
    actionAxisBindings_.erase(axisName);
}

std::uint32_t InputMap::ParseKeyName(std::string_view keyName) noexcept {
    while (!keyName.empty() && std::isspace(static_cast<unsigned char>(keyName.front()))) keyName.remove_prefix(1u);
    while (!keyName.empty() && std::isspace(static_cast<unsigned char>(keyName.back()))) keyName.remove_suffix(1u);
    if (keyName.empty()) return InputKey::None;

    if (keyName.size() == 1u) {
        const unsigned char c = static_cast<unsigned char>(keyName[0]);
        if (c >= 'a' && c <= 'z') return static_cast<std::uint32_t>(c - 'a' + 'A');
        if ((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9')) return static_cast<std::uint32_t>(c);
    }

    std::string low;
    low.reserve(keyName.size());
    for (unsigned char c : keyName) {
        low.push_back(static_cast<char>(std::tolower(c)));
    }
    if (low.rfind("key", 0) == 0 && low.size() == 4u) {
        return ParseKeyName(std::string_view(low).substr(3u));
    }
    if ((low.rfind("d", 0) == 0 && low.size() == 2u && low[1] >= '0' && low[1] <= '9') ||
        (low.rfind("num", 0) == 0 && low.size() == 4u && low.back() >= '0' && low.back() <= '9') ||
        (low.rfind("alpha", 0) == 0 && low.size() == 6u && low.back() >= '0' && low.back() <= '9')) {
        return static_cast<std::uint32_t>(low.back());
    }
    if (low == "space" || low == "spacebar") return InputKey::Space;
    if (low == "enter" || low == "return") return InputKey::Enter;
    if (low == "escape" || low == "esc") return InputKey::Escape;
    if (low == "tab") return InputKey::Tab;
    if (low == "shift" || low == "lshift" || low == "rshift" || low == "leftshift" || low == "rightshift") return InputKey::Shift;
    if (low == "ctrl" || low == "control" || low == "lctrl" || low == "rctrl" || low == "leftctrl" || low == "rightctrl") return InputKey::Ctrl;
    if (low == "alt" || low == "lalt" || low == "ralt" || low == "leftalt" || low == "rightalt") return InputKey::Alt;
    if (low == "left" || low == "leftarrow" || low == "arrowleft") return InputKey::Left;
    if (low == "right" || low == "rightarrow" || low == "arrowright") return InputKey::Right;
    if (low == "up" || low == "uparrow" || low == "arrowup") return InputKey::Up;
    if (low == "down" || low == "downarrow" || low == "arrowdown") return InputKey::Down;
    return InputKey::None;
}

int InputMap::ParseMouseButtonName(std::string_view btnName) noexcept {
    while (!btnName.empty() && std::isspace(static_cast<unsigned char>(btnName.front()))) btnName.remove_prefix(1u);
    while (!btnName.empty() && std::isspace(static_cast<unsigned char>(btnName.back()))) btnName.remove_suffix(1u);
    if (btnName.empty()) return -1;
    std::string low;
    low.reserve(btnName.size());
    for (unsigned char c : btnName) {
        low.push_back(static_cast<char>(std::tolower(c)));
    }
    if (low == "left" || low == "lmb" || low == "mouseleft" || low == "mouse0" || low == "0") return 0;
    if (low == "right" || low == "rmb" || low == "mouseright" || low == "mouse1" || low == "1") return 1;
    if (low == "middle" || low == "mmb" || low == "mousemiddle" || low == "mouse2" || low == "2") return 2;
    return -1;
}

bool InputMap::ApplyProjectJsonBindings(std::string_view aeroprojJson) {
    const std::size_t keyPos = aeroprojJson.find("\"inputActions\"");
    if (keyPos == std::string_view::npos) return false;
    const std::size_t arrOpen = aeroprojJson.find('[', keyPos + 14u);
    if (arrOpen == std::string_view::npos) return false;

    auto findMatching = [](std::string_view s, std::size_t openIdx, char openCh, char closeCh) -> std::size_t {
        int depth = 0;
        bool inStr = false;
        for (std::size_t i = openIdx; i < s.size(); ++i) {
            const char c = s[i];
            if (c == '"' && (i == 0u || s[i - 1u] != '\\')) {
                inStr = !inStr;
            } else if (!inStr) {
                if (c == openCh) ++depth;
                else if (c == closeCh) {
                    --depth;
                    if (depth == 0) return i;
                }
            }
        }
        return std::string_view::npos;
    };

    const std::size_t arrClose = findMatching(aeroprojJson, arrOpen, '[', ']');
    if (arrClose == std::string_view::npos || arrClose <= arrOpen) return false;
    const std::string_view arrBody = aeroprojJson.substr(arrOpen + 1u, arrClose - arrOpen - 1u);

    auto extractObjString = [](std::string_view obj, std::string_view field) -> std::string {
        const std::string pat = "\"" + std::string(field) + "\"";
        std::size_t p = obj.find(pat);
        if (p == std::string_view::npos) return {};
        p = obj.find(':', p + pat.size());
        if (p == std::string_view::npos) return {};
        ++p;
        while (p < obj.size() && std::isspace(static_cast<unsigned char>(obj[p]))) ++p;
        if (p >= obj.size() || obj[p] != '"') return {};
        ++p;
        std::string out;
        while (p < obj.size() && obj[p] != '"') {
            if (obj[p] == '\\' && p + 1u < obj.size()) ++p;
            out.push_back(obj[p++]);
        }
        return out;
    };

    auto extractObjNumber = [](std::string_view obj, std::string_view field, double defVal) -> double {
        const std::string pat = "\"" + std::string(field) + "\"";
        std::size_t p = obj.find(pat);
        if (p == std::string_view::npos) return defVal;
        p = obj.find(':', p + pat.size());
        if (p == std::string_view::npos) return defVal;
        ++p;
        while (p < obj.size() && std::isspace(static_cast<unsigned char>(obj[p]))) ++p;
        const std::string tmp(obj.substr(p, std::min<std::size_t>(32u, obj.size() - p)));
        char* ep = nullptr;
        const double v = std::strtod(tmp.c_str(), &ep);
        return (ep != tmp.c_str() && std::isfinite(v)) ? v : defVal;
    };

    std::set<std::string> clearedAxes;
    bool appliedAny = false;
    std::size_t scan = 0u;
    while (scan < arrBody.size()) {
        const std::size_t objStart = arrBody.find('{', scan);
        if (objStart == std::string_view::npos) break;
        const std::size_t objEnd = findMatching(arrBody, objStart, '{', '}');
        if (objEnd == std::string_view::npos) break;
        const std::string_view obj = arrBody.substr(objStart, objEnd - objStart + 1u);
        scan = objEnd + 1u;

        const std::string actionName = extractObjString(obj, "actionName");
        if (actionName.empty()) continue;

        ClearActionBindings(actionName);
        const std::size_t keysTag = obj.find("\"keys\"");
        if (keysTag != std::string_view::npos) {
            const std::size_t kOpen = obj.find('[', keysTag + 6u);
            const std::size_t kClose = (kOpen != std::string_view::npos) ? findMatching(obj, kOpen, '[', ']') : std::string_view::npos;
            if (kOpen != std::string_view::npos && kClose != std::string_view::npos) {
                const std::string_view kBody = obj.substr(kOpen + 1u, kClose - kOpen - 1u);
                std::size_t kp = 0u;
                while (kp < kBody.size()) {
                    const std::size_t q1 = kBody.find('"', kp);
                    if (q1 == std::string_view::npos) break;
                    const std::size_t q2 = kBody.find('"', q1 + 1u);
                    if (q2 == std::string_view::npos) break;
                    const std::string_view keyTok = kBody.substr(q1 + 1u, q2 - q1 - 1u);
                    if (keyTok.size() >= 5u &&
                        (keyTok.rfind("Mouse", 0) == 0 || keyTok.rfind("mouse", 0) == 0 ||
                         keyTok == "LMB" || keyTok == "RMB" || keyTok == "MMB")) {
                        const int mb = ParseMouseButtonName(keyTok);
                        if (mb >= 0) BindMouseButton(actionName, mb);
                    } else {
                        const std::uint32_t kc = ParseKeyName(keyTok);
                        if (kc != InputKey::None) {
                            BindKey(actionName, kc);
                        }
                    }
                    kp = q2 + 1u;
                }
            }
        }

        const std::size_t mouseTag = obj.find("\"mouseButtons\"");
        if (mouseTag != std::string_view::npos) {
            const std::size_t mColon = obj.find(':', mouseTag + 14u);
            if (mColon != std::string_view::npos) {
                std::size_t mp = mColon + 1u;
                while (mp < obj.size() && std::isspace(static_cast<unsigned char>(obj[mp]))) ++mp;
                if (mp < obj.size() && obj[mp] == '[') {
                    const std::size_t mClose = findMatching(obj, mp, '[', ']');
                    if (mClose != std::string_view::npos) {
                        const std::string_view mBody = obj.substr(mp + 1u, mClose - mp - 1u);
                        std::size_t bp = 0u;
                        while (bp < mBody.size()) {
                            const std::size_t q1 = mBody.find('"', bp);
                            if (q1 == std::string_view::npos) break;
                            const std::size_t q2 = mBody.find('"', q1 + 1u);
                            if (q2 == std::string_view::npos) break;
                            const int mb = ParseMouseButtonName(mBody.substr(q1 + 1u, q2 - q1 - 1u));
                            if (mb >= 0) {
                                BindMouseButton(actionName, mb);
                            }
                            bp = q2 + 1u;
                        }
                    }
                } else {
                    const std::string singleBtn = extractObjString(obj, "mouseButtons");
                    const int mb = ParseMouseButtonName(singleBtn);
                    if (mb >= 0) {
                        BindMouseButton(actionName, mb);
                    }
                }
            }
        }

        const std::string axisName = extractObjString(obj, "axisName");
        const double axisScale = extractObjNumber(obj, "axisScale", 1.0);
        if (!axisName.empty() && std::fabs(axisScale) > 1e-6) {
            if (clearedAxes.insert(axisName).second) {
                ClearAxis2DBindings(axisName);
            }
            const bool isY =
                (axisName == "Vertical") ||
                (actionName.find("Up") != std::string::npos || actionName.find("Down") != std::string::npos);
            BindActionToAxis2D(axisName, actionName, isY ? 0.0 : axisScale, isY ? axisScale : 0.0);
        }
        appliedAny = true;
    }
    return appliedAny;
}

void InputMap::FeedKeyState(std::uint32_t keyCode, bool down) {
    if (keyCode == 0u) return;
    keyStates_[NormalizeKeyCode(keyCode)] = down;
}

void InputMap::FeedMouseButton(int btn, bool down) {
    if (btn < 0 || btn > 4) return;
    mouseButtonStates_[btn] = down;
}

void InputMap::FeedMouseDelta(double dx, double dy) noexcept {
    if (std::isfinite(dx)) mouseDeltaX_ += dx;
    if (std::isfinite(dy)) mouseDeltaY_ += dy;
}

void InputMap::FeedMousePos(double normX, double normY) noexcept {
    if (std::isfinite(normX)) mouseNormX_ = std::clamp(normX, 0.0, 1.0);
    if (std::isfinite(normY)) mouseNormY_ = std::clamp(normY, 0.0, 1.0);
}

void InputMap::FeedMouseWheel(double delta) noexcept {
    if (std::isfinite(delta)) mouseWheelDelta_ += delta;
}

void InputMap::SetActionOverride(const std::string& action, bool pressed) {
    if (action.empty()) return;
    manualActionStates_[action] = pressed;
}

void InputMap::SetAxis2DOverride(const std::string& axisName, PhysicsVec2 value) {
    if (axisName.empty()) return;
    manualAxisStates_[axisName] = value;
}

void InputMap::ClearAxis2DOverride(const std::string& axisName) {
    manualAxisStates_.erase(axisName);
}

bool InputMap::IsKeyDown(std::uint32_t keyCode) const noexcept {
    const auto it = keyStates_.find(NormalizeKeyCode(keyCode));
    return it != keyStates_.end() && it->second;
}

bool InputMap::IsMouseButtonDown(int btn) const noexcept {
    const auto it = mouseButtonStates_.find(btn);
    return it != mouseButtonStates_.end() && it->second;
}

bool InputMap::IsActionPressed(const std::string& action) const noexcept {
    const auto mIt = manualActionStates_.find(action);
    if (mIt != manualActionStates_.end() && mIt->second) {
        return true;
    }
    const auto bIt = actionKeyBindings_.find(action);
    if (bIt != actionKeyBindings_.end()) {
        for (const std::uint32_t kc : bIt->second) {
            if (IsKeyDown(kc)) return true;
        }
    }
    const auto mbIt = actionMouseBindings_.find(action);
    if (mbIt != actionMouseBindings_.end()) {
        for (const int btn : mbIt->second) {
            if (IsMouseButtonDown(btn)) return true;
        }
    }
    return false;
}

bool InputMap::IsActionJustPressed(const std::string& action) const noexcept {
    const bool curr = IsActionPressed(action);
    const auto pIt = previousActionStates_.find(action);
    const bool prev = (pIt != previousActionStates_.end()) && pIt->second;
    return curr && !prev;
}

bool InputMap::IsActionJustReleased(const std::string& action) const noexcept {
    const bool curr = IsActionPressed(action);
    const auto pIt = previousActionStates_.find(action);
    const bool prev = (pIt != previousActionStates_.end()) && pIt->second;
    return !curr && prev;
}

PhysicsVec2 InputMap::GetAxis2D(const std::string& axisName) const noexcept {
    double x = 0.0;
    double y = 0.0;
    const auto mIt = manualAxisStates_.find(axisName);
    if (mIt != manualAxisStates_.end()) {
        x += mIt->second.x;
        y += mIt->second.y;
    }
    const auto bIt = axisBindings_.find(axisName);
    if (bIt != axisBindings_.end()) {
        for (const auto& b : bIt->second) {
            if (b.negX != 0u && IsKeyDown(b.negX)) x -= 1.0;
            if (b.posX != 0u && IsKeyDown(b.posX)) x += 1.0;
            if (b.negY != 0u && IsKeyDown(b.negY)) y -= 1.0;
            if (b.posY != 0u && IsKeyDown(b.posY)) y += 1.0;
        }
    }
    const auto aIt = actionAxisBindings_.find(axisName);
    if (aIt != actionAxisBindings_.end()) {
        for (const auto& c : aIt->second) {
            if (IsActionPressed(c.actionName)) {
                x += c.scaleX;
                y += c.scaleY;
            }
        }
    }
    x = std::clamp(x, -1.0, 1.0);
    y = std::clamp(y, -1.0, 1.0);
    const double len = std::sqrt(x * x + y * y);
    if (len > 1.0) {
        x /= len;
        y /= len;
    }
    return PhysicsVec2{x, y};
}

void InputMap::AdvanceFrame() {
    std::map<std::string, bool> nextPrev;
    for (const auto& [action, _] : actionKeyBindings_) {
        nextPrev[action] = IsActionPressed(action);
    }
    for (const auto& [action, _] : actionMouseBindings_) {
        nextPrev[action] = IsActionPressed(action);
    }
    for (const auto& [action, _] : manualActionStates_) {
        nextPrev[action] = IsActionPressed(action);
    }
    previousActionStates_ = std::move(nextPrev);
    mouseDeltaX_ = 0.0;
    mouseDeltaY_ = 0.0;
    mouseWheelDelta_ = 0.0;
}

void InputMap::SyncToSceneRuntime(realscript::game::SceneScriptRuntime& sceneRt) const {
    for (const auto& [action, _] : actionKeyBindings_) {
        sceneRt.setInputAction(action, IsActionPressed(action));
    }
    for (const auto& [action, _] : actionMouseBindings_) {
        sceneRt.setInputAction(action, IsActionPressed(action));
    }
    for (const auto& [action, _] : manualActionStates_) {
        sceneRt.setInputAction(action, IsActionPressed(action));
    }
    for (const auto& [axis, _] : axisBindings_) {
        const PhysicsVec2 v = GetAxis2D(axis);
        sceneRt.setInputAxis2D(axis, realscript::game::Vec2{DoubleToFixed(v.x), DoubleToFixed(v.y)});
    }
    for (const auto& [axis, _] : actionAxisBindings_) {
        const PhysicsVec2 v = GetAxis2D(axis);
        sceneRt.setInputAxis2D(axis, realscript::game::Vec2{DoubleToFixed(v.x), DoubleToFixed(v.y)});
    }
    for (const auto& [axis, _] : manualAxisStates_) {
        const PhysicsVec2 v = GetAxis2D(axis);
        sceneRt.setInputAxis2D(axis, realscript::game::Vec2{DoubleToFixed(v.x), DoubleToFixed(v.y)});
    }
}

// ============================================================================
// EngineWorld Static Script Hooks (Zero-RTTI /GR- safe)
// ============================================================================

void EngineWorld::ScriptHookLog(std::string message) {
    if (gActiveWorld) {
        gActiveWorld->AppendConsoleLog(std::move(message), EngineLogLevel::Info);
    }
}

void EngineWorld::ScriptHookLogWarning(std::string message) {
    if (gActiveWorld) {
        gActiveWorld->AppendConsoleLog(std::move(message), EngineLogLevel::Warning);
    }
}

void EngineWorld::ScriptHookLogError(std::string message) {
    if (gActiveWorld) {
        gActiveWorld->AppendConsoleLog(std::move(message), EngineLogLevel::Error);
    }
}

double EngineWorld::ScriptHookGetDeltaTime() noexcept {
    return gActiveDeltaTime;
}

double EngineWorld::ScriptHookGetElapsedTime() noexcept {
    return gActiveWorld ? gActiveWorld->ElapsedTime() : 0.0;
}

bool EngineWorld::ScriptHookIsActionPressed(const std::string& action) noexcept {
    return gActiveWorld ? gActiveWorld->IsInputActionPressed(action) : false;
}

bool EngineWorld::ScriptHookIsActionJustPressed(const std::string& action) noexcept {
    return gActiveWorld ? gActiveWorld->IsInputActionJustPressed(action) : false;
}

bool EngineWorld::ScriptHookIsActionJustReleased(const std::string& action) noexcept {
    return gActiveWorld ? gActiveWorld->IsInputActionJustReleased(action) : false;
}

double EngineWorld::ScriptHookGetMouseDeltaX() noexcept {
    return gActiveWorld ? gActiveWorld->Input().GetMouseDeltaX() : 0.0;
}

double EngineWorld::ScriptHookGetMouseDeltaY() noexcept {
    return gActiveWorld ? gActiveWorld->Input().GetMouseDeltaY() : 0.0;
}

double EngineWorld::ScriptHookGetAxis2DX(const std::string& axis) noexcept {
    return gActiveWorld ? gActiveWorld->GetInputAxis2D(axis).x : 0.0;
}

double EngineWorld::ScriptHookGetAxis2DY(const std::string& axis) noexcept {
    return gActiveWorld ? gActiveWorld->GetInputAxis2D(axis).y : 0.0;
}

bool EngineWorld::ScriptHookTranslateEntity(std::int64_t docEntityId, double dx, double dy, double dz) {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || docEntityId <= 0) return false;
    const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(docEntityId));
    if (reid == 0) return false;
    auto tr = gActiveWorld->SceneRuntime()->getLocalTransform(reid);
    tr.position.x = tr.position.x + DoubleToFixed(dx);
    tr.position.y = tr.position.y + DoubleToFixed(dy);
    tr.position.z = tr.position.z + DoubleToFixed(dz);
    gActiveWorld->SceneRuntime()->setLocalTransform(reid, tr);

    const std::uint64_t extId = gActiveWorld->ExternalIdForRuntime(reid);
    if (auto* b2 = gActiveWorld->Physics().FindBody2D(extId)) {
        b2->position.x += dx;
        b2->position.y += dy;
    }
    if (auto* b3 = gActiveWorld->Physics().FindBody3D(extId)) {
        b3->position.x += dx;
        b3->position.y += dy;
        b3->position.z += dz;
    }
    return true;
}

bool EngineWorld::ScriptHookSetEntityPosition(std::int64_t docEntityId, double x, double y, double z) {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || docEntityId <= 0) return false;
    const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(docEntityId));
    if (reid == 0) return false;
    auto tr = gActiveWorld->SceneRuntime()->getLocalTransform(reid);
    tr.position.x = DoubleToFixed(x);
    tr.position.y = DoubleToFixed(y);
    tr.position.z = DoubleToFixed(z);
    gActiveWorld->SceneRuntime()->setLocalTransform(reid, tr);

    const std::uint64_t extId = gActiveWorld->ExternalIdForRuntime(reid);
    (void)gActiveWorld->Physics().SetBody2DPosition(extId, PhysicsVec2{x, y});
    (void)gActiveWorld->Physics().SetBody3DPosition(extId, PhysicsVec3{x, y, z});
    return true;
}

double EngineWorld::ScriptHookGetEntityPositionX(std::int64_t docEntityId) noexcept {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || docEntityId <= 0) return 0.0;
    const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(docEntityId));
    if (reid == 0) return 0.0;
    return FixedToDouble(gActiveWorld->SceneRuntime()->getLocalTransform(reid).position.x);
}

double EngineWorld::ScriptHookGetEntityPositionY(std::int64_t docEntityId) noexcept {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || docEntityId <= 0) return 0.0;
    const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(docEntityId));
    if (reid == 0) return 0.0;
    return FixedToDouble(gActiveWorld->SceneRuntime()->getLocalTransform(reid).position.y);
}

double EngineWorld::ScriptHookGetEntityPositionZ(std::int64_t docEntityId) noexcept {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || docEntityId <= 0) return 0.0;
    const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(docEntityId));
    if (reid == 0) return 0.0;
    return FixedToDouble(gActiveWorld->SceneRuntime()->getLocalTransform(reid).position.z);
}

std::int64_t EngineWorld::ScriptHookSpawnEntity(std::string name) {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime()) return 0;
    const auto reid = gActiveWorld->SceneRuntime()->spawnGenerationalEntity(name);
    if (reid == 0) return 0;
    const std::uint64_t extId = gActiveWorld->nextExternalEntityId_++;
    gActiveWorld->docOrFlatIdToRuntime_[extId] = reid;
    gActiveWorld->runtimeToExternalId_[reid] = extId;

    FlattenedEntity flat{};
    flat.resolved.id = extId;
    flat.resolved.name = name.empty() ? ("Entity_" + std::to_string(extId)) : std::move(name);
    flat.resolved.active = true;
    flat.documentEntityId = extId;
    gActiveWorld->runtimeToLiveIndex_[reid] = gActiveWorld->liveEntities_.size();
    gActiveWorld->liveEntities_.push_back(std::move(flat));
    return static_cast<std::int64_t>(extId);
}

bool EngineWorld::ScriptHookDestroyEntity(std::int64_t id) {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || id <= 0) return false;
    const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(id));
    if (reid == 0) return false;
    const std::uint64_t extId = gActiveWorld->ExternalIdForRuntime(reid);
    gActiveWorld->pendingDestroyedExternalIds_.insert(extId);
    gActiveWorld->physicsWorld_.RemoveBody2D(extId);
    gActiveWorld->physicsWorld_.RemoveBody3D(extId);
    gActiveWorld->characterStates2D_.erase(extId);
    if (const auto mIt = gActiveWorld->motionInstances_.find(extId); mIt != gActiveWorld->motionInstances_.end()) {
        gActiveWorld->motionRuntime_.DestroyInstanceDeferred(mIt->second);
        gActiveWorld->motionInstances_.erase(mIt);
    }
    if (const auto aIt = gActiveWorld->anim2dInstances_.find(extId); aIt != gActiveWorld->anim2dInstances_.end()) {
        gActiveWorld->anim2dRuntime_.DestroyInstanceDeferred(aIt->second);
        gActiveWorld->anim2dInstances_.erase(aIt);
    }
    gActiveWorld->particleBursts2D_.erase(extId);
    const auto audioIt = gActiveWorld->audioSources_.find(extId);
    if (audioIt != gActiveWorld->audioSources_.end()) {
        if (audioIt->second.activeVoice != 0u) {
            gActiveWorld->audioEngine_.Stop(audioIt->second.activeVoice);
        }
        gActiveWorld->audioSources_.erase(audioIt);
    }
    const auto liveIt = gActiveWorld->runtimeToLiveIndex_.find(reid);
    if (liveIt != gActiveWorld->runtimeToLiveIndex_.end() && liveIt->second < gActiveWorld->liveEntities_.size()) {
        gActiveWorld->liveEntities_[liveIt->second].resolved.active = false;
    }
    if (gActiveWorld->gameplayHost_) {
        (void)gActiveWorld->gameplayHost_->cancelEntityCalls(reid);
    }
    gActiveWorld->SceneRuntime()->queueDestroyEntity(reid);
    return true;
}

bool EngineWorld::ScriptHookIsEntityAlive(std::int64_t id) noexcept {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || id <= 0) return false;
    const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(id));
    if (reid == 0) return false;
    const std::uint64_t extId = gActiveWorld->ExternalIdForRuntime(reid);
    if (gActiveWorld->pendingDestroyedExternalIds_.find(extId) != gActiveWorld->pendingDestroyedExternalIds_.end()) {
        return false;
    }
    return gActiveWorld->SceneRuntime()->isEntityAlive(reid);
}

std::int64_t EngineWorld::ScriptHookFindEntityByName(const std::string& name) noexcept {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || name.empty()) return 0;
    const auto reid = gActiveWorld->SceneRuntime()->findEntityByName(name);
    if (reid == 0) return 0;
    return static_cast<std::int64_t>(gActiveWorld->ExternalIdForRuntime(reid));
}

std::int64_t EngineWorld::ScriptHookFindEntityByUniqueName(const std::string& uniqueName) noexcept {
    if (!gActiveWorld || uniqueName.empty()) return 0;
    return static_cast<std::int64_t>(gActiveWorld->FindEntityByUniqueName(uniqueName));
}

bool EngineWorld::ScriptHookSetEntityActive(std::int64_t id, bool active) {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || id <= 0) return false;
    const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(id));
    if (reid == 0) return false;
    const bool ok = gActiveWorld->SceneRuntime()->setEntityActive(reid, active);
    const std::uint64_t extId = gActiveWorld->ExternalIdForRuntime(reid);
    (void)gActiveWorld->Physics().SetBody2DActive(extId, active);
    (void)gActiveWorld->Physics().SetBody3DActive(extId, active);
    const auto liveIt = gActiveWorld->runtimeToLiveIndex_.find(reid);
    if (liveIt != gActiveWorld->runtimeToLiveIndex_.end() && liveIt->second < gActiveWorld->liveEntities_.size()) {
        gActiveWorld->liveEntities_[liveIt->second].resolved.active = active;
    }
    return ok;
}

bool EngineWorld::ScriptHookIsEntityActive(std::int64_t id) noexcept {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || id <= 0) return false;
    const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(id));
    if (reid == 0) return false;
    return gActiveWorld->SceneRuntime()->isActiveInHierarchy(reid);
}

bool EngineWorld::ScriptHookSetParent(std::int64_t childId, std::int64_t parentId) {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || childId <= 0 || parentId < 0) return false;
    const auto childReid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(childId));
    if (childReid == 0) return false;
    realscript::game::SceneEntityId parentReid = 0;
    if (parentId > 0) {
        parentReid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(parentId));
        if (parentReid == 0) return false;
    }
    return gActiveWorld->SceneRuntime()->setParent(childReid, parentReid);
}

std::int64_t EngineWorld::ScriptHookGetParent(std::int64_t id) noexcept {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || id <= 0) return 0;
    const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(id));
    if (reid == 0) return 0;
    const auto parentReid = gActiveWorld->SceneRuntime()->getParent(reid);
    if (parentReid == 0) return 0;
    return static_cast<std::int64_t>(gActiveWorld->ExternalIdForRuntime(parentReid));
}

bool EngineWorld::ScriptHookAddToGroup(std::int64_t id, const std::string& group) {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || id <= 0 || group.empty()) return false;
    const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(id));
    if (reid == 0) return false;
    gActiveWorld->SceneRuntime()->addEntityToGroup(reid, group);
    return true;
}

bool EngineWorld::ScriptHookIsInGroup(std::int64_t id, const std::string& group) noexcept {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || id <= 0 || group.empty()) return false;
    const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(id));
    if (reid == 0) return false;
    return gActiveWorld->SceneRuntime()->isEntityInGroup(reid, group);
}

std::int32_t EngineWorld::ScriptHookGetGroupCount(const std::string& group) noexcept {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || group.empty()) return 0;
    return static_cast<std::int32_t>(gActiveWorld->SceneRuntime()->getEntitiesInGroup(group).size());
}

std::int64_t EngineWorld::ScriptHookFindChild(std::int64_t parentId, const std::string& childName) noexcept {
    if (!gActiveWorld || parentId <= 0 || childName.empty()) return 0;
    const std::uint64_t rootExt = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(parentId));
    std::vector<std::uint64_t> queue{rootExt};
    for (std::size_t qi = 0u; qi < queue.size(); ++qi) {
        const std::uint64_t curPid = queue[qi];
        for (const auto& fe : gActiveWorld->liveEntities_) {
            const auto& e = fe.resolved;
            if (e.parentId == curPid) {
                if (e.name == childName) return static_cast<std::int64_t>(e.id);
                queue.push_back(e.id);
            }
        }
    }
    return 0;
}

std::int64_t EngineWorld::ScriptHookGetNode(std::int64_t fromId, const std::string& nodePath) noexcept {
    if (!gActiveWorld || nodePath.empty() || nodePath == ".") return fromId;
    if (nodePath.front() == '%') {
        return ScriptHookFindEntityByUniqueName(nodePath.substr(1u));
    }
    std::uint64_t curId = fromId > 0 ? gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(fromId)) : 0u;
    std::size_t pos = 0u;
    if (nodePath.front() == '/') {
        curId = 0u;
        pos = 1u;
    }
    while (pos <= nodePath.size()) {
        const std::size_t slash = nodePath.find('/', pos);
        const std::string seg = (slash == std::string::npos) ? nodePath.substr(pos) : nodePath.substr(pos, slash - pos);
        pos = (slash == std::string::npos) ? (nodePath.size() + 1u) : (slash + 1u);
        if (seg.empty() || seg == ".") continue;
        if (seg == "..") {
            if (curId == 0u) return 0;
            const auto* curRec = gActiveWorld->FindLiveEntityMutable(static_cast<std::int64_t>(curId));
            curId = curRec ? curRec->parentId : 0u;
            continue;
        }
        std::uint64_t nextId = 0u;
        for (const auto& fe : gActiveWorld->liveEntities_) {
            if (fe.resolved.parentId == curId && fe.resolved.name == seg) {
                nextId = fe.resolved.id;
                break;
            }
        }
        if (nextId == 0u) return 0;
        curId = nextId;
    }
    return static_cast<std::int64_t>(curId);
}

std::int32_t EngineWorld::ScriptHookGetChildCount(std::int64_t parentId) noexcept {
    if (!gActiveWorld || parentId < 0) return 0;
    const std::uint64_t pid = parentId == 0 ? 0u : gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(parentId));
    std::int32_t cnt = 0;
    for (const auto& fe : gActiveWorld->liveEntities_) {
        if (fe.resolved.parentId == pid) ++cnt;
    }
    return cnt;
}

std::int64_t EngineWorld::ScriptHookGetChild(std::int64_t parentId, std::int32_t index) noexcept {
    if (!gActiveWorld || parentId < 0 || index < 0) return 0;
    const std::uint64_t pid = parentId == 0 ? 0u : gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(parentId));
    std::int32_t idx = 0;
    for (const auto& fe : gActiveWorld->liveEntities_) {
        if (fe.resolved.parentId == pid) {
            if (idx == index) return static_cast<std::int64_t>(fe.resolved.id);
            ++idx;
        }
    }
    return 0;
}

bool EngineWorld::ScriptHookAnimSpritePlay(std::int64_t id, const std::string& animName) {
    if (!gActiveWorld || id <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->animatedSprite2D.has_value()) return false;
    if (!animName.empty() && rec->animatedSprite2D->animation != animName) {
        rec->animatedSprite2D->animation = animName;
        rec->animatedSprite2D->frame = 0;
        auto& st = gActiveWorld->animSpriteStates_[rec->id];
        st.frameTimerSec = 0.0f;
        st.pingPongDir = 1;
        st.lastAnimation = animName;
    }
    rec->animatedSprite2D->playing = true;
    return true;
}

bool EngineWorld::ScriptHookAnimSpriteStop(std::int64_t id) {
    if (!gActiveWorld || id <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->animatedSprite2D.has_value()) return false;
    rec->animatedSprite2D->playing = false;
    return true;
}

bool EngineWorld::ScriptHookAnimSpriteSetFrame(std::int64_t id, std::int32_t frameIdx) {
    if (!gActiveWorld || id <= 0 || frameIdx < 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->animatedSprite2D.has_value()) return false;
    rec->animatedSprite2D->frame = frameIdx;
    gActiveWorld->animSpriteStates_[rec->id].frameTimerSec = 0.0f;
    return true;
}

std::int32_t EngineWorld::ScriptHookAnimSpriteGetFrame(std::int64_t id) noexcept {
    if (!gActiveWorld || id <= 0) return 0;
    const auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->animatedSprite2D.has_value()) return 0;
    return rec->animatedSprite2D->frame;
}

std::string EngineWorld::ScriptHookAnimSpriteGetAnimation(std::int64_t id) {
    if (!gActiveWorld || id <= 0) return {};
    const auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->animatedSprite2D.has_value()) return {};
    return rec->animatedSprite2D->animation;
}

bool EngineWorld::ScriptHookAnimSpriteSetSpeed(std::int64_t id, double speedScale) {
    if (!gActiveWorld || id <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->animatedSprite2D.has_value()) return false;
    rec->animatedSprite2D->speedScale = static_cast<float>(std::max(0.0, speedScale));
    return true;
}

bool EngineWorld::ScriptHookAnimSpriteSetFlip(std::int64_t id, bool flipH, bool flipV) {
    if (!gActiveWorld || id <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->animatedSprite2D.has_value()) return false;
    rec->animatedSprite2D->flipH = flipH;
    rec->animatedSprite2D->flipV = flipV;
    return true;
}

bool EngineWorld::ScriptHookAnimSpriteIsPlaying(std::int64_t id) noexcept {
    if (!gActiveWorld || id <= 0) return false;
    const auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->animatedSprite2D.has_value()) return false;
    return rec->animatedSprite2D->playing;
}

bool EngineWorld::ScriptHookAnimPlayerPlay(std::int64_t id, const std::string& animName, double speedScale) {
    if (!gActiveWorld || id <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->animationPlayer.has_value()) return false;
    if (!animName.empty() && rec->animationPlayer->assignedAnimation != animName) {
        rec->animationPlayer->assignedAnimation = animName;
        rec->animationPlayer->currentTimeSec = 0.0f;
        gActiveWorld->animPlayerStates_[rec->id].prevTimeSec = -1.0f;
    }
    if (speedScale >= 0.0) {
        rec->animationPlayer->speedScale = static_cast<float>(speedScale);
    }
    rec->animationPlayer->playing = true;
    return true;
}

bool EngineWorld::ScriptHookAnimPlayerStop(std::int64_t id) {
    if (!gActiveWorld || id <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->animationPlayer.has_value()) return false;
    rec->animationPlayer->playing = false;
    rec->animationPlayer->currentTimeSec = 0.0f;
    gActiveWorld->animPlayerStates_[rec->id].prevTimeSec = -1.0f;
    return true;
}

bool EngineWorld::ScriptHookAnimPlayerPause(std::int64_t id) {
    if (!gActiveWorld || id <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->animationPlayer.has_value()) return false;
    rec->animationPlayer->playing = false;
    return true;
}

bool EngineWorld::ScriptHookAnimPlayerSeek(std::int64_t id, double timeSec) {
    if (!gActiveWorld || id <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->animationPlayer.has_value()) return false;
    rec->animationPlayer->currentTimeSec = static_cast<float>(std::max(0.0, timeSec));
    return true;
}

std::string EngineWorld::ScriptHookAnimPlayerGetCurrent(std::int64_t id) {
    if (!gActiveWorld || id <= 0) return {};
    const auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->animationPlayer.has_value()) return {};
    return rec->animationPlayer->assignedAnimation;
}

bool EngineWorld::ScriptHookAnimPlayerIsPlaying(std::int64_t id) noexcept {
    if (!gActiveWorld || id <= 0) return false;
    const auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->animationPlayer.has_value()) return false;
    return rec->animationPlayer->playing;
}

bool EngineWorld::ScriptHookAnimTreeSetActive(std::int64_t id, bool active) {
    if (!gActiveWorld || id <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->animationTree.has_value()) return false;
    rec->animationTree->active = active;
    return true;
}

bool EngineWorld::ScriptHookAnimTreeSetFloat(std::int64_t id, const std::string& paramName, double val) {
    if (!gActiveWorld || id <= 0 || paramName.empty()) return false;
    const auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->animationTree.has_value()) return false;
    gActiveWorld->animTreeStates_[rec->id].floatParams[paramName] = static_cast<float>(val);
    return true;
}

bool EngineWorld::ScriptHookAnimTreeSetInt(std::int64_t id, const std::string& paramName, std::int32_t val) {
    if (!gActiveWorld || id <= 0 || paramName.empty()) return false;
    const auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->animationTree.has_value()) return false;
    gActiveWorld->animTreeStates_[rec->id].floatParams[paramName] = static_cast<float>(val);
    return true;
}

bool EngineWorld::ScriptHookAnimTreeSetBool(std::int64_t id, const std::string& paramName, bool val) {
    if (!gActiveWorld || id <= 0 || paramName.empty()) return false;
    const auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->animationTree.has_value()) return false;
    gActiveWorld->animTreeStates_[rec->id].boolParams[paramName] = val;
    gActiveWorld->animTreeStates_[rec->id].floatParams[paramName] = val ? 1.0f : 0.0f;
    return true;
}

bool EngineWorld::ScriptHookAnimTreeTrigger(std::int64_t id, const std::string& paramName) {
    if (!gActiveWorld || id <= 0 || paramName.empty()) return false;
    const auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->animationTree.has_value()) return false;
    gActiveWorld->animTreeStates_[rec->id].triggers.insert(paramName);
    return true;
}

bool EngineWorld::ScriptHookAnimTreeTravel(std::int64_t id, const std::string& stateName) {
    if (!gActiveWorld || id <= 0 || stateName.empty()) return false;
    const auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->animationTree.has_value()) return false;
    auto& st = gActiveWorld->animTreeStates_[rec->id];
    st.currentState = stateName;
    st.stateTimeSec = 0.0f;
    st.initialized = true;
    return true;
}

std::string EngineWorld::ScriptHookAnimTreeGetCurrentState(std::int64_t id) {
    if (!gActiveWorld || id <= 0) return {};
    const auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->animationTree.has_value()) return {};
    const auto it = gActiveWorld->animTreeStates_.find(rec->id);
    if (it != gActiveWorld->animTreeStates_.end() && !it->second.currentState.empty()) {
        return it->second.currentState;
    }
    return rec->animationTree->initialState;
}

bool EngineWorld::ScriptHookSetCollisionDisabled2D(std::int64_t id, bool disabled) {
    if (!gActiveWorld || id <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->collision2D.has_value()) return false;
    rec->collision2D->disabled = disabled;
    if (gActiveWorld->sceneRuntime_) {
        if (const auto reid = gActiveWorld->LookupRuntimeEntity(rec->id); reid != 0) {
            if (disabled) {
                gActiveWorld->sceneRuntime_->removeEntityCollider2D(reid);
            } else {
                realscript::game::SceneCollider2D col{};
                col.halfExtents = {DoubleToFixed(rec->collision2D->halfExtents.x), DoubleToFixed(rec->collision2D->halfExtents.y)};
                col.isTrigger = rec->collision2D->isTrigger;
                col.layerMask = rec->collision2D->layerMask;
                col.collisionLayer = rec->collision2D->layerMask;
                col.collisionMask = 0xFFFFFFFFu;
                gActiveWorld->sceneRuntime_->setEntityCollider2D(reid, col);
            }
        }
    }
    (void)gActiveWorld->physicsWorld_.SetBody2DActive(rec->id, !disabled && rec->active);
    return true;
}

bool EngineWorld::ScriptHookIsCollisionDisabled2D(std::int64_t id) noexcept {
    if (!gActiveWorld || id <= 0) return true;
    const auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->collision2D.has_value()) return true;
    return rec->collision2D->disabled;
}

bool EngineWorld::ScriptHookSetCollisionSize2D(std::int64_t id, double halfW, double halfH) {
    if (!gActiveWorld || id <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->collision2D.has_value()) return false;
    rec->collision2D->halfExtents = {static_cast<float>(std::max(0.01, halfW)), static_cast<float>(std::max(0.01, halfH))};
    if (gActiveWorld->sceneRuntime_ && !rec->collision2D->disabled) {
        if (const auto reid = gActiveWorld->LookupRuntimeEntity(rec->id); reid != 0) {
            realscript::game::SceneCollider2D col{};
            col.halfExtents = {DoubleToFixed(rec->collision2D->halfExtents.x), DoubleToFixed(rec->collision2D->halfExtents.y)};
            col.isTrigger = rec->collision2D->isTrigger;
            col.layerMask = rec->collision2D->layerMask;
            col.collisionLayer = rec->collision2D->layerMask;
            col.collisionMask = 0xFFFFFFFFu;
            gActiveWorld->sceneRuntime_->setEntityCollider2D(reid, col);
        }
    }
    if (const auto* body = gActiveWorld->physicsWorld_.FindBody2D(rec->id)) {
        const auto& extents = rec->collision2D->halfExtents;
        if (body->halfExtents.x != extents.x || body->halfExtents.y != extents.y) {
            auto updated = *body;
            updated.halfExtents = {extents.x, extents.y};
            gActiveWorld->physicsWorld_.SetBody2D(rec->id, updated);
        }
    }
    return true;
}

bool EngineWorld::ScriptHookSetCollisionOffset2D(std::int64_t id, double offX, double offY) {
    if (!gActiveWorld || id <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->collision2D.has_value()) return false;
    rec->collision2D->offset = {static_cast<float>(offX), static_cast<float>(offY)};
    return true;
}

bool EngineWorld::ScriptHookSetCollisionLayer2D(std::int64_t id, std::int32_t layerMask) {
    if (!gActiveWorld || id <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->collision2D.has_value()) return false;
    auto& collision = *rec->collision2D;
    const auto layer = static_cast<std::uint32_t>(layerMask);
    if (collision.layerMask == layer) return true;
    collision.layerMask = layer;
    if (gActiveWorld->sceneRuntime_ && !collision.disabled) {
        if (const auto reid = gActiveWorld->LookupRuntimeEntity(rec->id); reid != 0) {
            realscript::game::SceneCollider2D shape{};
            shape.halfExtents = {DoubleToFixed(collision.halfExtents.x), DoubleToFixed(collision.halfExtents.y)};
            shape.isTrigger = collision.isTrigger;
            shape.layerMask = layer;
            shape.collisionLayer = layer;
            shape.collisionMask = 0xFFFFFFFFu;
            gActiveWorld->sceneRuntime_->setEntityCollider2D(reid, shape);
        }
    }
    if (const auto* body = gActiveWorld->physicsWorld_.FindBody2D(rec->id)) {
        auto updated = *body;
        updated.layer = layer;
        gActiveWorld->physicsWorld_.SetBody2D(rec->id, updated);
    }
    return true;
}

double EngineWorld::ScriptHookGetEntityRotationX(std::int64_t id) noexcept {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || id <= 0) return 0.0;
    const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(id));
    if (reid == 0) return 0.0;
    const FloatTransform3D ft = FloatTransform3D::FromDeterministic(gActiveWorld->SceneRuntime()->getLocalTransform(reid));
    return static_cast<double>(ft.rotationEulerDeg.x);
}

double EngineWorld::ScriptHookGetEntityRotationY(std::int64_t id) noexcept {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || id <= 0) return 0.0;
    const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(id));
    if (reid == 0) return 0.0;
    const FloatTransform3D ft = FloatTransform3D::FromDeterministic(gActiveWorld->SceneRuntime()->getLocalTransform(reid));
    return static_cast<double>(ft.rotationEulerDeg.y);
}

double EngineWorld::ScriptHookGetEntityRotationZ(std::int64_t id) noexcept {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || id <= 0) return 0.0;
    const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(id));
    if (reid == 0) return 0.0;
    const FloatTransform3D ft = FloatTransform3D::FromDeterministic(gActiveWorld->SceneRuntime()->getLocalTransform(reid));
    return static_cast<double>(ft.rotationEulerDeg.z);
}

bool EngineWorld::ScriptHookSetEntityRotation(std::int64_t id, double rx, double ry, double rz) {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || id <= 0) return false;
    const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(id));
    if (reid == 0) return false;
    auto tr = gActiveWorld->SceneRuntime()->getLocalTransform(reid);
    FloatTransform3D ft = FloatTransform3D::FromDeterministic(tr);
    ft.rotationEulerDeg = {static_cast<float>(rx), static_cast<float>(ry), static_cast<float>(rz)};
    float qx = 0.0f, qy = 0.0f, qz = 0.0f, qw = 1.0f;
    ft.ToQuaternion(qx, qy, qz, qw);
    tr.rotation = realscript::game::Quat{
        DoubleToFixed(qx), DoubleToFixed(qy), DoubleToFixed(qz), DoubleToFixed(qw)};
    gActiveWorld->SceneRuntime()->setLocalTransform(reid, tr);
    if (auto* rec = gActiveWorld->FindLiveEntityMutable(id)) {
        rec->localTransform.rotationEulerDeg = ft.rotationEulerDeg;
    }
    return true;
}

bool EngineWorld::ScriptHookLookAt3D(std::int64_t id, double tx, double ty, double tz) {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || id <= 0) return false;
    const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(id));
    if (reid == 0) return false;
    const FloatTransform3D wft = FloatTransform3D::FromDeterministic(gActiveWorld->SceneRuntime()->getWorldTransform(reid));
    const double dx = tx - static_cast<double>(wft.position.x);
    const double dy = ty - static_cast<double>(wft.position.y);
    const double dz = tz - static_cast<double>(wft.position.z);
    const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (!std::isfinite(len) || len <= 1e-6) return false;
    const double nx = dx / len;
    const double ny = std::clamp(dy / len, -1.0, 1.0);
    const double nz = dz / len;
    constexpr double kRadToDegD = 180.0 / 3.14159265358979323846;
    const double pitchDeg = std::asin(ny) * kRadToDegD;
    const double yawDeg = std::atan2(-nx, -nz) * kRadToDegD;
    return ScriptHookSetEntityRotation(id, pitchDeg, yawDeg, 0.0);
}

bool EngineWorld::ScriptHookSetEntityRotationZ(std::int64_t id, double degZ) {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || id <= 0) return false;
    const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(id));
    if (reid == 0) return false;
    auto tr = gActiveWorld->SceneRuntime()->getLocalTransform(reid);
    FloatTransform3D ft = FloatTransform3D::FromDeterministic(tr);
    ft.rotationEulerDeg.z = static_cast<float>(degZ);
    float qx = 0.0f, qy = 0.0f, qz = 0.0f, qw = 1.0f;
    ft.ToQuaternion(qx, qy, qz, qw);
    tr.rotation = realscript::game::Quat{
        DoubleToFixed(qx), DoubleToFixed(qy), DoubleToFixed(qz), DoubleToFixed(qw)};
    gActiveWorld->SceneRuntime()->setLocalTransform(reid, tr);
    if (auto* rec = gActiveWorld->FindLiveEntityMutable(id)) {
        rec->localTransform.rotationEulerDeg.z = static_cast<float>(degZ);
    }
    const std::uint64_t extId = gActiveWorld->ExternalIdForRuntime(reid);
    if (auto* body = gActiveWorld->Physics().FindBody2D(extId)) {
        body->rotationRad = degZ * (3.14159265358979323846 / 180.0);
    }
    return true;
}

bool EngineWorld::ScriptHookSetSpriteFlip2D(std::int64_t entityId, bool flipX, bool flipY) {
    if (!gActiveWorld || entityId <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(entityId);
    if (!rec || !rec->sprite2D.has_value()) return false;
    rec->sprite2D->flipX = flipX;
    rec->sprite2D->flipY = flipY;
    return true;
}

bool EngineWorld::ScriptHookSetSpriteSlice2D(std::int64_t entityId, const std::string& sliceName) {
    if (!gActiveWorld || entityId <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(entityId);
    if (!rec || !rec->sprite2D.has_value()) return false;
    rec->sprite2D->sliceName = sliceName;
    return true;
}

bool EngineWorld::ScriptHookSetSpriteColor2D(std::int64_t entityId, double r, double g, double b, double a) {
    if (!gActiveWorld || entityId <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(entityId);
    if (!rec || !rec->sprite2D.has_value()) return false;
    rec->sprite2D->color = {
        std::clamp(static_cast<float>(r), 0.0f, 2.0f),
        std::clamp(static_cast<float>(g), 0.0f, 2.0f),
        std::clamp(static_cast<float>(b), 0.0f, 2.0f),
        std::clamp(static_cast<float>(a), 0.0f, 1.0f)};
    return true;
}

bool EngineWorld::ScriptHookSetSpriteTexture2D(std::int64_t entityId, const std::string& texturePath) {
    if (!gActiveWorld || entityId <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(entityId);
    if (!rec) return false;
    if (!rec->sprite2D.has_value()) {
        rec->sprite2D = SpriteRenderer2D{};
    }
    rec->sprite2D->texturePath = texturePath;
    return true;
}

bool EngineWorld::ScriptHookSetSpriteUvRect2D(std::int64_t entityId, double u0, double v0, double u1, double v1) {
    if (!gActiveWorld || entityId <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(entityId);
    if (!rec) return false;
    if (!rec->sprite2D.has_value()) {
        rec->sprite2D = SpriteRenderer2D{};
    }
    rec->sprite2D->sliceName.clear();
    rec->sprite2D->uvRect = {
        static_cast<float>(u0),
        static_cast<float>(v0),
        static_cast<float>(u1),
        static_cast<float>(v1)};
    return true;
}

bool EngineWorld::ScriptHookSetSpriteSize2D(std::int64_t entityId, double width, double height) {
    if (!gActiveWorld || entityId <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(entityId);
    if (!rec) return false;
    if (!rec->sprite2D.has_value()) {
        rec->sprite2D = SpriteRenderer2D{};
    }
    rec->sprite2D->size = {
        std::max(0.01f, static_cast<float>(width)),
        std::max(0.01f, static_cast<float>(height))};
    return true;
}

bool EngineWorld::ScriptHookSetSpriteSortingOrder2D(std::int64_t entityId, std::int32_t sortingOrder) {
    if (!gActiveWorld || entityId <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(entityId);
    if (!rec || !rec->sprite2D.has_value()) return false;
    rec->sprite2D->sortingOrder = sortingOrder;
    return true;
}

bool EngineWorld::ScriptHookSetSpriteYSort2D(std::int64_t entityId, bool enabled) {
    if (!gActiveWorld || entityId <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(entityId);
    if (!rec || !rec->sprite2D.has_value()) return false;
    rec->sprite2D->ySortEnabled = enabled;
    return true;
}

bool EngineWorld::ScriptHookSetSpriteSecondaryTextures2D(
    std::int64_t entityId,
    const std::string& normalMapPath,
    const std::string& emissiveMapPath) {
    if (!gActiveWorld || entityId <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(entityId);
    if (!rec) return false;
    if (!rec->sprite2D.has_value()) {
        rec->sprite2D = SpriteRenderer2D{};
    }
    rec->sprite2D->normalMapPath = normalMapPath;
    rec->sprite2D->emissiveMapPath = emissiveMapPath;
    return true;
}

bool EngineWorld::ScriptHookSetSpriteMaskTint2D(
    std::int64_t entityId,
    double r,
    double g,
    double b,
    double weight) {
    if (!gActiveWorld || entityId <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(entityId);
    if (!rec) return false;
    if (!rec->sprite2D.has_value()) {
        rec->sprite2D = SpriteRenderer2D{};
    }
    rec->sprite2D->maskTint = {
        std::clamp(static_cast<float>(r), 0.0f, 2.0f),
        std::clamp(static_cast<float>(g), 0.0f, 2.0f),
        std::clamp(static_cast<float>(b), 0.0f, 2.0f),
        std::clamp(static_cast<float>(weight), 0.0f, 1.0f)};
    return true;
}

bool EngineWorld::ScriptHookSetSpriteTeamColor2D(std::int64_t entityId, double r, double g, double b) {
    return ScriptHookSetSpriteMaskTint2D(entityId, r, g, b, 1.0);
}

std::int32_t EngineWorld::ScriptHookSetEntitiesPosition2DBatch(
    const std::vector<std::int64_t>& entityIds,
    const std::vector<double>& xs,
    const std::vector<double>& ys,
    std::int32_t count) {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || count <= 0) return 0;
    const std::size_t n = std::min({
        static_cast<std::size_t>(count),
        entityIds.size(),
        xs.size(),
        ys.size()});
    auto* sceneRt = gActiveWorld->SceneRuntime();
    auto& phys = gActiveWorld->Physics();
    std::int32_t updated = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const std::int64_t id = entityIds[i];
        if (id <= 0) continue;
        const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(id));
        if (reid == 0) continue;
        const double x = xs[i];
        const double y = ys[i];
        auto tr = sceneRt->getLocalTransform(reid);
        tr.position.x = DoubleToFixed(x);
        tr.position.y = DoubleToFixed(y);
        sceneRt->setLocalTransform(reid, tr);
        const std::uint64_t extId = gActiveWorld->ExternalIdForRuntime(reid);
        (void)phys.SetBody2DPosition(extId, PhysicsVec2{x, y});
        const auto liveIt = gActiveWorld->runtimeToLiveIndex_.find(reid);
        if (liveIt != gActiveWorld->runtimeToLiveIndex_.end() &&
            liveIt->second < gActiveWorld->liveEntities_.size()) {
            auto& lp = gActiveWorld->liveEntities_[liveIt->second].resolved.localTransform.position;
            lp.x = static_cast<float>(x);
            lp.y = static_cast<float>(y);
        }
        ++updated;
    }
    return updated;
}

std::int32_t EngineWorld::ScriptHookSetSpritesUvFlip2DBatch(
    const std::vector<std::int64_t>& entityIds,
    const std::vector<double>& u0s,
    const std::vector<double>& v0s,
    const std::vector<double>& u1s,
    const std::vector<double>& v1s,
    const std::vector<bool>& flipXs,
    std::int32_t count) {
    if (!gActiveWorld || count <= 0) return 0;
    const std::size_t n = std::min({
        static_cast<std::size_t>(count),
        entityIds.size(),
        u0s.size(),
        v0s.size(),
        u1s.size(),
        v1s.size(),
        flipXs.size()});
    std::int32_t updated = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const std::int64_t id = entityIds[i];
        if (id <= 0) continue;
        auto* rec = gActiveWorld->FindLiveEntityMutable(id);
        if (!rec) continue;
        if (!rec->sprite2D.has_value()) {
            rec->sprite2D = SpriteRenderer2D{};
        }
        auto& sp = *rec->sprite2D;
        sp.sliceName.clear();
        sp.uvRect = {
            static_cast<float>(u0s[i]),
            static_cast<float>(v0s[i]),
            static_cast<float>(u1s[i]),
            static_cast<float>(v1s[i])};
        sp.flipX = flipXs[i];
        ++updated;
    }
    return updated;
}

bool EngineWorld::ScriptHookSetScriptInstructionBudget(std::int64_t budget) {
    if (!gActiveWorld || budget < 10'000) return false;
    gActiveWorld->SetScriptInstructionBudget(static_cast<std::uint64_t>(budget));
    return true;
}

void EngineWorld::SetScriptInstructionBudget(std::uint64_t budget) noexcept {
    scriptInstructionBudget_ = budget;
    if (sceneRuntime_ && budget > 0u) {
        realscript::runtime::ExecutionOptions opts{};
        opts.limits.instructionBudget = budget;
        sceneRuntime_->setExecutionOptions(std::move(opts));
    }
}

void EngineWorld::ScriptHookDrawOverlayRect2D(
    double x, double y, double w, double h,
    double r, double g, double b, double a,
    bool filled, std::int32_t sortOrder) {
    if (!gActiveWorld) return;
    const float fx = static_cast<float>(x);
    const float fy = static_cast<float>(y);
    const float fw = std::fabs(static_cast<float>(w));
    const float fh = std::fabs(static_cast<float>(h));
    if (fw < 1e-4f || fh < 1e-4f) return;
    const FloatColor col{
        std::clamp(static_cast<float>(r), 0.0f, 2.0f),
        std::clamp(static_cast<float>(g), 0.0f, 2.0f),
        std::clamp(static_cast<float>(b), 0.0f, 2.0f),
        std::clamp(static_cast<float>(a), 0.0f, 1.0f)};
    if (filled) {
        gActiveWorld->overlayQuads2D_.push_back(OverlayQuad2D{
            FloatVec2{fx + fw * 0.5f, fy + fh * 0.5f},
            FloatVec2{fw, fh},
            0.0f,
            col,
            sortOrder});
    } else {
        const float t = std::max(0.04f, std::min(fw, fh) * 0.04f);
        const float lineT = std::min(t, 0.08f);
        gActiveWorld->overlayQuads2D_.push_back(OverlayQuad2D{FloatVec2{fx + fw * 0.5f, fy + lineT * 0.5f}, FloatVec2{fw, lineT}, 0.0f, col, sortOrder});
        gActiveWorld->overlayQuads2D_.push_back(OverlayQuad2D{FloatVec2{fx + fw * 0.5f, fy + fh - lineT * 0.5f}, FloatVec2{fw, lineT}, 0.0f, col, sortOrder});
        gActiveWorld->overlayQuads2D_.push_back(OverlayQuad2D{FloatVec2{fx + lineT * 0.5f, fy + fh * 0.5f}, FloatVec2{lineT, fh}, 0.0f, col, sortOrder});
        gActiveWorld->overlayQuads2D_.push_back(OverlayQuad2D{FloatVec2{fx + fw - lineT * 0.5f, fy + fh * 0.5f}, FloatVec2{lineT, fh}, 0.0f, col, sortOrder});
    }
}

void EngineWorld::ScriptHookDrawOverlayLine2D(
    double x1, double y1, double x2, double y2,
    double thickness, double r, double g, double b, double a,
    std::int32_t sortOrder) {
    if (!gActiveWorld) return;
    const float dx = static_cast<float>(x2 - x1);
    const float dy = static_cast<float>(y2 - y1);
    const float len = std::sqrt(dx * dx + dy * dy);
    if (len < 1e-4f) return;
    const float t = std::max(0.02f, static_cast<float>(thickness));
    const FloatColor col{
        std::clamp(static_cast<float>(r), 0.0f, 2.0f),
        std::clamp(static_cast<float>(g), 0.0f, 2.0f),
        std::clamp(static_cast<float>(b), 0.0f, 2.0f),
        std::clamp(static_cast<float>(a), 0.0f, 1.0f)};
    gActiveWorld->overlayQuads2D_.push_back(OverlayQuad2D{
        FloatVec2{static_cast<float>(0.5 * (x1 + x2)), static_cast<float>(0.5 * (y1 + y2))},
        FloatVec2{len, t},
        std::atan2(dy, dx),
        col,
        sortOrder});
}

void EngineWorld::ScriptHookDrawOverlayCircle2D(
    double cx, double cy, double rx, double ry,
    double thickness, double r, double g, double b, double a,
    std::int32_t sortOrder) {
    if (!gActiveWorld) return;
    const double arx = std::fabs(rx);
    const double ary = std::fabs(ry);
    if (arx < 1e-4 || ary < 1e-4) return;
    constexpr int kSegs = 20;
    constexpr double kTwoPi = 6.28318530717958647692;
    for (int i = 0; i < kSegs; ++i) {
        const double a0 = (kTwoPi * static_cast<double>(i)) / static_cast<double>(kSegs);
        const double a1 = (kTwoPi * static_cast<double>(i + 1)) / static_cast<double>(kSegs);
        ScriptHookDrawOverlayLine2D(
            cx + std::cos(a0) * arx, cy + std::sin(a0) * ary,
            cx + std::cos(a1) * arx, cy + std::sin(a1) * ary,
            thickness, r, g, b, a, sortOrder);
    }
}

double EngineWorld::ScriptHookGetMouseNormX() noexcept {
    return gActiveWorld ? gActiveWorld->inputMap_.GetMouseNormX() : 0.5;
}

double EngineWorld::ScriptHookGetMouseNormY() noexcept {
    return gActiveWorld ? gActiveWorld->inputMap_.GetMouseNormY() : 0.5;
}

double EngineWorld::ScriptHookGetMouseWheelDelta() noexcept {
    return gActiveWorld ? gActiveWorld->inputMap_.GetMouseWheelDelta() : 0.0;
}

bool EngineWorld::ScriptHookIsMouseOverHud() noexcept {
    return gActiveWorld ? gActiveWorld->inputMap_.IsMouseOverHud() : false;
}

double EngineWorld::ScriptHookScreenToWorld2DX(double normX, double normY) noexcept {
    (void)normY;
    if (!gActiveWorld) return 0.0;
    const float aspect = (gActiveWorld->viewportHeight_ > 0u)
        ? (static_cast<float>(gActiveWorld->viewportWidth_) / static_cast<float>(gActiveWorld->viewportHeight_))
        : (16.0f / 9.0f);
    ViewportCamera cam{};
    if (!gActiveWorld->ResolveActivePlayCamera(aspect, cam)) return 0.0;
    const double ndcX = std::clamp(normX, 0.0, 1.0) * 2.0 - 1.0;
    const double halfH = std::max(0.2, static_cast<double>(cam.orthoHalfHeight));
    const double halfW = halfH * std::max(0.2, static_cast<double>(aspect));
    return static_cast<double>(cam.position.x) + ndcX * halfW;
}

double EngineWorld::ScriptHookScreenToWorld2DY(double normX, double normY) noexcept {
    (void)normX;
    if (!gActiveWorld) return 0.0;
    const float aspect = (gActiveWorld->viewportHeight_ > 0u)
        ? (static_cast<float>(gActiveWorld->viewportWidth_) / static_cast<float>(gActiveWorld->viewportHeight_))
        : (16.0f / 9.0f);
    ViewportCamera cam{};
    if (!gActiveWorld->ResolveActivePlayCamera(aspect, cam)) return 0.0;
    const double ndcY = 1.0 - std::clamp(normY, 0.0, 1.0) * 2.0;
    const double halfH = std::max(0.2, static_cast<double>(cam.orthoHalfHeight));
    return static_cast<double>(cam.position.y) + ndcY * halfH;
}

double EngineWorld::ScriptHookGetCameraOrthoHeight(std::int64_t camId) noexcept {
    if (!gActiveWorld || camId <= 0) return 6.0;
    const auto* rec = gActiveWorld->FindLiveEntityMutable(camId);
    if (!rec || !rec->camera.has_value()) return 6.0;
    return static_cast<double>(rec->camera->orthoHalfHeight);
}

bool EngineWorld::ScriptHookSetCameraOrthoHeight(std::int64_t camId, double halfHeight) {
    if (!gActiveWorld || camId <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(camId);
    if (!rec || !rec->camera.has_value()) return false;
    rec->camera->orthoHalfHeight = std::clamp(static_cast<float>(halfHeight), 1.5f, 64.0f);
    return true;
}

std::int64_t EngineWorld::ScriptHookOverlapBox2DFirst(
    double cx,
    double cy,
    double hx,
    double hy,
    std::int64_t ignoreEntityId) noexcept {
    if (!gActiveWorld) return 0;
    const double safeHx = std::max(0.001, std::fabs(hx));
    const double safeHy = std::max(0.001, std::fabs(hy));
    const std::uint64_t ignoreExt = (ignoreEntityId > 0)
        ? gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(ignoreEntityId))
        : 0u;
    const auto hits = gActiveWorld->Physics().OverlapBox2D(
        PhysicsVec2{cx, cy},
        PhysicsVec2{safeHx, safeHy},
        0xFFFFFFFFu,
        gActiveWorld->SceneRuntime());
    for (const std::uint64_t rawId : hits) {
        const std::uint64_t extId = gActiveWorld->NormalizeEntityId(rawId);
        if (extId == 0u || extId == ignoreExt) continue;
        if (gActiveWorld->pendingDestroyedExternalIds_.count(extId) > 0u) continue;
        if (gActiveWorld->SceneRuntime()) {
            const auto reid = gActiveWorld->LookupRuntimeEntity(extId);
            if (reid != 0 && (!gActiveWorld->SceneRuntime()->isEntityAlive(reid) ||
                              !gActiveWorld->SceneRuntime()->isActiveInHierarchy(reid))) {
                continue;
            }
        }
        return static_cast<std::int64_t>(extId);
    }
    return 0;
}

bool EngineWorld::ScriptHookSetHudText(const std::string& elementName, const std::string& text) {
    return gActiveWorld ? gActiveWorld->SetHudText(elementName, text) : false;
}

std::string EngineWorld::ScriptHookGetHudText(const std::string& elementName) {
    return gActiveWorld ? gActiveWorld->GetHudText(elementName) : std::string{};
}

bool EngineWorld::ScriptHookSetHudVisible(const std::string& elementName, bool visible) {
    return gActiveWorld ? gActiveWorld->SetHudVisible(elementName, visible) : false;
}

bool EngineWorld::ScriptHookSetHudState(const std::string& stateName) {
    return gActiveWorld ? gActiveWorld->SetHudState(stateName) : false;
}

bool EngineWorld::ScriptHookSetHudProgress(const std::string& elementName, double value01) {
    return gActiveWorld ? gActiveWorld->SetHudProgress(elementName, value01) : false;
}

bool EngineWorld::ScriptHookSetHudImageViewbox(const std::string& elementName, double vx, double vy, double vw, double vh) {
    return gActiveWorld ? gActiveWorld->SetHudImageViewbox(elementName, vx, vy, vw, vh) : false;
}

bool EngineWorld::ScriptHookSetHudData(const std::string& key, const std::string& payload) {
    return gActiveWorld ? gActiveWorld->SetHudData(key, payload) : false;
}

std::string EngineWorld::ScriptHookPollHudCommand() {
    return gActiveWorld ? gActiveWorld->PollHudCommand() : std::string{};
}

bool EngineWorld::ScriptHookSetEntityScale(std::int64_t id, double sx, double sy, double sz) {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || id <= 0) return false;
    const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(id));
    if (reid == 0) return false;
    auto tr = gActiveWorld->SceneRuntime()->getLocalTransform(reid);
    tr.scale = realscript::game::Vec3{DoubleToFixed(sx), DoubleToFixed(sy), DoubleToFixed(sz)};
    gActiveWorld->SceneRuntime()->setLocalTransform(reid, tr);
    return true;
}

bool EngineWorld::ScriptHookSetVelocity2D(std::int64_t id, double vx, double vy) noexcept {
    if (!gActiveWorld || id <= 0) return false;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    return gActiveWorld->Physics().SetBody2DVelocity(extId, PhysicsVec2{vx, vy});
}

double EngineWorld::ScriptHookGetVelocity2DX(std::int64_t id) noexcept {
    if (!gActiveWorld || id <= 0) return 0.0;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    return gActiveWorld->Physics().GetBody2DVelocity(extId).x;
}

double EngineWorld::ScriptHookGetVelocity2DY(std::int64_t id) noexcept {
    if (!gActiveWorld || id <= 0) return 0.0;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    return gActiveWorld->Physics().GetBody2DVelocity(extId).y;
}

bool EngineWorld::ScriptHookAddImpulse2D(std::int64_t id, double ix, double iy) noexcept {
    if (!gActiveWorld || id <= 0) return false;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    return gActiveWorld->Physics().AddImpulse2D(extId, PhysicsVec2{ix, iy});
}

bool EngineWorld::ScriptHookMoveAndSlide2D(std::int64_t id, double velX, double velY, double dt) {
    if (!gActiveWorld || !gActiveWorld->SceneRuntime() || id <= 0 || !std::isfinite(dt) || dt <= 0.0) {
        return false;
    }
    const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(id));
    if (reid == 0) return false;
    const std::uint64_t selfExtId = gActiveWorld->ExternalIdForRuntime(reid);

    auto tr = gActiveWorld->SceneRuntime()->getLocalTransform(reid);
    const double px = FixedToDouble(tr.position.x);
    const double py = FixedToDouble(tr.position.y);

    double hx = 0.45;
    double hy = 0.45;
    std::uint32_t colLayer = 1u;
    std::uint32_t colMask = 0xFFFFFFFFu;
    if (const auto selfCol = gActiveWorld->SceneRuntime()->getEntityCollider2D(reid); selfCol.has_value()) {
        hx = std::max(0.05, FixedToDouble(selfCol->halfExtents.x));
        hy = std::max(0.05, FixedToDouble(selfCol->halfExtents.y));
        colLayer = selfCol->collisionLayer != 0u ? selfCol->collisionLayer : 1u;
        colMask = selfCol->collisionMask != 0u ? selfCol->collisionMask : 0xFFFFFFFFu;
    } else if (const auto* selfBody = gActiveWorld->Physics().FindBody2D(selfExtId)) {
        hx = std::max(0.05, selfBody->halfExtents.x);
        hy = std::max(0.05, selfBody->halfExtents.y);
        colLayer = selfBody->layer;
        colMask = selfBody->mask;
    }

    if (auto* existingBody = gActiveWorld->Physics().FindBody2D(selfExtId)) {
        existingBody->position = {px, py};
        (void)gActiveWorld->Physics().SetBody2DPosition(selfExtId, PhysicsVec2{px, py});
    } else {
        RigidBodySpec2D kin{};
        kin.bodyType = RigidBodyType::Kinematic;
        kin.position = {px, py};
        kin.halfExtents = {hx, hy};
        kin.layer = colLayer;
        kin.mask = colMask;
        kin.fixedRotation = true;
        kin.active = true;
        gActiveWorld->Physics().SetBody2D(selfExtId, kin);
    }

    auto& charState = gActiveWorld->characterStates2D_[selfExtId];
    const CharacterSlideResult2D res = gActiveWorld->Physics().MoveAndSlide2D(
        selfExtId,
        PhysicsVec2{velX, velY},
        dt,
        charState.isOnFloor,
        charState.settings);

    if (res.isOnFloor) {
        charState.coyoteTimer = charState.coyoteTimeSec;
        charState.isOnFloor = true;
        charState.floorNormal = {res.floorNormalX, res.floorNormalY};
    } else {
        charState.coyoteTimer = std::max(0.0, charState.coyoteTimer - dt);
        charState.isOnFloor = (velY <= 0.0 && charState.coyoteTimer > 0.0);
        if (!charState.isOnFloor) {
            charState.floorNormal = {0.0, 1.0};
        }
    }
    charState.isOnWall = res.isOnWall;
    charState.isOnCeiling = res.isOnCeiling;

    tr.position.x = DoubleToFixed(res.posX);
    tr.position.y = DoubleToFixed(res.posY);
    gActiveWorld->SceneRuntime()->setLocalTransform(reid, tr);
    (void)gActiveWorld->Physics().SetBody2DPosition(selfExtId, PhysicsVec2{res.posX, res.posY});
    return charState.isOnFloor;
}

bool EngineWorld::ScriptHookIsOnFloor2D(std::int64_t id) noexcept {
    if (!gActiveWorld || id <= 0) return false;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto it = gActiveWorld->characterStates2D_.find(extId);
    return it != gActiveWorld->characterStates2D_.end() && it->second.isOnFloor;
}

bool EngineWorld::ScriptHookIsOnWall2D(std::int64_t id) noexcept {
    if (!gActiveWorld || id <= 0) return false;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto it = gActiveWorld->characterStates2D_.find(extId);
    return it != gActiveWorld->characterStates2D_.end() && it->second.isOnWall;
}

bool EngineWorld::ScriptHookIsOnCeiling2D(std::int64_t id) noexcept {
    if (!gActiveWorld || id <= 0) return false;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto it = gActiveWorld->characterStates2D_.find(extId);
    return it != gActiveWorld->characterStates2D_.end() && it->second.isOnCeiling;
}

double EngineWorld::ScriptHookGetFloorNormalX2D(std::int64_t id) noexcept {
    if (!gActiveWorld || id <= 0) return 0.0;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto it = gActiveWorld->characterStates2D_.find(extId);
    return it != gActiveWorld->characterStates2D_.end() ? it->second.floorNormal.x : 0.0;
}

double EngineWorld::ScriptHookGetFloorNormalY2D(std::int64_t id) noexcept {
    if (!gActiveWorld || id <= 0) return 1.0;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto it = gActiveWorld->characterStates2D_.find(extId);
    return it != gActiveWorld->characterStates2D_.end() ? it->second.floorNormal.y : 1.0;
}

bool EngineWorld::ScriptHookMotionSetFloat(std::int64_t id, const std::string& name, double val) {
    if (!gActiveWorld || id <= 0 || name.empty()) return false;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto it = gActiveWorld->motionInstances_.find(extId);
    if (it == gActiveWorld->motionInstances_.end()) return false;
    return gActiveWorld->motionRuntime_.SetInputFloatByName(it->second, name, static_cast<float>(val));
}

bool EngineWorld::ScriptHookMotionSetInt(std::int64_t id, const std::string& name, std::int32_t val) {
    if (!gActiveWorld || id <= 0 || name.empty()) return false;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto it = gActiveWorld->motionInstances_.find(extId);
    if (it == gActiveWorld->motionInstances_.end()) return false;
    return gActiveWorld->motionRuntime_.SetInputFloatByName(it->second, name, static_cast<float>(val));
}

bool EngineWorld::ScriptHookMotionSetBool(std::int64_t id, const std::string& name, bool val) {
    if (!gActiveWorld || id <= 0 || name.empty()) return false;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto it = gActiveWorld->motionInstances_.find(extId);
    if (it == gActiveWorld->motionInstances_.end()) return false;
    return gActiveWorld->motionRuntime_.SetInputBoolByName(it->second, name, val);
}

bool EngineWorld::ScriptHookMotionFireTrigger(std::int64_t id, const std::string& name) {
    if (!gActiveWorld || id <= 0 || name.empty()) return false;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto it = gActiveWorld->motionInstances_.find(extId);
    if (it == gActiveWorld->motionInstances_.end()) return false;
    return gActiveWorld->motionRuntime_.FireTriggerByName(it->second, name);
}

bool EngineWorld::ScriptHookMotionPlayState(std::int64_t id, const std::string& stateOrClipName) {
    if (!gActiveWorld || id <= 0 || stateOrClipName.empty()) return false;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto it = gActiveWorld->motionInstances_.find(extId);
    if (it == gActiveWorld->motionInstances_.end()) return false;
    const aero::motion::MotionInstanceHandle h = it->second;
    const auto* doc = gActiveWorld->motionRuntime_.GetDocumentView(h);
    if (!doc) return false;

    const std::uint32_t abIdx = gActiveWorld->motionRuntime_.GetArtboardIndex(h);
    if (abIdx < doc->artboards.size()) {
        const auto& ab = doc->artboards[abIdx];
        if (ab.stateMachinesRange.count > 0u) {
            const std::uint32_t smIdx = (ab.defaultStateMachineIdx < doc->stateMachines.size())
                ? ab.defaultStateMachineIdx
                : ab.stateMachinesRange.offset;
            if (smIdx < doc->stateMachines.size()) {
                const auto& sm = doc->stateMachines[smIdx];
                const auto layers = doc->smLayers.subspan(sm.layersRange.offset, sm.layersRange.count);
                for (std::uint32_t li = 0u; li < layers.size(); ++li) {
                    const auto states = doc->smStates.subspan(layers[li].statesRange.offset, layers[li].statesRange.count);
                    for (std::uint32_t si = 0u; si < states.size(); ++si) {
                        if (doc->ResolveString(states[si].name) == stateOrClipName) {
                            return gActiveWorld->motionRuntime_.TriggerLayerTransition(h, li, si, 0.08f);
                        }
                    }
                }
            }
        }
        const auto clips = doc->clips.subspan(ab.clipsRange.offset, ab.clipsRange.count);
        for (std::uint32_t ci = 0u; ci < clips.size(); ++ci) {
            if (doc->ResolveString(clips[ci].name) == stateOrClipName) {
                return gActiveWorld->motionRuntime_.PlayClip(h, ab.clipsRange.offset + ci, 0.0f);
            }
        }
    }
    return false;
}

bool EngineWorld::ScriptHookAnimSetFloat(std::int64_t id, const std::string& name, double val) {
    if (!gActiveWorld || id <= 0 || name.empty()) return false;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto it = gActiveWorld->anim2dInstances_.find(extId);
    if (it == gActiveWorld->anim2dInstances_.end()) return false;
    return gActiveWorld->anim2dRuntime_.SetFloat(it->second, name, static_cast<float>(val));
}

bool EngineWorld::ScriptHookAnimSetInt(std::int64_t id, const std::string& name, std::int32_t val) {
    if (!gActiveWorld || id <= 0 || name.empty()) return false;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto it = gActiveWorld->anim2dInstances_.find(extId);
    if (it == gActiveWorld->anim2dInstances_.end()) return false;
    return gActiveWorld->anim2dRuntime_.SetInt(it->second, name, val);
}

bool EngineWorld::ScriptHookAnimSetBool(std::int64_t id, const std::string& name, bool val) {
    if (!gActiveWorld || id <= 0 || name.empty()) return false;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto it = gActiveWorld->anim2dInstances_.find(extId);
    if (it == gActiveWorld->anim2dInstances_.end()) return false;
    return gActiveWorld->anim2dRuntime_.SetBool(it->second, name, val);
}

bool EngineWorld::ScriptHookAnimFireTrigger(std::int64_t id, const std::string& name) {
    if (!gActiveWorld || id <= 0 || name.empty()) return false;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto it = gActiveWorld->anim2dInstances_.find(extId);
    if (it == gActiveWorld->anim2dInstances_.end()) return false;
    return gActiveWorld->anim2dRuntime_.FireTrigger(it->second, name);
}

bool EngineWorld::ScriptHookAnimPlayState(std::int64_t id, const std::string& stateOrClipName) {
    if (!gActiveWorld || id <= 0 || stateOrClipName.empty()) return false;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto it = gActiveWorld->anim2dInstances_.find(extId);
    if (it == gActiveWorld->anim2dInstances_.end()) return false;
    const bool ok = gActiveWorld->anim2dRuntime_.PlayState(it->second, stateOrClipName);
    if (ok) gActiveWorld->SyncAnimator2DEntity(extId);
    return ok;
}

std::string EngineWorld::ScriptHookAnimGetCurrentState(std::int64_t id) {
    if (!gActiveWorld || id <= 0) return {};
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto it = gActiveWorld->anim2dInstances_.find(extId);
    if (it == gActiveWorld->anim2dInstances_.end()) return {};
    return std::string(gActiveWorld->anim2dRuntime_.GetCurrentStateName(it->second));
}

bool EngineWorld::ScriptHookAnimSetDirectionIndex(std::int64_t id, std::int32_t dir32) {
    if (!gActiveWorld || id <= 0) return false;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto it = gActiveWorld->anim2dInstances_.find(extId);
    if (it == gActiveWorld->anim2dInstances_.end()) return false;
    const bool ok = gActiveWorld->anim2dRuntime_.SetDirectionIndex(it->second, dir32);
    if (ok) gActiveWorld->SyncAnimator2DEntity(extId);
    return ok;
}

bool EngineWorld::ScriptHookAnimSetDirectionAngleDeg(std::int64_t id, double angleDeg) {
    if (!gActiveWorld || id <= 0) return false;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto it = gActiveWorld->anim2dInstances_.find(extId);
    if (it == gActiveWorld->anim2dInstances_.end()) return false;
    const bool ok = gActiveWorld->anim2dRuntime_.SetDirectionAngleDeg(it->second, static_cast<float>(angleDeg));
    if (ok) gActiveWorld->SyncAnimator2DEntity(extId);
    return ok;
}

bool EngineWorld::ScriptHookAnimSetDirectionVector(std::int64_t id, double dx, double dy) {
    if (!gActiveWorld || id <= 0) return false;
    if (std::fabs(dx) < 1e-6 && std::fabs(dy) < 1e-6) return false;
    constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
    const double bearingDeg = std::atan2(dx, dy) * kRadToDeg; // 0=+Y(N), 90=+X(E), 180=-Y(S), -90=-X(W)
    return ScriptHookAnimSetDirectionAngleDeg(id, bearingDeg);
}

bool EngineWorld::ScriptHookAnimSetSpeed(std::int64_t id, double speed) {
    if (!gActiveWorld || id <= 0) return false;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto it = gActiveWorld->anim2dInstances_.find(extId);
    if (it == gActiveWorld->anim2dInstances_.end()) return false;
    return gActiveWorld->anim2dRuntime_.SetSpeed(it->second, static_cast<float>(speed));
}

bool EngineWorld::ScriptHookAnimForceFrame(std::int64_t id, const std::string& clipName, std::int32_t frameIdx) {
    if (!gActiveWorld || id <= 0 || clipName.empty() || frameIdx < 0) return false;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto it = gActiveWorld->anim2dInstances_.find(extId);
    if (it == gActiveWorld->anim2dInstances_.end()) return false;
    const bool ok = gActiveWorld->anim2dRuntime_.ForceFrame(it->second, clipName, static_cast<std::uint32_t>(frameIdx));
    if (ok) gActiveWorld->SyncAnimator2DEntity(extId);
    return ok;
}

double EngineWorld::ScriptHookGetSocketWorldX(std::int64_t id, const std::string& socketName) {
    if (!gActiveWorld || !gActiveWorld->sceneRuntime_ || id <= 0 || socketName.empty()) return 0.0;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto reid = gActiveWorld->LookupRuntimeEntity(extId);
    if (reid == 0) return 0.0;
    const auto wtr = gActiveWorld->sceneRuntime_->getWorldTransform(reid);
    const double px = FixedToDouble(wtr.position.x);
    const auto it = gActiveWorld->anim2dInstances_.find(extId);
    if (it == gActiveWorld->anim2dInstances_.end()) return px;
    anim2d::Anim2DEvaluatedSocket sk{};
    if (!gActiveWorld->anim2dRuntime_.FindEvaluatedSocket(it->second, socketName, sk)) return px;
    const auto euler = FloatTransform3D::FromDeterministic(wtr).rotationEulerDeg;
    const double rotRad = euler.z * (3.14159265358979323846 / 180.0);
    const double sx = FixedToDouble(wtr.scale.x);
    const double sy = FixedToDouble(wtr.scale.y);
    const double lx = sk.localX * sx;
    const double ly = sk.localY * sy;
    return px + (lx * std::cos(rotRad) - ly * std::sin(rotRad));
}

double EngineWorld::ScriptHookGetSocketWorldY(std::int64_t id, const std::string& socketName) {
    if (!gActiveWorld || !gActiveWorld->sceneRuntime_ || id <= 0 || socketName.empty()) return 0.0;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto reid = gActiveWorld->LookupRuntimeEntity(extId);
    if (reid == 0) return 0.0;
    const auto wtr = gActiveWorld->sceneRuntime_->getWorldTransform(reid);
    const double py = FixedToDouble(wtr.position.y);
    const auto it = gActiveWorld->anim2dInstances_.find(extId);
    if (it == gActiveWorld->anim2dInstances_.end()) return py;
    anim2d::Anim2DEvaluatedSocket sk{};
    if (!gActiveWorld->anim2dRuntime_.FindEvaluatedSocket(it->second, socketName, sk)) return py;
    const auto euler = FloatTransform3D::FromDeterministic(wtr).rotationEulerDeg;
    const double rotRad = euler.z * (3.14159265358979323846 / 180.0);
    const double sx = FixedToDouble(wtr.scale.x);
    const double sy = FixedToDouble(wtr.scale.y);
    const double lx = sk.localX * sx;
    const double ly = sk.localY * sy;
    return py + (lx * std::sin(rotRad) + ly * std::cos(rotRad));
}

double EngineWorld::ScriptHookGetSocketWorldRotDeg(std::int64_t id, const std::string& socketName) {
    if (!gActiveWorld || !gActiveWorld->sceneRuntime_ || id <= 0 || socketName.empty()) return 0.0;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto reid = gActiveWorld->LookupRuntimeEntity(extId);
    if (reid == 0) return 0.0;
    const auto wtr = gActiveWorld->sceneRuntime_->getWorldTransform(reid);
    const auto euler = FloatTransform3D::FromDeterministic(wtr).rotationEulerDeg;
    const auto it = gActiveWorld->anim2dInstances_.find(extId);
    if (it == gActiveWorld->anim2dInstances_.end()) return euler.z;
    anim2d::Anim2DEvaluatedSocket sk{};
    if (!gActiveWorld->anim2dRuntime_.FindEvaluatedSocket(it->second, socketName, sk)) return euler.z;
    return euler.z + static_cast<double>(sk.rotationDeg);
}

bool EngineWorld::ScriptHookAttachToSocket(
    std::int64_t childId,
    std::int64_t parentId,
    const std::string& socketName) {
    if (!gActiveWorld || !gActiveWorld->sceneRuntime_ || childId <= 0) return false;
    const std::uint64_t childExt = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(childId));
    const std::uint64_t parentExt = parentId > 0 ? gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(parentId)) : 0u;
    const auto childReid = gActiveWorld->LookupRuntimeEntity(childExt);
    if (childReid == 0) return false;
    if (parentExt != 0u) {
        const auto parentReid = gActiveWorld->LookupRuntimeEntity(parentExt);
        if (parentReid == 0 || !gActiveWorld->sceneRuntime_->setParent(childReid, parentReid)) {
            return false;
        }
    }
    const auto liveIt = gActiveWorld->runtimeToLiveIndex_.find(childReid);
    if (liveIt != gActiveWorld->runtimeToLiveIndex_.end() && liveIt->second < gActiveWorld->liveEntities_.size()) {
        auto& rec = gActiveWorld->liveEntities_[liveIt->second].resolved;
        rec.parentId = parentExt;
        if (!rec.socket2D.has_value()) {
            rec.socket2D.emplace();
        }
        rec.socket2D->socketName = socketName;
        gActiveWorld->SyncSocketMountedChildren(0.0);
        return true;
    }
    return false;
}

bool EngineWorld::ScriptHookUnmountFromSocket(std::int64_t childId) {
    if (!gActiveWorld || !gActiveWorld->sceneRuntime_ || childId <= 0) return false;
    const std::uint64_t childExt = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(childId));
    const auto childReid = gActiveWorld->LookupRuntimeEntity(childExt);
    if (childReid == 0) return false;
    (void)gActiveWorld->sceneRuntime_->setParent(childReid, 0);
    const auto liveIt = gActiveWorld->runtimeToLiveIndex_.find(childReid);
    if (liveIt != gActiveWorld->runtimeToLiveIndex_.end() && liveIt->second < gActiveWorld->liveEntities_.size()) {
        auto& rec = gActiveWorld->liveEntities_[liveIt->second].resolved;
        rec.parentId = 0u;
        rec.socket2D.reset();
        return true;
    }
    return false;
}

bool EngineWorld::ScriptHookAddSpriteRenderer2D(
    std::int64_t id,
    const std::string& texturePath,
    const std::string& sliceName,
    double width,
    double height,
    std::int32_t sortingOrder,
    bool ySort) {
    if (!gActiveWorld || id <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec) return false;
    if (!rec->sprite2D.has_value()) {
        rec->sprite2D = SpriteRenderer2D{};
    }
    rec->sprite2D->texturePath = texturePath;
    rec->sprite2D->sliceName = sliceName;
    rec->sprite2D->size = {
        std::max(0.01f, static_cast<float>(width)),
        std::max(0.01f, static_cast<float>(height))};
    rec->sprite2D->sortingOrder = sortingOrder;
    rec->sprite2D->ySortEnabled = ySort;
    return true;
}

bool EngineWorld::ScriptHookSetSpriteMaskTint(std::int64_t id, double r, double g, double b, double a) {
    if (!gActiveWorld || id <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec) return false;
    if (!rec->sprite2D.has_value()) rec->sprite2D = SpriteRenderer2D{};
    rec->sprite2D->maskTint = FloatColor{
        static_cast<float>(r),
        static_cast<float>(g),
        static_cast<float>(b),
        static_cast<float>(a)};
    return true;
}

bool EngineWorld::ScriptHookParticleEmitBurst(std::int64_t id, std::int32_t count) {
    if (!gActiveWorld || id <= 0 || count <= 0) return false;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->particleEmitter2D.has_value()) return false;
    auto& list = gActiveWorld->particleBursts2D_[extId];
    const float now = static_cast<float>(gActiveWorld->elapsedTime_);
    const int capped = std::clamp(count, 1, 128);
    for (int i = 0; i < capped; ++i) {
        list.push_back(now);
    }
    return true;
}

bool EngineWorld::ScriptHookSetParticleEmitting2D(std::int64_t id, bool emitting) {
    if (!gActiveWorld || id <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec || !rec->particleEmitter2D.has_value()) return false;
    rec->particleEmitter2D->emitting = emitting;
    return true;
}

bool EngineWorld::ScriptHookAddAnimator2D(
    std::int64_t id,
    const std::string& controllerPath,
    const std::string& initialState,
    bool autoPlay,
    double pixelsPerUnit) {
    if (!gActiveWorld || id <= 0 || controllerPath.empty()) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec) return false;
    if (const auto aIt = gActiveWorld->anim2dInstances_.find(rec->id);
        aIt != gActiveWorld->anim2dInstances_.end()) {
        gActiveWorld->anim2dRuntime_.DestroyInstanceDeferred(aIt->second);
        gActiveWorld->anim2dInstances_.erase(aIt);
    }
    Animator2DData a2{};
    a2.controllerPath = controllerPath;
    a2.initialState = initialState;
    a2.autoPlay = autoPlay;
    a2.pixelsPerUnit = (pixelsPerUnit > 0.0) ? static_cast<float>(pixelsPerUnit) : 100.0f;
    rec->animator2D = a2;
    if (!rec->sprite2D.has_value()) rec->sprite2D = SpriteRenderer2D{};
    gActiveWorld->AttachEntityAnimator2D(rec->id, *rec->animator2D);
    return gActiveWorld->anim2dInstances_.find(rec->id) != gActiveWorld->anim2dInstances_.end();
}

std::int64_t EngineWorld::ScriptHookInstantiateAnim2D(
    const std::string& controllerPath,
    double x,
    double y,
    double z) {
    if (!gActiveWorld || !gActiveWorld->sceneRuntime_ || controllerPath.empty()) return 0;
    const std::filesystem::path p(controllerPath);
    const std::string stem = p.stem().string();
    const std::int64_t id = ScriptHookSpawnEntity(stem.empty() ? std::string("Actor2D") : stem);
    if (id <= 0) return 0;
    const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(id));
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec) return 0;
    rec->localTransform.position = {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};
    if (reid != 0) {
        gActiveWorld->sceneRuntime_->setLocalTransform(reid, rec->localTransform.ToDeterministic());
    }
    rec->sprite2D = SpriteRenderer2D{};
    Animator2DData a2{};
    a2.controllerPath = controllerPath;
    a2.autoPlay = true;
    rec->animator2D = a2;
    gActiveWorld->AttachEntityAnimator2D(rec->id, *rec->animator2D);
    return id;
}

bool EngineWorld::ScriptHookAddMotionScene(
    std::int64_t id,
    const std::string& sourcePath,
    const std::string& stateMachine,
    bool autoPlay,
    double pixelsPerUnit) {
    if (!gActiveWorld || id <= 0 || sourcePath.empty()) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec) return false;
    if (const auto mIt = gActiveWorld->motionInstances_.find(rec->id);
        mIt != gActiveWorld->motionInstances_.end()) {
        gActiveWorld->motionRuntime_.DestroyInstanceDeferred(mIt->second);
        gActiveWorld->motionInstances_.erase(mIt);
    }
    MotionSceneData ms{};
    ms.sourcePath = sourcePath;
    ms.stateMachine = stateMachine;
    ms.autoPlay = autoPlay;
    ms.pixelsPerUnit = (pixelsPerUnit > 0.0) ? static_cast<float>(pixelsPerUnit) : 200.0f;
    ms.syncHitboxesToPhysics = true;
    rec->motionScene = ms;
    gActiveWorld->AttachEntityMotionInstance(rec->id, *rec->motionScene);
    return gActiveWorld->motionInstances_.find(rec->id) != gActiveWorld->motionInstances_.end();
}

bool EngineWorld::ScriptHookAttachScript(std::int64_t id, const std::string& typeName) {
    if (!gActiveWorld || !gActiveWorld->sceneRuntime_ || !gActiveWorld->scriptRuntime_ ||
        id <= 0 || typeName.empty()) {
        return false;
    }
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    const auto reid = gActiveWorld->LookupRuntimeEntity(extId);
    if (reid == 0) return false;
    ScopedActiveEntity entScope(static_cast<std::int64_t>(extId));
    realscript::game::SceneScriptOptions attachOpts{};
    attachOpts.owner = realscript::runtime::Value{
        realscript::runtime::LongValue{static_cast<std::int64_t>(extId)}};
    if (!gActiveWorld->sceneRuntime_->attachComponent(reid, typeName, attachOpts)) {
        return false;
    }
    (void)gActiveWorld->sceneRuntime_->setComponentEnabled(reid, typeName, true);
    if (auto* rec = gActiveWorld->FindLiveEntityMutable(id)) {
        bool exists = false;
        for (auto& sc : rec->scripts) {
            if (sc.canonicalTypeName == typeName) {
                sc.enabled = true;
                exists = true;
                break;
            }
        }
        if (!exists) {
            rec->scripts.push_back(ScriptComponentData{typeName, true, {}});
        }
    }
    return true;
}

bool EngineWorld::ApplyDynamicScriptProperty(
    std::int64_t id,
    const std::string& typeName,
    const std::string& propName,
    const ScenePropertyValue& val) {
    if (!gActiveWorld || id <= 0 || typeName.empty() || propName.empty()) {
        return false;
    }
    if (!gActiveWorld->SetLiveScriptProperty(static_cast<std::uint64_t>(id), typeName, propName, val)) {
        return false;
    }
    if (auto* rec = gActiveWorld->FindLiveEntityMutable(id)) {
        for (auto& sc : rec->scripts) {
            if (sc.canonicalTypeName == typeName) {
                sc.properties[propName] = val;
                break;
            }
        }
    }
    return true;
}

bool EngineWorld::ScriptHookSetScriptInt(
    std::int64_t id,
    const std::string& typeName,
    const std::string& propName,
    std::int32_t val) {
    return ApplyDynamicScriptProperty(
        id, typeName, propName,
        ScenePropertyValue(static_cast<std::int64_t>(val)));
}

bool EngineWorld::ScriptHookSetScriptFloat(
    std::int64_t id,
    const std::string& typeName,
    const std::string& propName,
    double val) {
    return ApplyDynamicScriptProperty(
        id, typeName, propName,
        ScenePropertyValue(val));
}

void EngineWorld::ScriptHookAddCameraTrauma(double amount) noexcept {
    if (gActiveWorld) {
        gActiveWorld->AddCameraTrauma(static_cast<float>(amount));
    }
}

bool EngineWorld::ScriptHookSetVelocity3D(std::int64_t id, double vx, double vy, double vz) noexcept {
    if (!gActiveWorld || id <= 0) return false;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    return gActiveWorld->Physics().SetBody3DVelocity(extId, PhysicsVec3{vx, vy, vz});
}

double EngineWorld::ScriptHookGetVelocity3DX(std::int64_t id) noexcept {
    if (!gActiveWorld || id <= 0) return 0.0;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    return gActiveWorld->Physics().GetBody3DVelocity(extId).x;
}

double EngineWorld::ScriptHookGetVelocity3DY(std::int64_t id) noexcept {
    if (!gActiveWorld || id <= 0) return 0.0;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    return gActiveWorld->Physics().GetBody3DVelocity(extId).y;
}

double EngineWorld::ScriptHookGetVelocity3DZ(std::int64_t id) noexcept {
    if (!gActiveWorld || id <= 0) return 0.0;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    return gActiveWorld->Physics().GetBody3DVelocity(extId).z;
}

bool EngineWorld::ScriptHookAddImpulse3D(std::int64_t id, double ix, double iy, double iz) noexcept {
    if (!gActiveWorld || id <= 0) return false;
    const std::uint64_t extId = gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(id));
    return gActiveWorld->Physics().AddImpulse3D(extId, PhysicsVec3{ix, iy, iz});
}

bool EngineWorld::ScriptHookMoveAndSlide3D(std::int64_t id, double vx, double vy, double vz, double dt) {
    if (!gActiveWorld || id <= 0) return false;
    return gActiveWorld->MoveAndSlide3D(static_cast<std::uint64_t>(id), PhysicsVec3{vx, vy, vz}, dt);
}

bool EngineWorld::ScriptHookIsOnFloor3D(std::int64_t id) noexcept {
    if (!gActiveWorld || id <= 0) return false;
    return gActiveWorld->IsCharacterOnFloor3D(static_cast<std::uint64_t>(id));
}

bool EngineWorld::ScriptHookIsOnWall3D(std::int64_t id) noexcept {
    if (!gActiveWorld || id <= 0) return false;
    return gActiveWorld->IsCharacterOnWall3D(static_cast<std::uint64_t>(id));
}

std::int64_t EngineWorld::ScriptHookBakeNavMesh3D(double cellSize, double agentRadius) {
    if (!gActiveWorld) return 0;
    NavMeshBakeSettings s{};
    if (std::isfinite(cellSize) && cellSize > 0.05) s.cellSize = static_cast<float>(cellSize);
    if (std::isfinite(agentRadius) && agentRadius >= 0.0) s.agentRadius = static_cast<float>(agentRadius);
    return static_cast<std::int64_t>(gActiveWorld->BakeNavMesh3D(s));
}

bool EngineWorld::ScriptHookSetNavAgentTarget3D(std::int64_t id, double tx, double ty, double tz) {
    if (!gActiveWorld || id <= 0) return false;
    return gActiveWorld->SetNavAgentTarget3D(
        static_cast<std::uint64_t>(id),
        FloatVec3{static_cast<float>(tx), static_cast<float>(ty), static_cast<float>(tz)});
}

bool EngineWorld::ScriptHookPlayAnim3D(std::int64_t id, const std::string& clipName, bool loop) {
    if (!gActiveWorld || id <= 0) return false;
    return gActiveWorld->PlayAnimation3D(static_cast<std::uint64_t>(id), clipName, loop);
}

bool EngineWorld::ScriptHookCrossFadeAnim3D(std::int64_t id, const std::string& clipName, double fadeSec, bool loop) {
    if (!gActiveWorld || id <= 0) return false;
    return gActiveWorld->CrossFadeAnimation3D(
        static_cast<std::uint64_t>(id), clipName, static_cast<float>(fadeSec), loop);
}

std::int64_t EngineWorld::ScriptHookRaycast2DHitEntity(double ox, double oy, double dx, double dy, double maxDist) noexcept {
    if (!gActiveWorld) return 0;
    const auto hit = gActiveWorld->Raycast2D(PhysicsVec2{ox, oy}, PhysicsVec2{dx, dy}, maxDist);
    return hit ? static_cast<std::int64_t>(hit->entity) : 0;
}

std::int64_t EngineWorld::ScriptHookRaycast3DHitEntity(
    double ox,
    double oy,
    double oz,
    double dx,
    double dy,
    double dz,
    double maxDist) noexcept {
    if (!gActiveWorld) return 0;
    const auto hit = gActiveWorld->Raycast3D(PhysicsVec3{ox, oy, oz}, PhysicsVec3{dx, dy, dz}, maxDist);
    return hit ? static_cast<std::int64_t>(hit->entity) : 0;
}

double EngineWorld::ScriptHookRaycast3DDistance(
    double ox,
    double oy,
    double oz,
    double dx,
    double dy,
    double dz,
    double maxDist) noexcept {
    if (!gActiveWorld) return -1.0;
    const auto hit = gActiveWorld->Raycast3D(PhysicsVec3{ox, oy, oz}, PhysicsVec3{dx, dy, dz}, maxDist);
    return hit ? hit->distance : -1.0;
}

std::int64_t EngineWorld::ScriptHookOverlapSphere3DFirst(
    double cx,
    double cy,
    double cz,
    double r,
    std::int64_t ignoreEntityId) noexcept {
    if (!gActiveWorld) return 0;
    const double safeR = std::max(0.001, std::fabs(r));
    const std::uint64_t ignoreExt = (ignoreEntityId > 0)
        ? gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(ignoreEntityId))
        : 0u;
    const auto hits = gActiveWorld->Physics().OverlapSphere3D(
        PhysicsVec3{cx, cy, cz},
        safeR,
        0xFFFFFFFFu,
        gActiveWorld->SceneRuntime());
    for (const std::uint64_t rawId : hits) {
        const std::uint64_t extId = gActiveWorld->NormalizeEntityId(rawId);
        if (extId == 0u || extId == ignoreExt) continue;
        if (gActiveWorld->pendingDestroyedExternalIds_.count(extId) > 0u) continue;
        if (gActiveWorld->SceneRuntime()) {
            const auto reid = gActiveWorld->LookupRuntimeEntity(extId);
            if (reid != 0 && (!gActiveWorld->SceneRuntime()->isEntityAlive(reid) ||
                              !gActiveWorld->SceneRuntime()->isActiveInHierarchy(reid))) {
                continue;
            }
        }
        return static_cast<std::int64_t>(extId);
    }
    return 0;
}

bool EngineWorld::ScriptHookSetLightIntensity3D(std::int64_t id, double intensity) {
    if (!gActiveWorld || id <= 0 || !std::isfinite(intensity)) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec) return false;
    const float clamped = std::max(0.0f, static_cast<float>(intensity));
    bool updated = false;
    if (rec->pointLight3D.has_value()) { rec->pointLight3D->intensity = clamped; updated = true; }
    if (rec->spotLight3D.has_value()) { rec->spotLight3D->intensity = clamped; updated = true; }
    if (rec->dirLight3D.has_value()) { rec->dirLight3D->intensity = clamped; updated = true; }
    return updated;
}

bool EngineWorld::ScriptHookSetLightColor3D(std::int64_t id, double r, double g, double b) {
    if (!gActiveWorld || id <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec) return false;
    const float cr = std::clamp(static_cast<float>(r), 0.0f, 10.0f);
    const float cg = std::clamp(static_cast<float>(g), 0.0f, 10.0f);
    const float cb = std::clamp(static_cast<float>(b), 0.0f, 10.0f);
    bool updated = false;
    if (rec->pointLight3D.has_value()) {
        rec->pointLight3D->color = {cr, cg, cb, rec->pointLight3D->color.a};
        updated = true;
    }
    if (rec->spotLight3D.has_value()) {
        rec->spotLight3D->color = {cr, cg, cb, rec->spotLight3D->color.a};
        updated = true;
    }
    if (rec->dirLight3D.has_value()) {
        rec->dirLight3D->color = {cr, cg, cb, rec->dirLight3D->color.a};
        updated = true;
    }
    return updated;
}

const TileSetAsset* EngineWorld::GetOrLoadRuntimeTileSet(const std::string& relPath) {
    if (relPath.empty()) return nullptr;
    const auto it = tileSetRuntimeCache_.find(relPath);
    if (it != tileSetRuntimeCache_.end()) {
        return &it->second;
    }
    const std::string resolved = ResolveRuntimeAssetPath(relPath);
    TileSetAsset ts{};
    if (ts.LoadFromFile(std::filesystem::path(resolved), nullptr)) {
        auto [insIt, _] = tileSetRuntimeCache_.emplace(relPath, std::move(ts));
        return &insIt->second;
    }
    return nullptr;
}

void EngineWorld::RebuildDerivedTilemapLayers() {
    auto findGridFor = [&](const FlattenedEntity& fe) -> std::uint64_t {
        if (fe.resolved.tilemapGrid.has_value()) return fe.documentEntityId != 0 ? fe.documentEntityId : fe.resolved.id;
        std::uint64_t pid = fe.resolved.parentId;
        int guard = 0;
        while (pid != 0u && guard++ < 128) {
            for (const auto& cand : liveEntities_) {
                const std::uint64_t cid = cand.documentEntityId != 0 ? cand.documentEntityId : cand.resolved.id;
                if (cid == pid) {
                    if (cand.resolved.tilemapGrid.has_value()) return cid;
                    pid = cand.resolved.parentId;
                    break;
                }
            }
            if (guard > 120) break;
        }
        return 0u;
    };

    for (auto& fe : liveEntities_) {
        if (!fe.resolved.tilemapLayer.has_value()) continue;
        auto& tl = *fe.resolved.tilemapLayer;
        if (tl.layerMode != static_cast<int>(TileLayerMode::Derived)) continue;

        const std::uint64_t gridId = findGridFor(fe);
        const TilemapGrid* pg = nullptr;
        for (const auto& cand : liveEntities_) {
            const std::uint64_t cid = cand.documentEntityId != 0 ? cand.documentEntityId : cand.resolved.id;
            if (cid == gridId && cand.resolved.tilemapGrid.has_value()) {
                pg = &(*cand.resolved.tilemapGrid);
                break;
            }
        }
        const int ew = tl.width > 0 ? tl.width : (pg ? pg->width : 8);
        const int eh = tl.height > 0 ? tl.height : (pg ? pg->height : 4);
        std::vector<const TilemapLayerComponent*> visuals;
        std::vector<const TilemapLayerComponent*> overrides;
        for (const auto& sib : liveEntities_) {
            if (!sib.resolved.tilemapLayer.has_value() || !sib.resolved.active) continue;
            if (findGridFor(sib) != gridId) continue;
            const auto& stl = *sib.resolved.tilemapLayer;
            if (stl.layerKind == static_cast<int>(TilemapLayerKind::Visual) && stl.layerMode != static_cast<int>(TileLayerMode::Override)) {
                visuals.push_back(&stl);
            } else if (stl.layerKind == tl.layerKind && stl.layerMode == static_cast<int>(TileLayerMode::Override)) {
                overrides.push_back(&stl);
            }
        }
        std::sort(visuals.begin(), visuals.end(), [](const TilemapLayerComponent* a, const TilemapLayerComponent* b) {
            return a->sortingOrder < b->sortingOrder;
        });
        const std::string effTsAsset = !tl.tileSetPath.empty() ? tl.tileSetPath : (pg ? pg->tileSetPath : std::string{});
        const std::string effTsPath = !tl.tilesetPath.empty() ? tl.tilesetPath : (pg ? pg->tilesetPath : std::string{});
        const TileSetAsset* tsAsset = !effTsAsset.empty()
            ? GetOrLoadRuntimeTileSet(effTsAsset)
            : ((effTsPath.size() > 9u && effTsPath.compare(effTsPath.size() - 9u, 9u, ".atileset") == 0)
                ? GetOrLoadRuntimeTileSet(effTsPath)
                : nullptr);
        if (!tsAsset && !visuals.empty()) {
            const std::string vAsset = visuals.back()->tileSetPath;
            const std::string vLegacy = visuals.back()->tilesetPath;
            if (!vAsset.empty()) tsAsset = GetOrLoadRuntimeTileSet(vAsset);
            else if (vLegacy.size() > 9u && vLegacy.compare(vLegacy.size() - 9u, 9u, ".atileset") == 0) {
                tsAsset = GetOrLoadRuntimeTileSet(vLegacy);
            }
        }
        TextureImportMetadata tmpMeta{};
        const TextureImportMetadata* legacyMeta = nullptr;
        if (!tsAsset && !effTsPath.empty()) {
            const std::string resolved = ResolveRuntimeAssetPath(effTsPath);
            if (TextureLoader::LoadImportMetadataForTexture(std::filesystem::path(resolved), tmpMeta) && tmpMeta.valid) {
                legacyMeta = &tmpMeta;
            }
        }
        tl.DeriveFromVisualLayers(ew, eh, visuals, tsAsset, legacyMeta);
        for (const auto* ov : overrides) {
            tl.ApplyOverrideLayer(ew, eh, *ov);
        }
    }
}

namespace {

struct ResolvedTilemapCtx {
    EntityRecord* gridEntity = nullptr;
    TilemapGrid* grid = nullptr;
    EntityRecord* layerEntity = nullptr;
    TilemapLayerComponent* layer = nullptr;
    std::vector<EntityRecord*> siblingLayers;
    int width = 8;
    int height = 4;
    float originX = 0.0f;
    float originY = 0.0f;
};

bool ResolveTilemapContext(EngineWorld&, std::vector<FlattenedEntity>& entities, std::int64_t id, ResolvedTilemapCtx& out) {
    EntityRecord* target = nullptr;
    for (auto& fe : entities) {
        const std::uint64_t cid = fe.documentEntityId != 0 ? fe.documentEntityId : fe.resolved.id;
        if (static_cast<std::int64_t>(cid) == id || static_cast<std::int64_t>(fe.resolved.id) == id) {
            target = &fe.resolved;
            break;
        }
    }
    if (!target) {
        for (auto& fe : entities) {
            if (fe.resolved.tilemapGrid.has_value() || fe.resolved.tilemapLayer.has_value()) {
                target = &fe.resolved;
                break;
            }
        }
    }
    if (!target) return false;

    if (target->tilemapGrid.has_value()) {
        out.gridEntity = target;
        out.grid = &(*target->tilemapGrid);
    } else if (target->tilemapLayer.has_value()) {
        out.layerEntity = target;
        out.layer = &(*target->tilemapLayer);
        std::uint64_t pid = target->parentId;
        int guard = 0;
        while (pid != 0u && guard++ < 64) {
            for (auto& fe : entities) {
                const std::uint64_t cid = fe.documentEntityId != 0 ? fe.documentEntityId : fe.resolved.id;
                if (cid == pid) {
                    if (fe.resolved.tilemapGrid.has_value()) {
                        out.gridEntity = &fe.resolved;
                        out.grid = &(*fe.resolved.tilemapGrid);
                        pid = 0u;
                    } else {
                        pid = fe.resolved.parentId;
                    }
                    break;
                }
            }
        }
    } else {
        return false;
    }

    const std::uint64_t gridDocId = out.gridEntity ? out.gridEntity->id : 0u;
    for (auto& fe : entities) {
        if (!fe.resolved.tilemapLayer.has_value()) continue;
        if (out.gridEntity == nullptr) {
            if (&fe.resolved == out.layerEntity) out.siblingLayers.push_back(&fe.resolved);
        } else if (fe.resolved.parentId == gridDocId) {
            out.siblingLayers.push_back(&fe.resolved);
            if (!out.layer && fe.resolved.tilemapLayer->layerKind == 0) {
                out.layerEntity = &fe.resolved;
                out.layer = &(*fe.resolved.tilemapLayer);
            }
        }
    }
    if (out.grid) {
        out.width = out.grid->width;
        out.height = out.grid->height;
        out.originX = out.gridEntity->localTransform.position.x;
        out.originY = out.gridEntity->localTransform.position.y;
    } else if (out.layer) {
        out.width = out.layer->width > 0 ? out.layer->width : 8;
        out.height = out.layer->height > 0 ? out.layer->height : 4;
        out.originX = out.layerEntity->localTransform.position.x;
        out.originY = out.layerEntity->localTransform.position.y;
    }
    return true;
}

} // namespace

std::int32_t EngineWorld::ScriptHookTilemapWorldToCellX(std::int64_t gridOrLayerId, double wx, double wy) noexcept {
    if (!gActiveWorld) return 0;
    ResolvedTilemapCtx ctx{};
    if (!ResolveTilemapContext(*gActiveWorld, gActiveWorld->liveEntities_, gridOrLayerId, ctx)) return 0;
    const float lx = static_cast<float>(wx) - ctx.originX;
    const float ly = static_cast<float>(wy) - ctx.originY;
    int tx = 0, ty = 0;
    if (ctx.grid) ctx.grid->LocalXYToCell(lx, ly, tx, ty);
    else if (ctx.layer) {
        const float cw = ctx.layer->tileSize > 0.0f ? ctx.layer->tileSize : 1.0f;
        tx = static_cast<int>(std::floor(lx / cw));
    }
    return tx;
}

std::int32_t EngineWorld::ScriptHookTilemapWorldToCellY(std::int64_t gridOrLayerId, double wx, double wy) noexcept {
    if (!gActiveWorld) return 0;
    ResolvedTilemapCtx ctx{};
    if (!ResolveTilemapContext(*gActiveWorld, gActiveWorld->liveEntities_, gridOrLayerId, ctx)) return 0;
    const float lx = static_cast<float>(wx) - ctx.originX;
    const float ly = static_cast<float>(wy) - ctx.originY;
    int tx = 0, ty = 0;
    if (ctx.grid) ctx.grid->LocalXYToCell(lx, ly, tx, ty);
    else if (ctx.layer) {
        const float ch = ctx.layer->tileSize > 0.0f ? ctx.layer->tileSize : 1.0f;
        ty = static_cast<int>(std::floor(ly / ch));
    }
    return ty;
}

double EngineWorld::ScriptHookTilemapCellToWorldX(std::int64_t gridOrLayerId, std::int32_t tx, std::int32_t ty) noexcept {
    if (!gActiveWorld) return 0.0;
    ResolvedTilemapCtx ctx{};
    if (!ResolveTilemapContext(*gActiveWorld, gActiveWorld->liveEntities_, gridOrLayerId, ctx)) return 0.0;
    float lx = 0.0f, ly = 0.0f;
    if (ctx.grid) ctx.grid->CellToLocalXY(tx, ty, lx, ly);
    else if (ctx.layer) {
        const float cw = ctx.layer->tileSize > 0.0f ? ctx.layer->tileSize : 1.0f;
        lx = (static_cast<float>(tx) + 0.5f) * cw;
    }
    return static_cast<double>(ctx.originX + lx);
}

double EngineWorld::ScriptHookTilemapCellToWorldY(std::int64_t gridOrLayerId, std::int32_t tx, std::int32_t ty) noexcept {
    if (!gActiveWorld) return 0.0;
    ResolvedTilemapCtx ctx{};
    if (!ResolveTilemapContext(*gActiveWorld, gActiveWorld->liveEntities_, gridOrLayerId, ctx)) return 0.0;
    float lx = 0.0f, ly = 0.0f;
    if (ctx.grid) ctx.grid->CellToLocalXY(tx, ty, lx, ly);
    else if (ctx.layer) {
        const float ch = ctx.layer->tileSize > 0.0f ? ctx.layer->tileSize : 1.0f;
        ly = (static_cast<float>(ty) + 0.5f) * ch;
    }
    return static_cast<double>(ctx.originY + ly);
}

std::int32_t EngineWorld::ScriptHookTilemapGetTile(std::int64_t layerId, std::int32_t tx, std::int32_t ty) noexcept {
    if (!gActiveWorld) return 0;
    ResolvedTilemapCtx ctx{};
    if (!ResolveTilemapContext(*gActiveWorld, gActiveWorld->liveEntities_, layerId, ctx) || !ctx.layer) return 0;
    return ctx.layer->GetCell(tx, ty, ctx.width, ctx.height);
}

bool EngineWorld::ScriptHookTilemapSetTile(std::int64_t layerId, std::int32_t tx, std::int32_t ty, std::int32_t tileId) {
    if (!gActiveWorld) return false;
    ResolvedTilemapCtx ctx{};
    if (!ResolveTilemapContext(*gActiveWorld, gActiveWorld->liveEntities_, layerId, ctx) || !ctx.layer) return false;
    const std::uint32_t flags = ctx.layer->GetCellFlags(tx, ty);
    ctx.layer->SetCell(tx, ty, tileId, flags, ctx.width, ctx.height);
    if (ctx.layer->layerKind == static_cast<int>(TilemapLayerKind::Visual) || ctx.layer->collisionEnabled) {
        gActiveWorld->RebuildTilemapColliderStrips();
    }
    return true;
}

std::int32_t EngineWorld::ScriptHookTilemapGetTileElevation(std::int64_t layerId, std::int32_t tx, std::int32_t ty) noexcept {
    if (!gActiveWorld) return 0;
    ResolvedTilemapCtx ctx{};
    if (!ResolveTilemapContext(*gActiveWorld, gActiveWorld->liveEntities_, layerId, ctx) || !ctx.layer) return 0;
    return ctx.layer->GetCellElevation(tx, ty);
}

bool EngineWorld::ScriptHookTilemapSetTileElevation(std::int64_t layerId, std::int32_t tx, std::int32_t ty, std::int32_t elevation) {
    if (!gActiveWorld) return false;
    ResolvedTilemapCtx ctx{};
    if (!ResolveTilemapContext(*gActiveWorld, gActiveWorld->liveEntities_, layerId, ctx) || !ctx.layer) return false;
    ctx.layer->SetCellElevation(tx, ty, elevation, ctx.width, ctx.height);
    gActiveWorld->RebuildTilemapColliderStrips();
    return true;
}

bool EngineWorld::ScriptHookTilemapIsWalkable(std::int64_t gridOrLayerId, std::int32_t tx, std::int32_t ty) noexcept {
    if (!gActiveWorld) return false;
    ResolvedTilemapCtx ctx{};
    if (!ResolveTilemapContext(*gActiveWorld, gActiveWorld->liveEntities_, gridOrLayerId, ctx)) return false;
    if (ctx.width > 0 && ctx.height > 0 && (tx < 0 || tx >= ctx.width || ty < 0 || ty >= ctx.height)) return false;

    for (const auto* se : ctx.siblingLayers) {
        if (se->tilemapLayer->layerKind == static_cast<int>(TilemapLayerKind::Navigation)) {
            return se->tilemapLayer->GetCell(tx, ty, ctx.width, ctx.height) > 0;
        }
    }
    if (ctx.layer) {
        const int tid = ctx.layer->GetCell(tx, ty, ctx.width, ctx.height);
        if (tid <= 0) return true;
        const std::string effTs = !ctx.layer->tileSetPath.empty() ? ctx.layer->tileSetPath : (ctx.grid ? ctx.grid->tileSetPath : std::string{});
        if (const TileSetAsset* ts = gActiveWorld->GetOrLoadRuntimeTileSet(effTs)) {
            if (const auto* td = ts->FindTile(tid)) return td->walkable;
        }
    }
    return true;
}

bool EngineWorld::ScriptHookTilemapIsWorldPosWalkable(std::int64_t gridOrLayerId, double wx, double wy) noexcept {
    if (!gActiveWorld) return false;
    ResolvedTilemapCtx ctx{};
    if (!ResolveTilemapContext(*gActiveWorld, gActiveWorld->liveEntities_, gridOrLayerId, ctx)) return false;
    const float cw = std::max(0.05f, ctx.grid ? ctx.grid->EffectiveCellW() : (ctx.layer && ctx.layer->tileSize > 0.0f ? ctx.layer->tileSize : 1.0f));
    const float ch = std::max(0.05f, ctx.grid ? ctx.grid->EffectiveCellH() : (ctx.layer && ctx.layer->tileSize > 0.0f ? ctx.layer->tileSize : 1.0f));
    const float lx = static_cast<float>(wx) - ctx.originX;
    const float ly = static_cast<float>(wy) - ctx.originY;
    int tx = 0, ty = 0;
    if (ctx.grid) {
        ctx.grid->LocalXYToCell(lx, ly, tx, ty);
    } else {
        tx = static_cast<int>(std::floor(lx / cw));
        ty = static_cast<int>(std::floor(ly / ch));
    }
    if (ctx.width > 0 && ctx.height > 0 && (tx < 0 || tx >= ctx.width || ty < 0 || ty >= ctx.height)) return false;
    for (const auto* se : ctx.siblingLayers) {
        if (se->tilemapLayer->layerKind == static_cast<int>(TilemapLayerKind::Navigation)) {
            float clx = 0.0f, cly = 0.0f;
            if (ctx.grid) ctx.grid->CellToLocalXY(tx, ty, clx, cly);
            else { clx = (static_cast<float>(tx) + 0.5f) * cw; cly = (static_cast<float>(ty) + 0.5f) * ch; }
            const float u = std::clamp((lx - (clx - 0.5f * cw)) / cw, 0.0f, 1.0f);
            const float v = std::clamp((ly - (cly - 0.5f * ch)) / ch, 0.0f, 1.0f);
            return se->tilemapLayer->IsCellLocalPointWalkable(tx, ty, ctx.width, ctx.height, u, v);
        }
    }
    return ScriptHookTilemapIsWalkable(gridOrLayerId, tx, ty);
}

bool EngineWorld::ScriptHookTilemapIsBuildable(std::int64_t gridOrLayerId, std::int32_t tx, std::int32_t ty) noexcept {
    if (!gActiveWorld) return false;
    ResolvedTilemapCtx ctx{};
    if (!ResolveTilemapContext(*gActiveWorld, gActiveWorld->liveEntities_, gridOrLayerId, ctx)) return false;
    if (ctx.width > 0 && ctx.height > 0 && (tx < 0 || tx >= ctx.width || ty < 0 || ty >= ctx.height)) return false;

    for (const auto* se : ctx.siblingLayers) {
        if (se->tilemapLayer->layerKind == static_cast<int>(TilemapLayerKind::BuildGrid)) {
            return se->tilemapLayer->GetCell(tx, ty, ctx.width, ctx.height) > 0;
        }
    }
    if (ctx.layer) {
        const int tid = ctx.layer->GetCell(tx, ty, ctx.width, ctx.height);
        if (tid <= 0) return false;
        const std::string effTs = !ctx.layer->tileSetPath.empty() ? ctx.layer->tileSetPath : (ctx.grid ? ctx.grid->tileSetPath : std::string{});
        if (const TileSetAsset* ts = gActiveWorld->GetOrLoadRuntimeTileSet(effTs)) {
            if (const auto* td = ts->FindTile(tid)) return td->buildable;
        }
    }
    return true;
}

bool EngineWorld::ScriptHookTilemapBlocksVision(std::int64_t gridOrLayerId, std::int32_t tx, std::int32_t ty) noexcept {
    if (!gActiveWorld) return false;
    ResolvedTilemapCtx ctx{};
    if (!ResolveTilemapContext(*gActiveWorld, gActiveWorld->liveEntities_, gridOrLayerId, ctx)) return false;
    if (ctx.layer) {
        const int tid = ctx.layer->GetCell(tx, ty, ctx.width, ctx.height);
        if (tid > 0) {
            const std::string effTs = !ctx.layer->tileSetPath.empty() ? ctx.layer->tileSetPath : (ctx.grid ? ctx.grid->tileSetPath : std::string{});
            if (const TileSetAsset* ts = gActiveWorld->GetOrLoadRuntimeTileSet(effTs)) {
                if (const auto* td = ts->FindTile(tid)) return td->blocksVision;
            }
        }
    }
    return false;
}

double EngineWorld::ScriptHookTilemapGetMoveCost(std::int64_t gridOrLayerId, std::int32_t tx, std::int32_t ty) noexcept {
    if (!gActiveWorld) return 1.0;
    ResolvedTilemapCtx ctx{};
    if (!ResolveTilemapContext(*gActiveWorld, gActiveWorld->liveEntities_, gridOrLayerId, ctx)) return 1.0;
    if (ctx.layer) {
        const int tid = ctx.layer->GetCell(tx, ty, ctx.width, ctx.height);
        if (tid > 0) {
            const std::string effTs = !ctx.layer->tileSetPath.empty() ? ctx.layer->tileSetPath : (ctx.grid ? ctx.grid->tileSetPath : std::string{});
            if (const TileSetAsset* ts = gActiveWorld->GetOrLoadRuntimeTileSet(effTs)) {
                if (const auto* td = ts->FindTile(tid)) return static_cast<double>(std::max(0.05f, td->moveCost));
            }
        }
    }
    return 1.0;
}

bool EngineWorld::ScriptHookTilemapCanPlaceFootprint(
    std::int64_t gridOrLayerId, std::int32_t tx, std::int32_t ty, std::int32_t w, std::int32_t h) noexcept {
    if (!gActiveWorld || w <= 0 || h <= 0) return false;
    for (int dy = 0; dy < h; ++dy) {
        for (int dx = 0; dx < w; ++dx) {
            if (!ScriptHookTilemapIsBuildable(gridOrLayerId, tx + dx, ty + dy)) return false;
        }
    }
    return true;
}

std::int32_t EngineWorld::ScriptHookFindPathGrid2D(
    std::int64_t gridOrLayerId, std::int32_t sx, std::int32_t sy, std::int32_t gx, std::int32_t gy) {
    if (!gActiveWorld) return 0;
    gActiveWorld->lastGridPath2D_.clear();
    ResolvedTilemapCtx ctx{};
    if (!ResolveTilemapContext(*gActiveWorld, gActiveWorld->liveEntities_, gridOrLayerId, ctx)) return 0;
    const int w = std::max(1, ctx.width);
    const int h = std::max(1, ctx.height);
    if (sx < 0 || sx >= w || sy < 0 || sy >= h || gx < 0 || gx >= w || gy < 0 || gy >= h) return 0;
    if (!ScriptHookTilemapIsWalkable(gridOrLayerId, gx, gy)) return 0;

    const int total = w * h;
    std::vector<float> gScore(static_cast<std::size_t>(total), std::numeric_limits<float>::infinity());
    std::vector<int> parent(static_cast<std::size_t>(total), -1);
    std::vector<std::uint8_t> closed(static_cast<std::size_t>(total), 0u);

    struct Node {
        float f;
        int idx;
        bool operator>(const Node& o) const noexcept { return f > o.f; }
    };
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;
    const int startIdx = sy * w + sx;
    const int goalIdx = gy * w + gx;
    auto heuristic = [&](int x, int y) noexcept -> float {
        const float dx = static_cast<float>(std::abs(gx - x));
        const float dy = static_cast<float>(std::abs(gy - y));
        return (dx + dy) + (1.4142135f - 2.0f) * std::min(dx, dy);
    };
    gScore[static_cast<std::size_t>(startIdx)] = 0.0f;
    open.push(Node{heuristic(sx, sy), startIdx});

    static constexpr int kDirs[8][2] = {{1,0},{-1,0},{0,1},{0,-1},{1,1},{1,-1},{-1,1},{-1,-1}};
    const TilemapLayerComponent* navLayer = nullptr;
    for (const auto* se : ctx.siblingLayers) {
        if (se->tilemapLayer->layerKind == static_cast<int>(TilemapLayerKind::Navigation)) {
            navLayer = &(*se->tilemapLayer);
            break;
        }
    }
    bool found = false;
    while (!open.empty()) {
        const Node cur = open.top();
        open.pop();
        if (cur.idx == goalIdx) { found = true; break; }
        if (closed[static_cast<std::size_t>(cur.idx)]) continue;
        closed[static_cast<std::size_t>(cur.idx)] = 1u;
        const int cx = cur.idx % w;
        const int cy = cur.idx / w;
        for (int d = 0; d < 8; ++d) {
            const int ddx = kDirs[d][0];
            const int ddy = kDirs[d][1];
            const int nx = cx + ddx;
            const int ny = cy + ddy;
            if (nx < 0 || nx >= w || ny < 0 || ny >= h) continue;
            if (!ScriptHookTilemapIsWalkable(gridOrLayerId, nx, ny)) continue;
            if (navLayer) {
                if (!navLayer->IsCellEdgePassable(cx, cy, w, h, ddx, ddy) ||
                    !navLayer->IsCellEdgePassable(nx, ny, w, h, -ddx, -ddy)) {
                    continue;
                }
            }
            if (d >= 4 && (!ScriptHookTilemapIsWalkable(gridOrLayerId, cx + ddx, cy) ||
                           !ScriptHookTilemapIsWalkable(gridOrLayerId, cx, cy + ddy))) {
                continue;
            }
            if (d >= 4 && navLayer) {
                if (!navLayer->IsCellEdgePassable(cx + ddx, cy, w, h, 0, ddy) ||
                    !navLayer->IsCellEdgePassable(cx, cy + ddy, w, h, ddx, 0)) {
                    continue;
                }
            }
            const int nIdx = ny * w + nx;
            if (closed[static_cast<std::size_t>(nIdx)]) continue;
            const float step = (d >= 4 ? 1.4142135f : 1.0f) *
                static_cast<float>(ScriptHookTilemapGetMoveCost(gridOrLayerId, nx, ny));
            const float candG = gScore[static_cast<std::size_t>(cur.idx)] + step;
            if (candG < gScore[static_cast<std::size_t>(nIdx)]) {
                gScore[static_cast<std::size_t>(nIdx)] = candG;
                parent[static_cast<std::size_t>(nIdx)] = cur.idx;
                open.push(Node{candG + heuristic(nx, ny), nIdx});
            }
        }
    }
    if (!found) return 0;

    std::vector<int> rev;
    for (int p = goalIdx; p != -1; p = parent[static_cast<std::size_t>(p)]) {
        rev.push_back(p);
        if (p == startIdx) break;
    }
    std::reverse(rev.begin(), rev.end());
    const float cellW = std::max(0.05f, ctx.grid ? ctx.grid->EffectiveCellW() : (ctx.layer && ctx.layer->tileSize > 0.0f ? ctx.layer->tileSize : 1.0f));
    const float cellH = std::max(0.05f, ctx.grid ? ctx.grid->EffectiveCellH() : (ctx.layer && ctx.layer->tileSize > 0.0f ? ctx.layer->tileSize : 1.0f));
    gActiveWorld->lastGridPath2D_.reserve(rev.size());
    for (int idx : rev) {
        const int px = idx % w;
        const int py = idx / w;
        float wx = static_cast<float>(ScriptHookTilemapCellToWorldX(gridOrLayerId, px, py));
        float wy = static_cast<float>(ScriptHookTilemapCellToWorldY(gridOrLayerId, px, py));
        if (navLayer) {
            const FloatVec2 cent = navLayer->GetCellWalkableCentroid(px, py, w, h);
            wx += (cent.x - 0.5f) * cellW;
            wy += (cent.y - 0.5f) * cellH;
        }
        gActiveWorld->lastGridPath2D_.push_back(FloatVec2{wx, wy});
    }
    return static_cast<std::int32_t>(gActiveWorld->lastGridPath2D_.size());
}

std::int32_t EngineWorld::ScriptHookGetPathPointCount2D() noexcept {
    return gActiveWorld ? static_cast<std::int32_t>(gActiveWorld->lastGridPath2D_.size()) : 0;
}

double EngineWorld::ScriptHookGetPathPointX2D(std::int32_t idx) noexcept {
    if (!gActiveWorld || idx < 0 || static_cast<std::size_t>(idx) >= gActiveWorld->lastGridPath2D_.size()) return 0.0;
    return static_cast<double>(gActiveWorld->lastGridPath2D_[static_cast<std::size_t>(idx)].x);
}

double EngineWorld::ScriptHookGetPathPointY2D(std::int32_t idx) noexcept {
    if (!gActiveWorld || idx < 0 || static_cast<std::size_t>(idx) >= gActiveWorld->lastGridPath2D_.size()) return 0.0;
    return static_cast<double>(gActiveWorld->lastGridPath2D_[static_cast<std::size_t>(idx)].y);
}

bool EngineWorld::ScriptHookBuildFlowField2D(std::int64_t gridOrLayerId, std::int32_t gx, std::int32_t gy) {
    if (!gActiveWorld) return false;
    ResolvedTilemapCtx ctx{};
    if (!ResolveTilemapContext(*gActiveWorld, gActiveWorld->liveEntities_, gridOrLayerId, ctx)) return false;
    const int w = std::max(1, ctx.width);
    const int h = std::max(1, ctx.height);
    if (gx < 0 || gx >= w || gy < 0 || gy >= h) return false;

    const std::size_t total = static_cast<std::size_t>(w * h);
    std::vector<float> dist(total, std::numeric_limits<float>::infinity());
    std::queue<int> q;
    const int goalIdx = gy * w + gx;
    dist[static_cast<std::size_t>(goalIdx)] = 0.0f;
    q.push(goalIdx);
    static constexpr int kDirs[4][2] = {{1,0},{-1,0},{0,1},{0,-1}};
    while (!q.empty()) {
        const int cur = q.front();
        q.pop();
        const int cx = cur % w;
        const int cy = cur / w;
        for (const auto& d : kDirs) {
            const int nx = cx + d[0];
            const int ny = cy + d[1];
            if (nx < 0 || nx >= w || ny < 0 || ny >= h) continue;
            if (!ScriptHookTilemapIsWalkable(gridOrLayerId, nx, ny)) continue;
            const int nIdx = ny * w + nx;
            const float nd = dist[static_cast<std::size_t>(cur)] +
                static_cast<float>(ScriptHookTilemapGetMoveCost(gridOrLayerId, nx, ny));
            if (nd < dist[static_cast<std::size_t>(nIdx)]) {
                dist[static_cast<std::size_t>(nIdx)] = nd;
                q.push(nIdx);
            }
        }
    }

    auto& ff = gActiveWorld->flowField2D_;
    ff.valid = true;
    ff.gridEntityId = gridOrLayerId;
    ff.minTx = 0;
    ff.minTy = 0;
    ff.width = w;
    ff.height = h;
    ff.cellW = ctx.grid ? ctx.grid->EffectiveCellW() : 1.0f;
    ff.cellH = ctx.grid ? ctx.grid->EffectiveCellH() : 1.0f;
    ff.originX = ctx.originX;
    ff.originY = ctx.originY;
    ff.dirX.assign(total, 0.0f);
    ff.dirY.assign(total, 0.0f);
    static constexpr int kDirs8[8][2] = {{1,0},{-1,0},{0,1},{0,-1},{1,1},{1,-1},{-1,1},{-1,-1}};
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            const int idx = y * w + x;
            float bestD = dist[static_cast<std::size_t>(idx)];
            if (!std::isfinite(bestD)) continue;
            int bx = 0, by = 0;
            for (const auto& d : kDirs8) {
                const int nx = x + d[0];
                const int ny = y + d[1];
                if (nx < 0 || nx >= w || ny < 0 || ny >= h) continue;
                const float nd = dist[static_cast<std::size_t>(ny * w + nx)];
                if (nd < bestD) { bestD = nd; bx = d[0]; by = d[1]; }
            }
            const float len = std::sqrt(static_cast<float>(bx * bx + by * by));
            if (len > 1e-4f) {
                ff.dirX[static_cast<std::size_t>(idx)] = static_cast<float>(bx) / len;
                ff.dirY[static_cast<std::size_t>(idx)] = static_cast<float>(by) / len;
            }
        }
    }
    return true;
}

double EngineWorld::ScriptHookSampleFlowFieldX2D(double wx, double wy) noexcept {
    if (!gActiveWorld || !gActiveWorld->flowField2D_.valid) return 0.0;
    const auto& ff = gActiveWorld->flowField2D_;
    const int tx = static_cast<int>(std::floor((static_cast<float>(wx) - ff.originX) / std::max(1e-4f, ff.cellW))) - ff.minTx;
    const int ty = static_cast<int>(std::floor((static_cast<float>(wy) - ff.originY) / std::max(1e-4f, ff.cellH))) - ff.minTy;
    if (tx < 0 || tx >= ff.width || ty < 0 || ty >= ff.height) return 0.0;
    return static_cast<double>(ff.dirX[static_cast<std::size_t>(ty * ff.width + tx)]);
}

double EngineWorld::ScriptHookSampleFlowFieldY2D(double wx, double wy) noexcept {
    if (!gActiveWorld || !gActiveWorld->flowField2D_.valid) return 0.0;
    const auto& ff = gActiveWorld->flowField2D_;
    const int tx = static_cast<int>(std::floor((static_cast<float>(wx) - ff.originX) / std::max(1e-4f, ff.cellW))) - ff.minTx;
    const int ty = static_cast<int>(std::floor((static_cast<float>(wy) - ff.originY) / std::max(1e-4f, ff.cellH))) - ff.minTy;
    if (tx < 0 || tx >= ff.width || ty < 0 || ty >= ff.height) return 0.0;
    return static_cast<double>(ff.dirY[static_cast<std::size_t>(ty * ff.width + tx)]);
}

bool EngineWorld::ScriptHookTilemapPaintDynamicMask(
    std::int64_t layerId, std::int32_t cx, std::int32_t cy, std::int32_t radius, std::int32_t value) {
    if (!gActiveWorld) return false;
    ResolvedTilemapCtx ctx{};
    if (!ResolveTilemapContext(*gActiveWorld, gActiveWorld->liveEntities_, layerId, ctx) || !ctx.layer) return false;
    const int r = std::max(0, radius);
    const int r2 = r * r;
    for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
            if (dx * dx + dy * dy > r2) continue;
            const int tx = cx + dx;
            const int ty = cy + dy;
            if (ctx.width > 0 && ctx.height > 0 && (tx < 0 || tx >= ctx.width || ty < 0 || ty >= ctx.height)) continue;
            ctx.layer->SetCell(tx, ty, value, ctx.layer->GetCellFlags(tx, ty), ctx.width, ctx.height);
        }
    }
    return true;
}

bool EngineWorld::ScriptHookSetParticleEmitting3D(std::int64_t id, bool emitting) {
    if (!gActiveWorld || id <= 0) return false;
    auto* rec = gActiveWorld->FindLiveEntityMutable(id);
    if (!rec) return false;
    if (rec->particleEmitter3D.has_value()) {
        rec->particleEmitter3D->emitting = emitting;
        return true;
    }
    return false;
}

bool EngineWorld::ScriptHookEmitSignal(std::int64_t entityId, const std::string& signalName) {
    if (!gActiveWorld || entityId <= 0 || signalName.empty()) return false;
    return gActiveWorld->EmitSceneSignal(static_cast<std::uint64_t>(entityId), signalName) > 0u;
}

bool EngineWorld::ScriptHookConnectSignal(
    std::int64_t srcId,
    const std::string& srcComp,
    const std::string& signalName,
    std::int64_t dstId,
    const std::string& dstComp,
    const std::string& dstMethod) {
    if (!gActiveWorld || srcId <= 0 || dstId <= 0) return false;
    return gActiveWorld->ConnectSceneSignal(
        static_cast<std::uint64_t>(srcId),
        srcComp,
        signalName,
        static_cast<std::uint64_t>(dstId),
        dstComp,
        dstMethod);
}

std::int64_t EngineWorld::ScriptHookPlayAudio(const std::string& clipPath, double volume, bool loop) {
    if (!gActiveWorld || clipPath.empty()) return 0;
    const std::string resolved = gActiveWorld->ResolveRuntimeAssetPath(clipPath);
    return static_cast<std::int64_t>(
        gActiveWorld->Audio().Play(resolved, static_cast<float>(volume), loop, AudioBus::SFX));
}

std::int64_t EngineWorld::ScriptHookPlayAudio3D(
    const std::string& clipPath,
    double x,
    double y,
    double z,
    double volume,
    double maxDist) {
    if (!gActiveWorld || clipPath.empty()) return 0;
    const std::string resolved = gActiveWorld->ResolveRuntimeAssetPath(clipPath);
    return static_cast<std::int64_t>(gActiveWorld->Audio().Play3D(
        resolved,
        static_cast<float>(x),
        static_cast<float>(y),
        static_cast<float>(z),
        static_cast<float>(volume),
        static_cast<float>(maxDist),
        false,
        AudioBus::SFX));
}

bool EngineWorld::ScriptHookStopAudio(std::int64_t voiceId) {
    if (!gActiveWorld || voiceId <= 0) return false;
    return gActiveWorld->Audio().Stop(static_cast<AudioVoiceId>(voiceId));
}

bool EngineWorld::ScriptHookSetBusVolume(const std::string& busName, double volume) noexcept {
    if (!gActiveWorld) return false;
    return gActiveWorld->Audio().SetBusVolume(busName, static_cast<float>(volume));
}

bool EngineWorld::ScriptHookSaveSlot(const std::string& key, const std::string& val) {
    if (!gActiveWorld) return false;
    return gActiveWorld->SaveSlot(key, val);
}

std::string EngineWorld::ScriptHookLoadSlot(const std::string& key) {
    if (!gActiveWorld) return {};
    return gActiveWorld->LoadSlot(key);
}

std::int64_t EngineWorld::ScriptHookGetCurrentEntityId() noexcept {
    return gActiveEntityId;
}

std::int64_t EngineWorld::ScriptHookResolveExternalEntityId(std::int64_t runtimeOrDocId) noexcept {
    if (!gActiveWorld || runtimeOrDocId <= 0) return runtimeOrDocId;
    return static_cast<std::int64_t>(
        gActiveWorld->NormalizeEntityId(static_cast<std::uint64_t>(runtimeOrDocId)));
}

std::int64_t EngineWorld::ScriptHookInstantiatePrefab(
    const std::string& prefabPath,
    double x,
    double y,
    double z) {
    if (!gActiveWorld || prefabPath.empty() || !gActiveWorld->prefabResolver_) return 0;
    const SceneDocument* prefabDoc = gActiveWorld->prefabResolver_(realscript::text::AssetGuid{}, prefabPath);
    if (!prefabDoc) return 0;
    return gActiveWorld->InstantiateSceneDocument(*prefabDoc, x, y, z);
}

std::int64_t EngineWorld::ScriptHookScheduleTimer(
    std::int64_t entityId,
    const std::string& callbackMethod,
    double delaySec,
    bool repeat) {
    if (!gActiveWorld || !gActiveWorld->gameplayHost_ || !gActiveWorld->SceneRuntime() ||
        entityId <= 0 || callbackMethod.empty()) {
        return 0;
    }
    const auto reid = gActiveWorld->LookupRuntimeEntity(static_cast<std::uint64_t>(entityId));
    if (reid == 0) return 0;
    const auto ticks = static_cast<realscript::game::GameTick>(
        std::max<long long>(1LL, std::llround(std::max(0.0, delaySec) * 60.0)));
    const auto tid = gActiveWorld->gameplayHost_->scheduleCall(
        reid,
        callbackMethod,
        ticks,
        {},
        repeat ? ticks : 0u,
        repeat ? 0x7FFFFFFFu : 1u);
    return static_cast<std::int64_t>(tid);
}

bool EngineWorld::ScriptHookCancelTimer(std::int64_t timerId) {
    if (!gActiveWorld || !gActiveWorld->gameplayHost_ || timerId <= 0) return false;
    return gActiveWorld->gameplayHost_->cancelCall(static_cast<realscript::game::TimerId>(timerId));
}

// ============================================================================
// EngineWorld Lifecycle & Runtime Operations
// ============================================================================

EngineWorld::EngineWorld() {
    (void)audioEngine_.Initialize(44100u, /*enableHardwareOutput=*/false);
}

EngineWorld::~EngineWorld() noexcept {
    Shutdown();
}

void EngineWorld::Shutdown() noexcept {
#if defined(AERO_ENGINE_HAS_GAMEPACK_BRIDGE)
    UnbindHudView();
#endif
    audioEngine_.StopAll();
    physicsWorld_.Clear();
    gameplayDriver_.reset();
    gameplayHost_.reset();
    sceneRuntime_.reset();
    scriptRuntime_.reset();
    for (const auto& [ _, mHandle ] : motionInstances_) {
        motionRuntime_.DestroyInstanceDeferred(mHandle);
    }
    motionRuntime_.FlushDeferredDestroys();
    motionInstances_.clear();
    for (const auto& [ _, aHandle ] : anim2dInstances_) {
        anim2dRuntime_.DestroyInstanceDeferred(aHandle);
    }
    anim2dRuntime_.FlushDeferredDestroys();
    anim2dInstances_.clear();
    animSpriteStates_.clear();
    animPlayerStates_.clear();
    animTreeStates_.clear();
    particleBursts2D_.clear();
    prevMotionHitboxOverlaps_.clear();
    characterStates2D_.clear();
    characterStates3D_.clear();
    animatorStates3D_.clear();
    animator3DOverrides_.clear();
    navAgentStates3D_.clear();
    gltfRuntimeCache_.clear();
    navMesh3D_.Clear();
    initialDocEntityIds_.clear();
    camSmoothInitialized_ = false;
    cameraTrauma_ = 0.0f;

    liveEntities_.clear();
    docOrFlatIdToRuntime_.clear();
    runtimeToExternalId_.clear();
    runtimeToLiveIndex_.clear();
    uniqueNameToExternalId_.clear();
    pendingDestroyedExternalIds_.clear();
    audioSources_.clear();
    audioListenerEntityId_ = 0u;
    sequencerStates_.clear();
    dynamicSignals_.clear();
    hudElements_.clear();
    hudDataMap_.clear();
    hudCommandQueue_.clear();
    overlayQuads2D_.clear();
    hudVisualState_.clear();
    hudStateRevision_ = 0u;
    prevSolidContacts2D_.clear();
    prevTriggerOverlaps2D_.clear();
    prevSolidContacts3D_.clear();
    elapsedTime_ = 0.0;
    frameCount_ = 0u;
    nextExternalEntityId_ = 1u;
}

void EngineWorld::AppendConsoleLog(std::string msg, EngineLogLevel level) {
    if (level == EngineLogLevel::Warning) {
        consoleLogs_.push_back("[WARN] " + msg);
    } else if (level == EngineLogLevel::Error) {
        consoleLogs_.push_back("[ERROR] " + msg);
        std::fprintf(stderr, "[EngineError] %s\n", msg.c_str());
    } else {
        consoleLogs_.push_back(msg);
    }
    structuredLogs_.push_back(EngineLogEntry{level, frameCount_, std::move(msg)});
}

realscript::runtime::Value EngineWorld::ToRuntimeValue(const ScenePropertyValue& prop) {
    using realscript::runtime::Value;
    if (const auto* b = std::get_if<bool>(&prop.data)) return Value{*b};
    if (const auto* i = std::get_if<std::int64_t>(&prop.data)) return Value{*i};
    if (const auto* d = std::get_if<double>(&prop.data)) return Value{*d};
    if (const auto* s = std::get_if<std::string>(&prop.data)) return Value{*s};
    if (const auto* c = std::get_if<FloatColor>(&prop.data)) return Value{prop.SerializeInline()};
    if (const auto* u = std::get_if<std::uint64_t>(&prop.data)) return Value{static_cast<std::int64_t>(*u)};
    return Value{};
}

ScenePropertyValue EngineWorld::FromRuntimeValue(const realscript::runtime::Value& val) {
    bool b = false;
    if (val.tryGetBool(b)) return ScenePropertyValue(b);
    if (const auto* lv = std::get_if<realscript::runtime::LongValue>(&val)) {
        return ScenePropertyValue(lv->value);
    }
    std::int64_t i = 0;
    if (val.tryGetInt64(i)) return ScenePropertyValue(i);
    double d = 0.0;
    if (val.tryGetDouble(d)) return ScenePropertyValue(d);
    float f = 0.0f;
    if (val.tryGetFloat(f)) return ScenePropertyValue(static_cast<double>(f));
    if (const auto* sp = std::get_if<std::string>(&val)) return ScenePropertyValue(*sp);
    return ScenePropertyValue{};
}

bool EngineWorld::InitializeFromProgram(
    const realscript::game::GameProgram& program,
    const SceneDocument& sceneDoc,
    realscript::game::SceneExecutionMode mode,
    const PrefabResolverFn& resolver,
    std::string* outError) {
    Shutdown();
    if (!program.valid()) {
        if (outError) *outError = "Cannot initialize EngineWorld: GameProgram is invalid";
        return false;
    }

    if (resolver) {
        prefabResolver_ = resolver;
    }

    if (!audioEngine_.IsInitialized()) {
        (void)audioEngine_.Initialize(44100u, /*enableHardwareOutput=*/false);
    }
    inputMap_.ClearState();

    scriptRuntime_ = std::make_unique<realscript::game::ScriptRuntime>(program);
    if (aotDescriptor_ != nullptr) {
        scriptRuntime_->setAotBackend(aotDescriptor_);
    }
    sceneRuntime_ = std::make_unique<realscript::game::SceneScriptRuntime>(*scriptRuntime_);
    sceneRuntime_->setExecutionMode(mode);
    if (scriptInstructionBudget_ > 0u) {
        realscript::runtime::ExecutionOptions execOpts{};
        execOpts.limits.instructionBudget = scriptInstructionBudget_;
        sceneRuntime_->setExecutionOptions(std::move(execOpts));
    }
    gameplayHost_ = std::make_shared<realscript::game::GameplayHost>(60u);
    gameplayDriver_ = std::make_unique<realscript::game::SceneGameplayDriver>(*sceneRuntime_, gameplayHost_);

    liveEntities_ = sceneDoc.Flatten(prefabResolver_);

    std::unordered_map<std::uint64_t, realscript::game::SceneEntityId> flatIdToReId;
    for (std::size_t i = 0; i < liveEntities_.size(); ++i) {
        const EntityRecord& e = liveEntities_[i].resolved;
        const auto reid = sceneRuntime_->spawnGenerationalEntity(e.name);
        flatIdToReId[e.id] = reid;
        runtimeToLiveIndex_[reid] = i;

        std::uint64_t canonicalExtId = e.id;
        if (liveEntities_[i].documentEntityId != 0 && liveEntities_[i].prefabSubEntityId == 0) {
            canonicalExtId = liveEntities_[i].documentEntityId;
            docOrFlatIdToRuntime_[liveEntities_[i].documentEntityId] = reid;
        }
        docOrFlatIdToRuntime_[e.id] = reid;
        runtimeToExternalId_[reid] = canonicalExtId;
        initialDocEntityIds_.insert(canonicalExtId);
        if (canonicalExtId >= nextExternalEntityId_) {
            nextExternalEntityId_ = canonicalExtId + 1u;
        }
        if (e.id >= nextExternalEntityId_) {
            nextExternalEntityId_ = e.id + 1u;
        }

        if (!e.uniqueName.empty()) {
            uniqueNameToExternalId_[NormalizeUniqueNameKey(e.uniqueName)] = canonicalExtId;
        }

        sceneRuntime_->setEntityActive(reid, e.active);
        sceneRuntime_->setLocalTransform(reid, e.localTransform.ToDeterministic());

        if (e.collision2D.has_value() && !e.collision2D->disabled) {
            realscript::game::SceneCollider2D col{};
            col.halfExtents = realscript::game::Vec2{
                DoubleToFixed(e.collision2D->halfExtents.x),
                DoubleToFixed(e.collision2D->halfExtents.y)};
            col.isTrigger = e.collision2D->isTrigger;
            col.layerMask = e.collision2D->layerMask;
            col.collisionLayer = e.collision2D->layerMask;
            col.collisionMask = 0xFFFFFFFFu;
            sceneRuntime_->setEntityCollider2D(reid, col);
        }

        if (e.collider3D.has_value()) {
            realscript::game::SceneCollider3D col{};
            col.halfExtents = realscript::game::Vec3{
                DoubleToFixed(e.collider3D->halfExtents.x),
                DoubleToFixed(e.collider3D->halfExtents.y),
                DoubleToFixed(e.collider3D->halfExtents.z)};
            col.isSphere = (e.collider3D->shapeKind == 1);
            col.radius = DoubleToFixed(std::max({
                e.collider3D->halfExtents.x,
                e.collider3D->halfExtents.y,
                e.collider3D->halfExtents.z}));
            col.isTrigger = e.collider3D->isTrigger;
            col.layerMask = e.collider3D->layerMask;
            col.collisionLayer = e.collider3D->layerMask;
            col.collisionMask = 0xFFFFFFFFu;
            sceneRuntime_->setEntityCollider3D(reid, col);
        }
    }

    // Re-hydrate any previously persisted save slots into SceneScriptRuntime
    for (const auto& [k, v] : saveSlots_) {
        sceneRuntime_->setSaveGameSlot(k, v);
    }

    // Second pass: parent hierarchy, rigidbodies, audio listener & attach script components + initial field values
    ScopedActiveWorld activeScope(this, 0.0);
    for (std::size_t i = 0; i < liveEntities_.size(); ++i) {
        const EntityRecord& e = liveEntities_[i].resolved;
        const auto reid = flatIdToReId[e.id];
        const std::uint64_t canonicalExtId = ExternalIdForRuntime(reid);
        if (e.parentId != 0) {
            const auto pIt = flatIdToReId.find(e.parentId);
            if (pIt != flatIdToReId.end()) {
                sceneRuntime_->setParent(reid, pIt->second);
                sceneRuntime_->setLocalTransform(reid, e.localTransform.ToDeterministic());
            }
        }
        if (e.rigidBody2D.has_value()) {
            RigidBodySpec2D spec{};
            spec.bodyType = ToRigidBodyType(e.rigidBody2D->bodyType);
            spec.mass = static_cast<double>(e.rigidBody2D->mass);
            spec.gravityScale = static_cast<double>(e.rigidBody2D->gravityScale);
            spec.linearDamping = static_cast<double>(e.rigidBody2D->linearDamping);
            spec.restitution = static_cast<double>(e.rigidBody2D->restitution);
            spec.friction = static_cast<double>(e.rigidBody2D->friction);
            spec.fixedRotation = e.rigidBody2D->fixedRotation;
            spec.rotationRad = static_cast<double>(e.localTransform.rotationEulerDeg.z) * (3.14159265358979323846 / 180.0);
            spec.active = e.active;
            if (e.collision2D.has_value() && !e.collision2D->disabled) {
                spec.halfExtents = {
                    static_cast<double>(e.collision2D->halfExtents.x),
                    static_cast<double>(e.collision2D->halfExtents.y)};
                spec.offset = {
                    static_cast<double>(e.collision2D->offset.x),
                    static_cast<double>(e.collision2D->offset.y)};
                spec.isTrigger = e.collision2D->isTrigger;
                spec.layer = e.collision2D->layerMask;
                spec.mask = 0xFFFFFFFFu;
            }
            (void)RegisterRigidBody2D(canonicalExtId, spec, /*useEntityTransform=*/true);
        } else if (e.collision2D.has_value() && !e.collision2D->disabled && !e.collision2D->isTrigger && e.collision2D->role == 0 && !e.characterBody2D.has_value() && e.scripts.empty()) {
            RigidBodySpec2D staticSpec{};
            staticSpec.bodyType = RigidBodyType::Static;
            staticSpec.rotationRad = static_cast<double>(e.localTransform.rotationEulerDeg.z) * (3.14159265358979323846 / 180.0);
            staticSpec.halfExtents = {
                static_cast<double>(e.collision2D->halfExtents.x),
                static_cast<double>(e.collision2D->halfExtents.y)};
            staticSpec.offset = {
                static_cast<double>(e.collision2D->offset.x),
                static_cast<double>(e.collision2D->offset.y)};
            staticSpec.layer = e.collision2D->layerMask;
            staticSpec.mask = 0xFFFFFFFFu;
            staticSpec.active = e.active;
            (void)RegisterRigidBody2D(canonicalExtId, staticSpec, /*useEntityTransform=*/true);
        }
        if (e.characterBody2D.has_value()) {
            CharacterRuntimeState2D cs{};
            cs.settings.maxSlopeAngleDeg = static_cast<double>(e.characterBody2D->maxSlopeAngleDeg);
            cs.settings.floorSnapLength = static_cast<double>(e.characterBody2D->floorSnapLength);
            cs.coyoteTimeSec = static_cast<double>(e.characterBody2D->coyoteTimeSec);
            cs.settings.oneWayCollision = e.characterBody2D->oneWayCollision;
            characterStates2D_[canonicalExtId] = cs;
        }
        if (e.motionScene.has_value()) {
            AttachEntityMotionInstance(canonicalExtId, *e.motionScene);
        }
        if (e.animator2D.has_value()) {
            AttachEntityAnimator2D(canonicalExtId, *e.animator2D);
        }
        if (e.sequencerPlayer.has_value() && e.active && !e.sequencerPlayer->clipPath.empty()) {
            AttachEntitySequencerInstance(canonicalExtId, *e.sequencerPlayer);
        }
        if (e.rigidBody3D.has_value()) {
            RigidBodySpec3D spec{};
            spec.bodyType = ToRigidBodyType(e.rigidBody3D->bodyType);
            spec.mass = static_cast<double>(e.rigidBody3D->mass);
            spec.gravityScale = static_cast<double>(e.rigidBody3D->gravityScale);
            spec.linearDamping = static_cast<double>(e.rigidBody3D->linearDamping);
            spec.restitution = static_cast<double>(e.rigidBody3D->restitution);
            spec.friction = static_cast<double>(e.rigidBody3D->friction);
            spec.freezeRotation = e.rigidBody3D->freezeRotation;
            spec.active = e.active;
            e.localTransform.ToQuaternion(
                spec.rotationQuat[0],
                spec.rotationQuat[1],
                spec.rotationQuat[2],
                spec.rotationQuat[3]);
            if (e.collider3D.has_value()) {
                spec.shapeKind = e.collider3D->shapeKind;
                spec.isSphere = (e.collider3D->shapeKind == 1);
                spec.halfExtents = {
                    static_cast<double>(e.collider3D->halfExtents.x),
                    static_cast<double>(e.collider3D->halfExtents.y),
                    static_cast<double>(e.collider3D->halfExtents.z)};
                spec.radius = (e.collider3D->shapeKind == 2)
                    ? static_cast<double>(std::max(e.collider3D->halfExtents.x, e.collider3D->halfExtents.z))
                    : static_cast<double>(std::max({e.collider3D->halfExtents.x, e.collider3D->halfExtents.y, e.collider3D->halfExtents.z}));
                spec.offset = {
                    static_cast<double>(e.collider3D->offset.x),
                    static_cast<double>(e.collider3D->offset.y),
                    static_cast<double>(e.collider3D->offset.z)};
                spec.isTrigger = e.collider3D->isTrigger;
                spec.layer = e.collider3D->layerMask;
                spec.mask = 0xFFFFFFFFu;
            }
            (void)RegisterRigidBody3D(canonicalExtId, spec, /*useEntityTransform=*/true);
        } else if (e.collider3D.has_value() && !e.collider3D->isTrigger && !e.characterBody3D.has_value() && e.scripts.empty()) {
            RigidBodySpec3D staticSpec{};
            staticSpec.bodyType = RigidBodyType::Static;
            e.localTransform.ToQuaternion(
                staticSpec.rotationQuat[0],
                staticSpec.rotationQuat[1],
                staticSpec.rotationQuat[2],
                staticSpec.rotationQuat[3]);
            staticSpec.shapeKind = e.collider3D->shapeKind;
            staticSpec.isSphere = (e.collider3D->shapeKind == 1);
            staticSpec.halfExtents = {
                static_cast<double>(e.collider3D->halfExtents.x),
                static_cast<double>(e.collider3D->halfExtents.y),
                static_cast<double>(e.collider3D->halfExtents.z)};
            staticSpec.radius = (e.collider3D->shapeKind == 2)
                ? static_cast<double>(std::max(e.collider3D->halfExtents.x, e.collider3D->halfExtents.z))
                : static_cast<double>(std::max({e.collider3D->halfExtents.x, e.collider3D->halfExtents.y, e.collider3D->halfExtents.z}));
            staticSpec.offset = {
                static_cast<double>(e.collider3D->offset.x),
                static_cast<double>(e.collider3D->offset.y),
                static_cast<double>(e.collider3D->offset.z)};
            staticSpec.layer = e.collider3D->layerMask;
            staticSpec.mask = 0xFFFFFFFFu;
            staticSpec.active = e.active;
            (void)RegisterRigidBody3D(canonicalExtId, staticSpec, /*useEntityTransform=*/true);
        }
        if (e.characterBody3D.has_value()) {
            CharacterRuntimeState3D cs3{};
            cs3.settings.radius = static_cast<double>(e.characterBody3D->radius);
            cs3.settings.height = static_cast<double>(e.characterBody3D->height);
            cs3.settings.maxSlopeAngleDeg = static_cast<double>(e.characterBody3D->maxSlopeAngleDeg);
            cs3.settings.stepHeight = static_cast<double>(e.characterBody3D->stepHeight);
            cs3.settings.floorSnapLength = static_cast<double>(e.characterBody3D->floorSnapLength);
            cs3.coyoteTimeSec = static_cast<double>(e.characterBody3D->coyoteTimeSec);
            characterStates3D_[canonicalExtId] = cs3;
        }
        if (e.animator3D.has_value()) {
            AnimatorRuntimeState3D as3{};
            as3.clipName = e.animator3D->clipName;
            as3.speed = e.animator3D->speed;
            as3.playing = e.animator3D->playing;
            as3.loop = e.animator3D->loop;
            as3.blendDuration = e.animator3D->blendDuration;
            as3.attachBoneName = e.animator3D->attachBoneName;
            as3.attachChildEntityId = e.animator3D->attachChildEntityId;
            if (e.mesh3D.has_value()) {
                as3.meshPath = e.mesh3D->meshPath;
            }
            animatorStates3D_[canonicalExtId] = std::move(as3);
        }
        if (e.navAgent3D.has_value()) {
            NavAgentRuntimeState3D na3{};
            na3.targetPosition = e.navAgent3D->targetPosition;
            na3.moveSpeed = e.navAgent3D->moveSpeed;
            na3.acceleration = e.navAgent3D->acceleration;
            na3.stoppingDistance = e.navAgent3D->stoppingDistance;
            na3.avoidanceRadius = e.navAgent3D->avoidanceRadius;
            na3.autoRepath = e.navAgent3D->autoRepath;
            na3.enabled = e.navAgent3D->enabled;
            navAgentStates3D_[canonicalExtId] = std::move(na3);
        }
        if (e.audioListener.has_value() && e.active &&
            (e.audioListener->primary || audioListenerEntityId_ == 0u)) {
            audioListenerEntityId_ = canonicalExtId;
            ApplyListenerWorldTransform(audioEngine_, sceneRuntime_->getWorldTransform(reid));
            audioEngine_.SetBusVolume(AudioBus::Master, e.audioListener->masterVolume);
        }
        for (const auto& sc : e.scripts) {
            if (sc.canonicalTypeName.empty()) continue;
            ScopedActiveEntity entScope(static_cast<std::int64_t>(canonicalExtId));
            realscript::game::SceneScriptOptions attachOpts{};
            attachOpts.owner = realscript::runtime::Value{
                realscript::runtime::LongValue{static_cast<std::int64_t>(canonicalExtId)}};
            if (!sceneRuntime_->attachComponent(reid, sc.canonicalTypeName, attachOpts)) {
                continue;
            }
            sceneRuntime_->setComponentEnabled(reid, sc.canonicalTypeName, sc.enabled);
            for (const auto& [propName, propVal] : sc.properties) {
                const auto rv = ToRuntimeValue(propVal);
                if (!sceneRuntime_->setInspectorMember(reid, sc.canonicalTypeName, propName, rv)) {
                    if (auto* obj = sceneRuntime_->getComponent(reid, sc.canonicalTypeName)) {
                        realscript::runtime::RuntimeError ignoreErr{};
                        (void)scriptRuntime_->setMember(*obj, propName, rv, ignoreErr);
                    }
                }
            }
        }
    }

    // Third pass: register audio sources & scene signals (after hierarchy, listener, and all script components exist)
    for (std::size_t i = 0; i < liveEntities_.size(); ++i) {
        const EntityRecord& e = liveEntities_[i].resolved;
        const auto reid = flatIdToReId[e.id];
        const std::uint64_t canonicalExtId = ExternalIdForRuntime(reid);
        if (e.audioSource.has_value() && !e.audioSource->clipPath.empty()) {
            AudioSourceBinding src{};
            src.clipPath = e.audioSource->clipPath;
            src.volume = e.audioSource->volume;
            src.pitch = e.audioSource->pitch;
            src.maxDistance = e.audioSource->maxDistance;
            src.loop = e.audioSource->loop;
            src.spatial3D = e.audioSource->spatial3D;
            src.playOnStart = e.active && e.audioSource->playOnStart;
            src.bus = AudioBus::SFX;
            (void)RegisterAudioSource(canonicalExtId, src);
        }
        for (const auto& sig : e.signals) {
            if (sig.signalName.empty() || sig.targetEntityId == 0u || sig.targetMethod.empty()) {
                continue;
            }
            (void)ConnectSceneSignal(
                canonicalExtId,
                sig.sourceComponent,
                sig.signalName,
                sig.targetEntityId,
                sig.targetComponent,
                sig.targetMethod);
        }
    }

    RebuildTilemapColliderStrips();

    if (mode == realscript::game::SceneExecutionMode::Play) {
        sceneRuntime_->start();
        SyncRuntimeTransformsToLiveEntities();
    }
    if (!sceneRuntime_->errors().empty()) {
        for (const auto& scErr : sceneRuntime_->errors()) {
            std::string msg = "[ScriptError] " + scErr.callback + ": " + scErr.error.message;
            for (const auto& fr : scErr.error.symbolizedStackTrace) { msg += "\n  at " + fr; }
            if (scErr.error.symbolizedStackTrace.empty()) {
                for (const auto& fr : scErr.error.stackTrace) { msg += "\n  at " + fr; }
            }
            AppendConsoleLog(msg, EngineLogLevel::Error);
            std::fprintf(stderr, "%s\n", msg.c_str());
        }
        sceneRuntime_->clearErrors();
    }
    return true;
}

std::int64_t EngineWorld::InstantiateSceneDocument(
    const SceneDocument& prefabDoc,
    double x,
    double y,
    double z) {
    if (!sceneRuntime_ || !scriptRuntime_) return 0;
    auto flattened = prefabDoc.Flatten(prefabResolver_);
    if (flattened.empty()) return 0;

    ScopedActiveWorld activeScope(this, lastDeltaTime_);
    std::unordered_map<std::uint64_t, realscript::game::SceneEntityId> localToReid;
    std::unordered_map<std::uint64_t, std::uint64_t> localToExtId;
    std::uint64_t rootExtId = 0u;

    const std::size_t baseLiveIdx = liveEntities_.size();
    for (std::size_t i = 0; i < flattened.size(); ++i) {
        EntityRecord e = flattened[i].resolved;
        const std::uint64_t origLocalId = e.id;
        const std::uint64_t extId = nextExternalEntityId_++;
        if (e.parentId == 0u) {
            e.localTransform.position.x += static_cast<float>(x);
            e.localTransform.position.y += static_cast<float>(y);
            e.localTransform.position.z += static_cast<float>(z);
            if (rootExtId == 0u) {
                rootExtId = extId;
            }
        }
        e.id = extId;

        const auto reid = sceneRuntime_->spawnGenerationalEntity(e.name);
        if (reid == 0) continue;

        localToReid[origLocalId] = reid;
        localToExtId[origLocalId] = extId;
        docOrFlatIdToRuntime_[extId] = reid;
        runtimeToExternalId_[reid] = extId;

        FlattenedEntity liveFlat = std::move(flattened[i]);
        liveFlat.resolved = e;
        liveFlat.documentEntityId = extId;
        runtimeToLiveIndex_[reid] = liveEntities_.size();
        liveEntities_.push_back(std::move(liveFlat));

        sceneRuntime_->setEntityActive(reid, e.active);
        sceneRuntime_->setLocalTransform(reid, e.localTransform.ToDeterministic());

        if (e.collision2D.has_value() && !e.collision2D->disabled) {
            realscript::game::SceneCollider2D col{};
            col.halfExtents = {DoubleToFixed(e.collision2D->halfExtents.x), DoubleToFixed(e.collision2D->halfExtents.y)};
            col.isTrigger = e.collision2D->isTrigger;
            col.layerMask = e.collision2D->layerMask;
            col.collisionLayer = e.collision2D->layerMask;
            col.collisionMask = 0xFFFFFFFFu;
            sceneRuntime_->setEntityCollider2D(reid, col);
        }
        if (e.collider3D.has_value()) {
            realscript::game::SceneCollider3D col{};
            col.halfExtents = {
                DoubleToFixed(e.collider3D->halfExtents.x),
                DoubleToFixed(e.collider3D->halfExtents.y),
                DoubleToFixed(e.collider3D->halfExtents.z)};
            col.isTrigger = e.collider3D->isTrigger;
            col.layerMask = e.collider3D->layerMask;
            col.collisionLayer = e.collider3D->layerMask;
            col.collisionMask = 0xFFFFFFFFu;
            sceneRuntime_->setEntityCollider3D(reid, col);
        }
    }

    for (std::size_t idx = baseLiveIdx; idx < liveEntities_.size(); ++idx) {
        EntityRecord& e = liveEntities_[idx].resolved;
        const auto reid = docOrFlatIdToRuntime_[e.id];
        if (e.parentId != 0u) {
            if (const auto pIt = localToReid.find(e.parentId); pIt != localToReid.end()) {
                const std::uint64_t newParentExt = localToExtId[e.parentId];
                e.parentId = newParentExt;
                sceneRuntime_->setParent(reid, pIt->second);
                sceneRuntime_->setLocalTransform(reid, e.localTransform.ToDeterministic());
            } else {
                e.parentId = 0u;
            }
        }
        if (e.rigidBody2D.has_value()) {
            RigidBodySpec2D spec{};
            spec.bodyType = ToRigidBodyType(e.rigidBody2D->bodyType);
            spec.mass = static_cast<double>(e.rigidBody2D->mass);
            spec.gravityScale = static_cast<double>(e.rigidBody2D->gravityScale);
            spec.linearDamping = static_cast<double>(e.rigidBody2D->linearDamping);
            spec.restitution = static_cast<double>(e.rigidBody2D->restitution);
            spec.friction = static_cast<double>(e.rigidBody2D->friction);
            spec.fixedRotation = e.rigidBody2D->fixedRotation;
            spec.rotationRad = static_cast<double>(e.localTransform.rotationEulerDeg.z) * (3.14159265358979323846 / 180.0);
            spec.active = e.active;
            if (e.collision2D.has_value() && !e.collision2D->disabled) {
                spec.halfExtents = {e.collision2D->halfExtents.x, e.collision2D->halfExtents.y};
                spec.offset = {e.collision2D->offset.x, e.collision2D->offset.y};
                spec.isTrigger = e.collision2D->isTrigger;
                spec.layer = e.collision2D->layerMask;
                spec.mask = 0xFFFFFFFFu;
            }
            (void)RegisterRigidBody2D(e.id, spec, true);
        }
        if (e.rigidBody3D.has_value()) {
            RigidBodySpec3D spec{};
            spec.bodyType = ToRigidBodyType(e.rigidBody3D->bodyType);
            spec.mass = static_cast<double>(e.rigidBody3D->mass);
            spec.gravityScale = static_cast<double>(e.rigidBody3D->gravityScale);
            spec.linearDamping = static_cast<double>(e.rigidBody3D->linearDamping);
            spec.restitution = static_cast<double>(e.rigidBody3D->restitution);
            spec.friction = static_cast<double>(e.rigidBody3D->friction);
            spec.freezeRotation = e.rigidBody3D->freezeRotation;
            spec.active = e.active;
            if (e.collider3D.has_value()) {
                spec.shapeKind = e.collider3D->shapeKind;
                spec.isSphere = (e.collider3D->shapeKind == 1);
                spec.halfExtents = {e.collider3D->halfExtents.x, e.collider3D->halfExtents.y, e.collider3D->halfExtents.z};
                spec.radius = (e.collider3D->shapeKind == 2)
                    ? static_cast<double>(std::max(e.collider3D->halfExtents.x, e.collider3D->halfExtents.z))
                    : static_cast<double>(std::max({e.collider3D->halfExtents.x, e.collider3D->halfExtents.y, e.collider3D->halfExtents.z}));
                spec.offset = {e.collider3D->offset.x, e.collider3D->offset.y, e.collider3D->offset.z};
                spec.isTrigger = e.collider3D->isTrigger;
                spec.layer = e.collider3D->layerMask;
                spec.mask = 0xFFFFFFFFu;
            }
            (void)RegisterRigidBody3D(e.id, spec, true);
        } else if (e.collider3D.has_value() && !e.collider3D->isTrigger && !e.characterBody3D.has_value() && e.scripts.empty()) {
            RigidBodySpec3D staticSpec{};
            staticSpec.bodyType = RigidBodyType::Static;
            e.localTransform.ToQuaternion(
                staticSpec.rotationQuat[0],
                staticSpec.rotationQuat[1],
                staticSpec.rotationQuat[2],
                staticSpec.rotationQuat[3]);
            staticSpec.shapeKind = e.collider3D->shapeKind;
            staticSpec.isSphere = (e.collider3D->shapeKind == 1);
            staticSpec.halfExtents = {e.collider3D->halfExtents.x, e.collider3D->halfExtents.y, e.collider3D->halfExtents.z};
            staticSpec.radius = (e.collider3D->shapeKind == 2)
                ? static_cast<double>(std::max(e.collider3D->halfExtents.x, e.collider3D->halfExtents.z))
                : static_cast<double>(std::max({e.collider3D->halfExtents.x, e.collider3D->halfExtents.y, e.collider3D->halfExtents.z}));
            staticSpec.offset = {e.collider3D->offset.x, e.collider3D->offset.y, e.collider3D->offset.z};
            staticSpec.layer = e.collider3D->layerMask;
            staticSpec.mask = 0xFFFFFFFFu;
            staticSpec.active = e.active;
            (void)RegisterRigidBody3D(e.id, staticSpec, true);
        }
        if (e.characterBody2D.has_value()) {
            CharacterRuntimeState2D cs{};
            cs.settings.maxSlopeAngleDeg = static_cast<double>(e.characterBody2D->maxSlopeAngleDeg);
            cs.settings.floorSnapLength = static_cast<double>(e.characterBody2D->floorSnapLength);
            cs.coyoteTimeSec = static_cast<double>(e.characterBody2D->coyoteTimeSec);
            cs.settings.oneWayCollision = e.characterBody2D->oneWayCollision;
            characterStates2D_[e.id] = cs;
        }
        if (e.characterBody3D.has_value()) {
            CharacterRuntimeState3D cs3{};
            cs3.settings.radius = static_cast<double>(e.characterBody3D->radius);
            cs3.settings.height = static_cast<double>(e.characterBody3D->height);
            cs3.settings.maxSlopeAngleDeg = static_cast<double>(e.characterBody3D->maxSlopeAngleDeg);
            cs3.settings.stepHeight = static_cast<double>(e.characterBody3D->stepHeight);
            cs3.settings.floorSnapLength = static_cast<double>(e.characterBody3D->floorSnapLength);
            cs3.coyoteTimeSec = static_cast<double>(e.characterBody3D->coyoteTimeSec);
            characterStates3D_[e.id] = cs3;
        }
        if (e.animator3D.has_value()) {
            AnimatorRuntimeState3D as3{};
            as3.clipName = e.animator3D->clipName;
            as3.speed = e.animator3D->speed;
            as3.playing = e.animator3D->playing;
            as3.loop = e.animator3D->loop;
            as3.blendDuration = e.animator3D->blendDuration;
            as3.attachBoneName = e.animator3D->attachBoneName;
            as3.attachChildEntityId = e.animator3D->attachChildEntityId;
            if (e.mesh3D.has_value()) as3.meshPath = e.mesh3D->meshPath;
            animatorStates3D_[e.id] = std::move(as3);
        }
        if (e.navAgent3D.has_value()) {
            NavAgentRuntimeState3D na3{};
            na3.targetPosition = e.navAgent3D->targetPosition;
            na3.moveSpeed = e.navAgent3D->moveSpeed;
            na3.acceleration = e.navAgent3D->acceleration;
            na3.stoppingDistance = e.navAgent3D->stoppingDistance;
            na3.avoidanceRadius = e.navAgent3D->avoidanceRadius;
            na3.autoRepath = e.navAgent3D->autoRepath;
            na3.enabled = e.navAgent3D->enabled;
            navAgentStates3D_[e.id] = std::move(na3);
        }
        if (e.motionScene.has_value()) {
            AttachEntityMotionInstance(e.id, *e.motionScene);
        }
        if (e.animator2D.has_value()) {
            AttachEntityAnimator2D(e.id, *e.animator2D);
        }
        if (e.sequencerPlayer.has_value() && e.active && !e.sequencerPlayer->clipPath.empty()) {
            AttachEntitySequencerInstance(e.id, *e.sequencerPlayer);
        }
        for (const auto& sc : e.scripts) {
            if (sc.canonicalTypeName.empty()) continue;
            ScopedActiveEntity entScope(static_cast<std::int64_t>(e.id));
            realscript::game::SceneScriptOptions attachOpts{};
            attachOpts.owner = realscript::runtime::Value{
                realscript::runtime::LongValue{static_cast<std::int64_t>(e.id)}};
            if (!sceneRuntime_->attachComponent(reid, sc.canonicalTypeName, attachOpts)) continue;
            sceneRuntime_->setComponentEnabled(reid, sc.canonicalTypeName, sc.enabled);
            for (const auto& [propName, propVal] : sc.properties) {
                const auto rv = ToRuntimeValue(propVal);
                if (!sceneRuntime_->setInspectorMember(reid, sc.canonicalTypeName, propName, rv)) {
                    if (auto* obj = sceneRuntime_->getComponent(reid, sc.canonicalTypeName)) {
                        realscript::runtime::RuntimeError ignoreErr{};
                        (void)scriptRuntime_->setMember(*obj, propName, rv, ignoreErr);
                    }
                }
            }
        }
    }

    RebuildTilemapColliderStrips();
    SyncRuntimeTransformsToLiveEntities();
    return static_cast<std::int64_t>(rootExtId);
}

bool EngineWorld::RegisterRigidBody2D(
    std::uint64_t entityId,
    const RigidBodySpec2D& spec,
    bool useEntityTransform) {
    if (entityId == 0u) return false;
    const std::uint64_t extId = NormalizeEntityId(entityId);
    RigidBodySpec2D resolved = spec;

    if (sceneRuntime_) {
        const auto reid = LookupRuntimeEntity(extId);
        if (reid != 0) {
            if (useEntityTransform) {
                const auto tr = sceneRuntime_->getLocalTransform(reid);
                resolved.position = {FixedToDouble(tr.position.x), FixedToDouble(tr.position.y)};
            }
            resolved.active = sceneRuntime_->isActiveInHierarchy(reid);
            if (!sceneRuntime_->getEntityCollider2D(reid).has_value()) {
                realscript::game::SceneCollider2D col{};
                col.halfExtents = {DoubleToFixed(resolved.halfExtents.x), DoubleToFixed(resolved.halfExtents.y)};
                col.radius = DoubleToFixed(resolved.radius);
                col.isCircle = resolved.isCircle;
                col.isTrigger = resolved.isTrigger;
                col.layerMask = resolved.layer;
                col.collisionLayer = resolved.layer;
                col.collisionMask = resolved.mask;
                sceneRuntime_->setEntityCollider2D(reid, col);
            }
        }
    }
    physicsWorld_.SetBody2D(extId, resolved);
    return true;
}

bool EngineWorld::RegisterRigidBody3D(
    std::uint64_t entityId,
    const RigidBodySpec3D& spec,
    bool useEntityTransform) {
    if (entityId == 0u) return false;
    const std::uint64_t extId = NormalizeEntityId(entityId);
    RigidBodySpec3D resolved = spec;

    if (sceneRuntime_) {
        const auto reid = LookupRuntimeEntity(extId);
        if (reid != 0) {
            if (useEntityTransform) {
                const auto tr = sceneRuntime_->getLocalTransform(reid);
                resolved.position = {
                    FixedToDouble(tr.position.x),
                    FixedToDouble(tr.position.y),
                    FixedToDouble(tr.position.z)};
            }
            resolved.active = sceneRuntime_->isActiveInHierarchy(reid);
            if (!sceneRuntime_->getEntityCollider3D(reid).has_value()) {
                realscript::game::SceneCollider3D col{};
                col.halfExtents = {
                    DoubleToFixed(resolved.halfExtents.x),
                    DoubleToFixed(resolved.halfExtents.y),
                    DoubleToFixed(resolved.halfExtents.z)};
                col.radius = DoubleToFixed(resolved.radius);
                col.isSphere = resolved.isSphere;
                col.isTrigger = resolved.isTrigger;
                col.layerMask = resolved.layer;
                col.collisionLayer = resolved.layer;
                col.collisionMask = resolved.mask;
                sceneRuntime_->setEntityCollider3D(reid, col);
            }
        }
    }
    physicsWorld_.SetBody3D(extId, resolved);
    return true;
}

bool EngineWorld::RegisterAudioSource(
    std::uint64_t entityId,
    const AudioSourceBinding& spec) {
    if (entityId == 0u || spec.clipPath.empty()) return false;
    const std::uint64_t extId = NormalizeEntityId(entityId);
    AudioSourceBinding binding = spec;
    binding.activeVoice = 0u;

    if (binding.playOnStart && sceneRuntime_ &&
        sceneRuntime_->executionMode() == realscript::game::SceneExecutionMode::Play) {
        AudioPlayOptions opts{};
        opts.volume = binding.volume;
        opts.pitch = binding.pitch;
        opts.loop = binding.loop;
        opts.bus = binding.bus;
        opts.spatial = binding.spatial3D;
        opts.maxDistance = binding.maxDistance;
        const auto reid = LookupRuntimeEntity(extId);
        if (reid != 0) {
            const auto tr = sceneRuntime_->getWorldTransform(reid);
            opts.position = {
                static_cast<float>(FixedToDouble(tr.position.x)),
                static_cast<float>(FixedToDouble(tr.position.y)),
                static_cast<float>(FixedToDouble(tr.position.z))};
        }
        binding.activeVoice = audioEngine_.Play(ResolveRuntimeAssetPath(binding.clipPath), opts);
    }

    audioSources_[extId] = std::move(binding);
    return true;
}

bool EngineWorld::ConnectSceneSignal(
    std::uint64_t srcEntityId,
    const std::string& srcComp,
    const std::string& signalName,
    std::uint64_t dstEntityId,
    const std::string& dstComp,
    const std::string& dstMethod) {
    if (!sceneRuntime_ || srcEntityId == 0u || dstEntityId == 0u || signalName.empty() || dstMethod.empty()) {
        return false;
    }
    const auto srcReid = LookupRuntimeEntity(srcEntityId);
    const auto dstReid = LookupRuntimeEntity(dstEntityId);
    if (srcReid == 0 || dstReid == 0) return false;

    // 1. Prefer strongly-typed RealScript event delegate connection when declared on source component
    if (sceneRuntime_->connectSignal(srcReid, srcComp, signalName, dstReid, dstComp, dstMethod)) {
        return true;
    }

    // 2. Fallback to dynamic named signal routing (Godot-style signals without delegate boilerplate)
    const std::uint64_t srcExt = ExternalIdForRuntime(srcReid);
    const std::uint64_t dstExt = ExternalIdForRuntime(dstReid);
    for (const auto& existing : dynamicSignals_) {
        if (existing.srcEntityId == srcExt &&
            existing.srcComp == srcComp &&
            existing.signalName == signalName &&
            existing.dstEntityId == dstExt &&
            existing.dstComp == dstComp &&
            existing.dstMethod == dstMethod) {
            return true;
        }
    }
    dynamicSignals_.push_back(DynamicSignalConnection{
        srcExt, srcComp, signalName, dstExt, dstComp, dstMethod});
    return true;
}

std::size_t EngineWorld::EmitSceneSignal(
    std::uint64_t srcEntityId,
    const std::string& signalName) {
    if (!sceneRuntime_ || srcEntityId == 0u || signalName.empty()) return 0u;
    const auto srcReid = LookupRuntimeEntity(srcEntityId);
    if (srcReid == 0) return 0u;

    std::size_t delivered = sceneRuntime_->emitSignal(srcReid, signalName);

    const std::uint64_t srcExt = ExternalIdForRuntime(srcReid);
    const auto snapshot = dynamicSignals_;
    for (const auto& conn : snapshot) {
        if (conn.srcEntityId != srcExt || conn.signalName != signalName) continue;
        const auto dstReid = LookupRuntimeEntity(conn.dstEntityId);
        if (dstReid == 0 || !sceneRuntime_->isEntityAlive(dstReid)) continue;
        const auto res = conn.dstComp.empty()
            ? sceneRuntime_->invoke(dstReid, conn.dstMethod)
            : sceneRuntime_->invokeComponent(dstReid, conn.dstComp, conn.dstMethod);
        if (res.succeeded) {
            ++delivered;
        }
    }
    return delivered;
}

void EngineWorld::SyncPhysicsPositionsToSceneRuntime() {
    if (!sceneRuntime_) return;
    for (const auto& [extId, body] : physicsWorld_.Bodies2D()) {
        if (!body.active || body.bodyType == RigidBodyType::Static) continue;
        const auto reid = LookupRuntimeEntity(extId);
        if (reid == 0 || !sceneRuntime_->isEntityAlive(reid)) continue;
        auto tr = sceneRuntime_->getLocalTransform(reid);
        tr.position.x = DoubleToFixed(body.position.x);
        tr.position.y = DoubleToFixed(body.position.y);
        sceneRuntime_->setLocalTransform(reid, tr);
    }
    for (const auto& [extId, body] : physicsWorld_.Bodies3D()) {
        if (!body.active || body.bodyType == RigidBodyType::Static) continue;
        const auto reid = LookupRuntimeEntity(extId);
        if (reid == 0 || !sceneRuntime_->isEntityAlive(reid)) continue;
        auto tr = sceneRuntime_->getLocalTransform(reid);
        tr.position.x = DoubleToFixed(body.position.x);
        tr.position.y = DoubleToFixed(body.position.y);
        tr.position.z = DoubleToFixed(body.position.z);
        sceneRuntime_->setLocalTransform(reid, tr);
    }
}

void EngineWorld::DispatchSolidPhysicsCallbacks() {
    if (!sceneRuntime_) return;

    auto dispatchCollisionPair = [&](
        std::uint64_t extA,
        std::uint64_t extB,
        const char* callbackName) {
        const auto reidA = LookupRuntimeEntity(extA);
        const auto reidB = LookupRuntimeEntity(extB);
        if (reidA == 0 || reidB == 0) return;
        (void)sceneRuntime_->dispatch(realscript::game::ScriptEvent{
            reidA, callbackName, {realscript::runtime::Value{static_cast<std::int64_t>(extB)}}});
        (void)sceneRuntime_->dispatch(realscript::game::ScriptEvent{
            reidB, callbackName, {realscript::runtime::Value{static_cast<std::int64_t>(extA)}}});
    };

    // 2D solid contacts that were cleanly separated by the rigidbody solver
    std::set<std::pair<std::uint64_t, std::uint64_t>> curr2D;
    for (const auto& c : physicsWorld_.Contacts2D()) {
        if (c.isTrigger) continue;
        const auto pair = c.entityA < c.entityB
            ? std::make_pair(c.entityA, c.entityB)
            : std::make_pair(c.entityB, c.entityA);
        const auto reidA = LookupRuntimeEntity(pair.first);
        const auto reidB = LookupRuntimeEntity(pair.second);
        const auto reidPair = reidA < reidB ? std::make_pair(reidA, reidB) : std::make_pair(reidB, reidA);
        if (sceneRuntime_->activeOverlaps2D().find(reidPair) != sceneRuntime_->activeOverlaps2D().end()) {
            continue; // Already dispatched by sceneRuntime_->stepPhysics2D()
        }
        curr2D.insert(pair);
        const bool existed = prevSolidContacts2D_.find(pair) != prevSolidContacts2D_.end();
        dispatchCollisionPair(pair.first, pair.second, existed ? "OnCollisionStay" : "OnCollisionEnter");
    }
    for (const auto& oldPair : prevSolidContacts2D_) {
        if (curr2D.find(oldPair) == curr2D.end()) {
            dispatchCollisionPair(oldPair.first, oldPair.second, "OnCollisionExit");
        }
    }
    prevSolidContacts2D_ = std::move(curr2D);

    // 2D trigger overlaps with canonical external entity IDs (`OnTriggerEnter2D` / `OnTriggerExit2D`)
    std::set<std::pair<std::uint64_t, std::uint64_t>> currTriggers2D;
    for (const auto& ov : sceneRuntime_->activeOverlaps2D()) {
        const std::uint64_t extA = ExternalIdForRuntime(ov.first);
        const std::uint64_t extB = ExternalIdForRuntime(ov.second);
        if (extA == 0u || extB == 0u || extA == extB) continue;
        bool anyTrigger = false;
        if (const auto itA = runtimeToLiveIndex_.find(ov.first);
            itA != runtimeToLiveIndex_.end() && itA->second < liveEntities_.size() &&
            liveEntities_[itA->second].resolved.collision2D.has_value()) {
            anyTrigger = anyTrigger || liveEntities_[itA->second].resolved.collision2D->isTrigger;
        }
        if (const auto itB = runtimeToLiveIndex_.find(ov.second);
            itB != runtimeToLiveIndex_.end() && itB->second < liveEntities_.size() &&
            liveEntities_[itB->second].resolved.collision2D.has_value()) {
            anyTrigger = anyTrigger || liveEntities_[itB->second].resolved.collision2D->isTrigger;
        }
        if (!anyTrigger) continue;
        const auto pair = extA < extB ? std::make_pair(extA, extB) : std::make_pair(extB, extA);
        currTriggers2D.insert(pair);
        if (prevTriggerOverlaps2D_.find(pair) == prevTriggerOverlaps2D_.end()) {
            auto dispatchTrig = [&](realscript::game::SceneEntityId dstReid, std::uint64_t otherExt) {
                if (dstReid == 0) return;
                const auto otherLong = realscript::runtime::Value{
                    realscript::runtime::LongValue{static_cast<std::int64_t>(otherExt)}};
                if (sceneRuntime_->dispatch(realscript::game::ScriptEvent{dstReid, "OnTriggerEnter2D", {otherLong}}) == 0u) {
                    (void)sceneRuntime_->dispatch(realscript::game::ScriptEvent{
                        dstReid, "OnTriggerEnter2D", {realscript::runtime::Value{static_cast<std::int64_t>(otherExt)}}});
                }
            };
            dispatchTrig(LookupRuntimeEntity(pair.first), pair.second);
            dispatchTrig(LookupRuntimeEntity(pair.second), pair.first);
        }
    }
    for (const auto& oldTrig : prevTriggerOverlaps2D_) {
        if (currTriggers2D.find(oldTrig) == currTriggers2D.end()) {
            auto dispatchTrigExit = [&](realscript::game::SceneEntityId dstReid, std::uint64_t otherExt) {
                if (dstReid == 0) return;
                const auto otherLong = realscript::runtime::Value{
                    realscript::runtime::LongValue{static_cast<std::int64_t>(otherExt)}};
                if (sceneRuntime_->dispatch(realscript::game::ScriptEvent{dstReid, "OnTriggerExit2D", {otherLong}}) == 0u) {
                    (void)sceneRuntime_->dispatch(realscript::game::ScriptEvent{
                        dstReid, "OnTriggerExit2D", {realscript::runtime::Value{static_cast<std::int64_t>(otherExt)}}});
                }
            };
            dispatchTrigExit(LookupRuntimeEntity(oldTrig.first), oldTrig.second);
            dispatchTrigExit(LookupRuntimeEntity(oldTrig.second), oldTrig.first);
        }
    }
    prevTriggerOverlaps2D_ = std::move(currTriggers2D);

    // 3D solid contacts that were cleanly separated by the rigidbody solver
    std::set<std::pair<std::uint64_t, std::uint64_t>> curr3D;
    for (const auto& c : physicsWorld_.Contacts3D()) {
        if (c.isTrigger) continue;
        const auto pair = c.entityA < c.entityB
            ? std::make_pair(c.entityA, c.entityB)
            : std::make_pair(c.entityB, c.entityA);
        const auto reidA = LookupRuntimeEntity(pair.first);
        const auto reidB = LookupRuntimeEntity(pair.second);
        const auto reidPair = reidA < reidB ? std::make_pair(reidA, reidB) : std::make_pair(reidB, reidA);
        if (sceneRuntime_->activeOverlaps3D().find(reidPair) != sceneRuntime_->activeOverlaps3D().end()) {
            continue;
        }
        curr3D.insert(pair);
        const bool existed = prevSolidContacts3D_.find(pair) != prevSolidContacts3D_.end();
        dispatchCollisionPair(pair.first, pair.second, existed ? "OnCollisionStay3D" : "OnCollisionEnter3D");
    }
    for (const auto& oldPair : prevSolidContacts3D_) {
        if (curr3D.find(oldPair) == curr3D.end()) {
            dispatchCollisionPair(oldPair.first, oldPair.second, "OnCollisionExit3D");
        }
    }
    prevSolidContacts3D_ = std::move(curr3D);
}

void EngineWorld::SyncAudioSourcesAndListener() {
    if (!sceneRuntime_) return;
    if (audioListenerEntityId_ != 0u) {
        const auto listenerReid = LookupRuntimeEntity(audioListenerEntityId_);
        if (listenerReid != 0 && sceneRuntime_->isEntityAlive(listenerReid)) {
            ApplyListenerWorldTransform(audioEngine_, sceneRuntime_->getWorldTransform(listenerReid));
        }
    }
    for (auto& [extId, src] : audioSources_) {
        if (src.activeVoice == 0u || !src.spatial3D) continue;
        if (!audioEngine_.IsVoicePlaying(src.activeVoice)) {
            src.activeVoice = 0u;
            continue;
        }
        const auto reid = LookupRuntimeEntity(extId);
        if (reid == 0 || !sceneRuntime_->isEntityAlive(reid)) continue;
        const auto tr = sceneRuntime_->getWorldTransform(reid);
        audioEngine_.SetVoicePosition(src.activeVoice, AudioVec3{
            static_cast<float>(FixedToDouble(tr.position.x)),
            static_cast<float>(FixedToDouble(tr.position.y)),
            static_cast<float>(FixedToDouble(tr.position.z))});
    }
}

void EngineWorld::StepPlayFrame(double deltaTime) {
    if (!sceneRuntime_) return;
    ++frameCount_;
    lastDeltaTime_ = deltaTime;
    overlayQuads2D_.clear();
    if (std::isfinite(deltaTime) && deltaTime > 0.0) {
        elapsedTime_ += deltaTime;
    }

    ScopedActiveWorld scope(this, deltaTime);

    // 1. Push InputMap actions/axes into SceneScriptRuntime & advance SequencerPlayer clips
    inputMap_.SyncToSceneRuntime(*sceneRuntime_);
    StepSequencers(deltaTime);

    // 2. Step deterministic 2D & 3D RigidBody physics (sub-stepped for stability on large dt)
    if (std::isfinite(deltaTime) && deltaTime > 0.0 &&
        (!physicsWorld_.Bodies2D().empty() || !physicsWorld_.Bodies3D().empty())) {
        std::uint32_t subSteps = 1u;
        if (deltaTime > fixedPhysicsMaxSubStep_ + 1e-6) {
            subSteps = static_cast<std::uint32_t>(std::ceil(deltaTime / fixedPhysicsMaxSubStep_));
            if (subSteps > 8u) subSteps = 8u;
        }
        const double subDt = deltaTime / static_cast<double>(subSteps);
        for (std::uint32_t s = 0; s < subSteps; ++s) {
            physicsWorld_.Step(subDt);
        }
        SyncPhysicsPositionsToSceneRuntime();
    }

    // 3. Scene collider overlap/trigger dispatch, rigidbody solid contacts, and .amob MotionScene step + hitboxes
    sceneRuntime_->stepPhysics2D();
    sceneRuntime_->stepPhysics3D();
    DispatchSolidPhysicsCallbacks();
    StepGodot2DAnimationNodes(deltaTime);
    StepMotionAndDispatchHitboxes(deltaTime);

    if (std::isfinite(deltaTime) && deltaTime > 0.0 && cameraTrauma_ > 0.0f) {
        cameraTrauma_ = std::max(0.0f, cameraTrauma_ - static_cast<float>(deltaTime * 1.25));
    }

#if defined(AERO_ENGINE_HAS_GAMEPACK_BRIDGE)
    if (hudBridge_ && hudBridge_->IsBound()) {
        (void)hudBridge_->FlushQueuedSimCommands();
    }
#endif

    // 4. Deterministic GameplayHost timers/sequences/events + NavAgent3D + Script lifecycle + Animator3D
    StepNavAgents3D(deltaTime);
    if (gameplayDriver_ && std::isfinite(deltaTime) && deltaTime > 0.0) {
        realscript::game::SceneGameplayDriver::Options drvOpts{};
        drvOpts.evaluateTriggers = false;
        drvOpts.flushSceneEvents = false;
        (void)gameplayDriver_->advance(deltaTime, drvOpts);
    }
    sceneRuntime_->fixedUpdate(deltaTime);
    sceneRuntime_->update(deltaTime);
    sceneRuntime_->lateUpdate(deltaTime);
    StepSpringArmCameras3D(deltaTime);
    StepAnimators3D(deltaTime);
    sceneRuntime_->flushEvents();
    sceneRuntime_->flushDestroyedEntities();
    pendingDestroyedExternalIds_.clear();
    if (!sceneRuntime_->errors().empty()) {
        for (const auto& scErr : sceneRuntime_->errors()) {
            std::string msg = "[ScriptError] " + scErr.callback + ": " + scErr.error.message;
            for (const auto& fr : scErr.error.symbolizedStackTrace) { msg += "\n  at " + fr; }
            if (scErr.error.symbolizedStackTrace.empty()) {
                for (const auto& fr : scErr.error.stackTrace) { msg += "\n  at " + fr; }
            }
            AppendConsoleLog(msg, EngineLogLevel::Error);
            std::fprintf(stderr, "%s\n", msg.c_str());
        }
        sceneRuntime_->clearErrors();
    }

    // 5. Update 3D spatial audio sources & advance input edge state
    SyncAudioSourcesAndListener();
    sceneRuntime_->advanceInputTick();
    inputMap_.AdvanceFrame();

    SyncRuntimeTransformsToLiveEntities();

#if defined(AERO_ENGINE_HAS_GAMEPACK_BRIDGE)
    if (hudBridge_ && hudBridge_->IsBound()) {
        (void)hudBridge_->FlushTrackB();
    }
#endif
}

bool EngineWorld::RestorePhysicsState(const std::vector<std::uint8_t>& bytes) {
    if (!physicsWorld_.RestoreState(bytes)) return false;
    SyncPhysicsPositionsToSceneRuntime();
    SyncRuntimeTransformsToLiveEntities();
    return true;
}

void EngineWorld::SyncFromRestoredSnapshot() {
    if (!sceneRuntime_) return;
    const auto reids = sceneRuntime_->entities();
    if (reids.size() == liveEntities_.size()) {
        docOrFlatIdToRuntime_.clear();
        runtimeToExternalId_.clear();
        runtimeToLiveIndex_.clear();
        for (std::size_t i = 0; i < reids.size(); ++i) {
            const auto reid = reids[i];
            runtimeToLiveIndex_[reid] = i;
            std::uint64_t canonicalExtId = liveEntities_[i].resolved.id;
            if (liveEntities_[i].documentEntityId != 0 && liveEntities_[i].prefabSubEntityId == 0) {
                canonicalExtId = liveEntities_[i].documentEntityId;
                docOrFlatIdToRuntime_[liveEntities_[i].documentEntityId] = reid;
            }
            docOrFlatIdToRuntime_[liveEntities_[i].resolved.id] = reid;
            runtimeToExternalId_[reid] = canonicalExtId;
        }
    }
    SyncRuntimeTransformsToLiveEntities();
}

bool EngineWorld::StepEditorTools(
    double deltaTime,
    const realscript::game::ScriptMetadataRegistry& metadata,
    std::uint64_t instructionBudget,
    std::string* outBudgetTrapError) {
    if (!sceneRuntime_ || !scriptRuntime_) return true;
    ScopedActiveWorld scope(this, deltaTime);

    realscript::runtime::ExecutionOptions opts{};
    opts.limits.instructionBudget = instructionBudget;
    sceneRuntime_->setExecutionOptions(opts);
    sceneRuntime_->clearErrors();

    bool clean = true;
    for (std::size_t i = 0; i < liveEntities_.size(); ++i) {
        const EntityRecord& e = liveEntities_[i].resolved;
        if (!e.active) continue;
        const auto reid = LookupRuntimeEntity(e.id);
        if (reid == 0) continue;

        for (const auto& sc : e.scripts) {
            if (!sc.enabled) continue;
            const bool isEditTool =
                metadata.findTypeAttribute(sc.canonicalTypeName, "ExecuteInEditMode") != nullptr ||
                metadata.findTypeAttribute(sc.canonicalTypeName, "Tool") != nullptr;
            if (!isEditTool) continue;

            auto* compObj = sceneRuntime_->getComponent(reid, sc.canonicalTypeName);
            if (!compObj) continue;
            auto method = scriptRuntime_->findMethod(compObj->type(), "OnEditorUpdate", 1u);
            if (!method.has_value()) continue;

            std::vector<realscript::runtime::Value> args{realscript::runtime::Value{deltaTime}};
            const auto callRes = scriptRuntime_->invoke(*compObj, *method, args, opts);
            if (!callRes.succeeded) {
                clean = false;
                if (outBudgetTrapError) {
                    *outBudgetTrapError = sc.canonicalTypeName + "::OnEditorUpdate halted: " + callRes.error.message;
                }
            }
        }
    }

    SyncRuntimeTransformsToLiveEntities();
    return clean;
}

realscript::game::SceneHotReloadReport EngineWorld::HotReloadScripts(
    const realscript::game::GameProgram& newProgram,
    const realscript::game::ScriptMetadataRegistry* metadata) {
    if (!sceneRuntime_) return {};
    ScopedActiveWorld scope(this, lastDeltaTime_);
#if defined(AERO_ENGINE_HAS_GAMEPACK_BRIDGE)
    auto report = (hudBridge_ && hudBridge_->IsBound())
        ? hudBridge_->HotReloadScene(newProgram, metadata)
        : sceneRuntime_->hotReload(newProgram, metadata);
#else
    auto report = sceneRuntime_->hotReload(newProgram, metadata);
#endif
    SyncRuntimeTransformsToLiveEntities();
    return report;
}

#if defined(AERO_ENGINE_HAS_GAMEPACK_BRIDGE)
bool EngineWorld::BindHudView(
    aero::IView& view,
    const aero::GamePackBridgeConfig& config) {
    if (!sceneRuntime_) {
        return false;
    }
    if (!hudBridge_) {
        hudBridge_ = std::make_unique<aero::GamePackBridge>();
    }
    return hudBridge_->Bind(view, *sceneRuntime_, nullptr, config);
}

void EngineWorld::UnbindHudView() noexcept {
    if (hudBridge_) {
        hudBridge_->Unbind();
        hudBridge_.reset();
    }
}
#endif

bool EngineWorld::SetLiveScriptProperty(
    std::uint64_t documentEntityId,
    const std::string& canonicalTypeName,
    const std::string& memberName,
    const ScenePropertyValue& value) {
    if (!sceneRuntime_ || !scriptRuntime_) return false;
    const auto reid = LookupRuntimeEntity(documentEntityId);
    if (reid == 0) return false;
    const auto rv = ToRuntimeValue(value);
    if (sceneRuntime_->setInspectorMember(reid, canonicalTypeName, memberName, rv)) {
        return true;
    }
    if (auto* obj = sceneRuntime_->getComponent(reid, canonicalTypeName)) {
        realscript::runtime::RuntimeError err{};
        return scriptRuntime_->setMember(*obj, memberName, rv, err);
    }
    return false;
}

bool EngineWorld::ReadLiveScriptProperty(
    std::uint64_t documentEntityId,
    const std::string& canonicalTypeName,
    const std::string& memberName,
    ScenePropertyValue& outValue) const {
    if (!sceneRuntime_ || !scriptRuntime_) return false;
    const auto reid = LookupRuntimeEntity(documentEntityId);
    if (reid == 0) return false;
    const auto* obj = sceneRuntime_->getComponent(reid, canonicalTypeName);
    if (!obj) return false;
    realscript::runtime::RuntimeError err{};
    const auto valOpt = scriptRuntime_->getMember(*obj, memberName, err);
    if (!valOpt.has_value()) return false;
    if (const auto* ref = std::get_if<realscript::runtime::ObjectRef>(&*valOpt);
        ref && ref->valid() && ref->kind == realscript::runtime::ObjectKind::String && scriptRuntime_->heap()) {
        if (const auto sv = scriptRuntime_->heap()->stringView(*ref)) {
            outValue = ScenePropertyValue(std::string(sv->data(), sv->size()));
            return true;
        }
    }
    outValue = FromRuntimeValue(*valOpt);
    return true;
}

bool EngineWorld::SetLiveTransformProperty(
    std::uint64_t documentEntityId,
    std::string_view propSubPath,
    const ScenePropertyValue& value) {
    if (!sceneRuntime_) return false;
    const auto reid = LookupRuntimeEntity(documentEntityId);
    if (reid == 0) return false;
    const auto liveIt = runtimeToLiveIndex_.find(reid);
    if (liveIt == runtimeToLiveIndex_.end()) return false;

    EntityRecord& liveRec = liveEntities_[liveIt->second].resolved;
    const std::string fullPath = "Transform/" + std::string(propSubPath);
    if (!SceneDocument::SetEntityProperty(liveRec, fullPath, value)) {
        return false;
    }
    sceneRuntime_->setLocalTransform(reid, liveRec.localTransform.ToDeterministic());
    const std::uint64_t extId = ExternalIdForRuntime(reid);
    (void)physicsWorld_.SetBody2DPosition(extId, PhysicsVec2{liveRec.localTransform.position.x, liveRec.localTransform.position.y});
    (void)physicsWorld_.SetBody3DPosition(extId, PhysicsVec3{
        liveRec.localTransform.position.x,
        liveRec.localTransform.position.y,
        liveRec.localTransform.position.z});
    return true;
}

void EngineWorld::BindInputKey(const std::string& action, std::uint32_t keyCode) {
    inputMap_.BindKey(action, keyCode);
}

void EngineWorld::FeedKeyState(std::uint32_t keyCode, bool down) {
    inputMap_.FeedKeyState(keyCode, down);
    if (sceneRuntime_) {
        inputMap_.SyncToSceneRuntime(*sceneRuntime_);
    }
}

void EngineWorld::SetInputAction(const std::string& action, bool pressed) {
    inputMap_.SetActionOverride(action, pressed);
    if (sceneRuntime_) {
        sceneRuntime_->setInputAction(action, inputMap_.IsActionPressed(action));
    }
}

void EngineWorld::SetInputAxis2D(const std::string& axisName, double x, double y) {
    inputMap_.SetAxis2DOverride(axisName, PhysicsVec2{x, y});
    if (sceneRuntime_) {
        const PhysicsVec2 v = inputMap_.GetAxis2D(axisName);
        sceneRuntime_->setInputAxis2D(axisName, realscript::game::Vec2{DoubleToFixed(v.x), DoubleToFixed(v.y)});
    }
}

bool EngineWorld::IsInputActionPressed(const std::string& action) const noexcept {
    if (inputMap_.IsActionPressed(action)) return true;
    return sceneRuntime_ ? sceneRuntime_->isInputActionPressed(action) : false;
}

bool EngineWorld::IsInputActionJustPressed(const std::string& action) const noexcept {
    if (inputMap_.IsActionJustPressed(action)) return true;
    return sceneRuntime_ ? sceneRuntime_->isInputActionJustPressed(action) : false;
}

bool EngineWorld::IsInputActionJustReleased(const std::string& action) const noexcept {
    if (inputMap_.IsActionJustReleased(action)) return true;
    return sceneRuntime_ ? sceneRuntime_->isInputActionJustReleased(action) : false;
}

PhysicsVec2 EngineWorld::GetInputAxis2D(const std::string& axisName) const noexcept {
    const PhysicsVec2 v = inputMap_.GetAxis2D(axisName);
    if (v.x != 0.0 || v.y != 0.0 || !sceneRuntime_) return v;
    const auto sv = sceneRuntime_->getInputAxis2D(axisName);
    return PhysicsVec2{FixedToDouble(sv.x), FixedToDouble(sv.y)};
}

std::optional<PhysicsRaycastHit2D> EngineWorld::Raycast2D(
    PhysicsVec2 origin,
    PhysicsVec2 direction,
    double maxDistance,
    std::uint32_t layerMask) const {
    auto best = physicsWorld_.Raycast2D(origin, direction, maxDistance, layerMask, nullptr);
    if (sceneRuntime_) {
        const double dLen = std::sqrt(direction.x * direction.x + direction.y * direction.y);
        if (dLen > 1e-9 && maxDistance >= 0.0) {
            const auto sceneHit = sceneRuntime_->raycast2D(
                realscript::game::Vec2{DoubleToFixed(origin.x), DoubleToFixed(origin.y)},
                realscript::game::Vec2{DoubleToFixed(direction.x / dLen), DoubleToFixed(direction.y / dLen)},
                DoubleToFixed(maxDistance),
                layerMask);
            if (sceneHit.has_value()) {
                PhysicsRaycastHit2D converted{};
                converted.entity = ExternalIdForRuntime(sceneHit->entity);
                converted.point = {FixedToDouble(sceneHit->point.x), FixedToDouble(sceneHit->point.y)};
                converted.normal = {FixedToDouble(sceneHit->normal.x), FixedToDouble(sceneHit->normal.y)};
                converted.distance = FixedToDouble(sceneHit->distance);
                if (!best.has_value() || converted.distance < best->distance - 1e-6) {
                    best = converted;
                }
            }
        }
    }
    return best;
}

std::optional<PhysicsRaycastHit3D> EngineWorld::Raycast3D(
    PhysicsVec3 origin,
    PhysicsVec3 direction,
    double maxDistance,
    std::uint32_t layerMask) const {
    auto best = physicsWorld_.Raycast3D(origin, direction, maxDistance, layerMask, nullptr);
    if (sceneRuntime_) {
        const double dLen = std::sqrt(direction.x * direction.x + direction.y * direction.y + direction.z * direction.z);
        if (dLen > 1e-9 && maxDistance >= 0.0) {
            const auto sceneHit = sceneRuntime_->raycast3D(
                realscript::game::Vec3{DoubleToFixed(origin.x), DoubleToFixed(origin.y), DoubleToFixed(origin.z)},
                realscript::game::Vec3{
                    DoubleToFixed(direction.x / dLen),
                    DoubleToFixed(direction.y / dLen),
                    DoubleToFixed(direction.z / dLen)},
                DoubleToFixed(maxDistance),
                layerMask);
            if (sceneHit.has_value()) {
                PhysicsRaycastHit3D converted{};
                converted.entity = ExternalIdForRuntime(sceneHit->entity);
                converted.point = {
                    FixedToDouble(sceneHit->point.x),
                    FixedToDouble(sceneHit->point.y),
                    FixedToDouble(sceneHit->point.z)};
                converted.normal = {
                    FixedToDouble(sceneHit->normal.x),
                    FixedToDouble(sceneHit->normal.y),
                    FixedToDouble(sceneHit->normal.z)};
                converted.distance = FixedToDouble(sceneHit->distance);
                if (!best.has_value() || converted.distance < best->distance - 1e-6) {
                    best = converted;
                }
            }
        }
    }
    return best;
}

bool EngineWorld::SaveSlot(const std::string& key, const std::string& value) {
    if (key.empty()) return false;
    saveSlots_[key] = value;
    if (sceneRuntime_) {
        sceneRuntime_->setSaveGameSlot(key, value);
    }
    return true;
}

std::string EngineWorld::LoadSlot(const std::string& key) const {
    if (key.empty()) return {};
    if (sceneRuntime_) {
        if (const auto s = sceneRuntime_->getSaveGameSlot(key)) {
            return *s;
        }
    }
    const auto it = saveSlots_.find(key);
    return it != saveSlots_.end() ? it->second : std::string{};
}

realscript::game::SceneEntityId EngineWorld::LookupRuntimeEntity(std::uint64_t documentEntityId) const noexcept {
    const auto it = docOrFlatIdToRuntime_.find(documentEntityId);
    if (it != docOrFlatIdToRuntime_.end()) return it->second;
    if (sceneRuntime_ && sceneRuntime_->isEntityAlive(documentEntityId)) {
        return documentEntityId;
    }
    return 0;
}

std::uint64_t EngineWorld::ExternalIdForRuntime(realscript::game::SceneEntityId runtimeEntityId) const noexcept {
    const auto it = runtimeToExternalId_.find(runtimeEntityId);
    return it != runtimeToExternalId_.end() ? it->second : runtimeEntityId;
}

std::uint64_t EngineWorld::NormalizeEntityId(std::uint64_t anyEntityId) const noexcept {
    const auto rtIt = runtimeToExternalId_.find(anyEntityId);
    if (rtIt != runtimeToExternalId_.end()) return rtIt->second;
    return anyEntityId;
}

std::uint64_t EngineWorld::FindEntityByUniqueName(std::string_view uniqueName) const noexcept {
    const std::string key = NormalizeUniqueNameKey(uniqueName);
    const auto it = uniqueNameToExternalId_.find(key);
    return it != uniqueNameToExternalId_.end() ? it->second : 0u;
}

void EngineWorld::SyncRuntimeTransformsToLiveEntities() {
    if (!sceneRuntime_) return;
    for (const auto& [reid, idx] : runtimeToLiveIndex_) {
        if (!sceneRuntime_->isEntityAlive(reid) || idx >= liveEntities_.size()) continue;
        liveEntities_[idx].resolved.localTransform =
            FloatTransform3D::FromDeterministic(sceneRuntime_->getLocalTransform(reid));
        liveEntities_[idx].resolved.active = sceneRuntime_->isEntityActiveSelf(reid);
    }
}

void EngineWorld::RegisterMotionDocumentMemory(
    const std::string& virtualPath,
    std::shared_ptr<const aero::motion::MotionDocumentOwner> doc) {
    if (virtualPath.empty() || !doc || !doc->Valid()) return;
    motionDocCache_[virtualPath] = std::move(doc);
}

void EngineWorld::AttachEntityMotionInstance(std::uint64_t extId, const MotionSceneData& ms) {
    if (ms.sourcePath.empty()) return;

    std::shared_ptr<const aero::motion::MotionDocumentOwner> docOwner;
    if (const auto memIt = motionDocCache_.find(ms.sourcePath); memIt != motionDocCache_.end()) {
        docOwner = memIt->second;
    } else {
        std::filesystem::path full = ms.sourcePath;
        if (!assetRootDir_.empty() && !full.is_absolute()) {
            full = assetRootDir_ / full;
        }
        const std::string key = full.generic_string();
        if (const auto cIt = motionDocCache_.find(key); cIt != motionDocCache_.end()) {
            docOwner = cIt->second;
        } else {
            auto loaded = std::make_shared<aero::motion::MotionDocumentOwner>();
            if (aero::motion::DecodeAmobFromFile(full, *loaded, nullptr) && loaded->Valid()) {
                docOwner = loaded;
                motionDocCache_[key] = docOwner;
            }
        }
    }
    if (!docOwner || !docOwner->Valid()) return;

    const auto& view = docOwner->View();
    if (view.artboards.empty()) return;
    const auto& ab = view.artboards[0];
    std::uint32_t smIdx = ab.defaultStateMachineIdx;
    if (!ms.stateMachine.empty() && ab.stateMachinesRange.count > 0u) {
        const auto sms = view.stateMachines.subspan(ab.stateMachinesRange.offset, ab.stateMachinesRange.count);
        for (std::uint32_t i = 0u; i < sms.size(); ++i) {
            if (view.ResolveString(sms[i].name) == ms.stateMachine) {
                smIdx = ab.stateMachinesRange.offset + i;
                break;
            }
        }
    } else if (smIdx == aero::motion::kMotionInvalidIndex && ab.stateMachinesRange.count > 0u) {
        smIdx = ab.stateMachinesRange.offset;
    }

    const auto handle = motionRuntime_.CreateInstance(docOwner, 0u, smIdx);
    if (!handle.IsValid()) return;
    if (smIdx == aero::motion::kMotionInvalidIndex && ab.clipsRange.count > 0u) {
        (void)motionRuntime_.PlayClip(handle, ab.clipsRange.offset, 0.0f);
    }
    (void)motionRuntime_.SetSpeed(handle, ms.speed);
    (void)motionRuntime_.SetPaused(handle, !ms.autoPlay);
    motionInstances_[extId] = handle;
}

void EngineWorld::AttachEntityAnimator2D(std::uint64_t extId, const Animator2DData& a2d) {
    if (a2d.controllerPath.empty()) return;
    std::shared_ptr<const anim2d::Anim2DControllerAsset> asset;
    if (const auto memIt = anim2dAssetCache_.find(a2d.controllerPath); memIt != anim2dAssetCache_.end()) {
        asset = memIt->second;
    } else {
        std::filesystem::path full = a2d.controllerPath;
        if (!assetRootDir_.empty() && !full.is_absolute()) {
            full = assetRootDir_ / full;
        }
        const std::string key = full.generic_string();
        if (const auto cIt = anim2dAssetCache_.find(key); cIt != anim2dAssetCache_.end()) {
            asset = cIt->second;
        } else {
            auto loaded = std::make_shared<anim2d::Anim2DControllerAsset>();
            if (anim2d::Anim2DControllerAsset::LoadFromFile(full, *loaded, nullptr)) {
                asset = loaded;
                anim2dAssetCache_[key] = asset;
            }
        }
    }
    if (!asset) return;
    const auto h = anim2dRuntime_.CreateInstance(asset, a2d.initialState);
    if (!h.IsValid()) return;
    (void)anim2dRuntime_.SetDirectionIndex(h, a2d.directionIndex);
    (void)anim2dRuntime_.SetSpeed(h, a2d.speed);
    (void)anim2dRuntime_.SetPaused(h, !a2d.autoPlay);
    anim2dInstances_[extId] = h;
    SyncAnimator2DEntity(extId);
}

void EngineWorld::SyncAnimator2DEntity(std::uint64_t extId) {
    const auto aIt = anim2dInstances_.find(extId);
    if (aIt == anim2dInstances_.end()) return;
    const auto* pose = anim2dRuntime_.GetEvaluatedPose(aIt->second);
    if (!pose) return;
    const auto reid = LookupRuntimeEntity(extId);
    if (reid == 0) return;
    const auto liveIt = runtimeToLiveIndex_.find(reid);
    if (liveIt == runtimeToLiveIndex_.end() || liveIt->second >= liveEntities_.size()) return;
    auto& rec = liveEntities_[liveIt->second].resolved;
    if (!rec.animator2D.has_value() || !rec.animator2D->syncSpriteRenderer) return;
    if (!rec.sprite2D.has_value()) {
        rec.sprite2D = SpriteRenderer2D{};
    }
    auto& sp = *rec.sprite2D;
    if (!pose->baseColorPath.empty()) sp.texturePath = pose->baseColorPath;
    sp.normalMapPath = pose->normalMapPath;
    sp.emissiveMapPath = pose->emissiveMapPath;
    sp.sliceName = pose->sliceName;
    sp.flipX = pose->flipX;
    sp.flipY = pose->flipY;
    sp.pivot = {pose->pivotX, pose->pivotY};
    if (pose->worldWidth > 1e-4f && pose->worldHeight > 1e-4f) {
        sp.size = {pose->worldWidth, pose->worldHeight};
    }
}

void EngineWorld::SyncSocketMountedChildren(double /*deltaTime*/) {
    constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
    for (std::size_t li = 0u; li < liveEntities_.size(); ++li) {
        EntityRecord& childRec = liveEntities_[li].resolved;
        if (!childRec.socket2D.has_value() || childRec.socket2D->socketName.empty() || childRec.parentId == 0u) {
            continue;
        }
        const std::uint64_t parentExt = NormalizeEntityId(childRec.parentId);
        const auto parentReid = LookupRuntimeEntity(parentExt);
        const auto parentLiveIt = (parentReid != 0) ? runtimeToLiveIndex_.find(parentReid) : runtimeToLiveIndex_.end();

        // 1. Primary path: parent has Animator2D
        if (const auto aIt = anim2dInstances_.find(parentExt);
            aIt != anim2dInstances_.end() && anim2dRuntime_.IsAlive(aIt->second)) {
            anim2d::Anim2DEvaluatedSocket sk{};
            if (!anim2dRuntime_.FindEvaluatedSocket(aIt->second, childRec.socket2D->socketName, sk)) continue;

            childRec.localTransform.position.x = sk.localX;
            childRec.localTransform.position.y = sk.localY;
            if (childRec.socket2D->syncRotation) {
                childRec.localTransform.rotationEulerDeg.z = sk.rotationDeg;
            }
            int parentOrder = 10;
            if (parentLiveIt != runtimeToLiveIndex_.end() && parentLiveIt->second < liveEntities_.size()) {
                const EntityRecord& parentRec = liveEntities_[parentLiveIt->second].resolved;
                if (parentRec.sprite2D.has_value()) {
                    parentOrder = parentRec.sprite2D->sortingOrder;
                    if (childRec.socket2D->inheritMaskTint && childRec.sprite2D.has_value()) {
                        childRec.sprite2D->maskTint = parentRec.sprite2D->maskTint;
                    }
                }
            }
            if (childRec.sprite2D.has_value()) {
                childRec.sprite2D->sortingOrder = parentOrder + childRec.socket2D->sortingOrderOffset + sk.sortingOrderOffset;
                if (childRec.socket2D->syncFlip) {
                    childRec.sprite2D->flipX = sk.flipX;
                }
            }
            if (childRec.particleEmitter2D.has_value()) {
                childRec.particleEmitter2D->sortingOrder = parentOrder + childRec.socket2D->sortingOrderOffset + sk.sortingOrderOffset;
                if (childRec.socket2D->inheritVisibility) {
                    childRec.particleEmitter2D->emitting = sk.visible;
                }
            }
            if (childRec.socket2D->inheritVisibility) {
                childRec.active = sk.visible;
            }
            if (const auto childReid = LookupRuntimeEntity(childRec.id); childReid != 0) {
                sceneRuntime_->setLocalTransform(childReid, childRec.localTransform.ToDeterministic());
                if (childRec.socket2D->inheritVisibility) {
                    (void)sceneRuntime_->setEntityActive(childReid, childRec.active);
                }
            }
            continue;
        }

        // 2. Fallback path: parent has legacy MotionScene (.amob)
        const auto mIt = motionInstances_.find(parentExt);
        if (mIt == motionInstances_.end() || !motionRuntime_.IsAlive(mIt->second)) continue;

        float invPpu = 1.0f / 200.0f;
        int parentOrder = 10;
        if (parentLiveIt != runtimeToLiveIndex_.end() && parentLiveIt->second < liveEntities_.size()) {
            const EntityRecord& parentRec = liveEntities_[parentLiveIt->second].resolved;
            if (parentRec.motionScene.has_value()) {
                invPpu = 1.0f / std::max(1.0f, parentRec.motionScene->pixelsPerUnit);
            }
            if (parentRec.sprite2D.has_value()) {
                parentOrder = parentRec.sprite2D->sortingOrder;
            }
        }

        const aero::motion::MotionInstanceHandle h = mIt->second;
        const auto* docView = motionRuntime_.GetDocumentView(h);
        if (!docView || docView->artboards.empty()) continue;
        const std::uint32_t abIdx = motionRuntime_.GetArtboardIndex(h);
        const auto& ab = docView->artboards[abIdx < docView->artboards.size() ? abIdx : 0u];
        std::uint32_t sockLocalIdx = aero::motion::kMotionInvalidIndex;
        if (!motionRuntime_.GetNodeIndexByName(h, childRec.socket2D->socketName, sockLocalIdx)) continue;

        float sx = 0.0f, sy = 0.0f, srot = 0.0f, ssx = 1.0f, ssy = 1.0f;
        if (!motionRuntime_.GetEvaluatedWorldTransform(h, sockLocalIdx, sx, sy, srot, ssx, ssy)) continue;

        const float centerOffX = ab.width * 0.5f;
        const float centerOffY = ab.height * 0.5f;
        childRec.localTransform.position.x = (sx - centerOffX) * invPpu;
        childRec.localTransform.position.y = (centerOffY - sy) * invPpu;
        if (childRec.socket2D->syncRotation) {
            childRec.localTransform.rotationEulerDeg.z = -srot * static_cast<float>(kRadToDeg);
        }
        if (childRec.sprite2D.has_value()) {
            childRec.sprite2D->sortingOrder = parentOrder + childRec.socket2D->sortingOrderOffset;
            if (childRec.socket2D->syncFlip) {
                childRec.sprite2D->flipX = (ssx < 0.0f);
            }
        }
        if (childRec.socket2D->inheritVisibility) {
            const auto poses = motionRuntime_.GetEvaluatedNodes(h);
            if (sockLocalIdx < poses.size()) {
                childRec.active = !poses[sockLocalIdx].hidden;
            }
        }
        if (const auto childReid = LookupRuntimeEntity(childRec.id); childReid != 0) {
            sceneRuntime_->setLocalTransform(childReid, childRec.localTransform.ToDeterministic());
            if (childRec.socket2D->inheritVisibility) {
                (void)sceneRuntime_->setEntityActive(childReid, childRec.active);
            }
        }
    }
}

void EngineWorld::StepGodot2DAnimationNodes(double deltaTime) {
    if (!sceneRuntime_ || !std::isfinite(deltaTime) || deltaTime < 0.0) return;
    const float dt = static_cast<float>(deltaTime);
    ScopedActiveWorld activeScope(this, deltaTime);

    auto splitView = [](std::string_view sv, char delim) {
        std::vector<std::string_view> out;
        std::size_t p = 0u;
        while (p <= sv.size()) {
            const std::size_t d = sv.find(delim, p);
            out.push_back(d == std::string_view::npos ? sv.substr(p) : sv.substr(p, d - p));
            if (d == std::string_view::npos) break;
            p = d + 1u;
        }
        return out;
    };

    for (std::size_t i = 0u; i < liveEntities_.size(); ++i) {
        EntityRecord& treeEnt = liveEntities_[i].resolved;
        if (!treeEnt.animationTree.has_value() || !treeEnt.animationTree->active || !treeEnt.active) continue;
        const auto& at = *treeEnt.animationTree;
        auto& rt = animTreeStates_[treeEnt.id];
        if (!rt.initialized) {
            rt.currentState = at.initialState.empty() ? "Idle" : at.initialState;
            rt.stateTimeSec = 0.0f;
            rt.initialized = true;
        }
        rt.stateTimeSec += dt;

        struct TreeTrans { std::string from, to, cond; bool hasExit = false; float exitTime = 1.0f; };
        struct TreeState { std::string name, kind, clip; };
        std::vector<TreeState> states;
        std::vector<TreeTrans> transitions;
        for (std::string_view blk : splitView(at.treeSpec, ';')) {
            if (blk.rfind("state:", 0) == 0) {
                const auto tok = splitView(blk.substr(6u), '|');
                if (!tok.empty()) {
                    TreeState st{};
                    st.name = std::string(tok[0]);
                    if (tok.size() >= 2u) st.kind = std::string(tok[1]);
                    if (tok.size() >= 3u) st.clip = std::string(tok[2]);
                    states.push_back(std::move(st));
                }
            } else if (blk.rfind("trans:", 0) == 0) {
                const auto tok = splitView(blk.substr(6u), '|');
                if (tok.size() >= 2u) {
                    TreeTrans tr{};
                    tr.from = std::string(tok[0]);
                    tr.to = std::string(tok[1]);
                    if (tok.size() >= 3u) tr.cond = std::string(tok[2]);
                    if (tok.size() >= 4u) tr.hasExit = (tok[3] == "1" || tok[3] == "true");
                    if (tok.size() >= 5u) tr.exitTime = std::strtof(std::string(tok[4]).c_str(), nullptr);
                    transitions.push_back(std::move(tr));
                }
            }
        }

        const std::int64_t playerNodeId = ScriptHookGetNode(
            static_cast<std::int64_t>(treeEnt.id),
            at.animPlayerPath.empty() ? std::string("../AnimationPlayer") : at.animPlayerPath);
        EntityRecord* playerEnt = (playerNodeId > 0) ? FindLiveEntityMutable(playerNodeId) : nullptr;
        float clipDur = 1.0f;
        if (playerEnt && playerEnt->animationPlayer.has_value()) {
            const auto clips = playerEnt->animationPlayer->ParseClips();
            for (const auto& c : clips) {
                if (c.name == playerEnt->animationPlayer->assignedAnimation) {
                    clipDur = std::max(0.01f, c.durationSec);
                    break;
                }
            }
        }

        auto evalCond = [&](std::string_view condSv) -> bool {
            if (condSv.empty()) return true;
            for (std::string_view part : splitView(condSv, '&')) {
                while (!part.empty() && part.front() == ' ') part.remove_prefix(1);
                while (!part.empty() && part.back() == ' ') part.remove_suffix(1);
                if (part.empty()) continue;
                const char* ops[] = {">=", "<=", "!=", "==", ">", "<"};
                bool matchedOp = false;
                for (const char* op : ops) {
                    const std::size_t opPos = part.find(op);
                    if (opPos == std::string_view::npos) continue;
                    matchedOp = true;
                    std::string pName(part.substr(0u, opPos));
                    while (!pName.empty() && pName.back() == ' ') pName.pop_back();
                    std::string rhs(part.substr(opPos + std::strlen(op)));
                    while (!rhs.empty() && rhs.front() == ' ') rhs.erase(rhs.begin());
                    const float lhs = rt.floatParams.count(pName) ? rt.floatParams[pName] : 0.0f;
                    const float rval = (rhs == "true") ? 1.0f : ((rhs == "false") ? 0.0f : std::strtof(rhs.c_str(), nullptr));
                    bool ok = false;
                    if (std::strcmp(op, ">=") == 0) ok = lhs >= rval;
                    else if (std::strcmp(op, "<=") == 0) ok = lhs <= rval;
                    else if (std::strcmp(op, "!=") == 0) ok = std::fabs(lhs - rval) > 1e-4f;
                    else if (std::strcmp(op, "==") == 0) ok = std::fabs(lhs - rval) <= 1e-4f;
                    else if (std::strcmp(op, ">") == 0) ok = lhs > rval;
                    else if (std::strcmp(op, "<") == 0) ok = lhs < rval;
                    if (!ok) return false;
                    break;
                }
                if (!matchedOp) {
                    std::string pName(part);
                    const bool trig = rt.triggers.count(pName) > 0u;
                    const bool bval = rt.boolParams.count(pName) && rt.boolParams[pName];
                    if (!trig && !bval) return false;
                }
            }
            return true;
        };

        for (const auto& tr : transitions) {
            if (tr.from != rt.currentState && tr.from != "*" && tr.from != "AnyState") continue;
            if (tr.to == rt.currentState) continue;
            if (tr.hasExit && (rt.stateTimeSec / clipDur) < tr.exitTime) continue;
            if (evalCond(tr.cond)) {
                if (!tr.cond.empty()) rt.triggers.erase(tr.cond);
                rt.currentState = tr.to;
                rt.stateTimeSec = 0.0f;
                break;
            }
        }
        rt.triggers.clear();

        if (playerEnt && playerEnt->animationPlayer.has_value()) {
            std::string targetClip = rt.currentState;
            for (const auto& st : states) {
                if (st.name == rt.currentState && !st.clip.empty()) {
                    targetClip = st.clip;
                    break;
                }
            }
            if (!targetClip.empty() && playerEnt->animationPlayer->assignedAnimation != targetClip) {
                (void)ScriptHookAnimPlayerPlay(playerNodeId, targetClip, playerEnt->animationPlayer->speedScale);
            }
        }
    }

    for (std::size_t i = 0u; i < liveEntities_.size(); ++i) {
        EntityRecord& apEnt = liveEntities_[i].resolved;
        if (!apEnt.animationPlayer.has_value() || !apEnt.active) continue;
        auto& ap = *apEnt.animationPlayer;
        auto& apRt = animPlayerStates_[apEnt.id];
        if (!apRt.initialized) {
            apRt.initialized = true;
            if (ap.assignedAnimation.empty() && !ap.autoplay.empty()) {
                ap.assignedAnimation = ap.autoplay;
                ap.playing = true;
            }
        }
        if (!ap.playing || ap.assignedAnimation.empty()) continue;

        const auto clips = ap.ParseClips();
        const AnimationPlayerClip* activeClip = nullptr;
        for (const auto& c : clips) {
            if (c.name == ap.assignedAnimation) { activeClip = &c; break; }
        }
        if (!activeClip) continue;

        const float dur = std::max(0.01f, activeClip->durationSec);
        const float prevT = (apRt.lastClipName == activeClip->name && apRt.prevTimeSec >= 0.0f) ? apRt.prevTimeSec : -1e-4f;
        ap.currentTimeSec += dt * std::max(0.0f, ap.speedScale);
        if (ap.currentTimeSec >= dur) {
            if (activeClip->loopMode == 1) {
                ap.currentTimeSec = std::fmod(ap.currentTimeSec, dur);
            } else {
                ap.currentTimeSec = dur;
                ap.playing = false;
            }
        }
        const float curT = ap.currentTimeSec;
        apRt.prevTimeSec = curT;
        apRt.lastClipName = activeClip->name;

        const std::int64_t rootNodeId = ScriptHookGetNode(
            static_cast<std::int64_t>(apEnt.id),
            ap.rootNodePath.empty() ? std::string("..") : ap.rootNodePath);

        for (const auto& trk : activeClip->tracks) {
            if (trk.keys.empty()) continue;
            if (trk.nodePath == "@method") {
                for (const auto& k : trk.keys) {
                    const bool crossed = (curT >= prevT)
                        ? (k.timeSec > prevT && k.timeSec <= curT)
                        : (k.timeSec > prevT || k.timeSec <= curT);
                    if (crossed && rootNodeId > 0) {
                        if (const auto reid = LookupRuntimeEntity(static_cast<std::uint64_t>(rootNodeId)); reid != 0) {
                            (void)sceneRuntime_->dispatch(realscript::game::ScriptEvent{
                                reid, trk.propPath, {realscript::runtime::Value{k.value}}});
                        }
                    }
                }
                continue;
            }
            if (trk.nodePath == "@audio") {
                for (const auto& k : trk.keys) {
                    const bool crossed = (curT >= prevT)
                        ? (k.timeSec > prevT && k.timeSec <= curT)
                        : (k.timeSec > prevT || k.timeSec <= curT);
                    if (crossed) {
                        const double vol = k.value.empty() ? 1.0 : std::clamp(std::strtod(k.value.c_str(), nullptr), 0.0, 2.0);
                        (void)ScriptHookPlayAudio(trk.propPath, vol, false);
                    }
                }
                continue;
            }

            const AnimationPlayerTrackKey* bestKey = nullptr;
            for (const auto& k : trk.keys) {
                if (k.timeSec <= curT + 1e-5f && (!bestKey || k.timeSec >= bestKey->timeSec)) {
                    bestKey = &k;
                }
            }
            if (!bestKey) continue;

            const std::int64_t targetId = ScriptHookGetNode(rootNodeId > 0 ? rootNodeId : static_cast<std::int64_t>(apEnt.id), trk.nodePath);
            EntityRecord* targetRec = (targetId > 0) ? FindLiveEntityMutable(targetId) : nullptr;
            if (!targetRec) continue;

            const std::string& p = trk.propPath;
            const std::string& v = bestKey->value;
            if (p == "visible" || p == "active") {
                (void)ScriptHookSetEntityActive(targetId, v == "true" || v == "1");
            } else if (p == "disabled") {
                (void)ScriptHookSetCollisionDisabled2D(targetId, v == "true" || v == "1");
            } else if (p == "animation") {
                (void)ScriptHookAnimSpritePlay(targetId, v);
            } else if (p == "frame") {
                (void)ScriptHookAnimSpriteSetFrame(targetId, std::atoi(v.c_str()));
            } else if (p == "flip_h" && targetRec->animatedSprite2D.has_value()) {
                targetRec->animatedSprite2D->flipH = (v == "true" || v == "1");
            } else if (p == "slice" && targetRec->sprite2D.has_value()) {
                targetRec->sprite2D->sliceName = v;
            } else if (p == "position") {
                const auto coords = splitView(v, ',');
                if (coords.size() >= 2u) {
                    const double px = std::strtod(std::string(coords[0]).c_str(), nullptr);
                    const double py = std::strtod(std::string(coords[1]).c_str(), nullptr);
                    const double pz = coords.size() >= 3u ? std::strtod(std::string(coords[2]).c_str(), nullptr) : targetRec->localTransform.position.z;
                    (void)ScriptHookSetEntityPosition(targetId, px, py, pz);
                }
            } else if (p == "rotation_z") {
                (void)ScriptHookSetEntityRotationZ(targetId, std::strtod(v.c_str(), nullptr));
            } else if (p == "scale") {
                const auto coords = splitView(v, ',');
                if (coords.size() >= 2u) {
                    const double sx = std::strtod(std::string(coords[0]).c_str(), nullptr);
                    const double sy = std::strtod(std::string(coords[1]).c_str(), nullptr);
                    const double sz = coords.size() >= 3u ? std::strtod(std::string(coords[2]).c_str(), nullptr) : targetRec->localTransform.scale.z;
                    (void)ScriptHookSetEntityScale(targetId, sx, sy, sz);
                }
            }
        }
    }

    for (std::size_t i = 0u; i < liveEntities_.size(); ++i) {
        EntityRecord& spEnt = liveEntities_[i].resolved;
        if (!spEnt.animatedSprite2D.has_value() || !spEnt.active) continue;
        auto& as = *spEnt.animatedSprite2D;
        if (!as.playing || as.speedScale <= 0.0f) continue;

        const auto seqs = as.ParseSequences();
        const AnimatedSprite2DSequence* seq = nullptr;
        for (const auto& s : seqs) {
            if (s.name == as.animation) { seq = &s; break; }
        }
        if (!seq && !seqs.empty()) seq = &seqs[0];
        if (!seq || seq->frames.size() <= 1u) continue;

        auto& rt = animSpriteStates_[spEnt.id];
        if (rt.lastAnimation != seq->name) {
            rt.lastAnimation = seq->name;
            rt.frameTimerSec = 0.0f;
            rt.pingPongDir = 1;
            as.frame = std::clamp(as.frame, 0, static_cast<int>(seq->frames.size()) - 1);
        }

        rt.frameTimerSec += dt * as.speedScale;
        const int curIdx = std::clamp(as.frame, 0, static_cast<int>(seq->frames.size()) - 1);
        const float frameDur = (1.0f / std::max(0.1f, seq->fps)) * std::max(0.05f, seq->frames[static_cast<std::size_t>(curIdx)].durationScale);
        if (rt.frameTimerSec >= frameDur) {
            rt.frameTimerSec -= frameDur;
            if (seq->loopMode == 2) {
                int nextIdx = curIdx + rt.pingPongDir;
                if (nextIdx >= static_cast<int>(seq->frames.size())) {
                    rt.pingPongDir = -1;
                    nextIdx = std::max(0, static_cast<int>(seq->frames.size()) - 2);
                } else if (nextIdx < 0) {
                    rt.pingPongDir = 1;
                    nextIdx = std::min(1, static_cast<int>(seq->frames.size()) - 1);
                }
                as.frame = nextIdx;
            } else if (seq->loopMode == 1) {
                as.frame = (curIdx + 1) % static_cast<int>(seq->frames.size());
            } else {
                if (curIdx + 1 < static_cast<int>(seq->frames.size())) {
                    as.frame = curIdx + 1;
                } else {
                    as.playing = false;
                }
            }
        }
    }
}

void EngineWorld::StepMotionAndDispatchHitboxes(double deltaTime) {
    motionRuntime_.FlushDeferredDestroys();
    anim2dRuntime_.FlushDeferredDestroys();

    // Expire finished burst particles
    for (auto bIt = particleBursts2D_.begin(); bIt != particleBursts2D_.end();) {
        const auto reid = LookupRuntimeEntity(bIt->first);
        float maxLife = 1.5f;
        if (reid != 0) {
            const auto liveIt = runtimeToLiveIndex_.find(reid);
            if (liveIt != runtimeToLiveIndex_.end() && liveIt->second < liveEntities_.size() &&
                liveEntities_[liveIt->second].resolved.particleEmitter2D.has_value()) {
                maxLife = std::max(0.05f, liveEntities_[liveIt->second].resolved.particleEmitter2D->lifetime);
            }
        }
        const float now = static_cast<float>(elapsedTime_);
        auto& vec = bIt->second;
        vec.erase(
            std::remove_if(vec.begin(), vec.end(), [now, maxLife](float t) { return (now - t) > maxLife; }),
            vec.end());
        if (vec.empty()) bIt = particleBursts2D_.erase(bIt);
        else ++bIt;
    }

    if (!sceneRuntime_) return;

    struct EngineWorldMotionSink final : public aero::motion::IMotionPropertySink {
        explicit EngineWorldMotionSink(EngineWorld* w) noexcept : world(w) {}
        EngineWorld* world = nullptr;
        void ApplySample(
            aero::motion::MotionInstanceHandle instance,
            const aero::motion::MotionPropertySample& sample) override {
            if (!world) return;
            const auto* doc = world->motionRuntime_.GetDocumentView(instance);
            if (!doc) return;
            const std::uint32_t abIdx = world->motionRuntime_.GetArtboardIndex(instance);
            if (abIdx >= doc->artboards.size()) return;
            const auto& ab = doc->artboards[abIdx];
            const auto abNodes = doc->nodes.subspan(ab.nodesRange.offset, ab.nodesRange.count);
            std::uint32_t localIdx = sample.targetNodeIdx;
            if (localIdx >= abNodes.size() && sample.targetNodeIdx >= ab.nodesRange.offset) {
                localIdx = sample.targetNodeIdx - ab.nodesRange.offset;
            }
            if (localIdx >= abNodes.size()) return;
            const std::string_view nodeName = doc->ResolveString(abNodes[localIdx].name);
            const std::size_t slashPos = nodeName.find('/');
            if (slashPos == std::string_view::npos) return;

            std::uint64_t ownerExtId = 0u;
            for (const auto& [eid, h] : world->motionInstances_) {
                if (h == instance) {
                    ownerExtId = eid;
                    break;
                }
            }
            if (ownerExtId == 0u) return;

            std::uint64_t targetExtId = ownerExtId;
            std::string_view propPath = nodeName;
            const std::string_view head = nodeName.substr(0, slashPos);
            if (head.rfind("@entity:", 0) == 0) {
                const std::string_view idStr = head.substr(8);
                std::uint64_t parsedId = 0u;
                for (char ch : idStr) {
                    if (ch >= '0' && ch <= '9') parsedId = parsedId * 10u + static_cast<std::uint64_t>(ch - '0');
                }
                if (parsedId != 0u) targetExtId = parsedId;
                propPath = nodeName.substr(slashPos + 1u);
            } else if (const std::uint64_t namedId = world->FindEntityByUniqueName(head); namedId != 0u) {
                targetExtId = namedId;
                propPath = nodeName.substr(slashPos + 1u);
            }
            (void)world->SetLiveEntityProperty(
                targetExtId,
                propPath,
                ScenePropertyValue(static_cast<double>(sample.scalarValue)));
        }
    };

    if (std::isfinite(deltaTime) && deltaTime > 0.0) {
        EngineWorldMotionSink sink(this);
        (void)motionRuntime_.StepDeterministic(static_cast<float>(deltaTime), &sink);
        (void)anim2dRuntime_.StepDeterministic(static_cast<float>(deltaTime));
    }

    for (const auto& [extId, _] : anim2dInstances_) {
        SyncAnimator2DEntity(extId);
    }

    SyncSocketMountedChildren(deltaTime);

    // Dispatch events from legacy MotionScene (.amob) instances
    const std::size_t evCount = motionRuntime_.EventCount();
    const auto* evData = motionRuntime_.EventsData();
    if (evCount > 0u && evData != nullptr) {
        for (std::size_t ei = 0u; ei < evCount; ++ei) {
            const auto& ev = evData[ei];
            std::uint64_t srcExt = 0u;
            for (const auto& [eid, h] : motionInstances_) {
                if (h == ev.source) {
                    srcExt = eid;
                    break;
                }
            }
            if (srcExt == 0u) continue;
            const std::string_view evName = motionRuntime_.ResolveEventString(ev.source, ev.name);
            if (!evName.empty()) {
                (void)EmitSceneSignal(srcExt, std::string(evName));
                if (const auto reid = LookupRuntimeEntity(srcExt); reid != 0) {
                    (void)sceneRuntime_->dispatch(realscript::game::ScriptEvent{
                        reid, "OnMotionEvent", {realscript::runtime::Value{std::string(evName)}}});
                }
            }
        }
        motionRuntime_.ClearEvents();
    }

    // Dispatch events from Animator2D (.anim2d) -> Entity script OnAnimEvent + child SocketMount triggers
    if (anim2dRuntime_.EventCount() > 0u && anim2dRuntime_.EventsData() != nullptr) {
        const std::size_t ev2Count = anim2dRuntime_.EventCount();
        const auto* ev2Data = anim2dRuntime_.EventsData();
        for (std::size_t ei = 0u; ei < ev2Count; ++ei) {
            const auto& ev = ev2Data[ei];
            std::uint64_t srcExt = 0u;
            for (const auto& [eid, h] : anim2dInstances_) {
                if (h == ev.source) {
                    srcExt = eid;
                    break;
                }
            }
            if (srcExt == 0u || ev.name.empty()) continue;
            (void)EmitSceneSignal(srcExt, ev.name);
            if (const auto reid = LookupRuntimeEntity(srcExt); reid != 0) {
                (void)sceneRuntime_->dispatch(realscript::game::ScriptEvent{
                    reid,
                    "OnAnimEvent",
                    {
                        realscript::runtime::Value{ev.name},
                        realscript::runtime::Value{static_cast<std::int64_t>(ev.intArg)},
                        realscript::runtime::Value{static_cast<double>(ev.floatArg)},
                        realscript::runtime::Value{ev.stringArg},
                    }});
            }
            // Auto-trigger mounted child ParticleEmitter2D / Animator2D listening to this event name
            for (std::size_t li = 0u; li < liveEntities_.size(); ++li) {
                const auto& childRec = liveEntities_[li].resolved;
                if (!childRec.socket2D.has_value() || childRec.parentId == 0u) continue;
                if (NormalizeEntityId(childRec.parentId) != srcExt) continue;
                if (childRec.socket2D->triggerEvent != ev.name) continue;
                if (childRec.particleEmitter2D.has_value()) {
                    const int n = std::max(1, childRec.particleEmitter2D->burstCount > 0 ? childRec.particleEmitter2D->burstCount : 6);
                    (void)ScriptHookParticleEmitBurst(static_cast<std::int64_t>(childRec.id), n);
                }
                if (const auto childAnimIt = anim2dInstances_.find(childRec.id);
                    childAnimIt != anim2dInstances_.end()) {
                    (void)anim2dRuntime_.FireTrigger(childAnimIt->second, ev.name);
                }
            }
        }
        anim2dRuntime_.ClearEvents();
    }

    // Dispatch Anim2D Script Actions (PlaySound / SetVelocity / SpawnFX / CallMethod)
    if (anim2dRuntime_.ScriptActionCount() > 0u && anim2dRuntime_.ScriptActionsData() != nullptr) {
        const std::size_t saCount = anim2dRuntime_.ScriptActionCount();
        const auto* saData = anim2dRuntime_.ScriptActionsData();
        for (std::size_t si = 0u; si < saCount; ++si) {
            const auto& fsa = saData[si];
            std::uint64_t srcExt = 0u;
            for (const auto& [eid, h] : anim2dInstances_) {
                if (h == fsa.source) {
                    srcExt = eid;
                    break;
                }
            }
            if (srcExt == 0u) continue;
            const auto& act = fsa.action;
            if (act.kind == anim2d::Anim2DScriptActionKind::PlaySound) {
                if (!act.target.empty()) {
                    const double vol = (act.argX > 0.0f) ? static_cast<double>(std::clamp(act.argX, 0.0f, 1.0f)) : 1.0;
                    (void)ScriptHookPlayAudio(act.target, vol, false);
                }
            } else if (act.kind == anim2d::Anim2DScriptActionKind::SetVelocity) {
                (void)ScriptHookSetVelocity2D(static_cast<std::int64_t>(srcExt), static_cast<double>(act.argX), static_cast<double>(act.argY));
            } else if (act.kind == anim2d::Anim2DScriptActionKind::SpawnFX) {
                if (!act.target.empty()) {
                    (void)EmitSceneSignal(srcExt, act.target);
                }
            } else if (act.kind == anim2d::Anim2DScriptActionKind::CallMethod) {
                if (const auto reid = LookupRuntimeEntity(srcExt); reid != 0) {
                    const std::string method = !act.target.empty() ? act.target : act.name;
                    if (!method.empty()) {
                        (void)sceneRuntime_->dispatch(realscript::game::ScriptEvent{
                            reid,
                            method,
                            {realscript::runtime::Value{act.argStr}}});
                    }
                }
            }
        }
        anim2dRuntime_.ClearScriptActions();
    }

    // Bone-driven Hitbox / Hurtbox / Physics2D narrow-phase evaluation
    struct EntityMotionColliders {
        std::uint64_t extId = 0u;
        std::vector<aero::motion::MotionWorldCollider> colliders;
    };
    std::vector<EntityMotionColliders> activeSets;
    activeSets.reserve(motionInstances_.size());

    for (const auto& [extId, handle] : motionInstances_) {
        if (!motionRuntime_.IsAlive(handle)) continue;
        const auto reid = LookupRuntimeEntity(extId);
        if (reid == 0 || !sceneRuntime_->isActiveInHierarchy(reid)) continue;
        const auto liveIt = runtimeToLiveIndex_.find(reid);
        if (liveIt == runtimeToLiveIndex_.end() || liveIt->second >= liveEntities_.size()) continue;
        const auto& msOpt = liveEntities_[liveIt->second].resolved.motionScene;
        if (!msOpt.has_value() || !msOpt->syncHitboxesToPhysics) continue;

        const auto wtr = sceneRuntime_->getWorldTransform(reid);
        const float wx = static_cast<float>(FixedToDouble(wtr.position.x));
        const float wy = static_cast<float>(FixedToDouble(wtr.position.y));
        const float invPpu = 1.0f / std::max(1.0f, msOpt->pixelsPerUnit);

        const auto* docView = motionRuntime_.GetDocumentView(handle);
        float centerOffX = 0.0f, centerOffY = 0.0f;
        if (docView && !docView->artboards.empty()) {
            centerOffX = docView->artboards[0].width * 0.5f;
            centerOffY = docView->artboards[0].height * 0.5f;
        }

        EntityMotionColliders set{};
        set.extId = extId;
        motionRuntime_.CollectWorldColliders(
            handle,
            invPpu, 0.0f, 0.0f, -invPpu,
            wx - centerOffX * invPpu,
            wy + centerOffY * invPpu,
            set.colliders);
        if (!set.colliders.empty()) {
            activeSets.push_back(std::move(set));
        }
    }

    // Also evaluate colliders from Animator2D instances
    for (const auto& [extId, handle2d] : anim2dInstances_) {
        if (!anim2dRuntime_.IsAlive(handle2d)) continue;
        const auto reid = LookupRuntimeEntity(extId);
        if (reid == 0 || !sceneRuntime_->isActiveInHierarchy(reid)) continue;
        const auto liveIt = runtimeToLiveIndex_.find(reid);
        if (liveIt == runtimeToLiveIndex_.end() || liveIt->second >= liveEntities_.size()) continue;
        const auto& a2Opt = liveEntities_[liveIt->second].resolved.animator2D;
        if (!a2Opt.has_value() || !a2Opt->syncHitboxesToPhysics) continue;

        const auto wtr = sceneRuntime_->getWorldTransform(reid);
        const float wx = static_cast<float>(FixedToDouble(wtr.position.x));
        const float wy = static_cast<float>(FixedToDouble(wtr.position.y));
        const float sx = static_cast<float>(FixedToDouble(wtr.scale.x));
        const float sy = static_cast<float>(FixedToDouble(wtr.scale.y));
        const auto euler = FloatTransform3D::FromDeterministic(wtr).rotationEulerDeg;
        const float rotRad = static_cast<float>(euler.z * (3.14159265358979323846 / 180.0));

        std::vector<anim2d::Anim2DWorldCollider> cols2d;
        anim2dRuntime_.CollectWorldColliders(handle2d, wx, wy, rotRad, sx, sy, cols2d);
        if (!cols2d.empty()) {
            EntityMotionColliders set{};
            set.extId = extId;
            set.colliders.reserve(cols2d.size());
            for (const auto& c2 : cols2d) {
                aero::motion::MotionWorldCollider wc{};
                wc.shape = (c2.shape == anim2d::Anim2DColliderShape::Aabb)
                    ? aero::motion::MotionColliderShape::Aabb
                    : (c2.shape == anim2d::Anim2DColliderShape::Circle
                        ? aero::motion::MotionColliderShape::Circle
                        : aero::motion::MotionColliderShape::Obb);
                wc.role = static_cast<std::uint8_t>(c2.role);
                wc.layerMask = c2.layerMask;
                wc.centerX = c2.centerX;
                wc.centerY = c2.centerY;
                wc.axisXX = std::cos(c2.rotationRad);
                wc.axisXY = std::sin(c2.rotationRad);
                wc.axisYX = -wc.axisXY;
                wc.axisYY = wc.axisXX;
                wc.halfW = c2.halfW;
                wc.halfH = c2.halfH;
                const float extX = std::fabs(wc.axisXX) * c2.halfW + std::fabs(wc.axisYX) * c2.halfH;
                const float extY = std::fabs(wc.axisXY) * c2.halfW + std::fabs(wc.axisYY) * c2.halfH;
                wc.aabbMinX = wc.centerX - extX;
                wc.aabbMinY = wc.centerY - extY;
                wc.aabbMaxX = wc.centerX + extX;
                wc.aabbMaxY = wc.centerY + extY;
                set.colliders.push_back(wc);
            }
            activeSets.push_back(std::move(set));
        }
    }

    for (std::size_t i = 0u; i < liveEntities_.size(); ++i) {
        const EntityRecord& e = liveEntities_[i].resolved;
        if (!e.collision2D.has_value() || e.collision2D->disabled) continue;
        if (e.collision2D->role != 1 && e.collision2D->role != 2) continue;
        const auto reid = LookupRuntimeEntity(e.id);
        if (reid == 0 || !sceneRuntime_->isActiveInHierarchy(reid)) continue;
        const auto wtr = sceneRuntime_->getWorldTransform(reid);
        const float wx = static_cast<float>(FixedToDouble(wtr.position.x));
        const float wy = static_cast<float>(FixedToDouble(wtr.position.y));
        const float sx = static_cast<float>(FixedToDouble(wtr.scale.x));
        const float sy = static_cast<float>(FixedToDouble(wtr.scale.y));
        const auto euler = FloatTransform3D::FromDeterministic(wtr).rotationEulerDeg;
        const float rotRad = static_cast<float>(euler.z * (3.14159265358979323846 / 180.0));
        const float cs = std::cos(rotRad), sn = std::sin(rotRad);
        const float lx = e.collision2D->offset.x * sx;
        const float ly = e.collision2D->offset.y * sy;
        aero::motion::MotionWorldCollider wc{};
        wc.shape = (e.collision2D->shapeKind == 1)
            ? aero::motion::MotionColliderShape::Circle
            : aero::motion::MotionColliderShape::Obb;
        wc.role = (e.collision2D->role == 1) ? 0u : 1u;
        wc.layerMask = static_cast<std::uint16_t>(e.collision2D->layerMask);
        wc.centerX = wx + (lx * cs - ly * sn);
        wc.centerY = wy + (lx * sn + ly * cs);
        wc.axisXX = cs;
        wc.axisXY = sn;
        wc.axisYX = -sn;
        wc.axisYY = cs;
        wc.halfW = std::max(0.01f, (e.collision2D->shapeKind == 1 ? e.collision2D->radius : e.collision2D->halfExtents.x) * std::fabs(sx));
        wc.halfH = std::max(0.01f, (e.collision2D->shapeKind == 1 ? e.collision2D->radius : e.collision2D->halfExtents.y) * std::fabs(sy));
        const float extX = std::fabs(wc.axisXX) * wc.halfW + std::fabs(wc.axisYX) * wc.halfH;
        const float extY = std::fabs(wc.axisXY) * wc.halfW + std::fabs(wc.axisYY) * wc.halfH;
        wc.aabbMinX = wc.centerX - extX;
        wc.aabbMinY = wc.centerY - extY;
        wc.aabbMaxX = wc.centerX + extX;
        wc.aabbMaxY = wc.centerY + extY;
        EntityMotionColliders set{};
        set.extId = (e.parentId != 0u) ? NormalizeEntityId(e.parentId) : e.id;
        set.colliders.push_back(wc);
        activeSets.push_back(std::move(set));
    }

    std::set<std::pair<std::uint64_t, std::uint64_t>> currHits;
    for (std::size_t ia = 0u; ia < activeSets.size(); ++ia) {
        const auto& setA = activeSets[ia];
        for (const auto& colA : setA.colliders) {
            if (colA.role != 0u) continue; // Role 0 = Hitbox

            // Hitbox vs other MotionActor Hurtbox (Role 1)
            for (std::size_t ib = 0u; ib < activeSets.size(); ++ib) {
                if (ia == ib) continue;
                const auto& setB = activeSets[ib];
                for (const auto& colB : setB.colliders) {
                    if (colB.role != 1u || ((colA.layerMask & colB.layerMask) == 0u)) continue;
                    float cx = 0.0f, cy = 0.0f, pen = 0.0f;
                    if (aero::motion::UnifiedMotionRuntime::TestColliderOverlap(colA, colB, cx, cy, pen)) {
                        currHits.insert({setA.extId, setB.extId});
                    }
                }
            }

            // Hitbox vs PhysicsWorld 2D Colliders
            const double cx = 0.5 * (static_cast<double>(colA.aabbMinX) + static_cast<double>(colA.aabbMaxX));
            const double cy = 0.5 * (static_cast<double>(colA.aabbMinY) + static_cast<double>(colA.aabbMaxY));
            const double hx = std::max(0.01, 0.5 * (static_cast<double>(colA.aabbMaxX) - static_cast<double>(colA.aabbMinX)));
            const double hy = std::max(0.01, 0.5 * (static_cast<double>(colA.aabbMaxY) - static_cast<double>(colA.aabbMinY)));
            const std::vector<std::uint64_t> overlapped =
                physicsWorld_.OverlapBox2D(PhysicsVec2{cx, cy}, PhysicsVec2{hx, hy}, colA.layerMask, sceneRuntime_.get());
            for (const std::uint64_t rawHitId : overlapped) {
                const std::uint64_t targetExt = NormalizeEntityId(rawHitId);
                if (targetExt != setA.extId && targetExt != 0u) {
                    currHits.insert({setA.extId, targetExt});
                }
            }
        }
    }

    for (const auto& hitPair : currHits) {
        if (prevMotionHitboxOverlaps_.find(hitPair) == prevMotionHitboxOverlaps_.end()) {
            if (const auto reidA = LookupRuntimeEntity(hitPair.first); reidA != 0) {
                const auto otherLong = realscript::runtime::Value{
                    realscript::runtime::LongValue{static_cast<std::int64_t>(hitPair.second)}};
                if (sceneRuntime_->dispatch(realscript::game::ScriptEvent{reidA, "OnHitboxEnter", {otherLong}}) == 0u) {
                    (void)sceneRuntime_->dispatch(realscript::game::ScriptEvent{
                        reidA, "OnHitboxEnter", {realscript::runtime::Value{static_cast<std::int64_t>(hitPair.second)}}});
                }
            }
            if (const auto reidB = LookupRuntimeEntity(hitPair.second); reidB != 0) {
                const auto srcLong = realscript::runtime::Value{
                    realscript::runtime::LongValue{static_cast<std::int64_t>(hitPair.first)}};
                if (sceneRuntime_->dispatch(realscript::game::ScriptEvent{reidB, "OnHurtboxHit", {srcLong}}) == 0u) {
                    (void)sceneRuntime_->dispatch(realscript::game::ScriptEvent{
                        reidB, "OnHurtboxHit", {realscript::runtime::Value{static_cast<std::int64_t>(hitPair.first)}}});
                }
            }
        }
    }
    prevMotionHitboxOverlaps_ = std::move(currHits);
}

void EngineWorld::RebuildTilemapColliderStrips() {
    RebuildDerivedTilemapLayers();
    auto isEntityActiveHierarchy = [this](const FlattenedEntity& targetFe) -> bool {
        if (!targetFe.resolved.active) return false;
        std::uint64_t pid = targetFe.resolved.parentId;
        int guard = 0;
        while (pid != 0u && guard++ < 128) {
            const EntityRecord* pe = nullptr;
            for (const auto& cand : liveEntities_) {
                if (cand.resolved.id == pid) {
                    pe = &cand.resolved;
                    break;
                }
            }
            if (!pe) break;
            if (!pe->active) return false;
            pid = pe->parentId;
        }
        return true;
    };
    auto resolveAncestorGrid = [this](const FlattenedEntity& targetFe) -> const TilemapGrid* {
        std::uint64_t pid = targetFe.resolved.parentId;
        int guard = 0;
        while (pid != 0u && guard++ < 128) {
            const EntityRecord* pe = nullptr;
            for (const auto& cand : liveEntities_) {
                if (cand.resolved.id == pid) {
                    pe = &cand.resolved;
                    break;
                }
            }
            if (!pe) break;
            if (pe->tilemapGrid.has_value()) return &(*pe->tilemapGrid);
            pid = pe->parentId;
        }
        return nullptr;
    };

    auto resolveTsMeta = [&](const std::string& relPath, TextureImportMetadata& outMeta) -> const TextureImportMetadata* {
        if (relPath.empty()) return nullptr;
        std::filesystem::path full(relPath);
        if (!full.is_absolute() && !assetRootDir_.empty()) {
            full = assetRootDir_ / full;
        }
        if (TextureLoader::LoadImportMetadataForTexture(full, outMeta) && outMeta.valid) {
            return &outMeta;
        }
        return nullptr;
    };

    for (const auto& fe : liveEntities_) {
        const auto& e = fe.resolved;
        const std::uint64_t extId = fe.documentEntityId != 0 ? fe.documentEntityId : e.id;
        if (!e.tilemap2D.has_value() && !e.tilemapLayer.has_value()) continue;
        const bool hierActive = isEntityActiveHierarchy(fe);
        FloatTransform3D worldTr = e.localTransform;
        if (sceneRuntime_) {
            if (const auto reid = LookupRuntimeEntity(extId); reid != 0) {
                worldTr = FloatTransform3D::FromDeterministic(sceneRuntime_->getWorldTransform(reid));
            }
        }
        std::vector<TileColliderStrip2D> strips;
        if (e.tilemap2D.has_value() && hierActive && e.tilemap2D->collisionEnabled) {
            TextureImportMetadata tmpMeta{};
            e.tilemap2D->BakeMergedColliderStrips(extId, worldTr, strips, resolveTsMeta(e.tilemap2D->tilesetPath, tmpMeta));
        }
        if (e.tilemapLayer.has_value() && hierActive && e.tilemapLayer->collisionEnabled) {
            const TilemapGrid* pg = resolveAncestorGrid(fe);
            const int ew = e.tilemapLayer->width > 0 ? e.tilemapLayer->width : (pg ? pg->width : 8);
            const int eh = e.tilemapLayer->height > 0 ? e.tilemapLayer->height : (pg ? pg->height : 4);
            const float ets = e.tilemapLayer->tileSize > 0.0f ? e.tilemapLayer->tileSize : (pg ? pg->tileSize : 1.0f);
            const std::string& effTsAsset = !e.tilemapLayer->tileSetPath.empty()
                ? e.tilemapLayer->tileSetPath
                : (pg ? pg->tileSetPath : std::string{});
            const std::string& effTs = !e.tilemapLayer->tilesetPath.empty()
                ? e.tilemapLayer->tilesetPath
                : (pg ? pg->tilesetPath : std::string{});
            const TileSetAsset* tsAsset = !effTsAsset.empty()
                ? GetOrLoadRuntimeTileSet(effTsAsset)
                : ((effTs.size() > 9u && effTs.compare(effTs.size() - 9u, 9u, ".atileset") == 0)
                    ? GetOrLoadRuntimeTileSet(effTs)
                    : nullptr);
            TextureImportMetadata tmpMeta{};
            std::vector<TileColliderStrip2D> lStrips;
            e.tilemapLayer->BakeMergedColliderStrips(
                extId, ew, eh, ets, worldTr, lStrips,
                tsAsset ? nullptr : resolveTsMeta(effTs, tmpMeta), tsAsset, pg);
            strips.insert(strips.end(), lStrips.begin(), lStrips.end());
        }
        if (strips.empty()) {
            physicsWorld_.RemoveTilemapStrips2D(extId);
        } else {
            physicsWorld_.SetTilemapStrips2D(extId, strips);
        }
    }
}

void EngineWorld::AddCameraTrauma(float amount) noexcept {
    if (std::isfinite(amount) && amount > 0.0f) {
        cameraTrauma_ = std::clamp(cameraTrauma_ + amount, 0.0f, 1.0f);
    }
}

void EngineWorld::StepSpringArmCameras3D(double deltaTime) {
    if (!sceneRuntime_) return;
    for (auto& fe : liveEntities_) {
        EntityRecord& e = fe.resolved;
        if (!e.active || !e.camera.has_value()) continue;
        const CameraComponent& camC = *e.camera;
        if (camC.projection != CameraProjectionKind::Perspective3D || camC.followTargetId == 0u) continue;

        const std::uint64_t camExtId = fe.documentEntityId != 0u ? fe.documentEntityId : e.id;
        if (pendingDestroyedExternalIds_.count(camExtId) > 0u) continue;
        const auto camReid = LookupRuntimeEntity(camExtId);
        if (camReid == 0 || !sceneRuntime_->isEntityAlive(camReid)) continue;

        const std::uint64_t targetExtId = NormalizeEntityId(camC.followTargetId);
        if (targetExtId == 0u || pendingDestroyedExternalIds_.count(targetExtId) > 0u) continue;
        const auto targetReid = LookupRuntimeEntity(targetExtId);
        if (targetReid == 0 || !sceneRuntime_->isEntityAlive(targetReid)) continue;

        const FloatTransform3D targetTr = FloatTransform3D::FromDeterministic(sceneRuntime_->getWorldTransform(targetReid));
        auto camDetTr = sceneRuntime_->getLocalTransform(camReid);
        const FloatTransform3D camFt = FloatTransform3D::FromDeterministic(camDetTr);

        FloatTransform3D rotOnly{};
        rotOnly.rotationEulerDeg = camFt.rotationEulerDeg;
        const FloatMat4 rotMat = rotOnly.ToMatrix();
        const Float4 fwd4 = rotMat.TransformVec4(0.0f, 0.0f, -1.0f, 0.0f);
        const float fwdLen = std::sqrt(fwd4.x * fwd4.x + fwd4.y * fwd4.y + fwd4.z * fwd4.z);
        const FloatVec3 fwd = (fwdLen > 1e-6f)
            ? FloatVec3{fwd4.x / fwdLen, fwd4.y / fwdLen, fwd4.z / fwdLen}
            : FloatVec3{0.0f, 0.0f, -1.0f};

        FloatTransform3D yawOnly{};
        yawOnly.rotationEulerDeg = {0.0f, camFt.rotationEulerDeg.y, 0.0f};
        const Float4 off4 = yawOnly.ToMatrix().TransformVec4(
            camC.socketOffset.x, camC.socketOffset.y, camC.socketOffset.z, 0.0f);
        const FloatVec3 pivot{
            targetTr.position.x + off4.x,
            targetTr.position.y + off4.y,
            targetTr.position.z + off4.z};

        float effArm = std::max(0.0f, camC.armLength);
        bool wallClipped = false;
        if (camC.springCollision && effArm > 0.05f) {
            const auto rawHits = physicsWorld_.RaycastAll3D(
                PhysicsVec3{pivot.x, pivot.y, pivot.z},
                PhysicsVec3{-fwd.x, -fwd.y, -fwd.z},
                static_cast<double>(effArm),
                0xFFFFFFFFu,
                sceneRuntime_.get());
            for (const auto& h : rawHits) {
                const std::uint64_t hExt = NormalizeEntityId(h.entity);
                if (hExt == 0u || hExt == targetExtId || hExt == camExtId) continue;
                if (const auto* b3 = physicsWorld_.FindBody3D(hExt); b3 && b3->isTrigger) continue;
                if (const auto hReid = LookupRuntimeEntity(hExt); hReid != 0) {
                    if (const auto c3 = sceneRuntime_->getEntityCollider3D(hReid); c3 && c3->isTrigger) continue;
                    const auto pReid = sceneRuntime_->getParent(hReid);
                    if (pReid != 0 && ExternalIdForRuntime(pReid) == targetExtId) continue;
                }
                effArm = std::clamp(static_cast<float>(h.distance) - 0.18f, 0.10f, effArm);
                wallClipped = true;
                break;
            }
        }

        const FloatVec3 idealPos{
            pivot.x - fwd.x * effArm,
            pivot.y - fwd.y * effArm,
            pivot.z - fwd.z * effArm};

        FloatVec3 nextPos = idealPos;
        if (camC.positionSmoothingSpeed > 0.0f && std::isfinite(deltaTime) && deltaTime > 0.0) {
            const float alpha = std::clamp(
                1.0f - std::exp(-camC.positionSmoothingSpeed * static_cast<float>(deltaTime)),
                0.01f,
                1.0f);
            nextPos = {
                camFt.position.x + (idealPos.x - camFt.position.x) * alpha,
                camFt.position.y + (idealPos.y - camFt.position.y) * alpha,
                camFt.position.z + (idealPos.z - camFt.position.z) * alpha};
            if (wallClipped) {
                const float dx = nextPos.x - pivot.x;
                const float dy = nextPos.y - pivot.y;
                const float dz = nextPos.z - pivot.z;
                const float curDist = std::sqrt(dx * dx + dy * dy + dz * dz);
                if (curDist > effArm + 1e-3f) {
                    nextPos = idealPos;
                }
            }
        }

        camDetTr.position = realscript::game::Vec3{
            DoubleToFixed(nextPos.x),
            DoubleToFixed(nextPos.y),
            DoubleToFixed(nextPos.z)};
        sceneRuntime_->setLocalTransform(camReid, camDetTr);
        e.localTransform.position = nextPos;
    }
}

bool EngineWorld::ResolveActivePlayCamera(float aspect, ViewportCamera& ioCamera) const noexcept {
    const EntityRecord* chosenEnt = nullptr;
    std::uint64_t chosenExtId = 0u;
    for (const auto& fe : liveEntities_) {
        const auto& e = fe.resolved;
        if (!e.active || !e.camera.has_value()) continue;
        const std::uint64_t extId = fe.documentEntityId != 0 ? fe.documentEntityId : e.id;
        if (pendingDestroyedExternalIds_.count(extId) > 0u) continue;
        if (!chosenEnt || (e.camera->isPrimary && !chosenEnt->camera->isPrimary)) {
            chosenEnt = &e;
            chosenExtId = extId;
        }
    }
    if (!chosenEnt || !chosenEnt->camera.has_value()) {
        return false;
    }

    const auto& camC = *chosenEnt->camera;
    FloatTransform3D wtr = chosenEnt->localTransform;
    if (sceneRuntime_) {
        if (const auto reid = LookupRuntimeEntity(chosenExtId); reid != 0 && sceneRuntime_->isEntityAlive(reid)) {
            wtr = FloatTransform3D::FromDeterministic(sceneRuntime_->getWorldTransform(reid));
        }
    }

    FloatVec3 desiredPos = wtr.position;
    if (camC.projection == CameraProjectionKind::Orthographic2D) {
        if (!camSmoothInitialized_) {
            smoothedCamPos_ = desiredPos;
            camSmoothInitialized_ = true;
        } else {
            if (camC.deadzoneHalfExtents.x > 0.0f) {
                const float dx = desiredPos.x - smoothedCamPos_.x;
                if (std::fabs(dx) <= camC.deadzoneHalfExtents.x) desiredPos.x = smoothedCamPos_.x;
                else desiredPos.x -= (dx > 0.0f ? camC.deadzoneHalfExtents.x : -camC.deadzoneHalfExtents.x);
            }
            if (camC.deadzoneHalfExtents.y > 0.0f) {
                const float dy = desiredPos.y - smoothedCamPos_.y;
                if (std::fabs(dy) <= camC.deadzoneHalfExtents.y) desiredPos.y = smoothedCamPos_.y;
                else desiredPos.y -= (dy > 0.0f ? camC.deadzoneHalfExtents.y : -camC.deadzoneHalfExtents.y);
            }
            if (camC.positionSmoothingSpeed > 0.0f) {
                const float alpha = std::clamp(static_cast<float>(lastDeltaTime_) * camC.positionSmoothingSpeed, 0.01f, 1.0f);
                smoothedCamPos_.x += (desiredPos.x - smoothedCamPos_.x) * alpha;
                smoothedCamPos_.y += (desiredPos.y - smoothedCamPos_.y) * alpha;
                smoothedCamPos_.z = desiredPos.z;
            } else {
                smoothedCamPos_ = desiredPos;
            }
        }
        desiredPos = smoothedCamPos_;

        if (camC.useWorldLimits) {
            const float halfH = std::max(0.2f, camC.orthoHalfHeight);
            const float halfW = halfH * std::max(0.2f, aspect);
            if (camC.limitMax.x - camC.limitMin.x > halfW * 2.0f) {
                desiredPos.x = std::clamp(desiredPos.x, camC.limitMin.x + halfW, camC.limitMax.x - halfW);
            }
            if (camC.limitMax.y - camC.limitMin.y > halfH * 2.0f) {
                desiredPos.y = std::clamp(desiredPos.y, camC.limitMin.y + halfH, camC.limitMax.y - halfH);
            }
        }
    }

    const float totalTrauma = std::clamp(cameraTrauma_ + camC.trauma, 0.0f, 1.0f);
    if (totalTrauma > 1e-4f) {
        const float shake = totalTrauma * totalTrauma;
        const float t = static_cast<float>(elapsedTime_) * 37.0f;
        desiredPos.x += std::sin(t * 1.3f) * 0.35f * shake;
        desiredPos.y += std::cos(t * 1.7f) * 0.35f * shake;
    }

    ioCamera.projection = camC.projection;
    ioCamera.fovDegrees = camC.fovDegrees;
    ioCamera.orthoHalfHeight = camC.orthoHalfHeight;
    ioCamera.nearPlane = camC.nearPlane;
    ioCamera.farPlane = camC.farPlane;
    ioCamera.position = desiredPos;
    if (camC.projection == CameraProjectionKind::Orthographic2D) {
        ioCamera.target = {desiredPos.x, desiredPos.y, 0.0f};
    } else if (camC.followTargetId != 0u && sceneRuntime_) {
        const std::uint64_t targetExtId = NormalizeEntityId(camC.followTargetId);
        const auto targetReid = LookupRuntimeEntity(targetExtId);
        if (targetReid != 0 && sceneRuntime_->isEntityAlive(targetReid)) {
            const FloatTransform3D targetTr = FloatTransform3D::FromDeterministic(sceneRuntime_->getWorldTransform(targetReid));
            FloatTransform3D yawOnly{};
            yawOnly.rotationEulerDeg = {0.0f, wtr.rotationEulerDeg.y, 0.0f};
            const Float4 off4 = yawOnly.ToMatrix().TransformVec4(
                camC.socketOffset.x, camC.socketOffset.y, camC.socketOffset.z, 0.0f);
            ioCamera.target = {
                targetTr.position.x + off4.x,
                targetTr.position.y + off4.y,
                targetTr.position.z + off4.z};
        } else {
            const FloatMat4 rotMat = wtr.ToMatrix();
            const Float4 fwd = rotMat.TransformVec4(0.0f, 0.0f, -1.0f, 0.0f);
            ioCamera.target = {desiredPos.x + fwd.x * 5.0f, desiredPos.y + fwd.y * 5.0f, desiredPos.z + fwd.z * 5.0f};
        }
    } else {
        const FloatMat4 rotMat = wtr.ToMatrix();
        const Float4 fwd = rotMat.TransformVec4(0.0f, 0.0f, -1.0f, 0.0f);
        ioCamera.target = {desiredPos.x + fwd.x * 5.0f, desiredPos.y + fwd.y * 5.0f, desiredPos.z + fwd.z * 5.0f};
    }
    return true;
}

bool EngineWorld::SetLiveEntityProperty(
    std::uint64_t documentEntityId,
    std::string_view propPath,
    const ScenePropertyValue& value) {
    if (propPath.substr(0, 10) == "Transform/") {
        return SetLiveTransformProperty(documentEntityId, propPath.substr(10), value);
    }
    if (!sceneRuntime_) return false;
    const auto reid = LookupRuntimeEntity(documentEntityId);
    if (reid == 0) return false;
    const auto liveIt = runtimeToLiveIndex_.find(reid);
    if (liveIt == runtimeToLiveIndex_.end() || liveIt->second >= liveEntities_.size()) return false;

    EntityRecord& liveRec = liveEntities_[liveIt->second].resolved;
    const std::size_t slash = propPath.find('/');
    if (slash != std::string_view::npos) {
        const std::string compName(propPath.substr(0, slash));
        const std::string memberName(propPath.substr(slash + 1u));
        if (SetLiveScriptProperty(documentEntityId, compName, memberName, value)) {
            (void)SceneDocument::SetEntityProperty(liveRec, propPath, value);
            return true;
        }
    }
    const bool ok = SceneDocument::SetEntityProperty(liveRec, propPath, value);
    if (ok && propPath == "Entity/Active") {
        if (const auto* b = std::get_if<bool>(&value.data)) {
            (void)sceneRuntime_->setEntityActive(reid, *b);
        }
        RebuildTilemapColliderStrips();
    } else if (ok && (propPath.rfind("TilemapLayer/", 0) == 0 || propPath.rfind("TilemapGrid/", 0) == 0 || propPath.rfind("Tilemap2D/", 0) == 0)) {
        RebuildTilemapColliderStrips();
    }
    return ok;
}

SceneDocument EngineWorld::ExportLiveSceneDocument(std::string_view sceneName) const {
    SceneDocument doc;
    doc.SetSceneName(std::string(sceneName));
    std::unordered_set<std::uint64_t> emittedIds;
    for (const auto& fe : liveEntities_) {
        if (fe.prefabSubEntityId != 0u) {
            continue;
        }
        const std::uint64_t extId = fe.documentEntityId != 0u ? fe.documentEntityId : fe.resolved.id;
        if (extId == 0u || pendingDestroyedExternalIds_.count(extId) > 0u || emittedIds.count(extId) > 0u) {
            continue;
        }
        const auto reid = LookupRuntimeEntity(extId);
        if (sceneRuntime_ && reid != 0 && !sceneRuntime_->isEntityAlive(reid)) {
            continue;
        }
        emittedIds.insert(extId);

        EntityRecord rec = fe.resolved;
        rec.id = extId;
        if (sceneRuntime_ && reid != 0) {
            rec.localTransform = FloatTransform3D::FromDeterministic(sceneRuntime_->getLocalTransform(reid));
            rec.active = sceneRuntime_->isEntityActiveSelf(reid);
            const auto parentReid = sceneRuntime_->getParent(reid);
            rec.parentId = parentReid != 0 ? ExternalIdForRuntime(parentReid) : 0u;
        }
        for (auto& sc : rec.scripts) {
            for (auto& [propName, propVal] : sc.properties) {
                ScenePropertyValue liveVal{};
                if (ReadLiveScriptProperty(extId, sc.canonicalTypeName, propName, liveVal) &&
                    !std::holds_alternative<std::monostate>(liveVal.data)) {
                    propVal = std::move(liveVal);
                }
            }
        }
        auto& outEnt = doc.CreateEntity(rec.name, rec.parentId, rec.id);
        outEnt = std::move(rec);
    }
    return doc;
}

bool EngineWorld::MoveAndSlide3D(std::uint64_t entityId, PhysicsVec3 velocity, double dt) {
    if (!sceneRuntime_ || entityId == 0u || !std::isfinite(dt) || dt <= 0.0) {
        return false;
    }
    const auto reid = LookupRuntimeEntity(entityId);
    if (reid == 0) return false;
    const std::uint64_t selfExtId = ExternalIdForRuntime(reid);
    if (selfExtId == 0u) return false;

    auto tr = sceneRuntime_->getLocalTransform(reid);
    const PhysicsVec3 curPos{
        FixedToDouble(tr.position.x),
        FixedToDouble(tr.position.y),
        FixedToDouble(tr.position.z)};

    auto& charState = characterStates3D_[selfExtId];
    if (auto* selfBody = physicsWorld_.FindBody3D(selfExtId)) {
        selfBody->position = curPos;
    } else {
        RigidBodySpec3D kin{};
        kin.bodyType = RigidBodyType::Kinematic;
        kin.position = curPos;
        kin.halfExtents = {
            charState.settings.radius,
            0.5 * charState.settings.height,
            charState.settings.radius};
        if (const auto colOpt = sceneRuntime_->getEntityCollider3D(reid); colOpt.has_value()) {
            kin.halfExtents = {
                FixedToDouble(colOpt->halfExtents.x),
                FixedToDouble(colOpt->halfExtents.y),
                FixedToDouble(colOpt->halfExtents.z)};
            kin.layer = colOpt->collisionLayer;
            kin.mask = colOpt->collisionMask;
        }
        kin.freezeRotation = true;
        kin.active = true;
        physicsWorld_.SetBody3D(selfExtId, kin);
    }

    const CharacterSlideResult3D res = physicsWorld_.MoveAndSlide3D(
        selfExtId,
        velocity,
        dt,
        charState.isOnFloor,
        charState.settings);

    if (res.isOnFloor) {
        charState.coyoteTimer = charState.coyoteTimeSec;
        charState.isOnFloor = true;
        charState.floorNormal = {res.floorNormalX, res.floorNormalY, res.floorNormalZ};
    } else {
        charState.coyoteTimer = std::max(0.0, charState.coyoteTimer - dt);
        charState.isOnFloor = (velocity.y <= 0.0 && charState.coyoteTimer > 0.0);
        if (!charState.isOnFloor) {
            charState.floorNormal = {0.0, 1.0, 0.0};
        }
    }
    charState.isOnWall = res.isOnWall;
    charState.isOnCeiling = res.isOnCeiling;
    charState.steppedUp = res.steppedUp;
    charState.wallNormal = {res.wallNormalX, res.wallNormalY, res.wallNormalZ};

    tr.position.x = DoubleToFixed(res.posX);
    tr.position.y = DoubleToFixed(res.posY);
    tr.position.z = DoubleToFixed(res.posZ);
    sceneRuntime_->setLocalTransform(reid, tr);
    (void)physicsWorld_.SetBody3DPosition(selfExtId, PhysicsVec3{res.posX, res.posY, res.posZ});
    if (const auto* b3 = physicsWorld_.FindBody3D(selfExtId); b3 && b3->bodyType == RigidBodyType::Kinematic) {
        (void)physicsWorld_.SetBody3DVelocity(selfExtId, PhysicsVec3{0.0, 0.0, 0.0});
    }
    return charState.isOnFloor;
}

bool EngineWorld::IsCharacterOnFloor3D(std::uint64_t entityId) const noexcept {
    const std::uint64_t extId = NormalizeEntityId(entityId);
    const auto it = characterStates3D_.find(extId);
    return it != characterStates3D_.end() && it->second.isOnFloor;
}

bool EngineWorld::IsCharacterOnWall3D(std::uint64_t entityId) const noexcept {
    const std::uint64_t extId = NormalizeEntityId(entityId);
    const auto it = characterStates3D_.find(extId);
    return it != characterStates3D_.end() && it->second.isOnWall;
}

bool EngineWorld::DidCharacterStepUp3D(std::uint64_t entityId) const noexcept {
    const std::uint64_t extId = NormalizeEntityId(entityId);
    const auto it = characterStates3D_.find(extId);
    return it != characterStates3D_.end() && it->second.steppedUp;
}

PhysicsVec3 EngineWorld::GetCharacterFloorNormal3D(std::uint64_t entityId) const noexcept {
    const std::uint64_t extId = NormalizeEntityId(entityId);
    const auto it = characterStates3D_.find(extId);
    return it != characterStates3D_.end() ? it->second.floorNormal : PhysicsVec3{0.0, 1.0, 0.0};
}

std::size_t EngineWorld::BakeNavMesh3D(const NavMeshBakeSettings& settings) {
    SyncRuntimeTransformsToLiveEntities();
    const SceneDocument liveDoc = ExportLiveSceneDocument("NavBakeSnapshot");
    if (!navMesh3D_.BakeFromScene(liveDoc, settings, assetRootDir_)) {
        return 0u;
    }
    return navMesh3D_.WalkableCellCount();
}

bool EngineWorld::FindNavPath3D(
    const FloatVec3& start,
    const FloatVec3& goal,
    std::vector<FloatVec3>& outWaypoints) {
    if (navMesh3D_.Empty()) {
        (void)BakeNavMesh3D();
    }
    return navMesh3D_.FindPath(start, goal, outWaypoints);
}

bool EngineWorld::SetNavAgentTarget3D(std::uint64_t entityId, const FloatVec3& targetPos) {
    const std::uint64_t extId = NormalizeEntityId(entityId);
    if (extId == 0u) return false;
    auto& agent = navAgentStates3D_[extId];
    agent.targetPosition = targetPos;
    agent.enabled = true;
    agent.lastPathedGoal = {1e9f, 1e9f, 1e9f};
    return true;
}

void EngineWorld::StepNavAgents3D(double deltaTime) {
    if (navAgentStates3D_.empty() || !sceneRuntime_ || !std::isfinite(deltaTime) || deltaTime <= 0.0) {
        return;
    }
    if (navMesh3D_.Empty()) {
        (void)BakeNavMesh3D();
    }
    if (navMesh3D_.Empty()) return;

    const float dt = static_cast<float>(deltaTime);
    struct ActiveAgentPos {
        std::uint64_t extId = 0u;
        FloatVec3 pos{};
        float radius = 0.5f;
    };
    std::vector<ActiveAgentPos> crowd;
    crowd.reserve(navAgentStates3D_.size());
    for (const auto& [extId, ag] : navAgentStates3D_) {
        if (!ag.enabled) continue;
        const auto reid = LookupRuntimeEntity(extId);
        if (reid == 0 || !sceneRuntime_->isEntityAlive(reid)) continue;
        const auto tr = sceneRuntime_->getLocalTransform(reid);
        crowd.push_back(ActiveAgentPos{
            extId,
            FloatVec3{
                static_cast<float>(FixedToDouble(tr.position.x)),
                static_cast<float>(FixedToDouble(tr.position.y)),
                static_cast<float>(FixedToDouble(tr.position.z))},
            ag.avoidanceRadius});
    }

    for (auto& [extId, ag] : navAgentStates3D_) {
        if (!ag.enabled) continue;
        const auto reid = LookupRuntimeEntity(extId);
        if (reid == 0 || !sceneRuntime_->isEntityAlive(reid)) continue;
        auto tr = sceneRuntime_->getLocalTransform(reid);
        const FloatVec3 curPos{
            static_cast<float>(FixedToDouble(tr.position.x)),
            static_cast<float>(FixedToDouble(tr.position.y)),
            static_cast<float>(FixedToDouble(tr.position.z))};

        const float goalDeltaSq =
            (ag.targetPosition.x - ag.lastPathedGoal.x) * (ag.targetPosition.x - ag.lastPathedGoal.x) +
            (ag.targetPosition.y - ag.lastPathedGoal.y) * (ag.targetPosition.y - ag.lastPathedGoal.y) +
            (ag.targetPosition.z - ag.lastPathedGoal.z) * (ag.targetPosition.z - ag.lastPathedGoal.z);
        if (ag.autoRepath && (ag.waypoints.empty() || goalDeltaSq > 0.04f)) {
            ag.lastPathedGoal = ag.targetPosition;
            ag.waypointIndex = 0u;
            if (navMesh3D_.FindPath(curPos, ag.targetPosition, ag.waypoints) && ag.waypoints.size() > 1u) {
                ag.waypointIndex = 1u;
            }
        }
        if (ag.waypoints.empty()) continue;

        while (ag.waypointIndex + 1u < ag.waypoints.size()) {
            const FloatVec3& wp = ag.waypoints[ag.waypointIndex];
            const float dx = wp.x - curPos.x;
            const float dz = wp.z - curPos.z;
            if ((dx * dx + dz * dz) <= std::max(0.04f, ag.stoppingDistance * ag.stoppingDistance)) {
                ++ag.waypointIndex;
            } else {
                break;
            }
        }

        const FloatVec3& goalWp = ag.waypoints[std::min(ag.waypointIndex, ag.waypoints.size() - 1u)];
        const float toX = goalWp.x - curPos.x;
        const float toZ = goalWp.z - curPos.z;
        const float horizDist = std::sqrt(toX * toX + toZ * toZ);
        FloatVec3 desiredVel{0.0f, 0.0f, 0.0f};
        if (horizDist > ag.stoppingDistance) {
            const float speedScale = std::min(1.0f, horizDist / std::max(ag.stoppingDistance * 2.0f, 0.25f));
            desiredVel.x = (toX / horizDist) * ag.moveSpeed * speedScale;
            desiredVel.z = (toZ / horizDist) * ag.moveSpeed * speedScale;
        }

        // Reciprocal RVO-lite neighbor separation
        for (const auto& other : crowd) {
            if (other.extId == extId) continue;
            const float sx = curPos.x - other.pos.x;
            const float sz = curPos.z - other.pos.z;
            const float minDist = ag.avoidanceRadius + other.radius;
            const float d2 = sx * sx + sz * sz;
            if (d2 > 1e-6f && d2 < minDist * minDist) {
                const float d = std::sqrt(d2);
                const float push = ((minDist - d) / minDist) * ag.moveSpeed * 0.85f;
                desiredVel.x += (sx / d) * push;
                desiredVel.z += (sz / d) * push;
            }
        }

        const float maxDeltaV = ag.acceleration * dt;
        const float dvx = std::clamp(desiredVel.x - ag.velocity.x, -maxDeltaV, maxDeltaV);
        const float dvz = std::clamp(desiredVel.z - ag.velocity.z, -maxDeltaV, maxDeltaV);
        ag.velocity.x += dvx;
        ag.velocity.z += dvz;

        if (characterStates3D_.find(extId) != characterStates3D_.end()) {
            const double gravY = IsCharacterOnFloor3D(extId) ? -0.5 : physicsWorld_.Gravity3D().y * 0.5;
            (void)MoveAndSlide3D(extId, PhysicsVec3{ag.velocity.x, gravY, ag.velocity.z}, deltaTime);
        } else {
            tr.position.x = DoubleToFixed(static_cast<double>(curPos.x + ag.velocity.x * dt));
            tr.position.z = DoubleToFixed(static_cast<double>(curPos.z + ag.velocity.z * dt));
            const float targetY = goalWp.y;
            tr.position.y = DoubleToFixed(static_cast<double>(curPos.y + (targetY - curPos.y) * std::min(1.0f, dt * 10.0f)));
            sceneRuntime_->setLocalTransform(reid, tr);
        }
    }
}

const GltfSceneAsset* EngineWorld::GetOrLoadRuntimeGltf(const std::string& relPath) {
    if (relPath.empty()) return nullptr;
    const std::filesystem::path fullPath = assetRootDir_.empty()
        ? std::filesystem::path(relPath)
        : (assetRootDir_ / relPath);
    const std::string key = fullPath.generic_string();
    auto it = gltfRuntimeCache_.find(key);
    if (it != gltfRuntimeCache_.end()) {
        return &it->second;
    }
    GltfSceneAsset loaded{};
    if (!GltfLoader::LoadFromFile(fullPath, loaded, nullptr)) {
        return nullptr;
    }
    auto [insIt, _] = gltfRuntimeCache_.emplace(key, std::move(loaded));
    return &insIt->second;
}

bool EngineWorld::PlayAnimation3D(std::uint64_t entityId, std::string_view clipName, bool loop) {
    const std::uint64_t extId = NormalizeEntityId(entityId);
    if (extId == 0u) return false;
    auto& st = animatorStates3D_[extId];
    st.clipName = std::string(clipName);
    st.currentTimeSec = 0.0f;
    st.loop = loop;
    st.playing = true;
    st.prevClipName.clear();
    st.blendElapsed = 0.0f;
    st.blendDuration = 0.0f;
    if (st.meshPath.empty()) {
        for (const auto& fe : liveEntities_) {
            const std::uint64_t fid = fe.documentEntityId != 0u ? fe.documentEntityId : fe.resolved.id;
            if (fid == extId && fe.resolved.mesh3D.has_value()) {
                st.meshPath = fe.resolved.mesh3D->meshPath;
                break;
            }
        }
    }
    StepAnimators3D(0.0);
    return true;
}

bool EngineWorld::CrossFadeAnimation3D(
    std::uint64_t entityId,
    std::string_view clipName,
    float fadeDurationSec,
    bool loop) {
    const std::uint64_t extId = NormalizeEntityId(entityId);
    if (extId == 0u) return false;
    auto& st = animatorStates3D_[extId];
    if (st.meshPath.empty()) {
        for (const auto& fe : liveEntities_) {
            const std::uint64_t fid = fe.documentEntityId != 0u ? fe.documentEntityId : fe.resolved.id;
            if (fid == extId && fe.resolved.mesh3D.has_value()) {
                st.meshPath = fe.resolved.mesh3D->meshPath;
                break;
            }
        }
    }
    st.prevClipName = st.clipName;
    st.prevTimeSec = st.currentTimeSec;
    st.prevLoop = st.loop;
    st.clipName = std::string(clipName);
    st.currentTimeSec = 0.0f;
    st.loop = loop;
    st.playing = true;
    st.blendElapsed = 0.0f;
    st.blendDuration = std::max(0.0f, fadeDurationSec);
    StepAnimators3D(0.0);
    return true;
}

bool EngineWorld::GetBoneWorldPosition3D(
    std::uint64_t entityId,
    std::string_view boneName,
    FloatVec3& outWorldPos) {
    const std::uint64_t extId = NormalizeEntityId(entityId);
    const auto it = animatorStates3D_.find(extId);
    if (it == animatorStates3D_.end() || boneName.empty()) return false;
    const auto reid = LookupRuntimeEntity(extId);
    if (!sceneRuntime_ || reid == 0) return false;

    const GltfSceneAsset* asset = GetOrLoadRuntimeGltf(it->second.meshPath);
    if (!asset) return false;
    const int boneIdx = asset->FindNodeIndexByName(boneName);
    if (boneIdx < 0) return false;

    std::vector<GltfNodeData> poseB;
    const int clipB = asset->FindAnimationClipIndex(it->second.clipName);
    asset->EvaluateAnimationPose(clipB, it->second.currentTimeSec, it->second.loop, poseB);
    std::vector<GltfNodeData> finalPose;
    const std::vector<GltfNodeData>* usePose = &poseB;
    if (it->second.blendDuration > 1e-4f && it->second.blendElapsed < it->second.blendDuration && !it->second.prevClipName.empty()) {
        std::vector<GltfNodeData> poseA;
        const int clipA = asset->FindAnimationClipIndex(it->second.prevClipName);
        asset->EvaluateAnimationPose(clipA, it->second.prevTimeSec, it->second.prevLoop, poseA);
        const float alpha = std::clamp(it->second.blendElapsed / it->second.blendDuration, 0.0f, 1.0f);
        GltfSceneAsset::BlendAnimationPoses(poseA, poseB, alpha, finalPose);
        usePose = &finalPose;
    }

    const FloatTransform3D entTr = FloatTransform3D::FromDeterministic(sceneRuntime_->getWorldTransform(reid));
    const FloatMat4 boneWorld = entTr.ToMatrix().Multiply(
        GltfSceneAsset::ComputePoseNodeWorldMatrix(*usePose, static_cast<std::size_t>(boneIdx)));
    outWorldPos = {boneWorld.m[3], boneWorld.m[7], boneWorld.m[11]};
    return true;
}

void EngineWorld::StepAnimators3D(double deltaTime) {
    if (animatorStates3D_.empty()) {
        animator3DOverrides_.clear();
        return;
    }
    const float dt = (std::isfinite(deltaTime) && deltaTime > 0.0) ? static_cast<float>(deltaTime) : 0.0f;
    for (auto& [extId, st] : animatorStates3D_) {
        if (st.playing && dt > 0.0f) {
            st.currentTimeSec += dt * st.speed;
            if (st.blendDuration > 1e-4f && st.blendElapsed < st.blendDuration) {
                st.prevTimeSec += dt * st.speed;
                st.blendElapsed = std::min(st.blendDuration, st.blendElapsed + dt);
            }
        }
        Animator3DRenderOverride ov{};
        ov.clipName = st.clipName;
        ov.currentTimeSec = st.currentTimeSec;
        ov.loop = st.loop;
        ov.prevClipName = st.prevClipName;
        ov.prevTimeSec = st.prevTimeSec;
        ov.prevLoop = st.prevLoop;
        ov.blendAlpha = (st.blendDuration > 1e-4f)
            ? std::clamp(st.blendElapsed / st.blendDuration, 0.0f, 1.0f)
            : 1.0f;
        animator3DOverrides_[extId] = std::move(ov);

        if (!st.attachBoneName.empty() && st.attachChildEntityId != 0u && sceneRuntime_) {
            FloatVec3 sockWorld{};
            if (GetBoneWorldPosition3D(extId, st.attachBoneName, sockWorld)) {
                const auto childReid = LookupRuntimeEntity(st.attachChildEntityId);
                if (childReid != 0 && sceneRuntime_->isEntityAlive(childReid)) {
                    auto ctr = sceneRuntime_->getLocalTransform(childReid);
                    if (sceneRuntime_->getParent(childReid) == 0) {
                        ctr.position.x = DoubleToFixed(sockWorld.x);
                        ctr.position.y = DoubleToFixed(sockWorld.y);
                        ctr.position.z = DoubleToFixed(sockWorld.z);
                        sceneRuntime_->setLocalTransform(childReid, ctr);
                    }
                }
            }
        }
    }
}

EntityRecord* EngineWorld::FindLiveEntityMutable(std::int64_t entityId) noexcept {
    if (entityId <= 0) return nullptr;
    const auto uid = static_cast<std::uint64_t>(entityId);
    const auto reid = LookupRuntimeEntity(uid);
    if (reid != 0) {
        if (const auto it = runtimeToLiveIndex_.find(reid);
            it != runtimeToLiveIndex_.end() && it->second < liveEntities_.size()) {
            return &liveEntities_[it->second].resolved;
        }
    }
    for (auto& fe : liveEntities_) {
        const std::uint64_t extId = fe.documentEntityId != 0u ? fe.documentEntityId : fe.resolved.id;
        if (extId == uid || fe.resolved.id == uid) {
            return &fe.resolved;
        }
    }
    return nullptr;
}

std::string EngineWorld::ResolveRuntimeAssetPath(const std::string& relOrAbs) const {
    if (relOrAbs.empty() || assetRootDir_.empty()) {
        return relOrAbs;
    }
    std::error_code ec;
    const std::filesystem::path p = std::filesystem::u8path(relOrAbs);
    if (p.is_absolute()) {
        return relOrAbs;
    }
    const std::filesystem::path candidate = assetRootDir_ / p;
    if (std::filesystem::exists(candidate, ec)) {
        return candidate.generic_string();
    }
    return relOrAbs;
}

void EngineWorld::AttachEntitySequencerInstance(std::uint64_t extId, const SequencerPlayerData& sp) {
    if (extId == 0u || sp.clipPath.empty()) return;
    const std::string resolvedPath = ResolveRuntimeAssetPath(sp.clipPath);
    std::ifstream in(std::filesystem::u8path(resolvedPath), std::ios::binary);
    if (!in.is_open()) return;
    std::ostringstream ss;
    ss << in.rdbuf();
    const std::string clipText = ss.str();
    if (clipText.empty()) return;

    auto clip = std::make_unique<SequencerClip>();
    if (!clip->ParseFromText(clipText, nullptr)) return;
    clip->SetLooping(sp.loop);
    for (auto& ft : clip->floatTracks) {
        if (ft.targetEntityId == 0u) ft.targetEntityId = extId;
    }
    for (auto& st : clip->spriteTracks) {
        if (st.targetEntityId == 0u) st.targetEntityId = extId;
    }
    for (auto& ht : clip->hitboxTracks) {
        if (ht.targetEntityId == 0u) ht.targetEntityId = extId;
    }
    for (auto& ev : clip->eventKeys) {
        if (ev.targetEntityId == 0u) ev.targetEntityId = extId;
    }

    auto player = std::make_unique<SequencerPlayer>();
    player->SetClip(clip.get());
    if (sp.playOnStart) {
        player->Play();
    }
    ActiveSequencerRuntime rt{};
    rt.clip = std::move(clip);
    rt.player = std::move(player);
    rt.speed = std::isfinite(sp.speed) ? sp.speed : 1.0f;
    sequencerStates_[extId] = std::move(rt);
}

void EngineWorld::StepSequencers(double deltaTime) {
    if (sequencerStates_.empty() || !std::isfinite(deltaTime) || deltaTime <= 0.0) return;
    for (auto& [extId, rt] : sequencerStates_) {
        (void)extId;
        if (!rt.player || !rt.clip || !rt.player->IsPlaying()) continue;
        const double scaledDt = deltaTime * static_cast<double>(std::max(0.0f, rt.speed));
        if (scaledDt > 0.0) {
            (void)rt.player->Advance(scaledDt, nullptr, this, nullptr);
        }
    }
}

bool EngineWorld::SetHudText(const std::string& elementName, const std::string& text) {
    if (elementName.empty()) return false;
    auto& elem = hudElements_[elementName];
    if (!elem.hasText || elem.text != text) {
        elem.text = text;
        elem.hasText = true;
        ++hudStateRevision_;
    } else if (hudStateRevision_ == 0u) {
        ++hudStateRevision_;
    }
    return true;
}

std::string EngineWorld::GetHudText(const std::string& elementName) const {
    if (elementName.empty()) return {};
    const auto it = hudElements_.find(elementName);
    return it != hudElements_.end() ? it->second.text : std::string{};
}

bool EngineWorld::SetHudVisible(const std::string& elementName, bool visible) {
    if (elementName.empty()) return false;
    auto& elem = hudElements_[elementName];
    if (!elem.hasVisible || elem.visible != visible) {
        elem.visible = visible;
        elem.hasVisible = true;
        ++hudStateRevision_;
    } else if (hudStateRevision_ == 0u) {
        ++hudStateRevision_;
    }
    return true;
}

bool EngineWorld::IsHudVisible(const std::string& elementName) const noexcept {
    if (elementName.empty()) return false;
    const auto it = hudElements_.find(elementName);
    return it != hudElements_.end() ? it->second.visible : true;
}

bool EngineWorld::SetHudState(const std::string& stateName) {
    if (stateName.empty()) return false;
    if (hudVisualState_ != stateName || hudStateRevision_ == 0u) {
        hudVisualState_ = stateName;
        ++hudStateRevision_;
    }
    return true;
}

bool EngineWorld::SetHudProgress(const std::string& elementName, double value01) {
    if (elementName.empty()) return false;
    auto& elem = hudElements_[elementName];
    const double clamped = std::clamp(value01, 0.0, 1.0);
    if (!elem.hasProgress || std::fabs(elem.progress - clamped) > 1e-4) {
        elem.progress = clamped;
        elem.hasProgress = true;
        ++hudStateRevision_;
    }
    return true;
}

bool EngineWorld::SetHudImageViewbox(const std::string& elementName, double vx, double vy, double vw, double vh) {
    if (elementName.empty()) return false;
    auto& elem = hudElements_[elementName];
    const FloatVec4 vb{
        static_cast<float>(vx),
        static_cast<float>(vy),
        static_cast<float>(vw),
        static_cast<float>(vh)};
    if (!elem.hasViewbox || !(elem.viewbox == vb)) {
        elem.viewbox = vb;
        elem.hasViewbox = true;
        ++hudStateRevision_;
    }
    return true;
}

bool EngineWorld::SetHudData(const std::string& key, const std::string& payload) {
    if (key.empty()) return false;
    auto& slot = hudDataMap_[key];
    if (slot != payload) {
        slot = payload;
        ++hudStateRevision_;
    }
    return true;
}

void EngineWorld::PushHudCommand(std::string cmd) {
    if (!cmd.empty()) {
        hudCommandQueue_.push_back(std::move(cmd));
    }
}

std::string EngineWorld::PollHudCommand() {
    if (hudCommandQueue_.empty()) return {};
    std::string out = std::move(hudCommandQueue_.front());
    hudCommandQueue_.erase(hudCommandQueue_.begin());
    return out;
}

namespace {

constexpr std::uint8_t kHudFont5x7[64][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, // 32 ' '
    {0x00, 0x00, 0x5F, 0x00, 0x00}, // 33 '!'
    {0x00, 0x07, 0x00, 0x07, 0x00}, // 34 '"'
    {0x14, 0x7F, 0x14, 0x7F, 0x14}, // 35 '#'
    {0x24, 0x2A, 0x7F, 0x2A, 0x12}, // 36 '$'
    {0x23, 0x13, 0x08, 0x64, 0x62}, // 37 '%'
    {0x36, 0x49, 0x55, 0x22, 0x50}, // 38 '&'
    {0x00, 0x05, 0x03, 0x00, 0x00}, // 39 '\''
    {0x00, 0x1C, 0x22, 0x41, 0x00}, // 40 '('
    {0x00, 0x41, 0x22, 0x1C, 0x00}, // 41 ')'
    {0x14, 0x08, 0x3E, 0x08, 0x14}, // 42 '*'
    {0x08, 0x08, 0x3E, 0x08, 0x08}, // 43 '+'
    {0x00, 0x50, 0x30, 0x00, 0x00}, // 44 ','
    {0x08, 0x08, 0x08, 0x08, 0x08}, // 45 '-'
    {0x00, 0x60, 0x60, 0x00, 0x00}, // 46 '.'
    {0x20, 0x10, 0x08, 0x04, 0x02}, // 47 '/'
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, // 48 '0'
    {0x00, 0x42, 0x7F, 0x40, 0x00}, // 49 '1'
    {0x42, 0x61, 0x51, 0x49, 0x46}, // 50 '2'
    {0x21, 0x41, 0x45, 0x4B, 0x31}, // 51 '3'
    {0x18, 0x14, 0x12, 0x7F, 0x10}, // 52 '4'
    {0x27, 0x45, 0x45, 0x45, 0x39}, // 53 '5'
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, // 54 '6'
    {0x01, 0x71, 0x09, 0x05, 0x03}, // 55 '7'
    {0x36, 0x49, 0x49, 0x49, 0x36}, // 56 '8'
    {0x06, 0x49, 0x49, 0x29, 0x1E}, // 57 '9'
    {0x00, 0x36, 0x36, 0x00, 0x00}, // 58 ':'
    {0x00, 0x56, 0x36, 0x00, 0x00}, // 59 ';'
    {0x08, 0x14, 0x22, 0x41, 0x00}, // 60 '<'
    {0x14, 0x14, 0x14, 0x14, 0x14}, // 61 '='
    {0x00, 0x41, 0x22, 0x14, 0x08}, // 62 '>'
    {0x02, 0x01, 0x51, 0x09, 0x06}, // 63 '?'
    {0x32, 0x49, 0x79, 0x41, 0x3E}, // 64 '@'
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, // 65 'A'
    {0x7F, 0x49, 0x49, 0x49, 0x36}, // 66 'B'
    {0x3E, 0x41, 0x41, 0x41, 0x22}, // 67 'C'
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, // 68 'D'
    {0x7F, 0x49, 0x49, 0x49, 0x41}, // 69 'E'
    {0x7F, 0x09, 0x09, 0x09, 0x01}, // 70 'F'
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, // 71 'G'
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, // 72 'H'
    {0x00, 0x41, 0x7F, 0x41, 0x00}, // 73 'I'
    {0x20, 0x40, 0x41, 0x3F, 0x01}, // 74 'J'
    {0x7F, 0x08, 0x14, 0x22, 0x41}, // 75 'K'
    {0x7F, 0x40, 0x40, 0x40, 0x40}, // 76 'L'
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, // 77 'M'
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, // 78 'N'
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, // 79 'O'
    {0x7F, 0x09, 0x09, 0x09, 0x06}, // 80 'P'
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, // 81 'Q'
    {0x7F, 0x09, 0x19, 0x29, 0x46}, // 82 'R'
    {0x46, 0x49, 0x49, 0x49, 0x31}, // 83 'S'
    {0x01, 0x01, 0x7F, 0x01, 0x01}, // 84 'T'
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, // 85 'U'
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, // 86 'V'
    {0x3F, 0x40, 0x38, 0x40, 0x3F}, // 87 'W'
    {0x63, 0x14, 0x08, 0x14, 0x63}, // 88 'X'
    {0x07, 0x08, 0x70, 0x08, 0x07}, // 89 'Y'
    {0x61, 0x51, 0x49, 0x45, 0x43}, // 90 'Z'
    {0x00, 0x7F, 0x41, 0x41, 0x00}, // 91 '['
    {0x02, 0x04, 0x08, 0x10, 0x20}, // 92 '\\'
    {0x00, 0x41, 0x41, 0x7F, 0x00}, // 93 ']'
    {0x04, 0x02, 0x01, 0x02, 0x04}, // 94 '^'
    {0x40, 0x40, 0x40, 0x40, 0x40}, // 95 '_'
};

std::string NormalizeHudAscii(std::string_view src) {
    std::string out;
    out.reserve(src.size());
    for (std::size_t i = 0u; i < src.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(src[i]);
        if (c == 0xE2u && i + 2u < src.size()) {
            const unsigned char c1 = static_cast<unsigned char>(src[i + 1u]);
            const unsigned char c2 = static_cast<unsigned char>(src[i + 2u]);
            if (c1 == 0x80u && (c2 == 0x93u || c2 == 0x94u)) {
                out.push_back('-');
                i += 2u;
                continue;
            }
        }
        if (c == 0xC2u && i + 1u < src.size() && static_cast<unsigned char>(src[i + 1u]) == 0xB7u) {
            out.push_back('.');
            ++i;
            continue;
        }
        if (c >= 'a' && c <= 'z') {
            out.push_back(static_cast<char>(c - ('a' - 'A')));
        } else if (c >= 32u && c <= 95u) {
            out.push_back(static_cast<char>(c));
        } else if (c == '|') {
            out.push_back('/');
        } else if (c >= 32u && c < 127u) {
            out.push_back(' ');
        }
    }
    return out;
}

void BlendHudRectRgba(
    std::vector<std::uint8_t>& rgba,
    int w,
    int h,
    int x0,
    int y0,
    int rw,
    int rh,
    std::uint8_t r,
    std::uint8_t g,
    std::uint8_t b,
    std::uint8_t a) noexcept {
    if (rw <= 0 || rh <= 0 || a == 0u) return;
    const int cx0 = std::max(0, x0);
    const int cy0 = std::max(0, y0);
    const int cx1 = std::min(w, x0 + rw);
    const int cy1 = std::min(h, y0 + rh);
    const std::uint32_t invA = 255u - a;
    for (int y = cy0; y < cy1; ++y) {
        std::size_t rowOff = static_cast<std::size_t>(y) * static_cast<std::size_t>(w) * 4u;
        for (int x = cx0; x < cx1; ++x) {
            std::uint8_t* px = rgba.data() + rowOff + static_cast<std::size_t>(x) * 4u;
            px[0] = static_cast<std::uint8_t>((static_cast<std::uint32_t>(r) * a + static_cast<std::uint32_t>(px[0]) * invA) / 255u);
            px[1] = static_cast<std::uint8_t>((static_cast<std::uint32_t>(g) * a + static_cast<std::uint32_t>(px[1]) * invA) / 255u);
            px[2] = static_cast<std::uint8_t>((static_cast<std::uint32_t>(b) * a + static_cast<std::uint32_t>(px[2]) * invA) / 255u);
            px[3] = 255u;
        }
    }
}

void DrawHudText5x7(
    std::vector<std::uint8_t>& rgba,
    int w,
    int h,
    int x,
    int y,
    int scale,
    std::string_view rawText,
    std::uint8_t r,
    std::uint8_t g,
    std::uint8_t b) {
    const std::string text = NormalizeHudAscii(rawText);
    const int s = std::max(1, scale);
    int penX = x;
    for (char ch : text) {
        const int idx = static_cast<int>(static_cast<unsigned char>(ch)) - 32;
        if (idx >= 0 && idx < 64) {
            const auto& cols = kHudFont5x7[idx];
            for (int col = 0; col < 5; ++col) {
                const std::uint8_t bits = cols[col];
                if (bits == 0u) continue;
                for (int row = 0; row < 7; ++row) {
                    if ((bits & (1u << row)) != 0u) {
                        BlendHudRectRgba(rgba, w, h, penX + col * s, y + row * s, s, s, r, g, b, 255u);
                    }
                }
            }
        }
        penX += 6 * s;
        if (penX >= w - 4) break;
    }
}

} // namespace

void EngineWorld::CompositeHudOverlayRgba(
    std::vector<std::uint8_t>& ioRgba,
    std::uint32_t width,
    std::uint32_t height) const {
    if (hudElements_.empty() && hudVisualState_.empty()) return;
    const std::size_t expected = static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4u;
    if (width < 64u || height < 48u || ioRgba.size() < expected) return;

    const int w = static_cast<int>(width);
    const int h = static_cast<int>(height);
    const int scale = width >= 900u ? 2 : 1;
    const int barH = scale == 2 ? 32 : 18;

    std::uint8_t accentR = 34u, accentG = 211u, accentB = 238u; // Cyan Normal
    if (hudVisualState_ == "LowHealth") {
        accentR = 248u; accentG = 113u; accentB = 113u;
    } else if (hudVisualState_ == "Paused") {
        accentR = 251u; accentG = 191u; accentB = 36u;
    } else if (hudVisualState_ == "Victory") {
        accentR = 52u; accentG = 211u; accentB = 153u;
    }

    BlendHudRectRgba(ioRgba, w, h, 0, 0, w, barH, 11u, 18u, 32u, 214u);
    BlendHudRectRgba(ioRgba, w, h, 0, barH - 2, w, 2, accentR, accentG, accentB, 235u);

    std::string leftLine;
    if (!hudVisualState_.empty()) {
        leftLine += "[" + hudVisualState_ + "]  ";
    }
    auto findVisibleText = [&](const char* key, const char* visGateKey = nullptr) -> std::string {
        if (visGateKey != nullptr) {
            const auto gateIt = hudElements_.find(visGateKey);
            if (gateIt != hudElements_.end() && !gateIt->second.visible) return {};
        }
        const auto it = hudElements_.find(key);
        if (it == hudElements_.end() || !it->second.visible || it->second.text.empty()) return {};
        return it->second.text;
    };

    const std::string hpTxt = findVisibleText("HpValueText");
    const std::string cellsTxt = findVisibleText("CellsValueText");
    const std::string comboTxt = findVisibleText("ComboText", "ComboBadge");
    if (!hpTxt.empty()) leftLine += "HP " + hpTxt + "   ";
    if (!cellsTxt.empty()) leftLine += "CELLS " + cellsTxt + "   ";
    if (!comboTxt.empty()) leftLine += "COMBO " + comboTxt + "   ";

    if (hpTxt.empty() && cellsTxt.empty() && comboTxt.empty()) {
        for (const auto& [k, st] : hudElements_) {
            if (!st.visible || st.text.empty() || k == "StatusBannerText" || k == "VictoryBanner") continue;
            leftLine += k + ": " + st.text + "   ";
        }
    }

    const int textY = (barH - 7 * scale) / 2;
    DrawHudText5x7(ioRgba, w, h, 10, textY, scale, leftLine, 226u, 232u, 240u);

    const std::string statusBanner = findVisibleText("StatusBannerText");
    if (!statusBanner.empty()) {
        const std::string normBanner = NormalizeHudAscii(statusBanner);
        const int bannerPxW = static_cast<int>(normBanner.size()) * 6 * scale;
        const int rightX = std::max(w / 2, w - bannerPxW - 12);
        if (rightX < w - 24) {
            DrawHudText5x7(ioRgba, w, h, rightX, textY, scale, normBanner, accentR, accentG, accentB);
        }
    }

    const auto vicIt = hudElements_.find("VictoryBanner");
    const bool showCenterBanner =
        (vicIt != hudElements_.end() && vicIt->second.visible) ||
        hudVisualState_ == "Victory" ||
        hudVisualState_ == "Paused";
    if (showCenterBanner) {
        const std::string centerMsg = !statusBanner.empty()
            ? statusBanner
            : (hudVisualState_ == "Paused" ? "GAME PAUSED" : "SECTOR CLEARED - VICTORY!");
        const std::string normCenter = NormalizeHudAscii(centerMsg);
        const int msgW = static_cast<int>(normCenter.size()) * 6 * scale;
        const int padX = 16 * scale;
        const int padY = 8 * scale;
        const int boxW = std::min(w - 16, msgW + padX * 2);
        const int boxH = 7 * scale + padY * 2;
        const int bx = (w - boxW) / 2;
        const int by = std::max(barH + 10, h / 5);
        BlendHudRectRgba(ioRgba, w, h, bx, by, boxW, boxH, 11u, 18u, 32u, 228u);
        BlendHudRectRgba(ioRgba, w, h, bx, by, boxW, 2, accentR, accentG, accentB, 255u);
        BlendHudRectRgba(ioRgba, w, h, bx, by + boxH - 2, boxW, 2, accentR, accentG, accentB, 255u);
        DrawHudText5x7(ioRgba, w, h, bx + padX, by + padY, scale, normCenter, 248u, 250u, 252u);
    }
}

} // namespace aero_engine
