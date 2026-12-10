#include "aero_engine/anim2d/Anim2DAsset.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>

namespace aero_engine::anim2d {
namespace {

[[nodiscard]] std::string_view Trim(std::string_view sv) noexcept {
    while (!sv.empty() && (sv.front() == ' ' || sv.front() == '\t' || sv.front() == '\r' || sv.front() == '\n')) {
        sv.remove_prefix(1u);
    }
    while (!sv.empty() && (sv.back() == ' ' || sv.back() == '\t' || sv.back() == '\r' || sv.back() == '\n')) {
        sv.remove_suffix(1u);
    }
    return sv;
}

[[nodiscard]] std::string Quote(std::string_view s) {
    std::string out;
    out.reserve(s.size() + 2u);
    out.push_back('"');
    for (const char ch : s) {
        if (ch == '"' || ch == '\\') out.push_back('\\');
        out.push_back(ch);
    }
    out.push_back('"');
    return out;
}

[[nodiscard]] std::string FormatFloat(float v) {
    if (std::fabs(v) < 1e-6f) v = 0.0f;
    char buf[48]{};
    std::snprintf(buf, sizeof(buf), "%.4f", static_cast<double>(v));
    std::string s(buf);
    while (s.size() > 2u && s.back() == '0' && s[s.size() - 2u] != '.') {
        s.pop_back();
    }
    if (s.size() >= 2u && s.back() == '0' && s[s.size() - 2u] == '.') {
        s.resize(s.size() - 2u);
    }
    return s;
}

[[nodiscard]] bool ParseFloat(std::string_view sv, float& out) noexcept {
    sv = Trim(sv);
    if (sv.empty()) return false;
    double d = 0.0;
    const auto res = std::from_chars(sv.data(), sv.data() + sv.size(), d);
    if (res.ec != std::errc{} || res.ptr != sv.data() + sv.size() || !std::isfinite(d)) {
        return false;
    }
    out = static_cast<float>(d);
    return true;
}

[[nodiscard]] bool ParseInt(std::string_view sv, std::int32_t& out) noexcept {
    sv = Trim(sv);
    if (sv.empty()) return false;
    std::int32_t v = 0;
    const auto res = std::from_chars(sv.data(), sv.data() + sv.size(), v);
    if (res.ec != std::errc{} || res.ptr != sv.data() + sv.size()) return false;
    out = v;
    return true;
}

[[nodiscard]] bool ParseBool(std::string_view sv, bool& out) noexcept {
    sv = Trim(sv);
    if (sv == "true" || sv == "1" || sv == "yes") { out = true; return true; }
    if (sv == "false" || sv == "0" || sv == "no") { out = false; return true; }
    return false;
}

[[nodiscard]] bool ParseVec2(std::string_view sv, float& x, float& y) noexcept {
    const std::size_t comma = sv.find(',');
    if (comma == std::string_view::npos) return false;
    return ParseFloat(sv.substr(0u, comma), x) && ParseFloat(sv.substr(comma + 1u), y);
}

struct TokenKv {
    std::string key;
    std::string value;
};

struct ParsedLine {
    std::string cmd;
    std::vector<TokenKv> kvs;

    [[nodiscard]] const std::string* Find(std::string_view key) const noexcept {
        for (const auto& kv : kvs) {
            if (kv.key == key) return &kv.value;
        }
        return nullptr;
    }
    [[nodiscard]] const std::string* FindAny(std::string_view k1, std::string_view k2) const noexcept {
        if (const auto* p = Find(k1)) return p;
        return Find(k2);
    }
};

[[nodiscard]] ParsedLine TokenizeLine(std::string_view line) {
    ParsedLine out{};
    std::size_t i = 0u;
    const std::size_t n = line.size();
    auto skipWs = [&]() {
        while (i < n && (line[i] == ' ' || line[i] == '\t')) ++i;
    };
    auto readWordOrQuoted = [&]() -> std::string {
        std::string s;
        if (i < n && line[i] == '"') {
            ++i;
            while (i < n && line[i] != '"') {
                if (line[i] == '\\' && i + 1u < n) {
                    ++i;
                    s.push_back(line[i++]);
                } else {
                    s.push_back(line[i++]);
                }
            }
            if (i < n && line[i] == '"') ++i;
            return s;
        }
        if (i < n && line[i] == '#') {
            s.push_back(line[i++]);
        }
        while (i < n && line[i] != ' ' && line[i] != '\t' && line[i] != '#') {
            s.push_back(line[i++]);
        }
        return s;
    };

    skipWs();
    if (i >= n || line[i] == '#') return out;
    out.cmd = readWordOrQuoted();

    while (i < n) {
        skipWs();
        if (i >= n || line[i] == '#') break;
        const std::size_t start = i;
        while (i < n && line[i] != '=' && line[i] != ' ' && line[i] != '\t' && line[i] != '#') ++i;
        if (i < n && line[i] == '=') {
            std::string key(line.substr(start, i - start));
            ++i;
            std::string val = readWordOrQuoted();
            out.kvs.push_back(TokenKv{std::move(key), std::move(val)});
        } else {
            // Bare token (ignored safely)
            if (i == start) ++i;
        }
    }
    return out;
}

[[nodiscard]] std::vector<std::string> SplitCsv(std::string_view sv) {
    std::vector<std::string> out;
    std::size_t pos = 0u;
    while (pos <= sv.size()) {
        const std::size_t comma = sv.find(',', pos);
        const std::string_view item = Trim(comma == std::string_view::npos ? sv.substr(pos) : sv.substr(pos, comma - pos));
        if (!item.empty()) out.emplace_back(item);
        if (comma == std::string_view::npos) break;
        pos = comma + 1u;
    }
    return out;
}

void ParseCondExpr(std::string_view expr, std::vector<Anim2DSmCondDef>& outConds) {
    // Supports AND-separated conditions via "&&" or ";" e.g. "Speed > 0.1 && Grounded == true"
    std::size_t pos = 0u;
    while (pos < expr.size()) {
        std::size_t next = expr.find("&&", pos);
        std::size_t step = 2u;
        const std::size_t semi = expr.find(';', pos);
        if (semi != std::string_view::npos && (next == std::string_view::npos || semi < next)) {
            next = semi;
            step = 1u;
        }
        const std::string_view part = Trim(next == std::string_view::npos ? expr.substr(pos) : expr.substr(pos, next - pos));
        pos = (next == std::string_view::npos) ? expr.size() : (next + step);
        if (part.empty()) continue;

        Anim2DSmCondDef c{};
        auto tryOp = [&](std::string_view sym, Anim2DCondOp op) -> bool {
            const std::size_t p = part.find(sym);
            if (p == std::string_view::npos) return false;
            c.paramName = std::string(Trim(part.substr(0u, p)));
            c.op = op;
            const std::string_view rhs = Trim(part.substr(p + sym.size()));
            bool bv = false;
            if (ParseBool(rhs, bv)) {
                c.threshold = bv ? 1.0f : 0.0f;
            } else {
                float fv = 0.0f;
                if (ParseFloat(rhs, fv)) c.threshold = fv;
            }
            return !c.paramName.empty();
        };

        if (tryOp("==", Anim2DCondOp::Equal) ||
            tryOp("!=", Anim2DCondOp::NotEqual) ||
            tryOp("<=", Anim2DCondOp::LessOrEqual) ||
            tryOp(">=", Anim2DCondOp::GreaterOrEqual) ||
            tryOp("<", Anim2DCondOp::Less) ||
            tryOp(">", Anim2DCondOp::Greater)) {
            outConds.push_back(std::move(c));
        } else if (part.size() > 8u && part.rfind("window(", 0u) == 0u && part.back() == ')') {
            const std::string_view inner = Trim(part.substr(7u, part.size() - 8u));
            const std::size_t comma = inner.find(',');
            c.op = Anim2DCondOp::WindowActive;
            if (comma == std::string_view::npos) {
                c.paramName = std::string(inner);
            } else {
                c.paramName = std::string(Trim(inner.substr(0u, comma)));
                c.windowTag = std::string(Trim(inner.substr(comma + 1u)));
            }
            if (!c.paramName.empty()) outConds.push_back(std::move(c));
        } else {
            // Trigger form: "Attack" or "Attack fired"
            const std::size_t sp = part.find(' ');
            c.paramName = std::string(sp == std::string_view::npos ? part : part.substr(0u, sp));
            c.op = Anim2DCondOp::TriggerFired;
            if (!c.paramName.empty()) outConds.push_back(std::move(c));
        }
    }
}

[[nodiscard]] std::string FormatCondList(const std::vector<Anim2DSmCondDef>& conds) {
    std::string out;
    for (std::size_t i = 0u; i < conds.size(); ++i) {
        if (i > 0u) out += " && ";
        const auto& c = conds[i];
        if (c.op == Anim2DCondOp::TriggerFired) {
            out += c.paramName;
        } else if (c.op == Anim2DCondOp::WindowActive) {
            out += "window(" + c.paramName;
            if (!c.windowTag.empty()) out += "," + c.windowTag;
            out += ")";
        } else {
            out += c.paramName + CondOpToString(c.op) + FormatFloat(c.threshold);
        }
    }
    return out;
}

[[nodiscard]] bool ParseHexColorRgba(std::string_view sv, float& r, float& g, float& b, float& a) noexcept {
    sv = Trim(sv);
    if (!sv.empty() && sv.front() == '#') sv.remove_prefix(1u);
    if (sv.size() != 6u && sv.size() != 8u) return false;
    auto hexNib = [](char ch) noexcept -> int {
        if (ch >= '0' && ch <= '9') return ch - '0';
        if (ch >= 'a' && ch <= 'f') return 10 + (ch - 'a');
        if (ch >= 'A' && ch <= 'F') return 10 + (ch - 'A');
        return -1;
    };
    auto byteAt = [&](std::size_t idx, float& outF) noexcept -> bool {
        const int hi = hexNib(sv[idx]);
        const int lo = hexNib(sv[idx + 1u]);
        if (hi < 0 || lo < 0) return false;
        outF = static_cast<float>((hi << 4) | lo) / 255.0f;
        return true;
    };
    if (!byteAt(0u, r) || !byteAt(2u, g) || !byteAt(4u, b)) return false;
    a = 1.0f;
    if (sv.size() == 8u && !byteAt(6u, a)) return false;
    return true;
}

[[nodiscard]] std::string FormatHexColorRgba(float r, float g, float b, float a) {
    auto cByte = [](float v) -> unsigned {
        return static_cast<unsigned>(std::clamp(static_cast<int>(std::lround(v * 255.0f)), 0, 255));
    };
    char buf[16]{};
    std::snprintf(buf, sizeof(buf), "#%02X%02X%02X%02X", cByte(r), cByte(g), cByte(b), cByte(a));
    return std::string(buf);
}

[[nodiscard]] float EvalCubicBezierEase(float x, float x1, float y1, float x2, float y2) noexcept {
    x = std::clamp(x, 0.0f, 1.0f);
    x1 = std::clamp(x1, 0.0f, 1.0f);
    x2 = std::clamp(x2, 0.0f, 1.0f);
    auto sampleX = [&](float t) noexcept {
        const float mt = 1.0f - t;
        return 3.0f * mt * mt * t * x1 + 3.0f * mt * t * t * x2 + t * t * t;
    };
    auto sampleDx = [&](float t) noexcept {
        const float mt = 1.0f - t;
        return 3.0f * mt * mt * x1 + 6.0f * mt * t * (x2 - x1) + 3.0f * t * t * (1.0f - x2);
    };
    auto sampleY = [&](float t) noexcept {
        const float mt = 1.0f - t;
        return 3.0f * mt * mt * t * y1 + 3.0f * mt * t * t * y2 + t * t * t;
    };
    float t = x;
    for (int iter = 0; iter < 5; ++iter) {
        const float err = sampleX(t) - x;
        const float d = sampleDx(t);
        if (std::fabs(err) < 1e-5f || std::fabs(d) < 1e-5f) break;
        t = std::clamp(t - err / d, 0.0f, 1.0f);
    }
    return sampleY(t);
}

void ParseCurveKeysSpec(std::string_view spec, std::vector<Anim2DCurveKey>& outKeys) {
    // Format: "0.00:1.0@Bezier(0.2,0,0.8,1), 0.18:0.0@Linear"
    std::size_t pos = 0u;
    while (pos < spec.size()) {
        int parenDepth = 0;
        std::size_t sep = pos;
        while (sep < spec.size()) {
            if (spec[sep] == '(') ++parenDepth;
            else if (spec[sep] == ')' && parenDepth > 0) --parenDepth;
            else if (spec[sep] == ',' && parenDepth == 0) break;
            ++sep;
        }
        const std::string_view item = Trim(spec.substr(pos, sep - pos));
        pos = (sep < spec.size()) ? (sep + 1u) : spec.size();
        if (item.empty()) continue;
        const std::size_t colon = item.find(':');
        if (colon == std::string_view::npos) continue;
        Anim2DCurveKey ck{};
        if (!ParseFloat(item.substr(0u, colon), ck.timeSec)) continue;
        std::string_view rest = Trim(item.substr(colon + 1u));
        const std::size_t atPos = rest.find('@');
        const std::string_view valSv = (atPos == std::string_view::npos) ? rest : Trim(rest.substr(0u, atPos));
        if (!ParseFloat(valSv, ck.value)) continue;
        if (atPos != std::string_view::npos) {
            const std::string_view interpSv = Trim(rest.substr(atPos + 1u));
            const std::size_t lp = interpSv.find('(');
            if (lp != std::string_view::npos && interpSv.back() == ')') {
                ck.interp = KeyframeInterpFromString(Trim(interpSv.substr(0u, lp)));
                const auto args = SplitCsv(interpSv.substr(lp + 1u, interpSv.size() - lp - 2u));
                if (args.size() >= 4u) {
                    (void)ParseFloat(args[0], ck.outTangentX);
                    (void)ParseFloat(args[1], ck.outTangentY);
                    (void)ParseFloat(args[2], ck.inTangentX);
                    (void)ParseFloat(args[3], ck.inTangentY);
                }
            } else {
                ck.interp = KeyframeInterpFromString(interpSv);
            }
        }
        outKeys.push_back(ck);
    }
}

[[nodiscard]] std::string FormatCurveKeysSpec(const std::vector<Anim2DCurveKey>& keys) {
    std::string out;
    for (std::size_t i = 0u; i < keys.size(); ++i) {
        if (i > 0u) out += ", ";
        const auto& k = keys[i];
        out += FormatFloat(k.timeSec) + ":" + FormatFloat(k.value);
        if (k.interp == Anim2DKeyframeInterp::Bezier) {
            out += "@Bezier(" + FormatFloat(k.outTangentX) + "," + FormatFloat(k.outTangentY) + ","
                + FormatFloat(k.inTangentX) + "," + FormatFloat(k.inTangentY) + ")";
        } else if (k.interp != Anim2DKeyframeInterp::Linear) {
            out += std::string("@") + KeyframeInterpToString(k.interp);
        }
    }
    return out;
}

void AppendCurves(std::ostringstream& os, const char* indent, const std::vector<Anim2DCurveTrack>& curves) {
    for (const auto& ct : curves) {
        if (ct.keys.empty()) continue;
        os << indent << "curve channel=" << CurveChannelToString(ct.channel)
           << " keys=" << Quote(FormatCurveKeysSpec(ct.keys)) << "\n";
    }
}

[[nodiscard]] float ApplyEase01(Anim2DKeyframeInterp interp, float t) noexcept {
    t = std::clamp(t, 0.0f, 1.0f);
    switch (interp) {
    case Anim2DKeyframeInterp::Step:      return 0.0f;
    case Anim2DKeyframeInterp::EaseIn:    return t * t;
    case Anim2DKeyframeInterp::EaseOut:   return 1.0f - (1.0f - t) * (1.0f - t);
    case Anim2DKeyframeInterp::EaseInOut: return t * t * (3.0f - 2.0f * t);
    case Anim2DKeyframeInterp::Linear:
    default:                              return t;
    }
}

[[nodiscard]] Anim2DTrackKeyframe ParseTrackKeyframe(const ParsedLine& pl) {
    Anim2DTrackKeyframe kf{};
    if (const auto* v = pl.FindAny("time", "t")) (void)ParseFloat(*v, kf.timeSec);
    if (const auto* v = pl.Find("interp")) kf.interp = KeyframeInterpFromString(*v);
    if (const auto* v = pl.Find("x")) (void)ParseFloat(*v, kf.x);
    if (const auto* v = pl.Find("y")) (void)ParseFloat(*v, kf.y);
    if (const auto* v = pl.Find("rot")) (void)ParseFloat(*v, kf.rotationDeg);
    if (const auto* v = pl.Find("sx")) (void)ParseFloat(*v, kf.scaleX);
    if (const auto* v = pl.Find("sy")) (void)ParseFloat(*v, kf.scaleY);
    if (const auto* v = pl.Find("vol")) (void)ParseFloat(*v, kf.volume);
    if (const auto* v = pl.Find("slice")) kf.sliceName = *v;
    return kf;
}

void AppendTrackKeyframe(std::ostringstream& os, const char* tag, const Anim2DTrackKeyframe& kf) {
    os << "    " << tag << " time=" << FormatFloat(kf.timeSec)
       << " interp=" << KeyframeInterpToString(kf.interp);
    if (std::fabs(kf.x) > 1e-5f) os << " x=" << FormatFloat(kf.x);
    if (std::fabs(kf.y) > 1e-5f) os << " y=" << FormatFloat(kf.y);
    if (std::fabs(kf.rotationDeg) > 1e-4f) os << " rot=" << FormatFloat(kf.rotationDeg);
    if (std::fabs(kf.scaleX - 1.0f) > 1e-4f) os << " sx=" << FormatFloat(kf.scaleX);
    if (std::fabs(kf.scaleY - 1.0f) > 1e-4f) os << " sy=" << FormatFloat(kf.scaleY);
    if (std::fabs(kf.volume - 1.0f) > 1e-4f) os << " vol=" << FormatFloat(kf.volume);
    if (!kf.sliceName.empty()) os << " slice=" << Quote(kf.sliceName);
    os << "\n";
}

[[nodiscard]] Anim2DColliderShape ColliderShapeFromString(std::string_view s) noexcept {
    if (s == "Obb" || s == "OBB" || s == "obb") return Anim2DColliderShape::Obb;
    if (s == "Circle" || s == "circle") return Anim2DColliderShape::Circle;
    return Anim2DColliderShape::Aabb;
}

[[nodiscard]] const char* ColliderShapeToString(Anim2DColliderShape s) noexcept {
    switch (s) {
    case Anim2DColliderShape::Obb:    return "Obb";
    case Anim2DColliderShape::Circle: return "Circle";
    case Anim2DColliderShape::Aabb:
    default:                          return "Aabb";
    }
}

[[nodiscard]] Anim2DSmStateKind StateKindFromString(std::string_view s) noexcept {
    if (s == "Entry") return Anim2DSmStateKind::Entry;
    if (s == "AnyState") return Anim2DSmStateKind::AnyState;
    if (s == "Exit") return Anim2DSmStateKind::Exit;
    if (s == "BlendSpace2D") return Anim2DSmStateKind::BlendSpace2D;
    if (s == "BlendSpace1D") return Anim2DSmStateKind::BlendSpace1D;
    if (s == "SubStateMachine" || s == "SubSM") return Anim2DSmStateKind::SubStateMachine;
    if (s == "Empty") return Anim2DSmStateKind::Empty;
    return Anim2DSmStateKind::Clip;
}

[[nodiscard]] const char* StateKindToString(Anim2DSmStateKind k) noexcept {
    switch (k) {
    case Anim2DSmStateKind::Entry:           return "Entry";
    case Anim2DSmStateKind::AnyState:        return "AnyState";
    case Anim2DSmStateKind::Exit:            return "Exit";
    case Anim2DSmStateKind::BlendSpace2D:    return "BlendSpace2D";
    case Anim2DSmStateKind::BlendSpace1D:    return "BlendSpace1D";
    case Anim2DSmStateKind::SubStateMachine: return "SubStateMachine";
    case Anim2DSmStateKind::Empty:           return "Empty";
    case Anim2DSmStateKind::Clip:
    default:                                 return "Clip";
    }
}

} // namespace

// ============================================================================
// Enum Conversions
// ============================================================================

const char* DirectionModeToString(Anim2DDirectionMode m) noexcept {
    switch (m) {
    case Anim2DDirectionMode::FlipX2Way:  return "FlipX2Way";
    case Anim2DDirectionMode::Way4:       return "Way4";
    case Anim2DDirectionMode::Way8:       return "Way8";
    case Anim2DDirectionMode::Way17FlipX: return "Way17FlipX";
    case Anim2DDirectionMode::Way32:      return "Way32";
    case Anim2DDirectionMode::Single:
    default:                              return "Single";
    }
}

Anim2DDirectionMode DirectionModeFromString(std::string_view s) noexcept {
    if (s == "FlipX2Way" || s == "FlipX") return Anim2DDirectionMode::FlipX2Way;
    if (s == "Way4") return Anim2DDirectionMode::Way4;
    if (s == "Way8") return Anim2DDirectionMode::Way8;
    if (s == "Way17FlipX") return Anim2DDirectionMode::Way17FlipX;
    if (s == "Way32") return Anim2DDirectionMode::Way32;
    return Anim2DDirectionMode::Single;
}

const char* LoopModeToString(Anim2DLoopMode m) noexcept {
    switch (m) {
    case Anim2DLoopMode::OneShot:  return "OneShot";
    case Anim2DLoopMode::PingPong: return "PingPong";
    case Anim2DLoopMode::Loop:
    default:                       return "Loop";
    }
}

Anim2DLoopMode LoopModeFromString(std::string_view s) noexcept {
    if (s == "OneShot" || s == "Once") return Anim2DLoopMode::OneShot;
    if (s == "PingPong") return Anim2DLoopMode::PingPong;
    return Anim2DLoopMode::Loop;
}

const char* BlendModeToString(Anim2DBlendMode m) noexcept {
    switch (m) {
    case Anim2DBlendMode::Additive: return "Additive";
    case Anim2DBlendMode::Multiply: return "Multiply";
    case Anim2DBlendMode::Alpha:
    default:                        return "Alpha";
    }
}

Anim2DBlendMode BlendModeFromString(std::string_view s) noexcept {
    if (s == "Additive" || s == "Add") return Anim2DBlendMode::Additive;
    if (s == "Multiply" || s == "Mul") return Anim2DBlendMode::Multiply;
    return Anim2DBlendMode::Alpha;
}

const char* ParamKindToString(Anim2DParamKind k) noexcept {
    switch (k) {
    case Anim2DParamKind::Int:     return "Int";
    case Anim2DParamKind::Bool:    return "Bool";
    case Anim2DParamKind::Trigger: return "Trigger";
    case Anim2DParamKind::Float:
    default:                       return "Float";
    }
}

Anim2DParamKind ParamKindFromString(std::string_view s) noexcept {
    if (s == "Int") return Anim2DParamKind::Int;
    if (s == "Bool") return Anim2DParamKind::Bool;
    if (s == "Trigger") return Anim2DParamKind::Trigger;
    return Anim2DParamKind::Float;
}

const char* CondOpToString(Anim2DCondOp op) noexcept {
    switch (op) {
    case Anim2DCondOp::NotEqual:       return "!=";
    case Anim2DCondOp::LessOrEqual:    return "<=";
    case Anim2DCondOp::GreaterOrEqual: return ">=";
    case Anim2DCondOp::Less:           return "<";
    case Anim2DCondOp::Greater:        return ">";
    case Anim2DCondOp::TriggerFired:   return "fired";
    case Anim2DCondOp::WindowActive:   return "window";
    case Anim2DCondOp::Equal:
    default:                           return "==";
    }
}

Anim2DCondOp CondOpFromString(std::string_view s) noexcept {
    if (s == "!=") return Anim2DCondOp::NotEqual;
    if (s == "<=") return Anim2DCondOp::LessOrEqual;
    if (s == ">=") return Anim2DCondOp::GreaterOrEqual;
    if (s == "<") return Anim2DCondOp::Less;
    if (s == ">") return Anim2DCondOp::Greater;
    if (s == "fired" || s == "TriggerFired") return Anim2DCondOp::TriggerFired;
    if (s == "window" || s == "WindowActive") return Anim2DCondOp::WindowActive;
    return Anim2DCondOp::Equal;
}

const char* LayerBlendModeToString(Anim2DLayerBlendMode m) noexcept {
    return (m == Anim2DLayerBlendMode::Additive) ? "Additive" : "Override";
}

Anim2DLayerBlendMode LayerBlendModeFromString(std::string_view s) noexcept {
    return (s == "Additive") ? Anim2DLayerBlendMode::Additive : Anim2DLayerBlendMode::Override;
}

const char* MountKindToString(Anim2DMountKind k) noexcept {
    switch (k) {
    case Anim2DMountKind::Hurtbox:     return "Hurtbox";
    case Anim2DMountKind::Trigger:     return "Trigger";
    case Anim2DMountKind::AnchorPoint: return "AnchorPoint";
    case Anim2DMountKind::Hitbox:
    default:                           return "Hitbox";
    }
}

Anim2DMountKind MountKindFromString(std::string_view s) noexcept {
    if (s == "Hurtbox") return Anim2DMountKind::Hurtbox;
    if (s == "Trigger") return Anim2DMountKind::Trigger;
    if (s == "AnchorPoint" || s == "Socket" || s == "Anchor") return Anim2DMountKind::AnchorPoint;
    return Anim2DMountKind::Hitbox;
}

const char* WindowKindToString(Anim2DWindowKind k) noexcept {
    switch (k) {
    case Anim2DWindowKind::Invuln:  return "Invuln";
    case Anim2DWindowKind::Armor:   return "Armor";
    case Anim2DWindowKind::Counter: return "Counter";
    case Anim2DWindowKind::Custom:  return "Custom";
    case Anim2DWindowKind::Cancel:
    default:                        return "Cancel";
    }
}

Anim2DWindowKind WindowKindFromString(std::string_view s) noexcept {
    if (s == "Invuln" || s == "IFrames") return Anim2DWindowKind::Invuln;
    if (s == "Armor" || s == "SuperArmor") return Anim2DWindowKind::Armor;
    if (s == "Counter") return Anim2DWindowKind::Counter;
    if (s == "Custom") return Anim2DWindowKind::Custom;
    return Anim2DWindowKind::Cancel;
}

const char* KeyframeInterpToString(Anim2DKeyframeInterp k) noexcept {
    switch (k) {
    case Anim2DKeyframeInterp::Step:      return "Step";
    case Anim2DKeyframeInterp::EaseIn:    return "EaseIn";
    case Anim2DKeyframeInterp::EaseOut:   return "EaseOut";
    case Anim2DKeyframeInterp::EaseInOut: return "EaseInOut";
    case Anim2DKeyframeInterp::Bezier:    return "Bezier";
    case Anim2DKeyframeInterp::Linear:
    default:                              return "Linear";
    }
}

Anim2DKeyframeInterp KeyframeInterpFromString(std::string_view s) noexcept {
    if (s == "Step") return Anim2DKeyframeInterp::Step;
    if (s == "EaseIn") return Anim2DKeyframeInterp::EaseIn;
    if (s == "EaseOut") return Anim2DKeyframeInterp::EaseOut;
    if (s == "EaseInOut") return Anim2DKeyframeInterp::EaseInOut;
    if (s == "Bezier") return Anim2DKeyframeInterp::Bezier;
    return Anim2DKeyframeInterp::Linear;
}

const char* CurveChannelToString(Anim2DCurveChannel ch) noexcept {
    switch (ch) {
    case Anim2DCurveChannel::PosY:              return "pos_y";
    case Anim2DCurveChannel::RotationDeg:       return "rot";
    case Anim2DCurveChannel::ScaleX:            return "scale_x";
    case Anim2DCurveChannel::ScaleY:            return "scale_y";
    case Anim2DCurveChannel::Opacity:           return "opacity";
    case Anim2DCurveChannel::TintR:             return "tint_r";
    case Anim2DCurveChannel::TintG:             return "tint_g";
    case Anim2DCurveChannel::TintB:             return "tint_b";
    case Anim2DCurveChannel::EmissiveIntensity: return "emissive";
    case Anim2DCurveChannel::Volume:            return "volume";
    case Anim2DCurveChannel::Pitch:             return "pitch";
    case Anim2DCurveChannel::RootX:             return "root_x";
    case Anim2DCurveChannel::RootY:             return "root_y";
    case Anim2DCurveChannel::PosX:
    default:                                    return "pos_x";
    }
}

Anim2DCurveChannel CurveChannelFromString(std::string_view s) noexcept {
    if (s == "pos_y" || s == "y") return Anim2DCurveChannel::PosY;
    if (s == "rot" || s == "rotation") return Anim2DCurveChannel::RotationDeg;
    if (s == "scale_x" || s == "sx") return Anim2DCurveChannel::ScaleX;
    if (s == "scale_y" || s == "sy") return Anim2DCurveChannel::ScaleY;
    if (s == "opacity" || s == "alpha") return Anim2DCurveChannel::Opacity;
    if (s == "tint_r") return Anim2DCurveChannel::TintR;
    if (s == "tint_g") return Anim2DCurveChannel::TintG;
    if (s == "tint_b") return Anim2DCurveChannel::TintB;
    if (s == "emissive" || s == "emissive_intensity") return Anim2DCurveChannel::EmissiveIntensity;
    if (s == "volume" || s == "vol") return Anim2DCurveChannel::Volume;
    if (s == "pitch") return Anim2DCurveChannel::Pitch;
    if (s == "root_x") return Anim2DCurveChannel::RootX;
    if (s == "root_y") return Anim2DCurveChannel::RootY;
    return Anim2DCurveChannel::PosX;
}

const char* InterruptSourceToString(Anim2DInterruptSource src) noexcept {
    switch (src) {
    case Anim2DInterruptSource::Source:      return "Source";
    case Anim2DInterruptSource::Destination: return "Destination";
    case Anim2DInterruptSource::Both:        return "Both";
    case Anim2DInterruptSource::None:
    default:                                 return "None";
    }
}

Anim2DInterruptSource InterruptSourceFromString(std::string_view s) noexcept {
    if (s == "Source") return Anim2DInterruptSource::Source;
    if (s == "Destination") return Anim2DInterruptSource::Destination;
    if (s == "Both") return Anim2DInterruptSource::Both;
    return Anim2DInterruptSource::None;
}

float EvaluateCurveTrack(const Anim2DCurveTrack& track, float sampleTimeSec, float fallback) noexcept {
    const auto& keys = track.keys;
    if (keys.empty()) return fallback;
    if (keys.size() == 1u || sampleTimeSec <= keys.front().timeSec) return keys.front().value;
    if (sampleTimeSec >= keys.back().timeSec) return keys.back().value;
    auto it = std::upper_bound(
        keys.begin(), keys.end(), sampleTimeSec,
        [](float t, const Anim2DCurveKey& k) { return t < k.timeSec; });
    if (it == keys.begin()) return keys.front().value;
    if (it == keys.end()) return keys.back().value;
    const auto& k1 = *it;
    const auto& k0 = *(it - 1);
    if (k0.interp == Anim2DKeyframeInterp::Step) return k0.value;
    const float span = k1.timeSec - k0.timeSec;
    const float rawT = (span > 1e-6f) ? ((sampleTimeSec - k0.timeSec) / span) : 0.0f;
    const float u = (k0.interp == Anim2DKeyframeInterp::Bezier)
        ? EvalCubicBezierEase(rawT, k0.outTangentX, k0.outTangentY, k0.inTangentX, k0.inTangentY)
        : ApplyEase01(k0.interp, rawT);
    return k0.value + (k1.value - k0.value) * u;
}

// ============================================================================
// Track Keyframe Evaluation (O(log N) binary search)
// ============================================================================

Anim2DTrackKeyframe EvaluateTrackKeyframes(
    const std::vector<Anim2DTrackKeyframe>& keys,
    float sampleTimeSec,
    const Anim2DTrackKeyframe& fallback) noexcept {
    if (keys.empty()) return fallback;
    if (keys.size() == 1u || sampleTimeSec <= keys.front().timeSec) {
        return keys.front();
    }
    if (sampleTimeSec >= keys.back().timeSec) {
        return keys.back();
    }

    auto it = std::upper_bound(
        keys.begin(),
        keys.end(),
        sampleTimeSec,
        [](float t, const Anim2DTrackKeyframe& k) { return t < k.timeSec; });
    if (it == keys.begin()) return keys.front();
    if (it == keys.end()) return keys.back();

    const auto& k1 = *it;
    const auto& k0 = *(it - 1);
    if (k0.interp == Anim2DKeyframeInterp::Step) {
        return k0;
    }
    const float span = k1.timeSec - k0.timeSec;
    const float rawT = (span > 1e-6f) ? ((sampleTimeSec - k0.timeSec) / span) : 0.0f;
    const float u = ApplyEase01(k0.interp, rawT);

    Anim2DTrackKeyframe out = k0;
    out.timeSec = sampleTimeSec;
    out.x = k0.x + (k1.x - k0.x) * u;
    out.y = k0.y + (k1.y - k0.y) * u;
    out.rotationDeg = k0.rotationDeg + (k1.rotationDeg - k0.rotationDeg) * u;
    out.scaleX = k0.scaleX + (k1.scaleX - k0.scaleX) * u;
    out.scaleY = k0.scaleY + (k1.scaleY - k0.scaleY) * u;
    out.volume = k0.volume + (k1.volume - k0.volume) * u;
    if (out.sliceName.empty()) out.sliceName = fallback.sliceName;
    return out;
}

// ============================================================================
// Direction Mapping & Slice Pattern Expansion
// ============================================================================

std::uint32_t Anim2DControllerAsset::ExpectedDirSlotCount(Anim2DDirectionMode mode) noexcept {
    switch (mode) {
    case Anim2DDirectionMode::Single:     return 1u;
    case Anim2DDirectionMode::FlipX2Way:  return 1u;
    case Anim2DDirectionMode::Way4:       return 4u;
    case Anim2DDirectionMode::Way8:       return 8u;
    case Anim2DDirectionMode::Way17FlipX: return 17u;
    case Anim2DDirectionMode::Way32:      return 32u;
    default:                              return 1u;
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
    const std::int32_t d = ((dir32 % 32) + 32) % 32;
    switch (mode) {
    case Anim2DDirectionMode::Single:
        outSlotIdx = 0u;
        outMirrorX = false;
        break;
    case Anim2DDirectionMode::FlipX2Way:
        outSlotIdx = 0u;
        outMirrorX = (d > 16);
        break;
    case Anim2DDirectionMode::Way4:
        outSlotIdx = static_cast<std::uint32_t>(((d + 4) / 8) % 4);
        outMirrorX = false;
        break;
    case Anim2DDirectionMode::Way8:
        outSlotIdx = static_cast<std::uint32_t>(((d + 2) / 4) % 8);
        outMirrorX = false;
        break;
    case Anim2DDirectionMode::Way17FlipX:
        if (d <= 16) {
            outSlotIdx = static_cast<std::uint32_t>(d);
            outMirrorX = false;
        } else {
            outSlotIdx = static_cast<std::uint32_t>(32 - d);
            outMirrorX = true;
        }
        break;
    case Anim2DDirectionMode::Way32:
    default:
        outSlotIdx = static_cast<std::uint32_t>(d);
        outMirrorX = false;
        break;
    }
    if (availableSlots > 0u && outSlotIdx >= availableSlots) {
        outSlotIdx = outSlotIdx % availableSlots;
    }
}

std::string Anim2DControllerAsset::ExpandSlicePattern(
    std::string_view pattern,
    std::uint32_t frameIdx,
    std::uint32_t dirSlotIdx) {
    std::string out;
    out.reserve(pattern.size() + 8u);
    auto appendNum = [&](std::uint32_t val, int pad) {
        char buf[16]{};
        if (pad >= 2 && pad <= 4) {
            std::snprintf(buf, sizeof(buf), "%0*u", pad, val);
        } else {
            std::snprintf(buf, sizeof(buf), "%u", val);
        }
        out += buf;
    };

    for (std::size_t i = 0u; i < pattern.size(); ) {
        if (pattern[i] == '{') {
            const std::size_t close = pattern.find('}', i + 1u);
            if (close != std::string_view::npos) {
                const std::string_view tok = pattern.substr(i + 1u, close - i - 1u);
                const std::size_t colon = tok.find(':');
                const std::string_view var = (colon == std::string_view::npos) ? tok : tok.substr(0u, colon);
                int pad = 0;
                if (colon != std::string_view::npos && colon + 1u < tok.size()) {
                    const std::string_view fmt = tok.substr(colon + 1u);
                    if (fmt.size() >= 2u && fmt[0] == '0') {
                        pad = fmt[1] - '0';
                    }
                }
                if (var == "frame" || var == "f") {
                    appendNum(frameIdx, pad);
                    i = close + 1u;
                    continue;
                }
                if (var == "dir" || var == "d") {
                    appendNum(dirSlotIdx, pad);
                    i = close + 1u;
                    continue;
                }
            }
        }
        out.push_back(pattern[i++]);
    }
    return out;
}

// ============================================================================
// Lookups & Compilation
// ============================================================================

void Anim2DControllerAsset::MigrateLegacyKeyframesToCurves() {
    auto upsertChannel = [](std::vector<Anim2DCurveTrack>& curves, Anim2DCurveChannel ch, float t, float val, Anim2DKeyframeInterp interp) {
        Anim2DCurveTrack* dst = nullptr;
        for (auto& ct : curves) {
            if (ct.channel == ch) { dst = &ct; break; }
        }
        if (!dst) {
            Anim2DCurveTrack nt{};
            nt.channel = ch;
            curves.push_back(std::move(nt));
            dst = &curves.back();
        }
        Anim2DCurveKey ck{};
        ck.timeSec = t;
        ck.value = val;
        ck.interp = (interp == Anim2DKeyframeInterp::Bezier) ? Anim2DKeyframeInterp::EaseInOut : interp;
        for (auto& ek : dst->keys) {
            if (std::fabs(ek.timeSec - t) <= 1e-4f) {
                ek = ck;
                return;
            }
        }
        dst->keys.push_back(ck);
    };
    auto hasChannel = [](const std::vector<Anim2DCurveTrack>& curves, Anim2DCurveChannel ch) -> bool {
        for (const auto& ct : curves) {
            if (ct.channel == ch && !ct.keys.empty()) return true;
        }
        return false;
    };

    for (auto& clip : clips) {
        for (auto& vt : clip.visualTracks) {
            if (vt.keyframes.empty()) continue;
            bool hasSliceOverride = false;
            bool anyPosX = false, anyPosY = false, anyRot = false, anySx = false, anySy = false;
            for (const auto& kf : vt.keyframes) {
                if (!kf.sliceName.empty()) hasSliceOverride = true;
                if (std::fabs(kf.x) > 1e-5f) anyPosX = true;
                if (std::fabs(kf.y) > 1e-5f) anyPosY = true;
                if (std::fabs(kf.rotationDeg) > 1e-4f) anyRot = true;
                if (std::fabs(kf.scaleX - 1.0f) > 1e-4f) anySx = true;
                if (std::fabs(kf.scaleY - 1.0f) > 1e-4f) anySy = true;
            }
            if (!hasSliceOverride) {
                const bool emitX = anyPosX && !hasChannel(vt.curves, Anim2DCurveChannel::PosX);
                const bool emitY = anyPosY && !hasChannel(vt.curves, Anim2DCurveChannel::PosY);
                const bool emitR = anyRot && !hasChannel(vt.curves, Anim2DCurveChannel::RotationDeg);
                const bool emitSx = anySx && !hasChannel(vt.curves, Anim2DCurveChannel::ScaleX);
                const bool emitSy = anySy && !hasChannel(vt.curves, Anim2DCurveChannel::ScaleY);
                for (const auto& kf : vt.keyframes) {
                    if (emitX) upsertChannel(vt.curves, Anim2DCurveChannel::PosX, kf.timeSec, kf.x, kf.interp);
                    if (emitY) upsertChannel(vt.curves, Anim2DCurveChannel::PosY, kf.timeSec, kf.y, kf.interp);
                    if (emitR) upsertChannel(vt.curves, Anim2DCurveChannel::RotationDeg, kf.timeSec, kf.rotationDeg, kf.interp);
                    if (emitSx) upsertChannel(vt.curves, Anim2DCurveChannel::ScaleX, kf.timeSec, kf.scaleX, kf.interp);
                    if (emitSy) upsertChannel(vt.curves, Anim2DCurveChannel::ScaleY, kf.timeSec, kf.scaleY, kf.interp);
                }
                vt.keyframes.clear();
            }
        }
        for (auto& m : clip.mounts) {
            if (m.keyframes.empty()) continue;
            bool anyPosX = false, anyPosY = false, anyRot = false, anySx = false, anySy = false;
            for (const auto& kf : m.keyframes) {
                if (std::fabs(kf.x) > 1e-5f) anyPosX = true;
                if (std::fabs(kf.y) > 1e-5f) anyPosY = true;
                if (std::fabs(kf.rotationDeg) > 1e-4f) anyRot = true;
                if (std::fabs(kf.scaleX - 1.0f) > 1e-4f) anySx = true;
                if (std::fabs(kf.scaleY - 1.0f) > 1e-4f) anySy = true;
            }
            const bool emitX = anyPosX && !hasChannel(m.curves, Anim2DCurveChannel::PosX);
            const bool emitY = anyPosY && !hasChannel(m.curves, Anim2DCurveChannel::PosY);
            const bool emitR = anyRot && !hasChannel(m.curves, Anim2DCurveChannel::RotationDeg);
            const bool emitSx = anySx && !hasChannel(m.curves, Anim2DCurveChannel::ScaleX);
            const bool emitSy = anySy && !hasChannel(m.curves, Anim2DCurveChannel::ScaleY);
            for (const auto& kf : m.keyframes) {
                if (emitX) upsertChannel(m.curves, Anim2DCurveChannel::PosX, kf.timeSec, kf.x, kf.interp);
                if (emitY) upsertChannel(m.curves, Anim2DCurveChannel::PosY, kf.timeSec, kf.y, kf.interp);
                if (emitR) upsertChannel(m.curves, Anim2DCurveChannel::RotationDeg, kf.timeSec, kf.rotationDeg, kf.interp);
                if (emitSx) upsertChannel(m.curves, Anim2DCurveChannel::ScaleX, kf.timeSec, kf.scaleX, kf.interp);
                if (emitSy) upsertChannel(m.curves, Anim2DCurveChannel::ScaleY, kf.timeSec, kf.scaleY, kf.interp);
            }
            m.keyframes.clear();
        }
        for (auto& a : clip.audios) {
            if (a.keyframes.empty()) continue;
            if (!hasChannel(a.curves, Anim2DCurveChannel::Volume)) {
                for (const auto& kf : a.keyframes) {
                    upsertChannel(a.curves, Anim2DCurveChannel::Volume, kf.timeSec, kf.volume, kf.interp);
                }
            }
            a.keyframes.clear();
        }
    }
}

void Anim2DControllerAsset::RebuildLookup() {
    slotIndexByHash.clear();
    skinIndexByHash.clear();
    clipIndexByHash.clear();
    paramIndexByHash.clear();

    for (std::uint32_t i = 0u; i < static_cast<std::uint32_t>(slots.size()); ++i) {
        auto& s = slots[i];
        s.nameHash64 = HashName64(s.name);
        s.compiledTexHash64 = s.baseColorPath.empty() ? 0u : HashName64(s.baseColorPath);
        s.compiledNormHash64 = s.normalMapPath.empty() ? 0u : HashName64(s.normalMapPath);
        s.compiledEmisHash64 = s.emissiveMapPath.empty() ? 0u : HashName64(s.emissiveMapPath);
        slotIndexByHash[s.nameHash64] = i;
    }
    for (std::uint32_t i = 0u; i < static_cast<std::uint32_t>(skins.size()); ++i) {
        auto& sk = skins[i];
        skinIndexByHash[HashName64(sk.name)] = i;
        for (auto& ov : sk.overrides) {
            ov.compiledSlotHash64 = HashName64(ov.slotName);
            ov.compiledTexHash64 = ov.baseColorPath.empty() ? 0u : HashName64(ov.baseColorPath);
            ov.compiledNormHash64 = ov.normalMapPath.empty() ? 0u : HashName64(ov.normalMapPath);
            ov.compiledEmisHash64 = ov.emissiveMapPath.empty() ? 0u : HashName64(ov.emissiveMapPath);
        }
    }
    for (auto& eq : equips) {
        eq.compiledMountHash64 = eq.mountName.empty() ? 0u : HashName64(eq.mountName);
        eq.compiledTexHash64 = eq.assetPath.empty() ? 0u : HashName64(eq.assetPath);
        eq.compiledSliceHash64 = eq.sliceName.empty() ? 0u : HashName64(eq.sliceName);
    }
    for (std::uint32_t i = 0u; i < static_cast<std::uint32_t>(params.size()); ++i) {
        paramIndexByHash[HashName64(params[i].name)] = i;
    }

    auto sortKeys = [](std::vector<Anim2DTrackKeyframe>& keys) {
        std::stable_sort(keys.begin(), keys.end(), [](const Anim2DTrackKeyframe& a, const Anim2DTrackKeyframe& b) {
            return a.timeSec < b.timeSec;
        });
    };

    for (std::uint32_t ci = 0u; ci < static_cast<std::uint32_t>(clips.size()); ++ci) {
        auto& clip = clips[ci];
        clipIndexByHash[HashName64(clip.name)] = ci;
        float maxEnd = 0.0f;

        auto sortCurves = [&](std::vector<Anim2DCurveTrack>& curves) {
            for (auto& ct : curves) {
                std::stable_sort(ct.keys.begin(), ct.keys.end(), [](const Anim2DCurveKey& a, const Anim2DCurveKey& b) {
                    return a.timeSec < b.timeSec;
                });
                if (!ct.keys.empty()) maxEnd = std::max(maxEnd, ct.keys.back().timeSec);
            }
        };
        sortCurves(clip.rootMotionCurves);
        const std::uint32_t expectedDirs = std::max(1u, ExpectedDirSlotCount(clip.dirMode));
        bool anyCurvesOrKeys = !clip.rootMotionCurves.empty() || !clip.events.empty() || !clip.audios.empty() || !clip.windows.empty();
        bool allTracksSingleFrame = !clip.visualTracks.empty();

        for (auto& vt : clip.visualTracks) {
            vt.nameHash64 = HashName64(vt.name);
            vt.compiledAttachMountHash64 = vt.attachMountName.empty() ? 0u : HashName64(vt.attachMountName);
            std::stable_sort(vt.frames.begin(), vt.frames.end(), [](const Anim2DVisualFrameDef& a, const Anim2DVisualFrameDef& b) {
                return a.startTimeSec < b.startTimeSec;
            });
            if (vt.frames.size() > 1u) allTracksSingleFrame = false;
            for (auto& vf : vt.frames) {
                vf.compiledSliceHash64 = vf.sliceName.empty() ? 0u : HashName64(vf.sliceName);
                vf.compiledTexHash64 = vf.texturePath.empty() ? 0u : HashName64(vf.texturePath);
                maxEnd = std::max(maxEnd, vf.startTimeSec + std::max(1e-4f, vf.durationSec));
            }
            std::stable_sort(vt.dirOverrides.begin(), vt.dirOverrides.end(), [](const Anim2DVisualDirOverride& a, const Anim2DVisualDirOverride& b) {
                if (a.dirIndex != b.dirIndex) return a.dirIndex < b.dirIndex;
                return a.frameIndex < b.frameIndex;
            });
            for (auto& ov : vt.dirOverrides) {
                ov.compiledSliceHash64 = ov.sliceName.empty() ? 0u : HashName64(ov.sliceName);
            }
            sortKeys(vt.keyframes);
            if (!vt.keyframes.empty()) {
                maxEnd = std::max(maxEnd, vt.keyframes.back().timeSec);
                anyCurvesOrKeys = true;
            }
            if (!vt.curves.empty()) anyCurvesOrKeys = true;
            sortCurves(vt.curves);

            // Pre-expand slicePattern table at compile time (0 runtime string concatenation!)
            vt.compiledPatternSlices.clear();
            vt.compiledPatternHashes.clear();
            vt.compiledDirSlotCount = 0u;
            if (!vt.slicePattern.empty()) {
                const std::uint32_t frameCount = std::max<std::uint32_t>(1u, static_cast<std::uint32_t>(vt.frames.size()));
                vt.compiledDirSlotCount = expectedDirs;
                vt.compiledPatternSlices.resize(static_cast<std::size_t>(frameCount) * expectedDirs);
                vt.compiledPatternHashes.resize(static_cast<std::size_t>(frameCount) * expectedDirs);
                for (std::uint32_t fi = 0u; fi < frameCount; ++fi) {
                    for (std::uint32_t di = 0u; di < expectedDirs; ++di) {
                        const std::size_t idx = static_cast<std::size_t>(fi) * expectedDirs + di;
                        vt.compiledPatternSlices[idx] = ExpandSlicePattern(vt.slicePattern, fi, di);
                        vt.compiledPatternHashes[idx] = HashName64(vt.compiledPatternSlices[idx]);
                    }
                }
            }
        }

        for (auto& m : clip.mounts) {
            m.nameHash64 = HashName64(m.name);
            m.compiledAttachMountHash64 = m.attachMountName.empty() ? 0u : HashName64(m.attachMountName);
            std::stable_sort(m.dirKeys.begin(), m.dirKeys.end(), [](const Anim2DMountDirKey& a, const Anim2DMountDirKey& b) {
                return a.dirIndex < b.dirIndex;
            });
            sortKeys(m.keyframes);
            if (m.endTimeSec > 0.0f) maxEnd = std::max(maxEnd, m.endTimeSec);
            else maxEnd = std::max(maxEnd, m.startTimeSec);
            if (m.startTimeSec > 1e-5f || m.endTimeSec >= 0.0f) anyCurvesOrKeys = true;
            if (!m.keyframes.empty()) {
                maxEnd = std::max(maxEnd, m.keyframes.back().timeSec);
                anyCurvesOrKeys = true;
            }
            if (!m.curves.empty()) anyCurvesOrKeys = true;
            sortCurves(m.curves);
        }

        float audioMaxEnd = 0.0f;
        for (auto& a : clip.audios) {
            sortKeys(a.keyframes);
            for (auto& ct : a.curves) {
                std::stable_sort(ct.keys.begin(), ct.keys.end(), [](const Anim2DCurveKey& x, const Anim2DCurveKey& y) {
                    return x.timeSec < y.timeSec;
                });
            }
            audioMaxEnd = std::max(audioMaxEnd, a.timeSec + std::max(0.01f, a.durationSec));
        }

        for (const auto& e : clip.events) {
            maxEnd = std::max(maxEnd, e.timeSec);
        }

        for (auto& w : clip.windows) {
            w.nameHash64 = HashName64(w.name);
            if (w.endTimeSec > 0.0f) maxEnd = std::max(maxEnd, w.endTimeSec);
            else maxEnd = std::max(maxEnd, w.startTimeSec);
        }

        // Audio tail must never stretch an action clip's cycle duration; only fallback for audio-only clips.
        if (maxEnd <= 1e-5f && audioMaxEnd > 1e-5f) {
            maxEnd = audioMaxEnd;
        }

        const float minFrameDur = 1.0f / std::max(0.1f, clip.fps > 0.0f ? clip.fps : defaultFps);
        clip.cachedDurationSec = (clip.explicitDurationSec > 1e-4f)
            ? clip.explicitDurationSec
            : std::max(maxEnd, minFrameDur);
        clip.compiledStaticSingleFrame = allTracksSingleFrame && !anyCurvesOrKeys;
    }

    for (auto& lay : layers) {
        lay.compiledEntryStateIdx = kInvalidIndex;
        lay.compiledAnyStateIdx = kInvalidIndex;
        lay.compiledAnyStateTransitions.clear();
        lay.compiledTrackMaskHashes.clear();
        lay.compiledTrackMaskHashes.reserve(lay.trackMask.size());
        for (const auto& tn : lay.trackMask) {
            if (!tn.empty()) lay.compiledTrackMaskHashes.push_back(HashName64(tn));
        }

        std::unordered_map<std::uint64_t, std::uint32_t> stateByHash;
        for (std::uint32_t si = 0u; si < static_cast<std::uint32_t>(lay.states.size()); ++si) {
            auto& st = lay.states[si];
            stateByHash[HashName64(st.name)] = si;
            st.compiledClipIdx = FindClipIndex(st.clipName);
            st.compiledSpeedParamIdx = FindParamIndex(st.speedParamName);
            st.compiledSubSmEntryIdx = kInvalidIndex;
            st.compiledParentSubSmIdx = kInvalidIndex;
            st.compiledBlendParamXIdx = FindParamIndex(st.blendParamX);
            st.compiledBlendParamYIdx = FindParamIndex(st.blendParamY);
            st.compiledOutgoingTransitions.clear();
            for (auto& bp : st.blendPoints) {
                bp.compiledClipIdx = FindClipIndex(bp.clipName);
            }
            if (st.kind == Anim2DSmStateKind::AnyState) {
                lay.compiledAnyStateIdx = si;
            }
        }
        // Resolve SubStateMachine entry & parent links
        for (auto& st : lay.states) {
            if (!st.subSmEntryState.empty()) {
                if (const auto it = stateByHash.find(HashName64(st.subSmEntryState)); it != stateByHash.end()) {
                    st.compiledSubSmEntryIdx = it->second;
                }
            }
            if (!st.parentSubSmName.empty()) {
                if (const auto it = stateByHash.find(HashName64(st.parentSubSmName)); it != stateByHash.end()) {
                    st.compiledParentSubSmIdx = it->second;
                }
            }
        }

        const auto entryIt = stateByHash.find(HashName64(lay.entryState));
        if (entryIt != stateByHash.end()) {
            lay.compiledEntryStateIdx = entryIt->second;
        } else {
            for (std::uint32_t si = 0u; si < static_cast<std::uint32_t>(lay.states.size()); ++si) {
                if (lay.states[si].kind == Anim2DSmStateKind::Clip ||
                    lay.states[si].kind == Anim2DSmStateKind::BlendSpace1D ||
                    lay.states[si].kind == Anim2DSmStateKind::BlendSpace2D ||
                    lay.states[si].kind == Anim2DSmStateKind::SubStateMachine ||
                    lay.states[si].kind == Anim2DSmStateKind::Empty) {
                    lay.compiledEntryStateIdx = si;
                    break;
                }
            }
        }

        for (std::uint32_t ti = 0u; ti < static_cast<std::uint32_t>(lay.transitions.size()); ++ti) {
            auto& tr = lay.transitions[ti];
            tr.compiledToSubSmExit = (tr.toState == "@Exit" || tr.toState == "Exit");
            const auto toIt = stateByHash.find(HashName64(tr.toState));
            tr.compiledToStateIdx = (toIt != stateByHash.end()) ? toIt->second : kInvalidIndex;
            for (auto& c : tr.conditions) {
                if (c.op == Anim2DCondOp::WindowActive) {
                    c.compiledWindowKind = WindowKindFromString(c.paramName);
                    c.compiledParamIdx = kInvalidIndex;
                } else {
                    c.compiledParamIdx = FindParamIndex(c.paramName);
                }
            }
            if (tr.fromState == "*" || tr.fromState == "AnyState") {
                lay.compiledAnyStateTransitions.push_back(ti);
                if (lay.compiledAnyStateIdx != kInvalidIndex && lay.compiledAnyStateIdx < lay.states.size()) {
                    lay.states[lay.compiledAnyStateIdx].compiledOutgoingTransitions.push_back(ti);
                }
            } else {
                const auto fromIt = stateByHash.find(HashName64(tr.fromState));
                if (fromIt != stateByHash.end()) {
                    lay.states[fromIt->second].compiledOutgoingTransitions.push_back(ti);
                }
            }
        }
        // Sort outgoing & AnyState transitions by descending priority (stable preserves declaration order)
        auto byPriorityDesc = [&](std::uint32_t a, std::uint32_t b) {
            return lay.transitions[a].priority > lay.transitions[b].priority;
        };
        std::stable_sort(lay.compiledAnyStateTransitions.begin(), lay.compiledAnyStateTransitions.end(), byPriorityDesc);
        for (auto& st : lay.states) {
            std::stable_sort(st.compiledOutgoingTransitions.begin(), st.compiledOutgoingTransitions.end(), byPriorityDesc);
        }
    }
}

std::uint32_t Anim2DControllerAsset::FindSlotIndex(std::string_view slotName) const noexcept {
    if (slotName.empty()) return kInvalidIndex;
    const auto it = slotIndexByHash.find(HashName64(slotName));
    return (it != slotIndexByHash.end()) ? it->second : kInvalidIndex;
}

std::uint32_t Anim2DControllerAsset::FindSkinIndex(std::string_view skinName) const noexcept {
    if (skinName.empty()) return kInvalidIndex;
    const auto it = skinIndexByHash.find(HashName64(skinName));
    return (it != skinIndexByHash.end()) ? it->second : kInvalidIndex;
}

std::uint32_t Anim2DControllerAsset::FindClipIndex(std::string_view clipName) const noexcept {
    if (clipName.empty()) return kInvalidIndex;
    const auto it = clipIndexByHash.find(HashName64(clipName));
    return (it != clipIndexByHash.end()) ? it->second : kInvalidIndex;
}

std::uint32_t Anim2DControllerAsset::FindParamIndex(std::string_view paramName) const noexcept {
    if (paramName.empty()) return kInvalidIndex;
    const auto it = paramIndexByHash.find(HashName64(paramName));
    return (it != paramIndexByHash.end()) ? it->second : kInvalidIndex;
}

bool Anim2DControllerAsset::LayerAffectsTrack(std::uint32_t layerIdx, std::string_view trackName) const noexcept {
    if (layerIdx >= layers.size()) return false;
    const auto& hashes = layers[layerIdx].compiledTrackMaskHashes;
    if (hashes.empty()) return true;
    return LayerAffectsTrackHash(layerIdx, HashName64(trackName));
}

bool Anim2DControllerAsset::LayerAffectsTrackHash(std::uint32_t layerIdx, std::uint64_t trackNameHash64) const noexcept {
    if (layerIdx >= layers.size()) return false;
    const auto& hashes = layers[layerIdx].compiledTrackMaskHashes;
    if (hashes.empty()) return true;
    return std::find(hashes.begin(), hashes.end(), trackNameHash64) != hashes.end();
}

// ============================================================================
// Parser (@aero-anim2d version=3)
// ============================================================================

bool Anim2DControllerAsset::ParseFromText(
    std::string_view text,
    Anim2DControllerAsset& outAsset,
    std::string* outError) {
    outAsset = Anim2DControllerAsset{};

    Anim2DClipDef* curClip = nullptr;
    Anim2DVisualTrackDef* curVisual = nullptr;
    Anim2DMountDef* curMount = nullptr;
    Anim2DAudioDef* curAudio = nullptr;
    Anim2DSkinDef* curSkin = nullptr;
    Anim2DSmLayerDef* curLayer = nullptr;
    Anim2DSmStateDef* curState = nullptr;
    bool inRootMotion = false;
    std::string curSubSmName;
    float curVisualStartSec = 0.0f;

    std::size_t lineNo = 0u;
    std::size_t pos = 0u;
    while (pos <= text.size()) {
        const std::size_t nl = text.find('\n', pos);
        const std::string_view rawLine = (nl == std::string_view::npos) ? text.substr(pos) : text.substr(pos, nl - pos);
        pos = (nl == std::string_view::npos) ? (text.size() + 1u) : (nl + 1u);
        ++lineNo;

        const ParsedLine pl = TokenizeLine(rawLine);
        if (pl.cmd.empty()) continue;

        if (pl.cmd == "@aero-anim2d") {
            std::int32_t ver = static_cast<std::int32_t>(kAnim2DFormatVersion);
            if (const auto* v = pl.Find("version")) (void)ParseInt(*v, ver);
            outAsset.formatVersion = static_cast<std::uint32_t>(std::max(1, ver));
            continue;
        }

        if (pl.cmd == "actor") {
            curClip = nullptr; curVisual = nullptr; curMount = nullptr; curAudio = nullptr;
            curSkin = nullptr; curLayer = nullptr; curState = nullptr;
            if (const auto* v = pl.Find("guid")) outAsset.guid = *v;
            if (const auto* v = pl.Find("name")) outAsset.name = *v;
            if (const auto* v = pl.Find("default_state")) outAsset.defaultState = *v;
            if (const auto* v = pl.FindAny("default_slot", "default_material")) outAsset.defaultSlot = *v;
            if (const auto* v = pl.Find("default_skin")) outAsset.defaultSkin = *v;
            if (const auto* v = pl.FindAny("script", "controller")) outAsset.controllerScript = *v;
            if (const auto* v = pl.Find("ppu")) (void)ParseFloat(*v, outAsset.pixelsPerUnit);
            if (const auto* v = pl.FindAny("fps", "default_fps")) (void)ParseFloat(*v, outAsset.defaultFps);
            if (const auto* v = pl.Find("ysort")) (void)ParseBool(*v, outAsset.ySortDefault);
            if (const auto* v = pl.Find("body_box")) {
                if (ParseVec2(*v, outAsset.bodyHalfW, outAsset.bodyHalfH)) outAsset.hasBodyBox = true;
            }
            if (const auto* v = pl.Find("body_offset")) {
                (void)ParseVec2(*v, outAsset.bodyOffsetX, outAsset.bodyOffsetY);
            }
            continue;
        }

        if (pl.cmd == "body_box") {
            outAsset.hasBodyBox = true;
            if (const auto* v = pl.Find("hw")) (void)ParseFloat(*v, outAsset.bodyHalfW);
            if (const auto* v = pl.Find("hh")) (void)ParseFloat(*v, outAsset.bodyHalfH);
            if (const auto* v = pl.FindAny("ox", "x")) (void)ParseFloat(*v, outAsset.bodyOffsetX);
            if (const auto* v = pl.FindAny("oy", "y")) (void)ParseFloat(*v, outAsset.bodyOffsetY);
            continue;
        }

        if (pl.cmd == "slot" || pl.cmd == "material") {
            Anim2DSlotDef s{};
            if (const auto* v = pl.Find("name")) s.name = *v;
            if (const auto* v = pl.FindAny("tex", "base")) s.baseColorPath = *v;
            if (const auto* v = pl.Find("normal")) s.normalMapPath = *v;
            if (const auto* v = pl.Find("emissive")) s.emissiveMapPath = *v;
            if (const auto* v = pl.Find("mask")) s.maskMapPath = *v;
            if (const auto* v = pl.Find("packed_maps")) (void)ParseBool(*v, s.packedSpriteMaps);
            if (const auto* v = pl.Find("lit2d")) (void)ParseBool(*v, s.lit2D);
            if (const auto* v = pl.Find("use_mask_tint")) (void)ParseBool(*v, s.useMaskTint);
            if (const auto* v = pl.Find("blend")) s.blendMode = BlendModeFromString(*v);
            outAsset.slots.push_back(std::move(s));
            continue;
        }

        if (pl.cmd == "skin") {
            Anim2DSkinDef sk{};
            if (const auto* v = pl.Find("name")) sk.name = *v;
            for (const auto& kv : pl.kvs) {
                if (kv.key == "name") continue;
                Anim2DSkinOverride ov{};
                ov.slotName = kv.key;
                ov.baseColorPath = kv.value;
                sk.overrides.push_back(std::move(ov));
            }
            outAsset.skins.push_back(std::move(sk));
            curSkin = &outAsset.skins.back();
            continue;
        }

        if ((pl.cmd == "skin_slot" || pl.cmd == "override") && curSkin) {
            Anim2DSkinOverride ov{};
            if (const auto* v = pl.Find("slot")) ov.slotName = *v;
            if (const auto* v = pl.FindAny("tex", "base")) ov.baseColorPath = *v;
            if (const auto* v = pl.Find("normal")) ov.normalMapPath = *v;
            if (const auto* v = pl.Find("emissive")) ov.emissiveMapPath = *v;
            if (const auto* v = pl.Find("tint")) {
                if (ParseHexColorRgba(*v, ov.tintR, ov.tintG, ov.tintB, ov.tintA)) ov.hasTint = true;
            }
            if (!ov.slotName.empty()) curSkin->overrides.push_back(std::move(ov));
            continue;
        }

        if (pl.cmd == "equip") {
            Anim2DEquipDef eq{};
            if (const auto* v = pl.FindAny("mount", "socket")) eq.mountName = *v;
            if (const auto* v = pl.FindAny("asset", "tex")) eq.assetPath = *v;
            if (const auto* v = pl.Find("slice")) eq.sliceName = *v;
            if (const auto* v = pl.Find("x")) (void)ParseFloat(*v, eq.offsetX);
            if (const auto* v = pl.Find("y")) (void)ParseFloat(*v, eq.offsetY);
            if (const auto* v = pl.Find("rot")) (void)ParseFloat(*v, eq.rotationDeg);
            if (const auto* v = pl.Find("order")) (void)ParseInt(*v, eq.sortingOrderOffset);
            if (const auto* v = pl.Find("visible")) (void)ParseBool(*v, eq.visible);
            if (!eq.mountName.empty()) outAsset.equips.push_back(std::move(eq));
            continue;
        }

        if (pl.cmd == "anim" || pl.cmd == "clip") {
            curVisual = nullptr; curMount = nullptr; curAudio = nullptr;
            curSkin = nullptr; curLayer = nullptr; curState = nullptr; inRootMotion = false;
            Anim2DClipDef c{};
            c.fps = outAsset.defaultFps;
            if (const auto* v = pl.Find("name")) c.name = *v;
            if (const auto* v = pl.Find("group")) c.groupName = *v;
            if (const auto* v = pl.FindAny("slot", "material")) c.defaultSlot = *v;
            if (const auto* v = pl.Find("dir_mode")) c.dirMode = DirectionModeFromString(*v);
            if (const auto* v = pl.Find("loop")) c.loopMode = LoopModeFromString(*v);
            if (const auto* v = pl.Find("fps")) (void)ParseFloat(*v, c.fps);
            if (const auto* v = pl.Find("duration")) (void)ParseFloat(*v, c.explicitDurationSec);
            outAsset.clips.push_back(std::move(c));
            curClip = &outAsset.clips.back();
            continue;
        }

        if (pl.cmd == "root_motion" && curClip) {
            curVisual = nullptr; curMount = nullptr; curAudio = nullptr;
            curClip->hasRootMotion = true;
            inRootMotion = true;
            continue;
        }

        if ((pl.cmd == "visual" || pl.cmd == "visual_track") && curClip) {
            curMount = nullptr; curAudio = nullptr; inRootMotion = false;
            curVisualStartSec = 0.0f;
            Anim2DVisualTrackDef vt{};
            if (const auto* v = pl.Find("name")) vt.name = *v;
            if (const auto* v = pl.FindAny("slot", "mat")) vt.slotName = *v;
            if (const auto* v = pl.Find("attach")) vt.attachMountName = *v;
            if (const auto* v = pl.Find("pattern")) vt.slicePattern = *v;
            if (const auto* v = pl.Find("order")) (void)ParseInt(*v, vt.sortingOrderOffset);
            if (const auto* v = pl.Find("blend")) vt.blendMode = BlendModeFromString(*v);
            if (const auto* v = pl.Find("start")) (void)ParseFloat(*v, curVisualStartSec);
            if (const auto* v = pl.Find("tint")) {
                float a = 1.0f;
                if (ParseHexColorRgba(*v, vt.tintR, vt.tintG, vt.tintB, a)) {
                    vt.opacity = a;
                }
            }
            if (const auto* v = pl.Find("opacity")) (void)ParseFloat(*v, vt.opacity);
            if (const auto* v = pl.Find("emissive")) (void)ParseFloat(*v, vt.emissiveIntensity);
            if (const auto* v = pl.Find("visible")) (void)ParseBool(*v, vt.visible);
            if (const auto* v = pl.Find("locked")) (void)ParseBool(*v, vt.locked);
            if (const auto* v = pl.Find("inherit_flipx")) (void)ParseBool(*v, vt.inheritFlipX);

            // Inline compact frames="slice0:0.08,slice1:0.08" or frames="4" (with pattern)
            if (const auto* v = pl.Find("frames")) {
                const float defaultDur = 1.0f / std::max(0.1f, curClip->fps);
                std::int32_t frameCountOnly = 0;
                if (ParseInt(*v, frameCountOnly) && frameCountOnly > 0) {
                    float tCursor = std::max(0.0f, curVisualStartSec);
                    for (std::int32_t fi = 0; fi < frameCountOnly; ++fi) {
                        Anim2DVisualFrameDef vf{};
                        vf.startTimeSec = tCursor;
                        vf.durationSec = defaultDur;
                        tCursor += defaultDur;
                        vt.frames.push_back(std::move(vf));
                    }
                } else {
                    float tCursor = std::max(0.0f, curVisualStartSec);
                    for (const auto& item : SplitCsv(*v)) {
                        Anim2DVisualFrameDef vf{};
                        vf.startTimeSec = tCursor;
                        vf.durationSec = defaultDur;
                        const std::size_t colon = item.rfind(':');
                        float parsedDur = 0.0f;
                        if (colon != std::string::npos && ParseFloat(std::string_view(item).substr(colon + 1u), parsedDur) && parsedDur > 1e-4f) {
                            vf.sliceName = item.substr(0u, colon);
                            vf.durationSec = parsedDur;
                        } else {
                            vf.sliceName = item;
                        }
                        tCursor += vf.durationSec;
                        vt.frames.push_back(std::move(vf));
                    }
                }
            }
            curClip->visualTracks.push_back(std::move(vt));
            curVisual = &curClip->visualTracks.back();
            continue;
        }

        if ((pl.cmd == "vframe" || pl.cmd == "frame") && curVisual) {
            Anim2DVisualFrameDef vf{};
            vf.durationSec = 1.0f / std::max(0.1f, curClip ? curClip->fps : outAsset.defaultFps);
            if (!curVisual->frames.empty()) {
                const auto& prev = curVisual->frames.back();
                vf.startTimeSec = prev.startTimeSec + prev.durationSec;
            } else {
                vf.startTimeSec = std::max(0.0f, curVisualStartSec);
            }
            if (const auto* v = pl.Find("start")) (void)ParseFloat(*v, vf.startTimeSec);
            if (const auto* v = pl.Find("dur")) (void)ParseFloat(*v, vf.durationSec);
            if (const auto* v = pl.Find("slice")) vf.sliceName = *v;
            if (const auto* v = pl.Find("tex")) vf.texturePath = *v;
            if (const auto* v = pl.Find("x")) (void)ParseFloat(*v, vf.x);
            if (const auto* v = pl.Find("y")) (void)ParseFloat(*v, vf.y);
            if (const auto* v = pl.Find("rot")) (void)ParseFloat(*v, vf.rotationDeg);
            if (const auto* v = pl.Find("px")) (void)ParseFloat(*v, vf.pivotX);
            if (const auto* v = pl.Find("py")) (void)ParseFloat(*v, vf.pivotY);
            if (const auto* v = pl.Find("w")) (void)ParseFloat(*v, vf.worldWidth);
            if (const auto* v = pl.Find("h")) (void)ParseFloat(*v, vf.worldHeight);
            if (const auto* v = pl.FindAny("flip_x", "flipx")) (void)ParseBool(*v, vf.flipX);
            if (const auto* v = pl.FindAny("flip_y", "flipy")) (void)ParseBool(*v, vf.flipY);
            curVisual->frames.push_back(std::move(vf));
            continue;
        }

        if (pl.cmd == "vdir" && curVisual) {
            Anim2DVisualDirOverride ov{};
            if (const auto* v = pl.Find("dir")) (void)ParseInt(*v, ov.dirIndex);
            if (const auto* v = pl.Find("frame")) (void)ParseInt(*v, ov.frameIndex);
            if (const auto* v = pl.Find("slice")) ov.sliceName = *v;
            if (const auto* v = pl.Find("x")) { if (ParseFloat(*v, ov.x)) ov.hasOffset = true; }
            if (const auto* v = pl.Find("y")) { if (ParseFloat(*v, ov.y)) ov.hasOffset = true; }
            if (const auto* v = pl.Find("rot")) { if (ParseFloat(*v, ov.rotationDeg)) ov.hasRot = true; }
            if (const auto* v = pl.Find("order")) { if (ParseInt(*v, ov.sortingOrderOffset)) ov.hasOrder = true; }
            if (const auto* v = pl.Find("visible")) { if (ParseBool(*v, ov.visible)) ov.hasVisible = true; }
            curVisual->dirOverrides.push_back(std::move(ov));
            continue;
        }

        if (pl.cmd == "vkey" && curVisual) {
            curVisual->keyframes.push_back(ParseTrackKeyframe(pl));
            continue;
        }

        if (pl.cmd == "curve" && curClip) {
            Anim2DCurveTrack ct{};
            if (const auto* ch = pl.Find("channel")) ct.channel = CurveChannelFromString(*ch);
            if (const auto* ks = pl.Find("keys")) ParseCurveKeysSpec(*ks, ct.keys);
            if (!ct.keys.empty()) {
                if (inRootMotion || ct.channel == Anim2DCurveChannel::RootX || ct.channel == Anim2DCurveChannel::RootY) {
                    curClip->hasRootMotion = true;
                    curClip->rootMotionCurves.push_back(std::move(ct));
                } else if (curVisual) {
                    curVisual->curves.push_back(std::move(ct));
                } else if (curMount) {
                    curMount->curves.push_back(std::move(ct));
                } else if (curAudio) {
                    curAudio->curves.push_back(std::move(ct));
                }
            }
            continue;
        }

        if (pl.cmd == "mount" && curClip) {
            curVisual = nullptr; curAudio = nullptr; inRootMotion = false;
            Anim2DMountDef m{};
            if (const auto* v = pl.Find("name")) m.name = *v;
            if (const auto* v = pl.Find("kind")) m.kind = MountKindFromString(*v);
            if (const auto* v = pl.Find("shape")) m.shape = ColliderShapeFromString(*v);
            if (const auto* v = pl.Find("attach")) m.attachMountName = *v;
            if (const auto* v = pl.Find("mask")) { std::int32_t iv = 1; if (ParseInt(*v, iv)) m.layerMask = static_cast<std::uint16_t>(iv); }
            if (const auto* v = pl.Find("x")) (void)ParseFloat(*v, m.x);
            if (const auto* v = pl.Find("y")) (void)ParseFloat(*v, m.y);
            if (const auto* v = pl.Find("hw")) (void)ParseFloat(*v, m.halfW);
            if (const auto* v = pl.Find("hh")) (void)ParseFloat(*v, m.halfH);
            if (const auto* v = pl.Find("rot")) (void)ParseFloat(*v, m.rotationDeg);
            if (const auto* v = pl.Find("start")) (void)ParseFloat(*v, m.startTimeSec);
            if (const auto* v = pl.Find("end")) (void)ParseFloat(*v, m.endTimeSec);
            if (const auto* v = pl.Find("order")) (void)ParseInt(*v, m.sortingOrderOffset);
            if (const auto* v = pl.Find("visible")) (void)ParseBool(*v, m.visible);
            if (const auto* v = pl.Find("locked")) (void)ParseBool(*v, m.locked);
            if (const auto* v = pl.Find("inherit_flipx")) (void)ParseBool(*v, m.inheritFlipX);
            if (const auto* v = pl.Find("by_dir")) (void)ParseBool(*v, m.byDir);
            if (const auto* v = pl.Find("damage_tag")) m.damageTag = *v;
            if (const auto* v = pl.Find("hit_group")) (void)ParseInt(*v, m.hitGroup);
            if (const auto* v = pl.Find("hitstop")) (void)ParseInt(*v, m.hitstopTicks);
            if (const auto* v = pl.Find("knockback")) (void)ParseVec2(*v, m.knockbackX, m.knockbackY);
            curClip->mounts.push_back(std::move(m));
            curMount = &curClip->mounts.back();
            continue;
        }

        if ((pl.cmd == "mdir" || pl.cmd == "dir_key") && curMount) {
            Anim2DMountDirKey dk{};
            if (const auto* v = pl.Find("dir")) (void)ParseInt(*v, dk.dirIndex);
            if (const auto* v = pl.Find("x")) (void)ParseFloat(*v, dk.x);
            if (const auto* v = pl.Find("y")) (void)ParseFloat(*v, dk.y);
            if (const auto* v = pl.Find("rot")) (void)ParseFloat(*v, dk.rotationDeg);
            if (const auto* v = pl.Find("hw")) (void)ParseFloat(*v, dk.halfW);
            if (const auto* v = pl.Find("hh")) (void)ParseFloat(*v, dk.halfH);
            if (const auto* v = pl.Find("order")) { if (ParseInt(*v, dk.sortingOrderOffset)) dk.hasOrder = true; }
            if (const auto* v = pl.Find("visible")) (void)ParseBool(*v, dk.visible);
            curMount->byDir = true;
            curMount->dirKeys.push_back(std::move(dk));
            continue;
        }

        if (pl.cmd == "mkey" && curMount) {
            curMount->keyframes.push_back(ParseTrackKeyframe(pl));
            continue;
        }

        if (pl.cmd == "audio" && curClip) {
            curVisual = nullptr; curMount = nullptr; inRootMotion = false;
            Anim2DAudioDef a{};
            if (const auto* v = pl.Find("name")) a.name = *v;
            if (const auto* v = pl.FindAny("clip", "path")) a.audioPath = *v;
            if (a.name.empty() && !a.audioPath.empty()) a.name = a.audioPath;
            if (const auto* v = pl.Find("time")) (void)ParseFloat(*v, a.timeSec);
            if (const auto* v = pl.Find("dur")) (void)ParseFloat(*v, a.durationSec);
            if (const auto* v = pl.Find("vol")) (void)ParseFloat(*v, a.volume);
            if (const auto* v = pl.Find("pitch")) (void)ParseFloat(*v, a.pitch);
            if (const auto* v = pl.Find("visible")) (void)ParseBool(*v, a.visible);
            if (const auto* v = pl.Find("locked")) (void)ParseBool(*v, a.locked);
            curClip->audios.push_back(std::move(a));
            curAudio = &curClip->audios.back();
            continue;
        }

        if (pl.cmd == "akey" && curAudio) {
            curAudio->keyframes.push_back(ParseTrackKeyframe(pl));
            continue;
        }

        if (pl.cmd == "event" && curClip) {
            curVisual = nullptr; curMount = nullptr; curAudio = nullptr;
            Anim2DEventKey ev{};
            if (const auto* v = pl.Find("name")) ev.name = *v;
            if (const auto* v = pl.Find("call")) ev.callMethod = *v;
            if (const auto* v = pl.Find("time")) (void)ParseFloat(*v, ev.timeSec);
            if (const auto* v = pl.Find("int")) (void)ParseInt(*v, ev.intArg);
            if (const auto* v = pl.Find("float")) (void)ParseFloat(*v, ev.floatArg);
            if (const auto* v = pl.Find("str")) ev.stringArg = *v;
            if (const auto* v = pl.Find("spawn")) ev.spawnAsset = *v;
            if (const auto* v = pl.Find("mount")) ev.spawnMount = *v;
            if (const auto* v = pl.Find("visible")) (void)ParseBool(*v, ev.visible);
            if (const auto* v = pl.Find("locked")) (void)ParseBool(*v, ev.locked);
            curClip->events.push_back(std::move(ev));
            continue;
        }

        if (pl.cmd == "window" && curClip) {
            curVisual = nullptr; curMount = nullptr; curAudio = nullptr;
            Anim2DWindowDef w{};
            if (const auto* v = pl.Find("name")) w.name = *v;
            if (const auto* v = pl.Find("kind")) w.kind = WindowKindFromString(*v);
            if (const auto* v = pl.Find("tag")) w.tag = *v;
            if (const auto* v = pl.Find("start")) (void)ParseFloat(*v, w.startTimeSec);
            if (const auto* v = pl.Find("end")) (void)ParseFloat(*v, w.endTimeSec);
            if (const auto* v = pl.Find("visible")) (void)ParseBool(*v, w.visible);
            if (const auto* v = pl.Find("locked")) (void)ParseBool(*v, w.locked);
            curClip->windows.push_back(std::move(w));
            continue;
        }

        if (pl.cmd == "param") {
            Anim2DSmParamDef p{};
            if (const auto* v = pl.Find("name")) p.name = *v;
            if (const auto* v = pl.Find("kind")) p.kind = ParamKindFromString(*v);
            if (const auto* v = pl.Find("default")) {
                bool bv = false;
                if (ParseBool(*v, bv)) p.defaultValue = bv ? 1.0f : 0.0f;
                else (void)ParseFloat(*v, p.defaultValue);
            }
            if (const auto* v = pl.FindAny("buffer_sec", "buffer")) {
                float bs = p.triggerBufferSec;
                if (ParseFloat(*v, bs)) p.triggerBufferSec = std::max(0.0f, bs);
            }
            if (!p.name.empty()) outAsset.params.push_back(std::move(p));
            continue;
        }

        if (pl.cmd == "layer") {
            curClip = nullptr; curVisual = nullptr; curMount = nullptr; curAudio = nullptr; curState = nullptr;
            inRootMotion = false; curSubSmName.clear();
            Anim2DSmLayerDef lay{};
            if (const auto* v = pl.Find("name")) lay.name = *v;
            if (const auto* v = pl.Find("entry")) lay.entryState = *v;
            if (const auto* v = pl.Find("weight")) (void)ParseFloat(*v, lay.defaultWeight);
            if (const auto* v = pl.Find("enabled")) (void)ParseBool(*v, lay.enabled);
            if (const auto* v = pl.Find("blend")) lay.blendMode = LayerBlendModeFromString(*v);
            if (const auto* v = pl.Find("track_mask")) lay.trackMask = SplitCsv(*v);
            outAsset.layers.push_back(std::move(lay));
            curLayer = &outAsset.layers.back();
            continue;
        }

        if (pl.cmd == "subsm" && curLayer) {
            Anim2DSmStateDef st{};
            st.kind = Anim2DSmStateKind::SubStateMachine;
            if (const auto* v = pl.Find("name")) st.name = *v;
            if (const auto* v = pl.Find("entry")) st.subSmEntryState = *v;
            if (const auto* v = pl.Find("pos")) (void)ParseVec2(*v, st.editorX, st.editorY);
            curSubSmName = st.name;
            curLayer->states.push_back(std::move(st));
            curState = &curLayer->states.back();
            continue;
        }

        if (pl.cmd == "end_subsm") {
            curSubSmName.clear();
            continue;
        }

        if (pl.cmd == "state" && curLayer) {
            Anim2DSmStateDef st{};
            if (const auto* v = pl.Find("name")) st.name = *v;
            if (const auto* v = pl.Find("group")) st.groupName = *v;
            if (const auto* v = pl.Find("kind")) st.kind = StateKindFromString(*v);
            if (const auto* v = pl.FindAny("anim", "clip")) st.clipName = *v;
            if (const auto* v = pl.Find("pos")) (void)ParseVec2(*v, st.editorX, st.editorY);
            if (const auto* v = pl.Find("speed")) (void)ParseFloat(*v, st.speedMultiplier);
            if (const auto* v = pl.Find("speed_param")) st.speedParamName = *v;
            if (const auto* v = pl.Find("entry")) st.subSmEntryState = *v;
            if (const auto* v = pl.Find("parent_subsm")) st.parentSubSmName = *v;
            else if (!curSubSmName.empty()) st.parentSubSmName = curSubSmName;
            if (const auto* v = pl.Find("param_x")) st.blendParamX = *v;
            if (const auto* v = pl.Find("param_y")) st.blendParamY = *v;
            curLayer->states.push_back(std::move(st));
            curState = &curLayer->states.back();
            continue;
        }

        if ((pl.cmd == "blend_point" || pl.cmd == "point") && curState) {
            Anim2DBlendPoint2D bp{};
            if (const auto* v = pl.FindAny("anim", "clip")) bp.clipName = *v;
            if (const auto* v = pl.Find("x")) (void)ParseFloat(*v, bp.x);
            if (const auto* v = pl.Find("y")) (void)ParseFloat(*v, bp.y);
            if (const auto* v = pl.FindAny("flip_x", "flipx")) (void)ParseBool(*v, bp.flipX);
            curState->blendPoints.push_back(std::move(bp));
            continue;
        }

        if (pl.cmd == "transition" && curLayer) {
            Anim2DSmTransitionDef tr{};
            if (const auto* v = pl.Find("from")) tr.fromState = *v;
            if (const auto* v = pl.Find("to")) tr.toState = *v;
            if (const auto* v = pl.FindAny("fade", "dur")) (void)ParseFloat(*v, tr.durationSec);
            if (const auto* v = pl.Find("exit_time")) {
                if (ParseFloat(*v, tr.exitTimeNormalized)) tr.hasExitTime = true;
            }
            if (const auto* v = pl.Find("has_exit")) (void)ParseBool(*v, tr.hasExitTime);
            if (const auto* v = pl.Find("can_interrupt")) (void)ParseBool(*v, tr.canInterrupt);
            if (const auto* v = pl.Find("priority")) (void)ParseInt(*v, tr.priority);
            if (const auto* v = pl.Find("interrupt")) tr.interruptSource = InterruptSourceFromString(*v);
            if (const auto* v = pl.FindAny("when", "cond")) ParseCondExpr(*v, tr.conditions);
            curLayer->transitions.push_back(std::move(tr));
            continue;
        }
    }

    if (outAsset.name.empty()) {
        if (outError) *outError = "Anim2D asset missing actor name (line " + std::to_string(lineNo) + ")";
        return false;
    }

    outAsset.MigrateLegacyKeyframesToCurves();
    outAsset.RebuildLookup();
    return true;
}

bool Anim2DControllerAsset::LoadFromFile(
    const std::filesystem::path& filePath,
    Anim2DControllerAsset& outAsset,
    std::string* outError) {
    std::ifstream ifs(filePath, std::ios::binary);
    if (!ifs.is_open()) {
        if (outError) *outError = "Failed to open Anim2D file: " + filePath.string();
        return false;
    }
    std::ostringstream ss;
    ss << ifs.rdbuf();
    return ParseFromText(ss.str(), outAsset, outError);
}

// ============================================================================
// Serializer (@aero-anim2d version=3)
// ============================================================================

std::string Anim2DControllerAsset::SerializeToText() const {
    std::ostringstream os;
    os << "@aero-anim2d version=" << kAnim2DFormatVersion << "\n";
    os << "actor name=" << Quote(name);
    if (!guid.empty()) os << " guid=" << Quote(guid);
    if (!defaultState.empty()) os << " default_state=" << Quote(defaultState);
    if (!defaultSlot.empty()) os << " default_slot=" << Quote(defaultSlot);
    if (!defaultSkin.empty()) os << " default_skin=" << Quote(defaultSkin);
    if (!controllerScript.empty()) os << " script=" << Quote(controllerScript);
    os << " ppu=" << FormatFloat(pixelsPerUnit)
       << " fps=" << FormatFloat(defaultFps)
       << " ysort=" << (ySortDefault ? "true" : "false");
    if (hasBodyBox) {
        os << " body_box=" << FormatFloat(bodyHalfW) << "," << FormatFloat(bodyHalfH);
        if (std::fabs(bodyOffsetX) > 1e-5f || std::fabs(bodyOffsetY) > 1e-5f) {
            os << " body_offset=" << FormatFloat(bodyOffsetX) << "," << FormatFloat(bodyOffsetY);
        }
    }
    os << "\n";

    for (const auto& s : slots) {
        os << "slot name=" << Quote(s.name) << " tex=" << Quote(s.baseColorPath);
        if (!s.normalMapPath.empty()) os << " normal=" << Quote(s.normalMapPath);
        if (!s.emissiveMapPath.empty()) os << " emissive=" << Quote(s.emissiveMapPath);
        if (!s.maskMapPath.empty()) os << " mask=" << Quote(s.maskMapPath);
        if (s.packedSpriteMaps) os << " packed_maps=true";
        os << " lit2d=" << (s.lit2D ? "true" : "false");
        if (s.useMaskTint) os << " use_mask_tint=true";
        os << " blend=" << BlendModeToString(s.blendMode) << "\n";
    }

    for (const auto& sk : skins) {
        os << "skin name=" << Quote(sk.name) << "\n";
        for (const auto& ov : sk.overrides) {
            os << "  override slot=" << Quote(ov.slotName) << " tex=" << Quote(ov.baseColorPath);
            if (!ov.normalMapPath.empty()) os << " normal=" << Quote(ov.normalMapPath);
            if (!ov.emissiveMapPath.empty()) os << " emissive=" << Quote(ov.emissiveMapPath);
            if (ov.hasTint) os << " tint=" << FormatHexColorRgba(ov.tintR, ov.tintG, ov.tintB, ov.tintA);
            os << "\n";
        }
    }

    for (const auto& eq : equips) {
        os << "equip mount=" << Quote(eq.mountName) << " asset=" << Quote(eq.assetPath);
        if (!eq.sliceName.empty()) os << " slice=" << Quote(eq.sliceName);
        if (std::fabs(eq.offsetX) > 1e-5f) os << " x=" << FormatFloat(eq.offsetX);
        if (std::fabs(eq.offsetY) > 1e-5f) os << " y=" << FormatFloat(eq.offsetY);
        if (std::fabs(eq.rotationDeg) > 1e-4f) os << " rot=" << FormatFloat(eq.rotationDeg);
        if (eq.sortingOrderOffset != 1) os << " order=" << eq.sortingOrderOffset;
        if (!eq.visible) os << " visible=false";
        os << "\n";
    }

    for (const auto& clip : clips) {
        os << "\nanim name=" << Quote(clip.name);
        if (!clip.groupName.empty()) os << " group=" << Quote(clip.groupName);
        if (!clip.defaultSlot.empty()) os << " slot=" << Quote(clip.defaultSlot);
        os << " dir_mode=" << DirectionModeToString(clip.dirMode)
           << " loop=" << LoopModeToString(clip.loopMode)
           << " fps=" << FormatFloat(clip.fps);
        if (clip.explicitDurationSec > 1e-4f) os << " duration=" << FormatFloat(clip.explicitDurationSec);
        os << "\n";

        if (clip.hasRootMotion && !clip.rootMotionCurves.empty()) {
            os << "  root_motion\n";
            AppendCurves(os, "    ", clip.rootMotionCurves);
        }

        for (const auto& vt : clip.visualTracks) {
            os << "  visual name=" << Quote(vt.name);
            if (!vt.slotName.empty()) os << " slot=" << Quote(vt.slotName);
            if (!vt.attachMountName.empty()) os << " attach=" << Quote(vt.attachMountName);
            if (!vt.slicePattern.empty()) os << " pattern=" << Quote(vt.slicePattern);
            os << " order=" << vt.sortingOrderOffset
               << " blend=" << BlendModeToString(vt.blendMode);
            if (std::fabs(vt.tintR - 1.0f) > 1e-3f || std::fabs(vt.tintG - 1.0f) > 1e-3f ||
                std::fabs(vt.tintB - 1.0f) > 1e-3f || std::fabs(vt.opacity - 1.0f) > 1e-3f) {
                os << " tint=" << FormatHexColorRgba(vt.tintR, vt.tintG, vt.tintB, vt.opacity);
            }
            if (std::fabs(vt.emissiveIntensity - 1.0f) > 1e-3f) {
                os << " emissive=" << FormatFloat(vt.emissiveIntensity);
            }
            if (!vt.visible) os << " visible=false";
            if (vt.locked) os << " locked=true";
            if (!vt.inheritFlipX) os << " inherit_flipx=false";
            os << "\n";
            for (const auto& vf : vt.frames) {
                os << "    vframe start=" << FormatFloat(vf.startTimeSec)
                   << " dur=" << FormatFloat(vf.durationSec);
                if (!vf.sliceName.empty()) os << " slice=" << Quote(vf.sliceName);
                if (!vf.texturePath.empty()) os << " tex=" << Quote(vf.texturePath);
                if (std::fabs(vf.x) > 1e-5f) os << " x=" << FormatFloat(vf.x);
                if (std::fabs(vf.y) > 1e-5f) os << " y=" << FormatFloat(vf.y);
                if (std::fabs(vf.rotationDeg) > 1e-4f) os << " rot=" << FormatFloat(vf.rotationDeg);
                if (std::fabs(vf.pivotX - 0.5f) > 1e-4f) os << " px=" << FormatFloat(vf.pivotX);
                if (std::fabs(vf.pivotY - 0.5f) > 1e-4f) os << " py=" << FormatFloat(vf.pivotY);
                if (vf.worldWidth > 1e-4f) os << " w=" << FormatFloat(vf.worldWidth);
                if (vf.worldHeight > 1e-4f) os << " h=" << FormatFloat(vf.worldHeight);
                if (vf.flipX) os << " flip_x=true";
                if (vf.flipY) os << " flip_y=true";
                os << "\n";
            }
            for (const auto& ov : vt.dirOverrides) {
                os << "    vdir dir=" << ov.dirIndex;
                if (ov.frameIndex >= 0) os << " frame=" << ov.frameIndex;
                if (!ov.sliceName.empty()) os << " slice=" << Quote(ov.sliceName);
                if (ov.hasOffset) os << " x=" << FormatFloat(ov.x) << " y=" << FormatFloat(ov.y);
                if (ov.hasRot) os << " rot=" << FormatFloat(ov.rotationDeg);
                if (ov.hasOrder) os << " order=" << ov.sortingOrderOffset;
                if (ov.hasVisible) os << " visible=" << (ov.visible ? "true" : "false");
                os << "\n";
            }
            for (const auto& kf : vt.keyframes) AppendTrackKeyframe(os, "vkey", kf);
            AppendCurves(os, "    ", vt.curves);
        }

        for (const auto& m : clip.mounts) {
            os << "  mount name=" << Quote(m.name)
               << " kind=" << MountKindToString(m.kind);
            if (m.kind != Anim2DMountKind::AnchorPoint) {
                os << " shape=" << ColliderShapeToString(m.shape)
                   << " hw=" << FormatFloat(m.halfW)
                   << " hh=" << FormatFloat(m.halfH);
                if (m.layerMask != 1u) os << " mask=" << m.layerMask;
            }
            if (!m.attachMountName.empty()) os << " attach=" << Quote(m.attachMountName);
            if (std::fabs(m.x) > 1e-5f) os << " x=" << FormatFloat(m.x);
            if (std::fabs(m.y) > 1e-5f) os << " y=" << FormatFloat(m.y);
            if (std::fabs(m.rotationDeg) > 1e-4f) os << " rot=" << FormatFloat(m.rotationDeg);
            if (m.startTimeSec > 1e-5f || m.endTimeSec >= 0.0f) {
                os << " start=" << FormatFloat(m.startTimeSec) << " end=" << FormatFloat(m.endTimeSec);
            }
            if (m.sortingOrderOffset != 0) os << " order=" << m.sortingOrderOffset;
            if (!m.visible) os << " visible=false";
            if (m.locked) os << " locked=true";
            if (!m.inheritFlipX) os << " inherit_flipx=false";
            if (m.byDir) os << " by_dir=true";
            if (!m.damageTag.empty()) os << " damage_tag=" << Quote(m.damageTag);
            if (m.hitGroup != 0) os << " hit_group=" << m.hitGroup;
            if (m.hitstopTicks != 0) os << " hitstop=" << m.hitstopTicks;
            if (std::fabs(m.knockbackX) > 1e-4f || std::fabs(m.knockbackY) > 1e-4f) {
                os << " knockback=" << FormatFloat(m.knockbackX) << "," << FormatFloat(m.knockbackY);
            }
            os << "\n";
            for (const auto& dk : m.dirKeys) {
                os << "    mdir dir=" << dk.dirIndex
                   << " x=" << FormatFloat(dk.x)
                   << " y=" << FormatFloat(dk.y);
                if (std::fabs(dk.rotationDeg) > 1e-4f) os << " rot=" << FormatFloat(dk.rotationDeg);
                if (dk.halfW > 1e-4f) os << " hw=" << FormatFloat(dk.halfW);
                if (dk.halfH > 1e-4f) os << " hh=" << FormatFloat(dk.halfH);
                if (dk.hasOrder) os << " order=" << dk.sortingOrderOffset;
                if (!dk.visible) os << " visible=false";
                os << "\n";
            }
            for (const auto& kf : m.keyframes) AppendTrackKeyframe(os, "mkey", kf);
            AppendCurves(os, "    ", m.curves);
        }

        for (const auto& a : clip.audios) {
            os << "  audio name=" << Quote(a.name)
               << " clip=" << Quote(a.audioPath)
               << " time=" << FormatFloat(a.timeSec)
               << " dur=" << FormatFloat(a.durationSec)
               << " vol=" << FormatFloat(a.volume);
            if (std::fabs(a.pitch - 1.0f) > 1e-3f) os << " pitch=" << FormatFloat(a.pitch);
            if (!a.visible) os << " visible=false";
            if (a.locked) os << " locked=true";
            os << "\n";
            for (const auto& kf : a.keyframes) AppendTrackKeyframe(os, "akey", kf);
            AppendCurves(os, "    ", a.curves);
        }

        for (const auto& ev : clip.events) {
            os << "  event name=" << Quote(ev.name) << " time=" << FormatFloat(ev.timeSec);
            if (!ev.callMethod.empty()) os << " call=" << Quote(ev.callMethod);
            if (ev.intArg != 0) os << " int=" << ev.intArg;
            if (std::fabs(ev.floatArg) > 1e-5f) os << " float=" << FormatFloat(ev.floatArg);
            if (!ev.stringArg.empty()) os << " str=" << Quote(ev.stringArg);
            if (!ev.spawnAsset.empty()) os << " spawn=" << Quote(ev.spawnAsset);
            if (!ev.spawnMount.empty()) os << " mount=" << Quote(ev.spawnMount);
            if (!ev.visible) os << " visible=false";
            if (ev.locked) os << " locked=true";
            os << "\n";
        }

        for (const auto& w : clip.windows) {
            os << "  window name=" << Quote(w.name)
               << " kind=" << WindowKindToString(w.kind);
            if (!w.tag.empty()) os << " tag=" << Quote(w.tag);
            os << " start=" << FormatFloat(w.startTimeSec)
               << " end=" << FormatFloat(w.endTimeSec);
            if (!w.visible) os << " visible=false";
            if (w.locked) os << " locked=true";
            os << "\n";
        }
    }

    if (!params.empty() || !layers.empty()) os << "\n";
    for (const auto& p : params) {
        os << "param name=" << Quote(p.name)
           << " kind=" << ParamKindToString(p.kind)
           << " default=" << FormatFloat(p.defaultValue);
        if (p.kind == Anim2DParamKind::Trigger && std::fabs(p.triggerBufferSec - 0.12f) > 1e-4f) {
            os << " buffer_sec=" << FormatFloat(p.triggerBufferSec);
        }
        os << "\n";
    }

    for (const auto& lay : layers) {
        os << "layer name=" << Quote(lay.name)
           << " entry=" << Quote(lay.entryState)
           << " weight=" << FormatFloat(lay.defaultWeight)
           << " enabled=" << (lay.enabled ? "true" : "false")
           << " blend=" << LayerBlendModeToString(lay.blendMode);
        if (!lay.trackMask.empty()) {
            std::string maskCsv;
            for (std::size_t i = 0u; i < lay.trackMask.size(); ++i) {
                if (i > 0u) maskCsv += ",";
                maskCsv += lay.trackMask[i];
            }
            os << " track_mask=" << Quote(maskCsv);
        }
        os << "\n";

        for (const auto& st : lay.states) {
            os << "  state name=" << Quote(st.name)
               << " kind=" << StateKindToString(st.kind);
            if (!st.groupName.empty()) os << " group=" << Quote(st.groupName);
            if (!st.clipName.empty()) os << " anim=" << Quote(st.clipName);
            if (std::fabs(st.speedMultiplier - 1.0f) > 1e-3f) os << " speed=" << FormatFloat(st.speedMultiplier);
            if (!st.speedParamName.empty()) os << " speed_param=" << Quote(st.speedParamName);
            if (!st.subSmEntryState.empty()) os << " entry=" << Quote(st.subSmEntryState);
            if (!st.parentSubSmName.empty()) os << " parent_subsm=" << Quote(st.parentSubSmName);
            os << " pos=" << FormatFloat(st.editorX) << "," << FormatFloat(st.editorY);
            if (st.kind == Anim2DSmStateKind::BlendSpace2D || st.kind == Anim2DSmStateKind::BlendSpace1D) {
                os << " param_x=" << Quote(st.blendParamX);
                if (st.kind == Anim2DSmStateKind::BlendSpace2D) os << " param_y=" << Quote(st.blendParamY);
            }
            os << "\n";
            for (const auto& bp : st.blendPoints) {
                os << "    blend_point anim=" << Quote(bp.clipName)
                   << " x=" << FormatFloat(bp.x)
                   << " y=" << FormatFloat(bp.y);
                if (bp.flipX) os << " flip_x=true";
                os << "\n";
            }
        }

        for (const auto& tr : lay.transitions) {
            os << "  transition from=" << Quote(tr.fromState)
               << " to=" << Quote(tr.toState);
            if (tr.durationSec > 1e-5f) os << " fade=" << FormatFloat(tr.durationSec);
            if (tr.priority != 0) os << " priority=" << tr.priority;
            if (tr.interruptSource != Anim2DInterruptSource::None) {
                os << " interrupt=" << InterruptSourceToString(tr.interruptSource);
            }
            if (tr.hasExitTime) {
                os << " has_exit=true exit_time=" << FormatFloat(tr.exitTimeNormalized);
            }
            if (!tr.canInterrupt) os << " can_interrupt=false";
            if (!tr.conditions.empty()) {
                os << " when=" << Quote(FormatCondList(tr.conditions));
            }
            os << "\n";
        }
    }

    return os.str();
}

bool Anim2DControllerAsset::SaveToFile(
    const std::filesystem::path& filePath,
    std::string* outError) const {
    std::ofstream ofs(filePath, std::ios::binary | std::ios::trunc);
    if (!ofs.is_open()) {
        if (outError) *outError = "Failed to save Anim2D file: " + filePath.string();
        return false;
    }
    const std::string text = SerializeToText();
    ofs.write(text.data(), static_cast<std::streamsize>(text.size()));
    return ofs.good();
}

} // namespace aero_engine::anim2d
