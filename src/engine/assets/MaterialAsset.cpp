#include "aero_engine/assets/MaterialAsset.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <vector>

namespace aero_engine {

namespace {

[[nodiscard]] std::string_view TrimMat(std::string_view s) noexcept {
    while (!s.empty() && (s.front() == ' ' || s.front() == '\t' || s.front() == '\r' || s.front() == '\n')) {
        s.remove_prefix(1);
    }
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r' || s.back() == '\n')) {
        s.remove_suffix(1);
    }
    return s;
}

[[nodiscard]] std::string EscapeMatStr(std::string_view s) {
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

[[nodiscard]] bool UnescapeMatStr(std::string_view s, std::string& out) {
    s = TrimMat(s);
    if (s.size() < 2u || s.front() != '"' || s.back() != '"') return false;
    out.clear();
    out.reserve(s.size() - 2u);
    for (std::size_t i = 1u; i + 1u < s.size(); ++i) {
        const char c = s[i];
        if (c == '\\' && i + 2u < s.size()) {
            const char n = s[++i];
            if (n == 'n') out.push_back('\n');
            else if (n == 'r') out.push_back('\r');
            else out.push_back(n);
        } else {
            out.push_back(c);
        }
    }
    return true;
}

[[nodiscard]] std::string FormatMatFloat(float v) {
    const float safe = std::isfinite(v) ? v : 0.0f;
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.4f", static_cast<double>(safe));
    return std::string(buf);
}

[[nodiscard]] bool ParseMatFloat(std::string_view sv, float& out) noexcept {
    sv = TrimMat(sv);
    if (sv.empty()) return false;
    char buf[96];
    const std::size_t n = std::min<std::size_t>(sv.size(), sizeof(buf) - 1u);
    std::memcpy(buf, sv.data(), n);
    buf[n] = '\0';
    char* endPtr = nullptr;
    const double d = std::strtod(buf, &endPtr);
    if (endPtr == buf || !std::isfinite(d)) return false;
    const float f = static_cast<float>(d);
    if (!std::isfinite(f)) return false;
    out = f;
    return true;
}

[[nodiscard]] bool ParseColor4(std::string_view sv, FloatColor& out) {
    std::vector<std::string_view> parts;
    std::size_t start = 0;
    while (start <= sv.size()) {
        const std::size_t comma = sv.find(',', start);
        if (comma == std::string_view::npos) {
            parts.push_back(TrimMat(sv.substr(start)));
            break;
        }
        parts.push_back(TrimMat(sv.substr(start, comma - start)));
        start = comma + 1u;
    }
    if (parts.size() < 3u) return false;
    float r = 1.0f, g = 1.0f, b = 1.0f, a = 1.0f;
    if (!ParseMatFloat(parts[0], r) || !ParseMatFloat(parts[1], g) || !ParseMatFloat(parts[2], b)) {
        return false;
    }
    if (parts.size() >= 4u) {
        if (!ParseMatFloat(parts[3], a)) return false;
    }
    out = FloatColor{
        std::clamp(r, 0.0f, 16.0f),
        std::clamp(g, 0.0f, 16.0f),
        std::clamp(b, 0.0f, 16.0f),
        std::clamp(a, 0.0f, 1.0f)};
    return true;
}

} // namespace

MaterialAsset::MaterialAsset() {
    guid = realscript::text::AssetGuid::fromCanonicalName("material", "DefaultMaterial");
}

std::string MaterialAsset::SerializeToText() const {
    std::string out;
    out.reserve(512u);
    out += "@aero-material guid=" + guid.toString() + " version=1 name=" + EscapeMatStr(name) + "\n";
    out += "albedo=" + FormatMatFloat(albedo.r) + "," + FormatMatFloat(albedo.g) + "," +
           FormatMatFloat(albedo.b) + "," + FormatMatFloat(albedo.a) + "\n";
    out += "metallic=" + FormatMatFloat(metallic) + "\n";
    out += "roughness=" + FormatMatFloat(roughness) + "\n";
    out += "emissive=" + FormatMatFloat(emissive.r) + "," + FormatMatFloat(emissive.g) + "," +
           FormatMatFloat(emissive.b) + "," + FormatMatFloat(emissive.a) + "\n";
    if (!baseColorTexPath.empty()) out += "base_color_tex=" + EscapeMatStr(baseColorTexPath) + "\n";
    if (!normalTexPath.empty()) out += "normal_tex=" + EscapeMatStr(normalTexPath) + "\n";
    if (!metallicRoughnessTexPath.empty()) out += "metallic_roughness_tex=" + EscapeMatStr(metallicRoughnessTexPath) + "\n";
    if (!emissiveTexPath.empty()) out += "emissive_tex=" + EscapeMatStr(emissiveTexPath) + "\n";
    if (!customShaderGraphPath.empty()) out += "custom_shader_graph=" + EscapeMatStr(customShaderGraphPath) + "\n";
    out += std::string("double_sided=") + (doubleSided ? "true" : "false") + "\n";
    out += std::string("alpha_blend=") + (alphaBlend ? "true" : "false") + "\n";
    out += std::string("unlit=") + (unlit ? "true" : "false") + "\n";
    return out;
}

bool MaterialAsset::ParseFromText(std::string_view text, std::string* outError) {
    *this = MaterialAsset{};
    bool sawHeader = false;
    std::size_t lineStart = 0;
    while (lineStart <= text.size()) {
        const std::size_t nl = text.find('\n', lineStart);
        std::string_view line = (nl == std::string_view::npos)
            ? text.substr(lineStart)
            : text.substr(lineStart, nl - lineStart);
        lineStart = (nl == std::string_view::npos) ? text.size() + 1u : nl + 1u;
        line = TrimMat(line);
        if (line.empty() || line.front() == '#') continue;

        if (line.rfind("@aero-material", 0) == 0) {
            sawHeader = true;
            const std::size_t gp = line.find("guid=");
            if (gp != std::string_view::npos) {
                std::string_view rest = line.substr(gp + 5u);
                const std::size_t sp = rest.find(' ');
                if (auto g = realscript::text::AssetGuid::parse(sp == std::string_view::npos ? rest : rest.substr(0, sp))) {
                    guid = *g;
                }
            }
            const std::size_t np = line.find("name=");
            if (np != std::string_view::npos) {
                (void)UnescapeMatStr(line.substr(np + 5u), name);
            }
            continue;
        }

        const std::size_t eq = line.find('=');
        if (eq == std::string_view::npos) continue;
        const std::string_view key = TrimMat(line.substr(0, eq));
        const std::string_view val = TrimMat(line.substr(eq + 1u));

        if (key == "name") { (void)UnescapeMatStr(val, name); }
        else if (key == "albedo") { (void)ParseColor4(val, albedo); }
        else if (key == "emissive") { (void)ParseColor4(val, emissive); }
        else if (key == "metallic") { float f = 0.1f; if (ParseMatFloat(val, f)) metallic = std::clamp(f, 0.0f, 1.0f); }
        else if (key == "roughness") { float f = 0.55f; if (ParseMatFloat(val, f)) roughness = std::clamp(f, 0.0f, 1.0f); }
        else if (key == "base_color_tex") { (void)UnescapeMatStr(val, baseColorTexPath); }
        else if (key == "normal_tex") { (void)UnescapeMatStr(val, normalTexPath); }
        else if (key == "metallic_roughness_tex") { (void)UnescapeMatStr(val, metallicRoughnessTexPath); }
        else if (key == "emissive_tex") { (void)UnescapeMatStr(val, emissiveTexPath); }
        else if (key == "custom_shader_graph") { (void)UnescapeMatStr(val, customShaderGraphPath); }
        else if (key == "double_sided") { doubleSided = (val == "true" || val == "1"); }
        else if (key == "alpha_blend") { alphaBlend = (val == "true" || val == "1"); }
        else if (key == "unlit") { unlit = (val == "true" || val == "1"); }
    }

    if (!sawHeader) {
        if (outError) *outError = "Missing @aero-material header";
        return false;
    }
    return true;
}

bool MaterialAsset::SaveToFile(const std::filesystem::path& path, std::string* outError) const {
    std::error_code ec;
    if (path.has_parent_path()) {
        std::filesystem::create_directories(path.parent_path(), ec);
    }
    std::ofstream out(path, std::ios::binary);
    if (!out.is_open()) {
        if (outError) *outError = "Cannot open material file for writing: " + path.string();
        return false;
    }
    const std::string text = SerializeToText();
    out.write(text.data(), static_cast<std::streamsize>(text.size()));
    return out.good();
}

bool MaterialAsset::LoadFromFile(const std::filesystem::path& path, std::string* outError) {
    std::ifstream in(path, std::ios::binary);
    if (!in.is_open()) {
        if (outError) *outError = "Cannot open material file: " + path.string();
        return false;
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    return ParseFromText(ss.str(), outError);
}

} // namespace aero_engine
