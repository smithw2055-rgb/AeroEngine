#include "aero/app/AeroAppHost.hpp"
#include "aero/compiler/AeroCompilerV3.hpp"
#include "aero/runtime/AssemblyRuntimeRegistry.hpp"
#include "aero_engine/bridge/EngineSchemaManifest.hpp"
#include "aero_engine/bridge/SharedMemoryProtocol.hpp"
#include "aero_engine/ecs/ComponentRegistry.hpp"
#include "aero_engine/ecs/SparseSetWorld.hpp"
#include "aero_engine/render/WorldRenderer.hpp"
#include "aero_engine/rhi/LightRhi.hpp"
#include "aero_engine/runtime/EngineWorld.hpp"
#include "aero_engine/world/SceneDocument.hpp"
#include "realscript/game/GameScriptCompiler.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace {

std::string JsonEscape(std::string_view sv) {
    std::string out;
    out.reserve(sv.size() + 8u);
    for (unsigned char c : sv) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (c < 0x20u) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned>(c));
                    out += buf;
                } else {
                    out.push_back(static_cast<char>(c));
                }
                break;
        }
    }
    return out;
}

std::string ExtractJsonString(std::string_view json, std::string_view key, std::string_view defVal = {}) {
    const std::string needle = "\"" + std::string(key) + "\"";
    std::size_t pos = json.find(needle);
    if (pos == std::string_view::npos) return std::string(defVal);
    pos = json.find(':', pos + needle.size());
    if (pos == std::string_view::npos) return std::string(defVal);
    ++pos;
    while (pos < json.size() && std::isspace(static_cast<unsigned char>(json[pos]))) ++pos;
    if (pos >= json.size() || json[pos] != '"') return std::string(defVal);
    ++pos;
    std::string out;
    while (pos < json.size()) {
        const char ch = json[pos++];
        if (ch == '"') return out;
        if (ch == '\\' && pos < json.size()) {
            const char esc = json[pos++];
            switch (esc) {
                case '"': out.push_back('"'); break;
                case '\\': out.push_back('\\'); break;
                case '/': out.push_back('/'); break;
                case 'n': out.push_back('\n'); break;
                case 'r': out.push_back('\r'); break;
                case 't': out.push_back('\t'); break;
                default: out.push_back(esc); break;
            }
        } else {
            out.push_back(ch);
        }
    }
    return out;
}

double ExtractJsonNumber(std::string_view json, std::string_view key, double defVal = 0.0) {
    const std::string needle = "\"" + std::string(key) + "\"";
    std::size_t pos = json.find(needle);
    if (pos == std::string_view::npos) return defVal;
    pos = json.find(':', pos + needle.size());
    if (pos == std::string_view::npos) return defVal;
    ++pos;
    while (pos < json.size() && std::isspace(static_cast<unsigned char>(json[pos]))) ++pos;
    if (pos >= json.size()) return defVal;
    char* endPtr = nullptr;
    const std::string tail(json.substr(pos, 64u));
    const double v = std::strtod(tail.c_str(), &endPtr);
    return endPtr != tail.c_str() ? v : defVal;
}

std::uint64_t ExtractJsonU64(std::string_view json, std::string_view key, std::uint64_t defVal = 0u) {
    const std::string needle = "\"" + std::string(key) + "\"";
    std::size_t pos = json.find(needle);
    if (pos == std::string_view::npos) return defVal;
    pos = json.find(':', pos + needle.size());
    if (pos == std::string_view::npos) return defVal;
    ++pos;
    while (pos < json.size() && std::isspace(static_cast<unsigned char>(json[pos]))) ++pos;
    if (pos >= json.size()) return defVal;
    char* endPtr = nullptr;
    const std::string tail(json.substr(pos, 64u));
    const unsigned long long v = std::strtoull(tail.c_str(), &endPtr, 10);
    return endPtr != tail.c_str() ? static_cast<std::uint64_t>(v) : defVal;
}

bool ExtractJsonBool(std::string_view json, std::string_view key, bool defVal = false) {
    const std::string needle = "\"" + std::string(key) + "\"";
    std::size_t pos = json.find(needle);
    if (pos == std::string_view::npos) return defVal;
    pos = json.find(':', pos + needle.size());
    if (pos == std::string_view::npos) return defVal;
    ++pos;
    while (pos < json.size() && std::isspace(static_cast<unsigned char>(json[pos]))) ++pos;
    if (json.substr(pos, 4u) == "true") return true;
    if (json.substr(pos, 5u) == "false") return false;
    return defVal;
}

std::string HexEncodeBytes(const std::vector<std::uint8_t>& bytes) {
    static constexpr char kHex[] = "0123456789abcdef";
    std::string out;
    out.resize(bytes.size() * 2u);
    for (std::size_t i = 0; i < bytes.size(); ++i) {
        out[i * 2u] = kHex[(bytes[i] >> 4u) & 0xFu];
        out[i * 2u + 1u] = kHex[bytes[i] & 0xFu];
    }
    return out;
}

std::string ReadTextFile(const std::filesystem::path& p) {
    std::ifstream in(p, std::ios::binary);
    if (!in.is_open()) return {};
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

std::string ToLowerExt(const std::filesystem::path& p) {
    std::string ext = p.extension().string();
    for (char& ch : ext) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    return ext;
}

// Compute camera ray in 3D world space from normalized viewport [0,1] coordinates
void ComputeCameraWorldRay(
    const aero_engine::ViewportCamera& cam,
    float aspect,
    float normX,
    float normY,
    aero_engine::FloatVec3& outOrigin,
    aero_engine::FloatVec3& outDir) noexcept {
    constexpr float kDeg2Rad = 3.14159265359f / 180.0f;
    const float ndcX = std::clamp(normX, 0.0f, 1.0f) * 2.0f - 1.0f;
    const float ndcY = 1.0f - std::clamp(normY, 0.0f, 1.0f) * 2.0f;

    float fx = cam.target.x - cam.position.x;
    float fy = cam.target.y - cam.position.y;
    float fz = cam.target.z - cam.position.z;
    const float flen = std::sqrt(fx * fx + fy * fy + fz * fz);
    if (flen > 1e-5f) { fx /= flen; fy /= flen; fz /= flen; } else { fx = 0.0f; fy = 0.0f; fz = -1.0f; }

    // right = normalize(cross(forward, up=(0,1,0)))
    float rx = -fz;
    float ry = 0.0f;
    float rz = fx;
    const float rlen = std::sqrt(rx * rx + rz * rz);
    if (rlen > 1e-5f) { rx /= rlen; rz /= rlen; } else { rx = 1.0f; rz = 0.0f; }

    // camUp = cross(right, forward)
    const float ux = ry * fz - rz * fy;
    const float uy = rz * fx - rx * fz;
    const float uz = rx * fy - ry * fx;

    if (cam.projection == aero_engine::CameraProjectionKind::Orthographic2D) {
        const float halfH = cam.orthoHalfHeight;
        const float halfW = halfH * aspect;
        outOrigin = {
            cam.position.x + rx * (ndcX * halfW) + ux * (ndcY * halfH),
            cam.position.y + ry * (ndcX * halfW) + uy * (ndcY * halfH),
            cam.position.z + rz * (ndcX * halfW) + uz * (ndcY * halfH)};
        outDir = {fx, fy, fz};
        return;
    }

    const float tanHalfFov = std::tan(cam.fovDegrees * 0.5f * kDeg2Rad);
    float dx = fx + rx * (ndcX * aspect * tanHalfFov) + ux * (ndcY * tanHalfFov);
    float dy = fy + ry * (ndcX * aspect * tanHalfFov) + uy * (ndcY * tanHalfFov);
    float dz = fz + rz * (ndcX * aspect * tanHalfFov) + uz * (ndcY * tanHalfFov);
    const float dlen = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (dlen > 1e-5f) { dx /= dlen; dy /= dlen; dz /= dlen; }
    outOrigin = cam.position;
    outDir = {dx, dy, dz};
}

std::string SanitizeAgraphIdent(std::string_view raw) {
    std::string out;
    out.reserve(raw.size());
    for (unsigned char c : raw) {
        if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_') {
            out.push_back(static_cast<char>(c));
        }
    }
    if (!out.empty() && out.front() >= '0' && out.front() <= '9') {
        out.insert(out.begin(), '_');
    }
    return out;
}

std::string LowerSimpleFsmAgraphToRs(std::string_view text) {
    if (text.find("domain=shader") != std::string_view::npos ||
        text.find("domain=bt") != std::string_view::npos ||
        text.find("domain=\"shader\"") != std::string_view::npos ||
        text.find("domain=\"bt\"") != std::string_view::npos ||
        text.find("@aero-bt-graph") != std::string_view::npos ||
        text.find("@aero-shader-graph") != std::string_view::npos) {
        return {};
    }
    std::string modName = "Game.AI";
    std::string clsName = "GeneratedStateGraph";
    struct StateNode {
        std::string id;
        bool initial = false;
        std::string onEnter;
        std::string onTick;
    };
    struct Trans { std::string from, to, trig; };
    std::vector<StateNode> states;
    std::vector<Trans> transitions;

    std::istringstream iss{std::string(text)};
    std::string line;
    while (std::getline(iss, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        std::size_t ls = 0u;
        while (ls < line.size() && (line[ls] == ' ' || line[ls] == '\t')) ++ls;
        if (ls > 0u) line.erase(0u, ls);
        if (line.empty() || line[0] == '#') continue;

        auto extractAttr = [&](std::string_view k) -> std::string {
            const std::string pat = std::string(k) + "=";
            std::size_t searchPos = 0u;
            while (searchPos < line.size()) {
                const auto p = line.find(pat, searchPos);
                if (p == std::string::npos) return {};
                if (p > 0u && line[p - 1u] != ' ' && line[p - 1u] != '\t') {
                    searchPos = p + pat.size();
                    continue;
                }
                const auto s = p + pat.size();
                if (s >= line.size()) return {};
                if (line[s] == '"') {
                    const auto e = line.find('"', s + 1u);
                    return e != std::string::npos ? line.substr(s + 1u, e - (s + 1u)) : std::string{};
                }
                std::size_t e = s;
                while (e < line.size() && line[e] != ' ' && line[e] != '\t') ++e;
                return line.substr(s, e - s);
            }
            return {};
        };

        if (line.rfind("@aero-graph", 0) == 0 || line.rfind("@aero-state-graph", 0) == 0) {
            const auto m = extractAttr("module");
            const auto c = extractAttr("class");
            if (!m.empty()) modName = m;
            if (!c.empty()) clsName = c;
        } else if (line.rfind("state ", 0) == 0) {
            StateNode sn{};
            sn.id = extractAttr("id");
            if (sn.id.empty()) sn.id = extractAttr("name");
            const std::string initStr = extractAttr("initial");
            sn.initial = (initStr == "true" || initStr == "1");
            sn.onEnter = extractAttr("on_enter");
            sn.onTick = extractAttr("on_tick");
            if (!sn.id.empty()) {
                states.push_back(std::move(sn));
            }
        } else if (line.rfind("transition ", 0) == 0) {
            transitions.push_back({extractAttr("from"), extractAttr("to"), extractAttr("trigger")});
        }
    }
    if (clsName.empty()) return {};

    std::string initialState = states.empty() ? "Idle" : states.front().id;
    for (const auto& s : states) {
        if (s.initial) {
            initialState = s.id;
            break;
        }
    }

    auto isReservedFsmMethod = [](const std::string& m) {
        return m.empty() ||
               m == "GetState" ||
               m == "GetLastOnEnterHook" ||
               m == "GetLastOnTickHook" ||
               m == "DispatchStateOnEnter" ||
               m == "FireTrigger" ||
               m == "Update";
    };

    std::set<std::string> declaredEnterHooks;
    std::set<std::string> declaredTickHooks;
    std::vector<std::string> orderedEnterHooks;
    std::vector<std::string> orderedTickHooks;
    for (const auto& s : states) {
        const std::string enterId = SanitizeAgraphIdent(s.onEnter);
        if (!isReservedFsmMethod(enterId) && declaredEnterHooks.insert(enterId).second) {
            orderedEnterHooks.push_back(enterId);
        }
    }
    for (const auto& s : states) {
        const std::string tickId = SanitizeAgraphIdent(s.onTick);
        if (!isReservedFsmMethod(tickId) &&
            declaredEnterHooks.count(tickId) == 0u &&
            declaredTickHooks.insert(tickId).second) {
            orderedTickHooks.push_back(tickId);
        }
    }

    std::ostringstream rs;
    rs << "module " << modName << ";\n\n"
       << "public class " << clsName << " {\n"
       << "    public string CurrentState = \"" << initialState << "\";\n"
       << "    public string LastOnEnterHook = \"\";\n"
       << "    public string LastOnTickHook = \"\";\n"
       << "    public int TransitionCount = 0;\n"
       << "    public int TickCount = 0;\n\n"
       << "    public string GetState() { return this.CurrentState; }\n"
       << "    public string GetLastOnEnterHook() { return this.LastOnEnterHook; }\n"
       << "    public string GetLastOnTickHook() { return this.LastOnTickHook; }\n\n";

    for (const auto& eh : orderedEnterHooks) {
        rs << "    public virtual void " << eh << "() {}\n";
    }
    for (const auto& th : orderedTickHooks) {
        rs << "    public virtual void " << th << "(double dt) {}\n";
    }
    if (!orderedEnterHooks.empty() || !orderedTickHooks.empty()) {
        rs << "\n";
    }

    rs << "    public void DispatchStateOnEnter(string stateId) {\n";
    for (const auto& s : states) {
        if (s.onEnter.empty()) continue;
        const std::string enterId = SanitizeAgraphIdent(s.onEnter);
        rs << "        if (stateId == \"" << s.id << "\") {\n"
           << "            this.LastOnEnterHook = \"" << s.onEnter << "\";\n";
        if (declaredEnterHooks.count(enterId) > 0u) {
            rs << "            this." << enterId << "();\n";
        }
        rs << "            return;\n"
           << "        }\n";
    }
    rs << "    }\n\n";

    rs << "    public bool FireTrigger(string triggerName) {\n";
    for (const auto& tr : transitions) {
        rs << "        if (this.CurrentState == \"" << tr.from << "\" && triggerName == \"" << tr.trig << "\") {\n"
           << "            this.CurrentState = \"" << tr.to << "\";\n"
           << "            this.TransitionCount = this.TransitionCount + 1;\n"
           << "            this.DispatchStateOnEnter(\"" << tr.to << "\");\n"
           << "            return true;\n"
           << "        }\n";
    }
    rs << "        return false;\n    }\n\n";

    rs << "    public void Update(double dt) {\n"
       << "        if (this.TickCount == 0 && this.TransitionCount == 0 && this.LastOnEnterHook == \"\") {\n"
       << "            this.DispatchStateOnEnter(this.CurrentState);\n"
       << "        }\n"
       << "        this.TickCount = this.TickCount + 1;\n";
    for (const auto& s : states) {
        if (s.onTick.empty()) continue;
        const std::string tickId = SanitizeAgraphIdent(s.onTick);
        rs << "        if (this.CurrentState == \"" << s.id << "\") {\n"
           << "            this.LastOnTickHook = \"" << s.onTick << "\";\n";
        if (declaredTickHooks.count(tickId) > 0u) {
            rs << "            this." << tickId << "(dt);\n";
        } else if (declaredEnterHooks.count(tickId) > 0u) {
            rs << "            this." << tickId << "();\n";
        }
        rs << "        }\n";
    }
    rs << "    }\n}\n";
    return rs.str();
}

class AeroRuntimeHostSession {
public:
    bool Initialize(
        const std::filesystem::path& projectRoot,
        std::string_view shmName,
        bool forceSoftware,
        bool deferPlayAssets = false) {
        projectRoot_ = projectRoot;
        forceSoftware_ = forceSoftware;

        if (!shmName.empty()) {
            (void)shmChannel_.CreateHost(shmName);
        }

        aero_engine::RegisterEngineScriptBindings(scriptApi_);
        compilerSession_ = std::make_shared<realscript::compiler::CompilerSession>();
        scriptCompiler_ = std::make_unique<realscript::game::GameScriptCompiler>(scriptApi_, compilerSession_, nullptr);

        bool rhiOk = false;
        if (!forceSoftware_) {
            rhiOk = viewportRhi_.InitializeD3D11(viewportW_, viewportH_, nullptr, nullptr);
        }
        if (!rhiOk) {
            viewportRhi_.Initialize(viewportW_, viewportH_, false);
        }

        if (!projectRoot_.empty() && std::filesystem::exists(projectRoot_)) {
            const auto aeroProj = projectRoot_ / "project.aeroproj";
            std::string startupScene = "scenes/Playground3D.ascene";
            if (std::filesystem::exists(aeroProj)) {
                const std::string projJson = ReadTextFile(aeroProj);
                projJson_ = projJson;
                const std::string parsedScene = ExtractJsonString(projJson, "startupScenePath", "");
                const std::string parsedXaml = ExtractJsonString(projJson, "startupXamlPath", "");
                const std::string parsedPhys2D = ExtractJsonString(projJson, "physicsBackend2D", "");
                const std::string parsedPhys3D = ExtractJsonString(projJson, "physicsBackend3D", "");
                const std::string parsedAudio = ExtractJsonString(projJson, "audioBackend", "");
                if (!parsedScene.empty()) startupScene = parsedScene;
                if (!parsedXaml.empty()) activeHudXamlRelPath_ = parsedXaml;
                if (!parsedPhys2D.empty()) cfgBackend2D_ = parsedPhys2D;
                if (!parsedPhys3D.empty()) cfgBackend3D_ = parsedPhys3D;
                if (!parsedAudio.empty()) cfgAudioBackend_ = parsedAudio;
            }
            const auto sceneAbs = projectRoot_ / startupScene;
            if (std::filesystem::exists(sceneAbs)) {
                (void)scene_.LoadFromFile(sceneAbs, nullptr);
                activeScenePath_ = sceneAbs;
            }
            if (!deferPlayAssets) {
                if (!activeHudXamlRelPath_.empty() && std::filesystem::exists(projectRoot_ / activeHudXamlRelPath_)) {
                    (void)RebuildLiveHud(activeHudXamlRelPath_, ReadTextFile(projectRoot_ / activeHudXamlRelPath_), nullptr);
                }
                CompileProjectScripts();
            }
        }
        if (scene_.Entities().empty()) {
            scene_.SetSceneName("RuntimeDefaultScene");
            auto& cam = scene_.CreateEntity("MainCamera");
            cam.localTransform.position = {0.0f, 3.5f, 8.5f};
            cam.camera = aero_engine::CameraComponent{};
            auto& cube = scene_.CreateEntity("PreviewCube");
            cube.mesh3D = aero_engine::MeshRenderer3D{};
            auto& sun = scene_.CreateEntity("DirectionalSun");
            sun.dirLight3D = aero_engine::DirectionalLight3D{};
        }

        RebuildSparseWorld();
        RenderCurrentFrame();
        return true;
    }

    bool EnsureSharedMemoryOpen(std::string_view fallbackPipeId) {
        if (shmChannel_.IsOpen()) return true;
#ifdef _WIN32
        const std::string autoName = !fallbackPipeId.empty()
            ? ("aerostudio_shm_" + std::string(fallbackPipeId))
            : ("aerostudio_shm_" + std::to_string(GetCurrentProcessId()));
        if (shmChannel_.CreateHost(autoName)) {
            PublishTelemetryToSharedMemory();
            return true;
        }
#else
        (void)fallbackPipeId;
#endif
        return false;
    }

    [[nodiscard]] const aero_bridge::shm::ShmChannel& Shm() const noexcept { return shmChannel_; }
    [[nodiscard]] bool IsPlaying() const noexcept { return playing_ && !paused_; }

    void RebuildSparseWorld() {
        auto prefabThunk = [](void* ud, const realscript::text::AssetGuid&, std::string_view fallbackPath) -> const aero_engine::SceneDocument* {
            auto* self = static_cast<AeroRuntimeHostSession*>(ud);
            return self->ResolveCachedPrefab(fallbackPath);
        };
        sparseWorld_.BuildFromSceneDocument(scene_, aero_engine::PrefabResolver(prefabThunk, this));
    }

    const aero_engine::SceneDocument* ResolveCachedPrefab(std::string_view fallbackPath) {
        if (fallbackPath.empty() || projectRoot_.empty()) return nullptr;
        const std::string key(fallbackPath);
        auto it = prefabCache_.find(key);
        if (it != prefabCache_.end()) return it->second.get();
        const auto absP = projectRoot_ / fallbackPath;
        if (!std::filesystem::exists(absP)) return nullptr;
        auto doc = std::make_unique<aero_engine::SceneDocument>();
        if (!doc->LoadFromFile(absP, nullptr)) return nullptr;
        const auto* ptr = doc.get();
        prefabCache_[key] = std::move(doc);
        return ptr;
    }

    bool RebuildLiveHud(std::string_view relPath, std::string_view xamlText, std::string* outErr) {
        if (!relPath.empty()) activeHudXamlRelPath_ = std::string(relPath);
        std::string resolvedSource(xamlText);
        if (resolvedSource.empty() && !activeHudXamlRelPath_.empty() && !projectRoot_.empty()) {
            const auto diskXaml = projectRoot_ / activeHudXamlRelPath_;
            std::error_code ec;
            if (std::filesystem::exists(diskXaml, ec)) {
                resolvedSource = ReadTextFile(diskXaml);
            }
        }
        lastHotReloadedXaml_ = resolvedSource;
        if (resolvedSource.empty()) return false;

        auto skipLeadingPrologAndComments = [](std::string_view xml) -> std::size_t {
            std::size_t pos = xml.find('<');
            while (pos != std::string_view::npos) {
                if (xml.compare(pos, 4u, "<!--") == 0) {
                    const std::size_t endC = xml.find("-->", pos + 4u);
                    if (endC == std::string_view::npos) break;
                    pos = xml.find('<', endC + 3u);
                } else if (xml.compare(pos, 2u, "<?") == 0) {
                    const std::size_t endP = xml.find("?>", pos + 2u);
                    if (endP == std::string_view::npos) break;
                    pos = xml.find('<', endP + 2u);
                } else {
                    break;
                }
            }
            return pos;
        };

        std::string effectiveXaml = resolvedSource;
        const std::size_t rootStart = skipLeadingPrologAndComments(effectiveXaml);
        if (rootStart == std::string_view::npos || effectiveXaml.compare(rootStart, 7u, "<Window") != 0) {
            std::string body = (rootStart != std::string_view::npos) ? effectiveXaml.substr(rootStart) : effectiveXaml;
            const std::size_t openEnd = body.find('>');
            if (openEnd != std::string::npos) {
                const std::size_t xCls = body.find("x:Class");
                if (xCls != std::string::npos && xCls < openEnd) {
                    const std::size_t eq = body.find('=', xCls + 7u);
                    const std::size_t q1 = (eq != std::string::npos && eq < openEnd)
                        ? body.find_first_of("\"'", eq + 1u)
                        : std::string::npos;
                    const std::size_t q2 = (q1 != std::string::npos && q1 < openEnd)
                        ? body.find(body[q1], q1 + 1u)
                        : std::string::npos;
                    if (q2 != std::string::npos && q2 < openEnd) {
                        body.erase(xCls, q2 - xCls + 1u);
                    }
                }
            }
            effectiveXaml =
                "<Window xmlns=\"http://schemas.microsoft.com/winfx/2006/xaml/presentation\"\n"
                "        xmlns:x=\"http://schemas.microsoft.com/winfx/2006/xaml\"\n"
                "        Title=\"LiveHUD\" Background=\"#00000000\">\n" +
                body + "\n</Window>";
        }

        auto extractRootXamlClassShortName = [&](std::string_view xml) -> std::string {
            const std::size_t firstTag = skipLeadingPrologAndComments(xml);
            if (firstTag == std::string_view::npos) return {};
            const std::size_t tagEnd = xml.find('>', firstTag);
            if (tagEnd == std::string_view::npos) return {};
            const std::string_view openTag = xml.substr(firstTag, tagEnd - firstTag);
            const std::size_t pos = openTag.find("x:Class");
            if (pos == std::string_view::npos) return {};
            const std::size_t eq = openTag.find('=', pos + 7u);
            if (eq == std::string_view::npos) return {};
            const std::size_t q1 = openTag.find_first_of("\"'", eq + 1u);
            if (q1 == std::string_view::npos) return {};
            const std::size_t q2 = openTag.find(openTag[q1], q1 + 1u);
            if (q2 == std::string_view::npos || q2 <= q1 + 1u) return {};
            std::string full(openTag.substr(q1 + 1u, q2 - q1 - 1u));
            const std::size_t dot = full.find_last_of('.');
            return dot != std::string::npos ? full.substr(dot + 1u) : full;
        };

        auto extractPartialClassName = [](std::string_view src) -> std::string {
            const std::size_t pPos = src.find("partial class ");
            if (pPos == std::string_view::npos) return {};
            std::size_t i = pPos + 14u;
            while (i < src.size() && (src[i] == ' ' || src[i] == '\t')) ++i;
            const std::size_t start = i;
            while (i < src.size()) {
                const char c = src[i];
                const bool isId = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                                  (c >= '0' && c <= '9') || c == '_';
                if (!isId) break;
                ++i;
            }
            return std::string(src.substr(start, i - start));
        };

        aero::AeroV3CompileInput input{};
        input.includeStdlib = true;
        auto registerPkgDir = [&](const std::filesystem::path& dir) {
            std::error_code pkgEc;
            if (!dir.empty() && std::filesystem::is_directory(dir, pkgEc)) {
                const std::string dirStr = dir.generic_string();
                aero::AssemblyRuntimeRegistry::Global().AddAssemblySearchDirectory(dirStr);
                input.packageSearchDirs.push_back(dirStr);
            }
        };
#ifdef AEROGUI_STDLIB_DLL_PATH
        if (std::filesystem::exists(AEROGUI_STDLIB_DLL_PATH)) {
            const std::filesystem::path stdlibDllFs(AEROGUI_STDLIB_DLL_PATH);
            input.useStdlibDll = true;
            input.stdlibDllPath = AEROGUI_STDLIB_DLL_PATH;
            input.stdlibRootDir = (stdlibDllFs.parent_path().parent_path() / "stdlib").generic_string();
            registerPkgDir(stdlibDllFs.parent_path() / "packages");
            registerPkgDir(stdlibDllFs.parent_path().parent_path() / "packages");
        }
#endif
        if (!projectRoot_.empty()) {
            registerPkgDir(projectRoot_ / "packages");
            input.resourceSearchRoot = projectRoot_.generic_string();
        }
        input.xamlPath = activeHudXamlRelPath_.empty() ? "ui/LiveHud.xaml" : activeHudXamlRelPath_;
        input.xamlContent = effectiveXaml;

        const std::string activeXamlClass = extractRootXamlClassShortName(effectiveXaml);
        auto scanUiDir = [&](const std::filesystem::path& dir) {
            std::error_code dirEc;
            if (dir.empty() || !std::filesystem::exists(dir, dirEc)) return;
            for (const auto& entry : std::filesystem::recursive_directory_iterator(dir, dirEc)) {
                if (!entry.is_regular_file(dirEc) || entry.path().extension() != ".rs") continue;
                const std::string code = ReadTextFile(entry.path());
                if (code.find("import Aero.UI") == std::string::npos) continue;
                const std::string partialCls = extractPartialClassName(code);
                const bool isCodeBehind = (code.find("InitializeComponent(") != std::string::npos) ||
                    (!partialCls.empty() &&
                     (code.find(": Window") != std::string::npos ||
                      code.find(": UserControl") != std::string::npos ||
                      code.find(": Page") != std::string::npos));
                if (isCodeBehind && (activeXamlClass.empty() || partialCls != activeXamlClass)) {
                    continue;
                }
                input.scriptSources.push_back({entry.path().generic_string(), code});
            }
        };
        if (!projectRoot_.empty()) {
            scanUiDir(projectRoot_ / "scripts");
            scanUiDir(projectRoot_ / "ui");
        }

        aero::AeroCompilerV3 compiler{};
        const auto res = compiler.Compile(input);
        if (!res.succeeded || !res.programImage) {
            if (outErr) {
                *outErr = res.diagnostics.empty() ? "XAML HUD compile failed" : res.diagnostics.front();
            }
            return false;
        }

        aero::AeroAppHostConfig hc{};
        hc.viewportWidth = viewportW_;
        hc.viewportHeight = viewportH_;
        hc.headless = true;
        hc.clearColor = {0.0f, 0.0f, 0.0f, 0.0f};
        hc.requestedBackend = aero::RequestedBackend::Software;
        hc.preferSoftwareRasterizer = true;
        if (!projectRoot_.empty()) {
            hc.assetSearchDirs.push_back(projectRoot_.generic_string());
            hc.assetSearchDirs.push_back((projectRoot_ / "ui").generic_string());
        }

        auto nextHud = std::make_unique<aero::AeroAppHost>(hc);
        if (!nextHud->InitializeRuntime() || !nextHud->LoadProgramImage(res.programImage, res.rootClassName)) {
            if (outErr) *outErr = nextHud->LastError();
            nextHud->Shutdown();
            return false;
        }
        nextHud->StepFrame(1.0f / 60.0f, true);
        if (hudHost_) {
#if defined(AERO_ENGINE_HAS_GAMEPACK_BRIDGE)
            if (playWorld_) {
                playWorld_->UnbindHudView();
            }
#endif
            hudHost_->Shutdown();
        }
        hudHost_ = std::move(nextHud);
        hudDirty_ = true;
        ++xamlReloadGen_;
        if (auto* hdr = shmChannel_.Header()) {
            hdr->xamlReloadGeneration.store(xamlReloadGen_, std::memory_order_release);
        }
        return true;
    }

    bool CompileProjectScripts(std::string* outErr = nullptr, std::string_view previewOptLevel = {}) {
        std::vector<realscript::compiler::SourceFile> sources = aero_engine::BuildEngineSdkSources();
        if (!projectRoot_.empty() && std::filesystem::exists(projectRoot_)) {
            const auto graphsDir = projectRoot_ / "graphs";
            if (std::filesystem::exists(graphsDir)) {
                for (const auto& entry : std::filesystem::recursive_directory_iterator(graphsDir)) {
                    if (!entry.is_regular_file() || entry.path().extension() != ".agraph") continue;
                    const std::string rsGen = LowerSimpleFsmAgraphToRs(ReadTextFile(entry.path()));
                    if (!rsGen.empty()) {
                        realscript::compiler::SourceFile sf;
                        sf.path = std::filesystem::relative(entry.path(), projectRoot_).generic_string() + ".g.rs";
                        sf.content = rsGen;
                        sources.push_back(std::move(sf));
                    }
                }
            }
            std::error_code rsEc;
            for (auto it = std::filesystem::recursive_directory_iterator(projectRoot_, rsEc);
                 it != std::filesystem::recursive_directory_iterator();
                 it.increment(rsEc)) {
                if (rsEc) { rsEc.clear(); continue; }
                const auto& p = it->path();
                const std::string fname = p.filename().string();
                if (it->is_directory(rsEc)) {
                    if (fname == ".git" || fname == ".aerocache" || fname == "ui" ||
                        fname == "build" || fname == "build_aot" || fname == "export" ||
                        fname.rfind("export_", 0) == 0) {
                        it.disable_recursion_pending();
                    }
                    continue;
                }
                if (!it->is_regular_file(rsEc) || p.extension() != ".rs") continue;
                const std::string stem = p.stem().string();
                if (stem.rfind("z_Studio", 0) == 0) continue;
                const std::string code = ReadTextFile(p);
                if (code.find("import Aero.UI") != std::string::npos ||
                    code.find("import Aero.Editor") != std::string::npos) {
                    continue;
                }
                realscript::compiler::SourceFile sf;
                sf.path = std::filesystem::relative(p, projectRoot_, rsEc).generic_string();
                sf.content = code;
                sources.push_back(std::move(sf));
            }
        }
        if (sources.empty()) {
            sources.push_back({"__aero_empty.rs", "module Aero.GeneratedBootstrap;\npublic class EmptyBootstrap {}\n"});
        }
        const std::string optLevelStr = previewOptLevel.empty()
            ? ExtractJsonString(projJson_, "scriptOptLevel", "O0") : std::string(previewOptLevel);
        std::uint64_t compileSig = 14695981039346656037ULL;
        auto mixStr = [&compileSig](std::string_view sv) {
            compileSig ^= static_cast<std::uint64_t>(sv.size());
            compileSig *= 1099511628211ULL;
            for (unsigned char ch : sv) {
                compileSig ^= static_cast<std::uint64_t>(ch);
                compileSig *= 1099511628211ULL;
            }
        };
        mixStr(optLevelStr);
        for (const auto& sf : sources) {
            mixStr(sf.path);
            mixStr(sf.content);
        }
        if (hasCompiledProgram_ && compileSig == lastCompileSignature_) {
            return true;
        }

        realscript::game::GameCompileOptions opts{};
        if (optLevelStr == "O2" || optLevelStr == "o2") {
            opts.optimizationLevel = realscript::game::GameOptimizationLevel::O2;
        } else if (optLevelStr == "O1" || optLevelStr == "o1") {
            opts.optimizationLevel = realscript::game::GameOptimizationLevel::O1;
        } else {
            opts.optimizationLevel = realscript::game::GameOptimizationLevel::O0;
        }
        opts.session = compilerSession_;
        const auto res = scriptCompiler_->compile(sources, opts);
        if (!res.succeeded()) {
            if (outErr && !res.diagnostics.items().empty()) *outErr = res.diagnostics.items().front().message;
            return false;
        }
        compiledProgram_ = res.program;
        compiledMeta_ = realscript::game::ScriptMetadataRegistry{};
        compiledMeta_.populateFromProgram(compiledProgram_);
        hasCompiledProgram_ = true;
        lastCompileSignature_ = compileSig;
        return true;
    }

    void UpdateDragHitFromViewportNorm(float normX, float normY, bool snapEnabled, float gridStep) {
        const float aspect = viewportH_ > 0u ? static_cast<float>(viewportW_) / static_cast<float>(viewportH_) : 1.777f;
        aero_engine::FloatVec3 rayOrg{}, rayDir{};
        ComputeCameraWorldRay(camera_, aspect, normX, normY, rayOrg, rayDir);

        aero_engine::FloatVec3 hitPos{0.0f, 0.0f, 0.0f};
        aero_engine::FloatVec3 hitNormal{0.0f, 1.0f, 0.0f};
        if (camera_.projection == aero_engine::CameraProjectionKind::Orthographic2D) {
            hitPos = {rayOrg.x, rayOrg.y, 0.0f};
            hitNormal = {0.0f, 0.0f, 1.0f};
        } else if (std::fabs(rayDir.y) > 1e-4f) {
            const float t = -rayOrg.y / rayDir.y;
            if (t > 0.05f && t < 500.0f) {
                hitPos = {rayOrg.x + rayDir.x * t, 0.0f, rayOrg.z + rayDir.z * t};
            } else {
                hitPos = {rayOrg.x + rayDir.x * 6.0f, rayOrg.y + rayDir.y * 6.0f, rayOrg.z + rayDir.z * 6.0f};
            }
        }
        if (snapEnabled && gridStep > 0.001f) {
            hitPos.x = std::round(hitPos.x / gridStep) * gridStep;
            hitPos.z = std::round(hitPos.z / gridStep) * gridStep;
            if (camera_.projection == aero_engine::CameraProjectionKind::Orthographic2D) {
                hitPos.y = std::round(hitPos.y / gridStep) * gridStep;
            }
        }
        dragGhostPos_ = hitPos;
        dragGhostNormal_ = hitNormal;
    }

    // Drain lock-free SPSC Shared-Memory Command Ring
    bool DrainSharedMemoryCommands() {
        if (!shmChannel_.IsOpen()) return false;
        using namespace aero_bridge::shm;
        bool needRender = false;
        ShmOpCode op = ShmOpCode::Noop;
        std::vector<std::uint8_t> payload;
        std::uint32_t drained = 0u;

        while (drained < 512u && shmChannel_.PopCommand(op, payload)) {
            ++drained;
            switch (op) {
                case ShmOpCode::PatchFieldBinary: {
                    if (payload.size() >= sizeof(ShmPatchFieldBinaryPayload)) {
                        ShmPatchFieldBinaryPayload p{};
                        std::memcpy(&p, payload.data(), sizeof(p));
                        if (payload.size() >= sizeof(p) + p.byteSize && p.byteSize > 0u) {
                            const void* rawField = payload.data() + sizeof(p);
                            if (sparseWorld_.ApplyBinaryFieldPatch(p.entityId, p.componentTypeHash, p.fieldOffset, rawField, p.byteSize)) {
                                sparseWorld_.UpdateWorldMatrices();
                                sparseWorld_.ExportToSceneDocument(scene_);
                                needRender = true;
                            }
                        }
                    }
                    break;
                }
                case ShmOpCode::PreviewGizmoTrs: {
                    if (payload.size() >= sizeof(ShmPreviewTrsPayload)) {
                        ShmPreviewTrsPayload trs{};
                        std::memcpy(&trs, payload.data(), sizeof(trs));
                        if (playing_ && playWorld_) {
                            (void)playWorld_->SetLiveTransformProperty(trs.entityId, "Position.X", aero_engine::ScenePropertyValue(static_cast<double>(trs.pos[0])));
                            (void)playWorld_->SetLiveTransformProperty(trs.entityId, "Position.Y", aero_engine::ScenePropertyValue(static_cast<double>(trs.pos[1])));
                            (void)playWorld_->SetLiveTransformProperty(trs.entityId, "Position.Z", aero_engine::ScenePropertyValue(static_cast<double>(trs.pos[2])));
                            (void)playWorld_->SetLiveTransformProperty(trs.entityId, "Rotation.X", aero_engine::ScenePropertyValue(static_cast<double>(trs.eulerDeg[0])));
                            (void)playWorld_->SetLiveTransformProperty(trs.entityId, "Rotation.Y", aero_engine::ScenePropertyValue(static_cast<double>(trs.eulerDeg[1])));
                            (void)playWorld_->SetLiveTransformProperty(trs.entityId, "Rotation.Z", aero_engine::ScenePropertyValue(static_cast<double>(trs.eulerDeg[2])));
                            (void)playWorld_->SetLiveTransformProperty(trs.entityId, "Scale.X", aero_engine::ScenePropertyValue(static_cast<double>(trs.scale[0])));
                            (void)playWorld_->SetLiveTransformProperty(trs.entityId, "Scale.Y", aero_engine::ScenePropertyValue(static_cast<double>(trs.scale[1])));
                            (void)playWorld_->SetLiveTransformProperty(trs.entityId, "Scale.Z", aero_engine::ScenePropertyValue(static_cast<double>(trs.scale[2])));
                            needRender = true;
                        } else if (auto* ent = scene_.FindEntity(trs.entityId)) {
                            ent->localTransform.position = {trs.pos[0], trs.pos[1], trs.pos[2]};
                            ent->localTransform.rotationEulerDeg = {trs.eulerDeg[0], trs.eulerDeg[1], trs.eulerDeg[2]};
                            ent->localTransform.scale = {trs.scale[0], trs.scale[1], trs.scale[2]};
                            const auto h = sparseWorld_.FindByDocumentId(trs.entityId);
                            if (sparseWorld_.IsAlive(h)) {
                                sparseWorld_.transforms.EmplaceOrReplace(h, ent->localTransform);
                                sparseWorld_.UpdateWorldMatrices();
                            }
                            needRender = true;
                        }
                    }
                    break;
                }
                case ShmOpCode::CameraInput: {
                    if (payload.size() >= sizeof(ShmCameraInputPayload)) {
                        ShmCameraInputPayload ci{};
                        std::memcpy(&ci, payload.data(), sizeof(ci));
                        if (camera_.projection == aero_engine::CameraProjectionKind::Orthographic2D) {
                            if (ci.mode == 1u || ci.mode == 2u) {
                                const float aspect = viewportH_ > 0u
                                    ? (static_cast<float>(viewportW_) / static_cast<float>(viewportH_))
                                    : 1.7777778f;
                                camera_.Pan(
                                    -ci.dx * 2.0f * camera_.orthoHalfHeight * aspect,
                                    ci.dy * 2.0f * camera_.orthoHalfHeight);
                            }
                        } else {
                            if (ci.mode == 1u) camera_.Orbit(ci.dx * 180.0f, ci.dy * 120.0f);
                            else if (ci.mode == 2u) camera_.Pan(-ci.dx * 8.0f, ci.dy * 8.0f);
                        }
                        if (ci.wheel != 0.0f) camera_.Zoom(ci.wheel);
                        needRender = true;
                    }
                    break;
                }
                case ShmOpCode::AssetDragUpdate: {
                    if (payload.size() >= sizeof(ShmAssetDragPayload)) {
                        ShmAssetDragPayload ad{};
                        std::memcpy(&ad, payload.data(), sizeof(ad));
                        UpdateDragHitFromViewportNorm(ad.normX, ad.normY, ad.snapEnabled != 0u, ad.gridStep);
                        dragGhostActive_ = true;
                        needRender = true;
                    }
                    break;
                }
                case ShmOpCode::PatchPropertyStr: {
                    const std::string line(reinterpret_cast<const char*>(payload.data()), payload.size());
                    const std::uint64_t eid = ExtractJsonU64(line, "entityId", 0u);
                    const std::string propPath = ExtractJsonString(line, "path");
                    const std::string valStr = ExtractJsonString(line, "value");
                    if (eid == 0u && ApplyPseudoInputPatch(propPath, valStr)) {
                        break;
                    }
                    const aero_engine::ScenePropertyValue pv = ParseFlexibleRpcValue(valStr);
                    if (playing_ && playWorld_) {
                        if (playWorld_->SetLiveEntityProperty(eid, propPath, pv)) {
                            needRender = true;
                        }
                    } else if (auto* ent = scene_.FindEntity(eid)) {
                        if (aero_engine::SceneDocument::SetEntityProperty(*ent, propPath, pv)) {
                            RebuildSparseWorld();
                            needRender = true;
                        }
                    }
                    break;
                }
                case ShmOpCode::PaintTileChunk: {
                    if (payload.size() >= sizeof(ShmPaintTileChunkPayload)) {
                        ShmPaintTileChunkPayload cp{};
                        std::memcpy(&cp, payload.data(), sizeof(cp));
                        const std::size_t cellCount =
                            (cp.chunkSize > 0 && cp.chunkSize <= 64)
                                ? static_cast<std::size_t>(cp.chunkSize) * static_cast<std::size_t>(cp.chunkSize)
                                : 0u;
                        if (cellCount > 0u && payload.size() >= sizeof(cp) + cellCount * sizeof(std::int32_t)) {
                            std::vector<int> cells(cellCount, 0);
                            const auto* srcInts = reinterpret_cast<const std::int32_t*>(payload.data() + sizeof(cp));
                            for (std::size_t ci = 0u; ci < cellCount; ++ci) {
                                cells[ci] = static_cast<int>(srcInts[ci]);
                            }
                            if (auto* ent = scene_.FindEntity(cp.entityId); ent) {
                                bool patched = false;
                                if (ent->tilemap2D.has_value()) {
                                    patched = ent->tilemap2D->ApplyChunkPatch(cp.layerIdx, cp.chunkX, cp.chunkY, cp.chunkSize, cells.data(), cellCount);
                                } else if (ent->tilemapLayer.has_value()) {
                                    int ew = ent->tilemapLayer->width;
                                    int eh = ent->tilemapLayer->height;
                                    if (ew <= 0 || eh <= 0) {
                                        std::uint64_t pid = ent->parentId;
                                        int guard = 0;
                                        while (pid != 0u && guard++ < 64) {
                                            const auto* pe = scene_.FindEntity(pid);
                                            if (!pe) break;
                                            if (pe->tilemapGrid.has_value()) {
                                                if (ew <= 0) ew = pe->tilemapGrid->width;
                                                if (eh <= 0) eh = pe->tilemapGrid->height;
                                                break;
                                            }
                                            pid = pe->parentId;
                                        }
                                    }
                                    if (ew <= 0) ew = 8;
                                    if (eh <= 0) eh = 4;
                                    patched = ent->tilemapLayer->ApplyChunkPatch(ew, eh, cp.chunkX, cp.chunkY, cp.chunkSize, cells.data(), cellCount);
                                }
                                if (patched) {
                                    RebuildSparseWorld();
                                    needRender = true;
                                }
                            }
                            if (playing_ && playWorld_) {
                                playWorld_->RebuildTilemapColliderStrips();
                                needRender = true;
                            }
                        }
                    }
                    break;
                }
                case ShmOpCode::TransportControl: {
                    if (payload.size() >= sizeof(ShmTransportControlPayload)) {
                        ShmTransportControlPayload tc{};
                        std::memcpy(&tc, payload.data(), sizeof(tc));
                        if (tc.action == 4u && playing_) {
                            if (!ejectedCamera_) {
                                camera_ = activePlayRenderCamera_;
                                ejectedCamera_ = true;
                            } else {
                                ejectedCamera_ = false;
                            }
                            needRender = true;
                        }
                    }
                    break;
                }
                default:
                    break;
            }
        }

        if (drained > 0u) {
            if (auto* hdr = shmChannel_.Header()) {
                hdr->processedShmCmdCount.fetch_add(drained, std::memory_order_release);
            }
        }
        if (needRender) {
            RenderCurrentFrame();
        }
        return drained > 0u;
    }

    bool ApplyPseudoInputPatch(std::string_view propPath, std::string_view valStr) {
        if (propPath == "__editor_world_grid") {
            drawWorldGrid_ = (valStr == "1" || valStr == "true" || valStr == "True");
            RenderCurrentFrame();
            return true;
        }
        if (!playing_ || !playWorld_) return false;
        if (propPath == "__input_action") {
            const auto eq = valStr.find('=');
            if (eq == std::string_view::npos || eq == 0u) return false;
            const std::string act(valStr.substr(0u, eq));
            const std::string_view rhs = valStr.substr(eq + 1u);
            const bool pressed = (rhs == "1" || rhs == "true" || rhs == "True");
            playWorld_->SetInputAction(act, pressed);
            return true;
        }
        if (propPath == "__input_key") {
            const auto eq = valStr.find('=');
            if (eq == std::string_view::npos || eq == 0u) return false;
            const std::string keyTok(valStr.substr(0u, eq));
            const std::string_view rhs = valStr.substr(eq + 1u);
            const bool down = (rhs == "1" || rhs == "true" || rhs == "True");
            std::uint32_t code = aero_engine::InputMap::ParseKeyName(keyTok);
            if (code == 0u) {
                code = static_cast<std::uint32_t>(std::strtoul(keyTok.c_str(), nullptr, 10));
            }
            if (code != 0u) {
                playWorld_->FeedKeyState(code, down);
                return true;
            }
            return false;
        }
        if (propPath == "__mouse_delta") {
            const auto comma = valStr.find(',');
            if (comma == std::string_view::npos) return false;
            const std::string sx(valStr.substr(0u, comma));
            const std::string sy(valStr.substr(comma + 1u));
            const double dx = std::strtod(sx.c_str(), nullptr);
            const double dy = std::strtod(sy.c_str(), nullptr);
            playWorld_->Input().FeedMouseDelta(dx, dy);
            return true;
        }
        if (propPath == "__mouse_button") {
            const auto eq = valStr.find('=');
            if (eq == std::string_view::npos || eq == 0u) return false;
            const int btn = aero_engine::InputMap::ParseMouseButtonName(valStr.substr(0u, eq));
            const std::string_view rhs = valStr.substr(eq + 1u);
            const bool down = (rhs == "1" || rhs == "true" || rhs == "True");
            if (btn >= 0) {
                playWorld_->Input().FeedMouseButton(btn, down);
                return true;
            }
            return false;
        }
        return false;
    }

    void SyncPlayHudToHost() {
        if (!playing_ || !playWorld_ || !hudHost_) return;
        const std::uint64_t rev = playWorld_->HudStateRevision();
        if (rev == lastSyncedHudRev_) return;
        lastSyncedHudRev_ = rev;
        hudDirty_ = true;

        const auto rootObj = hudHost_->RootScriptObject();
        for (const auto& [elemName, elemState] : playWorld_->HudElements()) {
            const auto vid = hudHost_->FindVisualByOwnerName(elemName);
            if (vid.IsValid()) {
                if (elemState.hasVisible) {
                    (void)hudHost_->World().SetVisibility(
                        vid,
                        elemState.visible ? aero::Visibility::Visible : aero::Visibility::Collapsed);
                }
                if (elemState.hasText) {
                    if (const auto* vnode = hudHost_->World().GetNode(vid)) {
                        std::string fontFam = "Segoe UI";
                        float fontSize = 14.0f;
                        std::uint32_t fgRgba = 0xFFE2E8F0u;
                        aero::TextWrapping wrap = aero::TextWrapping::NoWrap;
                        aero::TextAlignment align = aero::TextAlignment::Left;
                        aero::TextTrimming trim = aero::TextTrimming::None;
                        if (vnode->extras && vnode->extras->text) {
                            const auto& td = *vnode->extras->text;
                            if (!td.fontFamily.empty()) fontFam = td.fontFamily;
                            if (td.fontSize > 1.0f) fontSize = td.fontSize;
                            fgRgba = td.fgRgba;
                            wrap = td.wrap;
                            align = td.align;
                            trim = td.trim;
                        }
                        (void)hudHost_->World().SetText(
                            vid, elemState.text, fontFam, fontSize, fgRgba, wrap, align, trim);
                    }
                }
                if (elemState.hasViewbox) {
                    (void)hudHost_->World().SetImageViewbox(
                        vid, elemState.viewbox.x, elemState.viewbox.y, elemState.viewbox.z, elemState.viewbox.w);
                }
            }
            if (elemState.hasProgress && rootObj.valid()) {
                const std::vector<aero::UnifiedValue> pargs{
                    aero::UnifiedValue{aero::StringValue{elemName}},
                    aero::UnifiedValue{elemState.progress},
                };
                (void)hudHost_->InvokeScriptMethod(rootObj, "OnHostSetProgress", pargs);
            }
        }

        if (rootObj.valid()) {
            for (const auto& [k, v] : playWorld_->HudDataMap()) {
                auto prevIt = lastSyncedHudData_.find(k);
                if (prevIt != lastSyncedHudData_.end() && prevIt->second == v) continue;
                lastSyncedHudData_[k] = v;
                const std::vector<aero::UnifiedValue> dargs{
                    aero::UnifiedValue{aero::StringValue{k}},
                    aero::UnifiedValue{aero::StringValue{v}},
                };
                (void)hudHost_->InvokeScriptMethod(rootObj, "OnHostHudData", dargs);
            }
        }

        const std::string& vsmState = playWorld_->HudState();
        if (!vsmState.empty() && vsmState != lastSyncedHudVsmState_) {
            lastSyncedHudVsmState_ = vsmState;
            if (rootObj.valid()) {
                const std::vector<aero::UnifiedValue> args{
                    aero::UnifiedValue{rootObj},
                    aero::UnifiedValue{aero::StringValue{vsmState}},
                    aero::UnifiedValue{true},
                };
                (void)hudHost_->InvokeScriptFunction("VisualStateManager.GoToState", args);
            }
        }
    }

    void DrainHudCommandsFromHost() {
        if (!playing_ || !playWorld_ || !hudHost_) return;
        const auto rootObj = hudHost_->RootScriptObject();
        if (!rootObj.valid()) return;
        for (int i = 0; i < 16; ++i) {
            aero::UnifiedValue outVal{};
            if (!hudHost_->InvokeScriptMethod(rootObj, "DrainPendingCommand", {}, &outVal)) {
                break;
            }
            std::string cmdStr;
            if (const auto* sv = std::get_if<aero::StringValue>(&outVal); sv && !sv->empty()) {
                cmdStr = sv->str();
            } else if (const auto* ref = std::get_if<aero::ObjectRef>(&outVal);
                       ref && ref->valid() && ref->kind == realscript::runtime::ObjectKind::String) {
                if (const auto svOpt = hudHost_->Domains().uiHeap().stringView(*ref); svOpt && !svOpt->empty()) {
                    cmdStr.assign(svOpt->data(), svOpt->size());
                }
            }
            if (cmdStr.empty()) break;
            playWorld_->PushHudCommand(std::move(cmdStr));
        }
    }

    [[nodiscard]] bool IsHudPixelOpaqueAtNorm(double normX, double normY) const noexcept {
        if (!hudHost_ || hudRgbaCache_.empty() || hudRgbaW_ == 0u || hudRgbaH_ == 0u) return false;
        const int px = std::clamp(static_cast<int>(normX * static_cast<double>(hudRgbaW_)), 0, static_cast<int>(hudRgbaW_) - 1);
        const int py = std::clamp(static_cast<int>(normY * static_cast<double>(hudRgbaH_)), 0, static_cast<int>(hudRgbaH_) - 1);
        const std::size_t off = (static_cast<std::size_t>(py) * static_cast<std::size_t>(hudRgbaW_) + static_cast<std::size_t>(px)) * 4u;
        return (off + 3u < hudRgbaCache_.size()) && (hudRgbaCache_[off + 3u] > 8u);
    }

    void AppendHudTelemetryFields(std::ostringstream& os) const {
        if (!playing_ || !playWorld_) return;
        os << ",\"hudRevision\":" << playWorld_->HudStateRevision()
           << ",\"hudState\":\"" << JsonEscape(playWorld_->HudState()) << "\""
           << ",\"hudElements\":{";
        bool firstElem = true;
        for (const auto& [k, st] : playWorld_->HudElements()) {
            if (!firstElem) os << ',';
            firstElem = false;
            os << "\"" << JsonEscape(k) << "\":{\"text\":\"" << JsonEscape(st.text)
               << "\",\"visible\":" << (st.visible ? "true" : "false") << "}";
        }
        os << "}";
    }

    void StepAutonomousPlayTick(double dtSec) {
        if (!playing_ || paused_ || !playWorld_) return;
        const auto t0 = std::chrono::steady_clock::now();
        playWorld_->SetViewportDimensions(viewportW_, viewportH_);
        DrainHudCommandsFromHost();
        playWorld_->StepPlayFrame(dtSec);
        SyncPlayHudToHost();
        if (hudHost_) {
            hudHost_->StepFrame(static_cast<float>(dtSec), false);
            DrainHudCommandsFromHost();
        }
        elapsedSec_ += dtSec;
        const auto t1 = std::chrono::steady_clock::now();
        lastSimMs_ = static_cast<float>(std::chrono::duration<double, std::milli>(t1 - t0).count());
        ++autonomousPlayTicks_;
        RenderCurrentFrame();
    }

    [[nodiscard]] static aero_engine::ScenePropertyValue ParseFlexibleRpcValue(const std::string& valStr) {
        aero_engine::ScenePropertyValue pv;
        if (aero_engine::ScenePropertyValue::ParseInline(valStr, pv)) {
            return pv;
        }
        if (valStr == "true" || valStr == "false") {
            return aero_engine::ScenePropertyValue(valStr == "true");
        }
        if (!valStr.empty()) {
            char* endp = nullptr;
            const double num = std::strtod(valStr.c_str(), &endp);
            if (endp != valStr.c_str()) {
                while (*endp == ' ' || *endp == '\t' || *endp == '\r' || *endp == '\n') ++endp;
                if (*endp == '\0' && std::isfinite(num)) {
                    return aero_engine::ScenePropertyValue(num);
                }
            }
        }
        return aero_engine::ScenePropertyValue(valStr);
    }

    const aero_engine::ViewportCamera& EffectiveRenderCamera() const noexcept {
        return (playing_ && playWorld_ && !ejectedCamera_) ? activePlayRenderCamera_ : camera_;
    }

    void PublishTelemetryToSharedMemory() {
        auto* hdr = shmChannel_.Header();
        if (!hdr) return;

        const aero_engine::ViewportCamera& renderCam = EffectiveRenderCamera();
        const float aspect = viewportH_ > 0u ? static_cast<float>(viewportW_) / static_cast<float>(viewportH_) : 1.777f;
        const auto viewMat = renderCam.ViewMatrix();
        const auto projMat = renderCam.ProjMatrix(aspect);
        std::memcpy(hdr->viewMatrix, viewMat.m.data(), sizeof(float) * 16u);
        std::memcpy(hdr->projMatrix, projMat.m.data(), sizeof(float) * 16u);
        hdr->cameraPos[0] = renderCam.position.x;
        hdr->cameraPos[1] = renderCam.position.y;
        hdr->cameraPos[2] = renderCam.position.z;

        if (playing_ && playWorld_ && selectedEntityId_ != 0u) {
            for (const auto& fe : playWorld_->LiveEntities()) {
                const std::uint64_t extId = fe.documentEntityId != 0u ? fe.documentEntityId : fe.resolved.id;
                if (extId == selectedEntityId_) {
                    hdr->selectionPivotWorld[0] = fe.resolved.localTransform.position.x;
                    hdr->selectionPivotWorld[1] = fe.resolved.localTransform.position.y;
                    hdr->selectionPivotWorld[2] = fe.resolved.localTransform.position.z;
                    break;
                }
            }
        } else if (const auto* sel = scene_.FindEntity(selectedEntityId_)) {
            hdr->selectionPivotWorld[0] = sel->localTransform.position.x;
            hdr->selectionPivotWorld[1] = sel->localTransform.position.y;
            hdr->selectionPivotWorld[2] = sel->localTransform.position.z;
        }
        hdr->raycastDragHitWorld[0] = dragGhostPos_.x;
        hdr->raycastDragHitWorld[1] = dragGhostPos_.y;
        hdr->raycastDragHitWorld[2] = dragGhostPos_.z;
        hdr->raycastDragHitNormal[0] = dragGhostNormal_.x;
        hdr->raycastDragHitNormal[1] = dragGhostNormal_.y;
        hdr->raycastDragHitNormal[2] = dragGhostNormal_.z;

        const auto sharedHandle = static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(viewportRhi_.D3D11SharedTextureHandle()));
        hdr->sharedNtHandles[0].store(sharedHandle, std::memory_order_relaxed);
        hdr->sharedNtHandles[1].store(sharedHandle, std::memory_order_relaxed);
        hdr->viewportWidth.store(viewportRhi_.Width(), std::memory_order_relaxed);
        hdr->viewportHeight.store(viewportRhi_.Height(), std::memory_order_relaxed);

        std::uint32_t flags = 0u;
        if (playing_) flags |= 1u;
        if (paused_) flags |= 2u;
        if (renderCam.projection == aero_engine::CameraProjectionKind::Orthographic2D) flags |= 4u;
        if (playing_ && ejectedCamera_) flags |= 8u;
        hdr->runtimeFlags.store(flags, std::memory_order_relaxed);
        hdr->liveEntityCount.store(
            static_cast<std::uint32_t>(playing_ && playWorld_ ? playWorld_->LiveEntities().size() : sparseWorld_.AliveCount()),
            std::memory_order_relaxed);
        hdr->rhiDrawCalls.store(viewportRhi_.DrawCallCount(), std::memory_order_relaxed);
        hdr->cpuSimMs = lastSimMs_;
        hdr->xamlReloadGeneration.store(xamlReloadGen_, std::memory_order_relaxed);
        hdr->publishedFrameRev.store(frameRevision_, std::memory_order_release);
    }

    void RenderCurrentFrame() {
        aero_engine::WorldRenderOptions opts{};
        opts.assetRootDir = projectRoot_;
        opts.cullOffscreenSprites = true;
        opts.selectedEntityId = selectedEntityId_;
        opts.elapsedTimeSec = static_cast<float>(elapsedSec_);
        if (playing_ && playWorld_) {
            playWorld_->SetViewportDimensions(viewportW_, viewportH_);
            const float aspect = viewportH_ > 0u ? static_cast<float>(viewportW_) / static_cast<float>(viewportH_) : 1.777f;
            activePlayRenderCamera_ = camera_;
            (void)playWorld_->ResolveActivePlayCamera(aspect, activePlayRenderCamera_);
            opts.liveMotionRuntime = &playWorld_->MotionRuntime();
            opts.liveMotionInstances = &playWorld_->MotionInstances();
            opts.liveAnim2DRuntime = &playWorld_->Anim2DRuntime();
            opts.liveAnim2DInstances = &playWorld_->Anim2DInstances();
            opts.liveParticleBursts2D = &playWorld_->LiveParticleBursts2D();
            opts.liveAnimator3DOverrides = &playWorld_->LiveAnimator3DOverrides();
            opts.liveOverlayQuads2D = &playWorld_->LiveOverlayQuads2D();
            if (hudHost_ && !ejectedCamera_ && viewportW_ > 0u && viewportH_ > 0u) {
                const bool sizeChanged = (hudRgbaW_ != viewportW_ || hudRgbaH_ != viewportH_ || hudRgbaCache_.empty());
                if (hudDirty_ || sizeChanged) {
                    if (hudHost_->RenderHeadlessRgba(viewportW_, viewportH_, hudRgbaCache_) &&
                        hudRgbaCache_.size() == static_cast<std::size_t>(viewportW_) * static_cast<std::size_t>(viewportH_) * 4u) {
                        hudRgbaW_ = viewportW_;
                        hudRgbaH_ = viewportH_;
                        ++hudRasterRev_;
                        hudDirty_ = false;
                    }
                }
                if (hudRgbaW_ == viewportW_ && hudRgbaH_ == viewportH_ &&
                    hudRgbaCache_.size() == static_cast<std::size_t>(viewportW_) * static_cast<std::size_t>(viewportH_) * 4u) {
                    opts.hudOverlayRgba = hudRgbaCache_.data();
                    opts.hudOverlayWidth = hudRgbaW_;
                    opts.hudOverlayHeight = hudRgbaH_;
                    opts.hudOverlayRevision = hudRasterRev_;
                }
            }
            opts.navMesh3D = !playWorld_->ActiveNavMesh3D().Empty() ? &playWorld_->ActiveNavMesh3D() : &editNavMesh_;
            opts.drawNavMeshGizmos = ejectedCamera_ || drawNavMeshGizmos_;
            opts.drawWorldGrid = ejectedCamera_;
            opts.drawSelectionOutline = ejectedCamera_;
            const aero_engine::ViewportCamera& useCam = ejectedCamera_ ? camera_ : activePlayRenderCamera_;
            renderer_.RenderFlattenedScene(viewportRhi_, playWorld_->LiveEntities(), useCam, opts);
        } else {
            opts.navMesh3D = &editNavMesh_;
            opts.drawNavMeshGizmos = drawNavMeshGizmos_;
            opts.dimInactiveTilemapLayers = dimInactiveTilemapLayers_;
            opts.tilemapDebugOverlayMode = tilemapDebugOverlayMode_;
            opts.drawWorldGrid = drawWorldGrid_;
            auto flattened = sparseWorld_.BuildRenderableSnapshot();
            if (dragGhostActive_) {
                aero_engine::FlattenedEntity ghost{};
                ghost.documentEntityId = 0xFFFF0000ULL;
                ghost.resolved.id = 0xFFFF0000ULL;
                ghost.resolved.name = "__DragGhost";
                ghost.resolved.localTransform.position = dragGhostPos_;
                const std::string ext = ToLowerExt(dragGhostAssetPath_);
                if (ext == ".png" || ext == ".tga" || ext == ".bmp") {
                    aero_engine::Sprite2DData sp{};
                    sp.texturePath = dragGhostAssetPath_;
                    sp.color = {1.0f, 1.0f, 1.0f, 0.7f};
                    ghost.resolved.sprite2D = sp;
                } else if (ext == ".xaml") {
                    aero_engine::UiDocumentMountData ui{};
                    ui.xamlPath = dragGhostAssetPath_;
                    ui.worldSpace = true;
                    ui.depthOcclude = true;
                    ghost.resolved.uiDocumentMount = ui;
                } else {
                    aero_engine::MeshRenderer3D mr{};
                    if (ext == ".gltf" || ext == ".glb") {
                        mr.primitive = aero_engine::MeshPrimitiveKind::ExternalGltf;
                        mr.meshPath = dragGhostAssetPath_;
                    }
                    mr.albedo = {0.35f, 0.78f, 1.0f, 0.55f};
                    ghost.resolved.mesh3D = mr;
                }
                flattened.push_back(std::move(ghost));
            }
            renderer_.RenderFlattenedScene(viewportRhi_, flattened, camera_, opts);
        }
        ++frameRevision_;
        if (playing_ && frameRevision_ % 30u == 0u) {
            renderer_.TrimTextureCache(viewportRhi_, 256u * 1024u * 1024u);
        }
        PublishTelemetryToSharedMemory();
    }

    std::string HandleRpcLine(std::string_view line, std::string_view pipeId, bool& outShouldExit) {
        const std::uint64_t reqId = ExtractJsonU64(line, "id", 1u);
        const std::string method = ExtractJsonString(line, "method");

        if (method == "handshake") {
            EnsureSharedMemoryOpen(pipeId);
            std::string ambient;
            for (const auto& sf : scriptApi_.generatedSources()) {
                ambient += sf.content;
                ambient.push_back('\n');
            }
            for (const auto& sf : aero_engine::BuildEngineSdkSources()) {
                ambient += sf.content;
                ambient.push_back('\n');
            }
            const std::string_view compactSchemas = aero_engine::bridge::BuiltInComponentSchemasJson();
            std::ostringstream os;
            os << "{\"id\":" << reqId
               << ",\"ok\":true,\"engine\":\"AeroEngine\",\"version\":\"0.3.0\""
               << ",\"rhiBackend\":\"" << viewportRhi_.BackendName() << "\""
               << ",\"shmName\":\"" << JsonEscape(shmChannel_.Name()) << "\""
               << ",\"dxgiSharedHandle\":" << reinterpret_cast<std::uintptr_t>(viewportRhi_.D3D11SharedTextureHandle())
               << ",\"ambientStubs\":\"" << JsonEscape(ambient) << "\""
               << ",\"componentSchemas\":" << compactSchemas
               << "}";
            return os.str();
        }

        if (method == "load_scene") {
            const std::string relOrAbs = ExtractJsonString(line, "path");
            const std::string sceneText = ExtractJsonString(line, "sceneText");
            std::string err;
            bool ok = false;
            if (!sceneText.empty()) {
                ok = scene_.ParseFromText(sceneText, &err);
            } else if (!relOrAbs.empty()) {
                std::filesystem::path p(relOrAbs);
                if (p.is_relative() && !projectRoot_.empty()) p = projectRoot_ / p;
                ok = scene_.LoadFromFile(p, &err);
                if (ok) activeScenePath_ = p;
            }
            if (ok) {
                editNavMesh_.Clear();
                RebuildSparseWorld();
                RenderCurrentFrame();
            }
            std::ostringstream os;
            os << "{\"id\":" << reqId << ",\"ok\":" << (ok ? "true" : "false")
               << ",\"entityCount\":" << scene_.Entities().size()
               << ",\"error\":\"" << JsonEscape(err) << "\"}";
            return os.str();
        }

        if (method == "enumerate_tree") {
            auto appendEntityCardsJson = [&](std::ostringstream& s, const aero_engine::EntityRecord& e) {
                s << ",\"cards\":[\"Transform\"";
                if (e.camera.has_value()) s << ",\"CameraComponent\"";
                if (e.sprite2D.has_value()) s << ",\"Sprite2D\"";
                if (e.animatedSprite2D.has_value()) s << ",\"AnimatedSprite2D\"";
                if (e.animationPlayer.has_value()) s << ",\"AnimationPlayer\"";
                if (e.animationTree.has_value()) s << ",\"AnimationTree\"";
                if (e.tilemap2D.has_value()) s << ",\"Tilemap2D\"";
                if (e.tilemapGrid.has_value()) s << ",\"TilemapGrid\"";
                if (e.tilemapLayer.has_value()) s << ",\"TilemapLayer\"";
                if (e.mesh3D.has_value()) s << ",\"MeshRenderer3D\"";
                if (e.dirLight3D.has_value()) s << ",\"DirectionalLight3D\"";
                if (e.pointLight3D.has_value()) s << ",\"PointLight3D\"";
                if (e.spotLight3D.has_value()) s << ",\"SpotLight3D\"";
                if (e.pointLight2D.has_value()) s << ",\"PointLight2D\"";
                if (e.particleEmitter2D.has_value()) s << ",\"ParticleEmitter2D\"";
                if (e.particleEmitter3D.has_value()) s << ",\"ParticleEmitter3D\"";
                if (e.characterBody2D.has_value()) s << ",\"CharacterBody2D\"";
                if (e.collision2D.has_value()) s << ",\"Collision2D\"";
                if (e.socket2D.has_value()) s << ",\"Socket2D\"";
                if (e.collider3D.has_value()) s << ",\"Collider3D\"";
                if (e.rigidBody2D.has_value()) s << ",\"RigidBody2D\"";
                if (e.rigidBody3D.has_value()) s << ",\"RigidBody3D\"";
                if (e.audioSource.has_value()) s << ",\"AudioSource\"";
                if (e.audioListener.has_value()) s << ",\"AudioListener\"";
                if (e.uiDocumentMount.has_value()) s << ",\"UiDocumentMount\"";
                if (e.motionScene.has_value()) s << ",\"MotionScene\"";
                if (e.sequencerPlayer.has_value()) s << ",\"SequencerPlayer\"";
                if (e.worldEnvironment.has_value()) s << ",\"WorldEnvironment\"";
                if (e.animator3D.has_value()) s << ",\"Animator3D\"";
                if (e.characterBody3D.has_value()) s << ",\"CharacterBody3D\"";
                if (e.navAgent3D.has_value()) s << ",\"NavAgent3D\"";
                for (const auto& sc : e.scripts) {
                    if (!sc.canonicalTypeName.empty()) {
                        s << ",\"" << JsonEscape(sc.canonicalTypeName) << "\"";
                    }
                }
                s << "]";
            };

            std::ostringstream os;
            os << "{\"id\":" << reqId << ",\"ok\":true,\"sceneName\":\"" << JsonEscape(scene_.SceneName())
               << "\",\"playing\":" << (playing_ ? "true" : "false")
               << ",\"ejected\":" << (ejectedCamera_ ? "true" : "false")
               << ",\"nodes\":[";
            bool first = true;
            if (playing_ && playWorld_) {
                for (const auto& fe : playWorld_->LiveEntities()) {
                    const auto& e = fe.resolved;
                    const std::uint64_t extId = fe.documentEntityId != 0u ? fe.documentEntityId : e.id;
                    if (playWorld_->SceneRuntime()) {
                        const auto reid = playWorld_->LookupRuntimeEntity(extId);
                        if (reid != 0 && !playWorld_->SceneRuntime()->isEntityAlive(reid)) continue;
                    }
                    if (!first) os << ',';
                    first = false;
                    os << "{\"id\":" << extId
                       << ",\"parentId\":" << e.parentId
                       << ",\"name\":\"" << JsonEscape(e.name) << "\""
                       << ",\"uniqueName\":\"" << JsonEscape(e.uniqueName) << "\""
                       << ",\"active\":" << (e.active ? "true" : "false")
                       << ",\"locked\":" << (e.locked ? "true" : "false")
                       << ",\"isPrefab\":" << (fe.prefabSubEntityId != 0 ? "true" : "false")
                       << ",\"isRuntimeSpawned\":" << (playWorld_->IsRuntimeSpawnedEntity(extId) ? "true" : "false");
                    appendEntityCardsJson(os, e);
                    os << "}";
                }
            } else {
                for (const auto& e : scene_.Entities()) {
                    if (!first) os << ',';
                    first = false;
                    os << "{\"id\":" << e.id
                       << ",\"parentId\":" << e.parentId
                       << ",\"name\":\"" << JsonEscape(e.name) << "\""
                       << ",\"uniqueName\":\"" << JsonEscape(e.uniqueName) << "\""
                       << ",\"active\":" << (e.active ? "true" : "false")
                       << ",\"locked\":" << (e.locked ? "true" : "false")
                       << ",\"isPrefab\":" << (e.prefabInstance.has_value() ? "true" : "false")
                       << ",\"isRuntimeSpawned\":false";
                    appendEntityCardsJson(os, e);
                    os << "}";
                }
            }
            os << "]}";
            return os.str();
        }

        if (method == "inspect_live_entity") {
            const std::uint64_t eid = ExtractJsonU64(line, "entityId", 0u);
            std::ostringstream os;
            os << "{\"id\":" << reqId;
            if (!playing_ || !playWorld_ || eid == 0u) {
                os << ",\"ok\":false,\"error\":\"not_playing\"}";
                return os.str();
            }
            const aero_engine::EntityRecord* found = nullptr;
            for (const auto& fe : playWorld_->LiveEntities()) {
                const std::uint64_t extId = fe.documentEntityId != 0u ? fe.documentEntityId : fe.resolved.id;
                if (extId == eid) {
                    found = &fe.resolved;
                    break;
                }
            }
            if (!found) {
                os << ",\"ok\":false,\"error\":\"entity_not_found\"}";
                return os.str();
            }
            os << ",\"ok\":true,\"entityId\":" << eid
               << ",\"name\":\"" << JsonEscape(found->name) << "\""
               << ",\"active\":" << (found->active ? "true" : "false")
               << ",\"isRuntimeSpawned\":" << (playWorld_->IsRuntimeSpawnedEntity(eid) ? "true" : "false")
               << ",\"pos\":[" << found->localTransform.position.x << "," << found->localTransform.position.y << "," << found->localTransform.position.z << "]"
               << ",\"rot\":[" << found->localTransform.rotationEulerDeg.x << "," << found->localTransform.rotationEulerDeg.y << "," << found->localTransform.rotationEulerDeg.z << "]"
               << ",\"scale\":[" << found->localTransform.scale.x << "," << found->localTransform.scale.y << "," << found->localTransform.scale.z << "]"
               << ",\"scriptFields\":[";
            bool firstSf = true;
            for (const auto& sc : found->scripts) {
                for (const auto& [propName, fallbackVal] : sc.properties) {
                    aero_engine::ScenePropertyValue liveVal = fallbackVal;
                    (void)playWorld_->ReadLiveScriptProperty(eid, sc.canonicalTypeName, propName, liveVal);
                    if (!firstSf) os << ',';
                    firstSf = false;
                    os << "{\"card\":\"" << JsonEscape(sc.canonicalTypeName) << "\""
                       << ",\"name\":\"" << JsonEscape(propName) << "\""
                       << ",\"value\":\"" << JsonEscape(liveVal.SerializeInline()) << "\"}";
                }
            }
            os << "]}";
            return os.str();
        }

        if (method == "patch_property") {
            const std::uint64_t eid = ExtractJsonU64(line, "entityId", 0u);
            const std::string propPath = ExtractJsonString(line, "path");
            const std::string valStr = ExtractJsonString(line, "value");
            if (eid == 0u && ApplyPseudoInputPatch(propPath, valStr)) {
                return "{\"id\":" + std::to_string(reqId) + ",\"ok\":true,\"frameRevision\":" + std::to_string(frameRevision_) + "}";
            }
            bool ok = false;
            const aero_engine::ScenePropertyValue pv = ParseFlexibleRpcValue(valStr);
            if (playing_ && playWorld_) {
                ok = playWorld_->SetLiveEntityProperty(eid, propPath, pv);
                if (ok) RenderCurrentFrame();
            } else if (auto* ent = scene_.FindEntity(eid)) {
                ok = aero_engine::SceneDocument::SetEntityProperty(*ent, propPath, pv);
                if (ok) {
                    RebuildSparseWorld();
                    RenderCurrentFrame();
                }
            }
            return "{\"id\":" + std::to_string(reqId) + ",\"ok\":" + (ok ? "true" : "false") +
                   ",\"frameRevision\":" + std::to_string(frameRevision_) + "}";
        }

        if (method == "create_entity") {
            const std::string name = ExtractJsonString(line, "name", "NewEntity");
            const std::uint64_t parentId = ExtractJsonU64(line, "parentId", 0u);
            auto& ent = scene_.CreateEntity(name, parentId);
            selectedEntityId_ = ent.id;
            RebuildSparseWorld();
            RenderCurrentFrame();
            return "{\"id\":" + std::to_string(reqId) + ",\"ok\":true,\"entityId\":" + std::to_string(ent.id) + "}";
        }

        if (method == "delete_entity") {
            const std::uint64_t eid = ExtractJsonU64(line, "entityId", 0u);
            const bool ok = scene_.DestroyEntitySubtree(eid);
            if (ok) {
                editNavMesh_.Clear();
                RebuildSparseWorld();
                RenderCurrentFrame();
            }
            return "{\"id\":" + std::to_string(reqId) + ",\"ok\":" + (ok ? "true" : "false") + "}";
        }

        if (method == "resize_viewport") {
            const auto w = static_cast<std::uint32_t>(std::max(16.0, ExtractJsonNumber(line, "width", 640.0)));
            const auto h = static_cast<std::uint32_t>(std::max(16.0, ExtractJsonNumber(line, "height", 360.0)));
            if (w != viewportW_ || h != viewportH_) {
                viewportW_ = w;
                viewportH_ = h;
                viewportRhi_.Resize(viewportW_, viewportH_);
                if (hudHost_) {
                    hudHost_->InjectResize(viewportW_, viewportH_);
                }
            }
            RenderCurrentFrame();
            std::ostringstream os;
            os << "{\"id\":" << reqId
               << ",\"ok\":true,\"width\":" << viewportRhi_.Width()
               << ",\"height\":" << viewportRhi_.Height()
               << ",\"dxgiSharedHandle\":" << reinterpret_cast<std::uintptr_t>(viewportRhi_.D3D11SharedTextureHandle())
               << ",\"frameRevision\":" << frameRevision_ << "}";
            return os.str();
        }

        if (method == "set_camera") {
            camera_.position.x = static_cast<float>(ExtractJsonNumber(line, "px", camera_.position.x));
            camera_.position.y = static_cast<float>(ExtractJsonNumber(line, "py", camera_.position.y));
            camera_.position.z = static_cast<float>(ExtractJsonNumber(line, "pz", camera_.position.z));
            camera_.target.x = static_cast<float>(ExtractJsonNumber(line, "tx", camera_.target.x));
            camera_.target.y = static_cast<float>(ExtractJsonNumber(line, "ty", camera_.target.y));
            camera_.target.z = static_cast<float>(ExtractJsonNumber(line, "tz", camera_.target.z));
            camera_.fovDegrees = static_cast<float>(ExtractJsonNumber(line, "fov", camera_.fovDegrees));
            camera_.orthoHalfHeight = std::clamp(
                static_cast<float>(ExtractJsonNumber(line, "orthoHalfHeight", camera_.orthoHalfHeight)),
                0.25f,
                150.0f);
            const bool ortho = ExtractJsonBool(
                line,
                "ortho",
                camera_.projection == aero_engine::CameraProjectionKind::Orthographic2D);
            camera_.projection = ortho
                ? aero_engine::CameraProjectionKind::Orthographic2D
                : aero_engine::CameraProjectionKind::Perspective3D;
            RenderCurrentFrame();
            return "{\"id\":" + std::to_string(reqId) + ",\"ok\":true,\"frameRevision\":" + std::to_string(frameRevision_) + "}";
        }

        if (method == "viewport_input") {
            const std::string kind = ExtractJsonString(line, "kind");
            const float dx = static_cast<float>(ExtractJsonNumber(line, "dx", 0.0));
            const float dy = static_cast<float>(ExtractJsonNumber(line, "dy", 0.0));
            const float wheel = static_cast<float>(ExtractJsonNumber(line, "wheel", 0.0));
            if (camera_.projection == aero_engine::CameraProjectionKind::Orthographic2D &&
                (kind == "orbit" || kind == "pan")) {
                const float aspect = viewportH_ > 0u
                    ? (static_cast<float>(viewportW_) / static_cast<float>(viewportH_))
                    : 1.7777778f;
                camera_.Pan(
                    -dx * 2.0f * camera_.orthoHalfHeight * aspect,
                    dy * 2.0f * camera_.orthoHalfHeight);
                RenderCurrentFrame();
            } else if (kind == "orbit") {
                camera_.Orbit(dx * 180.0f, dy * 120.0f);
                RenderCurrentFrame();
            } else if (kind == "pan") {
                camera_.Pan(-dx * 8.0f, dy * 8.0f);
                RenderCurrentFrame();
            } else if (wheel != 0.0f) {
                camera_.Zoom(wheel);
                RenderCurrentFrame();
            }
            return "{\"id\":" + std::to_string(reqId) + ",\"ok\":true,\"frameRevision\":" + std::to_string(frameRevision_) + "}";
        }

        if (method == "pick_rect") {
            const int x0 = static_cast<int>(ExtractJsonNumber(line, "x0", 0.0));
            const int y0 = static_cast<int>(ExtractJsonNumber(line, "y0", 0.0));
            const int x1 = static_cast<int>(ExtractJsonNumber(line, "x1", static_cast<double>(x0)));
            const int y1 = static_cast<int>(ExtractJsonNumber(line, "y1", static_cast<double>(y0)));
            const auto hits = (playing_ && playWorld_)
                ? aero_engine::WorldRenderer::PickEntitiesInRect(viewportRhi_, playWorld_->LiveEntities(), x0, y0, x1, y1, true)
                : aero_engine::WorldRenderer::PickEntitiesInRect(viewportRhi_, scene_, x0, y0, x1, y1, true);
            if (!hits.empty()) {
                selectedEntityId_ = hits.front();
                RenderCurrentFrame();
            }
            std::ostringstream os;
            os << "{\"id\":" << reqId << ",\"ok\":true,\"entityIds\":[";
            for (std::size_t i = 0; i < hits.size(); ++i) {
                if (i > 0) os << ',';
                os << hits[i];
            }
            os << "]}";
            return os.str();
        }

        if (method == "begin_asset_drag") {
            dragGhostAssetPath_ = ExtractJsonString(line, "assetPath");
            dragGhostActive_ = true;
            RenderCurrentFrame();
            return "{\"id\":" + std::to_string(reqId) + ",\"ok\":true}";
        }
        if (method == "update_asset_drag") {
            const float nx = static_cast<float>(ExtractJsonNumber(line, "normX", 0.5));
            const float ny = static_cast<float>(ExtractJsonNumber(line, "normY", 0.5));
            const bool snap = ExtractJsonBool(line, "snap", false);
            const float step = static_cast<float>(ExtractJsonNumber(line, "gridStep", 0.5));
            UpdateDragHitFromViewportNorm(nx, ny, snap, step);
            dragGhostActive_ = true;
            RenderCurrentFrame();
            return "{\"id\":" + std::to_string(reqId) + ",\"ok\":true,\"frameRevision\":" + std::to_string(frameRevision_) + "}";
        }
        if (method == "commit_asset_drop") {
            dragGhostActive_ = false;
            const std::string dropPath = ExtractJsonString(line, "assetPath", dragGhostAssetPath_);
            const std::filesystem::path assetP(dropPath);
            const std::string stem = assetP.stem().string();
            const std::string ext = ToLowerExt(assetP);
            auto& spawned = scene_.CreateEntity(stem.empty() ? "DroppedAsset" : stem);
            spawned.localTransform.position = dragGhostPos_;

            if (ext == ".png" || ext == ".tga" || ext == ".bmp") {
                aero_engine::Sprite2DData sp{};
                sp.texturePath = dropPath;
                spawned.sprite2D = std::move(sp);
            } else if (ext == ".amob" || ext == ".riv") {
                aero_engine::MotionSceneData ms{};
                ms.sourcePath = dropPath;
                spawned.motionScene = std::move(ms);
            } else if (ext == ".xaml") {
                aero_engine::UiDocumentMountData ui{};
                ui.xamlPath = dropPath;
                ui.worldSpace = true;
                ui.depthOcclude = true;
                spawned.uiDocumentMount = std::move(ui);
            } else if (ext == ".wav" || ext == ".ogg") {
                aero_engine::AudioSourceData as{};
                as.clipPath = dropPath;
                as.spatial3D = true;
                spawned.audioSource = std::move(as);
            } else if (ext == ".aseq") {
                aero_engine::SequencerPlayerData sp{};
                sp.clipPath = dropPath;
                sp.playOnStart = true;
                spawned.sequencerPlayer = std::move(sp);
            } else if (ext == ".ascene" || ext == ".aprefab") {
                aero_engine::PrefabInstanceData pf{};
                pf.prefabPath = dropPath;
                spawned.prefabInstance = std::move(pf);
            } else {
                aero_engine::MeshRenderer3D mr{};
                if (ext == ".gltf" || ext == ".glb") {
                    mr.primitive = aero_engine::MeshPrimitiveKind::ExternalGltf;
                    mr.meshPath = dropPath;
                    spawned.localTransform.position.y += 0.5f;
                    std::filesystem::path fullGltf(dropPath);
                    if (fullGltf.is_relative() && !projectRoot_.empty()) {
                        fullGltf = projectRoot_ / fullGltf;
                    }
                    aero_engine::GltfSceneAsset gltfAsset{};
                    if (aero_engine::GltfLoader::LoadFromFile(fullGltf, gltfAsset, nullptr) &&
                        !gltfAsset.animations.empty()) {
                        aero_engine::Animator3DData anim{};
                        anim.clipName = gltfAsset.animations[0].name;
                        anim.playing = true;
                        anim.loop = true;
                        spawned.animator3D = std::move(anim);
                    }
                } else {
                    spawned.localTransform.position.y += 0.5f;
                    if (ext == ".amat") mr.materialPath = dropPath;
                }
                spawned.mesh3D = std::move(mr);
            }
            selectedEntityId_ = spawned.id;
            RebuildSparseWorld();
            RenderCurrentFrame();
            return "{\"id\":" + std::to_string(reqId) + ",\"ok\":true,\"entityId\":" + std::to_string(spawned.id) + "}";
        }
        if (method == "cancel_asset_drag") {
            dragGhostActive_ = false;
            RenderCurrentFrame();
            return "{\"id\":" + std::to_string(reqId) + ",\"ok\":true}";
        }

        if (method == "play") {
            if (!projectRoot_.empty() && std::filesystem::exists(projectRoot_ / "project.aeroproj")) {
                projJson_ = ReadTextFile(projectRoot_ / "project.aeroproj");
            }
            const bool fastPreview = ExtractJsonString(line, "previewScriptOptLevel", "") == "O0";
            const std::string_view previewOptLevel = fastPreview ? "O0" : "";
            std::string err;
            if (!CompileProjectScripts(&err, previewOptLevel)) {
                return "{\"id\":" + std::to_string(reqId) + ",\"ok\":false,\"error\":\"" +
                       JsonEscape(err.empty() ? "Project script compilation failed" : err) + "\"}";
            }
            if (!hudHost_ && !activeHudXamlRelPath_.empty() &&
                std::filesystem::exists(projectRoot_ / activeHudXamlRelPath_)) {
                (void)RebuildLiveHud(activeHudXamlRelPath_, ReadTextFile(projectRoot_ / activeHudXamlRelPath_), nullptr);
            }
            playApi_ = std::make_unique<realscript::game::GameApi>(
                realscript::game::createIsolatedHeap(),
                std::make_shared<realscript::runtime::NativeHandleRegistry>());
            aero_engine::RegisterEngineScriptBindings(*playApi_);
            const auto isolatedProg = realscript::game::GameProgram::fromProgramImage(
                compiledProgram_.program(),
                playApi_->bindings(),
                compiledProgram_.languageMetadata(),
                playApi_->heap(),
                playApi_->nativeHandles());
            auto prefabThunk = [](void* ud, const realscript::text::AssetGuid&, std::string_view fallbackPath) -> const aero_engine::SceneDocument* {
                return static_cast<AeroRuntimeHostSession*>(ud)->ResolveCachedPrefab(fallbackPath);
            };
            playWorld_ = std::make_unique<aero_engine::EngineWorld>();
            playWorld_->SetAssetRootDir(projectRoot_);
            playWorld_->SetPrefabResolver(aero_engine::PrefabResolver(prefabThunk, this));
            if (!projJson_.empty()) {
                (void)playWorld_->Input().ApplyProjectJsonBindings(projJson_);
            }
            const std::string req2D = ExtractJsonString(line, "physicsBackend2D", cfgBackend2D_);
            const std::string req3D = ExtractJsonString(line, "physicsBackend3D", cfgBackend3D_);
            playWorld_->Physics().SetBackend2D(
                req2D == "Box2D" ? aero_engine::PhysicsBackend2DKind::Box2D : aero_engine::PhysicsBackend2DKind::Deterministic);
            playWorld_->Physics().SetBackend3D(
                req3D == "Jolt" ? aero_engine::PhysicsBackend3DKind::Jolt : aero_engine::PhysicsBackend3DKind::Deterministic);
            const bool ok = playWorld_->InitializeFromProgram(
                isolatedProg,
                scene_,
                realscript::game::SceneExecutionMode::Play,
                aero_engine::PrefabResolver(prefabThunk, this),
                &err);
            playing_ = ok;
            fastPreviewScripts_ = ok && fastPreview;
            paused_ = false;
            ejectedCamera_ = false;
            prePlayEditorCamera_ = camera_;
            autonomousPlayTicks_ = 0u;
            lastPolledPlayFrameCount_ = 0u;
            lastSyncedHudRev_ = 0u;
            lastSyncedHudVsmState_.clear();
#if defined(AERO_ENGINE_HAS_GAMEPACK_BRIDGE)
            if (ok && hudHost_ && hudHost_->View()) {
                (void)playWorld_->BindHudView(*hudHost_->View());
            }
#endif
            if (ok) {
                SyncPlayHudToHost();
                if (hudHost_) hudHost_->StepFrame(1.0f / 60.0f, false);
            }
            RenderCurrentFrame();
            return "{\"id\":" + std::to_string(reqId) + ",\"ok\":" + (ok ? "true" : "false") +
                   ",\"error\":\"" + JsonEscape(err) + "\"}";
        }
        if (method == "pause") {
            paused_ = !paused_;
            PublishTelemetryToSharedMemory();
            return "{\"id\":" + std::to_string(reqId) + ",\"ok\":true,\"paused\":" + (paused_ ? "true" : "false") + "}";
        }
        if (method == "step") {
            const double dt = ExtractJsonNumber(line, "dt", 1.0 / 60.0);
            if (playing_ && playWorld_) {
                playWorld_->SetViewportDimensions(viewportW_, viewportH_);
                DrainHudCommandsFromHost();
                playWorld_->StepPlayFrame(dt);
                SyncPlayHudToHost();
                if (hudHost_) {
                    hudHost_->StepFrame(static_cast<float>(dt), false);
                    DrainHudCommandsFromHost();
                }
                elapsedSec_ += dt;
                RenderCurrentFrame();
            }
            return "{\"id\":" + std::to_string(reqId) + ",\"ok\":true,\"frameRevision\":" + std::to_string(frameRevision_) + "}";
        }
        if (method == "send_input" || method == "input_action") {
            std::string act = ExtractJsonString(line, "action");
            if (act.empty()) act = ExtractJsonString(line, "inputAction");
            const bool pressed = ExtractJsonBool(line, "pressed", true);
            bool ok = false;
            if (playing_ && playWorld_ && !act.empty()) {
                playWorld_->SetInputAction(act, pressed);
                ok = true;
            }
            return "{\"id\":" + std::to_string(reqId) + ",\"ok\":" + (ok ? "true" : "false") + "}";
        }
        if (method == "feed_key" || method == "input_key") {
            std::uint32_t code = static_cast<std::uint32_t>(ExtractJsonU64(line, "keyCode", 0u));
            if (code == 0u) {
                code = aero_engine::InputMap::ParseKeyName(ExtractJsonString(line, "key"));
            }
            const bool down = ExtractJsonBool(line, "down", ExtractJsonBool(line, "pressed", true));
            bool ok = false;
            if (playing_ && playWorld_ && code != 0u) {
                playWorld_->FeedKeyState(code, down);
                ok = true;
            }
            return "{\"id\":" + std::to_string(reqId) + ",\"ok\":" + (ok ? "true" : "false") + "}";
        }
        if (method == "feed_mouse" || method == "input_mouse") {
            const double dx = ExtractJsonNumber(line, "dx", 0.0);
            const double dy = ExtractJsonNumber(line, "dy", 0.0);
            const bool hasNormX = line.find("\"normX\"") != std::string_view::npos;
            const bool hasNormY = line.find("\"normY\"") != std::string_view::npos;
            const double normX = ExtractJsonNumber(line, "normX", 0.5);
            const double normY = ExtractJsonNumber(line, "normY", 0.5);
            const bool hasWheel = line.find("\"wheelDelta\"") != std::string_view::npos;
            const double wheelDelta = ExtractJsonNumber(line, "wheelDelta", 0.0);
            int btn = -1;
            if (line.find("\"button\"") != std::string_view::npos) {
                const std::string btnStr = ExtractJsonString(line, "button");
                if (!btnStr.empty()) {
                    btn = aero_engine::InputMap::ParseMouseButtonName(btnStr);
                } else {
                    btn = static_cast<int>(ExtractJsonNumber(line, "button", -1.0));
                }
            }
            const bool down = ExtractJsonBool(line, "down", ExtractJsonBool(line, "pressed", true));
            bool ok = false;
            if (playing_ && playWorld_) {
                if (hasNormX && hasNormY) {
                    playWorld_->Input().FeedMousePos(normX, normY);
                    const bool overHud = !ejectedCamera_ && IsHudPixelOpaqueAtNorm(normX, normY);
                    playWorld_->Input().SetMouseOverHud(overHud);
                    if (hudHost_ && !ejectedCamera_) {
                        const float px = static_cast<float>(normX * static_cast<double>(viewportW_));
                        const float py = static_cast<float>(normY * static_cast<double>(viewportH_));
                        if (btn >= 0 && btn <= 2) {
                            const auto pbtn = (btn == 1) ? aero::PointerButton::Right
                                            : (btn == 2) ? aero::PointerButton::Middle
                                                         : aero::PointerButton::Left;
                            hudHost_->InjectPointerButton(px, py, pbtn, down);
                        } else if (hasWheel) {
                            hudHost_->InjectMouseWheel(px, py, 0.0f, static_cast<float>(wheelDelta));
                        } else {
                            hudHost_->InjectPointerMove(px, py);
                        }
                        hudHost_->StepFrame(0.0f, false);
                        if (overHud || wasOverHud_ || (btn >= 0 && btn <= 2)) {
                            hudDirty_ = true;
                        }
                        wasOverHud_ = overHud;
                        DrainHudCommandsFromHost();
                    }
                }
                if (line.find("\"dx\"") != std::string_view::npos || line.find("\"dy\"") != std::string_view::npos) {
                    playWorld_->Input().FeedMouseDelta(dx, dy);
                }
                if (hasWheel) {
                    playWorld_->Input().FeedMouseWheel(wheelDelta);
                }
                if (btn >= 0 && btn <= 4) {
                    playWorld_->Input().FeedMouseButton(btn, down);
                }
                ok = true;
            }
            return "{\"id\":" + std::to_string(reqId) + ",\"ok\":" + (ok ? "true" : "false") + "}";
        }
        if (method == "bake_navmesh_3d") {
            aero_engine::NavMeshBakeSettings settings{};
            settings.cellSize = static_cast<float>(ExtractJsonNumber(line, "cellSize", 0.5));
            settings.agentRadius = static_cast<float>(ExtractJsonNumber(line, "agentRadius", 0.35));
            settings.agentHeight = static_cast<float>(ExtractJsonNumber(line, "agentHeight", 1.8));
            settings.agentMaxClimb = static_cast<float>(ExtractJsonNumber(line, "agentMaxClimb", 0.45));
            settings.agentMaxSlopeDeg = static_cast<float>(ExtractJsonNumber(line, "agentMaxSlopeDeg", 46.0));
            (void)editNavMesh_.BakeFromScene(scene_, settings, projectRoot_);
            std::size_t walkableCells = editNavMesh_.WalkableCellCount();
            if (playing_ && playWorld_) {
                walkableCells = playWorld_->BakeNavMesh3D(settings);
            }
            drawNavMeshGizmos_ = true;
            RenderCurrentFrame();
            std::ostringstream os;
            os << "{\"id\":" << reqId
               << ",\"ok\":true,\"walkableCells\":" << walkableCells
               << ",\"drawNavMeshGizmos\":true"
               << ",\"frameRevision\":" << frameRevision_ << "}";
            return os.str();
        }
        if (method == "toggle_navmesh_gizmos" || method == "set_navmesh_gizmos") {
            if (method == "toggle_navmesh_gizmos") {
                drawNavMeshGizmos_ = !drawNavMeshGizmos_;
            } else {
                drawNavMeshGizmos_ = ExtractJsonBool(
                    line, "enabled", ExtractJsonBool(line, "visible", !drawNavMeshGizmos_));
            }
            RenderCurrentFrame();
            const std::size_t walkableCells = (playing_ && playWorld_ && !playWorld_->ActiveNavMesh3D().Empty())
                ? playWorld_->ActiveNavMesh3D().WalkableCellCount()
                : editNavMesh_.WalkableCellCount();
            std::ostringstream os;
            os << "{\"id\":" << reqId
               << ",\"ok\":true,\"enabled\":" << (drawNavMeshGizmos_ ? "true" : "false")
               << ",\"drawNavMeshGizmos\":" << (drawNavMeshGizmos_ ? "true" : "false")
               << ",\"walkableCells\":" << walkableCells
               << ",\"frameRevision\":" << frameRevision_ << "}";
            return os.str();
        }
        if (method == "set_tilemap_render_options") {
            dimInactiveTilemapLayers_ = ExtractJsonBool(line, "dimInactive", dimInactiveTilemapLayers_);
            tilemapDebugOverlayMode_ = static_cast<int>(ExtractJsonNumber(line, "debugOverlay", tilemapDebugOverlayMode_));
            RenderCurrentFrame();
            return "{\"id\":" + std::to_string(reqId) + ",\"ok\":true,\"frameRevision\":" + std::to_string(frameRevision_) + "}";
        }
        if (method == "get_hud_state") {
            std::ostringstream os;
            os << "{\"id\":" << reqId << ",\"ok\":true";
            if (playing_ && playWorld_) {
                AppendHudTelemetryFields(os);
            } else {
                os << ",\"hudRevision\":0,\"hudState\":\"\",\"hudElements\":{}";
            }
            os << "}";
            return os.str();
        }
        if (method == "toggle_eject_camera" || method == "set_eject_camera") {
            const bool targetEject = (method == "toggle_eject_camera")
                ? !ejectedCamera_
                : ExtractJsonBool(line, "ejected", !ejectedCamera_);
            if (playing_ && playWorld_) {
                if (targetEject && !ejectedCamera_) {
                    camera_ = activePlayRenderCamera_;
                }
                ejectedCamera_ = targetEject;
                RenderCurrentFrame();
            } else {
                ejectedCamera_ = false;
            }
            return "{\"id\":" + std::to_string(reqId) + ",\"ok\":true,\"ejected\":" +
                   (ejectedCamera_ ? "true" : "false") + ",\"frameRevision\":" + std::to_string(frameRevision_) + "}";
        }
        if (method == "stop") {
            const bool keepChanges = ExtractJsonBool(line, "keepChanges", false);
            std::string keptSceneText;
            if (keepChanges && playing_ && playWorld_) {
                aero_engine::SceneDocument keptDoc = playWorld_->ExportLiveSceneDocument(scene_.SceneName());
                keptSceneText = keptDoc.SerializeToText();
                scene_ = std::move(keptDoc);
                RebuildSparseWorld();
            }
            if (playing_) {
                camera_ = prePlayEditorCamera_;
            }
            playing_ = false;
            paused_ = false;
            ejectedCamera_ = false;
            if (playWorld_) {
#if defined(AERO_ENGINE_HAS_GAMEPACK_BRIDGE)
                playWorld_->UnbindHudView();
#endif
                playWorld_.reset();
            }
            playApi_.reset();
            RenderCurrentFrame();
            renderer_.TrimTextureCache(viewportRhi_, 128u * 1024u * 1024u);
            std::ostringstream os;
            os << "{\"id\":" << reqId << ",\"ok\":true,\"frameRevision\":" << frameRevision_;
            if (!keptSceneText.empty()) {
                os << ",\"keptSceneText\":\"" << JsonEscape(keptSceneText) << "\"";
            }
            os << "}";
            return os.str();
        }
        if (method == "hot_reload_script") {
            std::string err;
            const bool ok = CompileProjectScripts(&err, fastPreviewScripts_ ? "O0" : "");
            if (ok && playing_ && playWorld_) {
                (void)playWorld_->HotReloadScripts(compiledProgram_, &compiledMeta_);
            }
            return "{\"id\":" + std::to_string(reqId) + ",\"ok\":" + (ok ? "true" : "false") +
                   ",\"error\":\"" + JsonEscape(err) + "\"}";
        }
        if (method == "hot_reload_xaml") {
            const std::string relPath = ExtractJsonString(line, "path");
            const std::string xamlText = ExtractJsonString(line, "xamlText");
            std::string err;
            const bool ok = RebuildLiveHud(relPath, xamlText, &err);
#if defined(AERO_ENGINE_HAS_GAMEPACK_BRIDGE)
            if (ok && playing_ && playWorld_ && hudHost_ && hudHost_->View()) {
                (void)playWorld_->BindHudView(*hudHost_->View());
                hudHost_->StepFrame(1.0f / 60.0f, true);
            }
#endif
            if (ok) RenderCurrentFrame();
            return "{\"id\":" + std::to_string(reqId) + ",\"ok\":" + (ok ? "true" : "false") +
                   ",\"xamlReloadGeneration\":" + std::to_string(xamlReloadGen_) +
                   ",\"error\":\"" + JsonEscape(err) + "\"}";
        }

        if (method == "poll_frame") {
            const bool includeRgba = ExtractJsonBool(line, "includeRgba", viewportRhi_.D3D11SharedTextureHandle() == nullptr);
            if (playing_ && !paused_ && playWorld_) {
                if (autonomousPlayTicks_ == 0u || (includeRgba && playWorld_->FrameCount() == lastPolledPlayFrameCount_)) {
                    StepAutonomousPlayTick(1.0 / 60.0);
                }
                lastPolledPlayFrameCount_ = playWorld_->FrameCount();
            }
            const aero_engine::ViewportCamera& renderCam = EffectiveRenderCamera();
            const float aspect = viewportH_ > 0u ? static_cast<float>(viewportW_) / static_cast<float>(viewportH_) : 1.777f;
            const auto viewMat = renderCam.ViewMatrix();
            const auto projMat = renderCam.ProjMatrix(aspect);

            std::string rgbaHex;
            if (includeRgba) {
                std::vector<std::uint8_t> rgba;
                if (viewportRhi_.ReadbackColorRgba(rgba)) {
                    if (playing_ && playWorld_ && !ejectedCamera_ && !hudHost_) {
                        playWorld_->CompositeHudOverlayRgba(rgba, viewportRhi_.Width(), viewportRhi_.Height());
                    }
                    rgbaHex = HexEncodeBytes(rgba);
                }
            }

            std::ostringstream os;
            os << "{\"id\":" << reqId
               << ",\"ok\":true"
               << ",\"frameRevision\":" << frameRevision_
               << ",\"width\":" << viewportRhi_.Width()
               << ",\"height\":" << viewportRhi_.Height()
               << ",\"rhiBackend\":\"" << viewportRhi_.BackendName() << "\""
               << ",\"dxgiSharedHandle\":" << reinterpret_cast<std::uintptr_t>(viewportRhi_.D3D11SharedTextureHandle())
               << ",\"ejected\":" << (ejectedCamera_ ? "true" : "false")
               << ",\"cameraPos\":[" << renderCam.position.x << "," << renderCam.position.y << "," << renderCam.position.z << "]"
               << ",\"viewMatrix\":[";
            for (std::size_t i = 0; i < 16u; ++i) {
                if (i > 0) os << ',';
                os << viewMat.m[i];
            }
            os << "],\"projMatrix\":[";
            for (std::size_t i = 0; i < 16u; ++i) {
                if (i > 0) os << ',';
                os << projMat.m[i];
            }
            os << "]";
            AppendHudTelemetryFields(os);
            if (!rgbaHex.empty()) {
                os << ",\"rgbaHex\":\"" << rgbaHex << "\"";
            }
            os << "}";
            return os.str();
        }

        if (method == "shutdown") {
            outShouldExit = true;
            return "{\"id\":" + std::to_string(reqId) + ",\"ok\":true}";
        }

        return "{\"id\":" + std::to_string(reqId) + ",\"ok\":false,\"error\":\"unknown_method\"}";
    }

private:
    std::filesystem::path projectRoot_;
    std::filesystem::path activeScenePath_;
    std::string projJson_;
    std::string activeHudXamlRelPath_;
    std::string cfgBackend2D_ = "Deterministic";
    std::string cfgBackend3D_ = "Deterministic";
    std::string cfgAudioBackend_ = "Headless";
    bool forceSoftware_ = false;
    std::uint32_t viewportW_ = 640u;
    std::uint32_t viewportH_ = 360u;

    aero_bridge::shm::ShmChannel shmChannel_;

    realscript::game::GameApi scriptApi_;
    std::shared_ptr<realscript::compiler::CompilerSession> compilerSession_;
    std::unique_ptr<realscript::game::GameScriptCompiler> scriptCompiler_;
    realscript::game::GameProgram compiledProgram_;
    realscript::game::ScriptMetadataRegistry compiledMeta_;
    bool hasCompiledProgram_ = false;
    std::uint64_t lastCompileSignature_ = 0u;
    bool fastPreviewScripts_ = false;

    aero_engine::SceneDocument scene_;
    aero_engine::ecs::SparseSetWorld sparseWorld_;
    aero_engine::NavMesh3D editNavMesh_;
    bool drawNavMeshGizmos_ = false;
    bool dimInactiveTilemapLayers_ = false;
    int tilemapDebugOverlayMode_ = 0;
    bool drawWorldGrid_ = true;
    std::unordered_map<std::string, std::unique_ptr<aero_engine::SceneDocument>> prefabCache_;
    aero_engine::LightRhiTarget viewportRhi_;
    aero_engine::WorldRenderer renderer_;
    aero_engine::ViewportCamera camera_;
    aero_engine::ViewportCamera prePlayEditorCamera_;
    aero_engine::ViewportCamera activePlayRenderCamera_;
    std::unique_ptr<aero::AeroAppHost> hudHost_;
    std::unique_ptr<realscript::game::GameApi> playApi_;
    std::unique_ptr<aero_engine::EngineWorld> playWorld_;

    std::uint64_t selectedEntityId_ = 0u;
    std::uint64_t frameRevision_ = 0u;
    std::uint64_t xamlReloadGen_ = 0u;
    std::uint64_t autonomousPlayTicks_ = 0u;
    std::uint64_t lastPolledPlayFrameCount_ = 0u;
    std::uint64_t lastSyncedHudRev_ = 0u;
    std::string lastSyncedHudVsmState_;
    std::map<std::string, std::string> lastSyncedHudData_;
    std::vector<std::uint8_t> hudRgbaCache_;
    std::uint32_t hudRgbaW_ = 0u;
    std::uint32_t hudRgbaH_ = 0u;
    std::uint64_t hudRasterRev_ = 0u;
    bool hudDirty_ = true;
    bool wasOverHud_ = false;
    double elapsedSec_ = 0.0;
    float lastSimMs_ = 0.0f;
    bool playing_ = false;
    bool paused_ = false;
    bool ejectedCamera_ = false;

    bool dragGhostActive_ = false;
    std::string dragGhostAssetPath_;
    aero_engine::FloatVec3 dragGhostPos_{0.0f, 0.5f, 0.0f};
    aero_engine::FloatVec3 dragGhostNormal_{0.0f, 1.0f, 0.0f};
    std::string lastHotReloadedXaml_;
};

} // namespace

int main(int argc, char** argv) {
    std::filesystem::path projectDir;
    std::string pipeName;
    std::string shmName;
    bool forceSoftware = false;
    bool selfTest = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--project" && i + 1 < argc) {
            projectDir = argv[++i];
        } else if (arg == "--aero-ipc" && i + 1 < argc) {
            pipeName = argv[++i];
        } else if (arg == "--aero-shm" && i + 1 < argc) {
            shmName = argv[++i];
        } else if (arg == "--software" || arg == "--headless") {
            forceSoftware = true;
        } else if (arg == "--self-test") {
            selfTest = true;
        }
    }

    const bool deferPlayAssets = (!pipeName.empty() && !selfTest);
    AeroRuntimeHostSession host;
    if (!host.Initialize(projectDir, shmName, forceSoftware, deferPlayAssets)) {
        return 1;
    }

    if (selfTest) {
        bool exitFlag = false;
        const std::string hs = host.HandleRpcLine("{\"id\":1,\"method\":\"handshake\"}", "selftest", exitFlag);
        const std::string pf = host.HandleRpcLine("{\"id\":2,\"method\":\"poll_frame\",\"includeRgba\":true}", "selftest", exitFlag);
        if (hs.find("\"ok\":true") == std::string::npos || pf.find("\"ok\":true") == std::string::npos) {
            return 2;
        }
        std::printf("[aero_runtime_host] self-test passed\n");
        return 0;
    }

#ifdef _WIN32
    if (!pipeName.empty()) {
        const std::string rawPipeId = pipeName.rfind("\\\\.\\pipe\\", 0) == 0
            ? pipeName.substr(9u)
            : pipeName;
        const std::string fullPipe = pipeName.rfind("\\\\.\\pipe\\", 0) == 0
            ? pipeName
            : ("\\\\.\\pipe\\" + pipeName);
        HANDLE hPipe = CreateNamedPipeA(
            fullPipe.c_str(),
            PIPE_ACCESS_DUPLEX,
            PIPE_TYPE_BYTE | PIPE_READMODE_BYTE | PIPE_WAIT,
            1,
            1024 * 1024,
            1024 * 1024,
            0,
            nullptr);
        if (hPipe == INVALID_HANDLE_VALUE) {
            std::fprintf(stderr, "Failed to create pipe: %s\n", fullPipe.c_str());
            return 3;
        }

        const BOOL connected = ConnectNamedPipe(hPipe, nullptr)
            ? TRUE
            : (GetLastError() == ERROR_PIPE_CONNECTED ? TRUE : FALSE);
        if (!connected) {
            CloseHandle(hPipe);
            return 4;
        }

        std::string readBuf;
        char chunk[4096];
        bool shouldExit = false;
        auto lastTickTime = std::chrono::steady_clock::now();

        while (!shouldExit) {
            // 1. Drain high-frequency lock-free Shared-Memory SPSC command ring
            (void)host.DrainSharedMemoryCommands();

            // 2. Non-blocking check for Named Pipe control RPC lines
            DWORD availBytes = 0;
            bool pipeAlive = (PeekNamedPipe(hPipe, nullptr, 0, nullptr, &availBytes, nullptr) != FALSE);
            if (!pipeAlive) {
                break;
            }
            while (availBytes > 0 && !shouldExit) {
                DWORD bytesRead = 0;
                const DWORD toRead = std::min<DWORD>(availBytes, sizeof(chunk));
                if (!ReadFile(hPipe, chunk, toRead, &bytesRead, nullptr) || bytesRead == 0) {
                    pipeAlive = false;
                    break;
                }
                readBuf.append(chunk, bytesRead);
                std::size_t nl = std::string::npos;
                while ((nl = readBuf.find('\n')) != std::string::npos) {
                    std::string line = readBuf.substr(0, nl);
                    if (!line.empty() && line.back() == '\r') line.pop_back();
                    readBuf.erase(0, nl + 1u);
                    if (line.empty()) continue;

                    std::string resp = host.HandleRpcLine(line, rawPipeId, shouldExit);
                    resp.push_back('\n');
                    DWORD written = 0;
                    WriteFile(hPipe, resp.data(), static_cast<DWORD>(resp.size()), &written, nullptr);
                    if (shouldExit) break;
                }
                if (shouldExit) break;
                if (!PeekNamedPipe(hPipe, nullptr, 0, nullptr, &availBytes, nullptr)) {
                    pipeAlive = false;
                    break;
                }
            }
            if (!pipeAlive || shouldExit) break;

            // 3. Autonomous fixed-tick simulation when Play Mode is active; low-power wake wait when idle
            const auto now = std::chrono::steady_clock::now();
            if (host.IsPlaying()) {
                const double elapsed = std::chrono::duration<double>(now - lastTickTime).count();
                if (elapsed >= (1.0 / 60.0)) {
                    lastTickTime = now;
                    host.StepAutonomousPlayTick(std::min(elapsed, 0.05));
                } else {
                    host.Shm().WaitForWakeOrTimeout(2u);
                }
            } else {
                lastTickTime = now;
                host.Shm().WaitForWakeOrTimeout(4u);
            }
        }

        FlushFileBuffers(hPipe);
        DisconnectNamedPipe(hPipe);
        CloseHandle(hPipe);
        return 0;
    }
#endif

    // Stdin/Stdout JSON-RPC fallback mode
    std::string line;
    bool shouldExit = false;
    while (!shouldExit && std::getline(std::cin, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) continue;
        std::cout << host.HandleRpcLine(line, "stdio", shouldExit) << "\n" << std::flush;
    }
    return 0;
}
