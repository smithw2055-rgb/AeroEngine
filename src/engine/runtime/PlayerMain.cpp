#include "aero_engine/runtime/PlayerMain.hpp"

#include "aero_engine/ecs/SparseSetWorld.hpp"
#include "aero_engine/render/WorldRenderer.hpp"
#include "aero_engine/rhi/LightRhi.hpp"
#include "aero_engine/runtime/EngineWorld.hpp"
#include "aero_engine/world/SceneDocument.hpp"
#include "aero/app/AeroAppHost.hpp"
#include "aero/motion/MotionBinaryCodec.hpp"
#include "realscript/bytecode/Bytecode.h"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <unordered_map>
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

#if defined(_CPPRTTI) || defined(__GXX_RTTI)
#error "AeroEngine PlayerMain.cpp must compile with RTTI disabled (/GR- / -fno-rtti)"
#endif

namespace aero_engine {

namespace {

constexpr std::uint32_t kPakMagic = 0x4B415041u; // "APAK"
constexpr std::uint32_t kTrailerMagic = 0x4C525441u; // "ATRL" (optional self-contained exe trailer)
constexpr std::uint64_t kFnvOffset = 1469598103934665603ULL;
constexpr std::uint64_t kFnvPrime = 1099511628211ULL;

std::uint64_t ComputeFnv1a64(const std::uint8_t* data, std::size_t size) noexcept {
    std::uint64_t h = kFnvOffset;
    for (std::size_t i = 0; i < size; ++i) {
        h ^= data[i];
        h *= kFnvPrime;
    }
    return h;
}

bool ReadU32(const std::vector<std::uint8_t>& b, std::size_t& o, std::uint32_t& v) noexcept {
    if (o + 4u > b.size()) return false;
    v = static_cast<std::uint32_t>(b[o]) |
        (static_cast<std::uint32_t>(b[o + 1u]) << 8u) |
        (static_cast<std::uint32_t>(b[o + 2u]) << 16u) |
        (static_cast<std::uint32_t>(b[o + 3u]) << 24u);
    o += 4u;
    return true;
}

bool ReadU64(const std::vector<std::uint8_t>& b, std::size_t& o, std::uint64_t& v) noexcept {
    std::uint32_t lo = 0u, hi = 0u;
    if (!ReadU32(b, o, lo) || !ReadU32(b, o, hi)) return false;
    v = static_cast<std::uint64_t>(lo) | (static_cast<std::uint64_t>(hi) << 32u);
    return true;
}

std::string NormalizeVfsPath(std::string_view p) {
    std::string out(p);
    for (char& ch : out) {
        if (ch == '\\') ch = '/';
    }
    while (!out.empty() && out.front() == '/') {
        out.erase(out.begin());
    }
    return out;
}

struct PakEntrySlice {
    realscript::text::AssetGuid guid{};
    std::string path;
    std::size_t offset = 0u;
    std::size_t size = 0u;
};

class SlimPakVfs {
public:
    bool LoadFromFile(const std::filesystem::path& pakPath) {
        std::ifstream in(pakPath, std::ios::binary | std::ios::ate);
        if (!in.is_open()) return false;
        const auto sz = in.tellg();
        if (sz < 32) return false;
        std::vector<std::uint8_t> raw(static_cast<std::size_t>(sz));
        in.seekg(0, std::ios::beg);
        in.read(reinterpret_cast<char*>(raw.data()), static_cast<std::streamsize>(raw.size()));
        return LoadFromBytes(std::move(raw));
    }

    // Supports self-contained single-file executables where [pakBytes][u64 pakSize][u32 kTrailerMagic] is appended
    bool TryLoadAppendedFromExe(const std::filesystem::path& exePath) {
        std::ifstream in(exePath, std::ios::binary | std::ios::ate);
        if (!in.is_open()) return false;
        const auto totalEnd = in.tellg();
        if (totalEnd < 44) return false;
        const std::uint64_t fileLen = static_cast<std::uint64_t>(totalEnd);
        in.seekg(static_cast<std::streamoff>(fileLen - 12u), std::ios::beg);
        std::vector<std::uint8_t> tail(12u);
        in.read(reinterpret_cast<char*>(tail.data()), 12);
        std::size_t off = 0u;
        std::uint64_t pakSize = 0u;
        std::uint32_t trMagic = 0u;
        if (!ReadU64(tail, off, pakSize) || !ReadU32(tail, off, trMagic)) return false;
        if (trMagic != kTrailerMagic || pakSize < 32u || pakSize + 12u > fileLen) return false;

        std::vector<std::uint8_t> pakBuf(static_cast<std::size_t>(pakSize));
        in.seekg(static_cast<std::streamoff>(fileLen - 12u - pakSize), std::ios::beg);
        in.read(reinterpret_cast<char*>(pakBuf.data()), static_cast<std::streamsize>(pakSize));
        return LoadFromBytes(std::move(pakBuf));
    }

    bool LoadFromBytes(std::vector<std::uint8_t> raw) {
        bytes_ = std::move(raw);
        entries_.clear();
        byPath_.clear();
        prefabCache_.clear();

        std::size_t off = 0u;
        std::uint32_t magic = 0u, ver = 0u, count = 0u, flags = 0u;
        std::uint64_t indexOff = 0u, totalSz = 0u;
        if (!ReadU32(bytes_, off, magic) || !ReadU32(bytes_, off, ver) ||
            !ReadU32(bytes_, off, count) || !ReadU32(bytes_, off, flags) ||
            !ReadU64(bytes_, off, indexOff) || !ReadU64(bytes_, off, totalSz)) {
            return false;
        }
        if (magic != kPakMagic || ver != 1u || indexOff > bytes_.size() || totalSz > bytes_.size()) {
            return false;
        }

        off = static_cast<std::size_t>(indexOff);
        entries_.reserve(count);
        for (std::uint32_t i = 0u; i < count; ++i) {
            std::uint64_t gh = 0u, gl = 0u, dOff = 0u, dSz = 0u, cHash = 0u;
            std::uint32_t pLen = 0u;
            if (!ReadU64(bytes_, off, gh) || !ReadU64(bytes_, off, gl) ||
                !ReadU64(bytes_, off, dOff) || !ReadU64(bytes_, off, dSz) ||
                !ReadU64(bytes_, off, cHash) || !ReadU32(bytes_, off, pLen)) {
                return false;
            }
            if (off + pLen > bytes_.size() || dOff > bytes_.size() || dSz > bytes_.size() - dOff) {
                return false;
            }
            std::string path(reinterpret_cast<const char*>(bytes_.data() + off), pLen);
            off += pLen;
            if (ComputeFnv1a64(bytes_.data() + dOff, static_cast<std::size_t>(dSz)) != cHash) {
                return false;
            }
            const std::string norm = NormalizeVfsPath(path);
            const std::size_t idx = entries_.size();
            entries_.push_back(PakEntrySlice{
                realscript::text::AssetGuid{gh, gl},
                norm,
                static_cast<std::size_t>(dOff),
                static_cast<std::size_t>(dSz)});
            byPath_[norm] = idx;
        }
        return true;
    }

    [[nodiscard]] std::size_t EntryCount() const noexcept { return entries_.size(); }
    [[nodiscard]] const std::vector<PakEntrySlice>& Entries() const noexcept { return entries_; }

    [[nodiscard]] std::uint64_t Digest64() const noexcept {
        return bytes_.empty() ? 0ULL : ComputeFnv1a64(bytes_.data(), bytes_.size());
    }

    [[nodiscard]] std::filesystem::path StageAssetsToTempDir() const {
        if (entries_.empty() || bytes_.empty()) return {};
        std::error_code ec;
        const std::filesystem::path baseTmp = std::filesystem::temp_directory_path(ec);
        if (ec || baseTmp.empty()) return {};

        char hexBuf[32]{};
        std::snprintf(hexBuf, sizeof(hexBuf), "%016llx", static_cast<unsigned long long>(Digest64()));
        const std::filesystem::path stageRoot = baseTmp / (std::string("aero_player_vfs_") + hexBuf);
        std::filesystem::create_directories(stageRoot, ec);
        if (ec) return {};

        for (const auto& e : entries_) {
            if (e.path.empty() || e.offset + e.size > bytes_.size()) continue;
            if (e.path.find("..") != std::string::npos || e.path.find(':') != std::string::npos) continue;
            // Skip compiled bytecode blob; stage textures, .import sidecars, audio, animations, UI, materials, meshes, configs
            if (e.path.size() > 5u && e.path.substr(e.path.size() - 5u) == ".rslb") continue;

            const std::filesystem::path dstPath = stageRoot / std::filesystem::u8path(e.path);
            if (dstPath.has_parent_path()) {
                std::filesystem::create_directories(dstPath.parent_path(), ec);
            }
            bool upToDate = false;
            if (std::filesystem::exists(dstPath, ec) && !ec) {
                const auto existingSz = std::filesystem::file_size(dstPath, ec);
                if (!ec && existingSz == static_cast<std::uintmax_t>(e.size)) {
                    upToDate = true;
                }
            }
            if (!upToDate) {
                std::ofstream out(dstPath, std::ios::binary | std::ios::trunc);
                if (out.is_open() && e.size > 0u) {
                    out.write(
                        reinterpret_cast<const char*>(bytes_.data() + e.offset),
                        static_cast<std::streamsize>(e.size));
                }
            }
        }
        return stageRoot;
    }

    [[nodiscard]] bool ReadBytes(std::string_view relPath, const std::uint8_t*& outPtr, std::size_t& outSize) const noexcept {
        const auto it = byPath_.find(NormalizeVfsPath(relPath));
        if (it == byPath_.end()) return false;
        const auto& e = entries_[it->second];
        outPtr = bytes_.data() + e.offset;
        outSize = e.size;
        return true;
    }

    [[nodiscard]] std::string ReadText(std::string_view relPath) const {
        const std::uint8_t* ptr = nullptr;
        std::size_t sz = 0u;
        if (!ReadBytes(relPath, ptr, sz) || !ptr) return {};
        return std::string(reinterpret_cast<const char*>(ptr), sz);
    }

    const SceneDocument* ResolvePrefab(const realscript::text::AssetGuid& guid, std::string_view fallbackPath) {
        std::string target = NormalizeVfsPath(fallbackPath);
        if (target.empty() && guid.valid()) {
            for (const auto& e : entries_) {
                if (e.guid == guid) {
                    target = e.path;
                    break;
                }
            }
        }
        if (target.empty()) return nullptr;
        if (const auto it = prefabCache_.find(target); it != prefabCache_.end()) {
            return it->second.get();
        }
        const std::string txt = ReadText(target);
        if (txt.empty()) return nullptr;
        auto doc = std::make_unique<SceneDocument>();
        if (!doc->ParseFromText(txt, nullptr)) return nullptr;
        const SceneDocument* raw = doc.get();
        prefabCache_[target] = std::move(doc);
        return raw;
    }

private:
    std::vector<std::uint8_t> bytes_;
    std::vector<PakEntrySlice> entries_;
    std::unordered_map<std::string, std::size_t> byPath_;
    std::unordered_map<std::string, std::unique_ptr<SceneDocument>> prefabCache_;
};

std::string ExtractJsonField(std::string_view json, std::string_view key) {
    const std::string pat = "\"" + std::string(key) + "\"";
    std::size_t pos = json.find(pat);
    if (pos == std::string_view::npos) return {};
    pos = json.find(':', pos + pat.size());
    if (pos == std::string_view::npos) return {};
    ++pos;
    while (pos < json.size() && std::isspace(static_cast<unsigned char>(json[pos]))) ++pos;
    if (pos >= json.size() || json[pos] != '"') return {};
    ++pos;
    std::string out;
    while (pos < json.size() && json[pos] != '"') {
        if (json[pos] == '\\' && pos + 1u < json.size()) {
            ++pos;
        }
        out.push_back(json[pos++]);
    }
    return out;
}

int ExtractJsonInt(std::string_view json, std::string_view key, int fallbackVal) {
    const std::string pat = "\"" + std::string(key) + "\"";
    std::size_t pos = json.find(pat);
    if (pos == std::string_view::npos) return fallbackVal;
    pos = json.find(':', pos + pat.size());
    if (pos == std::string_view::npos) return fallbackVal;
    ++pos;
    while (pos < json.size() && std::isspace(static_cast<unsigned char>(json[pos]))) ++pos;
    if (pos >= json.size()) return fallbackVal;
    char* endp = nullptr;
    const long v = std::strtol(json.data() + pos, &endp, 10);
    if (endp == json.data() + pos) return fallbackVal;
    return static_cast<int>(v);
}

#ifdef _WIN32
std::uint32_t MapWin32VkToInputKey(WPARAM wp) noexcept {
    if (wp >= 'A' && wp <= 'Z') {
        return InputKey::A + static_cast<std::uint32_t>(wp - 'A');
    }
    if (wp >= '0' && wp <= '9') {
        return InputKey::D0 + static_cast<std::uint32_t>(wp - '0');
    }
    if (wp >= VK_NUMPAD0 && wp <= VK_NUMPAD9) {
        return InputKey::D0 + static_cast<std::uint32_t>(wp - VK_NUMPAD0);
    }
    switch (wp) {
        case VK_SPACE: return InputKey::Space;
        case VK_RETURN: return InputKey::Enter;
        case VK_ESCAPE: return InputKey::Escape;
        case VK_TAB: return InputKey::Tab;
        case VK_SHIFT:
        case VK_LSHIFT:
        case VK_RSHIFT: return InputKey::Shift;
        case VK_CONTROL:
        case VK_LCONTROL:
        case VK_RCONTROL: return InputKey::Ctrl;
        case VK_MENU:
        case VK_LMENU:
        case VK_RMENU: return InputKey::Alt;
        case VK_UP: return InputKey::Up;
        case VK_DOWN: return InputKey::Down;
        case VK_LEFT: return InputKey::Left;
        case VK_RIGHT: return InputKey::Right;
        default: return 0u;
    }
}

struct PlayerWndContext {
    EngineWorld* world = nullptr;
    aero::AeroAppHost* hudHost = nullptr;
    const std::vector<std::uint8_t>* hudRgba = nullptr;
    bool* hudDirty = nullptr;
    std::uint32_t hudW = 0u;
    std::uint32_t hudH = 0u;
};

[[nodiscard]] bool IsPlayerHudOpaque(const PlayerWndContext* ctx, double normX, double normY) noexcept {
    if (!ctx || !ctx->hudHost || !ctx->hudRgba || ctx->hudRgba->empty() || ctx->hudW == 0u || ctx->hudH == 0u) {
        return false;
    }
    const int px = std::clamp(static_cast<int>(normX * static_cast<double>(ctx->hudW)), 0, static_cast<int>(ctx->hudW) - 1);
    const int py = std::clamp(static_cast<int>(normY * static_cast<double>(ctx->hudH)), 0, static_cast<int>(ctx->hudH) - 1);
    const std::size_t off = (static_cast<std::size_t>(py) * static_cast<std::size_t>(ctx->hudW) + static_cast<std::size_t>(px)) * 4u;
    return (off + 3u < ctx->hudRgba->size()) && ((*ctx->hudRgba)[off + 3u] > 8u);
}

LRESULT CALLBACK AeroPlayerWndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) noexcept {
    static bool sHasLastMousePos = false;
    static int sLastMouseX = 0;
    static int sLastMouseY = 0;
    auto* ctx = reinterpret_cast<PlayerWndContext*>(GetWindowLongPtrW(hwnd, GWLP_USERDATA));
    auto* world = ctx ? ctx->world : nullptr;
    if (msg == WM_DESTROY) {
        sHasLastMousePos = false;
        PostQuitMessage(0);
        return 0;
    }
    auto clientNorm = [&](int mx, int my, double& outNx, double& outNy) {
        RECT cli{};
        GetClientRect(hwnd, &cli);
        const double cw = static_cast<double>(std::max<int>(1, cli.right - cli.left));
        const double ch = static_cast<double>(std::max<int>(1, cli.bottom - cli.top));
        outNx = std::clamp(static_cast<double>(mx) / cw, 0.0, 1.0);
        outNy = std::clamp(static_cast<double>(my) / ch, 0.0, 1.0);
    };
    if (msg == WM_LBUTTONDOWN || msg == WM_LBUTTONUP ||
        msg == WM_RBUTTONDOWN || msg == WM_RBUTTONUP ||
        msg == WM_MBUTTONDOWN || msg == WM_MBUTTONUP) {
        const int mx = static_cast<int>(static_cast<short>(LOWORD(lp)));
        const int my = static_cast<int>(static_cast<short>(HIWORD(lp)));
        double nx = 0.5, ny = 0.5;
        clientNorm(mx, my, nx, ny);
        const int btn = (msg == WM_RBUTTONDOWN || msg == WM_RBUTTONUP) ? 1
                      : (msg == WM_MBUTTONDOWN || msg == WM_MBUTTONUP) ? 2 : 0;
        const bool down = (msg == WM_LBUTTONDOWN || msg == WM_RBUTTONDOWN || msg == WM_MBUTTONDOWN);
        if (world) {
            world->Input().FeedMousePos(nx, ny);
            world->Input().SetMouseOverHud(IsPlayerHudOpaque(ctx, nx, ny));
            world->Input().FeedMouseButton(btn, down);
        }
        if (ctx && ctx->hudHost && ctx->hudW > 0u && ctx->hudH > 0u) {
            const auto pbtn = (btn == 1) ? aero::PointerButton::Right
                            : (btn == 2) ? aero::PointerButton::Middle
                                         : aero::PointerButton::Left;
            ctx->hudHost->InjectPointerButton(
                static_cast<float>(nx * static_cast<double>(ctx->hudW)),
                static_cast<float>(ny * static_cast<double>(ctx->hudH)),
                pbtn, down);
            if (ctx->hudDirty) *ctx->hudDirty = true;
        }
        return 0;
    }
    if (msg == WM_MOUSEMOVE) {
        const int mx = static_cast<int>(static_cast<short>(LOWORD(lp)));
        const int my = static_cast<int>(static_cast<short>(HIWORD(lp)));
        double nx = 0.5, ny = 0.5;
        clientNorm(mx, my, nx, ny);
        if (world) {
            world->Input().FeedMousePos(nx, ny);
            world->Input().SetMouseOverHud(IsPlayerHudOpaque(ctx, nx, ny));
            if (sHasLastMousePos) {
                world->Input().FeedMouseDelta(
                    static_cast<double>(mx - sLastMouseX),
                    static_cast<double>(my - sLastMouseY));
            }
        }
        if (ctx && ctx->hudHost && ctx->hudW > 0u && ctx->hudH > 0u) {
            ctx->hudHost->InjectPointerMove(
                static_cast<float>(nx * static_cast<double>(ctx->hudW)),
                static_cast<float>(ny * static_cast<double>(ctx->hudH)));
            if (ctx->hudDirty && IsPlayerHudOpaque(ctx, nx, ny)) *ctx->hudDirty = true;
        }
        sLastMouseX = mx;
        sLastMouseY = my;
        sHasLastMousePos = true;
        return 0;
    }
    if (msg == WM_MOUSEWHEEL) {
        const double notches = static_cast<double>(GET_WHEEL_DELTA_WPARAM(wp)) / 120.0;
        if (world) {
            world->Input().FeedMouseWheel(notches);
        }
        if (ctx && ctx->hudHost && ctx->hudW > 0u && ctx->hudH > 0u && world) {
            ctx->hudHost->InjectMouseWheel(
                static_cast<float>(world->Input().GetMouseNormX() * static_cast<double>(ctx->hudW)),
                static_cast<float>(world->Input().GetMouseNormY() * static_cast<double>(ctx->hudH)),
                0.0f,
                static_cast<float>(notches));
        }
        return 0;
    }
    if (msg == WM_KEYDOWN || msg == WM_SYSKEYDOWN) {
        if (wp == VK_ESCAPE) {
            if (world) world->FeedKeyState(InputKey::Escape, true);
            return 0;
        }
        if (world) {
            const std::uint32_t key = MapWin32VkToInputKey(wp);
            if (key != 0u) {
                world->FeedKeyState(key, true);
                return 0;
            }
        }
    } else if (msg == WM_KEYUP || msg == WM_SYSKEYUP) {
        if (wp == VK_ESCAPE) {
            if (world) world->FeedKeyState(InputKey::Escape, false);
            return 0;
        }
        if (world) {
            const std::uint32_t key = MapWin32VkToInputKey(wp);
            if (key != 0u) {
                world->FeedKeyState(key, false);
                return 0;
            }
        }
    } else if (msg == WM_KILLFOCUS) {
        sHasLastMousePos = false;
        if (world) {
            for (std::uint32_t k = InputKey::A; k <= InputKey::Z; ++k) world->FeedKeyState(k, false);
            for (std::uint32_t k = InputKey::D0; k <= InputKey::D9; ++k) world->FeedKeyState(k, false);
            world->FeedKeyState(InputKey::Escape, false);
            world->FeedKeyState(InputKey::Space, false);
            world->FeedKeyState(InputKey::Enter, false);
            world->FeedKeyState(InputKey::Shift, false);
            world->FeedKeyState(InputKey::Ctrl, false);
            world->FeedKeyState(InputKey::Alt, false);
            world->FeedKeyState(InputKey::Up, false);
            world->FeedKeyState(InputKey::Down, false);
            world->FeedKeyState(InputKey::Left, false);
            world->FeedKeyState(InputKey::Right, false);
            world->Input().FeedMouseButton(0, false);
            world->Input().FeedMouseButton(1, false);
            world->Input().FeedMouseButton(2, false);
        }
    }
    return DefWindowProcW(hwnd, msg, wp, lp);
}
#endif

} // namespace

int AeroPlayerRun(
    int argc,
    char** argv,
    const AeroPlayerConfig& baseConfig,
    AeroPlayerRunStats* outStats) {
    AeroPlayerConfig cfg = baseConfig;
    bool explicitWindowed = false;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--frames" && i + 1 < argc) {
            cfg.frameLimit = std::max(1, std::atoi(argv[++i]));
            cfg.headless = true;
        } else if (arg == "--pak" && i + 1 < argc) {
            cfg.explicitPakPath = std::filesystem::u8path(argv[++i]);
        } else if (arg == "--scene" && i + 1 < argc) {
            cfg.startupSceneOverride = argv[++i];
        } else if (arg == "--headless") {
            cfg.headless = true;
            explicitWindowed = false;
        } else if (arg == "--windowed") {
            cfg.headless = false;
            explicitWindowed = true;
        }
    }
    const bool interactiveWindowed = explicitWindowed || (!cfg.headless && (cfg.frameLimit <= 0));

    std::filesystem::path exePath;
#ifdef _WIN32
    wchar_t modBufW[4096]{};
    const DWORD modLen = GetModuleFileNameW(nullptr, modBufW, 4096u);
    if (modLen > 0u && modLen < 4096u) {
        exePath = std::filesystem::path(modBufW);
    }
#endif
    if (exePath.empty() && argc > 0 && argv && argv[0]) {
        exePath = std::filesystem::u8path(argv[0]);
    }

    SlimPakVfs vfs;
    bool pakLoaded = false;
    if (!cfg.explicitPakPath.empty()) {
        std::error_code pakEc;
        if (std::filesystem::is_directory(cfg.explicitPakPath, pakEc)) {
            pakLoaded = vfs.LoadFromFile(cfg.explicitPakPath / "game.aeropak") ||
                        vfs.LoadFromFile(cfg.explicitPakPath / "cooked_assets" / "game.aeropak");
        } else {
            pakLoaded = vfs.LoadFromFile(cfg.explicitPakPath);
        }
    }
    if (!pakLoaded && !exePath.empty()) {
        pakLoaded = vfs.TryLoadAppendedFromExe(exePath);
    }
    if (!pakLoaded) {
        std::vector<std::filesystem::path> candidates;
        candidates.push_back(std::filesystem::path("cooked_assets") / "game.aeropak");
        candidates.push_back(std::filesystem::path("game.aeropak"));
        if (!exePath.empty()) {
            const auto exeDir = exePath.parent_path();
            candidates.push_back(exeDir / "cooked_assets" / "game.aeropak");
            candidates.push_back(exeDir / "game.aeropak");
            if (!exeDir.parent_path().empty()) {
                candidates.push_back(exeDir.parent_path() / "cooked_assets" / "game.aeropak");
                candidates.push_back(exeDir.parent_path() / "game.aeropak");
            }
        }
        std::error_code ec;
        for (const auto& c : candidates) {
            if (std::filesystem::exists(c, ec) && vfs.LoadFromFile(c)) {
                pakLoaded = true;
                break;
            }
        }
    }

    if (!pakLoaded) {
        std::fprintf(stderr, "[AeroShip] Invalid or missing .aeropak archive\n");
        if (outStats) {
            outStats->exitCode = 3;
            outStats->error = "Invalid or missing .aeropak archive";
        }
        return 3;
    }

    if (cfg.aotDescriptor != nullptr && cfg.aotDescriptor->abiMajor != realscript::aot::RuntimeAbiMajor) {
        std::fprintf(stderr, "[AeroShip] AOT ABI version mismatch\n");
        if (outStats) {
            outStats->exitCode = 2;
            outStats->error = "AOT ABI version mismatch";
        }
        return 2;
    }

    std::string projJson = vfs.ReadText("project.aeroproj");
    if (projJson.empty()) {
        for (const auto& e : vfs.Entries()) {
            if (e.path.size() > 9u && e.path.substr(e.path.size() - 9u) == ".aeroproj") {
                projJson = vfs.ReadText(e.path);
                if (!projJson.empty()) break;
            }
        }
    }
    std::string sceneRel = cfg.startupSceneOverride;
    if (!projJson.empty()) {
        if (sceneRel.empty()) {
            sceneRel = ExtractJsonField(projJson, "startupScenePath");
        }
        const std::string projTitle = ExtractJsonField(projJson, "projectName");
        if (!projTitle.empty()) cfg.title = projTitle;
        if (cfg.width == baseConfig.width && cfg.height == baseConfig.height) {
            const int tw = ExtractJsonInt(projJson, "targetWidth", static_cast<int>(cfg.width));
            const int th = ExtractJsonInt(projJson, "targetHeight", static_cast<int>(cfg.height));
            if (tw >= 128 && tw <= 7680) cfg.width = static_cast<std::uint32_t>(tw);
            if (th >= 128 && th <= 4320) cfg.height = static_cast<std::uint32_t>(th);
        }
    }
    if (sceneRel.empty() || vfs.ReadText(sceneRel).empty()) {
        sceneRel.clear();
        for (const auto& e : vfs.Entries()) {
            if (e.path.size() > 7u && e.path.substr(e.path.size() - 7u) == ".ascene" &&
                e.path.find("prefab") == std::string::npos) {
                sceneRel = e.path;
                break;
            }
        }
    }

    SceneDocument sceneDoc;
    if (!sceneRel.empty()) {
        const std::string sceneTxt = vfs.ReadText(sceneRel);
        if (!sceneTxt.empty()) {
            (void)sceneDoc.ParseFromText(sceneTxt, nullptr);
        }
    }
    if (sceneDoc.Entities().empty()) {
        sceneDoc.SetSceneName(cfg.title.empty() ? "ShipDefaultScene" : cfg.title);
        auto& cam = sceneDoc.CreateEntity("MainCamera", 0u, 1u);
        cam.localTransform.position = {0.0f, 3.0f, 8.0f};
        cam.camera = CameraComponent{};
    }

    realscript::game::GameApi api = realscript::game::createIsolatedGameApi();
    RegisterEngineScriptBindings(api);

    realscript::game::GameProgram gameProg{};
    const std::uint8_t* rslbPtr = nullptr;
    std::size_t rslbSize = 0u;
    if (vfs.ReadBytes("scripts/game.rslb", rslbPtr, rslbSize) && rslbPtr && rslbSize > 0u) {
        auto lazyBundle = std::make_shared<realscript::bytecode::LazyBytecodeBundle>();
        realscript::diagnostics::DiagnosticBag bcDiag;
        if (realscript::bytecode::decodeLazyBytecodeBundleHeader(
                rslbPtr, rslbSize, *lazyBundle, /*copyBlob=*/true, bcDiag) &&
            !bcDiag.hasErrors()) {
            realscript::runtime::RuntimeError linkErr{};
            std::vector<realscript::bytecode::Module> noExtraModules;
            if (auto linked = realscript::runtime::ProgramImage::linkLayered(
                    lazyBundle, noExtraModules, linkErr, /*verifyUserModules=*/false);
                linked.has_value()) {
                auto progImg = std::make_shared<const realscript::runtime::ProgramImage>(std::move(*linked));
                gameProg = realscript::game::GameProgram::fromProgramImage(
                    std::move(progImg),
                    api.bindings(),
                    {},
                    api.heap(),
                    api.nativeHandles());
            }
        }
    }

    auto prefabThunk = [](void* ud, const realscript::text::AssetGuid& g, std::string_view path) -> const SceneDocument* {
        return static_cast<SlimPakVfs*>(ud)->ResolvePrefab(g, path);
    };
    const PrefabResolver resolver(prefabThunk, &vfs);

    const std::filesystem::path stagedAssetDir = vfs.StageAssetsToTempDir();

    EngineWorld world;
    world.SetPrefabResolver(resolver);
    world.SetAotDescriptor(cfg.aotDescriptor);
    if (!stagedAssetDir.empty()) {
        world.SetAssetRootDir(stagedAssetDir);
    }
    for (const auto& e : vfs.Entries()) {
        if (e.path.size() > 5u && e.path.substr(e.path.size() - 5u) == ".amob") {
            const std::uint8_t* amobPtr = nullptr;
            std::size_t amobSz = 0u;
            if (vfs.ReadBytes(e.path, amobPtr, amobSz) && amobPtr && amobSz > 0u) {
                auto owner = std::make_shared<aero::motion::MotionDocumentOwner>();
                if (aero::motion::DecodeAmobOwned(amobPtr, amobSz, *owner, nullptr) && owner->Valid()) {
                    world.RegisterMotionDocumentMemory(e.path, std::move(owner));
                }
            }
        }
    }
    if (!projJson.empty()) {
        (void)world.Input().ApplyProjectJsonBindings(projJson);
        if (ExtractJsonField(projJson, "physicsBackend2D") == "Box2D") {
            world.Physics().SetBackend2D(PhysicsBackend2DKind::Box2D);
        }
        if (ExtractJsonField(projJson, "physicsBackend3D") == "Jolt") {
            world.Physics().SetBackend3D(PhysicsBackend3DKind::Jolt);
        }
    }

    bool worldReady = false;
    if (gameProg.valid()) {
        worldReady = world.InitializeFromProgram(
            gameProg,
            sceneDoc,
            realscript::game::SceneExecutionMode::Play,
            resolver,
            nullptr);
    }

    ecs::SparseSetWorld sparseWorld;
    sparseWorld.BuildFromSceneDocument(sceneDoc, resolver);

    LightRhiTarget rhi;
    const bool useHeadlessSw = cfg.headless || (cfg.frameLimit > 0);
    if (useHeadlessSw || !rhi.InitializeD3D11(cfg.width, cfg.height, nullptr, nullptr)) {
        const std::uint32_t swMaxW = useHeadlessSw ? 640u : 960u;
        const std::uint32_t swMaxH = useHeadlessSw ? 360u : 540u;
        rhi.Initialize(std::min(cfg.width, swMaxW), std::min(cfg.height, swMaxH), false);
    }

    ViewportCamera renderCam{};
    for (const auto& e : sceneDoc.Entities()) {
        if (e.camera.has_value()) {
            renderCam.projection = e.camera->projection;
            renderCam.fovDegrees = e.camera->fovDegrees;
            renderCam.orthoHalfHeight = e.camera->orthoHalfHeight;
            renderCam.position = e.localTransform.position;
            break;
        }
    }

    const int framesToRun = cfg.frameLimit > 0 ? cfg.frameLimit : 2;
    const float renderAspect = (rhi.Height() > 0u)
        ? (static_cast<float>(rhi.Width()) / static_cast<float>(rhi.Height()))
        : (16.0f / 9.0f);
    WorldRenderOptions renderOpts{};
    renderOpts.assetRootDir = stagedAssetDir;
    renderOpts.drawWorldGrid = false;
    renderOpts.drawSelectionOutline = false;
    renderOpts.enablePicking = false;
    WorldRenderer worldRenderer;

    // Optional precompiled AeroGUI2 HUD (.arbc) inside .aeropak (Zero-RTTI /GR- compatible!)
    std::unique_ptr<aero::AeroAppHost> hudHost;
    std::vector<std::uint8_t> hudRgba;
    std::uint64_t lastHudSyncRev = 0u;
    std::uint64_t hudRasterRev = 0u;
    bool hudDirty = true;
    std::string lastHudVsmState;
    std::map<std::string, std::string> lastHudData;
    const std::uint8_t* hudArbcPtr = nullptr;
    std::size_t hudArbcSize = 0u;
    if (vfs.ReadBytes("ui/hud.arbc", hudArbcPtr, hudArbcSize) && hudArbcPtr && hudArbcSize > 0u) {
        aero::AeroAppHostConfig hc{};
        hc.viewportWidth = rhi.Width();
        hc.viewportHeight = rhi.Height();
        hc.headless = true;
        hc.clearColor = {0.0f, 0.0f, 0.0f, 0.0f};
        hc.requestedBackend = aero::RequestedBackend::Software;
        hc.preferSoftwareRasterizer = true;
        if (!stagedAssetDir.empty()) {
            hc.assetSearchDirs.push_back(stagedAssetDir.generic_string());
            hc.assetSearchDirs.push_back((stagedAssetDir / "ui").generic_string());
        }
        auto candidate = std::make_unique<aero::AeroAppHost>(hc);
        if (candidate->InitializeRuntime() && candidate->LoadProgramImageBytes(hudArbcPtr, hudArbcSize)) {
            candidate->StepFrame(1.0f / 60.0f, true);
            hudHost = std::move(candidate);
        } else {
            candidate->Shutdown();
        }
    }

    auto syncPlayerHud = [&]() {
        if (!hudHost || !worldReady) return;
        const auto rootObj = hudHost->RootScriptObject();
        const std::uint64_t rev = world.HudStateRevision();
        if (rev != lastHudSyncRev) {
            lastHudSyncRev = rev;
            hudDirty = true;
            for (const auto& [elemName, elemState] : world.HudElements()) {
                const auto vid = hudHost->FindVisualByOwnerName(elemName);
                if (vid.IsValid()) {
                    if (elemState.hasVisible) {
                        (void)hudHost->World().SetVisibility(
                            vid, elemState.visible ? aero::Visibility::Visible : aero::Visibility::Collapsed);
                    }
                    if (elemState.hasText) {
                        if (const auto* vnode = hudHost->World().GetNode(vid)) {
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
                            (void)hudHost->World().SetText(
                                vid, elemState.text, fontFam, fontSize, fgRgba, wrap, align, trim);
                        }
                    }
                    if (elemState.hasViewbox) {
                        (void)hudHost->World().SetImageViewbox(
                            vid, elemState.viewbox.x, elemState.viewbox.y, elemState.viewbox.z, elemState.viewbox.w);
                    }
                }
                if (elemState.hasProgress && rootObj.valid()) {
                    const std::vector<aero::UnifiedValue> pargs{
                        aero::UnifiedValue{aero::StringValue{elemName}},
                        aero::UnifiedValue{elemState.progress},
                    };
                    (void)hudHost->InvokeScriptMethod(rootObj, "OnHostSetProgress", pargs);
                }
            }
            if (rootObj.valid()) {
                for (const auto& [k, v] : world.HudDataMap()) {
                    auto prevIt = lastHudData.find(k);
                    if (prevIt != lastHudData.end() && prevIt->second == v) continue;
                    lastHudData[k] = v;
                    const std::vector<aero::UnifiedValue> dargs{
                        aero::UnifiedValue{aero::StringValue{k}},
                        aero::UnifiedValue{aero::StringValue{v}},
                    };
                    (void)hudHost->InvokeScriptMethod(rootObj, "OnHostHudData", dargs);
                }
            }
            const std::string& vsm = world.HudState();
            if (!vsm.empty() && vsm != lastHudVsmState) {
                lastHudVsmState = vsm;
                if (rootObj.valid()) {
                    const std::vector<aero::UnifiedValue> args{
                        aero::UnifiedValue{rootObj},
                        aero::UnifiedValue{aero::StringValue{vsm}},
                        aero::UnifiedValue{true},
                    };
                    (void)hudHost->InvokeScriptFunction("VisualStateManager.GoToState", args);
                }
            }
        }
        hudHost->StepFrame(1.0f / 60.0f, false);
        if (rootObj.valid()) {
            for (int ci = 0; ci < 16; ++ci) {
                aero::UnifiedValue outVal{};
                if (!hudHost->InvokeScriptMethod(rootObj, "DrainPendingCommand", {}, &outVal)) break;
                std::string cmdStr;
                if (const auto* sv = std::get_if<aero::StringValue>(&outVal); sv && !sv->empty()) {
                    cmdStr = sv->str();
                } else if (const auto* ref = std::get_if<aero::ObjectRef>(&outVal);
                           ref && ref->valid() && ref->kind == realscript::runtime::ObjectKind::String) {
                    if (const auto svOpt = hudHost->Domains().uiHeap().stringView(*ref); svOpt && !svOpt->empty()) {
                        cmdStr.assign(svOpt->data(), svOpt->size());
                    }
                }
                if (cmdStr.empty()) break;
                world.PushHudCommand(std::move(cmdStr));
            }
        }
        if (hudDirty || hudRgba.size() != static_cast<std::size_t>(rhi.Width()) * static_cast<std::size_t>(rhi.Height()) * 4u) {
            if (hudHost->RenderHeadlessRgba(rhi.Width(), rhi.Height(), hudRgba)) {
                ++hudRasterRev;
                hudDirty = false;
            }
        }
        if (hudRgba.size() == static_cast<std::size_t>(rhi.Width()) * static_cast<std::size_t>(rhi.Height()) * 4u) {
            renderOpts.hudOverlayRgba = hudRgba.data();
            renderOpts.hudOverlayWidth = rhi.Width();
            renderOpts.hudOverlayHeight = rhi.Height();
            renderOpts.hudOverlayRevision = hudRasterRev;
        } else {
            renderOpts.hudOverlayRgba = nullptr;
            renderOpts.hudOverlayWidth = 0u;
            renderOpts.hudOverlayHeight = 0u;
        }
    };

    int simulatedFrames = 0;
#ifdef _WIN32
    if (interactiveWindowed && !cfg.headless && cfg.frameLimit <= 0) {
        const HINSTANCE hInst = GetModuleHandleW(nullptr);
        WNDCLASSEXW wc{};
        wc.cbSize = sizeof(WNDCLASSEXW);
        wc.style = CS_HREDRAW | CS_VREDRAW;
        wc.lpfnWndProc = AeroPlayerWndProc;
        wc.hInstance = hInst;
        wc.hCursor = LoadCursorW(nullptr, reinterpret_cast<LPCWSTR>(IDC_ARROW));
        wc.lpszClassName = L"AeroPlayerShipWindow";
        (void)RegisterClassExW(&wc);

        std::wstring titleW = L"AeroGame";
        if (!cfg.title.empty()) {
            const int wlen = MultiByteToWideChar(CP_UTF8, 0, cfg.title.c_str(), -1, nullptr, 0);
            if (wlen > 1) {
                titleW.resize(static_cast<std::size_t>(wlen - 1));
                (void)MultiByteToWideChar(CP_UTF8, 0, cfg.title.c_str(), -1, titleW.data(), wlen);
            }
        }
        RECT rc{0, 0, static_cast<LONG>(cfg.width), static_cast<LONG>(cfg.height)};
        (void)AdjustWindowRect(&rc, WS_OVERLAPPEDWINDOW, FALSE);
        const HWND hwnd = CreateWindowExW(
            0,
            wc.lpszClassName,
            titleW.c_str(),
            WS_OVERLAPPEDWINDOW | WS_VISIBLE,
            CW_USEDEFAULT,
            CW_USEDEFAULT,
            rc.right - rc.left,
            rc.bottom - rc.top,
            nullptr,
            nullptr,
            hInst,
            nullptr);
        if (hwnd != nullptr) {
            PlayerWndContext wndCtx{};
            wndCtx.world = &world;
            wndCtx.hudHost = hudHost.get();
            wndCtx.hudRgba = &hudRgba;
            wndCtx.hudDirty = &hudDirty;
            wndCtx.hudW = rhi.Width();
            wndCtx.hudH = rhi.Height();
            SetWindowLongPtrW(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(&wndCtx));
            if (worldReady && ExtractJsonField(projJson, "audioBackend") != "Headless") {
                (void)world.Audio().Initialize(44100u, true);
            }
            std::vector<std::uint8_t> rgba;
            std::vector<std::uint8_t> bgra;
            bool running = true;
            while (running) {
                MSG msg{};
                while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) {
                    if (msg.message == WM_QUIT) {
                        running = false;
                        break;
                    }
                    TranslateMessage(&msg);
                    DispatchMessageW(&msg);
                }
                if (!running) break;

                if (worldReady) {
                    world.SetViewportDimensions(rhi.Width(), rhi.Height());
                    world.StepPlayFrame(1.0 / 60.0);
                    syncPlayerHud();
                    (void)world.ResolveActivePlayCamera(renderAspect, renderCam);
                    renderOpts.elapsedTimeSec = static_cast<float>(world.ElapsedTime());
                    renderOpts.liveMotionRuntime = &world.MotionRuntime();
                    renderOpts.liveMotionInstances = &world.MotionInstances();
                    renderOpts.liveAnim2DRuntime = &world.Anim2DRuntime();
                    renderOpts.liveAnim2DInstances = &world.Anim2DInstances();
                    renderOpts.liveParticleBursts2D = &world.LiveParticleBursts2D();
                    renderOpts.liveAnimator3DOverrides = &world.LiveAnimator3DOverrides();
                    renderOpts.liveOverlayQuads2D = &world.LiveOverlayQuads2D();
                    worldRenderer.RenderFlattenedScene(rhi, world.LiveEntities(), renderCam, renderOpts);
                } else {
                    sparseWorld.UpdateWorldMatrices();
                    const auto snap = sparseWorld.BuildRenderableSnapshot();
                    worldRenderer.RenderFlattenedScene(rhi, snap, renderCam, renderOpts);
                }
                ++simulatedFrames;

                if (rhi.ReadbackColorRgba(rgba) && !rgba.empty()) {
                    if (worldReady && !hudHost) {
                        world.CompositeHudOverlayRgba(rgba, rhi.Width(), rhi.Height());
                    }
                    bgra.resize(rgba.size());
                    for (std::size_t p = 0u; p + 3u < rgba.size(); p += 4u) {
                        bgra[p + 0u] = rgba[p + 2u];
                        bgra[p + 1u] = rgba[p + 1u];
                        bgra[p + 2u] = rgba[p + 0u];
                        bgra[p + 3u] = 255u;
                    }
                    RECT cli{};
                    GetClientRect(hwnd, &cli);
                    const int cw = std::max<int>(1, cli.right - cli.left);
                    const int ch = std::max<int>(1, cli.bottom - cli.top);
                    BITMAPINFO bmi{};
                    bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
                    bmi.bmiHeader.biWidth = static_cast<LONG>(rhi.Width());
                    bmi.bmiHeader.biHeight = -static_cast<LONG>(rhi.Height());
                    bmi.bmiHeader.biPlanes = 1;
                    bmi.bmiHeader.biBitCount = 32;
                    bmi.bmiHeader.biCompression = BI_RGB;
                    const HDC hdc = GetDC(hwnd);
                    if (hdc != nullptr) {
                        (void)StretchDIBits(
                            hdc,
                            0,
                            0,
                            cw,
                            ch,
                            0,
                            0,
                            static_cast<int>(rhi.Width()),
                            static_cast<int>(rhi.Height()),
                            bgra.data(),
                            &bmi,
                            DIB_RGB_COLORS,
                            SRCCOPY);
                        ReleaseDC(hwnd, hdc);
                    }
                }
                Sleep(16);
            }
            if (IsWindow(hwnd)) {
                SetWindowLongPtrW(hwnd, GWLP_USERDATA, 0);
                DestroyWindow(hwnd);
            }
        }
    }
#endif

    if (simulatedFrames == 0) {
        for (int f = 0; f < framesToRun; ++f) {
            if (worldReady) {
                world.SetViewportDimensions(rhi.Width(), rhi.Height());
                world.StepPlayFrame(1.0 / 60.0);
                syncPlayerHud();
                (void)world.ResolveActivePlayCamera(renderAspect, renderCam);
                renderOpts.elapsedTimeSec = static_cast<float>(world.ElapsedTime());
                renderOpts.liveMotionRuntime = &world.MotionRuntime();
                renderOpts.liveMotionInstances = &world.MotionInstances();
                renderOpts.liveAnim2DRuntime = &world.Anim2DRuntime();
                renderOpts.liveAnim2DInstances = &world.Anim2DInstances();
                renderOpts.liveParticleBursts2D = &world.LiveParticleBursts2D();
                renderOpts.liveOverlayQuads2D = &world.LiveOverlayQuads2D();
                worldRenderer.RenderFlattenedScene(rhi, world.LiveEntities(), renderCam, renderOpts);
            } else {
                sparseWorld.UpdateWorldMatrices();
                const auto snap = sparseWorld.BuildRenderableSnapshot();
                worldRenderer.RenderFlattenedScene(rhi, snap, renderCam, renderOpts);
            }
            ++simulatedFrames;
        }
    }
    if (hudHost) {
        hudHost->Shutdown();
    }

    const std::size_t liveCount = worldReady ? world.LiveEntities().size() : sparseWorld.AliveCount();
    const bool usedAot = worldReady && world.ScriptVm() &&
                         (world.ScriptVm()->activeBackend() == realscript::game::ScriptExecutionBackend::Aot);
    const char* progLabel = (cfg.aotDescriptor && cfg.aotDescriptor->name)
        ? cfg.aotDescriptor->name
        : cfg.title.c_str();
    const unsigned abiMaj = cfg.aotDescriptor ? cfg.aotDescriptor->abiMajor : realscript::aot::RuntimeAbiMajor;
    const unsigned abiMin = cfg.aotDescriptor ? cfg.aotDescriptor->abiMinor : 0u;
    const unsigned fnCount = cfg.aotDescriptor ? cfg.aotDescriptor->functionCount : 0u;

    std::printf(
        "[AeroShip] Booted %s (ABI %u.%u, %u AOT functions, mode=%s, scene=%s, entities=%zu, pak_entries=%zu, frames=%d, preset=%s)\n",
        progLabel,
        abiMaj,
        abiMin,
        fnCount,
        usedAot ? "NativeAOT" : "PrebuiltPlayer",
        sceneDoc.SceneName().c_str(),
        liveCount,
        vfs.EntryCount(),
        simulatedFrames,
        cfg.presetName.c_str());

    if (outStats) {
        outStats->exitCode = 0;
        outStats->pakEntryCount = vfs.EntryCount();
        outStats->liveEntityCount = liveCount;
        outStats->framesSimulated = static_cast<std::uint64_t>(simulatedFrames);
        outStats->usedAotBackend = usedAot;
        outStats->activeSceneName = sceneDoc.SceneName();
    }
    return 0;
}

} // namespace aero_engine
