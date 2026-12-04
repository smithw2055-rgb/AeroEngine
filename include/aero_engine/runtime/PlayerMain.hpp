#pragma once

#include "realscript/aot_cpp/AotRuntime.h"

#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>

namespace aero_engine {

struct AeroPlayerConfig {
    std::string title = "AeroGame";
    std::string presetName = "Release";
    std::string startupSceneOverride;
    std::filesystem::path explicitPakPath;
    const realscript::aot::ProgramDescriptor* aotDescriptor = nullptr;
    std::uint32_t width = 1280u;
    std::uint32_t height = 720u;
    int frameLimit = 0; // > 0 runs deterministic headless/CI frame budget and exits 0
    bool headless = false;
};

struct AeroPlayerRunStats {
    int exitCode = 0;
    std::size_t pakEntryCount = 0u;
    std::size_t liveEntityCount = 0u;
    std::uint64_t framesSimulated = 0u;
    bool usedAotBackend = false;
    std::string activeSceneName;
    std::string error;
};

// Unified Zero-RTTI (/GR-) Shippable Game Entrypoint shared by:
//  - Mode A: `aero_player.exe` prebuilt template bundle (zero C++ compiler needed!)
//  - Mode B: `main_ship.cpp` native C++17 `/GR-` AOT standalone executable!
int AeroPlayerRun(
    int argc,
    char** argv,
    const AeroPlayerConfig& baseConfig = {},
    AeroPlayerRunStats* outStats = nullptr);

} // namespace aero_engine
