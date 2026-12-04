#if defined(_CPPRTTI) || defined(__GXX_RTTI)
#error "aero_player MUST be compiled with /GR- or -fno-rtti!"
#endif

#include "aero_engine/runtime/PlayerMain.hpp"

int main(int argc, char** argv) {
    aero_engine::AeroPlayerConfig cfg{};
    cfg.title = "AeroPlayer";
    cfg.presetName = "PrebuiltPlayer";
    return aero_engine::AeroPlayerRun(argc, argv, cfg, nullptr);
}
