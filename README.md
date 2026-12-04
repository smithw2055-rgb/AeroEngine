# AeroEngine

Standalone zero-RTTI (`/GR-`) 2D/3D game engine kernel (`AeroEngine::Engine`) and cross-process workbench runtime host (`aero_runtime_host`), decoupled from `AeroStudio`.

## Targets

- **`aero_engine` (`AeroEngine::Engine`)**: Zero-RTTI (`/GR-` / `-fno-rtti`) runtime kernel (`LightRhi` OpenGL 3.3 / D3D11 with DXGI `D3D11_RESOURCE_MISC_SHARED` zero-copy texture export / deterministic Software rasterizer, `WorldRenderer`, `SceneDocument` & nested prefabs, `DeterministicPhysics`, `AudioEngine`, `Sequencer`, `EngineWorld`, and `AeroGUI2` `GamePackBridge` HUD integration).
- **`aero_runtime_host`**: Standalone cross-process runtime host speaking line-delimited JSON-RPC over Win32 Named Pipes (`--aero-ipc <pipe>`) with `ComponentSchemaRegistry` handshake, Live Slave World synchronization, GPU EntityID picking, WYSIWYG drag-drop ghost entities, PIE/Hot-Reload, and zero-copy DXGI shared texture output for `AeroStudio`.

## Build & Test

```powershell
cmake -S . -B build `
  -DREALSCRIPT_BUILD_DIR=C:/Projects/RealScript/build `
  -DREALSCRIPT_GAMEPACK_BUILD_DIR=C:/Projects/RealScript-GamePack/build `
  -DAEROGUI2_BUILD_DIR=C:/Projects/AeroGUI2/build
cmake --build build --config Release --parallel 8
ctest --test-dir build -C Release --output-on-failure
```
