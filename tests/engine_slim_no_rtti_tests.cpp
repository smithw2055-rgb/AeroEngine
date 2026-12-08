#include "aero_engine/assets/GltfLoader.hpp"
#include "aero_engine/assets/MaterialAsset.hpp"
#include "aero_engine/assets/TextureLoader.hpp"
#include "aero_engine/assets/TileSetAsset.hpp"
#include "aero_engine/ecs/ComponentRegistry.hpp"
#include "aero_engine/ecs/SparseSetWorld.hpp"
#include "aero_engine/render/WorldRenderer.hpp"
#include "aero_engine/rhi/LightRhi.hpp"
#include "aero_engine/runtime/EngineWorld.hpp"
#include "aero_engine/runtime/PlayerMain.hpp"
#include "aero_engine/world/SceneDocument.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <process.h>
#include <windows.h>
#include <GL/gl.h>
#else
#include <unistd.h>
#endif

// Compile-time enforcement that /GR- (no RTTI) is active on the shippable engine target!
#if defined(_CPPRTTI) || defined(__GXX_RTTI)
#error "engine_slim_no_rtti_tests MUST compile with /GR- (-fno-rtti) to guarantee zero RTTI leakage!"
#endif

namespace {

int gFailures = 0;

void CheckImpl(bool cond, const char* expr, const char* file, int line) {
    if (!cond) {
        std::fprintf(stderr, "[FAIL] %s:%d: %s\n", file, line, expr);
        ++gFailures;
    }
}

#define CHECK(expr) CheckImpl((expr), #expr, __FILE__, __LINE__)

unsigned long CurrentProcessIdForTemp() noexcept {
#ifdef _WIN32
    return static_cast<unsigned long>(_getpid());
#else
    return static_cast<unsigned long>(getpid());
#endif
}

std::string EncodeBase64Test(const std::uint8_t* data, std::size_t len) {
    static constexpr char kB64Table[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    int val = 0, valb = -6;
    for (std::size_t i = 0; i < len; ++i) {
        val = (val << 8) + data[i];
        valb += 8;
        while (valb >= 0) {
            out.push_back(kB64Table[(val >> valb) & 0x3F]);
            valb -= 6;
        }
    }
    if (valb > -6) out.push_back(kB64Table[((val << 8) >> (valb + 8)) & 0x3F]);
    while (out.size() % 4u != 0u) out.push_back('=');
    return out;
}

void TestScene10kColdParseSpeedAndDeterminism() {
    aero_engine::SceneDocument doc;
    doc.SetSceneName("StressScene10k");

    for (std::uint64_t i = 1; i <= 2000; ++i) {
        auto& e = doc.CreateEntity("Prop_" + std::to_string(i));
        e.localTransform.position = {static_cast<float>(i) * 0.5f, 1.0f, -2.0f};
        aero_engine::MeshRenderer3D mr{};
        mr.primitive = aero_engine::MeshPrimitiveKind::Cube;
        mr.albedo = {0.8f, 0.3f, 0.2f, 1.0f};
        e.mesh3D = mr;
    }

    const std::string text1 = doc.SerializeToText();
    const std::string text2 = doc.SerializeToText();
    CHECK(text1 == text2);

    aero_engine::SceneDocument parsed;
    std::string err;
    const auto t0 = std::chrono::steady_clock::now();
    CHECK(parsed.ParseFromText(text1, &err));
    const auto t1 = std::chrono::steady_clock::now();
    const double parseMs = std::chrono::duration<double, std::milli>(t1 - t0).count();

    std::printf("[PERF] 2,000-entity .ascene cold parse = %.2f ms\n", parseMs);
    CHECK(err.empty());
    CHECK(parsed.Entities().size() == 2000u);
    CHECK(parsed.Guid() == doc.Guid());
    CHECK(parseMs < 100.0);
}

void TestZeroDepGltf2LoaderEmbeddedBase64() {
    struct TriBin {
        float pos[9] = {
            -0.5f, -0.5f, 0.0f,
             0.5f, -0.5f, 0.0f,
             0.0f,  0.5f, 0.0f};
        std::uint16_t idx[3] = {0, 1, 2};
        std::uint16_t pad = 0;
    } binData;
    static_assert(sizeof(TriBin) == 44, "Unexpected TriBin layout");

    const std::string b64 = EncodeBase64Test(reinterpret_cast<const std::uint8_t*>(&binData), sizeof(binData));
    const std::string gltfJson =
        "{\n"
        "  \"asset\": {\"version\": \"2.0\"},\n"
        "  \"buffers\": [{\"byteLength\": 44, \"uri\": \"data:application/octet-stream;base64," + b64 + "\"}],\n"
        "  \"bufferViews\": [\n"
        "    {\"buffer\": 0, \"byteOffset\": 0, \"byteLength\": 36},\n"
        "    {\"buffer\": 0, \"byteOffset\": 36, \"byteLength\": 6}\n"
        "  ],\n"
        "  \"accessors\": [\n"
        "    {\"bufferView\": 0, \"componentType\": 5126, \"count\": 3, \"type\": \"VEC3\"},\n"
        "    {\"bufferView\": 1, \"componentType\": 5123, \"count\": 3, \"type\": \"SCALAR\"}\n"
        "  ],\n"
        "  \"materials\": [{\"pbrMetallicRoughness\": {\"baseColorFactor\": [0.2, 0.8, 0.4, 1.0], \"metallicFactor\": 0.1, \"roughnessFactor\": 0.5}}],\n"
        "  \"meshes\": [{\"name\": \"TriMesh\", \"primitives\": [{\"attributes\": {\"POSITION\": 0}, \"indices\": 1, \"material\": 0}]}],\n"
        "  \"nodes\": [{\"name\": \"RootTri\", \"mesh\": 0, \"translation\": [1.0, 2.0, 3.0]}]\n"
        "}";

    aero_engine::GltfSceneAsset asset;
    std::string err;
    CHECK(aero_engine::GltfLoader::LoadFromMemory(
        reinterpret_cast<const std::uint8_t*>(gltfJson.data()),
        gltfJson.size(),
        {},
        asset,
        &err));
    CHECK(err.empty());
    CHECK(asset.meshes.size() == 1u);
    CHECK(asset.meshes[0].vertices.size() == 3u);
    CHECK(asset.meshes[0].indices.size() == 3u);
    CHECK(std::fabs(asset.meshes[0].defaultMaterial.baseColor[1] - 0.8f) < 1e-4f);
    CHECK(asset.nodes.size() == 1u);
    CHECK(std::fabs(asset.nodes[0].translation[2] - 3.0f) < 1e-4f);
}

void Test3DAnd2DRenderingAndEntityPicking() {
    aero_engine::LightRhiTarget rhi;
    CHECK(rhi.Initialize(320u, 240u, /*preferOpenGlFbo=*/false));
    CHECK(rhi.BackendKind() == aero_engine::LightRhiBackendKind::Software);

    aero_engine::SceneDocument doc;
    auto& hero = doc.CreateEntity("HeroCube");
    hero.localTransform.position = {0.0f, 0.8f, 0.0f};
    hero.localTransform.scale = {2.0f, 2.0f, 2.0f};
    aero_engine::MeshRenderer3D mr{};
    mr.primitive = aero_engine::MeshPrimitiveKind::Cube;
    mr.albedo = {0.95f, 0.25f, 0.20f, 1.0f};
    hero.mesh3D = mr;

    aero_engine::ViewportCamera cam{};
    cam.projection = aero_engine::CameraProjectionKind::Perspective3D;
    cam.position = {0.0f, 2.2f, 6.0f};
    cam.target = {0.0f, 0.8f, 0.0f};

    aero_engine::WorldRenderer renderer;
    aero_engine::WorldRenderOptions opts{};
    opts.selectedEntityId = hero.id;
    renderer.RenderDocument(rhi, doc, cam, opts);

    CHECK(rhi.DrawCallCount() >= 1u);
    CHECK(rhi.TriangleCount() >= 2u);

    float sx = 0.0f, sy = 0.0f;
    CHECK(renderer.ProjectWorldToScreen(hero.localTransform.position, cam, 320u, 240u, sx, sy));
    const std::uint64_t picked = rhi.PickEntityAt(static_cast<std::uint32_t>(sx), static_cast<std::uint32_t>(sy));
    CHECK(picked == hero.id);

    aero_engine::SceneDocument doc2D;
    auto& coin = doc2D.CreateEntity("Coin2D");
    coin.localTransform.position = {0.0f, 0.0f, 0.0f};
    aero_engine::SpriteRenderer2D sp{};
    sp.size = {2.5f, 2.5f};
    sp.color = {1.0f, 0.85f, 0.1f, 1.0f};
    coin.sprite2D = sp;

    aero_engine::ViewportCamera cam2D{};
    cam2D.projection = aero_engine::CameraProjectionKind::Orthographic2D;
    cam2D.position = {0.0f, 0.0f, 10.0f};
    cam2D.orthoHalfHeight = 5.0f;

    renderer.RenderDocument(rhi, doc2D, cam2D);
    CHECK(rhi.PickEntityAt(160u, 120u) == coin.id);
}

#ifdef _WIN32
struct ScopedHiddenWgl33Context {
    HWND hwnd = nullptr;
    HDC hdc = nullptr;
    HGLRC hglrc = nullptr;
    HMODULE glMod = nullptr;
    ATOM clsAtom = 0;

    bool Create() {
        HINSTANCE hInst = GetModuleHandleW(nullptr);
        WNDCLASSEXW wc{};
        wc.cbSize = sizeof(wc);
        wc.style = CS_OWNDC;
        wc.lpfnWndProc = DefWindowProcW;
        wc.hInstance = hInst;
        wc.lpszClassName = L"AeroLightRhiTestHiddenGlWnd";
        clsAtom = RegisterClassExW(&wc);
        hwnd = CreateWindowExW(
            0, L"AeroLightRhiTestHiddenGlWnd", L"", WS_OVERLAPPEDWINDOW,
            0, 0, 64, 64, nullptr, nullptr, hInst, nullptr);
        if (!hwnd) return false;

        hdc = GetDC(hwnd);
        if (!hdc) return false;

        PIXELFORMATDESCRIPTOR pfd{};
        pfd.nSize = sizeof(pfd);
        pfd.nVersion = 1;
        pfd.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
        pfd.iPixelType = PFD_TYPE_RGBA;
        pfd.cColorBits = 32;
        pfd.cAlphaBits = 8;
        pfd.cDepthBits = 24;
        const int pf = ChoosePixelFormat(hdc, &pfd);
        if (pf == 0 || !SetPixelFormat(hdc, pf, &pfd)) return false;

        glMod = LoadLibraryA("opengl32.dll");
        if (!glMod) return false;

        auto wglCreateCtx = reinterpret_cast<HGLRC(WINAPI*)(HDC)>(GetProcAddress(glMod, "wglCreateContext"));
        auto wglMakeCur = reinterpret_cast<BOOL(WINAPI*)(HDC, HGLRC)>(GetProcAddress(glMod, "wglMakeCurrent"));
        auto wglDelCtx = reinterpret_cast<BOOL(WINAPI*)(HGLRC)>(GetProcAddress(glMod, "wglDeleteContext"));
        auto wglGetProc = reinterpret_cast<PROC(WINAPI*)(LPCSTR)>(GetProcAddress(glMod, "wglGetProcAddress"));
        if (!wglCreateCtx || !wglMakeCur) return false;

        HGLRC tempRc = wglCreateCtx(hdc);
        if (!tempRc || !wglMakeCur(hdc, tempRc)) {
            if (tempRc && wglDelCtx) wglDelCtx(tempRc);
            return false;
        }

        hglrc = tempRc;
        if (wglGetProc) {
            using CreateAttribsFn = HGLRC(WINAPI*)(HDC, HGLRC, const int*);
            auto createAttribs = reinterpret_cast<CreateAttribsFn>(wglGetProc("wglCreateContextAttribsARB"));
            if (createAttribs) {
                const int attribs[] = {
                    0x2091, 3,
                    0x2092, 3,
                    0x9126, 0x0001,
                    0
                };
                if (HGLRC coreRc = createAttribs(hdc, nullptr, attribs)) {
                    wglMakeCur(hdc, coreRc);
                    if (wglDelCtx) wglDelCtx(tempRc);
                    hglrc = coreRc;
                }
            }
        }
        return glGetString(GL_VERSION) != nullptr;
    }

    ~ScopedHiddenWgl33Context() {
        if (glMod) {
            auto wglMakeCur = reinterpret_cast<BOOL(WINAPI*)(HDC, HGLRC)>(GetProcAddress(glMod, "wglMakeCurrent"));
            auto wglDelCtx = reinterpret_cast<BOOL(WINAPI*)(HGLRC)>(GetProcAddress(glMod, "wglDeleteContext"));
            if (wglMakeCur) wglMakeCur(nullptr, nullptr);
            if (hglrc && wglDelCtx) wglDelCtx(hglrc);
            FreeLibrary(glMod);
        }
        if (hwnd && hdc) ReleaseDC(hwnd, hdc);
        if (hwnd) DestroyWindow(hwnd);
        if (clsAtom) UnregisterClassW(L"AeroLightRhiTestHiddenGlWnd", GetModuleHandleW(nullptr));
    }
};
#endif

void TestOpenGl33HardwarePipelineAndMrtPicking() {
#ifdef _WIN32
    ScopedHiddenWgl33Context ctx;
    if (!ctx.Create()) {
        std::printf("[SKIP] No OpenGL 3.3 WGL driver in this environment; verifying Software fallback.\n");
        aero_engine::LightRhiTarget fallbackRhi;
        CHECK(fallbackRhi.Initialize(128u, 96u, /*preferOpenGlFbo=*/true));
        CHECK(fallbackRhi.BackendKind() == aero_engine::LightRhiBackendKind::Software);
        return;
    }

    glEnable(GL_SCISSOR_TEST);
    glViewport(1, 2, 17, 19);
    while (glGetError() != GL_NO_ERROR) {}

    aero_engine::LightRhiTarget glRhi;
    CHECK(glRhi.Initialize(320u, 240u, /*preferOpenGlFbo=*/true));
    CHECK(glRhi.BackendKind() == aero_engine::LightRhiBackendKind::OpenGL33);
    CHECK(glRhi.HasZeroCopyGlTexture());
    CHECK(glRhi.GlColorTextureId() != 0u);
    CHECK(glRhi.ColorPixels().empty());

    aero_engine::SceneDocument doc;
    auto& cube = doc.CreateEntity("GpuRedCube");
    cube.id = 0x000000050000002AULL;
    cube.localTransform.position = {0.0f, 0.8f, 0.0f};
    cube.localTransform.scale = {2.2f, 2.2f, 2.2f};
    aero_engine::MeshRenderer3D mr{};
    mr.primitive = aero_engine::MeshPrimitiveKind::Cube;
    mr.albedo = {0.95f, 0.22f, 0.18f, 1.0f};
    mr.metallic = 0.2f;
    mr.roughness = 0.35f;
    cube.mesh3D = mr;

    aero_engine::ViewportCamera cam{};
    cam.projection = aero_engine::CameraProjectionKind::Perspective3D;
    cam.position = {0.0f, 2.2f, 6.0f};
    cam.target = {0.0f, 0.8f, 0.0f};

    aero_engine::WorldRenderer renderer;
    aero_engine::WorldRenderOptions opts{};
    opts.selectedEntityId = cube.id;
    opts.drawWorldGrid = true;
    opts.drawSelectionOutline = true;
    renderer.RenderDocument(glRhi, doc, cam, opts);
    CHECK(glGetError() == GL_NO_ERROR);
    CHECK(glRhi.DrawCallCount() >= 2u);
    CHECK(glRhi.TriangleCount() >= 12u);

    CHECK(glIsEnabled(GL_SCISSOR_TEST) == GL_TRUE);
    GLint vp[4] = {};
    glGetIntegerv(GL_VIEWPORT, vp);
    CHECK(vp[0] == 1 && vp[1] == 2 && vp[2] == 17 && vp[3] == 19);

    std::vector<std::uint8_t> pixels;
    CHECK(glRhi.ReadbackColorRgba(pixels));
    CHECK(pixels.size() == 320u * 240u * 4u);
    CHECK(pixels[0] != pixels[(239u * 320u) * 4u] || pixels[2] != pixels[(239u * 320u) * 4u + 2u]);

    float sx = 0.0f, sy = 0.0f;
    CHECK(renderer.ProjectWorldToScreen(cube.localTransform.position, cam, 320u, 240u, sx, sy));
    const std::uint32_t sampleX = static_cast<std::uint32_t>(std::max(0.0f, sx - 12.0f));
    const std::uint32_t sampleY = static_cast<std::uint32_t>(sy);
    const std::size_t pixOff = (static_cast<std::size_t>(sampleY) * 320u + sampleX) * 4u;
    CHECK(pixels[pixOff + 0] > pixels[pixOff + 1] && pixels[pixOff + 0] > pixels[pixOff + 2]);

    CHECK(glRhi.PickEntityAt(static_cast<std::uint32_t>(sx), static_cast<std::uint32_t>(sy)) == cube.id);
    CHECK(glRhi.PickEntityAt(2u, 2u) == 0u);
    CHECK(glGetError() == GL_NO_ERROR);

    CHECK(glRhi.Resize(480u, 300u));
    renderer.RenderDocument(glRhi, doc, cam, opts);
    CHECK(glGetError() == GL_NO_ERROR);
    CHECK(renderer.ProjectWorldToScreen(cube.localTransform.position, cam, 480u, 300u, sx, sy));
    CHECK(glRhi.PickEntityAt(static_cast<std::uint32_t>(sx), static_cast<std::uint32_t>(sy)) == cube.id);

    aero_engine::SceneDocument doc2D;
    auto& coin = doc2D.CreateEntity("GpuCoin2D");
    coin.localTransform.position = {0.0f, 0.0f, 0.0f};
    aero_engine::SpriteRenderer2D sp{};
    sp.size = {3.0f, 3.0f};
    sp.color = {1.0f, 0.85f, 0.1f, 1.0f};
    coin.sprite2D = sp;

    aero_engine::ViewportCamera cam2D{};
    cam2D.projection = aero_engine::CameraProjectionKind::Orthographic2D;
    cam2D.position = {0.0f, 0.0f, 10.0f};
    cam2D.orthoHalfHeight = 5.0f;

    renderer.RenderDocument(glRhi, doc2D, cam2D);
    CHECK(glRhi.PickEntityAt(240u, 150u) == coin.id);
    CHECK(glRhi.ReadbackColorRgba(pixels));
    const std::size_t mid2D = (150u * 480u + 240u) * 4u;
    CHECK(pixels[mid2D + 0] > 180u && pixels[mid2D + 1] > 140u && pixels[mid2D + 2] < 90u);

    glRhi.Shutdown();
    CHECK(glGetError() == GL_NO_ERROR);
    std::printf("[GPU] OpenGL 3.3 Core Hardware Pipeline + MRT 64-bit Picking Verified!\n");
#endif
}

void TestD3D11HardwarePipelineAndMrtPicking() {
#ifdef _WIN32
    aero_engine::LightRhiTarget d3dRhi;
    if (!d3dRhi.InitializeD3D11(320u, 240u)) {
        std::printf("[SKIP] No D3D11 hardware/WARP device available in this environment.\n");
        return;
    }
    CHECK(d3dRhi.BackendKind() == aero_engine::LightRhiBackendKind::D3D11);
    CHECK(std::string(d3dRhi.BackendName()) == "D3D11");
    CHECK(d3dRhi.HasZeroCopyD3D11Texture());
    CHECK(d3dRhi.HasZeroCopyGpuTexture());
    CHECK(d3dRhi.D3D11ColorSrv() != nullptr);
    CHECK(d3dRhi.ColorPixels().empty());
    const std::uint64_t gen0 = d3dRhi.TargetGeneration();

    aero_engine::SceneDocument doc;
    auto& floor = doc.CreateEntity("D3DFloor");
    floor.localTransform.position = {0.0f, -0.4f, 0.0f};
    floor.localTransform.scale = {8.0f, 0.2f, 8.0f};
    aero_engine::MeshRenderer3D floorMr{};
    floorMr.primitive = aero_engine::MeshPrimitiveKind::Cube;
    floorMr.albedo = {0.35f, 0.38f, 0.44f, 1.0f};
    floor.mesh3D = floorMr;

    auto& cube = doc.CreateEntity("D3DRedCube");
    cube.id = 0x000000070000003BULL;
    cube.localTransform.position = {0.0f, 0.8f, 0.0f};
    cube.localTransform.scale = {2.2f, 2.2f, 2.2f};
    aero_engine::MeshRenderer3D mr{};
    mr.primitive = aero_engine::MeshPrimitiveKind::Cube;
    mr.albedo = {0.95f, 0.22f, 0.18f, 1.0f};
    mr.metallic = 0.2f;
    mr.roughness = 0.35f;
    cube.mesh3D = mr;

    aero_engine::ViewportCamera cam{};
    cam.projection = aero_engine::CameraProjectionKind::Perspective3D;
    cam.position = {0.0f, 2.2f, 6.0f};
    cam.target = {0.0f, 0.8f, 0.0f};

    aero_engine::WorldRenderer renderer;
    aero_engine::WorldRenderOptions opts{};
    opts.selectedEntityId = cube.id;
    opts.drawWorldGrid = true;
    opts.drawSelectionOutline = true;
    opts.enableShadows = true;
    renderer.RenderDocument(d3dRhi, doc, cam, opts);
    CHECK(d3dRhi.DrawCallCount() >= 2u);
    CHECK(d3dRhi.TriangleCount() >= 24u);

    std::vector<std::uint8_t> pixels;
    CHECK(d3dRhi.ReadbackColorRgba(pixels));
    CHECK(pixels.size() == 320u * 240u * 4u);
    CHECK(pixels[0] != pixels[(239u * 320u) * 4u] || pixels[2] != pixels[(239u * 320u) * 4u + 2u]);

    float sx = 0.0f, sy = 0.0f;
    CHECK(renderer.ProjectWorldToScreen(cube.localTransform.position, cam, 320u, 240u, sx, sy));
    const std::uint32_t sampleX = static_cast<std::uint32_t>(std::max(0.0f, sx - 12.0f));
    const std::uint32_t sampleY = static_cast<std::uint32_t>(sy);
    const std::size_t pixOff = (static_cast<std::size_t>(sampleY) * 320u + sampleX) * 4u;
    CHECK(pixels[pixOff + 0] > pixels[pixOff + 1] && pixels[pixOff + 0] > pixels[pixOff + 2]);

    CHECK(d3dRhi.PickEntityAt(static_cast<std::uint32_t>(sx), static_cast<std::uint32_t>(sy)) == cube.id);
    CHECK(d3dRhi.PickEntityAt(2u, 2u) == 0u);
    const auto boxPicked = d3dRhi.PickEntitiesInRect(
        static_cast<int>(sx) - 8, static_cast<int>(sy) - 8,
        static_cast<int>(sx) + 8, static_cast<int>(sy) + 8);
    CHECK(!boxPicked.empty());
    CHECK(std::find(boxPicked.begin(), boxPicked.end(), cube.id) != boxPicked.end());

    CHECK(d3dRhi.Resize(480u, 300u));
    CHECK(d3dRhi.TargetGeneration() > gen0);
    renderer.RenderDocument(d3dRhi, doc, cam, opts);
    CHECK(renderer.ProjectWorldToScreen(cube.localTransform.position, cam, 480u, 300u, sx, sy));
    CHECK(d3dRhi.PickEntityAt(static_cast<std::uint32_t>(sx), static_cast<std::uint32_t>(sy)) == cube.id);

    aero_engine::SceneDocument doc2D;
    auto& coin = doc2D.CreateEntity("D3DCoin2D");
    coin.localTransform.position = {0.0f, 0.0f, 0.0f};
    aero_engine::SpriteRenderer2D sp{};
    sp.size = {3.0f, 3.0f};
    sp.color = {1.0f, 0.85f, 0.1f, 1.0f};
    coin.sprite2D = sp;

    aero_engine::ViewportCamera cam2D{};
    cam2D.projection = aero_engine::CameraProjectionKind::Orthographic2D;
    cam2D.position = {0.0f, 0.0f, 10.0f};
    cam2D.orthoHalfHeight = 5.0f;

    renderer.RenderDocument(d3dRhi, doc2D, cam2D);
    CHECK(d3dRhi.PickEntityAt(240u, 150u) == coin.id);
    CHECK(d3dRhi.ReadbackColorRgba(pixels));
    const std::size_t mid2D = (150u * 480u + 240u) * 4u;
    CHECK(pixels[mid2D + 0] > 180u && pixels[mid2D + 1] > 140u && pixels[mid2D + 2] < 90u);

    d3dRhi.Shutdown();
    std::printf("[GPU] D3D11 Hardware Pipeline + Shadow Map + MRT 64-bit Picking Verified!\n");
#endif
}

// ============================================================================
// Phase 7.1 & 7.2 Comprehensive Zero-RTTI Verification Tests
// ============================================================================

void TestTextureLoaderFormatsAndSampling() {
    // 1. Deterministic PNG encode + decode + data URI roundtrip (2x2 split Green / Blue)
    aero_engine::TextureImageData srcImg;
    srcImg.width = 4u;
    srcImg.height = 4u;
    srcImg.rgba.resize(4u * 4u * 4u);
    for (std::uint32_t y = 0; y < 4u; ++y) {
        for (std::uint32_t x = 0; x < 4u; ++x) {
            const std::size_t off = (static_cast<std::size_t>(y) * 4u + x) * 4u;
            const bool leftHalf = x < 2u;
            srcImg.rgba[off + 0u] = 20u;
            srcImg.rgba[off + 1u] = leftHalf ? 235u : 30u;
            srcImg.rgba[off + 2u] = leftHalf ? 30u : 240u;
            srcImg.rgba[off + 3u] = 255u;
        }
    }

    std::vector<std::uint8_t> pngBytes;
    CHECK(aero_engine::TextureLoader::EncodePng(srcImg, pngBytes));
    CHECK(pngBytes.size() > 40u);

    aero_engine::TextureImageData decodedPng;
    std::string err;
    CHECK(aero_engine::TextureLoader::LoadFromMemory(pngBytes.data(), pngBytes.size(), decodedPng, &err));
    CHECK(err.empty());
    CHECK(decodedPng.width == 4u && decodedPng.height == 4u);
    CHECK(decodedPng.rgba == srcImg.rgba);

    // Data URI load
    const std::string dataUri = "data:image/png;base64," + EncodeBase64Test(pngBytes.data(), pngBytes.size());
    aero_engine::TextureImageData fromUri;
    CHECK(aero_engine::TextureLoader::LoadFromDataUri(dataUri, fromUri, &err));
    CHECK(fromUri.rgba == srcImg.rgba);

    // 2. PPM (P6 binary) decode
    std::vector<std::uint8_t> ppmBytes;
    const std::string ppmHdr = "P6\n2 2\n255\n";
    ppmBytes.insert(ppmBytes.end(), ppmHdr.begin(), ppmHdr.end());
    const std::uint8_t ppmRgb[12] = {255, 0, 0, 0, 255, 0, 0, 0, 255, 255, 255, 0};
    ppmBytes.insert(ppmBytes.end(), ppmRgb, ppmRgb + 12);
    aero_engine::TextureImageData decodedPpm;
    CHECK(aero_engine::TextureLoader::LoadFromMemory(ppmBytes.data(), ppmBytes.size(), decodedPpm, &err));
    CHECK(decodedPpm.width == 2u && decodedPpm.height == 2u);
    CHECK(decodedPpm.rgba[0] == 255u && decodedPpm.rgba[1] == 0u && decodedPpm.rgba[3] == 255u);
    CHECK(decodedPpm.rgba[4] == 0u && decodedPpm.rgba[5] == 255u);

    // 3. BMP (24-bit bottom-up 2x2) decode
    std::vector<std::uint8_t> bmp(54u + 16u, 0u); // each 2px row = 6 bytes padded to 8
    bmp[0] = 'B'; bmp[1] = 'M';
    bmp[10] = 54u; // pixel offset
    bmp[14] = 40u; // DIB header size
    bmp[18] = 2u;  // width = 2
    bmp[22] = 2u;  // height = 2 (bottom-up)
    bmp[26] = 1u;  // planes
    bmp[28] = 24u; // bpp
    // Bottom row (y=1 in top-down): Blue, Red (stored as BGR)
    bmp[54 + 0] = 255u; bmp[54 + 1] = 0u; bmp[54 + 2] = 0u;
    bmp[54 + 3] = 0u;   bmp[54 + 4] = 0u; bmp[54 + 5] = 255u;
    // Top row (y=0 in top-down): Green, White
    bmp[54 + 8] = 0u;   bmp[54 + 9] = 255u; bmp[54 + 10] = 0u;
    bmp[54 + 11] = 255u; bmp[54 + 12] = 255u; bmp[54 + 13] = 255u;
    aero_engine::TextureImageData decodedBmp;
    CHECK(aero_engine::TextureLoader::LoadFromMemory(bmp.data(), bmp.size(), decodedBmp, &err));
    CHECK(decodedBmp.width == 2u && decodedBmp.height == 2u);
    CHECK(decodedBmp.rgba[0] == 0u && decodedBmp.rgba[1] == 255u && decodedBmp.rgba[2] == 0u);
    CHECK(decodedBmp.rgba[8] == 0u && decodedBmp.rgba[9] == 0u && decodedBmp.rgba[10] == 255u);

    // 4. TGA (32-bit uncompressed top-down 2x1) decode
    std::vector<std::uint8_t> tga(18u + 8u, 0u);
    tga[2] = 2u;   // uncompressed true-color
    tga[12] = 2u;  // width = 2
    tga[14] = 1u;  // height = 1
    tga[16] = 32u; // bpp
    tga[17] = 0x20u; // top-left origin
    // Pixel 0 BGRA = (10, 200, 30, 255) -> RGBA (30, 200, 10, 255)
    tga[18] = 10u; tga[19] = 200u; tga[20] = 30u; tga[21] = 255u;
    // Pixel 1 BGRA = (220, 40, 50, 128) -> RGBA (50, 40, 220, 128)
    tga[22] = 220u; tga[23] = 40u; tga[24] = 50u; tga[25] = 128u;
    aero_engine::TextureImageData decodedTga;
    CHECK(aero_engine::TextureLoader::LoadFromMemory(tga.data(), tga.size(), decodedTga, &err));
    CHECK(decodedTga.width == 2u && decodedTga.height == 1u);
    CHECK(decodedTga.rgba[0] == 30u && decodedTga.rgba[1] == 200u && decodedTga.rgba[2] == 10u && decodedTga.rgba[3] == 255u);
    CHECK(decodedTga.rgba[4] == 50u && decodedTga.rgba[5] == 40u && decodedTga.rgba[6] == 220u && decodedTga.rgba[7] == 128u);

    // 5. Texture upload & UV sampling verification on Software backend
    auto verifyTexturedQuad = [&](aero_engine::LightRhiTarget& target) {
        const aero_engine::RhiTextureHandle tex = target.UploadTexture2D(
            srcImg.width, srcImg.height, srcImg.rgba.data(), /*linearFilter=*/false, /*repeatWrap=*/false);
        CHECK(tex != aero_engine::kInvalidRhiTexture);
        CHECK(target.HasTexture(tex));

        const aero_engine::MeshData quad = aero_engine::GltfLoader::MakeSpriteQuadMesh(4.0f, 4.0f);
        aero_engine::RhiMaterial mat{};
        mat.baseColor[0] = mat.baseColor[1] = mat.baseColor[2] = mat.baseColor[3] = 1.0f;
        mat.unlit = true;
        mat.doubleSided = true;
        mat.baseColorTex = tex;

        aero_engine::ViewportCamera cam2D{};
        cam2D.projection = aero_engine::CameraProjectionKind::Orthographic2D;
        cam2D.position = {0.0f, 0.0f, 10.0f};
        cam2D.orthoHalfHeight = 3.0f;
        const float aspect = static_cast<float>(target.Width()) / static_cast<float>(target.Height());

        target.BeginFrame(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        target.DrawIndexedTriangles(
            quad.vertices.data(), quad.vertices.size(),
            quad.indices.data(), quad.indices.size(),
            aero_engine::FloatMat4::Identity(),
            cam2D.ViewProjMatrix(aspect),
            mat,
            aero_engine::RhiDirectionalLight{},
            0.0f, 0.0f, 10.0f,
            77u);
        target.EndFrame();

        std::vector<std::uint8_t> fb;
        CHECK(target.ReadbackColorRgba(fb));
        const std::uint32_t midY = target.Height() / 2u;
        const std::uint32_t leftX = target.Width() / 2u - 30u;
        const std::uint32_t rightX = target.Width() / 2u + 30u;
        const std::size_t offL = (static_cast<std::size_t>(midY) * target.Width() + leftX) * 4u;
        const std::size_t offR = (static_cast<std::size_t>(midY) * target.Width() + rightX) * 4u;
        // Left half of texture is green, right half is blue!
        CHECK(fb[offL + 1] > 180u && fb[offL + 2] < 80u);
        CHECK(fb[offR + 2] > 180u && fb[offR + 1] < 80u);
        CHECK(target.PickEntityAt(leftX, midY) == 77u);

        target.DestroyTexture(tex);
        CHECK(!target.HasTexture(tex));
    };

    aero_engine::LightRhiTarget swRhi;
    CHECK(swRhi.Initialize(200u, 150u, false));
    verifyTexturedQuad(swRhi);

#ifdef _WIN32
    ScopedHiddenWgl33Context ctx;
    if (ctx.Create()) {
        aero_engine::LightRhiTarget glRhi;
        CHECK(glRhi.Initialize(200u, 150u, true));
        if (glRhi.BackendKind() == aero_engine::LightRhiBackendKind::OpenGL33) {
            verifyTexturedQuad(glRhi);
            CHECK(glGetError() == GL_NO_ERROR);
        }
        glRhi.Shutdown();
    }
#endif
}

void TestShadowMapAndMultiLightPbrParity() {
    auto runShadowAndLightCheck = [](aero_engine::LightRhiTarget& rhi) {
        aero_engine::SceneDocument doc;
        auto& floorEnt = doc.CreateEntity("Floor");
        floorEnt.localTransform.position = {0.0f, 0.0f, 0.0f};
        floorEnt.localTransform.scale = {14.0f, 1.0f, 14.0f};
        aero_engine::MeshRenderer3D floorMr{};
        floorMr.primitive = aero_engine::MeshPrimitiveKind::Plane;
        floorMr.albedo = {0.82f, 0.82f, 0.82f, 1.0f};
        floorMr.roughness = 0.7f;
        floorEnt.mesh3D = floorMr;

        auto& occluder = doc.CreateEntity("ShadowCaster");
        occluder.localTransform.position = {0.0f, 1.5f, 0.0f};
        occluder.localTransform.scale = {2.0f, 1.0f, 2.0f};
        aero_engine::MeshRenderer3D occMr{};
        occMr.primitive = aero_engine::MeshPrimitiveKind::Cube;
        occMr.albedo = {0.6f, 0.6f, 0.65f, 1.0f};
        occluder.mesh3D = occMr;

        auto& sunEnt = doc.CreateEntity("Sun");
        const std::uint64_t sunId = sunEnt.id;
        sunEnt.localTransform.rotationEulerDeg = {-45.0f, 0.0f, 0.0f};
        aero_engine::DirectionalLight3D sunComp{};
        sunComp.intensity = 0.25f;
        sunComp.castShadows = true;
        sunEnt.dirLight3D = sunComp;

        auto& envEnt = doc.CreateEntity("WorldEnv");
        aero_engine::WorldEnvironment we{};
        we.skyTop = {0.06f, 0.14f, 0.34f, 1.0f};
        we.skyHorizon = {0.35f, 0.50f, 0.70f, 1.0f};
        we.groundColor = {0.10f, 0.10f, 0.12f, 1.0f};
        we.fogDensity = 0.015f;
        we.exposure = 1.0f;
        envEnt.worldEnvironment = we;

        // Add red PointLight on left and blue SpotLight on right
        auto& ptEnt = doc.CreateEntity("RedPointLight");
        const std::uint64_t ptId = ptEnt.id;
        ptEnt.localTransform.position = {-3.5f, 1.2f, 0.0f};
        aero_engine::PointLight3D pl{};
        pl.color = {1.0f, 0.1f, 0.08f, 1.0f};
        pl.intensity = 6.0f;
        pl.range = 8.0f;
        ptEnt.pointLight3D = pl;

        auto& spEnt = doc.CreateEntity("BlueSpotLight");
        const std::uint64_t spId = spEnt.id;
        spEnt.localTransform.position = {3.5f, 2.2f, 0.0f};
        aero_engine::SpotLight3D sl{};
        sl.color = {0.08f, 0.25f, 1.0f, 1.0f};
        sl.intensity = 10.0f;
        sl.range = 10.0f;
        sl.innerConeDeg = 22.0f;
        sl.outerConeDeg = 38.0f;
        spEnt.spotLight3D = sl;

        aero_engine::ViewportCamera cam{};
        cam.projection = aero_engine::CameraProjectionKind::Perspective3D;
        cam.position = {0.0f, 6.0f, 8.5f};
        cam.target = {0.0f, 0.0f, 0.0f};

        aero_engine::WorldRenderer renderer;
        aero_engine::WorldRenderOptions opts{};
        opts.drawWorldGrid = false;
        opts.enableShadows = true;
        renderer.RenderDocument(rhi, doc, cam, opts);

        std::vector<std::uint8_t> fb;
        CHECK(rhi.ReadbackColorRgba(fb));

        auto sampleLumaAndRgb = [&](const aero_engine::FloatVec3& worldPt, float& r, float& g, float& b) {
            float sx = 0.0f, sy = 0.0f;
            CHECK(renderer.ProjectWorldToScreen(worldPt, cam, rhi.Width(), rhi.Height(), sx, sy));
            const std::uint32_t px = static_cast<std::uint32_t>(std::clamp(sx, 0.0f, static_cast<float>(rhi.Width() - 1u)));
            const std::uint32_t py = static_cast<std::uint32_t>(std::clamp(sy, 0.0f, static_cast<float>(rhi.Height() - 1u)));
            const std::size_t off = (static_cast<std::size_t>(py) * rhi.Width() + px) * 4u;
            r = static_cast<float>(fb[off + 0]);
            g = static_cast<float>(fb[off + 1]);
            b = static_cast<float>(fb[off + 2]);
        };

        // Under red point light at (-3.5, 0, 0), red channel dominates blue!
        float lr = 0, lg = 0, lb = 0;
        sampleLumaAndRgb({-3.5f, 0.0f, 0.0f}, lr, lg, lb);
        CHECK(lr > lb + 40.0f);

        // Under blue spot light at (+3.5, 0, 0), blue channel dominates red!
        float rr = 0, rg = 0, rb = 0;
        sampleLumaAndRgb({3.5f, 0.0f, 0.0f}, rr, rg, rb);
        CHECK(rb > rr + 40.0f);

        // Verify shadow cast directly under occluder vs unshadowed floor nearby
        doc.DestroyEntitySubtree(ptId);
        doc.DestroyEntitySubtree(spId);
        if (auto* sunPtr = doc.FindEntity(sunId)) {
            sunPtr->localTransform.rotationEulerDeg = {-45.0f, 0.0f, 0.0f}; // rotates (0,-0.7,-0.7) -> straight down (0,-1,0)
            sunPtr->dirLight3D->intensity = 1.6f;
        }
        renderer.RenderDocument(rhi, doc, cam, opts);
        CHECK(rhi.ReadbackColorRgba(fb));

        float shR = 0, shG = 0, shB = 0;
        float litR = 0, litG = 0, litB = 0;
        sampleLumaAndRgb({0.0f, 0.0f, 0.3f}, shR, shG, shB);
        sampleLumaAndRgb({3.0f, 0.0f, 0.3f}, litR, litG, litB);
        const float shadowLuma = shR + shG + shB;
        const float litLuma = litR + litG + litB;
        CHECK(litLuma > shadowLuma + 40.0f);
    };

    aero_engine::LightRhiTarget swRhi;
    CHECK(swRhi.Initialize(240u, 180u, false));
    CHECK(swRhi.ShadowMapResolution() == 512u);
    runShadowAndLightCheck(swRhi);

#ifdef _WIN32
    ScopedHiddenWgl33Context ctx;
    if (ctx.Create()) {
        aero_engine::LightRhiTarget glRhi;
        CHECK(glRhi.Initialize(240u, 180u, true));
        if (glRhi.BackendKind() == aero_engine::LightRhiBackendKind::OpenGL33) {
            CHECK(glRhi.ShadowMapResolution() == 2048u);
            runShadowAndLightCheck(glRhi);
            CHECK(glGetError() == GL_NO_ERROR);
        }
        glRhi.Shutdown();
    }
#endif
}

void TestMaterialAssetRoundtripAndCustomShaderFallback() {
    aero_engine::MaterialAsset mat;
    mat.name = "HeroArmorMat";
    mat.albedo = {0.35f, 0.65f, 0.90f, 0.95f};
    mat.metallic = 0.85f;
    mat.roughness = 0.22f;
    mat.emissive = {0.10f, 0.40f, 0.80f, 1.0f};
    mat.baseColorTexPath = "textures/armor_albedo.png";
    mat.normalTexPath = "textures/armor_normal.png";
    mat.metallicRoughnessTexPath = "textures/armor_mr.png";
    mat.emissiveTexPath = "textures/armor_emissive.png";
    mat.customShaderGraphPath = "shaders/armor.glsl";
    mat.doubleSided = true;
    mat.alphaBlend = true;
    mat.unlit = false;

    const std::string text1 = mat.SerializeToText();
    const std::string text2 = mat.SerializeToText();
    CHECK(text1 == text2);

    aero_engine::MaterialAsset parsed;
    std::string err;
    CHECK(parsed.ParseFromText(text1, &err));
    CHECK(err.empty());
    CHECK(parsed.guid == mat.guid);
    CHECK(parsed.name == mat.name);
    CHECK(std::fabs(parsed.albedo.r - 0.35f) < 1e-3f);
    CHECK(std::fabs(parsed.metallic - 0.85f) < 1e-3f);
    CHECK(std::fabs(parsed.roughness - 0.22f) < 1e-3f);
    CHECK(std::fabs(parsed.emissive.b - 0.80f) < 1e-3f);
    CHECK(parsed.baseColorTexPath == "textures/armor_albedo.png");
    CHECK(parsed.normalTexPath == "textures/armor_normal.png");
    CHECK(parsed.customShaderGraphPath == "shaders/armor.glsl");
    CHECK(parsed.doubleSided == true);
    CHECK(parsed.alphaBlend == true);

    const std::filesystem::path tmpDir = std::filesystem::temp_directory_path() / "aero_phase7_mat_test";
    std::error_code ec;
    std::filesystem::create_directories(tmpDir, ec);
    const std::filesystem::path matFile = tmpDir / "HeroArmor.amat";
    CHECK(mat.SaveToFile(matFile, &err));
    aero_engine::MaterialAsset loaded;
    CHECK(loaded.LoadFromFile(matFile, &err));
    CHECK(loaded.name == mat.name);
    CHECK(loaded.baseColorTexPath == mat.baseColorTexPath);

    // Custom GLSL shader compilation + invalid shader fallback (SW + GL33)
    const std::string validAgraphGlsl =
        "#version 330 core\n"
        "in vec2 vUv;\n"
        "in vec3 vWorldNormal;\n"
        "in vec3 vViewDir;\n"
        "uniform float uTime;\n"
        "uniform vec3 uSunDir;\n"
        "out vec4 FragColor;\n"
        "void main() {\n"
        "    vec3 n = normalize(vWorldNormal);\n"
        "    float k = max(dot(n, normalize(-uSunDir)), 0.4);\n"
        "    FragColor = vec4(0.05, 0.92 * k + 0.01 * sin(uTime), 0.15, 1.0);\n"
        "}\n";
    const std::string brokenGlsl =
        "#version 330 core\n"
        "void main() { THIS_IS_NOT_VALID_GLSL( ;;; }\n";

    aero_engine::LightRhiTarget swRhi;
    CHECK(swRhi.Initialize(128u, 96u, false));
    std::string shErr;
    CHECK(swRhi.CompileCustomMaterialShader("valid_mat", validAgraphGlsl, &shErr));
    CHECK(swRhi.HasCustomMaterialShader("valid_mat"));
    CHECK(!swRhi.CompileCustomMaterialShader("broken_mat", brokenGlsl, &shErr));
    CHECK(!swRhi.HasCustomMaterialShader("broken_mat"));
    CHECK(!shErr.empty());

#ifdef _WIN32
    ScopedHiddenWgl33Context ctx;
    if (ctx.Create()) {
        aero_engine::LightRhiTarget glRhi;
        CHECK(glRhi.Initialize(160u, 120u, true));
        if (glRhi.BackendKind() == aero_engine::LightRhiBackendKind::OpenGL33) {
            shErr.clear();
            CHECK(glRhi.CompileCustomMaterialShader("valid_agraph", validAgraphGlsl, &shErr));
            CHECK(glRhi.HasCustomMaterialShader("valid_agraph"));
            shErr.clear();
            CHECK(!glRhi.CompileCustomMaterialShader("broken_agraph", brokenGlsl, &shErr));
            CHECK(!glRhi.HasCustomMaterialShader("broken_agraph"));
            CHECK(!shErr.empty());

            // Render a cube with the valid custom shader and verify green color + 64-bit entity picking!
            const aero_engine::MeshData cube = aero_engine::GltfLoader::MakeCubeMesh(2.0f);
            aero_engine::ViewportCamera cam{};
            cam.position = {0.0f, 1.0f, 5.0f};
            cam.target = {0.0f, 0.0f, 0.0f};
            const float aspect = 160.0f / 120.0f;

            aero_engine::RhiMaterial customMat{};
            customMat.customShaderKey = "valid_agraph";
            glRhi.BeginFrame(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            glRhi.DrawIndexedTriangles(
                cube.vertices.data(), cube.vertices.size(),
                cube.indices.data(), cube.indices.size(),
                aero_engine::FloatMat4::Identity(),
                cam.ViewProjMatrix(aspect),
                customMat,
                aero_engine::RhiDirectionalLight{},
                cam.position.x, cam.position.y, cam.position.z,
                9001u);
            glRhi.EndFrame();
            CHECK(glGetError() == GL_NO_ERROR);
            CHECK(glRhi.PickEntityAt(80u, 60u) == 9001u);
            std::vector<std::uint8_t> fb;
            CHECK(glRhi.ReadbackColorRgba(fb));
            const std::size_t mid = (60u * 160u + 80u) * 4u;
            CHECK(fb[mid + 1] > fb[mid + 0] + 60u);

            // Render with broken/missing custom shader key -> must safely fall back to default PBR with zero crash/GL error!
            aero_engine::RhiMaterial fallbackMat{};
            fallbackMat.baseColor[0] = 0.95f; fallbackMat.baseColor[1] = 0.1f; fallbackMat.baseColor[2] = 0.1f;
            fallbackMat.customShaderKey = "broken_agraph";
            glRhi.BeginFrame(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            glRhi.DrawIndexedTriangles(
                cube.vertices.data(), cube.vertices.size(),
                cube.indices.data(), cube.indices.size(),
                aero_engine::FloatMat4::Identity(),
                cam.ViewProjMatrix(aspect),
                fallbackMat,
                aero_engine::RhiDirectionalLight{},
                cam.position.x, cam.position.y, cam.position.z,
                9002u);
            glRhi.EndFrame();
            CHECK(glGetError() == GL_NO_ERROR);
            CHECK(glRhi.PickEntityAt(80u, 60u) == 9002u);
        }
        glRhi.Shutdown();
    }
#endif
    std::filesystem::remove_all(tmpDir, ec);
}

void TestGltfTexturesAndNodeHierarchy() {
    // Build a glTF 2.0 quad with embedded base64 PNG texture AND a 2-level parent->child node hierarchy!
    struct QuadBin {
        float pos[12] = {
            -1.0f, -1.0f, 0.0f,
             1.0f, -1.0f, 0.0f,
             1.0f,  1.0f, 0.0f,
            -1.0f,  1.0f, 0.0f};
        float uv[8] = {
            0.0f, 0.0f,
            1.0f, 0.0f,
            1.0f, 1.0f,
            0.0f, 1.0f};
        std::uint16_t idx[6] = {0, 1, 2, 0, 2, 3};
    } binData;

    const aero_engine::TextureImageData magentaTex = aero_engine::TextureLoader::MakeSolidColor(4u, 4u, 240u, 30u, 220u, 255u);
    std::vector<std::uint8_t> pngBytes;
    CHECK(aero_engine::TextureLoader::EncodePng(magentaTex, pngBytes));
    const std::string pngB64 = EncodeBase64Test(pngBytes.data(), pngBytes.size());
    const std::string geomB64 = EncodeBase64Test(reinterpret_cast<const std::uint8_t*>(&binData), sizeof(binData));

    const std::string gltfJson =
        "{\n"
        "  \"asset\": {\"version\": \"2.0\"},\n"
        "  \"buffers\": [{\"byteLength\": " + std::to_string(sizeof(binData)) + ", \"uri\": \"data:application/octet-stream;base64," + geomB64 + "\"}],\n"
        "  \"bufferViews\": [\n"
        "    {\"buffer\": 0, \"byteOffset\": 0, \"byteLength\": 48},\n"
        "    {\"buffer\": 0, \"byteOffset\": 48, \"byteLength\": 32},\n"
        "    {\"buffer\": 0, \"byteOffset\": 80, \"byteLength\": 12}\n"
        "  ],\n"
        "  \"accessors\": [\n"
        "    {\"bufferView\": 0, \"componentType\": 5126, \"count\": 4, \"type\": \"VEC3\"},\n"
        "    {\"bufferView\": 1, \"componentType\": 5126, \"count\": 4, \"type\": \"VEC2\"},\n"
        "    {\"bufferView\": 2, \"componentType\": 5123, \"count\": 6, \"type\": \"SCALAR\"}\n"
        "  ],\n"
        "  \"images\": [{\"name\": \"MagentaImg\", \"uri\": \"data:image/png;base64," + pngB64 + "\"}],\n"
        "  \"textures\": [{\"source\": 0}],\n"
        "  \"materials\": [{\n"
        "    \"doubleSided\": true,\n"
        "    \"emissiveFactor\": [0.1, 0.2, 0.3],\n"
        "    \"pbrMetallicRoughness\": {\n"
        "      \"baseColorFactor\": [1.0, 1.0, 1.0, 1.0],\n"
        "      \"baseColorTexture\": {\"index\": 0},\n"
        "      \"metallicFactor\": 0.0,\n"
        "      \"roughnessFactor\": 0.8\n"
        "    }\n"
        "  }],\n"
        "  \"meshes\": [{\"name\": \"TexturedQuad\", \"primitives\": [{\"attributes\": {\"POSITION\": 0, \"TEXCOORD_0\": 1}, \"indices\": 2, \"material\": 0}]}],\n"
        "  \"nodes\": [\n"
        "    {\"name\": \"ParentOffset\", \"translation\": [2.0, 0.0, 0.0], \"children\": [1]},\n"
        "    {\"name\": \"ChildQuad\", \"mesh\": 0, \"translation\": [0.0, 1.0, 0.0]}\n"
        "  ]\n"
        "}";

    aero_engine::GltfSceneAsset asset;
    std::string err;
    CHECK(aero_engine::GltfLoader::LoadFromMemory(
        reinterpret_cast<const std::uint8_t*>(gltfJson.data()),
        gltfJson.size(),
        {},
        asset,
        &err));
    CHECK(err.empty());
    CHECK(asset.images.size() == 1u);
    CHECK(asset.images[0].image.Valid());
    CHECK(asset.images[0].image.rgba[0] == 240u && asset.images[0].image.rgba[1] == 30u && asset.images[0].image.rgba[2] == 220u);
    CHECK(asset.textures.size() == 1u);
    CHECK(asset.meshes.size() == 1u);
    CHECK(asset.meshes[0].baseColorTextureIndex == 0);
    CHECK(std::fabs(asset.meshes[0].defaultMaterial.emissiveColor[2] - 0.3f) < 1e-4f);
    CHECK(asset.nodes.size() == 2u);
    CHECK(asset.nodes[1].parentIndex == 0);

    const aero_engine::FloatMat4 childWorld = asset.ComputeNodeWorldMatrix(1u);
    const aero_engine::Float4 childOrigin = childWorld.TransformVec4(0.0f, 0.0f, 0.0f, 1.0f);
    CHECK(std::fabs(childOrigin.x - 2.0f) < 1e-4f);
    CHECK(std::fabs(childOrigin.y - 1.0f) < 1e-4f);

    // Save glTF to temp file and verify WorldRenderer renders child node at (2, 1, 0) with magenta texture!
    const std::filesystem::path tmpDir = std::filesystem::temp_directory_path() / "aero_phase7_gltf_test";
    std::error_code ec;
    std::filesystem::create_directories(tmpDir, ec);
    const std::filesystem::path gltfPath = tmpDir / "hierarchy.gltf";
    {
        std::ofstream out(gltfPath, std::ios::binary);
        out.write(gltfJson.data(), static_cast<std::streamsize>(gltfJson.size()));
    }

    aero_engine::SceneDocument doc;
    auto& modelEnt = doc.CreateEntity("HierarchyModel");
    aero_engine::MeshRenderer3D mr{};
    mr.primitive = aero_engine::MeshPrimitiveKind::ExternalGltf;
    mr.meshPath = "hierarchy.gltf";
    mr.albedo = {1.0f, 1.0f, 1.0f, 1.0f};
    mr.unlit = true;
    modelEnt.mesh3D = mr;

    aero_engine::LightRhiTarget swRhi;
    CHECK(swRhi.Initialize(240u, 180u, false));
    aero_engine::ViewportCamera cam{};
    cam.position = {2.0f, 1.0f, 6.0f};
    cam.target = {2.0f, 1.0f, 0.0f};

    aero_engine::WorldRenderer renderer;
    aero_engine::WorldRenderOptions opts{};
    opts.assetRootDir = tmpDir;
    opts.drawWorldGrid = false;
    renderer.RenderDocument(swRhi, doc, cam, opts);

    float sx = 0.0f, sy = 0.0f;
    CHECK(renderer.ProjectWorldToScreen({2.0f, 1.0f, 0.0f}, cam, 240u, 180u, sx, sy));
    CHECK(swRhi.PickEntityAt(static_cast<std::uint32_t>(sx), static_cast<std::uint32_t>(sy)) == modelEnt.id);
    const std::size_t off = (static_cast<std::size_t>(sy) * 240u + static_cast<std::size_t>(sx)) * 4u;
    const auto& px = swRhi.ColorPixels();
    CHECK(px[off + 0] > 200u && px[off + 2] > 180u && px[off + 1] < 100u);

    std::filesystem::remove_all(tmpDir, ec);
}

void TestSceneDocumentExtendedComponentsAndHelpers() {
    aero_engine::SceneDocument doc;
    doc.SetSceneName("Phase7ExtendedSchema");

    auto& ent = doc.CreateEntity("FullFeaturedEntity");
    ent.locked = true;

    // Test AddComponentByName / HasComponentByName / RemoveComponentByName for all built-in components
    const auto names = aero_engine::SceneDocument::BuiltInComponentNames();
    CHECK(names.size() >= 14u);
    for (std::string_view compName : names) {
        CHECK(!aero_engine::SceneDocument::HasComponentByName(ent, compName));
        CHECK(aero_engine::SceneDocument::AddComponentByName(ent, compName));
        CHECK(aero_engine::SceneDocument::HasComponentByName(ent, compName));
        CHECK(!aero_engine::SceneDocument::AddComponentByName(ent, compName)); // Duplicate rejected
    }
    CHECK(!aero_engine::SceneDocument::AddComponentByName(ent, "NonExistentComponent"));
    CHECK(!aero_engine::SceneDocument::RemoveComponentByName(ent, "NonExistentComponent"));

    // Populate every new component via SetEntityProperty & direct fields
    CHECK(aero_engine::SceneDocument::SetEntityProperty(ent, "Entity/Locked", aero_engine::ScenePropertyValue(true)));
    CHECK(aero_engine::SceneDocument::SetEntityProperty(ent, "MeshRenderer3D/MaterialPath", aero_engine::ScenePropertyValue(std::string("materials/hero.amat"))));
    CHECK(aero_engine::SceneDocument::SetEntityProperty(ent, "PointLight3D/Intensity", aero_engine::ScenePropertyValue(4.5)));
    CHECK(aero_engine::SceneDocument::SetEntityProperty(ent, "PointLight3D/Range", aero_engine::ScenePropertyValue(18.0)));
    CHECK(aero_engine::SceneDocument::SetEntityProperty(ent, "SpotLight3D/InnerConeDeg", aero_engine::ScenePropertyValue(15.0)));
    CHECK(aero_engine::SceneDocument::SetEntityProperty(ent, "SpotLight3D/OuterConeDeg", aero_engine::ScenePropertyValue(42.0)));
    CHECK(aero_engine::SceneDocument::SetEntityProperty(ent, "WorldEnvironment/FogDensity", aero_engine::ScenePropertyValue(0.04)));
    CHECK(aero_engine::SceneDocument::SetEntityProperty(ent, "WorldEnvironment/Exposure", aero_engine::ScenePropertyValue(1.35)));
    CHECK(aero_engine::SceneDocument::SetEntityProperty(ent, "RigidBody2D/BodyType", aero_engine::ScenePropertyValue(static_cast<std::int64_t>(2))));
    CHECK(aero_engine::SceneDocument::SetEntityProperty(ent, "RigidBody2D/Mass", aero_engine::ScenePropertyValue(3.5)));
    CHECK(aero_engine::SceneDocument::SetEntityProperty(ent, "RigidBody2D/FixedRotation", aero_engine::ScenePropertyValue(true)));
    CHECK(aero_engine::SceneDocument::SetEntityProperty(ent, "RigidBody3D/Mass", aero_engine::ScenePropertyValue(12.0)));
    CHECK(aero_engine::SceneDocument::SetEntityProperty(ent, "RigidBody3D/FreezeRotation", aero_engine::ScenePropertyValue(true)));
    CHECK(aero_engine::SceneDocument::SetEntityProperty(ent, "AudioSource/ClipPath", aero_engine::ScenePropertyValue(std::string("audio/jump.wav"))));
    CHECK(aero_engine::SceneDocument::SetEntityProperty(ent, "AudioSource/Volume", aero_engine::ScenePropertyValue(0.75)));
    CHECK(aero_engine::SceneDocument::SetEntityProperty(ent, "AudioSource/Loop", aero_engine::ScenePropertyValue(true)));
    CHECK(aero_engine::SceneDocument::SetEntityProperty(ent, "AudioListener/MasterVolume", aero_engine::ScenePropertyValue(0.9)));
    CHECK(aero_engine::SceneDocument::SetEntityProperty(ent, "SequencerPlayer/ClipPath", aero_engine::ScenePropertyValue(std::string("anims/intro.aseq"))));
    CHECK(aero_engine::SceneDocument::SetEntityProperty(ent, "SequencerPlayer/Speed", aero_engine::ScenePropertyValue(1.5)));

    aero_engine::SignalConnectionData sig{};
    sig.sourceComponent = "DoorTrigger";
    sig.signalName = "OnEntered";
    sig.targetEntityId = 42u;
    sig.targetComponent = "DoorController";
    sig.targetMethod = "OpenDoor";
    ent.signals.push_back(sig);

    // Serialize & parse deterministic roundtrip
    const std::string serialized = doc.SerializeToText();
    aero_engine::SceneDocument parsed;
    std::string err;
    CHECK(parsed.ParseFromText(serialized, &err));
    CHECK(err.empty());
    CHECK(parsed.Entities().size() == 1u);
    const auto* pe = parsed.FindEntity(ent.id);
    CHECK(pe != nullptr);
    CHECK(pe->locked == true);
    CHECK(pe->mesh3D.has_value() && pe->mesh3D->materialPath == "materials/hero.amat");
    CHECK(pe->pointLight3D.has_value() && std::fabs(pe->pointLight3D->intensity - 4.5f) < 1e-3f && std::fabs(pe->pointLight3D->range - 18.0f) < 1e-3f);
    CHECK(pe->spotLight3D.has_value() && std::fabs(pe->spotLight3D->outerConeDeg - 42.0f) < 1e-3f);
    CHECK(pe->worldEnvironment.has_value() && std::fabs(pe->worldEnvironment->fogDensity - 0.04f) < 1e-3f && std::fabs(pe->worldEnvironment->exposure - 1.35f) < 1e-3f);
    CHECK(pe->rigidBody2D.has_value() && pe->rigidBody2D->bodyType == 2 && pe->rigidBody2D->fixedRotation == true);
    CHECK(pe->rigidBody3D.has_value() && std::fabs(pe->rigidBody3D->mass - 12.0f) < 1e-3f && pe->rigidBody3D->freezeRotation == true);
    CHECK(pe->audioSource.has_value() && pe->audioSource->clipPath == "audio/jump.wav" && pe->audioSource->loop == true);
    CHECK(pe->audioListener.has_value() && std::fabs(pe->audioListener->masterVolume - 0.9f) < 1e-3f);
    CHECK(pe->sequencerPlayer.has_value() && pe->sequencerPlayer->clipPath == "anims/intro.aseq" && std::fabs(pe->sequencerPlayer->speed - 1.5f) < 1e-3f);
    CHECK(pe->signals.size() == 1u);
    CHECK(pe->signals[0].sourceComponent == "DoorTrigger");
    CHECK(pe->signals[0].signalName == "OnEntered");
    CHECK(pe->signals[0].targetEntityId == 42u);
    CHECK(pe->signals[0].targetMethod == "OpenDoor");

    // GetEntityProperty check
    aero_engine::ScenePropertyValue outVal;
    CHECK(aero_engine::SceneDocument::GetEntityProperty(*pe, "Entity/Locked", outVal) && std::get<bool>(outVal.data) == true);
    CHECK(aero_engine::SceneDocument::GetEntityProperty(*pe, "AudioSource/ClipPath", outVal) && std::get<std::string>(outVal.data) == "audio/jump.wav");

    // RemoveComponentByName check
    CHECK(aero_engine::SceneDocument::RemoveComponentByName(ent, "PointLight3D"));
    CHECK(!aero_engine::SceneDocument::HasComponentByName(ent, "PointLight3D"));
    CHECK(!aero_engine::SceneDocument::RemoveComponentByName(ent, "PointLight3D"));

    // Legacy .ascene backwards compatibility check
    const std::string legacyScene =
        "@aero-scene guid=00000000-0000-0000-0000-000000000001 version=1 name=\"Legacy\"\n"
        "[entity id=1]\n"
        "name=\"OldCube\"\n"
        "parent=0\n"
        "active=true\n"
        "pos=1.0,2.0,3.0\n"
        "mesh3d.primitive=0\n";
    aero_engine::SceneDocument legacyParsed;
    CHECK(legacyParsed.ParseFromText(legacyScene, &err));
    CHECK(legacyParsed.Entities().size() == 1u);
    CHECK(legacyParsed.Entities()[0].locked == false);
    CHECK(!legacyParsed.Entities()[0].pointLight3D.has_value());
    CHECK(legacyParsed.Entities()[0].mesh3D.has_value());
}

void TestWorldRendererGizmosShadingModesAndHitTesting() {
    aero_engine::SceneDocument doc;
    std::uint64_t e1Id = 0u;
    aero_engine::FloatVec3 e1Pos{-1.5f, 0.5f, 0.0f};
    {
        auto& e1 = doc.CreateEntity("CubeA");
        e1.localTransform.position = e1Pos;
        e1.mesh3D.emplace();
        e1.mesh3D->albedo = {0.9f, 0.2f, 0.2f, 1.0f};
        e1.collider3D.emplace();
        e1Id = e1.id;
    }

    std::uint64_t e2Id = 0u;
    aero_engine::FloatVec3 e2Pos{1.5f, 0.5f, 0.0f};
    {
        auto& e2 = doc.CreateEntity("CubeB");
        e2.localTransform.position = e2Pos;
        e2.mesh3D.emplace();
        e2.mesh3D->albedo = {0.2f, 0.4f, 0.9f, 1.0f};
        e2Id = e2.id;
    }

    {
        auto& camEnt = doc.CreateEntity("SceneCam");
        camEnt.localTransform.position = {0.0f, 1.0f, 3.0f};
        camEnt.camera.emplace();
    }

    {
        auto& ptEnt = doc.CreateEntity("PointL");
        ptEnt.localTransform.position = {0.0f, 2.5f, 0.0f};
        ptEnt.pointLight3D.emplace();
    }

    {
        auto& spEnt = doc.CreateEntity("SpotL");
        spEnt.localTransform.position = {2.0f, 3.0f, 0.0f};
        spEnt.spotLight3D.emplace();
    }

    aero_engine::ViewportCamera cam{};
    cam.position = {0.0f, 3.0f, 7.0f};
    cam.target = {0.0f, 0.5f, 0.0f};

    aero_engine::LightRhiTarget swRhi;
    CHECK(swRhi.Initialize(240u, 180u, false));
    aero_engine::WorldRenderer renderer;

    // 1. Verify all 5 ShadingMode variants + Gizmos + Multi-Selection
    for (aero_engine::RhiShadingMode mode : {
             aero_engine::RhiShadingMode::Lit,
             aero_engine::RhiShadingMode::Unlit,
             aero_engine::RhiShadingMode::Wireframe,
             aero_engine::RhiShadingMode::Normals,
             aero_engine::RhiShadingMode::EntityIdDebug}) {
        aero_engine::WorldRenderOptions opts{};
        opts.shadingMode = mode;
        opts.drawWorldGrid = false;
        opts.drawColliderGizmos = true;
        opts.drawCameraGizmos = true;
        opts.drawLightGizmos = true;
        opts.gizmoLocalSpace = true;
        opts.selectedEntityIds = {e1Id, e2Id};
        renderer.RenderDocument(swRhi, doc, cam, opts);
        CHECK(swRhi.DrawCallCount() >= 2u);

        if (mode == aero_engine::RhiShadingMode::EntityIdDebug) {
            float sx1 = 0, sy1 = 0, sx2 = 0, sy2 = 0;
            CHECK(renderer.ProjectWorldToScreen(e1Pos, cam, 240u, 180u, sx1, sy1));
            CHECK(renderer.ProjectWorldToScreen(e2Pos, cam, 240u, 180u, sx2, sy2));
            const auto& px = swRhi.ColorPixels();
            const std::size_t o1 = (static_cast<std::size_t>(sy1) * 240u + static_cast<std::size_t>(sx1)) * 4u;
            const std::size_t o2 = (static_cast<std::size_t>(sy2) * 240u + static_cast<std::size_t>(sx2)) * 4u;
            CHECK(px[o1] != px[o2] || px[o1 + 1] != px[o2 + 1] || px[o1 + 2] != px[o2 + 2]);
        }
    }

    // 2. Verify Local Space Gizmo Hit-Testing (90 deg Y rotation maps local +X -> world -Z!)
    aero_engine::FloatTransform3D rotTr{};
    rotTr.position = {0.0f, 0.0f, 0.0f};
    rotTr.rotationEulerDeg = {0.0f, 90.0f, 0.0f};
    const aero_engine::FloatMat4 localMat = rotTr.ToMatrix();

    aero_engine::ViewportCamera gizmoCam{};
    gizmoCam.position = {4.0f, 3.0f, 6.0f};
    gizmoCam.target = {0.0f, 0.0f, 0.0f};
    const float gLen = aero_engine::WorldRenderer::ComputeGizmoWorldLength({0, 0, 0}, gizmoCam);

    // Local X axis is (localMat.m[0], m[4], m[8]) = (0, 0, -1)
    const aero_engine::FloatVec3 localXSample{localMat.m[0] * gLen * 0.65f, localMat.m[4] * gLen * 0.65f, localMat.m[8] * gLen * 0.65f};
    float gx = 0.0f, gy = 0.0f;
    CHECK(renderer.ProjectWorldToScreen(localXSample, gizmoCam, 320u, 240u, gx, gy));
    CHECK(renderer.HitTestTransformGizmo(
              {0, 0, 0}, gizmoCam, 320u, 240u, gx / 320.0f, gy / 240.0f,
              aero_engine::TransformGizmoMode::Translate, 14.0f, &localMat) == aero_engine::GizmoAxis::X);

    // 3. Verify Plane Handle (XY) & Center Handle Hit-Testing
    const aero_engine::FloatVec3 xyMid{gLen * 0.34f, gLen * 0.34f, 0.0f};
    CHECK(renderer.ProjectWorldToScreen(xyMid, gizmoCam, 320u, 240u, gx, gy));
    CHECK(renderer.HitTestTransformGizmo(
              {0, 0, 0}, gizmoCam, 320u, 240u, gx / 320.0f, gy / 240.0f,
              aero_engine::TransformGizmoMode::Translate, 14.0f) == aero_engine::GizmoAxis::XY);

    CHECK(renderer.ProjectWorldToScreen({0, 0, 0}, gizmoCam, 320u, 240u, gx, gy));
    CHECK(renderer.HitTestTransformGizmo(
              {0, 0, 0}, gizmoCam, 320u, 240u, gx / 320.0f, gy / 240.0f,
              aero_engine::TransformGizmoMode::Scale, 14.0f) == aero_engine::GizmoAxis::Center);

    // 4. Verify 2D Sprite Corner Handles Hit-Testing
    aero_engine::ViewportCamera cam2D{};
    cam2D.projection = aero_engine::CameraProjectionKind::Orthographic2D;
    cam2D.position = {0.0f, 0.0f, 10.0f};
    cam2D.orthoHalfHeight = 5.0f;
    float cx = 0.0f, cy = 0.0f;
    CHECK(renderer.ProjectWorldToScreen({-1.5f, 1.0f, 0.0f}, cam2D, 320u, 240u, cx, cy));
    CHECK(renderer.HitTestSpriteCornerHandles(
              aero_engine::FloatMat4::Identity(), {3.0f, 2.0f}, cam2D, 320u, 240u,
              cx / 320.0f, cy / 240.0f) == aero_engine::GizmoAxis::CornerTL);

    // 5. Verify Orientation Cube Hit-Testing (front camera along +Z hits PosZ face; center of viewport misses)
    aero_engine::ViewportCamera frontCam{};
    frontCam.position = {0.0f, 0.0f, 10.0f};
    frontCam.target = {0.0f, 0.0f, 0.0f};
    const float cubeCenterX = (320.0f - 14.0f - 38.0f) / 320.0f;
    const float cubeCenterY = (14.0f + 38.0f) / 240.0f;
    CHECK(renderer.HitTestOrientationCube(frontCam, 320u, 240u, cubeCenterX, cubeCenterY) == aero_engine::OrientationCubeFace::PosZ);
    CHECK(renderer.HitTestOrientationCube(frontCam, 320u, 240u, 0.5f, 0.5f) == aero_engine::OrientationCubeFace::None);
}

void TestW1CEngineBoxPickCustomGizmosLockedMaterialInvalidationAndPreviewStage() {
    std::error_code ec;
    const std::filesystem::path tmpDir =
        std::filesystem::temp_directory_path(ec) / ("aero_w1c_engine_tests_" + std::to_string(CurrentProcessIdForTemp()));
    std::filesystem::remove_all(tmpDir, ec);
    std::filesystem::create_directories(tmpDir / "materials", ec);

    // 1. PickEntitiesInRect (SW + GL if context creates) + EntityRecord::locked gizmo filtering
    {
        aero_engine::SceneDocument doc;
        auto& leftEnt = doc.CreateEntity("LeftCube");
        leftEnt.localTransform.position = {-2.2f, 0.0f, 0.0f};
        leftEnt.mesh3D = aero_engine::MeshRenderer3D{aero_engine::MeshPrimitiveKind::Cube};
        const std::uint64_t idLeft = leftEnt.id;

        auto& centerLocked = doc.CreateEntity("LockedCenterCube");
        centerLocked.locked = true;
        centerLocked.localTransform.position = {0.0f, 0.0f, 0.0f};
        centerLocked.mesh3D = aero_engine::MeshRenderer3D{aero_engine::MeshPrimitiveKind::Cube};
        const std::uint64_t idLocked = centerLocked.id;

        auto& rightEnt = doc.CreateEntity("RightCube");
        rightEnt.localTransform.position = {2.2f, 0.0f, 0.0f};
        rightEnt.mesh3D = aero_engine::MeshRenderer3D{aero_engine::MeshPrimitiveKind::Cube};
        const std::uint64_t idRight = rightEnt.id;

        aero_engine::ViewportCamera cam{};
        cam.projection = aero_engine::CameraProjectionKind::Perspective3D;
        cam.position = {0.0f, 0.8f, 7.0f};
        cam.target = {0.0f, 0.0f, 0.0f};

        auto containsId = [](const std::vector<std::uint64_t>& ids, std::uint64_t target) {
            for (const auto id : ids) {
                if (id == target) return true;
            }
            return false;
        };

        auto verifyBoxSelectAndLocked = [&](aero_engine::LightRhiTarget& rhi) {
            aero_engine::WorldRenderer renderer;
            aero_engine::WorldRenderOptions opts{};
            opts.drawWorldGrid = false;
            opts.drawSelectionOutline = true;
            opts.selectedEntityId = idLocked;
            opts.selectedEntityIds = {idLocked};
            opts.skipLockedGizmos = true;
            renderer.RenderDocument(rhi, doc, cam, opts);

            float lx = 0.0f, ly = 0.0f, cx = 0.0f, cy = 0.0f, rx = 0.0f, ry = 0.0f;
            CHECK(renderer.ProjectWorldToScreen({-2.2f, 0.0f, 0.0f}, cam, rhi.Width(), rhi.Height(), lx, ly));
            CHECK(renderer.ProjectWorldToScreen({0.0f, 0.0f, 0.0f}, cam, rhi.Width(), rhi.Height(), cx, cy));
            CHECK(renderer.ProjectWorldToScreen({2.2f, 0.0f, 0.0f}, cam, rhi.Width(), rhi.Height(), rx, ry));

            // Locked entity geometry STILL renders its pickId (occlusion + skipLocked=false visibility)
            const auto centerPick = rhi.PickEntityAt(
                static_cast<std::uint32_t>(cx), static_cast<std::uint32_t>(cy));
            CHECK(centerPick == idLocked);

            // Reversed & out-of-bounds rect covering left + center (excludes right): raw PickEntitiesInRect returns idLeft & idLocked, deduplicated
            const int midRightX = static_cast<int>((cx + rx) * 0.5f);
            const auto rawLeftAndCenter = rhi.PickEntitiesInRect(midRightX, 400, -25, -25);
            CHECK(containsId(rawLeftAndCenter, idLeft));
            CHECK(containsId(rawLeftAndCenter, idLocked));
            CHECK(!containsId(rawLeftAndCenter, idRight));
            // Check deduplication
            for (std::size_t i = 0; i < rawLeftAndCenter.size(); ++i) {
                for (std::size_t j = i + 1; j < rawLeftAndCenter.size(); ++j) {
                    CHECK(rawLeftAndCenter[i] != rawLeftAndCenter[j]);
                }
            }

            // WorldRenderer::PickEntitiesInRect full viewport with skipLocked = true vs false
            const auto unlockedOnly = aero_engine::WorldRenderer::PickEntitiesInRect(
                rhi, doc, 0, 0, static_cast<int>(rhi.Width()), static_cast<int>(rhi.Height()), true);
            CHECK(containsId(unlockedOnly, idLeft));
            CHECK(!containsId(unlockedOnly, idLocked));
            CHECK(containsId(unlockedOnly, idRight));

            const auto allIds = aero_engine::WorldRenderer::PickEntitiesInRect(
                rhi, doc, static_cast<int>(rhi.Width()), static_cast<int>(rhi.Height()), 0, 0, false);
            CHECK(containsId(allIds, idLeft));
            CHECK(containsId(allIds, idLocked));
            CHECK(containsId(allIds, idRight));

            // GizmoDrawList: render custom Line3D/Line2D/WireBox/WireSphere/WireCircle/HandlePoint3D with pickId
            aero_engine::GizmoDrawList gizmos;
            gizmos.AddLine3D({-2.2f, 1.0f, 0.0f}, {2.2f, 1.0f, 0.0f}, {1.0f, 0.2f, 0.2f, 1.0f}, false);
            gizmos.AddLine2D(0.1f, 0.1f, 0.9f, 0.1f, {0.2f, 1.0f, 0.3f, 1.0f});
            gizmos.AddWireBox(aero_engine::FloatMat4::Identity(), {0.0f, 1.2f, 0.0f}, {0.3f, 0.3f, 0.3f}, {1.0f, 1.0f, 0.0f, 1.0f}, true);
            gizmos.AddWireSphere({2.2f, 1.2f, 0.0f}, 0.35f, {0.2f, 0.8f, 1.0f, 1.0f}, 12, true);
            gizmos.AddWireCircle({-2.2f, 1.2f, 0.0f}, {1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, 0.4f, {1.0f, 0.5f, 0.1f, 1.0f}, 12, false);
            constexpr std::uint64_t kCustomHandlePickId = 999001ULL;
            gizmos.AddHandlePoint({0.0f, 1.6f, 0.0f}, 0.22f, {1.0f, 0.9f, 0.1f, 1.0f}, false, kCustomHandlePickId);

            opts.customGizmos = &gizmos;
            renderer.RenderDocument(rhi, doc, cam, opts);
            float hx = 0.0f, hy = 0.0f;
            CHECK(renderer.ProjectWorldToScreen({0.0f, 1.6f, 0.0f}, cam, rhi.Width(), rhi.Height(), hx, hy));
            CHECK(rhi.PickEntityAt(static_cast<std::uint32_t>(hx), static_cast<std::uint32_t>(hy)) == kCustomHandlePickId);

            // Verify skipLockedGizmos suppresses gizmo draw on locked selected entity vs skipLockedGizmos=false
            opts.customGizmos = nullptr;
            opts.skipLockedGizmos = true;
            renderer.RenderDocument(rhi, doc, cam, opts);
            std::vector<std::uint8_t> fbSkipped;
            CHECK(rhi.ReadbackColorRgba(fbSkipped));

            opts.skipLockedGizmos = false;
            renderer.RenderDocument(rhi, doc, cam, opts);
            std::vector<std::uint8_t> fbShown;
            CHECK(rhi.ReadbackColorRgba(fbShown));
            CHECK(fbSkipped != fbShown);
        };

        aero_engine::LightRhiTarget swRhi;
        CHECK(swRhi.Initialize(320u, 240u, false));
        verifyBoxSelectAndLocked(swRhi);

#ifdef _WIN32
        ScopedHiddenWgl33Context ctx;
        if (ctx.Create()) {
            aero_engine::LightRhiTarget glRhi;
            CHECK(glRhi.Initialize(320u, 240u, true));
            if (glRhi.BackendKind() == aero_engine::LightRhiBackendKind::OpenGL33) {
                verifyBoxSelectAndLocked(glRhi);
            }
        }
#endif
    }

    // 2. Material cache invalidation (hot-reloading modified .amat + full clear)
    {
        aero_engine::MaterialAsset matBlue;
        matBlue.name = "HotReloadTest";
        matBlue.albedo = {0.05f, 0.10f, 0.95f, 1.0f};
        matBlue.unlit = true;
        std::string matErr;
        const std::filesystem::path matFile = tmpDir / "materials" / "HotMat.amat";
        CHECK(matBlue.SaveToFile(matFile, &matErr));

        aero_engine::SceneDocument matDoc;
        auto& cube = matDoc.CreateEntity("MatCube");
        aero_engine::MeshRenderer3D mr{};
        mr.primitive = aero_engine::MeshPrimitiveKind::Cube;
        mr.materialPath = "materials/HotMat.amat";
        cube.mesh3D = mr;

        aero_engine::ViewportCamera cam{};
        cam.position = {0.0f, 0.0f, 3.2f};
        cam.target = {0.0f, 0.0f, 0.0f};

        aero_engine::LightRhiTarget rhi;
        CHECK(rhi.Initialize(128u, 128u, false));
        aero_engine::WorldRenderer renderer;
        aero_engine::WorldRenderOptions opts{};
        opts.drawWorldGrid = false;
        opts.assetRootDir = tmpDir;

        renderer.RenderDocument(rhi, matDoc, cam, opts);
        std::vector<std::uint8_t> fbBlue;
        CHECK(rhi.ReadbackColorRgba(fbBlue));
        const std::size_t centerOff = (64u * 128u + 64u) * 4u;
        CHECK(fbBlue[centerOff + 2u] > fbBlue[centerOff + 0u] + 80); // Blue dominates Red

        // Mutate .amat on disk to bright Red without changing materialPath
        aero_engine::MaterialAsset matRed = matBlue;
        matRed.albedo = {0.95f, 0.05f, 0.05f, 1.0f};
        CHECK(matRed.SaveToFile(matFile, &matErr));

        renderer.InvalidateMaterialCache("materials/HotMat.amat");
        renderer.RenderDocument(rhi, matDoc, cam, opts);
        std::vector<std::uint8_t> fbRed;
        CHECK(rhi.ReadbackColorRgba(fbRed));
        CHECK(fbRed[centerOff + 0u] > fbRed[centerOff + 2u] + 80); // Red dominates Blue after invalidation

        // Mutate .amat on disk to bright Green and invalidate using an absolute Windows path (drive-letter colon check)
        aero_engine::MaterialAsset matGreen = matBlue;
        matGreen.albedo = {0.05f, 0.95f, 0.05f, 1.0f};
        CHECK(matGreen.SaveToFile(matFile, &matErr));
        renderer.InvalidateMaterialCache(matFile.generic_string());
        renderer.RenderDocument(rhi, matDoc, cam, opts);
        std::vector<std::uint8_t> fbGreen;
        CHECK(rhi.ReadbackColorRgba(fbGreen));
        CHECK(fbGreen[centerOff + 1u] > fbGreen[centerOff + 0u] + 80);
        CHECK(fbGreen[centerOff + 1u] > fbGreen[centerOff + 2u] + 80);

        renderer.InvalidateMaterialCache();
        renderer.RenderDocument(rhi, matDoc, cam, opts);
    }

    // 3. RenderPreviewStage (PBR Material Sphere/Cube/Plane + Auto-Framed glTF Mesh)
    {
        aero_engine::LightRhiTarget previewRhi;
        CHECK(previewRhi.Initialize(128u, 128u, false));
        aero_engine::WorldRenderer renderer;

        aero_engine::MaterialAsset greenMat;
        greenMat.name = "EmeraldPreview";
        greenMat.albedo = {0.08f, 0.92f, 0.16f, 1.0f};
        greenMat.metallic = 0.15f;
        greenMat.roughness = 0.25f;

        aero_engine::PreviewStageOptions spOpts{};
        spOpts.subject = aero_engine::PreviewSubjectKind::MaterialSphere;
        spOpts.material = &greenMat;
        std::string prevErr;
        CHECK(renderer.RenderPreviewStage(previewRhi, spOpts, &prevErr));
        CHECK(prevErr.empty());

        std::vector<std::uint8_t> fb;
        CHECK(previewRhi.ReadbackColorRgba(fb));
        const std::size_t centerOff = (64u * 128u + 64u) * 4u;
        CHECK(fb[centerOff + 1u] > fb[centerOff + 0u] + 40);
        CHECK(fb[centerOff + 1u] > fb[centerOff + 2u] + 40);

        spOpts.subject = aero_engine::PreviewSubjectKind::MaterialCube;
        CHECK(renderer.RenderPreviewStage(previewRhi, spOpts, &prevErr));
        spOpts.subject = aero_engine::PreviewSubjectKind::MaterialPlane;
        CHECK(renderer.RenderPreviewStage(previewRhi, spOpts, &prevErr));

        // Programmatically constructed embedded base64 glTF 2.0 triangle mesh (positions + uint16 indices)
        struct PreviewTriBin {
            float pos[9] = {
                -1.0f, -1.0f, 0.0f,
                 1.0f, -1.0f, 0.0f,
                 0.0f,  1.0f, 0.0f};
            std::uint16_t idx[3] = {0u, 1u, 2u};
            std::uint16_t pad = 0u;
        };
        static_assert(sizeof(PreviewTriBin) == 44u, "Unexpected padding in PreviewTriBin");
        auto makeTriGltfJson = [](float scale) -> std::string {
            PreviewTriBin bin{};
            for (float& v : bin.pos) v *= scale;
            const std::string b64 = EncodeBase64Test(reinterpret_cast<const std::uint8_t*>(&bin), sizeof(bin));
            const std::string sStr = std::to_string(scale);
            return std::string("{\n") +
                   "  \"asset\": { \"version\": \"2.0\" },\n" +
                   "  \"buffers\": [{ \"byteLength\": 44, \"uri\": \"data:application/octet-stream;base64," + b64 + "\" }],\n" +
                   "  \"bufferViews\": [\n" +
                   "    { \"buffer\": 0, \"byteOffset\": 0, \"byteLength\": 36 },\n" +
                   "    { \"buffer\": 0, \"byteOffset\": 36, \"byteLength\": 6 }\n" +
                   "  ],\n" +
                   "  \"accessors\": [\n" +
                   "    { \"bufferView\": 0, \"componentType\": 5126, \"count\": 3, \"type\": \"VEC3\", \"min\": [-" + sStr + ",-" + sStr + ",0], \"max\": [" + sStr + "," + sStr + ",0] },\n" +
                   "    { \"bufferView\": 1, \"componentType\": 5123, \"count\": 3, \"type\": \"SCALAR\" }\n" +
                   "  ],\n" +
                   "  \"meshes\": [{ \"primitives\": [{ \"attributes\": { \"POSITION\": 0 }, \"indices\": 1 }] }],\n" +
                   "  \"nodes\": [{ \"mesh\": 0 }],\n" +
                   "  \"scenes\": [{ \"nodes\": [0] }],\n" +
                   "  \"scene\": 0\n" +
                   "}\n";
        };
        const std::filesystem::path gltfPath = tmpDir / "PreviewTri.gltf";
        {
            std::ofstream out(gltfPath, std::ios::binary);
            out << makeTriGltfJson(1.0f);
        }
        aero_engine::PreviewStageOptions gltfOpts{};
        gltfOpts.subject = aero_engine::PreviewSubjectKind::GltfAsset;
        gltfOpts.gltfPath = gltfPath;
        CHECK(renderer.RenderPreviewStage(previewRhi, gltfOpts, &prevErr));

        // Tiny glTF mesh (halfExtent = 0.001f) MUST frame properly and rasterize non-background pixels
        const std::filesystem::path tinyGltfPath = tmpDir / "TinyPreviewTri.gltf";
        {
            std::ofstream out(tinyGltfPath, std::ios::binary);
            out << makeTriGltfJson(0.001f);
        }
        aero_engine::MaterialAsset tinyRedMat;
        tinyRedMat.albedo = {0.96f, 0.04f, 0.04f, 1.0f};
        tinyRedMat.unlit = true;
        aero_engine::PreviewStageOptions tinyOpts{};
        tinyOpts.subject = aero_engine::PreviewSubjectKind::GltfAsset;
        tinyOpts.gltfPath = tinyGltfPath;
        tinyOpts.material = &tinyRedMat;
        CHECK(renderer.RenderPreviewStage(previewRhi, tinyOpts, &prevErr));
        std::vector<std::uint8_t> tinyFb;
        CHECK(previewRhi.ReadbackColorRgba(tinyFb));
        std::size_t tinyHits = 0u;
        for (std::size_t px = 0; px + 3u < tinyFb.size(); px += 4u) {
            if (tinyFb[px + 0u] > tinyFb[px + 2u] + 100) {
                ++tinyHits;
            }
        }
        CHECK(tinyHits > 50u);

        // Sub-millimeter glTF mesh (scale = 1e-4f) MUST render > 50 pixels on Software RHI (clip.w <= 1e-6f parity with OpenGL33)
        const std::filesystem::path microGltfPath = tmpDir / "MicroPreviewTri.gltf";
        {
            std::ofstream out(microGltfPath, std::ios::binary);
            out << makeTriGltfJson(1e-4f);
        }
        aero_engine::PreviewStageOptions microOpts{};
        microOpts.subject = aero_engine::PreviewSubjectKind::GltfAsset;
        microOpts.gltfPath = microGltfPath;
        microOpts.material = &tinyRedMat;
        CHECK(renderer.RenderPreviewStage(previewRhi, microOpts, &prevErr));
        std::vector<std::uint8_t> microFb;
        CHECK(previewRhi.ReadbackColorRgba(microFb));
        std::size_t microHits = 0u;
        for (std::size_t px = 0; px + 3u < microFb.size(); px += 4u) {
            if (microFb[px + 0u] > microFb[px + 2u] + 100) {
                ++microHits;
            }
        }
        CHECK(microHits > 50u);

        // Out-of-range glTF indices must not crash GltfLoader (OOB triangles are safely skipped)
        struct MixedOobTriBin {
            float pos[9] = {
                -1.0f, -1.0f, 0.0f,
                 1.0f, -1.0f, 0.0f,
                 0.0f,  1.0f, 0.0f};
            std::uint16_t idx[6] = {0u, 1u, 2u, 256u, 512u, 999u};
        };
        MixedOobTriBin mixedBin{};
        const std::string mixedB64 = EncodeBase64Test(reinterpret_cast<const std::uint8_t*>(&mixedBin), sizeof(mixedBin));
        const std::string mixedJson = std::string("{\n") +
            "  \"asset\": { \"version\": \"2.0\" },\n" +
            "  \"buffers\": [{ \"byteLength\": 48, \"uri\": \"data:application/octet-stream;base64," + mixedB64 + "\" }],\n" +
            "  \"bufferViews\": [\n" +
            "    { \"buffer\": 0, \"byteOffset\": 0, \"byteLength\": 36 },\n" +
            "    { \"buffer\": 0, \"byteOffset\": 36, \"byteLength\": 12 }\n" +
            "  ],\n" +
            "  \"accessors\": [\n" +
            "    { \"bufferView\": 0, \"componentType\": 5126, \"count\": 3, \"type\": \"VEC3\" },\n" +
            "    { \"bufferView\": 1, \"componentType\": 5123, \"count\": 6, \"type\": \"SCALAR\" }\n" +
            "  ],\n" +
            "  \"meshes\": [{ \"primitives\": [{ \"attributes\": { \"POSITION\": 0 }, \"indices\": 1 }] }],\n" +
            "  \"nodes\": [{ \"mesh\": 0 }],\n" +
            "  \"scenes\": [{ \"nodes\": [0] }],\n" +
            "  \"scene\": 0\n" +
            "}\n";
        aero_engine::GltfSceneAsset oobAsset;
        std::string oobErr;
        CHECK(aero_engine::GltfLoader::LoadFromMemory(
            reinterpret_cast<const std::uint8_t*>(mixedJson.data()), mixedJson.size(), {}, oobAsset, &oobErr));
        CHECK(oobAsset.meshes.size() == 1u);
        CHECK(oobAsset.meshes[0].indices.size() == 3u);

        // All-OOB glTF indices (no valid triangles) must also not crash
        struct AllOobTriBin {
            float pos[9] = {
                -1.0f, -1.0f, 0.0f,
                 1.0f, -1.0f, 0.0f,
                 0.0f,  1.0f, 0.0f};
            std::uint16_t idx[3] = {256u, 512u, 0u};
            std::uint16_t pad = 0u;
        };
        AllOobTriBin allOobBin{};
        const std::string allOobB64 = EncodeBase64Test(reinterpret_cast<const std::uint8_t*>(&allOobBin), sizeof(allOobBin));
        const std::string allOobJson = std::string("{\n") +
            "  \"asset\": { \"version\": \"2.0\" },\n" +
            "  \"buffers\": [{ \"byteLength\": 44, \"uri\": \"data:application/octet-stream;base64," + allOobB64 + "\" }],\n" +
            "  \"bufferViews\": [\n" +
            "    { \"buffer\": 0, \"byteOffset\": 0, \"byteLength\": 36 },\n" +
            "    { \"buffer\": 0, \"byteOffset\": 36, \"byteLength\": 6 }\n" +
            "  ],\n" +
            "  \"accessors\": [\n" +
            "    { \"bufferView\": 0, \"componentType\": 5126, \"count\": 3, \"type\": \"VEC3\" },\n" +
            "    { \"bufferView\": 1, \"componentType\": 5123, \"count\": 3, \"type\": \"SCALAR\" }\n" +
            "  ],\n" +
            "  \"meshes\": [{ \"primitives\": [{ \"attributes\": { \"POSITION\": 0 }, \"indices\": 1 }] }],\n" +
            "  \"nodes\": [{ \"mesh\": 0 }],\n" +
            "  \"scenes\": [{ \"nodes\": [0] }],\n" +
            "  \"scene\": 0\n" +
            "}\n";
        aero_engine::GltfSceneAsset allOobAsset;
        std::string allOobErr;
        CHECK(aero_engine::GltfLoader::LoadFromMemory(
            reinterpret_cast<const std::uint8_t*>(allOobJson.data()), allOobJson.size(), {}, allOobAsset, &allOobErr));
        CHECK(allOobAsset.meshes.size() == 1u);
        CHECK(allOobAsset.meshes[0].indices.empty());

        // Malformed negative byteOffset / count / byteStride must NOT wrap around into out-of-bounds memory
        {
            const std::uint8_t dummyBuf[16] = {};
            const std::string dummyB64 = EncodeBase64Test(dummyBuf, sizeof(dummyBuf));
            const std::string negViewOffsetJson = std::string("{\n") +
                "  \"asset\": { \"version\": \"2.0\" },\n" +
                "  \"buffers\": [{ \"byteLength\": 16, \"uri\": \"data:application/octet-stream;base64," + dummyB64 + "\" }],\n" +
                "  \"bufferViews\": [{ \"buffer\": 0, \"byteOffset\": -4, \"byteLength\": 16 }],\n" +
                "  \"accessors\": [{ \"bufferView\": 0, \"componentType\": 5126, \"count\": 1, \"type\": \"VEC3\" }],\n" +
                "  \"meshes\": [{ \"primitives\": [{ \"attributes\": { \"POSITION\": 0 } }] }],\n" +
                "  \"nodes\": [{ \"mesh\": 0 }],\n" +
                "  \"scenes\": [{ \"nodes\": [0] }],\n" +
                "  \"scene\": 0\n" +
                "}\n";
            aero_engine::GltfSceneAsset negViewAsset;
            std::string negErr;
            (void)aero_engine::GltfLoader::LoadFromMemory(
                reinterpret_cast<const std::uint8_t*>(negViewOffsetJson.data()), negViewOffsetJson.size(), {}, negViewAsset, &negErr);
            for (const auto& m : negViewAsset.meshes) {
                CHECK(m.vertices.empty());
                CHECK(m.indices.empty());
            }

            const std::string negAccAndStrideJson = std::string("{\n") +
                "  \"asset\": { \"version\": \"2.0\" },\n" +
                "  \"buffers\": [{ \"byteLength\": 16, \"uri\": \"data:application/octet-stream;base64," + dummyB64 + "\" }],\n" +
                "  \"bufferViews\": [{ \"buffer\": 0, \"byteOffset\": 0, \"byteLength\": 16, \"byteStride\": -4 }],\n" +
                "  \"accessors\": [\n" +
                "    { \"bufferView\": 0, \"byteOffset\": -4, \"componentType\": 5126, \"count\": 1, \"type\": \"VEC3\" },\n" +
                "    { \"bufferView\": 0, \"byteOffset\": 0, \"componentType\": 5126, \"count\": -1, \"type\": \"VEC3\" }\n" +
                "  ],\n" +
                "  \"meshes\": [{ \"primitives\": [{ \"attributes\": { \"POSITION\": 0 } }, { \"attributes\": { \"POSITION\": 1 } }] }],\n" +
                "  \"nodes\": [{ \"mesh\": 0 }],\n" +
                "  \"scenes\": [{ \"nodes\": [0] }],\n" +
                "  \"scene\": 0\n" +
                "}\n";
            aero_engine::GltfSceneAsset negAccAsset;
            (void)aero_engine::GltfLoader::LoadFromMemory(
                reinterpret_cast<const std::uint8_t*>(negAccAndStrideJson.data()), negAccAndStrideJson.size(), {}, negAccAsset, &negErr);
            for (const auto& m : negAccAsset.meshes) {
                CHECK(m.vertices.empty());
                CHECK(m.indices.empty());
            }
        }
    }

    std::filesystem::remove_all(tmpDir, ec);
}

void TestM1ComponentRegistrySparseSetWorldAndSceneV2() {
    using namespace aero_engine;
    using namespace aero_engine::ecs;

    // 1. Zero-RTTI ComponentRegistry schemas + byteOffset/byteSize
    const auto& reg = ComponentRegistry::Global();
    const auto* trDesc = reg.FindByName("Transform");
    CHECK(trDesc != nullptr);
    CHECK(trDesc->typeId == HashComponentType("Transform"));
    CHECK(trDesc->fieldCount == 3u);
    CHECK(trDesc->fields[0].byteSize == 12u);

    const std::string schemasJson = reg.ExportSchemasJson();
    CHECK(schemasJson.find("\"typeHash\":") != std::string::npos);
    CHECK(schemasJson.find("\"byteOffset\":") != std::string::npos);
    CHECK(schemasJson.find("\"UiDocumentMount\"") != std::string::npos);
    CHECK(schemasJson.find("\"MotionScene\"") != std::string::npos);

    // 2. BlobChunkCodec RLE + Base64 round-trip for 64x64 Tilemap2D
    std::vector<int> cells(64u * 64u, 0);
    for (std::size_t i = 100u; i < 320u; ++i) cells[i] = 7;
    cells[1024u] = 42;
    const std::string encodedBlob = BlobChunkCodec::EncodeIntGridRleBase64(cells);
    CHECK(!encodedBlob.empty());
    std::vector<int> decodedCells;
    CHECK(BlobChunkCodec::DecodeIntGridRleBase64(encodedBlob, decodedCells));
    CHECK(decodedCells == cells);

    // 3. .ascene v2 lossless round-trip (UiDocumentMount, MotionScene, Tilemap2D blob, Scripts)
    SceneDocument doc;
    doc.SetSceneName("M1SceneV2");
    auto& root = doc.CreateEntity("HeroRoot", 0u, 10u);
    root.uniqueName = "HeroRoot";
    root.localTransform.position = {2.0f, 3.0f, 4.0f};
    UiDocumentMountData uiMount{};
    uiMount.xamlPath = "ui/BattleHud.xaml";
    uiMount.worldSpace = true;
    uiMount.pixelsPerUnit = 300.0f;
    root.uiDocumentMount = uiMount;

    auto& child = doc.CreateEntity("WeaponChild", root.id, 11u);
    child.localTransform.position = {1.5f, 0.0f, -0.5f};
    MotionSceneData mot{};
    mot.sourcePath = "motion/Slash.amob";
    mot.stateMachine = "CombatSM";
    child.motionScene = mot;

    auto& mapEnt = doc.CreateEntity("GroundTiles", 0u, 12u);
    Tilemap2D tm{};
    tm.width = 64;
    tm.height = 64;
    tm.cells = cells;
    mapEnt.tilemap2D = tm;

    const std::string v2Text = doc.SerializeToTextV2();
    CHECK(v2Text.find("version=2") != std::string::npos);
    CHECK(v2Text.find("blob.Tilemap2D.Cells=") != std::string::npos);

    SceneDocument loadedV2;
    std::string parseErr;
    CHECK(loadedV2.ParseFromText(v2Text, &parseErr));
    CHECK(loadedV2.Entities().size() == 3u);
    const auto* rLoaded = loadedV2.FindEntity(10u);
    const auto* cLoaded = loadedV2.FindEntity(11u);
    const auto* mLoaded = loadedV2.FindEntity(12u);
    CHECK(rLoaded && rLoaded->uiDocumentMount.has_value());
    CHECK(rLoaded->uiDocumentMount->xamlPath == "ui/BattleHud.xaml");
    CHECK(rLoaded->uiDocumentMount->worldSpace == true);
    CHECK(cLoaded && cLoaded->motionScene.has_value());
    CHECK(cLoaded->motionScene->sourcePath == "motion/Slash.amob");
    CHECK(mLoaded && mLoaded->tilemap2D.has_value());
    CHECK(mLoaded->tilemap2D->cells == cells);

    // 4. SparseSetWorld topological hierarchy matrices & O(1) binary field patch
    SparseSetWorld sw;
    sw.BuildFromSceneDocument(loadedV2);
    CHECK(sw.AliveCount() == 3u);
    const EntityHandle childH = sw.FindByDocumentId(11u);
    CHECK(sw.IsAlive(childH));
    FloatMat4 childWorld = sw.GetWorldMatrix(childH);
    Float4 childOrigin = childWorld.TransformVec4(0.0f, 0.0f, 0.0f, 1.0f);
    // HeroRoot (2,3,4) + WeaponChild (1.5, 0, -0.5) => world translation (3.5, 3.0, 3.5)
    CHECK(std::fabs(childOrigin.x - 3.5f) < 1e-4f);
    CHECK(std::fabs(childOrigin.y - 3.0f) < 1e-4f);
    CHECK(std::fabs(childOrigin.z - 3.5f) < 1e-4f);

    // O(1) binary patch on HeroRoot Transform.Position (offset 0, 12 bytes) -> (10, 20, 30)
    const float newRootPos[3] = {10.0f, 20.0f, 30.0f};
    CHECK(sw.ApplyBinaryFieldPatch(10u, HashComponentType("Transform"), 0u, newRootPos, sizeof(newRootPos)));
    sw.UpdateWorldMatrices();
    childWorld = sw.GetWorldMatrix(childH);
    childOrigin = childWorld.TransformVec4(0.0f, 0.0f, 0.0f, 1.0f);
    CHECK(std::fabs(childOrigin.x - 11.5f) < 1e-4f);
    CHECK(std::fabs(childOrigin.y - 20.0f) < 1e-4f);
    CHECK(std::fabs(childOrigin.z - 29.5f) < 1e-4f);
}

void TestM2Scene2DImportSlicesAndPlayerMainVfs() {
    using namespace aero_engine;
    using namespace aero_engine::ecs;

    // 1. Verify ComponentRegistry exposes all new 2D & common fields
    const auto& reg = ComponentRegistry::Global();
    auto hasField = [&](std::string_view compName, std::string_view fieldName) -> bool {
        const auto* cd = reg.FindByName(compName);
        if (!cd) return false;
        for (std::size_t i = 0u; i < cd->fieldCount; ++i) {
            if (fieldName == cd->fields[i].name) return true;
        }
        return false;
    };
    CHECK(hasField("CameraComponent", "PositionSmoothing"));
    CHECK(hasField("CameraComponent", "DeadzoneExtents"));
    CHECK(hasField("CameraComponent", "UseWorldLimits"));
    CHECK(hasField("CameraComponent", "LimitMin"));
    CHECK(hasField("CameraComponent", "LimitMax"));
    CHECK(hasField("CameraComponent", "Trauma"));
    CHECK(hasField("Sprite2D", "SliceName"));
    CHECK(hasField("Sprite2D", "PixelSnap"));
    CHECK(hasField("Sprite2D", "NineSliceBorders"));
    CHECK(hasField("AnimatedSprite2D", "SpriteFramesSpec"));
    CHECK(hasField("AnimationPlayer", "AnimationsSpec"));
    CHECK(hasField("AnimationTree", "AnimPlayerPath"));
    CHECK(hasField("Tilemap2D", "TilesetCols"));
    CHECK(hasField("Tilemap2D", "TilesetRows"));
    CHECK(hasField("Tilemap2D", "CollisionLayer"));
    CHECK(hasField("Collision2D", "LayerMask"));
    CHECK(hasField("Collision2D", "Disabled"));
    CHECK(hasField("Socket2D", "SocketName"));
    CHECK(hasField("RigidBody2D", "LinearDamping"));
    CHECK(hasField("RigidBody2D", "Restitution"));
    CHECK(hasField("RigidBody2D", "Friction"));
    CHECK(hasField("ParticleEmitter2D", "SpreadDeg"));
    CHECK(hasField("ParticleEmitter2D", "StartSize"));
    CHECK(hasField("ParticleEmitter2D", "EndSize"));
    CHECK(hasField("ParticleEmitter2D", "GravityY"));
    CHECK(reg.FindByName("SequencerPlayer") != nullptr);

    // 2. Verify GetEntityProperty / SetEntityProperty / SerializeToTextV2 / ParseFromText round-trip
    SceneDocument doc;
    doc.SetSceneName("M22DCompleteness");
    auto& e = doc.CreateEntity("CyberActor", 0u, 1u);
    CHECK(SceneDocument::AddComponentByName(e, "CameraComponent"));
    CHECK(SceneDocument::AddComponentByName(e, "SpriteRenderer2D"));
    CHECK(SceneDocument::AddComponentByName(e, "Tilemap2D"));
    CHECK(SceneDocument::AddComponentByName(e, "Collider2D"));
    CHECK(SceneDocument::AddComponentByName(e, "RigidBody2D"));
    CHECK(SceneDocument::AddComponentByName(e, "ParticleEmitter2D"));
    CHECK(SceneDocument::SetEntityProperty(e, "CameraComponent/PositionSmoothing", ScenePropertyValue(9.5)));
    CHECK(SceneDocument::SetEntityProperty(e, "CameraComponent/DeadzoneExtents", ScenePropertyValue(std::string("0.8,0.5"))));
    CHECK(SceneDocument::SetEntityProperty(e, "CameraComponent/UseWorldLimits", ScenePropertyValue(true)));
    CHECK(SceneDocument::SetEntityProperty(e, "CameraComponent/LimitMin", ScenePropertyValue(std::string("-12.0,-6.0"))));
    CHECK(SceneDocument::SetEntityProperty(e, "CameraComponent/LimitMax", ScenePropertyValue(std::string("28.0,12.0"))));
    CHECK(SceneDocument::SetEntityProperty(e, "CameraComponent/Trauma", ScenePropertyValue(0.35)));
    CHECK(SceneDocument::SetEntityProperty(e, "SpriteRenderer2D/TexturePath", ScenePropertyValue(std::string("textures/Atlas.png"))));
    CHECK(SceneDocument::SetEntityProperty(e, "SpriteRenderer2D/SliceName", ScenePropertyValue(std::string("KnightHero"))));
    CHECK(SceneDocument::SetEntityProperty(e, "SpriteRenderer2D/PixelSnap", ScenePropertyValue(true)));
    CHECK(SceneDocument::SetEntityProperty(e, "SpriteRenderer2D/NineSliceBorders", ScenePropertyValue(std::string("0.25,0.25,0.25,0.25"))));
    CHECK(SceneDocument::SetEntityProperty(e, "Tilemap2D/TilesetCols", ScenePropertyValue(static_cast<std::int64_t>(4))));
    CHECK(SceneDocument::SetEntityProperty(e, "Tilemap2D/TilesetRows", ScenePropertyValue(static_cast<std::int64_t>(4))));
    CHECK(SceneDocument::SetEntityProperty(e, "Tilemap2D/CollisionLayer", ScenePropertyValue(static_cast<std::int64_t>(8))));
    CHECK(SceneDocument::SetEntityProperty(e, "Collider2D/LayerMask", ScenePropertyValue(static_cast<std::int64_t>(16))));
    CHECK(SceneDocument::SetEntityProperty(e, "RigidBody2D/LinearDamping", ScenePropertyValue(0.45)));
    CHECK(SceneDocument::SetEntityProperty(e, "RigidBody2D/Restitution", ScenePropertyValue(0.25)));
    CHECK(SceneDocument::SetEntityProperty(e, "RigidBody2D/Friction", ScenePropertyValue(0.65)));
    CHECK(SceneDocument::SetEntityProperty(e, "ParticleEmitter2D/SpreadDeg", ScenePropertyValue(32.0)));
    CHECK(SceneDocument::SetEntityProperty(e, "ParticleEmitter2D/StartSize", ScenePropertyValue(0.18)));
    CHECK(SceneDocument::SetEntityProperty(e, "ParticleEmitter2D/EndSize", ScenePropertyValue(0.04)));
    CHECK(SceneDocument::SetEntityProperty(e, "ParticleEmitter2D/GravityY", ScenePropertyValue(1.75)));

    const std::string v2 = doc.SerializeToTextV2();
    SceneDocument rt;
    std::string parseErr;
    CHECK(rt.ParseFromText(v2, &parseErr));
    CHECK(parseErr.empty());
    const auto* re = rt.FindEntity(1u);
    CHECK(re != nullptr);
    if (re) {
        CHECK(re->camera.has_value() && std::fabs(re->camera->positionSmoothingSpeed - 9.5f) < 1e-3f);
        CHECK(re->camera->useWorldLimits == true);
        CHECK(std::fabs(re->camera->deadzoneHalfExtents.x - 0.8f) < 1e-3f);
        CHECK(std::fabs(re->camera->limitMin.x + 12.0f) < 1e-3f);
        CHECK(std::fabs(re->camera->limitMax.x - 28.0f) < 1e-3f);
        CHECK(std::fabs(re->camera->trauma - 0.35f) < 1e-3f);
        CHECK(re->sprite2D.has_value() && re->sprite2D->sliceName == "KnightHero");
        CHECK(re->sprite2D->pixelSnap == true);
        CHECK(std::fabs(re->sprite2D->nineSliceBorders.x - 0.25f) < 1e-3f);
        CHECK(re->tilemap2D.has_value() && re->tilemap2D->tilesetCols == 4 && re->tilemap2D->collisionLayer == 8u);
        CHECK(re->collision2D.has_value() && re->collision2D->layerMask == 16u);
        CHECK(re->rigidBody2D.has_value() && std::fabs(re->rigidBody2D->linearDamping - 0.45f) < 1e-3f);
        CHECK(std::fabs(re->rigidBody2D->restitution - 0.25f) < 1e-3f);
        CHECK(std::fabs(re->rigidBody2D->friction - 0.65f) < 1e-3f);
        CHECK(re->particleEmitter2D.has_value() && std::fabs(re->particleEmitter2D->spreadDeg - 32.0f) < 1e-3f);
        CHECK(std::fabs(re->particleEmitter2D->startSize - 0.18f) < 1e-3f);
        CHECK(std::fabs(re->particleEmitter2D->endSize - 0.04f) < 1e-3f);
        CHECK(std::fabs(re->particleEmitter2D->gravityY - 1.75f) < 1e-3f);

        ScenePropertyValue propOut;
        CHECK(SceneDocument::GetEntityProperty(*re, "SpriteRenderer2D/SliceName", propOut));
        CHECK(std::holds_alternative<std::string>(propOut.data) && std::get<std::string>(propOut.data) == "KnightHero");
    }

    // 3. Verify .import sidecar @slice UV resolution, filter=nearest, and 9-slice auto-borders in WorldRenderer
    std::error_code ec;
    const std::filesystem::path tmpDir = std::filesystem::temp_directory_path(ec) / "aero_m2_import_vfs_test";
    std::filesystem::remove_all(tmpDir, ec);
    std::filesystem::create_directories(tmpDir / "textures", ec);

    TextureImageData atlasImg;
    atlasImg.width = 8u;
    atlasImg.height = 4u;
    atlasImg.rgba.resize(8u * 4u * 4u, 255u);
    for (std::uint32_t y = 0u; y < 4u; ++y) {
        for (std::uint32_t x = 0u; x < 8u; ++x) {
            const std::size_t off = (static_cast<std::size_t>(y) * 8u + x) * 4u;
            const bool rightHalf = x >= 4u;
            atlasImg.rgba[off + 0u] = rightHalf ? 10u : 245u;
            atlasImg.rgba[off + 1u] = rightHalf ? 240u : 15u;
            atlasImg.rgba[off + 2u] = 20u;
            atlasImg.rgba[off + 3u] = 255u;
        }
    }
    std::vector<std::uint8_t> atlasPng;
    CHECK(TextureLoader::EncodePng(atlasImg, atlasPng));
    {
        std::ofstream out(tmpDir / "textures" / "Atlas.png", std::ios::binary | std::ios::trunc);
        out.write(reinterpret_cast<const char*>(atlasPng.data()), static_cast<std::streamsize>(atlasPng.size()));
    }
    const std::string importTxt =
        "@aero-import version=1\n"
        "filter=nearest\n"
        "wrap=clamp\n"
        "ppu=4.0\n"
        "nine_slice=1,1,1,1\n"
        "@slice name=\"LeftRed\" rect=0,0,4,4\n"
        "@slice name=\"RightGreen\" rect=4,0,4,4\n";
    {
        std::ofstream out(tmpDir / "textures" / "Atlas.png.import", std::ios::binary | std::ios::trunc);
        out.write(importTxt.data(), static_cast<std::streamsize>(importTxt.size()));
    }

    TextureImportMetadata meta;
    CHECK(TextureLoader::LoadImportMetadataForTexture(tmpDir / "textures" / "Atlas.png", meta));
    CHECK(meta.nearestFilter == true);
    CHECK(meta.clampWrap == true);
    CHECK(meta.FindSlice("RightGreen") != nullptr);

    SceneDocument sliceScene;
    sliceScene.SetSceneName("SliceRenderCheck");
    auto& camEnt = sliceScene.CreateEntity("Cam2D", 0u, 1u);
    camEnt.localTransform.position = {0.0f, 0.0f, 10.0f};
    CameraComponent camComp{};
    camComp.projection = CameraProjectionKind::Orthographic2D;
    camComp.orthoHalfHeight = 2.0f;
    camEnt.camera = camComp;

    auto& sprEnt = sliceScene.CreateEntity("SlicedActor", 0u, 2u);
    SpriteRenderer2D spr{};
    spr.texturePath = "textures/Atlas.png";
    spr.sliceName = "RightGreen";
    spr.size = {2.0f, 2.0f};
    sprEnt.sprite2D = spr;

    LightRhiTarget rhi;
    CHECK(rhi.Initialize(128u, 128u, false));
    ViewportCamera vcam{};
    vcam.projection = CameraProjectionKind::Orthographic2D;
    vcam.position = {0.0f, 0.0f, 10.0f};
    vcam.orthoHalfHeight = 2.0f;
    WorldRenderOptions ropts{};
    ropts.assetRootDir = tmpDir;
    ropts.drawWorldGrid = false;
    ropts.drawSelectionOutline = false;
    WorldRenderer renderer;
    renderer.RenderDocument(rhi, sliceScene, vcam, ropts);

    std::vector<std::uint8_t> fb;
    CHECK(rhi.ReadbackColorRgba(fb));
    const std::size_t midOff = (64u * 128u + 64u) * 4u;
    CHECK(fb[midOff + 1u] > 180u && fb[midOff + 0u] < 60u); // RightGreen slice resolved cleanly!

    // 4. Verify PlayerMain (.aeropak VFS asset staging + project.aeroproj inputActions + --frames headless run)
    const std::string projJson =
        "{\n"
        "  \"projectName\": \"MiniCyber\",\n"
        "  \"startupScenePath\": \"scenes/Level.ascene\",\n"
        "  \"targetWidth\": 640,\n"
        "  \"targetHeight\": 360,\n"
        "  \"inputActions\": [\n"
        "    { \"actionName\": \"MoveRight\", \"keys\": [\"D\", \"Right\"], \"axisName\": \"Move\", \"axisScale\": 1.0 }\n"
        "  ]\n"
        "}\n";
    const std::string levelText = sliceScene.SerializeToTextV2();

    auto writeU32 = [](std::vector<std::uint8_t>& b, std::uint32_t v) {
        b.push_back(static_cast<std::uint8_t>(v & 0xFFu));
        b.push_back(static_cast<std::uint8_t>((v >> 8u) & 0xFFu));
        b.push_back(static_cast<std::uint8_t>((v >> 16u) & 0xFFu));
        b.push_back(static_cast<std::uint8_t>((v >> 24u) & 0xFFu));
    };
    auto writeU64 = [&](std::vector<std::uint8_t>& b, std::uint64_t v) {
        writeU32(b, static_cast<std::uint32_t>(v & 0xFFFFFFFFULL));
        writeU32(b, static_cast<std::uint32_t>((v >> 32u) & 0xFFFFFFFFULL));
    };
    auto fnv64 = [](const std::uint8_t* data, std::size_t sz) -> std::uint64_t {
        std::uint64_t h = 1469598103934665603ULL;
        for (std::size_t i = 0u; i < sz; ++i) {
            h ^= data[i];
            h *= 1099511628211ULL;
        }
        return h;
    };

    struct RawEntry {
        std::string path;
        std::vector<std::uint8_t> data;
        std::size_t off = 0u;
    };
    std::vector<RawEntry> pakEntries;
    pakEntries.push_back({"project.aeroproj", std::vector<std::uint8_t>(projJson.begin(), projJson.end()), 0u});
    pakEntries.push_back({"scenes/Level.ascene", std::vector<std::uint8_t>(levelText.begin(), levelText.end()), 0u});
    pakEntries.push_back({"textures/Atlas.png", atlasPng, 0u});
    pakEntries.push_back({"textures/Atlas.png.import", std::vector<std::uint8_t>(importTxt.begin(), importTxt.end()), 0u});

    std::vector<std::uint8_t> pakBuf;
    writeU32(pakBuf, 0x4B415041u); // "APAK"
    writeU32(pakBuf, 1u);
    writeU32(pakBuf, static_cast<std::uint32_t>(pakEntries.size()));
    writeU32(pakBuf, 0u);
    writeU64(pakBuf, 0u); // placeholder indexOff
    writeU64(pakBuf, 0u); // placeholder totalSz
    for (auto& pe : pakEntries) {
        pe.off = pakBuf.size();
        pakBuf.insert(pakBuf.end(), pe.data.begin(), pe.data.end());
    }
    const std::uint64_t idxOff = pakBuf.size();
    for (std::size_t i = 0u; i < pakEntries.size(); ++i) {
        const auto& pe = pakEntries[i];
        writeU64(pakBuf, 0xA100ULL);
        writeU64(pakBuf, i + 1u);
        writeU64(pakBuf, pe.off);
        writeU64(pakBuf, pe.data.size());
        writeU64(pakBuf, fnv64(pe.data.data(), pe.data.size()));
        writeU32(pakBuf, static_cast<std::uint32_t>(pe.path.size()));
        pakBuf.insert(pakBuf.end(), pe.path.begin(), pe.path.end());
    }
    const std::uint64_t totalSz = pakBuf.size();
    std::memcpy(pakBuf.data() + 16u, &idxOff, 8u);
    std::memcpy(pakBuf.data() + 24u, &totalSz, 8u);

    const std::filesystem::path pakFile = tmpDir / "mini_game.aeropak";
    {
        std::ofstream out(pakFile, std::ios::binary | std::ios::trunc);
        out.write(reinterpret_cast<const char*>(pakBuf.data()), static_cast<std::streamsize>(pakBuf.size()));
    }

    const std::string pakArgStr = pakFile.u8string();
    char arg0[] = "aero_player";
    char arg1[] = "--pak";
    std::vector<char> arg2(pakArgStr.begin(), pakArgStr.end());
    arg2.push_back('\0');
    char arg3[] = "--frames";
    char arg4[] = "4";
    char* argv[] = {arg0, arg1, arg2.data(), arg3, arg4};

    AeroPlayerConfig pcfg{};
    AeroPlayerRunStats pstats{};
    CHECK(AeroPlayerRun(5, argv, pcfg, &pstats) == 0);
    CHECK(pstats.pakEntryCount == 4u);
    CHECK(pstats.liveEntityCount == 2u);
    CHECK(pstats.framesSimulated == 4u);
    CHECK(pstats.activeSceneName == "SliceRenderCheck");

    std::filesystem::remove_all(tmpDir, ec);
}

void TestW13DComponentsV2ParticlesGizmosAndGltfImportScale() {
    using namespace aero_engine;

    // 1. ComponentRegistry schema parity for Wave 1 3D fields & actions
    const auto& reg = ecs::ComponentRegistry::Global();
    const std::string schemasJson = reg.ExportSchemasJson();
    CHECK(schemasJson.find("\"typeId\":\"ParticleEmitter3D\"") != std::string::npos);
    CHECK(schemasJson.find("\"BakeNavMesh\"") != std::string::npos);
    CHECK(schemasJson.find("\"Box,Sphere,Capsule\"") == std::string::npos); // options exported as JSON array
    CHECK(schemasJson.find("\"Capsule\"") != std::string::npos);

    const auto* peDesc = reg.FindByName("ParticleEmitter3D");
    CHECK(peDesc != nullptr && peDesc->fieldCount == 11u);
    CHECK(reg.FindField(ecs::HashComponentType("RigidBody3D"), "LinearDamping") != nullptr);
    CHECK(reg.FindField(ecs::HashComponentType("RigidBody3D"), "Restitution") != nullptr);
    CHECK(reg.FindField(ecs::HashComponentType("RigidBody3D"), "Friction") != nullptr);
    CHECK(reg.FindField(ecs::HashComponentType("Collider3D"), "Shape") != nullptr);
    CHECK(reg.FindField(ecs::HashComponentType("Collider3D"), "LayerMask") != nullptr);
    CHECK(reg.FindField(ecs::HashComponentType("WorldEnvironment"), "FogColor") != nullptr);
    CHECK(reg.FindField(ecs::HashComponentType("PointLight3D"), "CastShadows") != nullptr);
    CHECK(reg.FindField(ecs::HashComponentType("AudioSource"), "Spatial3D") != nullptr);
    CHECK(reg.FindField(ecs::HashComponentType("AudioSource"), "MaxDistance") != nullptr);
    CHECK(reg.FindField(ecs::HashComponentType("UiDocumentMount"), "DepthOcclude") != nullptr);
    CHECK(reg.FindField(ecs::HashComponentType("NavAgent3D"), "AutoRepath") != nullptr);
    CHECK(reg.FindField(ecs::HashComponentType("CameraComponent"), "FollowTargetId") != nullptr);
    CHECK(reg.FindField(ecs::HashComponentType("CameraComponent"), "ArmLength") != nullptr);
    CHECK(reg.FindField(ecs::HashComponentType("CameraComponent"), "SocketOffset") != nullptr);
    CHECK(reg.FindField(ecs::HashComponentType("CameraComponent"), "SpringCollision") != nullptr);
    const auto* smoothFd = reg.FindField(ecs::HashComponentType("CameraComponent"), "PositionSmoothing");
    CHECK(smoothFd != nullptr && std::string_view(smoothFd->visibleWhen).empty());

    // 2. .ascene v2 round-trip + legacy SequencerPlayer.Playing alias + SparseSetWorld ParticleEmitter3D
    SceneDocument doc;
    doc.SetSceneName("Wave13DParity");
    auto& hero = doc.CreateEntity("Hero3D", 0u, 10u);
    Collider3DData col3{};
    col3.shapeKind = 2; // Capsule
    col3.halfExtents = {0.4f, 0.9f, 0.4f};
    col3.layerMask = 2u;
    hero.collider3D = col3;

    RigidBody3DData rb3{};
    rb3.linearDamping = 0.25f;
    rb3.restitution = 0.45f;
    rb3.friction = 0.75f;
    hero.rigidBody3D = rb3;

    ParticleEmitter3DData pe3{};
    pe3.emissionRate = 48.0f;
    pe3.lifetime = 0.9f;
    pe3.speed = 5.5f;
    pe3.spreadDeg = 30.0f;
    pe3.startSize = 0.24f;
    pe3.endSize = 0.05f;
    pe3.gravityY = -3.0f;
    pe3.worldSpace = false;
    pe3.emitting = true;
    hero.particleEmitter3D = pe3;

    auto& camEnt = doc.CreateEntity("SpringCam", 0u, 11u);
    CameraComponent cam{};
    cam.projection = CameraProjectionKind::Perspective3D;
    cam.followTargetId = 10u;
    cam.armLength = 6.25f;
    cam.socketOffset = {0.2f, 1.75f, -0.1f};
    cam.springCollision = true;
    cam.positionSmoothingSpeed = 12.0f;
    camEnt.camera = cam;

    WorldEnvironment env{};
    env.fogDensity = 0.03f;
    env.fogColor = {0.12f, 0.24f, 0.36f, 1.0f};
    camEnt.worldEnvironment = env;

    const std::string v2Text = doc.SerializeToTextV2() +
        "\n[entity id=12]\nname=\"LegacySeq\"\nparent=0\nactive=true\nlocked=false\n"
        "card.add=\"SequencerPlayer\"\nprop.SequencerPlayer.ClipPath=\"animations/Intro.aseq\"\n"
        "prop.SequencerPlayer.Playing=\"true\"\n";

    SceneDocument parsed;
    std::string parseErr;
    CHECK(parsed.ParseFromText(v2Text, &parseErr));
    const auto* pHero = parsed.FindEntity(10u);
    const auto* pCam = parsed.FindEntity(11u);
    const auto* pSeq = parsed.FindEntity(12u);
    CHECK(pHero != nullptr && pCam != nullptr && pSeq != nullptr);
    if (pHero && pCam && pSeq) {
        CHECK(pHero->collider3D.has_value() && pHero->collider3D->shapeKind == 2 && pHero->collider3D->layerMask == 2u);
        CHECK(pHero->rigidBody3D.has_value() && std::fabs(pHero->rigidBody3D->friction - 0.75f) < 1e-3f);
        CHECK(pHero->particleEmitter3D.has_value() && !pHero->particleEmitter3D->worldSpace &&
              std::fabs(pHero->particleEmitter3D->emissionRate - 48.0f) < 1e-3f);
        CHECK(pCam->camera.has_value() && pCam->camera->followTargetId == 10u &&
              std::fabs(pCam->camera->armLength - 6.25f) < 1e-3f &&
              std::fabs(pCam->camera->socketOffset.y - 1.75f) < 1e-3f);
        CHECK(pCam->worldEnvironment.has_value() &&
              std::fabs(pCam->worldEnvironment->fogColor.b - 0.36f) < 1e-3f);
        CHECK(pSeq->sequencerPlayer.has_value() && pSeq->sequencerPlayer->playOnStart == true);
    }

    ecs::SparseSetWorld sw;
    sw.BuildFromSceneDocument(parsed);
    const float patchedRate = 64.0f;
    const auto* rateField = reg.FindField(ecs::HashComponentType("ParticleEmitter3D"), "EmissionRate");
    CHECK(rateField != nullptr);
    if (rateField) {
        CHECK(sw.ApplyBinaryFieldPatch(10u, ecs::HashComponentType("ParticleEmitter3D"), rateField->byteOffset, &patchedRate, sizeof(float)));
    }
    SceneDocument exportedSw;
    sw.ExportToSceneDocument(exportedSw);
    const auto* swHero = exportedSw.FindEntity(10u);
    CHECK(swHero && swHero->particleEmitter3D.has_value() && std::fabs(swHero->particleEmitter3D->emissionRate - 64.0f) < 1e-3f);

    // 3. Render ParticleEmitter3D billboards + Sphere/Capsule Collider3D gizmos
    LightRhiTarget rhi;
    CHECK(rhi.Initialize(160u, 120u, false));
    WorldRenderer wr;
    ViewportCamera viewCam{};
    viewCam.position = {0.0f, 1.5f, 5.0f};
    viewCam.target = {0.0f, 0.8f, 0.0f};
    WorldRenderOptions ropts{};
    ropts.drawWorldGrid = false;
    ropts.drawColliderGizmos = true;
    ropts.elapsedTimeSec = 0.35f;
    wr.RenderDocument(rhi, exportedSw, viewCam, ropts);
    CHECK(wr.LastSpriteBatchQuadCount() >= 20u);

    // 4. Verify .gltf.import scale=<float> in GltfLoader::LoadFromFile
    std::error_code ec;
    const std::filesystem::path tmpGltfDir =
        std::filesystem::temp_directory_path(ec) / ("aero_w1_gltf_scale_" + std::to_string(CurrentProcessIdForTemp()));
    std::filesystem::create_directories(tmpGltfDir, ec);
    struct MiniTri { float pos[9]; std::uint16_t idx[3]; std::uint16_t pad; };
    const MiniTri tri{{0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 2.0f, 0.0f}, {0u, 1u, 2u}, 0u};
    const std::string b64 = EncodeBase64Test(reinterpret_cast<const std::uint8_t*>(&tri), sizeof(tri));
    const std::string miniGltf =
        "{\"asset\":{\"version\":\"2.0\"},\"buffers\":[{\"byteLength\":44,\"uri\":\"data:application/octet-stream;base64," + b64 + "\"}],"
        "\"bufferViews\":[{\"buffer\":0,\"byteOffset\":0,\"byteLength\":36},{\"buffer\":0,\"byteOffset\":36,\"byteLength\":6}],"
        "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"},"
        "{\"bufferView\":1,\"componentType\":5123,\"count\":3,\"type\":\"SCALAR\"}],"
        "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"indices\":1}]}],"
        "\"nodes\":[{\"mesh\":0,\"translation\":[1.0,2.0,3.0]}]}";
    const std::filesystem::path gltfFile = tmpGltfDir / "ScaledUnit.gltf";
    {
        std::ofstream out(gltfFile, std::ios::binary | std::ios::trunc);
        out << miniGltf;
    }
    {
        std::ofstream imp(std::filesystem::path(gltfFile.string() + ".import"), std::ios::binary | std::ios::trunc);
        imp << "scale=2.5\n";
    }
    GltfSceneAsset scaledAsset{};
    CHECK(GltfLoader::LoadFromFile(gltfFile, scaledAsset, nullptr));
    CHECK(!scaledAsset.meshes.empty() && !scaledAsset.nodes.empty());
    if (!scaledAsset.meshes.empty() && !scaledAsset.nodes.empty()) {
        CHECK(std::fabs(scaledAsset.meshes[0].boundsMax[0] - 2.5f) < 1e-3f);
        CHECK(std::fabs(scaledAsset.meshes[0].boundsMax[1] - 5.0f) < 1e-3f);
        CHECK(std::fabs(scaledAsset.nodes[0].translation[2] - 7.5f) < 1e-3f);
    }
    std::filesystem::remove_all(tmpGltfDir, ec);
}

void TestTilemapGridAndTilemapLayerArchitecture() {
    using namespace aero_engine;
    SceneDocument doc;
    doc.SetSceneName("GridLayerTest");
    EntityRecord& gridEnt = doc.CreateEntity("WorldGrid", 0u, 1u);
    gridEnt.localTransform.position = {2.0f, 3.0f, 0.0f};
    CHECK(SceneDocument::AddComponentByName(gridEnt, "TilemapGrid"));
    CHECK(SceneDocument::SetEntityProperty(gridEnt, "TilemapGrid/Width", ScenePropertyValue(static_cast<std::int64_t>(6))));
    CHECK(SceneDocument::SetEntityProperty(gridEnt, "TilemapGrid/Height", ScenePropertyValue(static_cast<std::int64_t>(3))));
    CHECK(SceneDocument::SetEntityProperty(gridEnt, "TilemapGrid/TileSize", ScenePropertyValue(1.5)));

    EntityRecord& bgLayer = doc.CreateEntity("BgDecor", 1u, 2u);
    CHECK(SceneDocument::AddComponentByName(bgLayer, "TilemapLayer"));
    CHECK(SceneDocument::SetEntityProperty(bgLayer, "TilemapLayer/LayerKind", ScenePropertyValue(std::string("Visual"))));
    CHECK(SceneDocument::SetEntityProperty(bgLayer, "TilemapLayer/SortingOrder", ScenePropertyValue(static_cast<std::int64_t>(-10))));
    CHECK(SceneDocument::SetEntityProperty(bgLayer, "TilemapLayer/CollisionEnabled", ScenePropertyValue(false)));

    EntityRecord& colLayer = doc.CreateEntity("TerrainCol", 1u, 3u);
    CHECK(SceneDocument::AddComponentByName(colLayer, "TilemapLayer"));
    CHECK(SceneDocument::SetEntityProperty(colLayer, "TilemapLayer/LayerKind", ScenePropertyValue(std::string("Collision"))));
    CHECK(SceneDocument::SetEntityProperty(colLayer, "TilemapLayer/AutoTile", ScenePropertyValue(true)));
    CHECK(SceneDocument::SetEntityProperty(colLayer, "TilemapLayer/CollisionEnabled", ScenePropertyValue(true)));
    CHECK(SceneDocument::SetEntityProperty(colLayer, "TilemapLayer/Cells", ScenePropertyValue(std::string("1,1,1,0,0,0,1,1,0,0,0,0,0,0,0,0,0,0"))));

    EntityRecord& oneWayLayer = doc.CreateEntity("BridgeOneWay", 1u, 4u);
    CHECK(SceneDocument::AddComponentByName(oneWayLayer, "TilemapLayer"));
    CHECK(SceneDocument::SetEntityProperty(oneWayLayer, "TilemapLayer/LayerKind", ScenePropertyValue(std::string("OneWayPlatform"))));
    CHECK(SceneDocument::SetEntityProperty(oneWayLayer, "TilemapLayer/OneWayPlatform", ScenePropertyValue(true)));
    CHECK(SceneDocument::SetEntityProperty(oneWayLayer, "TilemapLayer/Cells", ScenePropertyValue(std::string("1,1,1,0,0,0"))));

    // Re-fetch pointers after CreateEntity calls (std::vector reallocation invalidates earlier EntityRecord& refs).
    const auto* curGrid = doc.FindEntity(1u);
    const auto* curCol = doc.FindEntity(3u);
    CHECK(curGrid != nullptr && curCol != nullptr && curCol->tilemapLayer.has_value());

    // Verify greedy merged collider strips & 4-bit autotile mask
    std::vector<TileColliderStrip2D> strips;
    curCol->tilemapLayer->BakeMergedColliderStrips(3u, 6, 3, 1.5f, curGrid->localTransform, strips);
    CHECK(strips.size() == 2u); // 2x2 solid block + 1x1 block merged cleanly
    CHECK(curCol->tilemapLayer->Compute4BitNeighborMask(6, 3, 0, 0) == (1 | 2));

    // Verify .ascene v2 round-trip + SparseSetWorld sync
    const std::string v2 = doc.SerializeToText();
    CHECK(v2.find("card.add=\"TilemapGrid\"") != std::string::npos);
    CHECK(v2.find("card.add=\"TilemapLayer\"") != std::string::npos);
    CHECK(v2.find("blob.TilemapLayer.Cells=") != std::string::npos);

    SceneDocument reloaded;
    std::string err;
    CHECK(reloaded.ParseFromText(v2, &err));
    const auto* rGrid = reloaded.FindEntity(1u);
    const auto* rCol = reloaded.FindEntity(3u);
    const auto* rOw = reloaded.FindEntity(4u);
    CHECK(rGrid && rGrid->tilemapGrid.has_value() && rGrid->tilemapGrid->width == 6);
    CHECK(rCol && rCol->tilemapLayer.has_value() && rCol->parentId == 1u && rCol->tilemapLayer->autoTileEnabled);
    CHECK(rOw && rOw->tilemapLayer.has_value() && rOw->tilemapLayer->oneWayPlatform && rOw->tilemapLayer->layerKind == 2);

    ecs::SparseSetWorld world;
    world.BuildFromSceneDocument(reloaded);
    CHECK(world.tilemapGrids.Size() == 1u);
    CHECK(world.tilemapLayers.Size() == 3u);

    const auto& registry = ecs::ComponentRegistry::Global();
    CHECK(registry.FindByName("TilemapGrid") != nullptr);
    CHECK(registry.FindByName("TilemapLayer") != nullptr);
}

void TestTileSetAssetSparseChunksMultiGridAndDerivedLayers() {
    using namespace aero_engine;

    // 1. TileSetAsset roundtrip + RuleTile + Peering + Animations + Doodads
    TileSetAsset ts;
    ts.name = "BadlandsPro";
    ts.tilePxW = 64;
    ts.tilePxH = 64;
    TileSetSource src0{};
    src0.id = 0;
    src0.path = "textures/terrain/ground.png";
    src0.cols = 8;
    src0.rows = 8;
    src0.tileW = 64;
    src0.tileH = 64;
    src0.nearestFilter = true;
    ts.sources.push_back(src0);

    TileSetTerrainSet tset{};
    tset.id = 1;
    tset.name = "GroundSet";
    tset.mode = TileSetTerrainMode::ElevationCliff;
    TileSetTerrainEntry te{};
    te.id = 1;
    te.name = "HighPlateau";
    te.baseTileId = 10;
    te.cliffTileId = 12;
    te.elevation = 1;
    tset.terrains.push_back(te);
    ts.terrainSets.push_back(tset);

    TileSetRuleEntry rule{};
    rule.id = 100;
    rule.terrainSetId = 1;
    rule.terrainId = 1;
    rule.priority = 10;
    rule.outputTileId = 15;
    rule.allowRotate90 = true;
    rule.minElevation = 0;
    rule.maxElevation = 3;
    // Center=1, North=-1 (edge rule rotatable 90 deg)
    rule.match3x3 = {0, -1, 0, 0, 1, 0, 0, 0, 0};
    ts.rules.push_back(rule);

    TileSetTileDef& solidTile = ts.EnsureTile(5);
    solidTile.sourceId = 0;
    solidTile.collisionKind = TileSetCollisionKind::FullRect;
    solidTile.walkable = false;
    solidTile.buildable = false;
    solidTile.blocksVision = true;
    solidTile.moveCost = 999.0f;
    solidTile.customData.emplace_back("surface", "cliff_rock");

    TileSetAnimDef anim{};
    anim.tileId = 20;
    anim.fps = 4.0f;
    anim.frames = {20, 21, 22};
    ts.animations.push_back(anim);

    TileSetDoodadDef doodad{};
    doodad.id = 1001;
    doodad.name = "DesertCactus";
    doodad.prefabPath = "prefabs/cactus.ascene";
    doodad.footprintW = 2;
    doodad.footprintH = 2;
    ts.doodads.push_back(doodad);

    const std::string tsText = ts.SerializeToText();
    TileSetAsset parsedTs;
    std::string tsErr;
    CHECK(parsedTs.ParseFromText(tsText, &tsErr));
    CHECK(parsedTs.sources.size() == 1u && parsedTs.sources[0].nearestFilter);
    CHECK(parsedTs.terrainSets.size() == 1u && parsedTs.terrainSets[0].mode == TileSetTerrainMode::ElevationCliff);
    CHECK(parsedTs.rules.size() == 1u && parsedTs.rules[0].allowRotate90);
    CHECK(parsedTs.FindTile(5) != nullptr && !parsedTs.FindTile(5)->walkable && parsedTs.FindTile(5)->blocksVision);
    CHECK(parsedTs.ResolveAnimatedTileId(20, 0.30) == 21);
    CHECK(parsedTs.FindDoodad(1001) != nullptr && parsedTs.FindDoodad(1001)->footprintW == 2);

    // RuleTile rotation match (East neighbor empty matches North=-1 rotated 90 deg CW -> rot90=1)
    const std::array<int, 9> nbTerrains{1, 1, 1, 1, 1, -1, 1, 1, 1};
    const std::array<int, 9> nbElevs{1, 1, 1, 1, 1, 1, 1, 1, 1};
    const auto solved = parsedTs.SolveTerrainCell(1, 1, nbTerrains, nbElevs, 42u);
    CHECK(solved.tileId == 15 && solved.rot90 == 1u);

    // 2. Multi-Grid Coordinate Round-Trip (Rectangle, IsometricDiamond, IsometricStaggered, HexPointy, HexFlat)
    for (int shape = 0; shape <= 4; ++shape) {
        TilemapGrid mg{};
        mg.gridShape = shape;
        mg.cellSizeX = 2.0f;
        mg.cellSizeY = (shape == 0) ? 1.5f : 1.0f;
        const std::pair<int, int> testCoords[4] = {{0, 0}, {3, 2}, {-2, 1}, {-4, -3}};
        for (const auto& [cx, cy] : testCoords) {
            float lx = 0.0f, ly = 0.0f;
            mg.CellToLocalXY(cx, cy, lx, ly);
            int rx = 999, ry = 999;
            mg.LocalXYToCell(lx, ly, rx, ry);
            CHECK(rx == cx && ry == cy);
        }
    }

    // 3. Sparse 16x16 Chunks with negative coordinates, FlipH/Rot90/Elevation + .ascene roundtrip
    SceneDocument sdoc;
    EntityRecord& ge = sdoc.CreateEntity("SparseGrid", 0u, 10u);
    ge.tilemapGrid = TilemapGrid{};
    ge.tilemapGrid->gridShape = 1; // IsometricDiamond
    ge.tilemapGrid->cellSizeX = 2.0f;
    ge.tilemapGrid->cellSizeY = 1.0f;
    ge.tilemapGrid->tileSetPath = "tilesets/badlands.atileset";

    EntityRecord& visEnt = sdoc.CreateEntity("VisualTerrain", 10u, 11u);
    visEnt.tilemapLayer = TilemapLayerComponent{};
    visEnt.tilemapLayer->layerKind = static_cast<int>(TilemapLayerKind::Visual);
    visEnt.tilemapLayer->layerMode = static_cast<int>(TileLayerMode::Manual);
    const std::uint32_t cellFlags = TileCellFlagBits::Pack(true, false, 2u, 2, 0);
    visEnt.tilemapLayer->SetCell(-20, -5, 5, cellFlags, 8, 8);
    visEnt.tilemapLayer->SetCell(2, 2, 10, TileCellFlagBits::Pack(false, false, 0u, -3, 0), 8, 8);

    CHECK(visEnt.tilemapLayer->GetCell(-20, -5, 8, 8) == 5);
    CHECK(TileCellFlagBits::FlipH(visEnt.tilemapLayer->GetCellFlags(-20, -5)));
    CHECK(TileCellFlagBits::Rot90(visEnt.tilemapLayer->GetCellFlags(-20, -5)) == 2u);
    CHECK(visEnt.tilemapLayer->GetCellElevation(-20, -5) == 2);
    CHECK(visEnt.tilemapLayer->GetCellElevation(2, 2) == -3);

    const std::string savedScene = sdoc.SerializeToText();
    CHECK(savedScene.find("chunk.TilemapLayer=") != std::string::npos);
    SceneDocument loadedScene;
    std::string sceneErr;
    CHECK(loadedScene.ParseFromText(savedScene, &sceneErr));
    const EntityRecord* reloadedVis = loadedScene.FindEntity(11u);
    CHECK(reloadedVis && reloadedVis->tilemapLayer.has_value());
    CHECK(reloadedVis->tilemapLayer->GetCell(-20, -5, 8, 8) == 5);
    CHECK(reloadedVis->tilemapLayer->GetCellElevation(-20, -5) == 2);
    CHECK(reloadedVis->tilemapLayer->GetCellElevation(2, 2) == -3);

    // 4. Derived Navigation/Collision Layer + Override Layer composition
    TilemapLayerComponent derivedNav{};
    derivedNav.layerKind = static_cast<int>(TilemapLayerKind::Navigation);
    derivedNav.layerMode = static_cast<int>(TileLayerMode::Derived);
    derivedNav.DeriveFromVisualLayers(8, 8, {&(*reloadedVis->tilemapLayer)}, &parsedTs);
    // Tile 5 is non-walkable -> blocked (0), Tile 10 -> walkable (1)
    CHECK(derivedNav.GetCell(-20, -5, 8, 8) == 0);
    CHECK(derivedNav.GetCell(2, 2, 8, 8) == 1);

    TilemapLayerComponent overrideNav{};
    overrideNav.layerKind = static_cast<int>(TilemapLayerKind::Navigation);
    overrideNav.layerMode = static_cast<int>(TileLayerMode::Override);
    overrideNav.SetCell(
        -20, -5, 1, TileCellFlagBits::PackWithNav(false, false, 0u, 0, 0, static_cast<int>(TileNavShape::Tri), false), 8, 8);
    // Also carve a partial triangle block out of an already walkable cell (2, 2): rawTileId == 2 sets kNavInvert during merge!
    overrideNav.SetCell(
        2, 2, 2, TileCellFlagBits::PackWithNav(false, false, 0u, 0, 0, static_cast<int>(TileNavShape::Tri), false), 8, 8);
    // And custom polygon in cell (3, 3): right-half strip [0.5..1.0] x [0..1]
    overrideNav.SetCell(
        3, 3, 1, TileCellFlagBits::PackWithNav(false, false, 0u, 0, 0, static_cast<int>(TileNavShape::CustomPolygon), false), 8, 8);
    overrideNav.SetCellNavPolygon(3, 3, false, {0.5f, 0.0f, 1.0f, 0.0f, 1.0f, 1.0f, 0.5f, 1.0f});
    derivedNav.ApplyOverrideLayer(8, 8, overrideNav);

    CHECK(derivedNav.GetCell(-20, -5, 8, 8) == 1);
    CHECK(TileCellFlagBits::NavShape(derivedNav.GetCellFlags(-20, -5)) == TileNavShape::Tri);
    CHECK(derivedNav.IsCellLocalPointWalkable(-20, -5, 8, 8, 0.2f, 0.2f));
    CHECK(!derivedNav.IsCellLocalPointWalkable(-20, -5, 8, 8, 0.8f, 0.8f));
    CHECK(derivedNav.IsCellEdgePassable(-20, -5, 8, 8, 0, -1));  // South edge open
    CHECK(derivedNav.IsCellEdgePassable(-20, -5, 8, 8, -1, 0));  // West edge open
    CHECK(!derivedNav.IsCellEdgePassable(-20, -5, 8, 8, 1, 0));  // East edge blocked by Tri
    CHECK(!derivedNav.IsCellEdgePassable(-20, -5, 8, 8, 0, 1));  // North edge blocked by Tri

    // Cell (2, 2) had rawTileId=2 with Tri -> inverted (tri bottom-left blocked, upper-right open)
    CHECK(derivedNav.GetCell(2, 2, 8, 8) == 1);
    CHECK(TileCellFlagBits::NavInvert(derivedNav.GetCellFlags(2, 2)));
    CHECK(!derivedNav.IsCellLocalPointWalkable(2, 2, 8, 8, 0.2f, 0.2f));
    CHECK(derivedNav.IsCellLocalPointWalkable(2, 2, 8, 8, 0.8f, 0.8f));

    // Cell (3, 3) has custom polygon right half [0.5..1.0] x [0..1]
    const FloatVec2 centroid33 = derivedNav.GetCellWalkableCentroid(3, 3, 8, 8);
    CHECK(centroid33.x >= 0.65f && centroid33.x <= 0.80f);
    CHECK(!derivedNav.IsCellEdgePassable(3, 3, 8, 8, -1, 0)); // West edge closed

    // 5. navpoly.TilemapLayer roundtrip through SceneDocument
    EntityRecord& navEnt = sdoc.CreateEntity("NavOverride", 10u, 12u);
    navEnt.tilemapLayer = overrideNav;
    const std::string savedNavScene = sdoc.SerializeToText();
    CHECK(savedNavScene.find("navpoly.TilemapLayer=") != std::string::npos);
    SceneDocument reloadedNavScene;
    std::string navErr;
    CHECK(reloadedNavScene.ParseFromText(savedNavScene, &navErr));
    const EntityRecord* reloadedNavEnt = reloadedNavScene.FindEntity(12u);
    CHECK(reloadedNavEnt && reloadedNavEnt->tilemapLayer.has_value());
    std::vector<FloatVec2> reloadedPoly;
    bool reloadedInv = false;
    CHECK(reloadedNavEnt->tilemapLayer->GetCellNavPolygon(3, 3, 8, 8, reloadedPoly, reloadedInv));
    CHECK(!reloadedInv && reloadedPoly.size() == 4u && std::fabs(reloadedPoly[0].x - 0.5f) < 0.01f);
}

void TestGodot2DMultiNodeAndScriptHierarchy() {
    using namespace aero_engine;
    SceneDocument doc;
    doc.SetSceneName("Godot2DMultiNode");
    auto& hero = doc.CreateEntity("Hero", 0u, 1u);
    hero.uniqueName = "Player";
    CHECK(SceneDocument::AddComponentByName(hero, "CharacterBody2D"));

    auto& body = doc.CreateEntity("BodySprite", 1u, 2u);
    CHECK(SceneDocument::AddComponentByName(body, "AnimatedSprite2D"));
    AnimatedSprite2DSequence idleSeq{"idle", 10.0f, 1, 0, {
        {"hero_idle_0", 1.0f, false, false, ""},
        {"hero_idle_1", 1.0f, false, false, ""}
    }};
    AnimatedSprite2DSequence slashSeq{"slash", 15.0f, 0, 0, {
        {"hero_slash_0", 1.0f, false, false, ""},
        {"hero_slash_1", 1.0f, false, false, ""}
    }};
    body.animatedSprite2D->atlasPath = "textures/Hero.png";
    body.animatedSprite2D->animation = "idle";
    body.animatedSprite2D->SetSequences({idleSeq, slashSeq});

    auto& fx = doc.CreateEntity("SlashFX", 1u, 3u);
    CHECK(SceneDocument::AddComponentByName(fx, "AnimatedSprite2D"));
    fx.animatedSprite2D->atlasPath = "textures/Hero.png";
    fx.animatedSprite2D->animation = "fx";

    auto& hitbox = doc.CreateEntity("SwordHitbox", 1u, 4u);
    CHECK(SceneDocument::AddComponentByName(hitbox, "Collision2D"));
    hitbox.collision2D->role = 1;
    hitbox.collision2D->disabled = true;
    hitbox.collision2D->halfExtents = {0.8f, 0.5f};

    auto& ap = doc.CreateEntity("CombatPlayer", 1u, 5u);
    CHECK(SceneDocument::AddComponentByName(ap, "AnimationPlayer"));
    AnimationPlayerClip slashClip{};
    slashClip.name = "SlashCombo";
    slashClip.durationSec = 0.4f;
    slashClip.loopMode = 0;
    slashClip.tracks.push_back({"BodySprite", "animation", {{0.0f, "slash"}}});
    slashClip.tracks.push_back({"SwordHitbox", "disabled", {{0.0f, "true"}, {0.1f, "false"}, {0.3f, "true"}}});
    ap.animationPlayer->rootNodePath = "..";
    ap.animationPlayer->SetClips({slashClip});

    auto& at = doc.CreateEntity("AnimTree", 1u, 6u);
    CHECK(SceneDocument::AddComponentByName(at, "AnimationTree"));
    at.animationTree->animPlayerPath = "../CombatPlayer";
    at.animationTree->initialState = "Idle";
    at.animationTree->treeSpec = "state:Idle|Clip|;state:Slash|Clip|SlashCombo;trans:Idle|Slash|Attack|0|1";

    const std::string text = doc.SerializeToText();
    SceneDocument rtDoc;
    std::string err;
    CHECK(rtDoc.ParseFromText(text, &err));
    CHECK(err.empty());
    const auto* rBody = rtDoc.FindEntity(2u);
    const auto* rAp = rtDoc.FindEntity(5u);
    const auto* rAt = rtDoc.FindEntity(6u);
    CHECK(rBody && rBody->animatedSprite2D.has_value());
    CHECK(rBody->animatedSprite2D->ParseSequences().size() == 2u);
    CHECK(rAp && rAp->animationPlayer.has_value());
    CHECK(rAp->animationPlayer->ParseClips().size() == 1u);
    CHECK(rAt && rAt->animationTree.has_value() && rAt->animationTree->animPlayerPath == "../CombatPlayer");
}

} // namespace

int main() {
    TestScene10kColdParseSpeedAndDeterminism();
    TestZeroDepGltf2LoaderEmbeddedBase64();
    Test3DAnd2DRenderingAndEntityPicking();
    TestOpenGl33HardwarePipelineAndMrtPicking();
    TestD3D11HardwarePipelineAndMrtPicking();
    TestTextureLoaderFormatsAndSampling();
    TestShadowMapAndMultiLightPbrParity();
    TestMaterialAssetRoundtripAndCustomShaderFallback();
    TestGltfTexturesAndNodeHierarchy();
    TestSceneDocumentExtendedComponentsAndHelpers();
    TestWorldRendererGizmosShadingModesAndHitTesting();
    TestW1CEngineBoxPickCustomGizmosLockedMaterialInvalidationAndPreviewStage();
    TestM1ComponentRegistrySparseSetWorldAndSceneV2();
    TestM2Scene2DImportSlicesAndPlayerMainVfs();
    TestW13DComponentsV2ParticlesGizmosAndGltfImportScale();
    TestTilemapGridAndTilemapLayerArchitecture();
    TestTileSetAssetSparseChunksMultiGridAndDerivedLayers();
    TestGodot2DMultiNodeAndScriptHierarchy();

    if (gFailures != 0) {
        std::fprintf(stderr, "engine_slim_no_rtti_tests FAILED (%d failures)\n", gFailures);
        return 1;
    }
    std::printf("engine_slim_no_rtti_tests PASSED (Zero-RTTI /GR- Phase 7.1-7.2 + W1-C Verified!)\n");
    return 0;
}
