#include "aero_engine/assets/GltfLoader.hpp"
#include "aero_engine/assets/TileSetAsset.hpp"
#include "aero_engine/audio/AudioEngine.hpp"
#include "aero_engine/audio/IAudioBackend.hpp"
#include "aero_engine/navigation/NavMesh3D.hpp"
#include "aero_engine/physics/DeterministicPhysics.hpp"
#include "aero_engine/render/SpriteBatch2D.hpp"
#include "aero_engine/render/WorldRenderer.hpp"
#include "aero_engine/rhi/LightRhi.hpp"
#include "aero_engine/runtime/EngineWorld.hpp"
#include "aero_engine/world/SceneDocument.hpp"

#include "aero/motion/MotionBinaryCodec.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

// Compile-time enforcement that /GR- (zero RTTI) is active on this engine test target!
#if defined(_CPPRTTI) || defined(__GXX_RTTI)
#error "engine_runtime_physics_audio_tests MUST compile with /GR- (-fno-rtti)!"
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

double ComputeChannelRms(const std::vector<float>& stereo, std::size_t channel) {
    double sumSq = 0.0;
    const std::size_t frames = stereo.size() / 2u;
    for (std::size_t i = 0; i < frames; ++i) {
        const double s = static_cast<double>(stereo[i * 2u + channel]);
        sumSq += s * s;
    }
    return frames > 0u ? std::sqrt(sumSq / static_cast<double>(frames)) : 0.0;
}

void TestDeterministicPhysics2DAnd3D() {
    using namespace aero_engine;

    DeterministicPhysicsWorld phys;
    phys.SetGravity2D({0.0, -9.81});
    phys.SetGravity3D({0.0, -9.81, 0.0});

    // 1. 2D floor (y=0, halfExtents={10, 0.5}, top=0.5) + falling bouncy circle (y=2.5, r=0.5)
    RigidBodySpec2D floor2D{};
    floor2D.bodyType = RigidBodyType::Static;
    floor2D.position = {0.0, 0.0};
    floor2D.halfExtents = {10.0, 0.5};
    floor2D.restitution = 0.2;
    phys.SetBody2D(1u, floor2D);

    RigidBodySpec2D ball2D{};
    ball2D.bodyType = RigidBodyType::Dynamic;
    ball2D.mass = 2.0;
    ball2D.linearDamping = 0.0;
    ball2D.restitution = 0.8;
    ball2D.position = {0.0, 2.5};
    ball2D.radius = 0.5;
    ball2D.isCircle = true;
    phys.SetBody2D(2u, ball2D);

    // 2. 3D floor (y=0, halfExtents={10, 0.5, 10}, top=0.5) + falling bouncy sphere (y=2.5, r=0.5)
    RigidBodySpec3D floor3D{};
    floor3D.bodyType = RigidBodyType::Static;
    floor3D.position = {0.0, 0.0, 0.0};
    floor3D.halfExtents = {10.0, 0.5, 10.0};
    floor3D.restitution = 0.2;
    phys.SetBody3D(10u, floor3D);

    RigidBodySpec3D sphere3D{};
    sphere3D.bodyType = RigidBodyType::Dynamic;
    sphere3D.mass = 1.5;
    sphere3D.linearDamping = 0.0;
    sphere3D.restitution = 0.8;
    sphere3D.position = {0.0, 2.5, 0.0};
    sphere3D.radius = 0.5;
    sphere3D.isSphere = true;
    phys.SetBody3D(11u, sphere3D);

    bool saw2DBounce = false;
    bool saw3DBounce = false;
    double minBall2DY = 1e9;
    double minSphere3DY = 1e9;

    const double dt = 1.0 / 60.0;
    for (int i = 0; i < 60; ++i) {
        phys.Step(dt);
        const auto* b2 = phys.FindBody2D(2u);
        const auto* b3 = phys.FindBody3D(11u);
        CHECK(b2 != nullptr && b3 != nullptr);
        if (b2->position.y < minBall2DY) minBall2DY = b2->position.y;
        if (b3->position.y < minSphere3DY) minSphere3DY = b3->position.y;
        if (!phys.Contacts2D().empty() && b2->velocity.y > 1.0) saw2DBounce = true;
        if (!phys.Contacts3D().empty() && b3->velocity.y > 1.0) saw3DBounce = true;
    }

    CHECK(saw2DBounce);
    CHECK(saw3DBounce);
    CHECK(minBall2DY >= 0.99);   // Never sinks into floor (floorTop 0.5 + radius 0.5 = 1.0)
    CHECK(minSphere3DY >= 0.99);

    // 3. Impulse application & dynamic-vs-dynamic 2D/3D momentum transfer
    RigidBodySpec2D dynA{};
    dynA.bodyType = RigidBodyType::Dynamic;
    dynA.mass = 1.0;
    dynA.gravityScale = 0.0;
    dynA.linearDamping = 0.0;
    dynA.restitution = 1.0;
    dynA.position = {-2.0, 10.0};
    dynA.halfExtents = {0.5, 0.5};
    phys.SetBody2D(20u, dynA);

    RigidBodySpec2D dynB = dynA;
    dynB.position = {0.0, 10.0};
    phys.SetBody2D(21u, dynB);

    CHECK(phys.AddImpulse2D(20u, {10.0, 0.0}));
    for (int i = 0; i < 20; ++i) {
        phys.Step(dt);
    }
    // Equal-mass elastic collision transfers velocity from A to B
    CHECK(phys.GetBody2DVelocity(21u).x > 9.0);
    CHECK(std::fabs(phys.GetBody2DVelocity(20u).x) < 1.0);

    // 4. Trigger volume detects contact without altering velocity
    RigidBodySpec2D trig{};
    trig.bodyType = RigidBodyType::Static;
    trig.position = {20.0, 20.0};
    trig.halfExtents = {1.0, 1.0};
    trig.isTrigger = true;
    phys.SetBody2D(30u, trig);

    RigidBodySpec2D passThrough{};
    passThrough.bodyType = RigidBodyType::Dynamic;
    passThrough.gravityScale = 0.0;
    passThrough.linearDamping = 0.0;
    passThrough.position = {20.0, 20.0};
    passThrough.velocity = {5.0, 0.0};
    passThrough.halfExtents = {0.5, 0.5};
    phys.SetBody2D(31u, passThrough);

    phys.Step(dt);
    bool sawTriggerContact = false;
    for (const auto& c : phys.Contacts2D()) {
        if (c.entityA == 30u && c.entityB == 31u && c.isTrigger) {
            sawTriggerContact = true;
        }
    }
    CHECK(sawTriggerContact);
    CHECK(std::fabs(phys.GetBody2DVelocity(31u).x - 5.0) < 1e-6);

    // 5. Deterministic Binary CaptureState / RestoreState + StateHash exact match (RSBS rewind)
    const std::vector<std::uint8_t> snap = phys.CaptureState();
    const std::uint64_t hashAtSnap = phys.StateHash();
    CHECK(!snap.empty());

    for (int i = 0; i < 30; ++i) {
        phys.Step(dt);
    }
    const std::uint64_t hashAfter30 = phys.StateHash();
    CHECK(hashAfter30 != hashAtSnap);

    // Corrupt snapshot must fail safely without mutating state
    std::vector<std::uint8_t> badSnap(snap.begin(), snap.begin() + 12);
    CHECK(!phys.RestoreState(badSnap));
    CHECK(phys.StateHash() == hashAfter30);

    // Exact restore + replay produces bit-for-bit identical StateHash!
    CHECK(phys.RestoreState(snap));
    CHECK(phys.StateHash() == hashAtSnap);
    for (int i = 0; i < 30; ++i) {
        phys.Step(dt);
    }
    CHECK(phys.StateHash() == hashAfter30);
}

void TestRaycastsAndOverlaps() {
    using namespace aero_engine;

    DeterministicPhysicsWorld phys;

    RigidBodySpec2D boxA{};
    boxA.bodyType = RigidBodyType::Static;
    boxA.position = {5.0, 0.0};
    boxA.halfExtents = {1.0, 1.0};
    boxA.layer = 1u;
    phys.SetBody2D(101u, boxA);

    RigidBodySpec2D circleB{};
    circleB.bodyType = RigidBodyType::Static;
    circleB.position = {10.0, 0.0};
    circleB.radius = 1.0;
    circleB.isCircle = true;
    circleB.layer = 2u;
    phys.SetBody2D(102u, circleB);

    const auto hitAll2D = phys.Raycast2D({0.0, 0.0}, {1.0, 0.0}, 20.0);
    CHECK(hitAll2D.has_value());
    if (hitAll2D) {
        CHECK(hitAll2D->entity == 101u);
        CHECK(std::fabs(hitAll2D->distance - 4.0) < 1e-6);
        CHECK(std::fabs(hitAll2D->normal.x - (-1.0)) < 1e-6);
    }

    // Layer mask 2u skips entity 101 (layer 1) and hits circle 102 (layer 2) at distance 9.0
    const auto hitLayer2 = phys.Raycast2D({0.0, 0.0}, {1.0, 0.0}, 20.0, 2u);
    CHECK(hitLayer2.has_value());
    if (hitLayer2) {
        CHECK(hitLayer2->entity == 102u);
        CHECK(std::fabs(hitLayer2->distance - 9.0) < 1e-6);
    }

    const auto ovBox2D = phys.OverlapBox2D({5.5, 0.0}, {1.0, 1.0});
    CHECK(ovBox2D.size() == 1u && ovBox2D[0] == 101u);

    // 3D Raycast & OverlapSphere3D
    RigidBodySpec3D box3D{};
    box3D.bodyType = RigidBodyType::Static;
    box3D.position = {0.0, 0.0, -8.0};
    box3D.halfExtents = {1.0, 1.0, 1.0};
    box3D.layer = 1u;
    phys.SetBody3D(201u, box3D);

    RigidBodySpec3D sph3D{};
    sph3D.bodyType = RigidBodyType::Static;
    sph3D.position = {0.0, 0.0, -4.0};
    sph3D.radius = 1.0;
    sph3D.isSphere = true;
    sph3D.layer = 1u;
    phys.SetBody3D(202u, sph3D);

    const auto hit3D = phys.Raycast3D({0.0, 0.0, 0.0}, {0.0, 0.0, -1.0}, 15.0);
    CHECK(hit3D.has_value());
    if (hit3D) {
        CHECK(hit3D->entity == 202u);
        CHECK(std::fabs(hit3D->distance - 3.0) < 1e-6);
        CHECK(std::fabs(hit3D->normal.z - 1.0) < 1e-6);
    }

    const auto ovSph = phys.OverlapSphere3D({0.0, 0.0, -5.0}, 2.5);
    CHECK(ovSph.size() == 2u);
}

void TestWavLoaderSpatial3DAndAudioBuses() {
    using namespace aero_engine;

    AudioEngine audio;
    CHECK(audio.Initialize(44100u, /*enableHardwareOutput=*/false));
    CHECK(!audio.IsHardwareOutputActive());

    // 1. Encode a 16-bit mono WAV in memory + test LoadWavFromMemory AND LoadWavFile
    const std::size_t kClipFrames = 2048u;
    std::vector<float> monoWave(kClipFrames);
    for (std::size_t i = 0; i < kClipFrames; ++i) {
        monoWave[i] = 0.8f * std::sin(2.0f * 3.14159265f * 440.0f * static_cast<float>(i) / 44100.0f);
    }
    const std::vector<std::uint8_t> wav16 = AudioEngine::EncodeWavPcm16(monoWave.data(), kClipFrames, 1u, 44100u);
    CHECK(wav16.size() == 44u + kClipFrames * 2u);

    std::string err;
    CHECK(audio.LoadWavFromMemory(wav16.data(), wav16.size(), "mem_sine16", &err));
    CHECK(err.empty());
    const AudioClip* c16 = audio.FindClip("mem_sine16");
    CHECK(c16 != nullptr && c16->channels == 1u && c16->sampleRate == 44100u && c16->FrameCount() == kClipFrames);

    // 2. Test 8-bit PCM WAV with an unknown JUNK chunk between fmt and data
    std::vector<std::uint8_t> wav8;
    const auto pushTag = [&](const char* s) { wav8.insert(wav8.end(), s, s + 4); };
    const auto pushU16 = [&](std::uint16_t v) {
        wav8.push_back(static_cast<std::uint8_t>(v & 0xFFu));
        wav8.push_back(static_cast<std::uint8_t>((v >> 8u) & 0xFFu));
    };
    const auto pushU32 = [&](std::uint32_t v) {
        wav8.push_back(static_cast<std::uint8_t>(v & 0xFFu));
        wav8.push_back(static_cast<std::uint8_t>((v >> 8u) & 0xFFu));
        wav8.push_back(static_cast<std::uint8_t>((v >> 16u) & 0xFFu));
        wav8.push_back(static_cast<std::uint8_t>((v >> 24u) & 0xFFu));
    };
    const std::uint32_t dataLen8 = 256u;
    pushTag("RIFF");
    pushU32(4u + 24u + 12u + 8u + dataLen8);
    pushTag("WAVE");
    pushTag("fmt ");
    pushU32(16u);
    pushU16(1u); // PCM
    pushU16(1u); // Mono
    pushU32(22050u);
    pushU32(22050u);
    pushU16(1u);
    pushU16(8u); // 8-bit unsigned PCM
    pushTag("JUNK");
    pushU32(4u);
    pushU32(0x12345678u);
    pushTag("data");
    pushU32(dataLen8);
    for (std::uint32_t i = 0; i < dataLen8; ++i) {
        wav8.push_back(static_cast<std::uint8_t>((i & 1u) ? 200u : 56u));
    }
    CHECK(audio.LoadWavFromMemory(wav8.data(), wav8.size(), "mem_pcm8", &err));
    const AudioClip* c8 = audio.FindClip("mem_pcm8");
    CHECK(c8 != nullptr && c8->sampleRate == 22050u && c8->FrameCount() == dataLen8);

    // 3. Disk WAV load roundtrip
    std::error_code ec;
    const auto tmpWav = std::filesystem::temp_directory_path(ec) / "aero_audio_test_sine.wav";
    {
        std::ofstream f(tmpWav, std::ios::binary);
        f.write(reinterpret_cast<const char*>(wav16.data()), static_cast<std::streamsize>(wav16.size()));
    }
    CHECK(audio.LoadWavFile(tmpWav, "disk_sine16", &err));
    CHECK(audio.HasClip("disk_sine16"));
    std::filesystem::remove(tmpWav, ec);

    // 4. 3D Spatial Stereo Panning & Distance Attenuation
    audio.SetListenerTransform({0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, -1.0f}, {0.0f, 1.0f, 0.0f});

    // Source to the RIGHT (+5, 0, 0) -> Right channel strongly dominates Left channel
    const AudioVoiceId rightVoice = audio.Play3D("mem_sine16", 5.0f, 0.0f, 0.0f, 1.0f, 20.0f, true, AudioBus::SFX);
    CHECK(rightVoice != 0u && audio.IsVoicePlaying(rightVoice));
    std::vector<float> mixBuf(512u * 2u, 0.0f);
    audio.MixBlock(mixBuf.data(), 512u);
    const double rLeft = ComputeChannelRms(mixBuf, 0u);
    const double rRight = ComputeChannelRms(mixBuf, 1u);
    CHECK(rRight > 0.2);
    CHECK(rRight > rLeft * 10.0);
    CHECK(audio.Stop(rightVoice));

    // Source to the LEFT (-5, 0, 0) -> Left channel strongly dominates Right channel
    const AudioVoiceId leftVoice = audio.Play3D("mem_sine16", -5.0f, 0.0f, 0.0f, 1.0f, 20.0f, true, AudioBus::SFX);
    audio.MixBlock(mixBuf.data(), 512u);
    const double lLeft = ComputeChannelRms(mixBuf, 0u);
    const double lRight = ComputeChannelRms(mixBuf, 1u);
    CHECK(lLeft > 0.2);
    CHECK(lLeft > lRight * 10.0);
    CHECK(audio.Stop(leftVoice));

    // Source beyond maxDistance (30 > 20) -> fully attenuated to silence
    const AudioVoiceId farVoice = audio.Play3D("mem_sine16", 30.0f, 0.0f, 0.0f, 1.0f, 20.0f, true, AudioBus::SFX);
    audio.MixBlock(mixBuf.data(), 512u);
    CHECK(ComputeChannelRms(mixBuf, 0u) < 1e-6);
    CHECK(ComputeChannelRms(mixBuf, 1u) < 1e-6);
    CHECK(audio.Stop(farVoice));

    // 5. Bus Volume Attenuation (Master, BGM, SFX)
    const AudioVoiceId sfxVoice = audio.Play("mem_sine16", 1.0f, true, AudioBus::SFX);
    audio.MixBlock(mixBuf.data(), 512u);
    const double rmsFull = ComputeChannelRms(mixBuf, 0u);
    CHECK(rmsFull > 0.4);

    CHECK(audio.SetBusVolume("SFX", 0.25f));
    audio.MixBlock(mixBuf.data(), 512u);
    const double rmsQuarter = ComputeChannelRms(mixBuf, 0u);
    CHECK(std::fabs(rmsQuarter - rmsFull * 0.25) < 0.03);

    CHECK(audio.SetBusVolume("Master", 0.0f));
    audio.MixBlock(mixBuf.data(), 512u);
    CHECK(ComputeChannelRms(mixBuf, 0u) < 1e-6);
    CHECK(audio.Stop(sfxVoice));
    CHECK(audio.ActiveVoiceCount() == 0u);
}

void TestInputMapActionsAxesAndEdges() {
    using namespace aero_engine;

    InputMap input;

    // Default WASD -> "Move" Axis2D
    input.FeedKeyState('D', true);
    CHECK(std::fabs(input.GetAxis2D("Move").x - 1.0) < 1e-6);
    CHECK(std::fabs(input.GetAxis2D("Move").y - 0.0) < 1e-6);

    input.FeedKeyState('W', true);
    const PhysicsVec2 diag = input.GetAxis2D("Move");
    CHECK(std::fabs(diag.x - 0.70710678) < 1e-4);
    CHECK(std::fabs(diag.y - 0.70710678) < 1e-4);

    input.FeedKeyState('D', false);
    input.FeedKeyState('W', false);
    CHECK(std::fabs(input.GetAxis2D("Move").x) < 1e-6);
    CHECK(std::fabs(input.GetAxis2D("Move").y) < 1e-6);

    // Arrow key mapping
    input.FeedKeyState(InputKey::Left, true);
    CHECK(std::fabs(input.GetAxis2D("Move").x - (-1.0)) < 1e-6);
    input.FeedKeyState(InputKey::Left, false);

    // Space -> "Jump" JustPressed / Held / JustReleased lifecycle
    CHECK(!input.IsActionPressed("Jump"));
    CHECK(!input.IsActionJustPressed("Jump"));
    CHECK(!input.IsActionJustReleased("Jump"));

    input.FeedKeyState(InputKey::Space, true);
    CHECK(input.IsActionPressed("Jump"));
    CHECK(input.IsActionJustPressed("Jump"));
    CHECK(!input.IsActionJustReleased("Jump"));

    input.AdvanceFrame();
    CHECK(input.IsActionPressed("Jump"));
    CHECK(!input.IsActionJustPressed("Jump"));
    CHECK(!input.IsActionJustReleased("Jump"));

    input.FeedKeyState(InputKey::Space, false);
    CHECK(!input.IsActionPressed("Jump"));
    CHECK(!input.IsActionJustPressed("Jump"));
    CHECK(input.IsActionJustReleased("Jump"));

    input.AdvanceFrame();
    CHECK(!input.IsActionPressed("Jump"));
    CHECK(!input.IsActionJustPressed("Jump"));
    CHECK(!input.IsActionJustReleased("Jump"));

    // Custom key binding + case-insensitive key feed + AeroGUI2 key code conversion
    input.BindKey("Dash", 'E');
    input.FeedKeyState('e', true);
    CHECK(input.IsActionPressed("Dash"));
    CHECK(input.IsActionJustPressed("Dash"));
    CHECK(InputMap::FromAeroKeyCode(3u) == InputKey::Space);
    CHECK(InputMap::FromAeroKeyCode(37u) == InputKey::W);
}

// Helper to build a verified RealScript bytecode ProgramImage under /GR- (no compiler needed!)
struct BytecodeBuilder {
    realscript::bytecode::Module mod;
    std::uint64_t nextSymId = 50000u;

    explicit BytecodeBuilder(std::string modName) {
        mod.version = {0, 7};
        mod.name = std::move(modName);
    }

    std::uint32_t AddExternRef(
        const std::string& fullName,
        realscript::semantic::PrimitiveType retType,
        std::vector<realscript::semantic::PrimitiveType> paramTypes) {
        realscript::bytecode::FunctionReference ref{};
        ref.symbolId = nextSymId++;
        ref.name = fullName;
        ref.returnType = retType;
        ref.returnTypeId = 0u;
        ref.parameterTypes = std::move(paramTypes);
        ref.parameterTypeIds.assign(ref.parameterTypes.size(), 0u);
        const std::uint32_t idx = static_cast<std::uint32_t>(mod.functionReferences.size());
        mod.functionReferences.push_back(std::move(ref));
        return idx;
    }
};

struct FnEmitter {
    realscript::bytecode::Function fn;
    realscript::bytecode::BasicBlock blk;

    FnEmitter(
        std::uint64_t symId,
        std::string name,
        realscript::semantic::PrimitiveType retType,
        std::vector<realscript::semantic::PrimitiveType> pTypes,
        std::vector<realscript::semantic::SymbolId> pTypeIds) {
        fn.symbolId = symId;
        fn.name = std::move(name);
        fn.returnType = retType;
        fn.returnTypeId = 0u;
        fn.parameterTypes = std::move(pTypes);
        fn.parameterTypeIds = std::move(pTypeIds);
        blk.id = 0u;
    }

    realscript::bytecode::Register AllocReg(
        realscript::semantic::PrimitiveType t,
        realscript::semantic::SymbolId tid = 0u) {
        const auto r = static_cast<realscript::bytecode::Register>(fn.registerTypes.size());
        fn.registerTypes.push_back(t);
        fn.registerTypeIds.push_back(tid);
        return r;
    }

    realscript::bytecode::Register LoadParam(
        std::uint32_t paramIdx,
        realscript::semantic::PrimitiveType t,
        realscript::semantic::SymbolId tid = 0u) {
        const auto r = AllocReg(t, tid);
        realscript::bytecode::Instruction ins{};
        ins.opcode = realscript::bytecode::Opcode::LoadParameter;
        ins.result = r;
        ins.index = paramIdx;
        ins.integerImmediate = static_cast<std::int64_t>(paramIdx);
        blk.instructions.push_back(ins);
        return r;
    }

    realscript::bytecode::Register ConstInt(std::int64_t v) {
        const auto r = AllocReg(realscript::semantic::PrimitiveType::Int);
        realscript::bytecode::Instruction ins{};
        ins.opcode = realscript::bytecode::Opcode::ConstantInt;
        ins.result = r;
        ins.integerImmediate = v;
        blk.instructions.push_back(ins);
        return r;
    }

    realscript::bytecode::Register ConstLong(std::int64_t v) {
        const auto rInt = ConstInt(v);
        const auto rLong = AllocReg(realscript::semantic::PrimitiveType::Long);
        realscript::bytecode::Instruction ins{};
        ins.opcode = realscript::bytecode::Opcode::ConvertIntToLong;
        ins.result = rLong;
        ins.operands = {rInt};
        blk.instructions.push_back(ins);
        return rLong;
    }

    realscript::bytecode::Register ConstDouble(double v) {
        const auto r = AllocReg(realscript::semantic::PrimitiveType::Double);
        realscript::bytecode::Instruction ins{};
        ins.opcode = realscript::bytecode::Opcode::ConstantDouble;
        ins.result = r;
        ins.doubleImmediate = v;
        blk.instructions.push_back(ins);
        return r;
    }

    realscript::bytecode::Register ConstBool(bool v) {
        const auto r = AllocReg(realscript::semantic::PrimitiveType::Bool);
        realscript::bytecode::Instruction ins{};
        ins.opcode = realscript::bytecode::Opcode::ConstantBool;
        ins.result = r;
        ins.boolImmediate = v;
        blk.instructions.push_back(ins);
        return r;
    }

    realscript::bytecode::Register ConstString(const char* s) {
        const auto r = AllocReg(realscript::semantic::PrimitiveType::String);
        realscript::bytecode::Instruction ins{};
        ins.opcode = realscript::bytecode::Opcode::ConstantString;
        ins.result = r;
        ins.stringImmediate = s;
        blk.instructions.push_back(ins);
        return r;
    }

    realscript::bytecode::Register CallExtern(
        std::uint32_t fnRefIdx,
        realscript::semantic::PrimitiveType retType,
        std::initializer_list<realscript::bytecode::Register> args) {
        const auto r = (retType == realscript::semantic::PrimitiveType::Void)
            ? realscript::bytecode::InvalidRegister
            : AllocReg(retType);
        realscript::bytecode::Instruction ins{};
        ins.opcode = realscript::bytecode::Opcode::Call;
        ins.result = r;
        ins.index = fnRefIdx;
        ins.operands = args;
        blk.instructions.push_back(ins);
        return r;
    }

    realscript::bytecode::Register LoadField(
        realscript::bytecode::Register objReg,
        std::uint16_t typeIndex,
        std::uint32_t fieldIdx,
        realscript::semantic::PrimitiveType fieldType) {
        const auto r = AllocReg(fieldType);
        realscript::bytecode::Instruction ins{};
        ins.opcode = realscript::bytecode::Opcode::LoadField;
        ins.result = r;
        ins.typeIndex = typeIndex;
        ins.index = fieldIdx;
        ins.operands = {objReg};
        blk.instructions.push_back(ins);
        return r;
    }

    void StoreField(
        realscript::bytecode::Register objReg,
        std::uint16_t typeIndex,
        std::uint32_t fieldIdx,
        realscript::bytecode::Register valReg) {
        realscript::bytecode::Instruction ins{};
        ins.opcode = realscript::bytecode::Opcode::StoreField;
        ins.result = realscript::bytecode::InvalidRegister;
        ins.typeIndex = typeIndex;
        ins.index = fieldIdx;
        ins.operands = {objReg, valReg};
        blk.instructions.push_back(ins);
    }

    realscript::bytecode::Function FinishVoid() {
        blk.terminator.kind = realscript::bytecode::TerminatorKind::ReturnVoid;
        fn.blocks.push_back(std::move(blk));
        return std::move(fn);
    }
};

void TestRealScriptVmGameplayBindings() {
    using namespace aero_engine;
    using realscript::semantic::PrimitiveType;

    // 1. Register ALL Aero.Engine bindings in this /GR- TU!
    realscript::game::GameApi api = realscript::game::createIsolatedGameApi();
    aero_engine::RegisterEngineScriptBindings(api);
    CHECK(api.valid());
    CHECK(api.errors().empty());

    // 2. Construct verified RealScript bytecode module with 2 gameplay classes:
    //    - Game::HeroScript::OnUpdate(double dt) calling spawn, group, raycast, impulse, signal, audio, input, save/load, logs
    //    - Game::SignalReceiver::OnFired() incrementing SignalCount when triggered by EmitSignal!
    BytecodeBuilder b("Game");

    auto makeField = [](std::size_t idx, const char* name, PrimitiveType t) {
        realscript::semantic::FieldSymbol f{};
        f.index = idx;
        f.name = name;
        f.type = t;
        return f;
    };

    realscript::semantic::TypeSymbol heroType{};
    heroType.moduleName = "Game";
    heroType.name = "HeroScript";
    heroType.kind = realscript::semantic::TypeKind::Class;
    heroType.id = realscript::semantic::stableTypeId("Game::HeroScript");
    heroType.fields = {
        makeField(0, "SpawnedId", PrimitiveType::Long),
        makeField(1, "GroupCount", PrimitiveType::Int),
        makeField(2, "RayHit2D", PrimitiveType::Long),
        makeField(3, "RayHit3D", PrimitiveType::Long),
        makeField(4, "VoiceId", PrimitiveType::Long),
        makeField(5, "LoadedSlot", PrimitiveType::String),
        makeField(6, "FoundUnique", PrimitiveType::Long),
        makeField(7, "ParentId", PrimitiveType::Long),
        makeField(8, "MoveX", PrimitiveType::Double),
        makeField(9, "JumpJust", PrimitiveType::Bool),
        makeField(10, "RotY", PrimitiveType::Double),
    };
    b.mod.types.push_back(heroType);

    realscript::semantic::TypeSymbol recvType{};
    recvType.moduleName = "Game";
    recvType.name = "SignalReceiver";
    recvType.kind = realscript::semantic::TypeKind::Class;
    recvType.id = realscript::semantic::stableTypeId("Game::SignalReceiver");
    recvType.fields = {
        makeField(0, "SignalCount", PrimitiveType::Int),
    };
    b.mod.types.push_back(recvType);

    // Declare external native references matching GameApi's "__rs_native_<Name>" binding names
    const auto fnSpawn = b.AddExternRef("Aero.Engine::__rs_native_SpawnEntity", PrimitiveType::Long, {PrimitiveType::String});
    const auto fnSetParent = b.AddExternRef("Aero.Engine::__rs_native_SetParent", PrimitiveType::Bool, {PrimitiveType::Long, PrimitiveType::Long});
    const auto fnGetParent = b.AddExternRef("Aero.Engine::__rs_native_GetParent", PrimitiveType::Long, {PrimitiveType::Long});
    const auto fnAddGroup = b.AddExternRef("Aero.Engine::__rs_native_AddToGroup", PrimitiveType::Bool, {PrimitiveType::Long, PrimitiveType::String});
    const auto fnGetGroupCount = b.AddExternRef("Aero.Engine::__rs_native_GetGroupCount", PrimitiveType::Int, {PrimitiveType::String});
    const auto fnFindUnique = b.AddExternRef("Aero.Engine::__rs_native_FindEntityByUniqueName", PrimitiveType::Long, {PrimitiveType::String});
    const auto fnSetRot = b.AddExternRef("Aero.Engine::__rs_native_SetEntityRotation", PrimitiveType::Bool, {PrimitiveType::Long, PrimitiveType::Double, PrimitiveType::Double, PrimitiveType::Double});
    const auto fnGetRotY = b.AddExternRef("Aero.Engine::__rs_native_GetEntityRotationY", PrimitiveType::Double, {PrimitiveType::Long});
    const auto fnSetScale = b.AddExternRef("Aero.Engine::__rs_native_SetEntityScale", PrimitiveType::Bool, {PrimitiveType::Long, PrimitiveType::Double, PrimitiveType::Double, PrimitiveType::Double});
    const auto fnRay2D = b.AddExternRef("Aero.Engine::__rs_native_Raycast2DHitEntity", PrimitiveType::Long, {PrimitiveType::Double, PrimitiveType::Double, PrimitiveType::Double, PrimitiveType::Double, PrimitiveType::Double});
    const auto fnRay3D = b.AddExternRef("Aero.Engine::__rs_native_Raycast3DHitEntity", PrimitiveType::Long, {PrimitiveType::Double, PrimitiveType::Double, PrimitiveType::Double, PrimitiveType::Double, PrimitiveType::Double, PrimitiveType::Double, PrimitiveType::Double});
    const auto fnImp2D = b.AddExternRef("Aero.Engine::__rs_native_AddImpulse2D", PrimitiveType::Bool, {PrimitiveType::Long, PrimitiveType::Double, PrimitiveType::Double});
    const auto fnImp3D = b.AddExternRef("Aero.Engine::__rs_native_AddImpulse3D", PrimitiveType::Bool, {PrimitiveType::Long, PrimitiveType::Double, PrimitiveType::Double, PrimitiveType::Double});
    const auto fnConnSig = b.AddExternRef("Aero.Engine::__rs_native_ConnectSignal", PrimitiveType::Bool, {PrimitiveType::Long, PrimitiveType::String, PrimitiveType::String, PrimitiveType::Long, PrimitiveType::String, PrimitiveType::String});
    const auto fnEmitSig = b.AddExternRef("Aero.Engine::__rs_native_EmitSignal", PrimitiveType::Bool, {PrimitiveType::Long, PrimitiveType::String});
    const auto fnPlayAudio = b.AddExternRef("Aero.Engine::__rs_native_PlayAudio", PrimitiveType::Long, {PrimitiveType::String, PrimitiveType::Double, PrimitiveType::Bool});
    const auto fnSetBus = b.AddExternRef("Aero.Engine::__rs_native_SetBusVolume", PrimitiveType::Bool, {PrimitiveType::String, PrimitiveType::Double});
    const auto fnSaveSlot = b.AddExternRef("Aero.Engine::__rs_native_SaveSlot", PrimitiveType::Bool, {PrimitiveType::String, PrimitiveType::String});
    const auto fnLoadSlot = b.AddExternRef("Aero.Engine::__rs_native_LoadSlot", PrimitiveType::String, {PrimitiveType::String});
    const auto fnAxisX = b.AddExternRef("Aero.Engine::__rs_native_GetAxis2DX", PrimitiveType::Double, {PrimitiveType::String});
    const auto fnJumpJust = b.AddExternRef("Aero.Engine::__rs_native_IsActionJustPressed", PrimitiveType::Bool, {PrimitiveType::String});
    const auto fnLog = b.AddExternRef("Aero.Engine::__rs_native_Log", PrimitiveType::Int, {PrimitiveType::String});
    const auto fnLogWarn = b.AddExternRef("Aero.Engine::__rs_native_LogWarning", PrimitiveType::Int, {PrimitiveType::String});
    const auto fnLogErr = b.AddExternRef("Aero.Engine::__rs_native_LogError", PrimitiveType::Int, {PrimitiveType::String});

    // Emit Game::HeroScript.OnUpdate(double dt)
    {
        FnEmitter em(
            b.nextSymId++,
            "HeroScript.OnUpdate",
            PrimitiveType::Void,
            {PrimitiveType::Object, PrimitiveType::Double},
            {heroType.id, 0u});
        const auto rThis = em.LoadParam(0u, PrimitiveType::Object, heroType.id);
        const auto rHeroId = em.ConstLong(1);
        const auto rRecvId = em.ConstLong(2);
        const auto rTarget3dId = em.ConstLong(3);

        // SpawnEntity("Bullet") + SetParent + GetParent + AddToGroup + GetGroupCount
        const auto rSpawned = em.CallExtern(fnSpawn, PrimitiveType::Long, {em.ConstString("Bullet")});
        em.StoreField(rThis, 0u, 0u, rSpawned);
        (void)em.CallExtern(fnSetParent, PrimitiveType::Bool, {rSpawned, rHeroId});
        const auto rParent = em.CallExtern(fnGetParent, PrimitiveType::Long, {rSpawned});
        em.StoreField(rThis, 0u, 7u, rParent);
        (void)em.CallExtern(fnAddGroup, PrimitiveType::Bool, {rSpawned, em.ConstString("bullets")});
        const auto rGrpCnt = em.CallExtern(fnGetGroupCount, PrimitiveType::Int, {em.ConstString("bullets")});
        em.StoreField(rThis, 0u, 1u, rGrpCnt);

        // FindEntityByUniqueName("%Boss3D")
        const auto rUniq = em.CallExtern(fnFindUnique, PrimitiveType::Long, {em.ConstString("%Boss3D")});
        em.StoreField(rThis, 0u, 6u, rUniq);

        // Transform rotation & scale
        (void)em.CallExtern(fnSetRot, PrimitiveType::Bool, {rHeroId, em.ConstDouble(0.0), em.ConstDouble(45.0), em.ConstDouble(0.0)});
        const auto rRotY = em.CallExtern(fnGetRotY, PrimitiveType::Double, {rHeroId});
        em.StoreField(rThis, 0u, 10u, rRotY);
        (void)em.CallExtern(fnSetScale, PrimitiveType::Bool, {rHeroId, em.ConstDouble(2.0), em.ConstDouble(2.0), em.ConstDouble(2.0)});

        // Raycast2D & Raycast3D
        const auto rHit2 = em.CallExtern(fnRay2D, PrimitiveType::Long, {
            em.ConstDouble(0.0), em.ConstDouble(0.0), em.ConstDouble(1.0), em.ConstDouble(0.0), em.ConstDouble(20.0)});
        em.StoreField(rThis, 0u, 2u, rHit2);
        const auto rHit3 = em.CallExtern(fnRay3D, PrimitiveType::Long, {
            em.ConstDouble(0.0), em.ConstDouble(0.0), em.ConstDouble(0.0),
            em.ConstDouble(0.0), em.ConstDouble(0.0), em.ConstDouble(-1.0), em.ConstDouble(25.0)});
        em.StoreField(rThis, 0u, 3u, rHit3);

        // AddImpulse2D & AddImpulse3D
        (void)em.CallExtern(fnImp2D, PrimitiveType::Bool, {rRecvId, em.ConstDouble(0.0), em.ConstDouble(12.0)});
        (void)em.CallExtern(fnImp3D, PrimitiveType::Bool, {rTarget3dId, em.ConstDouble(6.0), em.ConstDouble(0.0), em.ConstDouble(0.0)});

        // ConnectSignal + EmitSignal -> invokes SignalReceiver::OnFired()
        (void)em.CallExtern(fnConnSig, PrimitiveType::Bool, {
            rHeroId, em.ConstString(""), em.ConstString("FireSig"),
            rRecvId, em.ConstString("Game::SignalReceiver"), em.ConstString("OnFired")});
        (void)em.CallExtern(fnEmitSig, PrimitiveType::Bool, {rHeroId, em.ConstString("FireSig")});

        // Audio playback & bus volume
        const auto rVoice = em.CallExtern(fnPlayAudio, PrimitiveType::Long, {
            em.ConstString("tone:660:0.4"), em.ConstDouble(0.8), em.ConstBool(true)});
        em.StoreField(rThis, 0u, 4u, rVoice);
        (void)em.CallExtern(fnSetBus, PrimitiveType::Bool, {em.ConstString("SFX"), em.ConstDouble(0.5)});

        // SaveSlot & LoadSlot
        (void)em.CallExtern(fnSaveSlot, PrimitiveType::Bool, {em.ConstString("checkpoint"), em.ConstString("stage_7")});
        const auto rLoaded = em.CallExtern(fnLoadSlot, PrimitiveType::String, {em.ConstString("checkpoint")});
        em.StoreField(rThis, 0u, 5u, rLoaded);

        // Input Axis2D + JustPressed
        const auto rAx = em.CallExtern(fnAxisX, PrimitiveType::Double, {em.ConstString("Move")});
        em.StoreField(rThis, 0u, 8u, rAx);
        const auto rJp = em.CallExtern(fnJumpJust, PrimitiveType::Bool, {em.ConstString("Jump")});
        em.StoreField(rThis, 0u, 9u, rJp);

        // Structured Logs (Info, Warning, Error)
        (void)em.CallExtern(fnLog, PrimitiveType::Int, {em.ConstString("hero_info")});
        (void)em.CallExtern(fnLogWarn, PrimitiveType::Int, {em.ConstString("hero_warn")});
        (void)em.CallExtern(fnLogErr, PrimitiveType::Int, {em.ConstString("hero_err")});

        b.mod.functions.push_back(em.FinishVoid());
    }

    // Emit Game::SignalReceiver.OnFired()
    {
        FnEmitter em(
            b.nextSymId++,
            "SignalReceiver.OnFired",
            PrimitiveType::Void,
            {PrimitiveType::Object},
            {recvType.id});
        const auto rThis = em.LoadParam(0u, PrimitiveType::Object, recvType.id);
        const auto rCur = em.LoadField(rThis, 1u, 0u, PrimitiveType::Int);
        const auto rOne = em.ConstInt(1);
        const auto rNext = em.AllocReg(PrimitiveType::Int);
        realscript::bytecode::Instruction addIns{};
        addIns.opcode = realscript::bytecode::Opcode::AddInt;
        addIns.result = rNext;
        addIns.operands = {rCur, rOne};
        em.blk.instructions.push_back(addIns);
        em.StoreField(rThis, 1u, 0u, rNext);
        b.mod.functions.push_back(em.FinishVoid());
    }

    realscript::runtime::RuntimeError linkErr{};
    auto linked = realscript::runtime::ProgramImage::link({b.mod}, linkErr, /*verifyModules=*/true);
    if (!linked.has_value()) {
        std::fprintf(stderr, "[DIAG] ProgramImage::link error: %s\n", linkErr.message.c_str());
    }
    CHECK(linked.has_value());
    if (!linked.has_value()) return;

    auto progImg = std::make_shared<const realscript::runtime::ProgramImage>(std::move(*linked));
    const auto gameProgram = realscript::game::GameProgram::fromProgramImage(
        progImg, api.bindings(), {}, api.heap(), api.nativeHandles());

    // 3. Build SceneDocument & initialize EngineWorld
    SceneDocument doc;
    doc.SetSceneName("RuntimeBindingsScene");

    std::uint64_t heroId = 0u;
    {
        auto& hero = doc.CreateEntity("Hero"); // id = 1
        hero.localTransform.position = {0.0f, 0.0f, 0.0f};
        hero.scripts.push_back(ScriptComponentData{"Game::HeroScript", true, {}});
        heroId = hero.id;
    }

    std::uint64_t target2dId = 0u;
    {
        auto& target2D = doc.CreateEntity("Target2D"); // id = 2
        target2D.localTransform.position = {8.0f, 0.0f, 0.0f};
        target2D.scripts.push_back(ScriptComponentData{"Game::SignalReceiver", true, {}});
        target2dId = target2D.id;
    }

    std::uint64_t target3dId = 0u;
    {
        auto& target3D = doc.CreateEntity("Target3D"); // id = 3
        target3D.uniqueName = "Boss3D";
        target3D.localTransform.position = {0.0f, 0.0f, -10.0f};
        target3dId = target3D.id;
    }

    EngineWorld world;
    std::string initErr;
    CHECK(world.InitializeFromProgram(gameProgram, doc, realscript::game::SceneExecutionMode::Play, nullptr, &initErr));
    CHECK(initErr.empty());

    // Register physics bodies & audio source via the integrator-ready registration hooks
    RigidBodySpec2D rb2{};
    rb2.bodyType = RigidBodyType::Dynamic;
    rb2.mass = 2.0;
    rb2.gravityScale = 0.0;
    rb2.linearDamping = 0.0;
    rb2.halfExtents = {1.0, 1.0};
    CHECK(world.RegisterRigidBody2D(target2dId, rb2));

    RigidBodySpec3D rb3{};
    rb3.bodyType = RigidBodyType::Dynamic;
    rb3.mass = 3.0;
    rb3.gravityScale = 0.0;
    rb3.linearDamping = 0.0;
    rb3.halfExtents = {1.0, 1.0, 1.0};
    CHECK(world.RegisterRigidBody3D(target3dId, rb3));

    AudioSourceBinding srcBinding{};
    srcBinding.clipPath = "tone:520:0.5";
    srcBinding.volume = 0.5f;
    srcBinding.loop = true;
    srcBinding.spatial3D = true;
    srcBinding.playOnStart = true;
    CHECK(world.RegisterAudioSource(target3dId, srcBinding));

    // Feed input keys before StepPlayFrame
    world.FeedKeyState(InputKey::Space, true);
    world.FeedKeyState('D', true);

    // Execute Frame 1 -> runs HeroScript.OnUpdate inside the real RealScript VM!
    world.StepPlayFrame(1.0 / 60.0);

    ScenePropertyValue vJumpFrame1{};
    CHECK(world.ReadLiveScriptProperty(heroId, "Game::HeroScript", "JumpJust", vJumpFrame1));
    if (const auto* bVal = std::get_if<bool>(&vJumpFrame1.data)) {
        CHECK(*bVal == true);
    } else {
        CHECK(false);
    }

    // Execute Frame 2 -> integrates impulses added during Frame 1's OnUpdate!
    world.StepPlayFrame(1.0 / 60.0);

    // 4. Verify EVERY script binding result!
    ScenePropertyValue vSpawned{}, vGroup{}, vRay2{}, vRay3{}, vVoice{}, vSlot{}, vUniq{}, vParent{}, vMoveX{}, vJump{}, vRotY{}, vSigCnt{};
    CHECK(world.ReadLiveScriptProperty(heroId, "Game::HeroScript", "SpawnedId", vSpawned));
    const auto* spawnedPtr = std::get_if<std::int64_t>(&vSpawned.data);
    CHECK(spawnedPtr != nullptr && *spawnedPtr > 0);

    CHECK(world.ReadLiveScriptProperty(heroId, "Game::HeroScript", "GroupCount", vGroup));
    const auto* groupPtr = std::get_if<std::int64_t>(&vGroup.data);
    CHECK(groupPtr != nullptr && *groupPtr >= 1);

    CHECK(world.ReadLiveScriptProperty(heroId, "Game::HeroScript", "RayHit2D", vRay2));
    const auto* ray2Ptr = std::get_if<std::int64_t>(&vRay2.data);
    CHECK(ray2Ptr != nullptr && *ray2Ptr == static_cast<std::int64_t>(target2dId));

    CHECK(world.ReadLiveScriptProperty(heroId, "Game::HeroScript", "RayHit3D", vRay3));
    const auto* ray3Ptr = std::get_if<std::int64_t>(&vRay3.data);
    CHECK(ray3Ptr != nullptr && *ray3Ptr == static_cast<std::int64_t>(target3dId));

    CHECK(world.ReadLiveScriptProperty(heroId, "Game::HeroScript", "FoundUnique", vUniq));
    const auto* uniqPtr = std::get_if<std::int64_t>(&vUniq.data);
    CHECK(uniqPtr != nullptr && *uniqPtr == static_cast<std::int64_t>(target3dId));

    CHECK(world.ReadLiveScriptProperty(heroId, "Game::HeroScript", "ParentId", vParent));
    const auto* parentPtr = std::get_if<std::int64_t>(&vParent.data);
    CHECK(parentPtr != nullptr && *parentPtr == static_cast<std::int64_t>(heroId));

    CHECK(world.ReadLiveScriptProperty(heroId, "Game::HeroScript", "RotY", vRotY));
    const auto* rotYPtr = std::get_if<double>(&vRotY.data);
    CHECK(rotYPtr != nullptr && std::fabs(*rotYPtr - 45.0) < 1.5);

    CHECK(world.ReadLiveScriptProperty(heroId, "Game::HeroScript", "VoiceId", vVoice));
    const auto* voicePtr = std::get_if<std::int64_t>(&vVoice.data);
    CHECK(voicePtr != nullptr && *voicePtr > 0);
    if (voicePtr) {
        const auto voiceId = static_cast<AudioVoiceId>(*voicePtr);
        CHECK(world.Audio().IsVoicePlaying(voiceId));
        CHECK(world.Audio().Stop(voiceId));
    }
    CHECK(std::fabs(world.Audio().GetBusVolume(AudioBus::SFX) - 0.5f) < 1e-4f);

    CHECK(world.ReadLiveScriptProperty(heroId, "Game::HeroScript", "LoadedSlot", vSlot));
    const auto* slotPtr = std::get_if<std::string>(&vSlot.data);
    CHECK(slotPtr != nullptr && *slotPtr == "stage_7");
    CHECK(world.LoadSlot("checkpoint") == "stage_7");

    CHECK(world.ReadLiveScriptProperty(heroId, "Game::HeroScript", "MoveX", vMoveX));
    const auto* moveXPtr = std::get_if<double>(&vMoveX.data);
    CHECK(moveXPtr != nullptr && std::fabs(*moveXPtr - 1.0) < 1e-4);

    // Frame 2 had Jump still held, so Frame 2 saw JumpJust == false!
    CHECK(world.ReadLiveScriptProperty(heroId, "Game::HeroScript", "JumpJust", vJump));
    const auto* jumpPtr = std::get_if<bool>(&vJump.data);
    CHECK(jumpPtr != nullptr && *jumpPtr == false);

    // SignalReceiver::OnFired was called via ConnectSignal + EmitSignal!
    CHECK(world.ReadLiveScriptProperty(target2dId, "Game::SignalReceiver", "SignalCount", vSigCnt));
    const auto* sigCntPtr = std::get_if<std::int64_t>(&vSigCnt.data);
    CHECK(sigCntPtr != nullptr && *sigCntPtr >= 1);

    // Impulses integrated cleanly onto 2D & 3D rigidbodies (impulse 12 / mass 2 = 6; impulse 6 / mass 3 = 2)
    CHECK(world.Physics().GetBody2DVelocity(target2dId).y >= 5.5);
    CHECK(world.Physics().GetBody3DVelocity(target3dId).x >= 1.5);

    // Structured logs & backwards-compatible ConsoleLogs
    CHECK(world.ConsoleLogs().size() >= 3u);
    CHECK(world.StructuredLogs().size() >= 3u);
    bool hasInfo = false, hasWarn = false, hasErr = false;
    for (const auto& entry : world.StructuredLogs()) {
        if (entry.level == EngineLogLevel::Info && entry.message == "hero_info") hasInfo = true;
        if (entry.level == EngineLogLevel::Warning && entry.message == "hero_warn") hasWarn = true;
        if (entry.level == EngineLogLevel::Error && entry.message == "hero_err") hasErr = true;
    }
    CHECK(hasInfo && hasWarn && hasErr);
    CHECK(world.ElapsedTime() > 0.03);

    // Physics state snapshot/restore through EngineWorld
    const auto physSnap = world.CapturePhysicsState();
    const auto physHash = world.PhysicsStateHash();
    world.StepPlayFrame(1.0 / 60.0);
    CHECK(world.PhysicsStateHash() != physHash);
    CHECK(world.RestorePhysicsState(physSnap));
    CHECK(world.PhysicsStateHash() == physHash);
}

void TestSceneDocumentAutoWiringInEngineWorld() {
    using namespace aero_engine;
    using realscript::semantic::PrimitiveType;

    // 1. Minimal verified RealScript bytecode module with Game::AutoSignalReceiver::OnPing()
    realscript::game::GameApi api = realscript::game::createIsolatedGameApi();
    aero_engine::RegisterEngineScriptBindings(api);
    CHECK(api.valid());

    BytecodeBuilder b("Game");
    realscript::semantic::FieldSymbol cntField{};
    cntField.index = 0u;
    cntField.name = "PingCount";
    cntField.type = PrimitiveType::Int;
    realscript::semantic::TypeSymbol recvType{};
    recvType.moduleName = "Game";
    recvType.name = "AutoSignalReceiver";
    recvType.kind = realscript::semantic::TypeKind::Class;
    recvType.id = realscript::semantic::stableTypeId("Game::AutoSignalReceiver");
    recvType.fields = {cntField};
    b.mod.types.push_back(recvType);

    {
        FnEmitter em(
            b.nextSymId++,
            "AutoSignalReceiver.OnPing",
            PrimitiveType::Void,
            {PrimitiveType::Object},
            {recvType.id});
        const auto rThis = em.LoadParam(0u, PrimitiveType::Object, recvType.id);
        const auto rCur = em.LoadField(rThis, 0u, 0u, PrimitiveType::Int);
        const auto rOne = em.ConstInt(1);
        const auto rNext = em.AllocReg(PrimitiveType::Int);
        realscript::bytecode::Instruction addIns{};
        addIns.opcode = realscript::bytecode::Opcode::AddInt;
        addIns.result = rNext;
        addIns.operands = {rCur, rOne};
        em.blk.instructions.push_back(addIns);
        em.StoreField(rThis, 0u, 0u, rNext);
        b.mod.functions.push_back(em.FinishVoid());
    }

    realscript::runtime::RuntimeError linkErr{};
    auto linked = realscript::runtime::ProgramImage::link({b.mod}, linkErr, /*verifyModules=*/true);
    CHECK(linked.has_value());
    if (!linked.has_value()) return;
    auto progImg = std::make_shared<const realscript::runtime::ProgramImage>(std::move(*linked));
    const auto gameProgram = realscript::game::GameProgram::fromProgramImage(
        progImg, api.bindings(), {}, api.heap(), api.nativeHandles());

    // 2. Author SceneDocument with rhi-renderer's extended components and round-trip via .ascene text
    SceneDocument doc;
    doc.SetSceneName("Wave1IntegratedWiringScene");

    std::uint64_t listenerId = 0u;
    {
        auto& listener = doc.CreateEntity("MainListener");
        listener.localTransform.position = {1.0f, 2.0f, 3.0f};
        AudioListenerData al{};
        al.primary = true;
        al.masterVolume = 0.65f;
        listener.audioListener = al;
        listenerId = listener.id;
    }

    std::uint64_t floorId = 0u;
    {
        auto& floor = doc.CreateEntity("Floor3D");
        floor.localTransform.position = {0.0f, 0.0f, 0.0f};
        Collider3DData c{};
        c.halfExtents = {10.0f, 0.5f, 10.0f};
        floor.collider3D = c;
        RigidBody3DData rb{};
        rb.bodyType = 0; // Static
        floor.rigidBody3D = rb;
        floorId = floor.id;
    }

    std::uint64_t crateId = 0u;
    {
        auto& crate = doc.CreateEntity("Crate3D");
        crate.localTransform.position = {0.0f, 5.0f, 0.0f};
        Collider3DData c{};
        c.halfExtents = {0.5f, 0.5f, 0.5f};
        crate.collider3D = c;
        RigidBody3DData rb{};
        rb.bodyType = 1; // Dynamic
        rb.mass = 2.0f;
        rb.gravityScale = 1.0f;
        rb.restitution = 0.3f;
        crate.rigidBody3D = rb;

        AudioSourceData as{};
        as.clipPath = "tone:440:0.6";
        as.volume = 0.75f;
        as.loop = true;
        as.playOnStart = true;
        as.spatial3D = true;
        as.maxDistance = 30.0f;
        crate.audioSource = as;
        crateId = crate.id;
    }

    std::uint64_t box2dId = 0u;
    {
        auto& box2d = doc.CreateEntity("Box2D");
        box2d.localTransform.position = {3.0f, 6.0f, 0.0f};
        Collision2DData c{};
        c.halfExtents = {0.5f, 0.5f};
        box2d.collision2D = c;
        RigidBody2DData rb{};
        rb.bodyType = 1; // Dynamic
        rb.mass = 1.5f;
        rb.gravityScale = 1.0f;
        box2d.rigidBody2D = rb;
        box2dId = box2d.id;
    }

    std::uint64_t receiverId = 0u;
    {
        auto& receiver = doc.CreateEntity("SignalTarget");
        receiver.scripts.push_back(ScriptComponentData{"Game::AutoSignalReceiver", true, {}});
        receiverId = receiver.id;
    }

    std::uint64_t emitterId = 0u;
    {
        auto& emitter = doc.CreateEntity("SignalEmitter");
        SignalConnectionData sc{};
        sc.sourceComponent = "";
        sc.signalName = "Ping";
        sc.targetEntityId = receiverId;
        sc.targetComponent = "Game::AutoSignalReceiver";
        sc.targetMethod = "OnPing";
        emitter.signals.push_back(sc);
        emitterId = emitter.id;
    }

    // Round-trip through .ascene serialization to verify full SceneDocument -> EngineWorld contract
    const std::string asceneText = doc.SerializeToText();
    SceneDocument parsedDoc;
    std::string parseErr;
    CHECK(parsedDoc.ParseFromText(asceneText, &parseErr));
    CHECK(parseErr.empty());

    EngineWorld world;
    std::string initErr;
    CHECK(world.InitializeFromProgram(gameProgram, parsedDoc, realscript::game::SceneExecutionMode::Play, nullptr, &initErr));
    CHECK(initErr.empty());

    // Verify AudioListenerData auto-wiring (position + master volume)
    CHECK(std::fabs(world.Audio().GetBusVolume(AudioBus::Master) - 0.65f) < 1e-4f);
    CHECK(std::fabs(world.Audio().Listener().position.x - 1.0f) < 1e-2f);
    CHECK(std::fabs(world.Audio().Listener().position.y - 2.0f) < 1e-2f);
    CHECK(std::fabs(world.Audio().Listener().position.z - 3.0f) < 1e-2f);

    // Verify AudioSourceData auto-wiring (playOnStart spawned active voice)
    CHECK(world.Audio().ActiveVoiceCount() >= 1u);

    // Verify RigidBody3DData & RigidBody2DData auto-wiring
    const auto* floorBody = world.Physics().FindBody3D(floorId);
    const auto* crateBody = world.Physics().FindBody3D(crateId);
    const auto* box2dBody = world.Physics().FindBody2D(box2dId);
    CHECK(floorBody != nullptr && floorBody->bodyType == RigidBodyType::Static);
    CHECK(crateBody != nullptr && crateBody->bodyType == RigidBodyType::Dynamic && std::fabs(crateBody->mass - 2.0) < 1e-4);
    CHECK(box2dBody != nullptr && box2dBody->bodyType == RigidBodyType::Dynamic && std::fabs(box2dBody->mass - 1.5) < 1e-4);

    // Move listener entity and step 30 play frames -> verify physics gravity & dynamic listener sync
    CHECK(world.SetLiveTransformProperty(listenerId, "Position.X", ScenePropertyValue(4.0)));
    for (int f = 0; f < 30; ++f) {
        world.StepPlayFrame(1.0 / 60.0);
    }
    CHECK(std::fabs(world.Audio().Listener().position.x - 4.0f) < 0.05f);
    const auto* crateAfter = world.Physics().FindBody3D(crateId);
    const auto* box2dAfter = world.Physics().FindBody2D(box2dId);
    CHECK(crateAfter != nullptr && crateAfter->position.y < 4.5);
    CHECK(box2dAfter != nullptr && box2dAfter->position.y < 5.5);

    // Verify SignalConnectionData auto-wiring -> invoking Game::AutoSignalReceiver::OnPing
    CHECK(world.EmitSceneSignal(emitterId, "Ping") == 1u);
    ScenePropertyValue pingVal{};
    CHECK(world.ReadLiveScriptProperty(receiverId, "Game::AutoSignalReceiver", "PingCount", pingVal));
    const auto* pingPtr = std::get_if<std::int64_t>(&pingVal.data);
    CHECK(pingPtr != nullptr && *pingPtr == 1);
}

#if defined(AERO_ENGINE_HAS_GAMEPACK_BRIDGE)
void TestAeroGui2GamePackBridgeZeroRtti() {
    using namespace aero_engine;

    realscript::game::GameApi api = realscript::game::createIsolatedGameApi();
    RegisterEngineScriptBindings(api);
    realscript::runtime::RuntimeError linkErr{};
    auto linkedImage = realscript::runtime::ProgramImage::link(
        std::vector<realscript::bytecode::Module>{}, linkErr, false);
    CHECK(linkedImage.has_value());
    auto emptyImg = std::make_shared<const realscript::runtime::ProgramImage>(std::move(*linkedImage));
    const auto gameProgram = realscript::game::GameProgram::fromProgramImage(
        emptyImg, api.bindings(), {}, api.heap(), api.nativeHandles());

    SceneDocument doc;
    doc.SetSceneName("HudBridgeTestScene");
    auto& ent = doc.CreateEntity("TrackedActor");
    ent.localTransform.position = {1.0f, 2.0f, 3.0f};

    EngineWorld world;
    std::string initErr;
    CHECK(world.InitializeFromProgram(gameProgram, doc, realscript::game::SceneExecutionMode::Play, nullptr, &initErr));
    CHECK(initErr.empty());

    aero::ViewConfig vcfg{};
    vcfg.viewportWidth = 320u;
    vcfg.viewportHeight = 180u;
    std::unique_ptr<aero::IView> hudView = aero::CreateView(vcfg);
    CHECK(hudView != nullptr);

    aero::VisualWorld& vw = hudView->World();
    const aero::VisualNodeId rootNode = vw.CreateNode(aero::VisualKind::Box);
    vw.SetRoot(rootNode);
    const aero::VisualNodeId barNode = vw.CreateNode(aero::VisualKind::Box);
    vw.AddChild(rootNode, barNode);

    CHECK(world.BindHudView(*hudView));
    CHECK(world.HudBridge() != nullptr && world.HudBridge()->IsBound());
    CHECK(world.HudBridge()->BoundView() == hudView.get());
    CHECK(world.HudBridge()->BoundScene() == world.SceneRuntime());

    // Track-B zero-allocation float column flushed during EngineWorld::StepPlayFrame
    float anchorX[2] = {128.5f, 256.0f};
    CHECK(world.HudBridge()->BindVisualTrackB(barNode, aero::VisualAnimProp::TranslateX, anchorX, 0u, 2u));

    const std::uint64_t physHashBefore = world.PhysicsStateHash();
    world.StepPlayFrame(1.0 / 60.0);
    hudView->Update(1.0 / 60.0);
    CHECK(std::fabs(vw.GetNode(barNode)->transform2D.tx - 128.5f) < 1e-3f);

    anchorX[0] = 312.25f;
    world.StepPlayFrame(1.0 / 60.0);
    CHECK(std::fabs(vw.GetNode(barNode)->transform2D.tx - 312.25f) < 1e-3f);
    CHECK(world.PhysicsStateHash() == physHashBefore);

    world.UnbindHudView();
    CHECK(world.HudBridge() == nullptr);
    world.Shutdown();
}
#endif

void TestBox2DJoltOggQoaAnd2DProductionSuite() {
    using namespace aero_engine;
    using realscript::semantic::PrimitiveType;

    // 1. Box2D v3.1 Industrial 2D Backend + Merged Tilemap2D Strips + CharacterBody2D MoveAndSlide2D
    {
        DeterministicPhysicsWorld phys;
        phys.SetBackend2D(PhysicsBackend2DKind::Box2D);
        CHECK(phys.Backend2DKind() == PhysicsBackend2DKind::Box2D);
        CHECK(phys.Backend2DName() == "Box2D v3.1");
        phys.SetGravity2D({0.0, -9.81});

        RigidBodySpec2D floor2D{};
        floor2D.bodyType = RigidBodyType::Static;
        floor2D.position = {0.0, 0.0};
        floor2D.halfExtents = {12.0, 0.5};
        floor2D.restitution = 0.2;
        phys.SetBody2D(10u, floor2D);

        RigidBodySpec2D ball2D{};
        ball2D.bodyType = RigidBodyType::Dynamic;
        ball2D.mass = 1.5;
        ball2D.restitution = 0.7;
        ball2D.position = {0.0, 3.0};
        ball2D.radius = 0.5;
        ball2D.isCircle = true;
        phys.SetBody2D(11u, ball2D);

        RigidBodySpec2D sensor2D{};
        sensor2D.bodyType = RigidBodyType::Static;
        sensor2D.position = {4.0, 2.0};
        sensor2D.halfExtents = {1.0, 1.0};
        sensor2D.isTrigger = true;
        phys.SetBody2D(12u, sensor2D);

        RigidBodySpec2D probe2D{};
        probe2D.bodyType = RigidBodyType::Dynamic;
        probe2D.gravityScale = 0.0;
        probe2D.position = {4.0, 2.0};
        probe2D.halfExtents = {0.25, 0.25};
        phys.SetBody2D(13u, probe2D);

        bool sawSensorTrigger = false;
        for (int i = 0; i < 60; ++i) {
            phys.Step2D(1.0 / 60.0);
            for (const auto& c : phys.Contacts2D()) {
                if (c.isTrigger && ((c.entityA == 12u && c.entityB == 13u) || (c.entityA == 13u && c.entityB == 12u))) {
                    sawSensorTrigger = true;
                }
            }
        }
        const auto* ballAfter = phys.FindBody2D(11u);
        CHECK(ballAfter != nullptr && ballAfter->position.y > 0.45 && ballAfter->position.y < 2.9);
        CHECK(sawSensorTrigger);

        const auto ray2D = phys.Raycast2D({0.0, 6.0}, {0.0, -1.0}, 10.0);
        CHECK(ray2D.has_value() && (ray2D->entity == 11u || ray2D->entity == 10u));

        // Clear rigidbody test fixtures before testing Tilemap2D strips + CharacterBody2D
        phys.Clear();

        // Tilemap2D greedy merged strips: 8 contiguous horizontal tiles -> 1 single strip (zero internal ghost seams)
        Tilemap2D tm{};
        tm.width = 8;
        tm.height = 2;
        tm.tileSize = 1.0f;
        tm.collisionEnabled = true;
        tm.EnsureLayerCount(1);
        for (int tx = 0; tx < 8; ++tx) {
            tm.EffectiveLayerCells(0)[static_cast<std::size_t>(tx)] = 1;
        }
        tm.SyncLegacyCellsFromLayer0();

        std::vector<TileColliderStrip2D> strips;
        tm.BakeMergedColliderStrips(50u, FloatTransform3D{}, strips);
        CHECK(strips.size() == 1u);

        // Add a one-way platform strip above y = 3.0
        TileColliderStrip2D oneWayStrip{};
        oneWayStrip.ownerEntityId = 50u;
        oneWayStrip.minX = 0.0;
        oneWayStrip.maxX = 6.0;
        oneWayStrip.minY = 2.9;
        oneWayStrip.maxY = 3.0;
        oneWayStrip.layer = 1u;
        oneWayStrip.mask = 0xFFFFFFFFu;
        oneWayStrip.oneWay = true;
        strips.push_back(oneWayStrip);
        phys.SetTilemapStrips2D(50u, strips);

        RigidBodySpec2D hero{};
        hero.bodyType = RigidBodyType::Kinematic;
        hero.position = {1.0, 1.55};
        hero.halfExtents = {0.35, 0.5};
        phys.SetBody2D(60u, hero);

        CharacterSlideSettings2D slideCfg{};
        slideCfg.maxSlopeAngleDeg = 46.0;
        slideCfg.floorSnapLength = 0.2;
        slideCfg.oneWayCollision = true;

        bool wasOnFloor = false;
        CharacterSlideResult2D lastSlide{};
        for (int i = 0; i < 30; ++i) {
            lastSlide = phys.MoveAndSlide2D(60u, {6.0, -4.0}, 1.0 / 60.0, wasOnFloor, slideCfg);
            wasOnFloor = lastSlide.isOnFloor;
        }
        CHECK(lastSlide.isOnFloor);
        CHECK(lastSlide.posX > 3.5);

        // Jump UP through the one-way platform (y = 2.9..3.0) without ceiling block
        phys.SetBody2DPosition(60u, {3.0, 2.2});
        for (int i = 0; i < 20; ++i) {
            lastSlide = phys.MoveAndSlide2D(60u, {0.0, 10.0}, 1.0 / 60.0, false, slideCfg);
        }
        CHECK(lastSlide.posY > 3.7);

        // Fall DOWN onto the one-way platform and land cleanly on top
        wasOnFloor = false;
        for (int i = 0; i < 35; ++i) {
            lastSlide = phys.MoveAndSlide2D(60u, {0.0, -6.0}, 1.0 / 60.0, wasOnFloor, slideCfg);
            wasOnFloor = lastSlide.isOnFloor;
        }
        CHECK(lastSlide.isOnFloor);
        CHECK(lastSlide.posY >= 3.45 && lastSlide.posY <= 3.65);
    }

    // 2. Jolt Physics Industrial /GR- 3D Backend
    {
        DeterministicPhysicsWorld phys;
        phys.SetBackend3D(PhysicsBackend3DKind::Jolt);
        CHECK(phys.Backend3DKind() == PhysicsBackend3DKind::Jolt);
        CHECK(phys.Backend3DName() == "Jolt Physics");
        phys.SetGravity3D({0.0, -9.81, 0.0});

        RigidBodySpec3D floor3D{};
        floor3D.bodyType = RigidBodyType::Static;
        floor3D.position = {0.0, -0.5, 0.0};
        floor3D.halfExtents = {12.0, 0.5, 12.0};
        phys.SetBody3D(100u, floor3D);

        RigidBodySpec3D crate3D{};
        crate3D.bodyType = RigidBodyType::Dynamic;
        crate3D.mass = 2.0;
        crate3D.restitution = 0.15;
        crate3D.position = {0.0, 4.0, 0.0};
        crate3D.halfExtents = {0.5, 0.5, 0.5};
        phys.SetBody3D(101u, crate3D);

        for (int i = 0; i < 90; ++i) {
            phys.Step3D(1.0 / 60.0);
        }
        const auto* crateLanded = phys.FindBody3D(101u);
        CHECK(crateLanded != nullptr && crateLanded->position.y > 0.35 && crateLanded->position.y < 1.2);

        CHECK(phys.AddImpulse3D(101u, {10.0, 0.0, 0.0}));
        for (int i = 0; i < 20; ++i) {
            phys.Step3D(1.0 / 60.0);
        }
        const auto* cratePushed = phys.FindBody3D(101u);
        CHECK(cratePushed != nullptr && cratePushed->position.x > 0.25);

        const auto hit3D = phys.Raycast3D({cratePushed->position.x, 5.0, 0.0}, {0.0, -1.0, 0.0}, 12.0);
        CHECK(hit3D.has_value() && (hit3D->entity == 101u || hit3D->entity == 100u));

        const auto sphereHits = phys.OverlapSphere3D(cratePushed->position, 1.0);
        bool foundCrateInSphere = false;
        for (const std::uint64_t id : sphereHits) {
            if (id == 101u) foundCrateInSphere = true;
        }
        CHECK(foundCrateInSphere);
    }

    // 3. Ogg Vorbis (<64KB Ring-Buffered Streaming) + QOA Codec + BGM Ducking + WASAPI Backend
    {
        const std::size_t sampleFrames = 22050u;
        std::vector<float> stereoSine(sampleFrames * 2u, 0.0f);
        for (std::size_t i = 0; i < sampleFrames; ++i) {
            const float s = 0.65f * std::sin(2.0f * 3.14159265f * 440.0f * static_cast<float>(i) / 44100.0f);
            stereoSine[i * 2u + 0u] = s;
            stereoSine[i * 2u + 1u] = s;
        }

        const std::vector<std::uint8_t> oggBytes =
            AudioEngine::EncodeOggVorbis(stereoSine.data(), sampleFrames, 2u, 44100u, 0.5f);
        CHECK(oggBytes.size() > 64u);

        AudioEngine audio;
        CHECK(audio.Initialize(44100u, /*enableHardwareOutput=*/false));
        audio.SetBgmDucking(true, 0.25f);

        AudioPlayOptions bgmOpts{};
        bgmOpts.bus = AudioBus::BGM;
        bgmOpts.volume = 0.9f;
        bgmOpts.loop = true;
        const AudioVoiceId streamVoice = audio.PlayStreamingOggMemory(oggBytes, bgmOpts);
        CHECK(streamVoice != 0u);

        std::vector<float> mixUnducked(2048u * 2u, 0.0f);
        audio.MixBlock(mixUnducked.data(), 2048u);
        const double rmsUnducked = ComputeChannelRms(mixUnducked, 0u);
        CHECK(rmsUnducked > 0.05);

        // Trigger Voice bus -> BGM envelope ducks smoothly down toward 0.25x
        CHECK(audio.GenerateToneClip("quiet_voice", 300.0f, 1.0f, 44100u, 0.02f));
        AudioPlayOptions voiceOpts{};
        voiceOpts.bus = AudioBus::Voice;
        voiceOpts.volume = 0.05f;
        CHECK(audio.Play("quiet_voice", voiceOpts) != 0u);

        std::vector<float> mixDucked(4096u * 2u, 0.0f);
        audio.MixBlock(mixDucked.data(), 4096u);
        audio.MixBlock(mixDucked.data(), 4096u);
        const double rmsDucked = ComputeChannelRms(mixDucked, 0u);
        CHECK(rmsDucked < rmsUnducked * 0.65);

        // QOA lossy ADPCM round-trip
        const std::vector<std::uint8_t> qoaBytes =
            AudioEngine::EncodeQoaPcm16(stereoSine.data(), 4096u, 2u, 44100u);
        CHECK(!qoaBytes.empty());
        std::string qoaErr;
        CHECK(audio.LoadQoaFromMemory(qoaBytes.data(), qoaBytes.size(), "qoa_sfx", &qoaErr));
        CHECK(qoaErr.empty());
        const AudioClip* qoaClip = audio.FindClip("qoa_sfx");
        CHECK(qoaClip != nullptr && qoaClip->FrameCount() >= 4000u);

        // WASAPI low-latency backend clean construction & teardown
        auto wasapiBackend = CreateAudioBackend(AudioBackendKind::Wasapi);
        CHECK(wasapiBackend != nullptr);
        wasapiBackend->Stop();
        audio.Shutdown();
    }

    // 4. SpriteBatch2D: 2,048 dynamic quads + 9-slice quad + PointLight2D merged into 1 DrawCall
    {
        LightRhiTarget rhi;
        CHECK(rhi.Initialize(128u, 128u, /*preferOpenGlFbo=*/false));
        std::uint8_t whiteTex[4u * 4u * 4u];
        std::memset(whiteTex, 255, sizeof(whiteTex));
        const RhiTextureHandle sharedTex = rhi.UploadTexture2D(4u, 4u, whiteTex, false, false);
        CHECK(sharedTex != kInvalidRhiTexture);

        rhi.BeginFrame(0.05f, 0.05f, 0.08f, 0.05f, 0.05f, 0.08f);
        std::vector<PointLight2DInstance> lights2D{
            PointLight2DInstance{{0.0f, 0.0f, 1.5f}, {1.0f, 0.9f, 0.75f, 1.0f}, 2.0f, 8.0f}};

        SpriteBatch2D batch;
        batch.Begin(&lights2D);
        for (int i = 0; i < 2048; ++i) {
            SpriteQuad2DDesc q{};
            q.texture = sharedTex;
            q.size = {0.25f, 0.25f};
            q.sortingOrder = i % 4;
            q.ySort = true;
            q.lit2D = true;
            q.pickId = 1u;
            batch.SubmitQuad(q);
        }
        SpriteQuad2DDesc nineSlice{};
        nineSlice.texture = sharedTex;
        nineSlice.size = {2.0f, 2.0f};
        nineSlice.nineSliceBorders = {0.25f, 0.25f, 0.25f, 0.25f};
        nineSlice.sortingOrder = 2;
        nineSlice.pickId = 1u;
        batch.SubmitQuad(nineSlice);

        const std::uint32_t drawCalls =
            batch.Flush(rhi, FloatMat4::Identity(), RhiDirectionalLight{}, {0.0f, 0.0f, 5.0f});
        CHECK(drawCalls >= 1u && drawCalls <= 12u);
        CHECK(batch.LastSubmittedVertices() == (2048u + 9u) * 4u);

        // Without per-quad spatial point-light attenuation, all 2,057 quads merge into 1 single DrawCall!
        batch.Begin(nullptr);
        for (int i = 0; i < 2048; ++i) {
            SpriteQuad2DDesc q{};
            q.texture = sharedTex;
            q.size = {0.25f, 0.25f};
            q.sortingOrder = i % 4;
            q.ySort = true;
            q.lit2D = false;
            q.pickId = 1u;
            batch.SubmitQuad(q);
        }
        nineSlice.lit2D = false;
        batch.SubmitQuad(nineSlice);
        const std::uint32_t unlitDrawCalls =
            batch.Flush(rhi, FloatMat4::Identity(), RhiDirectionalLight{}, {0.0f, 0.0f, 5.0f});
        CHECK(unlitDrawCalls == 1u);
        rhi.Shutdown();
    }

    // 5. Tilemap2D AutoTile (4-bit & 8-bit Wang) + .amob MotionScene Bone Hitbox -> OnHitboxEnter
    {
        Tilemap2D autoTm{};
        autoTm.width = 4;
        autoTm.height = 4;
        autoTm.autoTileEnabled = true;
        autoTm.EnsureLayerCount(1);
        autoTm.PaintAutoTile(0, 1, 1, 1);
        autoTm.PaintAutoTile(0, 2, 1, 1);
        autoTm.PaintAutoTile(0, 1, 2, 1);
        CHECK(autoTm.Compute4BitNeighborMask(0, 1, 1) != 0);
        CHECK(autoTm.Compute8BitWangMask(0, 1, 1) != 0);

        const int patchCells[4] = {2, 2, 2, 2};
        CHECK(autoTm.ApplyChunkPatch(0, 0, 0, 2, patchCells, 4u));

        // Build an in-memory zero-copy MotionDocumentView with a Bone-driven Hitbox (role=0)
        const char kStringPool[] = "CombatActor\0SwordBone\0SlashBox";
        aero::motion::MotionArtboardDef ab{};
        ab.name = {0u, 11u, aero::motion::HashMotionName64("CombatActor")};
        ab.width = 100.0f;
        ab.height = 100.0f;
        ab.nodesRange = {0u, 1u};

        aero::motion::MotionNodeDef bone{};
        bone.name = {12u, 9u, aero::motion::HashMotionName64("SwordBone")};
        bone.kind = aero::motion::MotionNodeKind::Bone;
        bone.x = 50.0f;
        bone.y = 50.0f;
        bone.scaleX = 1.0f;
        bone.scaleY = 1.0f;

        aero::motion::MotionColliderDef hitbox{};
        hitbox.name = {22u, 8u, aero::motion::HashMotionName64("SlashBox")};
        hitbox.boneNodeIdx = 0u;
        hitbox.shape = aero::motion::MotionColliderShape::Aabb;
        hitbox.role = 0u; // Hitbox
        hitbox.layerMask = 1u;
        hitbox.halfW = 40.0f;
        hitbox.halfH = 40.0f;

        aero::motion::MotionDocumentView amobView{};
        amobView.irLayoutHash64 = aero::motion::ComputeMotionIrLayoutHash64();
        amobView.stringPool = aero::motion::ConstSpan<char>(kStringPool, sizeof(kStringPool) - 1u);
        amobView.artboards = aero::motion::ConstSpan<aero::motion::MotionArtboardDef>(&ab, 1u);
        amobView.nodes = aero::motion::ConstSpan<aero::motion::MotionNodeDef>(&bone, 1u);
        amobView.colliders = aero::motion::ConstSpan<aero::motion::MotionColliderDef>(&hitbox, 1u);

        auto amobOwner = std::make_shared<aero::motion::MotionDocumentOwner>();
        amobOwner->AssignExternalView(reinterpret_cast<const std::uint8_t*>(&ab), sizeof(ab), amobView);
        CHECK(amobOwner->Valid());

        // Build Game::HitboxObserver(long HitTarget) receiving OnHitboxEnter(long otherId)
        realscript::game::GameApi api = realscript::game::createIsolatedGameApi();
        RegisterEngineScriptBindings(api);
        BytecodeBuilder b("Game");
        realscript::semantic::FieldSymbol hitField{};
        hitField.index = 0u;
        hitField.name = "HitTarget";
        hitField.type = PrimitiveType::Long;
        realscript::semantic::TypeSymbol obsType{};
        obsType.moduleName = "Game";
        obsType.name = "HitboxObserver";
        obsType.kind = realscript::semantic::TypeKind::Class;
        obsType.id = realscript::semantic::stableTypeId("Game::HitboxObserver");
        obsType.fields = {hitField};
        b.mod.types.push_back(obsType);

        {
            FnEmitter em(
                b.nextSymId++,
                "HitboxObserver.OnHitboxEnter",
                PrimitiveType::Void,
                {PrimitiveType::Object, PrimitiveType::Long},
                {obsType.id, 0u});
            const auto rThis = em.LoadParam(0u, PrimitiveType::Object, obsType.id);
            const auto rOther = em.LoadParam(1u, PrimitiveType::Long, 0u);
            em.StoreField(rThis, 0u, 0u, rOther);
            b.mod.functions.push_back(em.FinishVoid());
        }

        realscript::runtime::RuntimeError linkErr{};
        auto linked = realscript::runtime::ProgramImage::link({b.mod}, linkErr, true);
        CHECK(linked.has_value());
        if (linked.has_value()) {
            auto progImg = std::make_shared<const realscript::runtime::ProgramImage>(std::move(*linked));
            const auto gameProgram = realscript::game::GameProgram::fromProgramImage(
                progImg, api.bindings(), {}, api.heap(), api.nativeHandles());

            SceneDocument combatDoc;
            combatDoc.SetSceneName("MotionHitboxScene");
            auto& attacker = combatDoc.CreateEntity("Attacker");
            attacker.localTransform.position = {0.0f, 0.0f, 0.0f};
            MotionSceneData ms{};
            ms.sourcePath = "mem://slash_actor.amob";
            ms.pixelsPerUnit = 100.0f;
            ms.syncHitboxesToPhysics = true;
            attacker.motionScene = ms;
            attacker.scripts.push_back(ScriptComponentData{"Game::HitboxObserver", true, {}});
            const std::uint64_t attackerId = attacker.id;

            auto& dummy = combatDoc.CreateEntity("DummyTarget");
            dummy.localTransform.position = {0.0f, 0.0f, 0.0f};
            Collision2DData dc{};
            dc.halfExtents = {0.5f, 0.5f};
            dc.layerMask = 1u;
            dummy.collision2D = dc;
            RigidBody2DData drb{};
            drb.bodyType = 0;
            dummy.rigidBody2D = drb;
            const std::uint64_t dummyId = dummy.id;

            EngineWorld world;
            world.RegisterMotionDocumentMemory("mem://slash_actor.amob", amobOwner);
            std::string initErr;
            CHECK(world.InitializeFromProgram(gameProgram, combatDoc, realscript::game::SceneExecutionMode::Play, nullptr, &initErr));
            CHECK(initErr.empty());

            world.StepPlayFrame(1.0 / 60.0);

            ScenePropertyValue hitVal{};
            CHECK(world.ReadLiveScriptProperty(attackerId, "Game::HitboxObserver", "HitTarget", hitVal));
            const auto* hitIdPtr = std::get_if<std::int64_t>(&hitVal.data);
            CHECK(hitIdPtr != nullptr && *hitIdPtr == static_cast<std::int64_t>(dummyId));

            // Also verify ExportLiveSceneDocument captures live transforms cleanly
            CHECK(world.SetLiveEntityProperty(dummyId, "Transform/Position.X", ScenePropertyValue(9.25)));
            const SceneDocument exported = world.ExportLiveSceneDocument("ExportedPieScene");
            const auto* expDummy = exported.FindEntity(dummyId);
            CHECK(expDummy != nullptr && std::fabs(expDummy->localTransform.position.x - 9.25f) < 0.05f);
            world.Shutdown();
        }
    }
}

void TestM4RenderingSkinningCharacter3DAndNavMesh() {
    using namespace aero_engine;

    // 1. Build an in-memory 2-bone rigged & animated GLB v2 asset (Idle + Wave clips)
    std::vector<std::uint8_t> bin(336u, 0u);
    auto writeFloats = [&](std::size_t off, const float* vals, std::size_t count) {
        std::memcpy(bin.data() + off, vals, count * sizeof(float));
    };
    const float posData[9] = {-0.5f, 0.8f, 0.0f, 0.5f, 0.8f, 0.0f, 0.0f, 1.6f, 0.0f};
    const float nrmData[9] = {0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f};
    const std::uint16_t jntData[12] = {1u, 0u, 0u, 0u, 1u, 0u, 0u, 0u, 1u, 0u, 0u, 0u};
    const float wgtData[12] = {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f};
    const std::uint16_t idxData[4] = {0u, 1u, 2u, 0u};
    float ibmData[32] = {};
    ibmData[0] = ibmData[5] = ibmData[10] = ibmData[15] = 1.0f;
    // Joint 1 rest position is (0, 1, 0), so its column-major inverseBindMatrix has translation (0, -1, 0) in col 3
    ibmData[16 + 0] = ibmData[16 + 5] = ibmData[16 + 10] = ibmData[16 + 15] = 1.0f;
    ibmData[16 + 13] = -1.0f;
    const float animTimes[2] = {0.0f, 1.0f};
    const float animIdleTrans[6] = {0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f};
    const float animWaveTrans[6] = {0.0f, 1.0f, 0.0f, 3.0f, 2.0f, 0.0f};

    writeFloats(0u, posData, 9u);                           // [0..36)
    writeFloats(36u, nrmData, 9u);                          // [36..72)
    std::memcpy(bin.data() + 72u, jntData, sizeof(jntData));// [72..96)
    writeFloats(96u, wgtData, 12u);                         // [96..144)
    std::memcpy(bin.data() + 144u, idxData, sizeof(idxData));// [144..152)
    writeFloats(152u, ibmData, 32u);                        // [152..280)
    writeFloats(280u, animTimes, 2u);                       // [280..288)
    writeFloats(288u, animIdleTrans, 6u);                   // [288..312)
    writeFloats(312u, animWaveTrans, 6u);                   // [312..336)

    std::string gltfJson =
        "{"
        "\"asset\":{\"version\":\"2.0\"},"
        "\"buffers\":[{\"byteLength\":336}],"
        "\"bufferViews\":["
        "{\"buffer\":0,\"byteOffset\":0,\"byteLength\":36},"
        "{\"buffer\":0,\"byteOffset\":36,\"byteLength\":36},"
        "{\"buffer\":0,\"byteOffset\":72,\"byteLength\":24},"
        "{\"buffer\":0,\"byteOffset\":96,\"byteLength\":48},"
        "{\"buffer\":0,\"byteOffset\":144,\"byteLength\":6},"
        "{\"buffer\":0,\"byteOffset\":152,\"byteLength\":128},"
        "{\"buffer\":0,\"byteOffset\":280,\"byteLength\":8},"
        "{\"buffer\":0,\"byteOffset\":288,\"byteLength\":24},"
        "{\"buffer\":0,\"byteOffset\":312,\"byteLength\":24}"
        "],"
        "\"accessors\":["
        "{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"},"
        "{\"bufferView\":1,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"},"
        "{\"bufferView\":2,\"componentType\":5123,\"count\":3,\"type\":\"VEC4\"},"
        "{\"bufferView\":3,\"componentType\":5126,\"count\":3,\"type\":\"VEC4\"},"
        "{\"bufferView\":4,\"componentType\":5123,\"count\":3,\"type\":\"SCALAR\"},"
        "{\"bufferView\":5,\"componentType\":5126,\"count\":2,\"type\":\"MAT4\"},"
        "{\"bufferView\":6,\"componentType\":5126,\"count\":2,\"type\":\"SCALAR\"},"
        "{\"bufferView\":7,\"componentType\":5126,\"count\":2,\"type\":\"VEC3\"},"
        "{\"bufferView\":8,\"componentType\":5126,\"count\":2,\"type\":\"VEC3\"}"
        "],"
        "\"meshes\":[{\"name\":\"HeroSkinnedMesh\",\"primitives\":[{\"attributes\":{\"POSITION\":0,\"NORMAL\":1,\"JOINTS_0\":2,\"WEIGHTS_0\":3},\"indices\":4}]}],"
        "\"nodes\":["
        "{\"name\":\"RootBone\",\"children\":[1],\"translation\":[0,0,0]},"
        "{\"name\":\"HandBone\",\"translation\":[0,1,0]},"
        "{\"name\":\"SkinnedActor\",\"mesh\":0,\"skin\":0}"
        "],"
        "\"skins\":[{\"name\":\"HeroRig\",\"joints\":[0,1],\"inverseBindMatrices\":5}],"
        "\"animations\":["
        "{\"name\":\"Idle\",\"samplers\":[{\"input\":6,\"output\":7,\"interpolation\":\"LINEAR\"}],\"channels\":[{\"sampler\":0,\"target\":{\"node\":1,\"path\":\"translation\"}}]},"
        "{\"name\":\"Wave\",\"samplers\":[{\"input\":6,\"output\":8,\"interpolation\":\"LINEAR\"}],\"channels\":[{\"sampler\":0,\"target\":{\"node\":1,\"path\":\"translation\"}}]}"
        "]"
        "}";
    while ((gltfJson.size() % 4u) != 0u) gltfJson.push_back(' ');

    std::vector<std::uint8_t> glbBytes;
    const std::uint32_t magic = 0x46546C67u;
    const std::uint32_t version = 2u;
    const std::uint32_t totalLen = static_cast<std::uint32_t>(12u + 8u + gltfJson.size() + 8u + bin.size());
    const std::uint32_t jsonLen = static_cast<std::uint32_t>(gltfJson.size());
    const std::uint32_t jsonType = 0x4E4F534Au;
    const std::uint32_t binLen = static_cast<std::uint32_t>(bin.size());
    const std::uint32_t binType = 0x004E4942u;
    glbBytes.resize(totalLen);
    std::memcpy(glbBytes.data() + 0u, &magic, 4u);
    std::memcpy(glbBytes.data() + 4u, &version, 4u);
    std::memcpy(glbBytes.data() + 8u, &totalLen, 4u);
    std::memcpy(glbBytes.data() + 12u, &jsonLen, 4u);
    std::memcpy(glbBytes.data() + 16u, &jsonType, 4u);
    std::memcpy(glbBytes.data() + 20u, gltfJson.data(), gltfJson.size());
    const std::size_t binHdrOff = 20u + gltfJson.size();
    std::memcpy(glbBytes.data() + binHdrOff, &binLen, 4u);
    std::memcpy(glbBytes.data() + binHdrOff + 4u, &binType, 4u);
    std::memcpy(glbBytes.data() + binHdrOff + 8u, bin.data(), bin.size());

    const auto tempDir = std::filesystem::temp_directory_path() / "aero_m4_tests";
    std::error_code ec;
    std::filesystem::create_directories(tempDir, ec);
    const auto glbPath = tempDir / "hero_rig.glb";
    {
        std::ofstream out(glbPath, std::ios::binary);
        out.write(reinterpret_cast<const char*>(glbBytes.data()), static_cast<std::streamsize>(glbBytes.size()));
    }

    GltfSceneAsset parsedRig{};
    std::string gltfErr;
    CHECK(GltfLoader::LoadFromFile(glbPath, parsedRig, &gltfErr));
    CHECK(parsedRig.skins.size() == 1u);
    CHECK(parsedRig.animations.size() == 2u);
    CHECK(!parsedRig.meshes.empty() && parsedRig.meshes[0].IsSkinned());
    CHECK(parsedRig.meshes[0].tangents.size() == 3u);

    // 2. Render 3D scene with 2-Cascade CSM, Split-Sum IBL chrome sphere, StylizedToon cube, Skinned GLB & HDR Bloom/SSAO/FXAA
    {
        SceneDocument renderDoc;
        auto& envEnt = renderDoc.CreateEntity("Env");
        WorldEnvironment we{};
        we.skyTop = {0.18f, 0.36f, 0.72f, 1.0f};
        we.skyHorizon = {0.55f, 0.68f, 0.88f, 1.0f};
        we.groundColor = {0.12f, 0.14f, 0.16f, 1.0f};
        we.iblIntensity = 1.5f;
        we.enableBloom = true;
        we.bloomThreshold = 0.95f;
        we.bloomIntensity = 0.35f;
        we.enableSsao = true;
        we.ssaoIntensity = 0.50f;
        we.enableFxaa = true;
        envEnt.worldEnvironment = we;

        auto& sunEnt = renderDoc.CreateEntity("Sun");
        DirectionalLight3D sun{};
        sun.intensity = 1.4f;
        sun.castShadows = true;
        sun.csmCascades = 2;
        sun.shadowOrthoExtent = 20.0f;
        sunEnt.dirLight3D = sun;

        const FloatVec3 chromePos{-1.8f, 1.0f, 0.0f};
        std::uint64_t chromeId = 0u;
        {
            auto& chrome = renderDoc.CreateEntity("ChromeSphere");
            chrome.localTransform.position = chromePos;
            MeshRenderer3D cmr{};
            cmr.primitive = MeshPrimitiveKind::Sphere;
            cmr.albedo = {0.95f, 0.96f, 0.98f, 1.0f};
            cmr.metallic = 1.0f;
            cmr.roughness = 0.08f;
            chrome.mesh3D = cmr;
            chromeId = chrome.id;
        }

        auto& toon = renderDoc.CreateEntity("ToonCube");
        toon.localTransform.position = {1.8f, 1.0f, 0.0f};
        MeshRenderer3D tmr{};
        tmr.primitive = MeshPrimitiveKind::Cube;
        tmr.albedo = {0.92f, 0.34f, 0.24f, 1.0f};
        tmr.stylizedToon = true;
        tmr.toonSteps = 3.0f;
        tmr.rimStrength = 0.45f;
        toon.mesh3D = tmr;

        auto& hero = renderDoc.CreateEntity("SkinnedHero");
        MeshRenderer3D hmr{};
        hmr.primitive = MeshPrimitiveKind::ExternalGltf;
        hmr.meshPath = "hero_rig.glb";
        hero.mesh3D = hmr;
        Animator3DData anim{};
        anim.clipName = "Wave";
        anim.speed = 1.0f;
        anim.playing = true;
        hero.animator3D = anim;

        ViewportCamera cam{};
        cam.projection = CameraProjectionKind::Perspective3D;
        cam.position = {0.0f, 1.6f, 6.0f};
        cam.target = {0.0f, 1.1f, 0.0f};

        WorldRenderer renderer;
        WorldRenderOptions opts{};
        opts.assetRootDir = tempDir;
        opts.elapsedTimeSec = 0.5f;
        opts.enableShadows = true;
        opts.drawWorldGrid = false;

        LightRhiTarget swRhi;
        CHECK(swRhi.Initialize(240u, 180u, false));
        renderer.RenderDocument(swRhi, renderDoc, cam, opts);
        CHECK(swRhi.ShadowCascadeCount() == 2u);
        float sx = 0.0f, sy = 0.0f;
        CHECK(renderer.ProjectWorldToScreen(chromePos, cam, 240u, 180u, sx, sy));
        const std::size_t cPix = (static_cast<std::size_t>(sy) * 240u + static_cast<std::size_t>(sx)) * 4u;
        // Metallic=1.0 sphere reflects bright sky IBL instead of black!
        CHECK(swRhi.ColorPixels()[cPix + 2] > 60u);

#ifdef _WIN32
        LightRhiTarget d3dRhi;
        if (d3dRhi.InitializeD3D11(240u, 180u)) {
            renderer.RenderDocument(d3dRhi, renderDoc, cam, opts);
            CHECK(d3dRhi.ShadowCascadeCount() == 2u);
            std::vector<std::uint8_t> d3dPx;
            CHECK(d3dRhi.ReadbackColorRgba(d3dPx));
            CHECK(d3dPx[cPix + 2] > 60u);
            CHECK(d3dRhi.PickEntityAt(static_cast<std::uint32_t>(sx), static_cast<std::uint32_t>(sy)) == chromeId);
        }
#endif
    }

    // 3. EngineWorld Animator3D CrossFade + Bone Socket + CharacterBody3D Stair/Slope + NavMesh3D/NavAgent3D
    for (int backendIdx = 0; backendIdx < 2; ++backendIdx) {
        realscript::game::GameApi api = realscript::game::createIsolatedGameApi();
        RegisterEngineScriptBindings(api);
        BytecodeBuilder b("Game");
        realscript::runtime::RuntimeError linkErr{};
        auto linked = realscript::runtime::ProgramImage::link({b.mod}, linkErr, true);
        CHECK(linked.has_value());
        if (!linked.has_value()) continue;
        auto progImg = std::make_shared<const realscript::runtime::ProgramImage>(std::move(*linked));
        const auto gameProgram = realscript::game::GameProgram::fromProgramImage(
            progImg, api.bindings(), {}, api.heap(), api.nativeHandles());

        SceneDocument worldDoc;
        auto& floor = worldDoc.CreateEntity("MainFloor");
        floor.localTransform.position = {0.0f, -0.5f, 0.0f};
        Collider3DData fc{};
        fc.halfExtents = {12.0f, 0.5f, 12.0f};
        floor.collider3D = fc;

        // 0.22m stair platform spanning x in [1.0, 3.8] (climbable since stepHeight = 0.35m)
        {
            auto& stair = worldDoc.CreateEntity("StairStep");
            stair.localTransform.position = {2.4f, 0.11f, 0.0f};
            Collider3DData sc{};
            sc.halfExtents = {1.4f, 0.11f, 2.0f};
            stair.collider3D = sc;
        }

        // Tall obstacle wall blocking z in [-3..3] at x = 6.0 for NavMesh pathfinding
        {
            auto& wall = worldDoc.CreateEntity("ObstacleWall");
            wall.localTransform.position = {6.0f, 1.0f, 0.0f};
            Collider3DData wc{};
            wc.halfExtents = {0.5f, 1.0f, 3.0f};
            wall.collider3D = wc;
        }

        const std::uint64_t swordId = worldDoc.CreateEntity("SwordSocket").id;

        std::uint64_t playerId = 0u;
        {
            auto& player = worldDoc.CreateEntity("Player3D");
            player.localTransform.position = {0.0f, 0.90f, 0.0f};
            MeshRenderer3D pmr{};
            pmr.primitive = MeshPrimitiveKind::ExternalGltf;
            pmr.meshPath = "hero_rig.glb";
            player.mesh3D = pmr;
            CharacterBody3DData cb3{};
            cb3.radius = 0.35f;
            cb3.height = 1.80f;
            cb3.stepHeight = 0.35f;
            cb3.maxSlopeAngleDeg = 46.0f;
            player.characterBody3D = cb3;

            Animator3DData panim{};
            panim.clipName = "Idle";
            panim.playing = true;
            panim.loop = true;
            panim.attachBoneName = "HandBone";
            panim.attachChildEntityId = swordId;
            player.animator3D = panim;
            playerId = player.id;
        }

        std::uint64_t botId = 0u;
        {
            auto& navBot = worldDoc.CreateEntity("NavBot");
            navBot.localTransform.position = {4.2f, 0.0f, 0.0f};
            NavAgent3DData na{};
            na.targetPosition = {8.5f, 0.0f, 0.0f};
            na.moveSpeed = 6.0f;
            na.acceleration = 30.0f;
            na.stoppingDistance = 0.3f;
            na.enabled = true;
            navBot.navAgent3D = na;
            botId = navBot.id;
        }

        EngineWorld world;
        world.SetAssetRootDir(tempDir);
        world.Physics().SetBackend3D(backendIdx == 0 ? PhysicsBackend3DKind::Deterministic : PhysicsBackend3DKind::Jolt);
        std::string initErr;
        CHECK(world.InitializeFromProgram(gameProgram, worldDoc, realscript::game::SceneExecutionMode::Play, nullptr, &initErr));

        // Verify Animator3D CrossFade + Bone Socket world tracking
        CHECK(world.CrossFadeAnimation3D(playerId, "Wave", 0.20f, false));
        for (int f = 0; f < 60; ++f) {
            (void)world.MoveAndSlide3D(playerId, {3.0, -4.0, 0.0}, 1.0 / 60.0);
            world.StepPlayFrame(1.0 / 60.0);
        }

        const SceneDocument afterStep = world.ExportLiveSceneDocument("M4AfterStep");
        const auto* pAfter = afterStep.FindEntity(playerId);
        const auto* sAfter = afterStep.FindEntity(swordId);
        const auto* bAfter = afterStep.FindEntity(botId);
        CHECK(pAfter != nullptr && sAfter != nullptr && bAfter != nullptr);
        if (pAfter && sAfter && bAfter) {
            // Player climbed onto the 0.22m stair step (center Y rose above initial 0.90m)!
            CHECK(pAfter->localTransform.position.x > 1.2f);
            CHECK(pAfter->localTransform.position.y > 1.02f);
            CHECK(world.IsCharacterOnFloor3D(playerId));

            // SwordSocket tracked HandBone ("Wave" end offset +3.0 in X, +2.0 in Y relative to player)!
            CHECK(sAfter->localTransform.position.x > pAfter->localTransform.position.x + 2.2f);
            CHECK(sAfter->localTransform.position.y > pAfter->localTransform.position.y + 1.5f);

            // NavMesh3D baked walkable cells and routed around ObstacleWall at x=6.0!
            CHECK(world.ActiveNavMesh3D().WalkableCellCount() > 20u);
            std::vector<FloatVec3> pathWps;
            CHECK(world.FindNavPath3D({4.2f, 0.0f, 0.0f}, {8.5f, 0.0f, 0.0f}, pathWps));
            CHECK(pathWps.size() >= 3u); // Start -> detour corner(s) around wall -> Goal!

            // Step NavBot a bit more so it finishes rounding the wall to x > 7.5
            for (int f = 0; f < 90; ++f) {
                world.StepPlayFrame(1.0 / 60.0);
            }
            const SceneDocument finalSnap = world.ExportLiveSceneDocument("M4Final");
            const auto* bFinal = finalSnap.FindEntity(botId);
            CHECK(bFinal != nullptr && bFinal->localTransform.position.x > 7.5f);
        }
        world.Shutdown();
    }

    std::filesystem::remove_all(tempDir, ec);
}

void TestW13DSpringArmCapsulePhysicsMouseAndRealScriptSdk() {
    using namespace aero_engine;

    // 1. InputMap mouseButtons JSON binding + FeedMouseButton + FeedMouseDelta frame reset
    {
        InputMap imap;
        const std::string projJson =
            "{ \"inputActions\": ["
            "  { \"actionName\": \"Shoot\", \"keys\": [\"J\"], \"mouseButtons\": [\"Left\"] },"
            "  { \"actionName\": \"Slash\", \"keys\": [\"K\"], \"mouseButtons\": [\"Right\"] },"
            "  { \"actionName\": \"Ping\", \"keys\": [], \"mouseButtons\": [\"Middle\"] }"
            "] }";
        CHECK(imap.ApplyProjectJsonBindings(projJson));
        CHECK(!imap.IsActionPressed("Shoot"));
        imap.FeedMouseButton(0, true);
        imap.FeedMouseDelta(12.5, -6.25);
        CHECK(imap.IsActionPressed("Shoot"));
        CHECK(imap.IsActionJustPressed("Shoot"));
        CHECK(std::fabs(imap.GetMouseDeltaX() - 12.5) < 1e-6);
        CHECK(std::fabs(imap.GetMouseDeltaY() + 6.25) < 1e-6);
        imap.AdvanceFrame();
        CHECK(imap.IsActionPressed("Shoot"));
        CHECK(!imap.IsActionJustPressed("Shoot"));
        CHECK(std::fabs(imap.GetMouseDeltaX()) < 1e-9);
        CHECK(std::fabs(imap.GetMouseDeltaY()) < 1e-9);
        imap.FeedMouseButton(0, false);
        CHECK(imap.IsActionJustReleased("Shoot"));
    }

    // 2. Capsule & Sphere Collider3D + 3D SpringArm wall pull-in across Deterministic & Jolt backends
    for (int backendIdx = 0; backendIdx < 2; ++backendIdx) {
        realscript::game::GameApi emptyApi = realscript::game::createIsolatedGameApi();
        RegisterEngineScriptBindings(emptyApi);
        BytecodeBuilder emptyBc("Game");
        realscript::runtime::RuntimeError linkErr{};
        auto linked = realscript::runtime::ProgramImage::link({emptyBc.mod}, linkErr, true);
        CHECK(linked.has_value());
        if (!linked.has_value()) continue;
        auto progImg = std::make_shared<const realscript::runtime::ProgramImage>(std::move(*linked));
        const auto emptyProg = realscript::game::GameProgram::fromProgramImage(
            progImg, emptyApi.bindings(), {}, emptyApi.heap(), emptyApi.nativeHandles());

        SceneDocument doc;
        doc.SetSceneName("SpringArmAndCapsuleScene");

        auto& hero = doc.CreateEntity("HeroTarget", 0u, 1u);
        hero.localTransform.position = {0.0f, 1.0f, 0.0f};
        Collider3DData hCol{};
        hCol.shapeKind = 2; // Capsule
        hCol.halfExtents = {0.4f, 0.9f, 0.4f};
        hero.collider3D = hCol;
        RigidBody3DData hRb{};
        hRb.bodyType = 2; // Kinematic
        hero.rigidBody3D = hRb;

        auto& camEnt = doc.CreateEntity("SpringCam", 0u, 2u);
        camEnt.localTransform.position = {0.0f, 2.6f, 8.0f};
        camEnt.localTransform.rotationEulerDeg = {0.0f, 0.0f, 0.0f}; // Looks -Z, so arm extends along +Z
        CameraComponent cam{};
        cam.projection = CameraProjectionKind::Perspective3D;
        cam.followTargetId = 1u;
        cam.armLength = 6.0f;
        cam.socketOffset = {0.0f, 1.5f, 0.0f};
        cam.springCollision = true;
        cam.positionSmoothingSpeed = 0.0f;
        camEnt.camera = cam;

        // Place a solid wall at Z = +3.2 (blocking the 6.0m arm from pivot (0, 2.5, 0) -> (0, 2.5, 6.0))
        auto& wall = doc.CreateEntity("BlockingWall", 0u, 3u);
        wall.localTransform.position = {0.0f, 2.5f, 3.2f};
        Collider3DData wCol{};
        wCol.shapeKind = 0; // Box
        wCol.halfExtents = {3.0f, 2.5f, 0.2f};
        wall.collider3D = wCol;

        EngineWorld world;
        world.Physics().SetBackend3D(
            backendIdx == 0 ? PhysicsBackend3DKind::Deterministic : PhysicsBackend3DKind::Jolt);
        std::string err;
        CHECK(world.InitializeFromProgram(emptyProg, doc, realscript::game::SceneExecutionMode::Play, nullptr, &err));
        world.StepPlayFrame(1.0 / 60.0);

        ViewportCamera resolvedCam{};
        CHECK(world.ResolveActivePlayCamera(16.0f / 9.0f, resolvedCam));
        // Without wall, camera Z would be 6.0; wall front face is at Z = 3.0, so pulled-in Z must be < 3.0!
        CHECK(resolvedCam.position.z > 1.5f && resolvedCam.position.z < 3.0f);
        CHECK(std::fabs(resolvedCam.target.y - 2.5f) < 0.05f);

        // Also verify capsule raycast hit from X = -3.0 toward HeroTarget at (0, 1.0, 0)
        const auto capHit = world.Raycast3D({-3.0, 1.5, 0.0}, {1.0, 0.0, 0.0}, 10.0);
        CHECK(capHit.has_value() && capHit->entity == 1u && capHit->distance > 2.4 && capHit->distance < 2.8);
    }
}

void TestUpdateTexture2DAndBatch2DSync() {
    using namespace aero_engine;
    using realscript::semantic::PrimitiveType;

    // 1. Verify in-place LightRhiTarget::UpdateTexture2D across Software and D3D11
    for (int backendMode = 0; backendMode < 2; ++backendMode) {
        LightRhiTarget target;
        if (backendMode == 0) {
            CHECK(target.Initialize(8u, 8u, /*preferOpenGlFbo=*/false));
        } else {
            if (!target.InitializeD3D11(8u, 8u)) continue;
        }
        std::vector<std::uint8_t> red(4u * 4u * 4u, 0u);
        std::vector<std::uint8_t> green(4u * 4u * 4u, 0u);
        for (std::size_t i = 0; i < 16u; ++i) {
            red[i * 4u + 0u] = 255u;
            red[i * 4u + 3u] = 255u;
            green[i * 4u + 1u] = 220u;
            green[i * 4u + 3u] = 255u;
        }
        const RhiTextureHandle tex = target.UploadTexture2D(4u, 4u, red.data(), false, false);
        CHECK(tex != kInvalidRhiTexture && target.HasTexture(tex));
        CHECK(!target.UpdateTexture2D(tex, 2u, 2u, green.data()));
        CHECK(target.UpdateTexture2D(tex, 4u, 4u, green.data()));

        RhiEnvironmentSettings env = target.Environment();
        env.enableBloom = false;
        env.enableSsao = false;
        env.enableFxaa = false;
        env.enableTonemapping = false;
        target.SetEnvironment(env);

        target.BeginFrame(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        const RhiVertex qv[4] = {
            RhiVertex{-1.0f, -1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 1.0f},
            RhiVertex{ 1.0f, -1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f},
            RhiVertex{ 1.0f,  1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0.0f},
            RhiVertex{-1.0f,  1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f},
        };
        const std::uint32_t qi[6] = {0u, 1u, 2u, 0u, 2u, 3u};
        RhiMaterial m{};
        m.baseColor[0] = m.baseColor[1] = m.baseColor[2] = m.baseColor[3] = 1.0f;
        m.unlit = true;
        m.doubleSided = true;
        m.baseColorTex = tex;
        RhiDirectionalLight sun{};
        target.DrawIndexedTriangles(qv, 4u, qi, 6u, FloatMat4::Identity(), FloatMat4::Identity(), m, sun, 0.0f, 0.0f, 1.0f, 0u);
        target.EndFrame();

        std::vector<std::uint8_t> pixels;
        if (backendMode == 0) {
            pixels = target.ColorPixels();
        } else {
            CHECK(target.ReadbackColorRgba(pixels));
        }
        CHECK(pixels.size() == 8u * 8u * 4u);
        const std::size_t idx = (4u * 8u + 4u) * 4u;
        CHECK(pixels[idx + 0u] < 15u && pixels[idx + 1u] > 180u);

        // Verify GPU 2D multi-channel packedSpriteMaps (normal RG + mask B + AO A + emissive GBA)
        std::vector<std::uint8_t> whiteBase(4u * 4u * 4u, 200u);
        std::vector<std::uint8_t> ntaMap(4u * 4u * 4u, 0u);
        std::vector<std::uint8_t> emMap(4u * 4u * 4u, 0u);
        for (std::size_t i = 0; i < 16u; ++i) {
            whiteBase[i * 4u + 3u] = 255u;
            ntaMap[i * 4u + 0u] = 128u; // flat nx=0
            ntaMap[i * 4u + 1u] = 128u; // flat ny=0
            ntaMap[i * 4u + 2u] = 255u; // full mask channel B=1.0
            ntaMap[i * 4u + 3u] = 255u; // full AO=1.0
            emMap[i * 4u + 0u] = 0u;    // spec=0
            emMap[i * 4u + 1u] = 0u;    // emR=0
            emMap[i * 4u + 2u] = 0u;    // emG=0
            emMap[i * 4u + 3u] = 160u;  // emB>0
        }
        const RhiTextureHandle baseT = target.UploadTexture2D(4u, 4u, whiteBase.data(), false, false);
        const RhiTextureHandle normT = target.UploadTexture2D(4u, 4u, ntaMap.data(), false, false);
        const RhiTextureHandle emisT = target.UploadTexture2D(4u, 4u, emMap.data(), false, false);

        target.BeginFrame(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        SpriteBatch2D batch;
        batch.Begin(nullptr);
        SpriteQuad2DDesc sq{};
        sq.size = {2.0f, 2.0f};
        sq.pivot = {0.5f, 0.5f};
        sq.texture = baseT;
        sq.normalTexture = normT;
        sq.emissiveTexture = emisT;
        sq.packedSpriteMaps = true;
        sq.maskTint = {0.95f, 0.10f, 0.05f, 1.0f}; // strong red mask tint + blue emissive!
        sq.lit2D = false;
        batch.SubmitQuad(sq);
        CHECK(batch.Flush(target, FloatMat4::Identity(), sun, {0.0f, 0.0f, 1.0f}) == 1u);
        target.EndFrame();

        std::vector<std::uint8_t> spritePx;
        if (backendMode == 0) {
            spritePx = target.ColorPixels();
        } else {
            CHECK(target.ReadbackColorRgba(spritePx));
        }
        // Expect red from maskTint AND blue from emissive GBA, while green stays low!
        CHECK(spritePx[idx + 0u] > 150u && spritePx[idx + 1u] < 60u && spritePx[idx + 2u] > 90u);
    }

    AnimationPlayerData playerTracks;
    AnimationPlayerClip clip;
    clip.tracks.push_back(AnimationPlayerTrack{"Body", "scale", {{0.0f, "1,2,3"}, {0.5f, "4,5,6"}}});
    playerTracks.SetClips({clip});
    const auto parsedClips = playerTracks.ParseClips();
    CHECK(parsedClips.size() == 1u && parsedClips[0].tracks.size() == 1u);
    if (parsedClips.size() == 1u && parsedClips[0].tracks.size() == 1u) {
        const auto& keys = parsedClips[0].tracks[0].keys;
        CHECK(keys.size() == 2u && keys[0].value == "1,2,3" && keys[1].value == "4,5,6");
    }

    // 2. Verify the scripting hooks under Zero-RTTI (/GR-).
    realscript::game::GameApi emptyApi = realscript::game::createIsolatedGameApi();
    RegisterEngineScriptBindings(emptyApi);
    bool batchCallbackRan = false;
    bool collisionUpdatesApplied = false;
    emptyApi.function("Test", "RunBatchChecks", [&]() -> bool {
        batchCallbackRan = true;
        if (!EngineWorld::ScriptHookSetScriptInstructionBudget(4'200'000)) return false;
        const std::vector<std::int64_t> ids = {1, 2, 3};
        const std::vector<double> xs = {10.0, 15.0, 20.0};
        const std::vector<double> ys = {20.0, 22.5, 25.0};
        const std::vector<double> u0s = {0.0, 0.25, 0.5};
        const std::vector<double> v0s = {0.0, 0.5, 0.5};
        const std::vector<double> u1s = {0.25, 0.5, 0.75};
        const std::vector<double> v1s = {0.5, 0.75, 1.0};
        const std::vector<bool> flips = {false, true, false};
        if (EngineWorld::ScriptHookSetEntitiesPosition2DBatch(ids, xs, ys, 3) != 3) return false;
        if (EngineWorld::ScriptHookSetSpritesUvFlip2DBatch(ids, u0s, v0s, u1s, v1s, flips, 3) != 3) return false;
        collisionUpdatesApplied = EngineWorld::ScriptHookSetCollisionLayer2D(2, 0x4000) &&
            EngineWorld::ScriptHookSetCollisionSize2D(2, 0.75, 1.25);
        return true;
    });

    BytecodeBuilder b("Game");
    const auto fnRunChecks = b.AddExternRef("Test::__rs_native_RunBatchChecks", PrimitiveType::Bool, {});
    realscript::semantic::TypeSymbol testerType{};
    testerType.moduleName = "Game";
    testerType.name = "BatchTester";
    testerType.kind = realscript::semantic::TypeKind::Class;
    testerType.id = realscript::semantic::stableTypeId("Game::BatchTester");
    b.mod.types.push_back(testerType);
    {
        FnEmitter em(
            b.nextSymId++,
            "BatchTester.OnStart",
            PrimitiveType::Void,
            {PrimitiveType::Object},
            {testerType.id});
        (void)em.LoadParam(0u, PrimitiveType::Object, testerType.id);
        (void)em.CallExtern(fnRunChecks, PrimitiveType::Bool, {});
        b.mod.functions.push_back(em.FinishVoid());
    }

    realscript::runtime::RuntimeError linkErr{};
    auto linked = realscript::runtime::ProgramImage::link({b.mod}, linkErr, true);
    CHECK(linked.has_value());
    if (!linked.has_value()) return;
    auto progImg = std::make_shared<const realscript::runtime::ProgramImage>(std::move(*linked));
    const auto prog = realscript::game::GameProgram::fromProgramImage(
        progImg, emptyApi.bindings(), {}, emptyApi.heap(), emptyApi.nativeHandles());

    SceneDocument doc;
    doc.SetSceneName("Batch2DSyncScene");
    auto& e1 = doc.CreateEntity("U0", 0u, 1u);
    e1.scripts.push_back(ScriptComponentData{"Game::BatchTester", true, {}});
    auto& e2 = doc.CreateEntity("U1", 0u, 2u);
    e2.collision2D.emplace();
    (void)doc.CreateEntity("U2", 0u, 3u);

    EngineWorld world;
    world.SetScriptInstructionBudget(3'500'000u);
    CHECK(world.ScriptInstructionBudget() == 3'500'000u);
    std::string initErr;
    CHECK(world.InitializeFromProgram(prog, doc, realscript::game::SceneExecutionMode::Play, nullptr, &initErr));
    CHECK(batchCallbackRan);
    CHECK(collisionUpdatesApplied);
    const auto* updatedBody = world.Physics().FindBody2D(2u);
    CHECK(updatedBody && updatedBody->layer == 0x4000u);
    CHECK(updatedBody && updatedBody->halfExtents.x == 0.75 && updatedBody->halfExtents.y == 1.25);
    CHECK(world.ScriptInstructionBudget() == 4'200'000u);

    CHECK(world.LiveEntities().size() == 3u);
    const auto& u1 = world.LiveEntities()[1].resolved;
    CHECK(std::fabs(u1.localTransform.position.x - 15.0f) < 1e-4f);
    CHECK(std::fabs(u1.localTransform.position.y - 22.5f) < 1e-4f);
    CHECK(u1.sprite2D.has_value() && u1.sprite2D->flipX == true);
    CHECK(std::fabs(u1.sprite2D->uvRect.x - 0.25f) < 1e-4f && std::fabs(u1.sprite2D->uvRect.w - 0.75f) < 1e-4f);
}

void TestUnifiedMotionSpriteSocketAndSceneSink() {
    using namespace aero_engine;
    using namespace aero::motion;

    // 1. Build an in-memory zero-copy MotionDocumentView containing:
    //    - Node 0: Slot "BodySprite" with 2 SpriteFrames (Hold frame animation)
    //    - Node 1: Socket "Hand_R" animated X from 100->200 (px) & Y=100 (artboard 200x200, PPU=100 -> local X 0->+1.0)
    //    - Node 2: UiTargetRef "BridgeTarget/Transform/Position.X" driving another entity via EngineWorldMotionSink
    std::vector<char> strPool;
    auto intern = [&](std::string_view s) -> StrRef32 {
        StrRef32 r{};
        r.byteOffset = static_cast<std::uint32_t>(strPool.size());
        r.byteLen = static_cast<std::uint32_t>(s.size());
        r.nameHash64 = HashMotionName64(s);
        strPool.insert(strPool.end(), s.begin(), s.end());
        strPool.push_back('\0');
        return r;
    };

    MotionArtboardDef ab{};
    ab.name = intern("UnifiedKnight");
    ab.width = 200.0f;
    ab.height = 200.0f;
    ab.nodesRange = {0u, 3u};
    ab.clipsRange = {0u, 1u};
    ab.defaultClipIdx = 0u;

    std::vector<MotionNodeDef> nodes(3u);
    nodes[0].name = intern("BodySprite");
    nodes[0].kind = MotionNodeKind::Slot;
    nodes[0].x = 100.0f;
    nodes[0].y = 100.0f;
    nodes[0].scaleX = 1.0f;
    nodes[0].scaleY = 1.0f;
    nodes[0].opacity = 1.0f;

    nodes[1].name = intern("Hand_R");
    nodes[1].kind = MotionNodeKind::Socket;
    nodes[1].x = 100.0f;
    nodes[1].y = 100.0f;
    nodes[1].scaleX = 1.0f;
    nodes[1].scaleY = 1.0f;
    nodes[1].opacity = 1.0f;

    nodes[2].name = intern("BridgeTarget/Transform/Position.X");
    nodes[2].kind = MotionNodeKind::UiTargetRef;
    nodes[2].scaleX = 1.0f;
    nodes[2].scaleY = 1.0f;
    nodes[2].opacity = 1.0f;

    MotionSlotDef sl{};
    sl.name = intern("BodySlot");
    sl.anchorNodeIdx = 0u;
    sl.defaultAttachmentIdx = 0u;

    std::vector<MotionSpriteFrameDef> sframes(2u);
    sframes[0].textureUri = intern("missing_dummy_0.png");
    sframes[0].sliceName = intern("Idle_0");
    sframes[0].ownerNodeIdx = 0u;
    sframes[1].textureUri = intern("missing_dummy_1.png");
    sframes[1].sliceName = intern("Atk_1");
    sframes[1].ownerNodeIdx = 0u;

    std::vector<MotionKeyFrameDef> kfs(6u);
    kfs[0].timeSec = 0.0f; kfs[0].scalarValue = 0.0f; kfs[0].interpKind = MotionInterpKind::Hold;
    kfs[1].timeSec = 0.1f; kfs[1].scalarValue = 1.0f; kfs[1].interpKind = MotionInterpKind::Hold;
    kfs[2].timeSec = 0.0f; kfs[2].scalarValue = 100.0f; kfs[2].interpKind = MotionInterpKind::Linear;
    kfs[3].timeSec = 0.2f; kfs[3].scalarValue = 200.0f; kfs[3].interpKind = MotionInterpKind::Linear;
    kfs[4].timeSec = 0.0f; kfs[4].scalarValue = 0.0f; kfs[4].interpKind = MotionInterpKind::Linear;
    kfs[5].timeSec = 0.2f; kfs[5].scalarValue = 4.0f; kfs[5].interpKind = MotionInterpKind::Linear;

    std::vector<MotionTrackDef> trks(3u);
    trks[0].targetNodeIdx = 0u; trks[0].propTarget = MotionPropTarget::SlotAttachment; trks[0].valueKind = MotionTrackValueKind::Float; trks[0].keyFramesRange = {0u, 2u};
    trks[1].targetNodeIdx = 1u; trks[1].propTarget = MotionPropTarget::X; trks[1].valueKind = MotionTrackValueKind::Float; trks[1].keyFramesRange = {2u, 2u};
    trks[2].targetNodeIdx = 2u; trks[2].propTarget = MotionPropTarget::X; trks[2].valueKind = MotionTrackValueKind::Float; trks[2].keyFramesRange = {4u, 2u};

    MotionClipDef clip{};
    clip.name = intern("Attack");
    clip.fps = 10.0f;
    clip.speed = 1.0f;
    clip.workStartSec = 0.0f;
    clip.workEndSec = 0.2f;
    clip.durationSec = 0.2f;
    clip.loopMode = MotionLoopMode::OneShot;
    clip.tracksRange = {0u, 3u};

    MotionClipGroupDef cg{};
    cg.clipIdx = 0u;
    cg.groupName = intern("Combat/Sword");

    MotionDocumentView amobView{};
    amobView.irLayoutHash64 = ComputeMotionIrLayoutHash64();
    amobView.stringPool = ConstSpan<char>(strPool.data(), strPool.size());
    amobView.artboards = ConstSpan<MotionArtboardDef>(&ab, 1u);
    amobView.nodes = ConstSpan<MotionNodeDef>(nodes.data(), nodes.size());
    amobView.slots = ConstSpan<MotionSlotDef>(&sl, 1u);
    amobView.spriteFrames = ConstSpan<MotionSpriteFrameDef>(sframes.data(), sframes.size());
    amobView.keyFrames = ConstSpan<MotionKeyFrameDef>(kfs.data(), kfs.size());
    amobView.tracks = ConstSpan<MotionTrackDef>(trks.data(), trks.size());
    amobView.clips = ConstSpan<MotionClipDef>(&clip, 1u);
    amobView.clipGroups = ConstSpan<MotionClipGroupDef>(&cg, 1u);

    auto docOwner = std::make_shared<MotionDocumentOwner>();
    docOwner->AssignExternalView(reinterpret_cast<const std::uint8_t*>(&ab), sizeof(ab), amobView);
    CHECK(docOwner->Valid());

    // 2. Build SceneDocument with Hero (MotionScene) -> Weapon (SocketMount="Hand_R") + BridgeTarget
    SceneDocument sdoc;
    sdoc.SetSceneName("SocketAndSinkTest");
    auto& hero = sdoc.CreateEntity("Hero", 0u, 1u);
    MotionSceneData ms{};
    ms.sourcePath = "mem://unified_knight.amob";
    ms.autoPlay = true;
    ms.pixelsPerUnit = 100.0f;
    hero.motionScene = ms;

    auto& weapon = sdoc.CreateEntity("Weapon", 1u, 2u);
    Socket2DData sm{};
    sm.socketName = "Hand_R";
    sm.sortingOrderOffset = 3;
    weapon.socket2D = sm;
    weapon.sprite2D = Sprite2DData{};

    auto& bridge = sdoc.CreateEntity("Bridge", 0u, 3u);
    bridge.uniqueName = "BridgeTarget";

    // Verify SceneDocument round-trip of SocketMount
    const std::string asceneTxt = sdoc.SerializeToText();
    SceneDocument reparsed;
    CHECK(reparsed.ParseFromText(asceneTxt, nullptr));
    const EntityRecord* repWeapon = reparsed.FindEntity(2u);
    CHECK(repWeapon && repWeapon->socket2D.has_value() && repWeapon->socket2D->socketName == "Hand_R" &&
          repWeapon->socket2D->sortingOrderOffset == 3);

    // 3. Run EngineWorld PlayFrame and verify SocketMount follow + Scene Sink + WorldRenderer quad emission
    EngineWorld world;
    world.RegisterMotionDocumentMemory("mem://unified_knight.amob", docOwner);
    realscript::game::GameApi api = realscript::game::createIsolatedGameApi();
    RegisterEngineScriptBindings(api);
    BytecodeBuilder eb("EmptyMotionTest");
    realscript::runtime::RuntimeError linkErr{};
    auto linked = realscript::runtime::ProgramImage::link({eb.mod}, linkErr, true);
    CHECK(linked.has_value());
    if (!linked.has_value()) return;
    auto progImg = std::make_shared<const realscript::runtime::ProgramImage>(std::move(*linked));
    const auto prog = realscript::game::GameProgram::fromProgramImage(
        progImg, api.bindings(), {}, api.heap(), api.nativeHandles());
    std::string initErr;
    CHECK(world.InitializeFromProgram(prog, reparsed, realscript::game::SceneExecutionMode::Play, nullptr, &initErr));

    world.StepPlayFrame(0.15);
    CHECK(world.LiveEntities().size() == 3u);
    const EntityRecord& liveWeapon = world.LiveEntities()[1].resolved;
    const EntityRecord& liveBridge = world.LiveEntities()[2].resolved;
    CHECK(std::fabs(liveWeapon.localTransform.position.x - 0.75f) < 0.05f);
    CHECK(liveWeapon.sprite2D.has_value() && liveWeapon.sprite2D->sortingOrder == 13);
    CHECK(std::fabs(liveBridge.localTransform.position.x - 3.0f) < 0.1f);

    // Verify WorldRenderer submits SpriteFrame quad (instead of placeholder) for Slot node
    WorldRenderer renderer;
    LightRhiTarget rhiTarget;
    CHECK(rhiTarget.Initialize(128u, 128u, false));
    WorldRenderOptions ropts{};
    ropts.liveMotionRuntime = &world.MotionRuntime();
    ropts.liveMotionInstances = &world.MotionInstances();
    ViewportCamera cam{};
    cam.projection = CameraProjectionKind::Orthographic2D;
    cam.orthoHalfHeight = 2.0f;
    renderer.RenderFlattenedScene(rhiTarget, world.LiveEntities(), cam, ropts);
    CHECK(renderer.LastSpriteBatchQuadCount() >= 2u);
}

void TestPreviewSpriteVisibility() {
    using namespace aero_engine;
    SceneDocument scene;
    scene.CreateEntity("Visible").sprite2D = SpriteRenderer2D{};
    auto& distant = scene.CreateEntity("Distant");
    distant.localTransform.position.x = 100.0f;
    distant.sprite2D = SpriteRenderer2D{};
    const auto entities = scene.Flatten();

    LightRhiTarget target;
    CHECK(target.Initialize(128u, 128u, false));
    WorldRenderer renderer;
    WorldRenderOptions options{};
    options.cullOffscreenSprites = true;
    ViewportCamera camera{};
    camera.projection = CameraProjectionKind::Orthographic2D;
    camera.orthoHalfHeight = 2.0f;
    camera.position = {0.0f, 0.0f, 10.0f};
    camera.target = {0.0f, 0.0f, 0.0f};
    renderer.RenderFlattenedScene(target, entities, camera, options);
    CHECK(renderer.LastSpriteBatchQuadCount() == 1u);
    camera.position.x = 100.0f;
    camera.target.x = 100.0f;
    renderer.RenderFlattenedScene(target, entities, camera, options);
    CHECK(renderer.LastSpriteBatchQuadCount() == 1u);
}

void TestTilemapRuntimeNav2DFlowFieldAndDynamicMask() {
    using namespace aero_engine;
    using realscript::semantic::PrimitiveType;

    // Write temporary .atileset to temp folder referenced by SceneDocument
    namespace fs = std::filesystem;
    const fs::path tempDir = fs::temp_directory_path() / "aero_tilemap_nav2d_test";
    std::error_code ec;
    fs::create_directories(tempDir, ec);
    const fs::path tsPath = tempDir / "test_nav.atileset";
    {
        TileSetAsset ts;
        ts.name = "NavTest";
        TileSetTileDef& g = ts.EnsureTile(1);
        g.walkable = true;
        g.buildable = true;
        g.blocksVision = false;
        g.moveCost = 1.0f;
        TileSetTileDef& w = ts.EnsureTile(2);
        w.walkable = false;
        w.buildable = false;
        w.blocksVision = true;
        w.moveCost = 99.0f;
        CHECK(ts.SaveToFile(tsPath));
    }

    SceneDocument doc;
    doc.SetSceneName("Nav2DScene");
    EntityRecord& grid = doc.CreateEntity("Grid", 0u, 100u);
    grid.tilemapGrid = TilemapGrid{};
    grid.tilemapGrid->width = 8;
    grid.tilemapGrid->height = 8;
    grid.tilemapGrid->tileSize = 2.0f;
    grid.tilemapGrid->tileSetPath = tsPath.string();

    EntityRecord& vis = doc.CreateEntity("GroundVisual", 100u, 101u);
    vis.tilemapLayer = TilemapLayerComponent{};
    vis.tilemapLayer->layerKind = static_cast<int>(TilemapLayerKind::Visual);
    vis.tilemapLayer->layerMode = static_cast<int>(TileLayerMode::Manual);
    for (int y = 0; y < 8; ++y) {
        for (int x = 0; x < 8; ++x) {
            vis.tilemapLayer->SetCell(x, y, 1, 0u, 8, 8);
        }
    }
    // Wall barrier at x = 3, y = 0..4 (leaving y = 5..7 passable)
    for (int y = 0; y <= 4; ++y) {
        vis.tilemapLayer->SetCell(3, y, 2, 0u, 8, 8);
    }

    EntityRecord& nav = doc.CreateEntity("NavDerived", 100u, 102u);
    nav.tilemapLayer = TilemapLayerComponent{};
    nav.tilemapLayer->layerKind = static_cast<int>(TilemapLayerKind::Navigation);
    nav.tilemapLayer->layerMode = static_cast<int>(TileLayerMode::Derived);

    EntityRecord& mask = doc.CreateEntity("FogMask", 100u, 103u);
    mask.tilemapLayer = TilemapLayerComponent{};
    mask.tilemapLayer->layerKind = static_cast<int>(TilemapLayerKind::FogOfWar);
    mask.tilemapLayer->layerMode = static_cast<int>(TileLayerMode::Manual);

    // Dummy host script so EngineWorld initializes cleanly
    realscript::game::GameApi emptyApi = realscript::game::createIsolatedGameApi();
    RegisterEngineScriptBindings(emptyApi);
    bool navChecksOk = false;
    emptyApi.function("Test", "RunNavChecks", [&]() -> bool {
        const std::int64_t gId = EngineWorld::ScriptHookResolveExternalEntityId(100);
        const std::int64_t mId = EngineWorld::ScriptHookResolveExternalEntityId(103);
        if (gId <= 0 || mId <= 0) return false;
        if (EngineWorld::ScriptHookTilemapWorldToCellX(gId, 5.0, 3.0) != 2) return false;
        if (EngineWorld::ScriptHookTilemapWorldToCellY(gId, 5.0, 3.0) != 1) return false;
        if (!EngineWorld::ScriptHookTilemapIsWalkable(gId, 1, 1)) return false;
        if (EngineWorld::ScriptHookTilemapIsWalkable(gId, 3, 2)) return false;
        if (EngineWorld::ScriptHookTilemapIsBuildable(gId, 3, 2)) return false;
        if (!EngineWorld::ScriptHookTilemapBlocksVision(gId, 3, 2)) return false;
        if (!EngineWorld::ScriptHookTilemapCanPlaceFootprint(gId, 0, 0, 2, 2)) return false;
        if (EngineWorld::ScriptHookTilemapCanPlaceFootprint(gId, 2, 0, 2, 2)) return false;

        const std::int32_t pts = EngineWorld::ScriptHookFindPathGrid2D(gId, 1, 1, 5, 1);
        if (pts < 3 || EngineWorld::ScriptHookGetPathPointCount2D() != pts) return false;
        // Must route north above y=4 around the barrier!
        bool wentAboveBarrier = false;
        for (std::int32_t i = 0; i < pts; ++i) {
            const double py = EngineWorld::ScriptHookGetPathPointY2D(i);
            if (py >= 9.5) wentAboveBarrier = true;
        }
        if (!wentAboveBarrier) return false;

        if (!EngineWorld::ScriptHookBuildFlowField2D(gId, 5, 1)) return false;
        const double fx = EngineWorld::ScriptHookSampleFlowFieldX2D(3.0, 11.0);
        const double fy = EngineWorld::ScriptHookSampleFlowFieldY2D(3.0, 11.0);
        if (std::fabs(fx) + std::fabs(fy) < 0.01) return false;

        if (!EngineWorld::ScriptHookTilemapPaintDynamicMask(mId, 4, 4, 1, 2)) return false;
        if (EngineWorld::ScriptHookTilemapGetTile(mId, 4, 4) != 2) return false;
        if (EngineWorld::ScriptHookTilemapGetTile(mId, 5, 4) != 2) return false;
        navChecksOk = true;
        return true;
    });

    BytecodeBuilder b("Game");
    const auto fnRunNav = b.AddExternRef("Test::__rs_native_RunNavChecks", PrimitiveType::Bool, {});
    realscript::semantic::TypeSymbol testerType{};
    testerType.moduleName = "Game";
    testerType.name = "NavTester";
    testerType.kind = realscript::semantic::TypeKind::Class;
    testerType.id = realscript::semantic::stableTypeId("Game::NavTester");
    b.mod.types.push_back(testerType);
    {
        FnEmitter em(b.nextSymId++, "NavTester.OnStart", PrimitiveType::Void, {PrimitiveType::Object}, {testerType.id});
        (void)em.LoadParam(0u, PrimitiveType::Object, testerType.id);
        (void)em.CallExtern(fnRunNav, PrimitiveType::Bool, {});
        b.mod.functions.push_back(em.FinishVoid());
    }
    doc.FindEntity(100u)->scripts.push_back(ScriptComponentData{"Game::NavTester", true, {}});

    realscript::runtime::RuntimeError linkErr{};
    auto linked = realscript::runtime::ProgramImage::link({b.mod}, linkErr, true);
    CHECK(linked.has_value());
    if (linked.has_value()) {
        auto progImg = std::make_shared<const realscript::runtime::ProgramImage>(std::move(*linked));
        const auto prog = realscript::game::GameProgram::fromProgramImage(
            progImg, emptyApi.bindings(), {}, emptyApi.heap(), emptyApi.nativeHandles());
        EngineWorld world;
        std::string initErr;
        CHECK(world.InitializeFromProgram(prog, doc, realscript::game::SceneExecutionMode::Play, nullptr, &initErr));
        CHECK(navChecksOk);
    }
    fs::remove_all(tempDir, ec);
}

void TestSubCellNavShapesPathfindingAndWorldPosWalkable() {
    using namespace aero_engine;
    using realscript::semantic::PrimitiveType;
    SceneDocument doc;
    EntityRecord& gridEnt = doc.CreateEntity("NavShapeGrid", 0u, 300u);
    gridEnt.tilemapGrid = TilemapGrid{};
    gridEnt.tilemapGrid->width = 8;
    gridEnt.tilemapGrid->height = 8;
    gridEnt.tilemapGrid->tileSize = 1.0f;
    gridEnt.tilemapGrid->cellSizeX = 1.0f;
    gridEnt.tilemapGrid->cellSizeY = 1.0f;

    EntityRecord& navEnt = doc.CreateEntity("NavWalkLayer", 300u, 301u);
    navEnt.tilemapLayer = TilemapLayerComponent{};
    navEnt.tilemapLayer->layerKind = static_cast<int>(TilemapLayerKind::Navigation);
    navEnt.tilemapLayer->layerMode = static_cast<int>(TileLayerMode::Manual);
    // (0,1) full -> (1,1) bottom-left Tri (West & South open, East & North blocked) -> (1,0) full
    // While (2,1) is unreachable from (0,1) through (1,1) because Tri's East edge is closed and (2,0) is empty!
    navEnt.tilemapLayer->SetCell(0, 1, 1, 0u, 8, 8);
    navEnt.tilemapLayer->SetCell(
        1, 1, 1, TileCellFlagBits::PackWithNav(false, false, 0u, 0, 0, static_cast<int>(TileNavShape::Tri), false), 8, 8);
    navEnt.tilemapLayer->SetCell(1, 0, 1, 0u, 8, 8);
    navEnt.tilemapLayer->SetCell(2, 1, 1, 0u, 8, 8);

    realscript::game::GameApi emptyApi = realscript::game::createIsolatedGameApi();
    RegisterEngineScriptBindings(emptyApi);
    bool subChecksOk = false;
    emptyApi.function("Test", "SubNavChecks", [&]() -> bool {
        const std::int64_t gId = EngineWorld::ScriptHookResolveExternalEntityId(300);
        if (gId <= 0) return false;
        if (!EngineWorld::ScriptHookTilemapIsWorldPosWalkable(gId, 1.2, 1.2)) return false;
        if (EngineWorld::ScriptHookTilemapIsWorldPosWalkable(gId, 1.8, 1.8)) return false;
        const std::int32_t okPts = EngineWorld::ScriptHookFindPathGrid2D(gId, 0, 1, 1, 0);
        if (okPts < 3) return false;
        const std::int32_t blockedPts = EngineWorld::ScriptHookFindPathGrid2D(gId, 0, 1, 2, 1);
        if (blockedPts != 0) return false;
        subChecksOk = true;
        return true;
    });

    BytecodeBuilder b("Game");
    const auto fnSub = b.AddExternRef("Test::__rs_native_SubNavChecks", PrimitiveType::Bool, {});
    realscript::semantic::TypeSymbol testerType{};
    testerType.moduleName = "Game";
    testerType.name = "SubNavTester";
    testerType.kind = realscript::semantic::TypeKind::Class;
    testerType.id = realscript::semantic::stableTypeId("Game::SubNavTester");
    b.mod.types.push_back(testerType);
    {
        FnEmitter em(b.nextSymId++, "SubNavTester.OnStart", PrimitiveType::Void, {PrimitiveType::Object}, {testerType.id});
        (void)em.LoadParam(0u, PrimitiveType::Object, testerType.id);
        (void)em.CallExtern(fnSub, PrimitiveType::Bool, {});
        b.mod.functions.push_back(em.FinishVoid());
    }
    doc.FindEntity(300u)->scripts.push_back(ScriptComponentData{"Game::SubNavTester", true, {}});

    realscript::runtime::RuntimeError linkErr{};
    auto linked = realscript::runtime::ProgramImage::link({b.mod}, linkErr, true);
    CHECK(linked.has_value());
    if (linked.has_value()) {
        auto progImg = std::make_shared<const realscript::runtime::ProgramImage>(std::move(*linked));
        const auto prog = realscript::game::GameProgram::fromProgramImage(
            progImg, emptyApi.bindings(), {}, emptyApi.heap(), emptyApi.nativeHandles());
        EngineWorld world;
        std::string initErr;
        CHECK(world.InitializeFromProgram(prog, doc, realscript::game::SceneExecutionMode::Play, nullptr, &initErr));
        CHECK(subChecksOk);
    }
}

void TestAnimator2DComposedTankAndSocketParticles() {
    using namespace aero_engine;
    const auto tmpDir = std::filesystem::temp_directory_path() / "aero_anim2d_compose_test";
    std::error_code ec;
    std::filesystem::remove_all(tmpDir, ec);
    std::filesystem::create_directories(tmpDir / "anims", ec);

    {
        std::ofstream f(tmpDir / "anims" / "TankChassis.anim2d", std::ios::binary | std::ios::trunc);
        f << "@aero-anim2d version=1\n"
          << "actor name=\"TankChassis\" default_state=\"Tank_Idle\" ppu=100 default_fps=10\n"
          << "material name=\"body\" base=\"textures/tank_body.png\" packed_maps=true lit2d=true use_mask_tint=true blend=Alpha\n"
          << "socket_default name=\"turret\" x=0.05 y=0.10 rot=0.0 order=4 visible=true inherit_flipx=true\n"
          << "param name=\"Siege\" kind=Bool default=false\n"
          << "clip name=\"Tank_Idle\" dir_mode=Way17FlipX loop=Loop fps=10 material=\"body\"\n"
          << "  dir_row frame=0 slices=\"b0,b1,b2,b3,b4,b5,b6,b7,b8,b9,b10,b11,b12,b13,b14,b15,b16\"\n"
          << "clip name=\"Deploy\" dir_mode=Single loop=OneShot fps=10 material=\"body\"\n"
          << "  dir_row frame=0 dur=0.08 slices=\"dp0\"\n"
          << "clip name=\"Siege_Idle\" dir_mode=Single loop=Loop fps=8 material=\"body\"\n"
          << "  dir_row frame=0 slices=\"sg0\"\n"
          << "  socket name=\"turret\" x=0.00 y=0.28 order=6 visible=true\n"
          << "layer name=\"Base\" entry=\"Tank_Idle\"\n"
          << "  state name=\"Tank_Idle\" kind=Clip clip=\"Tank_Idle\"\n"
          << "  state name=\"Deploying\" kind=Clip clip=\"Deploy\"\n"
          << "  state name=\"Siege_Idle\" kind=Clip clip=\"Siege_Idle\"\n"
          << "  transition from=\"Tank_Idle\" to=\"Deploying\" cond=\"Siege==true\"\n"
          << "  transition from=\"Deploying\" to=\"Siege_Idle\" has_exit=true exit_time=1.0\n";
    }
    {
        std::ofstream f(tmpDir / "anims" / "TankTurret.anim2d", std::ios::binary | std::ios::trunc);
        f << "@aero-anim2d version=1\n"
          << "actor name=\"TankTurret\" default_state=\"Idle\" ppu=100 default_fps=10\n"
          << "material name=\"turret\" base=\"textures/tank_turret.png\" packed_maps=true lit2d=true use_mask_tint=true blend=Alpha\n"
          << "socket_default name=\"muzzle\" x=0.45 y=0.0 rot=0.0 order=2 visible=true inherit_flipx=false\n"
          << "param name=\"Fire\" kind=Trigger default=0\n"
          << "clip name=\"Idle\" dir_mode=Way17FlipX loop=Loop fps=10 material=\"turret\"\n"
          << "  dir_row frame=0 slices=\"tr0,tr1,tr2,tr3,tr4,tr5,tr6,tr7,tr8,tr9,tr10,tr11,tr12,tr13,tr14,tr15,tr16\"\n"
          << "clip name=\"Attack\" dir_mode=Way17FlipX loop=OneShot fps=10 material=\"turret\"\n"
          << "  dir_row frame=0 dur=0.10 slices=\"atk0,atk1,atk2,atk3,atk4,atk5,atk6,atk7,atk8,atk9,atk10,atk11,atk12,atk13,atk14,atk15,atk16\"\n"
          << "  event time=0.02 name=\"MuzzleFlash\" int=1 float=0 str=\"cannon\"\n"
          << "layer name=\"Base\" entry=\"Idle\"\n"
          << "  state name=\"Idle\" kind=Clip clip=\"Idle\"\n"
          << "  state name=\"Attack\" kind=Clip clip=\"Attack\"\n"
          << "  transition from=\"Idle\" to=\"Attack\" cond=\"Fire\"\n"
          << "  transition from=\"Attack\" to=\"Idle\" has_exit=true exit_time=1.0\n";
    }

    SceneDocument doc;
    doc.SetSceneName("ComposeTest");
    auto& chassis = doc.CreateEntity("Chassis", 0u, 100u);
    chassis.localTransform.position = {3.0f, 2.0f, 0.0f};
    chassis.sprite2D = SpriteRenderer2D{};
    chassis.sprite2D->sortingOrder = 10;
    chassis.sprite2D->maskTint = {0.1f, 0.45f, 1.0f, 1.0f};
    chassis.animator2D = Animator2DData{};
    chassis.animator2D->controllerPath = "anims/TankChassis.anim2d";
    chassis.animator2D->directionIndex = 8;

    auto& turret = doc.CreateEntity("Turret", 100u, 101u);
    turret.sprite2D = SpriteRenderer2D{};
    turret.animator2D = Animator2DData{};
    turret.animator2D->controllerPath = "anims/TankTurret.anim2d";
    turret.animator2D->directionIndex = 24;
    turret.socket2D = Socket2DData{};
    turret.socket2D->socketName = "turret";
    turret.socket2D->sortingOrderOffset = 1;
    turret.socket2D->syncFlip = false;
    turret.socket2D->inheritMaskTint = true;

    auto& muzzle = doc.CreateEntity("Muzzle", 101u, 102u);
    muzzle.socket2D = Socket2DData{};
    muzzle.socket2D->socketName = "muzzle";
    muzzle.socket2D->triggerEvent = "MuzzleFlash";
    muzzle.particleEmitter2D = ParticleEmitter2DData{};
    muzzle.particleEmitter2D->emitting = false;
    muzzle.particleEmitter2D->burstCount = 5;
    muzzle.particleEmitter2D->lifetime = 0.4f;
    muzzle.particleEmitter2D->texturePath = "textures/smoke.png";
    muzzle.particleEmitter2D->sliceNamesCsv = "s0,s1,s2";

    realscript::game::GameApi emptyApi = realscript::game::createIsolatedGameApi();
    RegisterEngineScriptBindings(emptyApi);
    BytecodeBuilder b("Game");
    realscript::runtime::RuntimeError linkErr{};
    auto linked = realscript::runtime::ProgramImage::link({b.mod}, linkErr, true);
    CHECK(linked.has_value());
    if (!linked.has_value()) return;
    auto progImg = std::make_shared<const realscript::runtime::ProgramImage>(std::move(*linked));
    const auto prog = realscript::game::GameProgram::fromProgramImage(
        progImg, emptyApi.bindings(), {}, emptyApi.heap(), emptyApi.nativeHandles());

    EngineWorld world;
    world.SetAssetRootDir(tmpDir);
    std::string initErr;
    CHECK(world.InitializeFromProgram(prog, doc, realscript::game::SceneExecutionMode::Play, nullptr, &initErr));
    world.StepPlayFrame(1.0 / 60.0);

    const EntityRecord* rTurret = nullptr;
    for (const auto& le : world.LiveEntities()) {
        if (le.documentEntityId == 101u) {
            rTurret = &le.resolved;
            break;
        }
    }
    CHECK(rTurret != nullptr);
    if (rTurret) {
        CHECK(std::fabs(rTurret->localTransform.position.x - 0.05f) < 5e-3f);
        CHECK(std::fabs(rTurret->localTransform.position.y - 0.10f) < 5e-3f);
        CHECK(rTurret->sprite2D.has_value() && rTurret->sprite2D->sortingOrder == 15);
        CHECK(rTurret->sprite2D.has_value() && std::fabs(rTurret->sprite2D->maskTint.b - 1.0f) < 1e-4f);
        CHECK(rTurret->sprite2D.has_value() && rTurret->sprite2D->flipX == true);
        CHECK(rTurret->sprite2D.has_value() && rTurret->sprite2D->sliceName == "tr8");
    }

    // Drive Chassis into Siege mode and Fire Turret cannon
    const auto hChassis = world.Anim2DInstances().at(100u);
    const auto hTurret = world.Anim2DInstances().at(101u);
    CHECK(world.Anim2DRuntime().SetBool(hChassis, "Siege", true));
    CHECK(world.Anim2DRuntime().FireTrigger(hTurret, "Fire"));
    for (int f = 0; f < 10; ++f) world.StepPlayFrame(1.0 / 60.0);

    CHECK(world.Anim2DRuntime().GetCurrentStateName(hChassis) == "Siege_Idle");
    const EntityRecord* rTurretAfter = nullptr;
    for (const auto& le : world.LiveEntities()) {
        if (le.documentEntityId == 101u) {
            rTurretAfter = &le.resolved;
            break;
        }
    }
    CHECK(rTurretAfter != nullptr);
    if (rTurretAfter) {
        CHECK(std::fabs(rTurretAfter->localTransform.position.y - 0.28f) < 5e-3f);
    }
    CHECK(world.LiveParticleBursts2D().find(102u) != world.LiveParticleBursts2D().end());

    std::filesystem::remove_all(tmpDir, ec);
}

} // namespace

int main() {
    TestPreviewSpriteVisibility();
    TestDeterministicPhysics2DAnd3D();
    TestRaycastsAndOverlaps();
    TestWavLoaderSpatial3DAndAudioBuses();
    TestInputMapActionsAxesAndEdges();
    TestRealScriptVmGameplayBindings();
    TestSceneDocumentAutoWiringInEngineWorld();
#if defined(AERO_ENGINE_HAS_GAMEPACK_BRIDGE)
    TestAeroGui2GamePackBridgeZeroRtti();
#endif
    TestBox2DJoltOggQoaAnd2DProductionSuite();
    TestM4RenderingSkinningCharacter3DAndNavMesh();
    TestW13DSpringArmCapsulePhysicsMouseAndRealScriptSdk();
    TestUpdateTexture2DAndBatch2DSync();
    TestUnifiedMotionSpriteSocketAndSceneSink();
    TestTilemapRuntimeNav2DFlowFieldAndDynamicMask();
    TestSubCellNavShapesPathfindingAndWorldPosWalkable();
    TestAnimator2DComposedTankAndSocketParticles();

    if (gFailures != 0) {
        std::fprintf(stderr, "engine_runtime_physics_audio_tests FAILED (%d failures)\n", gFailures);
        return 1;
    }
    std::printf("engine_runtime_physics_audio_tests PASSED (Zero-RTTI /GR-)\n");
    return 0;
}
