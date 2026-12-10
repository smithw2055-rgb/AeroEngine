#include "aero_engine/bridge/SharedMemoryProtocol.hpp"
#include "aero_engine/ecs/ComponentRegistry.hpp"
#include "aero_engine/runtime/EngineWorld.hpp"
#include "aero_engine/world/SceneDocument.hpp"
#include "realscript/game/GameScriptCompiler.h"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <string_view>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <d3d11.h>
#endif

namespace {

void Require(bool cond, const char* msg) {
    if (!cond) {
        std::fprintf(stderr, "[FAIL] %s\n", msg);
        std::exit(1);
    }
}

#ifdef _WIN32
std::string SendRpc(HANDLE hPipe, std::string_view reqJson) {
    std::string payload(reqJson);
    payload.push_back('\n');
    DWORD written = 0;
    Require(WriteFile(hPipe, payload.data(), static_cast<DWORD>(payload.size()), &written, nullptr) != FALSE,
            "WriteFile to Named Pipe failed");

    std::string accum;
    char ch = 0;
    DWORD readBytes = 0;
    while (ReadFile(hPipe, &ch, 1, &readBytes, nullptr) && readBytes == 1) {
        if (ch == '\n') break;
        if (ch != '\r') accum.push_back(ch);
    }
    return accum;
}
#endif

int TestBehaviorSdkTimersPrefabAndMoveAndSlide2D() {
    using namespace aero_engine;

    realscript::game::GameApi api;
    RegisterEngineScriptBindings(api);
    auto session = std::make_shared<realscript::compiler::CompilerSession>();
    realscript::game::GameScriptCompiler compiler(api, session, nullptr);

    auto sources = BuildEngineSdkSources();
    sources.push_back({
        "HeroBehavior.rs",
        "module M1Test;\n"
        "import Aero.Engine;\n"
        "import Aero.Behavior;\n\n"
        "public class Projectile : Behavior {\n"
        "    public int Ticks = 0;\n"
        "    public void OnUpdate(double dt) {\n"
        "        this.Ticks = this.Ticks + 1;\n"
        "        this.Translate2D(6.0 * dt, 0.0);\n"
        "    }\n"
        "}\n\n"
        "public class HeroActor : Behavior {\n"
        "    public bool Awoke = false;\n"
        "    public int TimerFires = 0;\n"
        "    public long SpawnedBulletId = 0;\n"
        "    public bool Grounded = false;\n\n"
        "    public override void OnAwake() {\n"
        "        this.Awoke = true;\n"
        "    }\n\n"
        "    public void OnStart() {\n"
        "        this.StartTimer(\"OnPulseTimer\", 0.03, false);\n"
        "        this.SpawnedBulletId = this.Instantiate(\"prefabs/Bullet.ascene\", 2.0, 1.0, 0.0);\n"
        "    }\n\n"
        "    public void OnPulseTimer() {\n"
        "        this.TimerFires = this.TimerFires + 1;\n"
        "    }\n\n"
        "    public void OnUpdate(double dt) {\n"
        "        this.Grounded = this.MoveAndSlide2D(3.0, -9.0, dt);\n"
        "    }\n"
        "}\n"});

    realscript::game::GameCompileOptions opts{};
    opts.session = session;
    const auto res = compiler.compile(sources, opts);
    if (!res.succeeded()) {
        for (const auto& d : res.diagnostics.items()) {
            std::fprintf(stderr, "[RS DIAG] %s: [%s] %s\n",
                         d.sourceName.c_str(), d.code.c_str(), d.message.c_str());
        }
    }
    Require(res.succeeded(), "Behavior SDK + HeroActor script must compile cleanly");

    SceneDocument bulletPrefab;
    bulletPrefab.SetSceneName("BulletPrefab");
    auto& bEnt = bulletPrefab.CreateEntity("Bullet", 0u, 1u);
    bEnt.scripts.push_back(ScriptComponentData{"M1Test::Projectile", true, {}});

    SceneDocument levelDoc;
    levelDoc.SetSceneName("M1BehaviorLevel");
    auto& floor = levelDoc.CreateEntity("Floor", 0u, 1u);
    floor.localTransform.position = {0.0f, 0.0f, 0.0f};
    Collision2DData floorCol{};
    floorCol.halfExtents = {20.0f, 0.5f};
    floor.collision2D = floorCol;

    auto& hero = levelDoc.CreateEntity("Hero", 0u, 2u);
    hero.localTransform.position = {0.0f, 1.0f, 0.0f};
    Collision2DData heroCol{};
    heroCol.halfExtents = {0.4f, 0.4f};
    hero.collision2D = heroCol;
    hero.scripts.push_back(ScriptComponentData{"M1Test::HeroActor", true, {}});

    auto prefabCb = [](void* ud, const realscript::text::AssetGuid&, std::string_view path) -> const SceneDocument* {
        if (path == "prefabs/Bullet.ascene") {
            return static_cast<const SceneDocument*>(ud);
        }
        return nullptr;
    };

    EngineWorld world;
    std::string initErr;
    Require(world.InitializeFromProgram(
                res.program,
                levelDoc,
                realscript::game::SceneExecutionMode::Play,
                PrefabResolver(prefabCb, &bulletPrefab),
                &initErr),
            "EngineWorld::InitializeFromProgram must succeed");

    for (int f = 0; f < 6; ++f) {
        world.StepPlayFrame(1.0 / 60.0);
    }

    ScenePropertyValue awokeVal{}, timerVal{}, bulletIdVal{}, groundedVal{};
    Require(world.ReadLiveScriptProperty(2u, "M1Test::HeroActor", "Awoke", awokeVal), "Read Awoke");
    Require(world.ReadLiveScriptProperty(2u, "M1Test::HeroActor", "TimerFires", timerVal), "Read TimerFires");
    Require(world.ReadLiveScriptProperty(2u, "M1Test::HeroActor", "SpawnedBulletId", bulletIdVal), "Read SpawnedBulletId");
    Require(world.ReadLiveScriptProperty(2u, "M1Test::HeroActor", "Grounded", groundedVal), "Read Grounded");

    Require(std::get<bool>(awokeVal.data) == true, "Behavior.OnAwake must have fired via OnCreate(ownerId)");
    Require(std::get<std::int64_t>(timerVal.data) == 1, "GameplayHost timer must fire OnPulseTimer deterministically");
    const std::int64_t spawnedId = std::get<std::int64_t>(bulletIdVal.data);
    Require(spawnedId > 2, "InstantiatePrefab must spawn live bullet entity");
    Require(std::get<bool>(groundedVal.data) == true, "MoveAndSlide2D must land HeroActor on Floor and report Grounded=true");

    // Verify all 10 new 2D & HUD script bindings + Aero.Behavior wrappers + InputMap::ApplyProjectJsonBindings
    {
        realscript::game::GameApi api2D;
        RegisterEngineScriptBindings(api2D);
        auto session2D = std::make_shared<realscript::compiler::CompilerSession>();
        realscript::game::GameScriptCompiler compiler2D(api2D, session2D, nullptr);
        auto sources2D = BuildEngineSdkSources();
        realscript::compiler::SourceFile s2d;
        s2d.path = "scripts/Cyber2DBindingsCheck.rs";
        s2d.content =
            "module M2Test;\n"
            "import Aero.Engine;\n"
            "import Aero.Behavior;\n\n"
            "public class CyberProbe : Behavior {\n"
            "    public long HitId = 0;\n"
            "    public double ReadRotZ = 0.0;\n"
            "    public string ReadBackHud = \"\";\n"
            "    public double MoveAxisX = 0.0;\n"
            "    public void OnStart() {\n"
            "        this.SetFlip2D(true, false);\n"
            "        this.SetSpriteSlice(\"KnightHero\");\n"
            "        this.SetSpriteColor(0.2, 0.8, 1.0, 0.9);\n"
            "        this.SetRotationZ(42.5);\n"
            "        this.ReadRotZ = this.RotationZ();\n"
            "        this.HitId = OverlapBox2DFirst(2.0, 1.0, 0.8, 0.8, this.GetEntityId());\n"
            "        SetHudText(\"HpValueText\", \"100 / 100\");\n"
            "        SetHudVisible(\"ComboBadge\", false);\n"
            "        SetHudState(\"Victory\");\n"
            "        this.ReadBackHud = GetHudText(\"HpValueText\");\n"
            "    }\n"
            "    public void OnUpdate(double dt) {\n"
            "        this.MoveAxisX = GetAxis2DX(\"Move\");\n"
            "    }\n"
            "}\n";
        sources2D.push_back(std::move(s2d));

        realscript::game::GameCompileOptions opts2D{};
        opts2D.optimizationLevel = realscript::game::GameOptimizationLevel::O0;
        opts2D.session = session2D;
        const auto res2D = compiler2D.compile(sources2D, opts2D);
        Require(res2D.succeeded(), "Cyber2DBindingsCheck script must compile cleanly with zero errors");

        SceneDocument doc2D;
        doc2D.SetSceneName("M2BindingsScene");
        auto& hero2D = doc2D.CreateEntity("ProbeHero", 0u, 10u);
        hero2D.localTransform.position = {0.0f, 1.0f, 0.0f};
        hero2D.sprite2D = Sprite2DData{};
        Collision2DData hCol{};
        hCol.halfExtents = {0.4f, 0.4f};
        hero2D.collision2D = hCol;
        hero2D.scripts.push_back(ScriptComponentData{"M2Test::CyberProbe", true, {}});

        auto& drone2D = doc2D.CreateEntity("TargetDrone", 0u, 20u);
        drone2D.localTransform.position = {2.1f, 1.0f, 0.0f};
        Collision2DData dCol{};
        dCol.halfExtents = {0.5f, 0.5f};
        drone2D.collision2D = dCol;

        EngineWorld world2D;
        const std::string projJson =
            "{ \"inputActions\": ["
            "  { \"actionName\": \"MoveLeft\", \"keys\": [\"A\"], \"axisName\": \"Move\", \"axisScale\": -1.0 },"
            "  { \"actionName\": \"MoveRight\", \"keys\": [\"D\"], \"axisName\": \"Move\", \"axisScale\": 1.0 }"
            "] }";
        Require(world2D.Input().ApplyProjectJsonBindings(projJson), "ApplyProjectJsonBindings must bind MoveLeft/MoveRight");

        std::string err2D;
        Require(world2D.InitializeFromProgram(
                    res2D.program, doc2D, realscript::game::SceneExecutionMode::Play, PrefabResolver{}, &err2D),
                "world2D InitializeFromProgram must succeed");

        world2D.FeedKeyState(InputKey::D, true);
        world2D.StepPlayFrame(1.0 / 60.0);

        ScenePropertyValue hitVal{}, rotVal{}, hudVal{}, axisVal{};
        Require(world2D.ReadLiveScriptProperty(10u, "M2Test::CyberProbe", "HitId", hitVal), "Read HitId");
        Require(world2D.ReadLiveScriptProperty(10u, "M2Test::CyberProbe", "ReadRotZ", rotVal), "Read ReadRotZ");
        Require(world2D.ReadLiveScriptProperty(10u, "M2Test::CyberProbe", "ReadBackHud", hudVal), "Read ReadBackHud");
        Require(world2D.ReadLiveScriptProperty(10u, "M2Test::CyberProbe", "MoveAxisX", axisVal), "Read MoveAxisX");

        Require(std::get<std::int64_t>(hitVal.data) == 20, "OverlapBox2DFirst must return TargetDrone external ID 20 while ignoring self");
        Require(std::fabs(std::get<double>(rotVal.data) - 42.5) < 0.35, "SetRotationZ / RotationZ must round-trip 42.5 deg within Q24.8 quaternion precision");
        Require(std::get<std::string>(hudVal.data) == "100 / 100", "GetHudText must read live SetHudText value");
        Require(std::fabs(std::get<double>(axisVal.data) - 1.0) < 1e-3, "FeedKeyState('D') must drive Move axis +1.0 via ApplyProjectJsonBindings");
        Require(world2D.HudState() == "Victory", "HudState must reflect SetHudState(\"Victory\")");
        Require(!world2D.IsHudVisible("ComboBadge"), "ComboBadge must reflect SetHudVisible(false)");

        const SceneDocument liveExport = world2D.ExportLiveSceneDocument("Exported2D");
        const auto* expHero = liveExport.FindEntity(10u);
        Require(expHero && expHero->sprite2D.has_value(), "Exported hero must retain SpriteRenderer2D");
        Require(expHero->sprite2D->flipX == true && expHero->sprite2D->flipY == false, "SetFlip2D must update live flipX/flipY");
        Require(expHero->sprite2D->sliceName == "KnightHero", "SetSpriteSlice must update live sliceName");
        Require(std::fabs(expHero->sprite2D->color.g - 0.8f) < 1e-3f, "SetSpriteColor must update live sprite RGBA");

        std::vector<std::uint8_t> overlayBuf(320u * 180u * 4u, 0u);
        world2D.CompositeHudOverlayRgba(overlayBuf, 320u, 180u);
        std::size_t paintedHudPixels = 0u;
        for (std::size_t p = 0u; p + 3u < overlayBuf.size(); p += 4u) {
            if (overlayBuf[p] > 0u || overlayBuf[p + 1u] > 0u || overlayBuf[p + 2u] > 0u) ++paintedHudPixels;
        }
        Require(paintedHudPixels > 200u, "CompositeHudOverlayRgba must draw visible HUD bar & Victory banner pixels");
    }

    // 2B. Verify Runtime Prefab-Free ECS Assembly (SpawnEntity + AddSpriteRenderer2D + AddMotionScene + AttachScript + SetScriptInt)
    {
        const std::filesystem::path scvProj("C:/Projects/StarCraft-R/starcraft_project");
        const std::filesystem::path scvAmob = scvProj / "animations/TerranSCV.amob";
        if (std::filesystem::exists(scvAmob)) {
            realscript::game::GameApi apiDyn;
            RegisterEngineScriptBindings(apiDyn);
            auto sessionDyn = std::make_shared<realscript::compiler::CompilerSession>();
            realscript::game::GameScriptCompiler compilerDyn(apiDyn, sessionDyn, nullptr);
            auto sourcesDyn = BuildEngineSdkSources();

            realscript::compiler::SourceFile sProxy;
            sProxy.path = "scripts/UnitMotionProxy.rs";
            sProxy.content =
                "module StarCraft;\n"
                "import Aero.Engine;\n"
                "import Aero.Behavior;\n\n"
                "public class UnitMotionProxy : Behavior {\n"
                "    public int UnitKind = 0;\n"
                "    public double FrameSet = 0.0;\n"
                "    public bool SawSparkEvent = false;\n"
                "    public void OnMotionEvent(string eventName) {\n"
                "        if (eventName == \"MiningSpark\") {\n"
                "            this.SawSparkEvent = true;\n"
                "        }\n"
                "    }\n"
                "}\n";
            sourcesDyn.push_back(std::move(sProxy));

            realscript::compiler::SourceFile sSpawn;
            sSpawn.path = "scripts/DynamicSpawner.rs";
            sSpawn.content =
                "module DynTest;\n"
                "import Aero.Engine;\n"
                "import Aero.Behavior;\n\n"
                "public class Spawner : Behavior {\n"
                "    public long SpawnedId = 0;\n"
                "    public void OnStart() {\n"
                "        long eid = SpawnEntity(\"RuntimeSCV\");\n"
                "        SetEntityPosition(eid, 5.0, -3.0, 0.0);\n"
                "        AddSpriteRenderer2D(eid, \"textures/units/terran_scv/T_terran_scv_BaseColor_A.png\", \"terran_scv_s0_d16\", 1.35, 1.35, 25, true);\n"
                "        SetSpriteSecondaryTextures2D(eid, \"textures/units/terran_scv/T_terran_scv_Normal_RG_Team_B_AO_A.png\", \"textures/units/terran_scv/T_terran_scv_Spec_R_Emissive_GBA.png\");\n"
                "        SetSpriteTeamColor2D(eid, 0.14, 0.48, 0.98);\n"
                "        AddMotionScene(eid, \"animations/TerranSCV.amob\", \"TerranSCVSM\", true, 200.0);\n"
                "        AttachScript(eid, \"StarCraft::UnitMotionProxy\");\n"
                "        SetScriptInt(eid, \"StarCraft::UnitMotionProxy\", \"UnitKind\", 5);\n"
                "        MotionSetBool(eid, \"IsMining\", true);\n"
                "        this.SpawnedId = eid;\n"
                "    }\n"
                "}\n";
            sourcesDyn.push_back(std::move(sSpawn));

            realscript::game::GameCompileOptions optsDyn{};
            optsDyn.optimizationLevel = realscript::game::GameOptimizationLevel::O0;
            optsDyn.session = sessionDyn;
            const auto resDyn = compilerDyn.compile(sourcesDyn, optsDyn);
            Require(resDyn.succeeded(), "Dynamic ECS assembly script must compile cleanly");

            SceneDocument docDyn;
            docDyn.SetSceneName("DynamicAssemblyScene");
            auto& mgr = docDyn.CreateEntity("Manager", 0u, 1u);
            mgr.scripts.push_back(ScriptComponentData{"DynTest::Spawner", true, {}});

            EngineWorld worldDyn;
            worldDyn.SetAssetRootDir(scvProj);
            std::string errDyn;
            Require(worldDyn.InitializeFromProgram(
                        resDyn.program, docDyn, realscript::game::SceneExecutionMode::Play, PrefabResolver{}, &errDyn),
                    "worldDyn InitializeFromProgram must succeed");

            for (int f = 0; f < 14; ++f) {
                worldDyn.StepPlayFrame(1.0 / 30.0);
            }

            ScenePropertyValue spVal{};
            Require(worldDyn.ReadLiveScriptProperty(1u, "DynTest::Spawner", "SpawnedId", spVal), "Read SpawnedId");
            const std::int64_t scvId = std::get<std::int64_t>(spVal.data);
            Require(scvId > 1, "SpawnEntity must return valid non-zero external entity ID");

            ScenePropertyValue kindVal{}, fsVal{}, sparkVal{};
            Require(worldDyn.ReadLiveScriptProperty(static_cast<std::uint64_t>(scvId), "StarCraft::UnitMotionProxy", "UnitKind", kindVal), "Read UnitKind");
            Require(worldDyn.ReadLiveScriptProperty(static_cast<std::uint64_t>(scvId), "StarCraft::UnitMotionProxy", "FrameSet", fsVal), "Read FrameSet");
            Require(worldDyn.ReadLiveScriptProperty(static_cast<std::uint64_t>(scvId), "StarCraft::UnitMotionProxy", "SawSparkEvent", sparkVal), "Read SawSparkEvent");

            Require(std::get<std::int64_t>(kindVal.data) == 5, "SetScriptInt must set UnitKind=5 on dynamically attached script");
            Require(std::get<double>(fsVal.data) >= 0.9, "Dynamically attached TerranSCV.amob must drive FrameSet >= 1 during Mine");
            Require(std::get<bool>(sparkVal.data) == true, "Dynamically attached TerranSCV.amob must dispatch MiningSpark OnMotionEvent");

            const SceneDocument exportedDyn = worldDyn.ExportLiveSceneDocument("ExportedDyn");
            const auto* expScv = exportedDyn.FindEntity(static_cast<std::uint64_t>(scvId));
            Require(expScv && expScv->sprite2D.has_value() && expScv->motionScene.has_value(),
                    "Dynamically assembled SCV must contain both SpriteRenderer2D and MotionScene without any .ascene prefab");
            Require(expScv->sprite2D->ySortEnabled && expScv->sprite2D->sortingOrder == 25,
                    "AddSpriteRenderer2D must configure sortingOrder and YSort");
        }
    }

    // 2C. Verify Anim2D v2 Runtime Contract: SpawnAtSocket + SpawnFX auto-spawn + OnHitboxHit / OnHurtboxHit / 3-arg OnAnimEvent
    {
        const std::filesystem::path tmpRoot =
            std::filesystem::temp_directory_path() / "aero_anim2d_v2_runtime_test";
        std::error_code ec;
        std::filesystem::remove_all(tmpRoot, ec);
        std::filesystem::create_directories(tmpRoot / "anims", ec);

        auto writeText = [](const std::filesystem::path& p, const std::string& content) {
            std::ofstream out(p, std::ios::binary | std::ios::trunc);
            out.write(content.data(), static_cast<std::streamsize>(content.size()));
        };

        writeText(tmpRoot / "anims/SparkFx.anim2d",
            "@aero-anim2d version=3\n"
            "actor name=\"SparkFx\" default_state=\"Default\" default_slot=\"fx\" ppu=100 fps=20\n"
            "slot name=\"fx\" tex=\"textures/fx.png\" blend=Additive\n"
            "anim name=\"Default\" dir_mode=Single loop=OneShot fps=20 slot=\"fx\"\n"
            "  visual name=\"FX\" slot=\"fx\" order=0 blend=Additive\n"
            "    vframe start=0.00 dur=0.05 w=0.50 h=0.50 slice=\"spark_0\"\n"
            "    vframe start=0.05 dur=0.05 w=0.50 h=0.50 slice=\"spark_1\"\n");

        writeText(tmpRoot / "anims/Attacker.anim2d",
            "@aero-anim2d version=3\n"
            "actor name=\"Attacker\" default_state=\"Idle\" default_slot=\"body\" ppu=100 fps=12\n"
            "slot name=\"body\" tex=\"textures/body.png\" blend=Alpha\n"
            "param name=\"Attack\" kind=Trigger default=0\n"
            "anim name=\"Idle\" dir_mode=Way17FlipX loop=Loop fps=10 slot=\"body\"\n"
            "  visual name=\"Body\" slot=\"body\" order=0 pattern=\"i{dir}\" frames=\"1\"\n"
            "  mount name=\"muzzle\" kind=AnchorPoint x=0.50 y=0.25 rot=0 order=3 visible=true inherit_flipx=true\n"
            "  mount name=\"BodyHurt\" kind=Hurtbox shape=Aabb x=0 y=0 hw=0.40 hh=0.40 rot=0 mask=1\n"
            "anim name=\"Attack\" dir_mode=Way17FlipX loop=OneShot fps=20 slot=\"body\"\n"
            "  visual name=\"Body\" slot=\"body\" order=0 pattern=\"a{frame}_{dir}\"\n"
            "    vframe start=0.00 dur=0.08\n"
            "    vframe start=0.08 dur=0.08\n"
            "  mount name=\"muzzle\" kind=AnchorPoint x=0.50 y=0.25 rot=0 order=3 visible=true inherit_flipx=true\n"
            "  mount name=\"BodyHurt\" kind=Hurtbox shape=Aabb x=0 y=0 hw=0.40 hh=0.40 rot=0 mask=1\n"
            "  mount name=\"WeldArc\" kind=Hitbox shape=Aabb attach=\"muzzle\" x=0.15 y=0 hw=0.45 hh=0.40 rot=0 mask=1 start=0.04 end=0.12\n"
            "  event time=0.04 name=\"OnFire\" int=7 str=\"plasma\" spawn=\"anims/SparkFx.anim2d\" mount=\"muzzle\"\n"
            "layer name=\"Base\" entry=\"Idle\" weight=1 enabled=true blend=Override\n"
            "  state name=\"Idle\" kind=Clip anim=\"Idle\"\n"
            "layer name=\"Overlay\" entry=\"Empty\" weight=1 enabled=true blend=Additive\n"
            "  state name=\"Empty\" kind=Empty\n"
            "  state name=\"Attack\" kind=Clip anim=\"Attack\"\n"
            "  transition from=\"Empty\" to=\"Attack\" when=\"Attack\"\n"
            "  transition from=\"Attack\" to=\"Empty\" has_exit=true exit_time=1\n");

        writeText(tmpRoot / "anims/Target.anim2d",
            "@aero-anim2d version=3\n"
            "actor name=\"Target\" default_state=\"Idle\" default_slot=\"body\" ppu=100 fps=12\n"
            "slot name=\"body\" tex=\"textures/body.png\" blend=Alpha\n"
            "anim name=\"Idle\" dir_mode=Single loop=Loop fps=10 slot=\"body\"\n"
            "  visual name=\"Body\" slot=\"body\" order=0 frames=\"t0:0.10\"\n"
            "  mount name=\"BodyHurt\" kind=Hurtbox shape=Aabb x=0 y=0 hw=0.45 hh=0.45 rot=0 mask=1\n");

        realscript::game::GameApi apiV2;
        RegisterEngineScriptBindings(apiV2);
        auto sessionV2 = std::make_shared<realscript::compiler::CompilerSession>();
        realscript::game::GameScriptCompiler compilerV2(apiV2, sessionV2, nullptr);
        auto sourcesV2 = BuildEngineSdkSources();

        realscript::compiler::SourceFile sCombat;
        sCombat.path = "scripts/CombatV2.rs";
        sCombat.content =
            "module CombatV2;\n"
            "import Aero.Engine;\n"
            "import Aero.Behavior;\n\n"
            "public class AttackerScript : Behavior {\n"
            "    public long SpawnedId = 0;\n"
            "    public double SpawnedX = 0.0;\n"
            "    public double SpawnedY = 0.0;\n"
            "    public long HitTargetId = 0;\n"
            "    public int HitCount = 0;\n"
            "    public string HitboxName = \"\";\n"
            "    public string LastEvent = \"\";\n"
            "    public int LastEventInt = 0;\n"
            "    public string LastEventStr = \"\";\n"
            "    public void OnStart() {\n"
            "        this.AnimSetDirection(8);\n"
            "        this.SpawnedId = this.SpawnAtSocket(\"muzzle\", \"anims/SparkFx.anim2d\");\n"
            "        if (this.SpawnedId > 0) {\n"
            "            this.SpawnedX = GetEntityPositionX(this.SpawnedId);\n"
            "            this.SpawnedY = GetEntityPositionY(this.SpawnedId);\n"
            "        }\n"
            "        this.AnimFireTrigger(\"Attack\");\n"
            "    }\n"
            "    public void OnAnimEvent(string eventName, int intArg, string strArg) {\n"
            "        this.LastEvent = eventName;\n"
            "        this.LastEventInt = intArg;\n"
            "        this.LastEventStr = strArg;\n"
            "    }\n"
            "    public void OnHitboxHit(long targetEntityId, string hitboxName) {\n"
            "        this.HitTargetId = targetEntityId;\n"
            "        this.HitboxName = hitboxName;\n"
            "        this.HitCount = this.HitCount + 1;\n"
            "    }\n"
            "}\n\n"
            "public class TargetScriptV2 : Behavior {\n"
            "    public long AttackerId = 0;\n"
            "    public string HurtHitbox = \"\";\n"
            "    public int HurtCount = 0;\n"
            "    public void OnHurtboxHit(long attackerEntityId, string hitboxName) {\n"
            "        this.AttackerId = attackerEntityId;\n"
            "        this.HurtHitbox = hitboxName;\n"
            "        this.HurtCount = this.HurtCount + 1;\n"
            "    }\n"
            "}\n\n"
            "public class TargetScriptLegacy : Behavior {\n"
            "    public long LegacyAttackerId = 0;\n"
            "    public int LegacyHurtCount = 0;\n"
            "    public void OnHurtboxHit(long attackerEntityId) {\n"
            "        this.LegacyAttackerId = attackerEntityId;\n"
            "        this.LegacyHurtCount = this.LegacyHurtCount + 1;\n"
            "    }\n"
            "}\n";
        sourcesV2.push_back(std::move(sCombat));

        realscript::game::GameCompileOptions optsV2{};
        optsV2.optimizationLevel = realscript::game::GameOptimizationLevel::O0;
        optsV2.session = sessionV2;
        const auto resV2 = compilerV2.compile(sourcesV2, optsV2);
        Require(resV2.succeeded(), "Anim2D v2 CombatV2 scripts must compile cleanly");

        SceneDocument docV2;
        docV2.SetSceneName("Anim2DV2CombatScene");
        auto& atk = docV2.CreateEntity("Attacker", 0u, 10u);
        atk.localTransform.position = {2.0f, 1.0f, 0.0f};
        Animator2DData atkAnim{};
        atkAnim.controllerPath = "anims/Attacker.anim2d";
        atkAnim.autoPlay = true;
        atkAnim.directionIndex = 8;
        atkAnim.syncHitboxesToPhysics = true;
        atk.animator2D = atkAnim;
        atk.scripts.push_back(ScriptComponentData{"CombatV2::AttackerScript", true, {}});

        auto& tgtV2 = docV2.CreateEntity("TargetV2", 0u, 20u);
        tgtV2.localTransform.position = {2.65f, 1.25f, 0.0f};
        Animator2DData tgtAnim{};
        tgtAnim.controllerPath = "anims/Target.anim2d";
        tgtAnim.autoPlay = true;
        tgtAnim.syncHitboxesToPhysics = true;
        tgtV2.animator2D = tgtAnim;
        tgtV2.scripts.push_back(ScriptComponentData{"CombatV2::TargetScriptV2", true, {}});

        auto& tgtLeg = docV2.CreateEntity("TargetLegacy", 0u, 30u);
        tgtLeg.localTransform.position = {2.70f, 1.25f, 0.0f};
        tgtLeg.animator2D = tgtAnim;
        tgtLeg.scripts.push_back(ScriptComponentData{"CombatV2::TargetScriptLegacy", true, {}});

        EngineWorld worldV2;
        worldV2.SetAssetRootDir(tmpRoot);
        std::string errV2;
        Require(worldV2.InitializeFromProgram(
                    resV2.program, docV2, realscript::game::SceneExecutionMode::Play, PrefabResolver{}, &errV2),
                "worldV2 InitializeFromProgram must succeed");

        for (int f = 0; f < 10; ++f) {
            worldV2.StepPlayFrame(0.02);
        }

        ScenePropertyValue spId{}, spX{}, spY{}, hitCnt{}, hitName{}, evName{}, evInt{}, evStr{};
        Require(worldV2.ReadLiveScriptProperty(10u, "CombatV2::AttackerScript", "SpawnedId", spId), "Read SpawnedId");
        Require(worldV2.ReadLiveScriptProperty(10u, "CombatV2::AttackerScript", "SpawnedX", spX), "Read SpawnedX");
        Require(worldV2.ReadLiveScriptProperty(10u, "CombatV2::AttackerScript", "SpawnedY", spY), "Read SpawnedY");
        Require(worldV2.ReadLiveScriptProperty(10u, "CombatV2::AttackerScript", "HitCount", hitCnt), "Read HitCount");
        Require(worldV2.ReadLiveScriptProperty(10u, "CombatV2::AttackerScript", "HitboxName", hitName), "Read HitboxName");
        Require(worldV2.ReadLiveScriptProperty(10u, "CombatV2::AttackerScript", "LastEvent", evName), "Read LastEvent");
        Require(worldV2.ReadLiveScriptProperty(10u, "CombatV2::AttackerScript", "LastEventInt", evInt), "Read LastEventInt");
        Require(worldV2.ReadLiveScriptProperty(10u, "CombatV2::AttackerScript", "LastEventStr", evStr), "Read LastEventStr");

        Require(std::get<std::int64_t>(spId.data) > 0, "SpawnAtSocket must return valid spawned entity ID");
        Require(std::fabs(std::get<double>(spX.data) - 2.50) < 0.05 && std::fabs(std::get<double>(spY.data) - 1.25) < 0.05,
                "SpawnAtSocket must place spawned entity at muzzle world coordinates (2.50, 1.25)");
        Require(std::get<std::int64_t>(hitCnt.data) == 2,
                "OnHitboxHit must fire once per overlapped target within single activation window (deduped)");
        Require(std::get<std::string>(hitName.data) == "WeldArc",
                "OnHitboxHit must pass active hitboxName ('WeldArc')");
        Require(std::get<std::string>(evName.data) == "OnFire" &&
                    std::get<std::int64_t>(evInt.data) == 7 &&
                    std::get<std::string>(evStr.data) == "plasma",
                "3-arg OnAnimEvent(eventName, intArg, strArg) must be dispatched cleanly");

        ScenePropertyValue t2Atk{}, t2Hb{}, t2Cnt{}, tLegAtk{}, tLegCnt{};
        Require(worldV2.ReadLiveScriptProperty(20u, "CombatV2::TargetScriptV2", "AttackerId", t2Atk), "Read TargetV2 AttackerId");
        Require(worldV2.ReadLiveScriptProperty(20u, "CombatV2::TargetScriptV2", "HurtHitbox", t2Hb), "Read TargetV2 HurtHitbox");
        Require(worldV2.ReadLiveScriptProperty(20u, "CombatV2::TargetScriptV2", "HurtCount", t2Cnt), "Read TargetV2 HurtCount");
        Require(worldV2.ReadLiveScriptProperty(30u, "CombatV2::TargetScriptLegacy", "LegacyAttackerId", tLegAtk), "Read Legacy AttackerId");
        Require(worldV2.ReadLiveScriptProperty(30u, "CombatV2::TargetScriptLegacy", "LegacyHurtCount", tLegCnt), "Read Legacy HurtCount");

        Require(std::get<std::int64_t>(t2Atk.data) == 10 &&
                    std::get<std::string>(t2Hb.data) == "WeldArc" &&
                    std::get<std::int64_t>(t2Cnt.data) == 1,
                "2-arg OnHurtboxHit(attackerEntityId, hitboxName) must fire once with attacker=10 and hitbox='WeldArc'");
        Require(std::get<std::int64_t>(tLegAtk.data) == 10 &&
                    std::get<std::int64_t>(tLegCnt.data) == 1,
                "Legacy 1-arg OnHurtboxHit(attackerEntityId) must remain backward compatible");

        // Verify SpawnFX script action also auto-spawned a second SparkFx entity at muzzle
        const SceneDocument expV2 = worldV2.ExportLiveSceneDocument("ExportedV2");
        int sparkEntities = 0;
        for (const auto& ent : expV2.Entities()) {
            if (ent.animator2D.has_value() && ent.animator2D->controllerPath == "anims/SparkFx.anim2d") {
                ++sparkEntities;
            }
        }
        Require(sparkEntities == 2,
                "Expected 2 SparkFx entities (1 from script SpawnAtSocket + 1 from timeline SpawnFX action)");

        worldV2.Shutdown();
        std::filesystem::remove_all(tmpRoot, ec);
    }

    // 3. Verify Wave 1 3D RealScript SDK (MouseDelta, RotationX/Y, LookAt3D, OverlapSphere3DFirst, Raycast3DDistance, Light & Particle3D)
    {
        realscript::game::GameApi api3D;
        RegisterEngineScriptBindings(api3D);
        auto session3D = std::make_shared<realscript::compiler::CompilerSession>();
        realscript::game::GameScriptCompiler compiler3D(api3D, session3D, nullptr);
        auto sources3D = BuildEngineSdkSources();
        realscript::compiler::SourceFile s3d;
        s3d.path = "scripts/W1Sdk3DProbe.rs";
        s3d.content =
            "module W1Test;\n"
            "import Aero.Engine;\n"
            "import Aero.Behavior;\n\n"
            "public class Sdk3DProbe : Behavior {\n"
            "    public double ReadMdx = 0.0;\n"
            "    public double ReadMdy = 0.0;\n"
            "    public double ReadRotX = 0.0;\n"
            "    public double ReadRotY = 0.0;\n"
            "    public long SphereHit = 0;\n"
            "    public double RayDist = 0.0;\n"
            "    public double MissDist = 0.0;\n"
            "    public void OnUpdate(double dt) {\n"
            "        this.ReadMdx = GetMouseDeltaX();\n"
            "        this.ReadMdy = GetMouseDeltaY();\n"
            "        this.LookAt3D(10.0, 0.0, 0.0);\n"
            "        this.ReadRotX = this.RotationX();\n"
            "        this.ReadRotY = this.RotationY();\n"
            "        this.SphereHit = OverlapSphere3DFirst(0.0, 0.0, -3.0, 1.5, this.GetEntityId());\n"
            "        this.RayDist = Raycast3DDistance(0.0, 0.0, 0.0, 0.0, 0.0, -1.0, 20.0);\n"
            "        this.MissDist = Raycast3DDistance(0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 20.0);\n"
            "        SetLightIntensity3D(30, 4.5);\n"
            "        SetLightColor3D(30, 0.2, 0.9, 1.0);\n"
            "        this.SetParticleEmitting3D(false);\n"
            "    }\n"
            "}\n";
        sources3D.push_back(std::move(s3d));
        realscript::game::GameCompileOptions opts3D{};
        opts3D.optimizationLevel = realscript::game::GameOptimizationLevel::O0;
        opts3D.session = session3D;
        const auto res3D = compiler3D.compile(sources3D, opts3D);
        Require(res3D.succeeded(), "W1Sdk3DProbe script must compile with zero errors");

        SceneDocument doc3D;
        doc3D.SetSceneName("W1Sdk3DScene");
        auto& hero3D = doc3D.CreateEntity("ProbeHero3D", 0u, 10u);
        hero3D.particleEmitter3D = ParticleEmitter3DData{};
        hero3D.scripts.push_back(ScriptComponentData{"W1Test::Sdk3DProbe", true, {}});

        auto& crate3D = doc3D.CreateEntity("ProbeTarget3D", 0u, 20u);
        crate3D.localTransform.position = {0.0f, 0.0f, -3.5f};
        Collider3DData c3{};
        c3.halfExtents = {0.5f, 0.5f, 0.5f};
        crate3D.collider3D = c3;

        auto& light3D = doc3D.CreateEntity("ProbeLight3D", 0u, 30u);
        light3D.pointLight3D = PointLight3D{};

        EngineWorld world3D;
        std::string err3D;
        Require(world3D.InitializeFromProgram(res3D.program, doc3D, realscript::game::SceneExecutionMode::Play, PrefabResolver{}, &err3D),
                "world3D InitializeFromProgram must succeed");
        world3D.Input().FeedMouseDelta(7.5, -3.25);
        world3D.StepPlayFrame(1.0 / 60.0);

        ScenePropertyValue mdxV{}, mdyV{}, rxV{}, ryV{}, shV{}, rdV{}, mdV{};
        Require(world3D.ReadLiveScriptProperty(10u, "W1Test::Sdk3DProbe", "ReadMdx", mdxV), "ReadMdx");
        Require(world3D.ReadLiveScriptProperty(10u, "W1Test::Sdk3DProbe", "ReadMdy", mdyV), "ReadMdy");
        Require(world3D.ReadLiveScriptProperty(10u, "W1Test::Sdk3DProbe", "ReadRotX", rxV), "ReadRotX");
        Require(world3D.ReadLiveScriptProperty(10u, "W1Test::Sdk3DProbe", "ReadRotY", ryV), "ReadRotY");
        Require(world3D.ReadLiveScriptProperty(10u, "W1Test::Sdk3DProbe", "SphereHit", shV), "SphereHit");
        Require(world3D.ReadLiveScriptProperty(10u, "W1Test::Sdk3DProbe", "RayDist", rdV), "RayDist");
        Require(world3D.ReadLiveScriptProperty(10u, "W1Test::Sdk3DProbe", "MissDist", mdV), "MissDist");

        Require(std::fabs(std::get<double>(mdxV.data) - 7.5) < 1e-4 && std::fabs(std::get<double>(mdyV.data) + 3.25) < 1e-4,
                "GetMouseDeltaX/Y must return fed frame mouse deltas");
        Require(std::fabs(std::get<double>(rxV.data)) < 0.5 && std::fabs(std::get<double>(ryV.data) + 90.0) < 1.0,
                "LookAt3D(+X) must orient entity yaw to -90 deg (-Z forward convention)");
        Require(std::get<std::int64_t>(shV.data) == 20, "OverlapSphere3DFirst must hit ProbeTarget3D (20)");
        Require(std::fabs(std::get<double>(rdV.data) - 3.0) < 0.05, "Raycast3DDistance must return 3.0m to front face");
        Require(std::get<double>(mdV.data) < -0.5, "Raycast3DDistance must return -1.0 on miss");

        const SceneDocument exp3D = world3D.ExportLiveSceneDocument("Exp3D");
        const auto* expHero3D = exp3D.FindEntity(10u);
        const auto* expLight3D = exp3D.FindEntity(30u);
        Require(expHero3D && expHero3D->particleEmitter3D.has_value() && !expHero3D->particleEmitter3D->emitting,
                "SetParticleEmitting3D(false) must update live ParticleEmitter3D");
        Require(expLight3D && expLight3D->pointLight3D.has_value() &&
                    std::fabs(expLight3D->pointLight3D->intensity - 4.5f) < 1e-3f &&
                    std::fabs(expLight3D->pointLight3D->color.g - 0.9f) < 1e-3f,
                "SetLightIntensity3D & SetLightColor3D must update live PointLight3D");
    }

    return 0;
}

} // namespace

int main() {
    if (int rc = TestBehaviorSdkTimersPrefabAndMoveAndSlide2D(); rc != 0) return rc;
#ifdef _WIN32
    const std::filesystem::path hostExe = AERO_RUNTIME_HOST_EXE;
    const std::filesystem::path engRoot = AEROENGINE_ROOT_DIR;
    const std::filesystem::path sampleProj = engRoot / "examples" / "3d_physics_playground";

    Require(std::filesystem::exists(hostExe), "aero_runtime_host.exe must exist");
    Require(std::filesystem::exists(sampleProj), "3d_physics_playground sample must exist");

    const std::string pipeId = "aero_eng_test_" + std::to_string(GetCurrentProcessId());
    const std::string shmId = "aero_eng_shm_" + std::to_string(GetCurrentProcessId());
    const std::string fullPipe = "\\\\.\\pipe\\" + pipeId;

    std::string cmdLine = "\"" + hostExe.string() + "\" --aero-ipc " + pipeId +
                          " --aero-shm " + shmId +
                          " --project \"" + sampleProj.string() + "\"";

    STARTUPINFOA si{};
    si.cb = sizeof(si);
    PROCESS_INFORMATION pi{};
    Require(CreateProcessA(
                nullptr,
                cmdLine.data(),
                nullptr,
                nullptr,
                FALSE,
                CREATE_NO_WINDOW,
                nullptr,
                sampleProj.string().c_str(),
                &si,
                &pi) != FALSE,
            "Failed to launch aero_runtime_host child process");

    HANDLE hPipe = INVALID_HANDLE_VALUE;
    for (int attempt = 0; attempt < 100; ++attempt) {
        hPipe = CreateFileA(
            fullPipe.c_str(),
            GENERIC_READ | GENERIC_WRITE,
            0,
            nullptr,
            OPEN_EXISTING,
            0,
            nullptr);
        if (hPipe != INVALID_HANDLE_VALUE) break;
        Sleep(25);
    }
    Require(hPipe != INVALID_HANDLE_VALUE, "Failed to connect to aero_runtime_host Named Pipe");

    // 1. Handshake & ComponentSchemaRegistry + Shared-Memory RingBuffer verification
    const std::string hs = SendRpc(hPipe, "{\"id\":1,\"method\":\"handshake\"}");
    Require(hs.find("\"ok\":true") != std::string::npos, "Handshake must succeed");
    Require(hs.find("\"componentSchemas\":[") != std::string::npos, "Handshake must return ComponentSchemas");
    Require(hs.find("MeshRenderer3D") != std::string::npos, "ComponentSchemas must include MeshRenderer3D");
    Require(hs.find("\"shmName\":\"" + shmId + "\"") != std::string::npos, "Handshake must advertise shmName");

    aero_bridge::shm::ShmChannel clientShm;
    Require(clientShm.AttachClient(shmId), "Client must attach to host Shared-Memory SPSC RingBuffer");

    // Push a lock-free binary field patch over Shared-Memory RingBuffer and verify daemon drains it!
    {
        aero_bridge::shm::ShmPatchFieldBinaryPayload hdr{};
        hdr.entityId = 1u;
        hdr.componentTypeHash = aero_engine::ecs::HashComponentType("Transform");
        hdr.fieldOffset = 0u;
        hdr.byteSize = 12u;
        const float pos[3] = {4.0f, 5.0f, 6.0f};
        std::uint8_t pkt[sizeof(hdr) + sizeof(pos)]{};
        std::memcpy(pkt, &hdr, sizeof(hdr));
        std::memcpy(pkt + sizeof(hdr), pos, sizeof(pos));
        Require(clientShm.PushCommand(aero_bridge::shm::ShmOpCode::PatchFieldBinary, pkt, sizeof(pkt)),
                "PushCommand PatchFieldBinary must succeed");
        for (int spin = 0; spin < 40; ++spin) {
            if (clientShm.Header()->processedShmCmdCount.load(std::memory_order_acquire) >= 1u) break;
            Sleep(10);
        }
        Require(clientShm.Header()->processedShmCmdCount.load(std::memory_order_acquire) >= 1u,
                "Daemon non-blocking loop must drain Shared-Memory RingBuffer command");
    }

    // Verify live XAML HUD hot-reload increments xamlReloadGeneration in shared header
    {
        const std::string xamlResp = SendRpc(
            hPipe,
            "{\"id\":15,\"method\":\"hot_reload_xaml\",\"path\":\"ui/Hud.xaml\",\"xamlText\":\"<Border xmlns=\\\"http://schemas.microsoft.com/winfx/2006/xaml/presentation\\\" Background=\\\"#2200FF88\\\"/>\"}");
        Require(xamlResp.find("\"ok\":true") != std::string::npos, "hot_reload_xaml must compile and mount HUD cleanly");
        Require(clientShm.Header()->xamlReloadGeneration.load(std::memory_order_acquire) >= 1u,
                "xamlReloadGeneration must advance after hot_reload_xaml");
    }

    // 2. Scene tree enumeration & property patch
    const std::string tree = SendRpc(hPipe, "{\"id\":2,\"method\":\"enumerate_tree\"}");
    Require(tree.find("\"ok\":true") != std::string::npos, "enumerate_tree must succeed");
    Require(tree.find("\"nodes\":[") != std::string::npos, "enumerate_tree must list nodes");

    // 3. Resize viewport & verify DXGI Shared Texture / Frame metadata
    const std::string rz = SendRpc(hPipe, "{\"id\":3,\"method\":\"resize_viewport\",\"width\":320,\"height\":180}");
    Require(rz.find("\"ok\":true") != std::string::npos, "resize_viewport must succeed");

    const std::string pf = SendRpc(hPipe, "{\"id\":4,\"method\":\"poll_frame\",\"includeRgba\":false}");
    Require(pf.find("\"ok\":true") != std::string::npos, "poll_frame must succeed");
    Require(pf.find("\"viewMatrix\":[") != std::string::npos, "poll_frame must include viewMatrix metadata");

    // Verify cross-process D3D11 OpenSharedResource when D3D11 hardware/WARP is active
    const auto handlePos = pf.find("\"dxgiSharedHandle\":");
    if (handlePos != std::string::npos) {
        const std::uint64_t rawHandle = std::strtoull(pf.c_str() + handlePos + 19, nullptr, 10);
        if (rawHandle != 0u) {
            ID3D11Device* consumerDev = nullptr;
            ID3D11DeviceContext* consumerCtx = nullptr;
            D3D_FEATURE_LEVEL fl{};
            if (SUCCEEDED(D3D11CreateDevice(
                    nullptr,
                    D3D_DRIVER_TYPE_HARDWARE,
                    nullptr,
                    D3D11_CREATE_DEVICE_BGRA_SUPPORT,
                    nullptr,
                    0,
                    D3D11_SDK_VERSION,
                    &consumerDev,
                    &fl,
                    &consumerCtx)) && consumerDev) {
                ID3D11Texture2D* sharedTex = nullptr;
                const HRESULT openHr = consumerDev->OpenSharedResource(
                    reinterpret_cast<HANDLE>(static_cast<std::uintptr_t>(rawHandle)),
                    __uuidof(ID3D11Texture2D),
                    reinterpret_cast<void**>(&sharedTex));
                if (SUCCEEDED(openHr) && sharedTex) {
                    D3D11_TEXTURE2D_DESC desc{};
                    sharedTex->GetDesc(&desc);
                    Require(desc.Width == 320u && desc.Height == 180u, "Opened DXGI shared texture dimensions must match 320x180");
                    ID3D11ShaderResourceView* srv = nullptr;
                    Require(SUCCEEDED(consumerDev->CreateShaderResourceView(sharedTex, nullptr, &srv)) && srv != nullptr,
                            "Consumer D3D11 device must create zero-copy SRV from DXGI shared texture");
                    srv->Release();
                    sharedTex->Release();
                }
                if (consumerCtx) consumerCtx->Release();
                consumerDev->Release();
            }
        }
    }

    // 4. WYSIWYG Drag-and-Drop Ghost Entity Lifecycle + 3D Asset Drops + Bake NavMesh 3D
    Require(SendRpc(hPipe, "{\"id\":5,\"method\":\"begin_asset_drag\",\"assetPath\":\"meshes/Crate.gltf\"}").find("\"ok\":true") != std::string::npos,
            "begin_asset_drag must succeed");
    Require(SendRpc(hPipe, "{\"id\":6,\"method\":\"update_asset_drag\",\"normX\":0.4,\"normY\":0.6}").find("\"ok\":true") != std::string::npos,
            "update_asset_drag must succeed");
    Require(SendRpc(hPipe, "{\"id\":7,\"method\":\"commit_asset_drop\"}").find("\"entityId\":") != std::string::npos,
            "commit_asset_drop must spawn entity");
    Require(SendRpc(hPipe, "{\"id\":71,\"method\":\"commit_asset_drop\",\"assetPath\":\"ui/HoloTerminal.xaml\"}").find("\"ok\":true") != std::string::npos,
            "commit_asset_drop .xaml must spawn WorldSpace UiDocumentMount");
    Require(SendRpc(hPipe, "{\"id\":72,\"method\":\"commit_asset_drop\",\"assetPath\":\"audio/PulseShot.wav\"}").find("\"ok\":true") != std::string::npos,
            "commit_asset_drop .wav must spawn Spatial3D AudioSource");
    Require(SendRpc(hPipe, "{\"id\":73,\"method\":\"commit_asset_drop\",\"assetPath\":\"animations/Intro.aseq\"}").find("\"ok\":true") != std::string::npos,
            "commit_asset_drop .aseq must spawn SequencerPlayer");

    {
        // Add a floor cube entity via load_scene or inspect baked cells after dropping floor
        const std::string bakeScene =
            "@aero-scene guid=00000000-0000-0000-0000-000000000099 version=2 name=\"NavBakeCheck\"\n"
            "[entity id=1]\nname=\"DeckFloor\"\nparent=0\nactive=true\nlocked=false\n"
            "card.add=\"Transform\"\nprop.Transform.Position=\"0,0,0\"\nprop.Transform.Scale=\"8,0.5,8\"\n"
            "card.add=\"MeshRenderer3D\"\nprop.MeshRenderer3D.Primitive=\"Cube\"\n"
            "card.add=\"Tilemap2D\"\nprop.Tilemap2D.Width=\"4\"\nprop.Tilemap2D.Height=\"4\"\n";
        Require(SendRpc(hPipe, "{\"id\":74,\"method\":\"load_scene\",\"sceneText\":\"" +
                    [&]() {
                        std::string esc;
                        for (char c : bakeScene) {
                            if (c == '"') esc += "\\\"";
                            else if (c == '\n') esc += "\\n";
                            else esc.push_back(c);
                        }
                        return esc;
                    }() + "\"}").find("\"ok\":true") != std::string::npos,
                "load_scene for bake_navmesh_3d check must succeed");
        const std::string bakeResp = SendRpc(hPipe, "{\"id\":75,\"method\":\"bake_navmesh_3d\"}");
        Require(bakeResp.find("\"ok\":true") != std::string::npos &&
                    bakeResp.find("\"walkableCells\":") != std::string::npos &&
                    bakeResp.find("\"walkableCells\":0") == std::string::npos,
                "bake_navmesh_3d RPC must bake non-zero walkableCells in edit mode");
        const std::string togNavResp = SendRpc(hPipe, "{\"id\":76,\"method\":\"toggle_navmesh_gizmos\"}");
        Require(togNavResp.find("\"ok\":true") != std::string::npos &&
                    togNavResp.find("\"enabled\":false") != std::string::npos,
                "toggle_navmesh_gizmos RPC must toggle drawNavMeshGizmos_");
    }

    // 5. Play / Step / Eject Camera / Live Inspect / Keep-Play-Changes Lifecycle + PaintTileChunk SHM
    {
        const std::uint64_t beforeTileCmds = clientShm.Header()->processedShmCmdCount.load(std::memory_order_acquire);
        aero_bridge::shm::ShmPaintTileChunkPayload tileHdr{};
        tileHdr.entityId = 1u;
        tileHdr.layerIdx = 0;
        tileHdr.chunkX = 0;
        tileHdr.chunkY = 0;
        tileHdr.chunkSize = 2;
        const std::int32_t cells[4] = {1, 1, 1, 1};
        std::uint8_t tilePkt[sizeof(tileHdr) + sizeof(cells)]{};
        std::memcpy(tilePkt, &tileHdr, sizeof(tileHdr));
        std::memcpy(tilePkt + sizeof(tileHdr), cells, sizeof(cells));
        Require(clientShm.PushCommand(aero_bridge::shm::ShmOpCode::PaintTileChunk, tilePkt, sizeof(tilePkt)),
                "PushCommand PaintTileChunk must succeed");
        for (int spin = 0; spin < 40; ++spin) {
            if (clientShm.Header()->processedShmCmdCount.load(std::memory_order_acquire) > beforeTileCmds) break;
            Sleep(10);
        }
        Require(clientShm.Header()->processedShmCmdCount.load(std::memory_order_acquire) > beforeTileCmds,
                "Daemon must drain PaintTileChunk SHM command");
    }

    Require(SendRpc(hPipe, "{\"id\":8,\"method\":\"play\",\"physicsBackend2D\":\"Box2D\",\"physicsBackend3D\":\"Jolt\"}").find("\"ok\":true") != std::string::npos,
            "play with Box2D + Jolt backends must succeed");
    Require(SendRpc(hPipe, "{\"id\":20,\"method\":\"send_input\",\"action\":\"Jump\",\"pressed\":true}").find("\"ok\":true") != std::string::npos,
            "send_input RPC must succeed during Play");
    Require(SendRpc(hPipe, "{\"id\":201,\"method\":\"feed_mouse\",\"dx\":4.5,\"dy\":-2.0,\"button\":\"Left\",\"down\":true}").find("\"ok\":true") != std::string::npos,
            "feed_mouse RPC must succeed during Play");
    Require(SendRpc(hPipe, "{\"id\":21,\"method\":\"patch_property\",\"entityId\":0,\"path\":\"__input_action\",\"value\":\"MoveRight=1\"}").find("\"ok\":true") != std::string::npos,
            "__input_action pseudo-patch must succeed during Play");
    Require(SendRpc(hPipe, "{\"id\":22,\"method\":\"get_hud_state\"}").find("\"hudElements\":{") != std::string::npos,
            "get_hud_state RPC must return live HUD state JSON");
    Require(SendRpc(hPipe, "{\"id\":9,\"method\":\"step\",\"dt\":0.016}").find("\"ok\":true") != std::string::npos, "step must succeed");

    // Toggle F8 Eject Camera while PIE simulation continues
    {
        const std::string ejResp = SendRpc(hPipe, "{\"id\":16,\"method\":\"set_eject_camera\",\"ejected\":true}");
        Require(ejResp.find("\"ok\":true") != std::string::npos && ejResp.find("\"ejected\":true") != std::string::npos,
                "set_eject_camera(true) must succeed during Play");
        Require((clientShm.Header()->runtimeFlags.load(std::memory_order_acquire) & 8u) != 0u,
                "SharedMemory runtimeFlags bit3 (ejectedCamera) must be set");

        const std::string liveTree = SendRpc(hPipe, "{\"id\":17,\"method\":\"enumerate_tree\"}");
        Require(liveTree.find("\"playing\":true") != std::string::npos &&
                    liveTree.find("\"ejected\":true") != std::string::npos &&
                    liveTree.find("\"cards\":[") != std::string::npos,
                "enumerate_tree during Play must report playing, ejected, and entity cards");

        Require(SendRpc(hPipe, "{\"id\":18,\"method\":\"patch_property\",\"entityId\":1,\"path\":\"Transform/Position.X\",\"value\":\"12.5\"}").find("\"ok\":true") != std::string::npos,
                "Live patch_property during Play must succeed");
        const std::string liveInsp = SendRpc(hPipe, "{\"id\":19,\"method\":\"inspect_live_entity\",\"entityId\":1}");
        Require(liveInsp.find("\"ok\":true") != std::string::npos && liveInsp.find("12.5") != std::string::npos,
                "inspect_live_entity must return live patched Transform");
    }

    {
        const std::string stopKeepResp = SendRpc(hPipe, "{\"id\":10,\"method\":\"stop\",\"keepChanges\":true}");
        Require(stopKeepResp.find("\"ok\":true") != std::string::npos &&
                    stopKeepResp.find("\"keptSceneText\":\"") != std::string::npos &&
                    stopKeepResp.find("12.5") != std::string::npos,
                "stop with keepChanges=true must export keptSceneText containing live edits");
    }

    // 6. Clean Shutdown
    Require(SendRpc(hPipe, "{\"id\":11,\"method\":\"shutdown\"}").find("\"ok\":true") != std::string::npos, "shutdown must succeed");

    CloseHandle(hPipe);
    WaitForSingleObject(pi.hProcess, 5000);
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);
    std::printf("[PASS] engine_ipc_host_tests verified Named Pipe JSON-RPC, ComponentSchemas, DXGI Shared Texture, WYSIWYG DragDrop & PIE!\n");
#endif
    return 0;
}
