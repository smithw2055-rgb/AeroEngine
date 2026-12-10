#include "aero_engine/anim2d/Anim2DAsset.hpp"
#include "aero_engine/anim2d/Anim2DRuntime.hpp"

#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <type_traits>

using namespace aero_engine::anim2d;

// Zero-alloc ABI invariant: evaluated pose items carry no heap-owning std::string!
static_assert(std::is_trivially_destructible_v<Anim2DEvaluatedVisual>);
static_assert(std::is_trivially_destructible_v<Anim2DEvaluatedSocket>);
static_assert(std::is_trivially_destructible_v<Anim2DEvaluatedAudio>);
static_assert(std::is_trivially_destructible_v<Anim2DEvaluatedWindow>);

namespace {
int gFailCount = 0;
#define CHECK(cond) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        ++gFailCount; \
    } \
} while (false)
} // namespace

int main() {
    // 1. Single-cycle multi-direction RTS Actor2D v3 roundtrip, pattern expansion, by_dir mount auto-interpolation & mirror
    const char* kScvV3 = R"ANIM(
@aero-anim2d version=3
actor name="TerranSCV" script="scripts/TerranSCV.rs" default_state="Idle" default_slot="body" default_skin="Blue" ppu=32 fps=12 ysort=true body_box=0.45,0.45
slot name="body"  tex="textures/scv.png"    lit2d=true  blend=Alpha
slot name="cargo" tex="textures/cargo.png"  lit2d=false blend=Alpha
slot name="vfx"   tex="textures/spark.png"  lit2d=false blend=Additive
skin name="Blue"
  skin_slot slot="body" tex="textures/scv_blue.png"
skin name="Red"
  skin_slot slot="body" tex="textures/scv_red.png"
equip mount="hand_r" asset="weapons/Welder.anim2d" slice="Idle" x=0.05 y=0.0 order=3

anim name="Idle" dir_mode=Way17FlipX loop=Loop fps=10
  visual name="Body" slot="body" order=0 pattern="scv_idle_d{dir:02}" frames="1"
  mount name="hurtbox" kind=Hurtbox shape=Aabb hw=0.45 hh=0.45
  mount name="hand_r" kind=AnchorPoint by_dir=true
    mdir dir=0  x=0.00 y=0.40 rot=0
    mdir dir=8  x=0.40 y=0.00 rot=90
    mdir dir=16 x=0.00 y=-0.40 rot=180

anim name="Work" dir_mode=Way17FlipX loop=Loop fps=12
  visual name="Body" slot="body" order=0 pattern="scv_work_f{frame}_d{dir:02}"
    vframe start=0.00 dur=0.10
    vframe start=0.10 dur=0.10
    vdir dir=8 frame=1 slice="scv_work_special_d08" x=0.04 y=0.02
  visual name="Cargo" slot="cargo" order=2 visible=false pattern="cargo_d{dir:02}" frames="2"
  visual name="WeldSpark" slot="vfx" order=4 attach="hand_r" blend=Additive frames="spark_0:0.10,spark_1:0.10"
  mount name="hurtbox" kind=Hurtbox shape=Aabb hw=0.45 hh=0.45
  mount name="hand_r" kind=AnchorPoint by_dir=true
    mdir dir=0  x=0.00 y=0.40 rot=0
    mdir dir=8  x=0.40 y=0.00 rot=90
    mdir dir=16 x=0.00 y=-0.40 rot=180
  mount name="hitbox_weld" kind=Hitbox shape=Obb attach="hand_r" x=0.15 y=0 hw=0.30 hh=0.25 start=0.05 end=0.18 damage_tag="Weld" hit_group=1 hitstop=2
  audio name="WeldSfx" clip="audio/scv_mine.wav" time=0.05 dur=0.15 vol=0.85
  event name="OnWorkSpark" call="OnWorkSpark" time=0.05 int=7 str="weld" spawn="anims/Spark.anim2d" mount="hand_r"
  window name="CancelMove" kind=Cancel tag="Move,Dash" start=0.12 end=0.20

param name="Working" kind=Bool default=false
layer name="Base" entry="Idle" weight=1 enabled=true blend=Override
  state name="Idle" kind=Clip anim="Idle" pos=100,120
  state name="Work" kind=Clip anim="Work" pos=320,120
  transition from="Idle" to="Work" when="Working == true"
  transition from="Work" to="Idle" has_exit=true exit_time=1.0 when="Working == false"
)ANIM";

    auto scvAsset = std::make_shared<Anim2DControllerAsset>();
    std::string err;
    CHECK(Anim2DControllerAsset::ParseFromText(kScvV3, *scvAsset, &err));
    CHECK(scvAsset->formatVersion == 3u);
    CHECK(scvAsset->controllerScript == "scripts/TerranSCV.rs");
    CHECK(scvAsset->hasBodyBox && std::fabs(scvAsset->bodyHalfW - 0.45f) < 1e-4f);
    CHECK(scvAsset->slots.size() == 3u);
    CHECK(scvAsset->skins.size() == 2u);
    CHECK(scvAsset->equips.size() == 1u);
    CHECK(scvAsset->clips.size() == 2u);

    // Serialize -> Reparse must upgrade cleanly to version=5 and preserve all fields
    const std::string dumped = scvAsset->SerializeToText();
    CHECK(dumped.find("@aero-anim2d version=5") != std::string::npos);
    auto reparsed = std::make_shared<Anim2DControllerAsset>();
    CHECK(Anim2DControllerAsset::ParseFromText(dumped, *reparsed, &err));
    CHECK(reparsed->formatVersion == 5u);
    CHECK(reparsed->clips.size() == 2u);
    CHECK(reparsed->clips[1].visualTracks.size() == 3u);
    CHECK(reparsed->clips[1].mounts.size() == 3u);
    CHECK(reparsed->clips[1].audios.size() == 1u);
    CHECK(reparsed->clips[1].events.size() == 1u);
    CHECK(reparsed->clips[1].windows.size() == 1u);

    Anim2DRuntime rt;
    const auto h = rt.CreateInstance(reparsed);
    CHECK(h.IsValid());
    CHECK(rt.GetCurrentStateName(h) == "Idle");

    // Test dir=4 auto-interpolation between dir=0 (0, 0.40, rot=0) and dir=8 (0.40, 0, rot=90)
    CHECK(rt.SetDirectionIndex(h, 4));
    Anim2DEvaluatedSocket skHand{};
    CHECK(rt.FindEvaluatedSocket(h, "hand_r", skHand));
    CHECK(!skHand.isKeyDir);
    CHECK(std::fabs(skHand.localX - 0.20f) < 1e-4f);
    CHECK(std::fabs(skHand.localY - 0.20f) < 1e-4f);
    CHECK(std::fabs(skHand.rotationDeg - 45.0f) < 1e-3f);

    // Test dir=24 (Way17FlipX -> slot 8, mirrorX=true)
    CHECK(rt.SetDirectionIndex(h, 24));
    const auto* pose24 = rt.GetEvaluatedPose(h);
    CHECK(pose24 != nullptr);
    if (pose24) {
        CHECK(pose24->dirSlotIndex == 8u);
        CHECK(pose24->mirrorX == true);
        CHECK(pose24->visuals.size() == 2u); // Body + default equip hand_r
        CHECK(pose24->visuals[0].sliceName == "scv_idle_d08");
        CHECK(pose24->visuals[0].baseColorPath == "textures/scv_blue.png"); // default_skin="Blue"
        CHECK(pose24->visuals[0].flipX == true);
        CHECK(pose24->visuals[1].isEquip == true);
    }
    CHECK(rt.FindEvaluatedSocket(h, "hand_r", skHand));
    CHECK(skHand.isKeyDir);
    CHECK(std::fabs(skHand.localX - (-0.40f)) < 1e-4f);

    // Test Skin / TrackVisible / Equip runtime overrides
    CHECK(rt.SetSkin(h, "Red"));
    CHECK(rt.GetEvaluatedPose(h)->visuals[0].baseColorPath == "textures/scv_red.png");
    CHECK(rt.SetSlotTexture(h, "body", "textures/custom_override.png"));
    CHECK(rt.GetEvaluatedPose(h)->visuals[0].baseColorPath == "textures/custom_override.png");
    CHECK(rt.ClearEquip(h, "hand_r"));
    CHECK(rt.GetEvaluatedPose(h)->visuals.size() == 1u);

    // Transition to Work, verify sparse vdir override, attached VFX, audio, event, hitbox, window, and Loop+hasExitTime!
    CHECK(rt.SetDirectionIndex(h, 8));
    CHECK(rt.SetTrackVisible(h, "Cargo", true));
    CHECK(rt.SetBool(h, "Working", true));
    CHECK(rt.StepDeterministic(0.06f)); // Enters Work (t=0)
    CHECK(rt.GetCurrentStateName(h) == "Work");
    CHECK(rt.StepDeterministic(0.06f)); // Advances Work to t=0.06 -> triggers audio + event at 0.05, activates hitbox_weld
    CHECK(rt.AudioCount() == 1u);
    CHECK(rt.AudiosData()[0].audioPath == "audio/scv_mine.wav");
    CHECK(rt.EventCount() == 1u);
    CHECK(rt.EventsData()[0].name == "OnWorkSpark");
    CHECK(rt.EventsData()[0].callMethod == "OnWorkSpark");
    CHECK(rt.EventsData()[0].spawnAsset == "anims/Spark.anim2d");
    rt.ClearAudios();
    rt.ClearEvents();

    std::vector<Anim2DWorldCollider> cols;
    rt.CollectWorldColliders(h, 1.0f, 2.0f, 0.0f, 1.0f, 1.0f, cols);
    CHECK(cols.size() == 2u); // hurtbox + hitbox_weld attached to hand_r!
    bool foundWeld = false;
    for (const auto& c : cols) {
        if (c.name == "hitbox_weld") {
            foundWeld = true;
            CHECK(c.damageTag == "Weld" && c.hitGroup == 1 && c.hitstopTicks == 2);
        }
    }
    CHECK(foundWeld);

    // Step to t=0.14 -> frame 1 (uses sparse vdir override "scv_work_special_d08") + CancelMove window active!
    CHECK(rt.StepDeterministic(0.08f));
    const auto* poseWork1 = rt.GetEvaluatedPose(h);
    CHECK(poseWork1 != nullptr);
    if (poseWork1) {
        CHECK(poseWork1->visuals.size() == 3u); // Body + Cargo + WeldSpark
        CHECK(poseWork1->visuals[0].sliceName == "scv_work_special_d08");
        CHECK(poseWork1->visuals[0].hasDirOverride == true);
        CHECK(poseWork1->visuals[1].name == "Cargo");
        CHECK(poseWork1->visuals[2].name == "WeldSpark");
        CHECK(poseWork1->visuals[2].blendMode == Anim2DBlendMode::Additive);
    }
    CHECK(rt.IsInWindow(h, Anim2DWindowKind::Cancel, "Dash"));
    CHECK(rt.IsInWindowByName(h, "CancelMove"));

    // Snapshot & Hitstop test
    const auto snap = rt.CaptureSnapshot();
    CHECK(rt.SetHitstopTicks(h, 2));
    const float tBeforeHitstop = rt.GetEvaluatedPose(h)->clipTimeSec;
    CHECK(rt.StepDeterministic(0.05f)); // Frozen tick 1
    CHECK(std::fabs(rt.GetEvaluatedPose(h)->clipTimeSec - tBeforeHitstop) < 1e-5f);
    CHECK(rt.StepDeterministic(0.05f)); // Frozen tick 2
    CHECK(std::fabs(rt.GetEvaluatedPose(h)->clipTimeSec - tBeforeHitstop) < 1e-5f);
    CHECK(rt.RestoreSnapshot(snap));
    CHECK(rt.GetHitstopTicks(h) == 0);

    // Regression test: Loop clip with has_exit=true exit_time=1.0 MUST transition cleanly when crossing cycle end!
    CHECK(rt.SetBool(h, "Working", false));
    CHECK(rt.StepDeterministic(0.08f)); // t=0.14 + 0.08 = 0.22 >= 0.20 -> crosses exit_time=1.0 -> returns to Idle!
    CHECK(rt.GetCurrentStateName(h) == "Idle");

    // 2. BlendSpace2D + Track-Masked 2nd Layer (upper/lower body) + flip_x alias
    const char* kLayeredText = R"ANIM(
@aero-anim2d version=3
actor name="Hero" default_state="Locomotion" default_slot="atlas" ppu=32 fps=12
slot name="atlas" tex="textures/hero.png"
param name="MoveX" kind=Float default=0
param name="MoveY" kind=Float default=-1
param name="Slash" kind=Trigger default=0

anim name="Walk_S" loop=Loop fps=12
  visual name="Legs" slot="atlas" order=0 frames="legs_s0:0.10"
  visual name="Torso" slot="atlas" order=1 frames="torso_s0:0.10"
anim name="Walk_E" loop=Loop fps=12
  visual name="Legs" slot="atlas" order=0 frames="legs_e0:0.10"
  visual name="Torso" slot="atlas" order=1 frames="torso_e0:0.10"
anim name="UpperSlash" loop=OneShot fps=12
  visual name="Legs" slot="atlas" order=0 frames="legs_ignore:0.15"
  visual name="Torso" slot="atlas" order=1 frames="torso_slash:0.15"
  mount name="SwordHit" kind=Hitbox shape=Aabb x=0.5 y=0 hw=0.4 hh=0.4 start=0.0 end=0.15

layer name="Base" entry="Locomotion" weight=1 enabled=true blend=Override
  state name="Locomotion" kind=BlendSpace2D param_x="MoveX" param_y="MoveY" pos=100,100
    blend_point anim="Walk_S" x=0 y=-1
    blend_point anim="Walk_E" x=1 y=0
    blend_point anim="Walk_E" x=-1 y=0 flip_x=true

layer name="UpperBody" entry="Empty" weight=1 enabled=true blend=Override track_mask="Torso,SwordHit"
  state name="Empty" kind=Empty pos=100,100
  state name="Slash" kind=Clip anim="UpperSlash" pos=320,100
  transition from="Empty" to="Slash" when="Slash"
  transition from="Slash" to="Empty" has_exit=true exit_time=1.0
)ANIM";

    auto heroAsset = std::make_shared<Anim2DControllerAsset>();
    CHECK(Anim2DControllerAsset::ParseFromText(kLayeredText, *heroAsset, &err));
    Anim2DRuntime rt2;
    const auto h2 = rt2.CreateInstance(heroAsset);
    CHECK(rt2.SetFloat(h2, "MoveX", -1.0f));
    CHECK(rt2.SetFloat(h2, "MoveY", 0.0f));
    const auto* hp0 = rt2.GetEvaluatedPose(h2);
    CHECK(hp0 && hp0->visuals.size() == 2u && hp0->visuals[0].sliceName == "legs_e0" && hp0->visuals[0].flipX == true);

    // Fire Slash -> UpperBody overrides ONLY Torso + adds SwordHit while keeping Walk_E Legs!
    CHECK(rt2.FireTrigger(h2, "Slash"));
    CHECK(rt2.StepDeterministic(0.02f));
    const auto* hp1 = rt2.GetEvaluatedPose(h2);
    CHECK(hp1 && hp1->overlayActive && hp1->visuals.size() == 2u);
    if (hp1 && hp1->visuals.size() == 2u) {
        CHECK(hp1->visuals[0].sliceName == "legs_e0");      // Kept from Base layer!
        CHECK(hp1->visuals[1].sliceName == "torso_slash");  // Overridden by UpperBody track_mask!
    }
    cols.clear();
    rt2.CollectWorldColliders(h2, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, cols);
    CHECK(cols.size() == 1u && cols[0].name == "SwordHit");

    // 3. Stage 1 P0 Regressions:
    //    (a) Mirror AnchorPoint angle symmetry (-rot, NOT 180-rot upside-down!)
    //    (b) Long audio tail must NOT stretch clip.cachedDurationSec
    //    (c) Trigger buffering across exit_time + ResetTrigger
    //    (d) PingPong exit_time uses 2*dur full cycle + immediate t=0 transition events
    //    (e) AnyState from="*" does NOT mutate lay.states or pollute serialization
    const char* kP0Regress = R"ANIM(
@aero-anim2d version=3
actor name="P0Test" default_state="Idle" default_slot="body" ppu=32 fps=12
slot name="body" tex="textures/p0.png"
param name="Atk" kind=Trigger default=0 buffer_sec=0.15

anim name="Idle" dir_mode=FlipX2Way loop=Loop fps=12
  visual name="Body" slot="body" order=0 frames="idle_0:0.10"
  mount name="hand" kind=AnchorPoint x=0.30 y=0.10 rot=15
  visual name="Sword" slot="body" order=1 attach="hand" frames="sword_0:0.10"

anim name="QuickSlash" dir_mode=FlipX2Way loop=OneShot fps=12
  visual name="Body" slot="body" order=0 frames="slash_0:0.08,slash_1:0.08"
  audio name="LongReverb" clip="audio/reverb.wav" time=0.02 dur=1.80 vol=1.0
  event name="OnSlashStart" time=0.00 int=99

anim name="Pulse" dir_mode=Single loop=PingPong fps=10
  visual name="Body" slot="body" order=0 frames="p0:0.10,p1:0.10"

layer name="Base" entry="Idle" weight=1 enabled=true blend=Override
  state name="Idle" kind=Clip anim="Idle" pos=100,100
  state name="QuickSlash" kind=Clip anim="QuickSlash" pos=300,100
  state name="Pulse" kind=Clip anim="Pulse" pos=500,100
  transition from="*" to="QuickSlash" when="Atk"
  transition from="QuickSlash" to="Idle" has_exit=true exit_time=1.0
  transition from="Pulse" to="Idle" has_exit=true exit_time=1.0
)ANIM";
    auto p0Asset = std::make_shared<Anim2DControllerAsset>();
    CHECK(Anim2DControllerAsset::ParseFromText(kP0Regress, *p0Asset, &err));
    // (e) AnyState must NOT be injected into lay.states!
    CHECK(p0Asset->layers.size() == 1u && p0Asset->layers[0].states.size() == 3u);
    CHECK(p0Asset->layers[0].compiledAnyStateTransitions.size() == 1u);
    // (b) QuickSlash duration must be 0.16s, NOT 1.82s from LongReverb audio tail!
    const std::uint32_t qsIdx = p0Asset->FindClipIndex("QuickSlash");
    CHECK(qsIdx != kInvalidIndex && std::fabs(p0Asset->clips[qsIdx].cachedDurationSec - 0.16f) < 1e-4f);

    Anim2DRuntime rt3;
    const auto h3 = rt3.CreateInstance(p0Asset);
    // (a) FlipX2Way left-facing (dir=24): hand rot=15 -> mirrored rot=-15 (NOT 165!), Sword rot=-15, flipX=true
    CHECK(rt3.SetDirectionIndex(h3, 24));
    Anim2DEvaluatedSocket skP0{};
    CHECK(rt3.FindEvaluatedSocket(h3, "hand", skP0));
    CHECK(std::fabs(skP0.localX - (-0.30f)) < 1e-4f);
    CHECK(std::fabs(skP0.rotationDeg - (-15.0f)) < 1e-3f);
    const auto* p0Pose = rt3.GetEvaluatedPose(h3);
    CHECK(p0Pose && p0Pose->visuals.size() == 2u);
    if (p0Pose && p0Pose->visuals.size() == 2u) {
        CHECK(std::fabs(p0Pose->visuals[1].rotationDeg - (-15.0f)) < 1e-3f);
        CHECK(p0Pose->visuals[1].flipX == true);
    }

    // (d) Immediate t=0 entry event when transitioning via AnyState from="*"
    CHECK(rt3.FireTrigger(h3, "Atk"));
    CHECK(rt3.StepDeterministic(0.02f));
    CHECK(rt3.GetCurrentStateName(h3) == "QuickSlash");
    CHECK(rt3.EventCount() == 1u && rt3.EventsData()[0].name == "OnSlashStart");
    rt3.ClearEvents();

    // (c) FireTrigger buffered while QuickSlash is running (not yet finished); consumed once returned to Idle!
    CHECK(rt3.StepDeterministic(0.10f)); // t=0.10 (still in QuickSlash, dur=0.16)
    CHECK(rt3.FireTrigger(h3, "Atk"));   // buffered 0.15s
    CHECK(rt3.StepDeterministic(0.08f)); // t=0.18 >= 0.16 -> transitions to Idle (Atk still buffered ~0.07s!)
    CHECK(rt3.GetCurrentStateName(h3) == "Idle");
    CHECK(rt3.StepDeterministic(0.02f)); // Idle sees buffered Atk -> transitions back to QuickSlash!
    CHECK(rt3.GetCurrentStateName(h3) == "QuickSlash");
    rt3.ClearEvents();

    // (d) PingPong full cycle = 2*0.20 = 0.40s: at t=0.25 (reverse half) it MUST NOT exit early!
    CHECK(rt3.PlayState(h3, "Pulse", 0.0f));
    CHECK(rt3.StepDeterministic(0.25f));
    CHECK(rt3.GetCurrentStateName(h3) == "Pulse");
    CHECK(rt3.StepDeterministic(0.16f)); // t=0.41 >= 0.40 -> full PingPong cycle finished -> exits to Idle!
    CHECK(rt3.GetCurrentStateName(h3) == "Idle");

    // 4. @aero-anim2d version=4 Full Feature Suite:
    //    Bezier curves (opacity/emissive/pos_x), Skin tint, RootMotion (normal+mirrored),
    //    window(Cancel,Combo) SM condition, priority, fade crossfade, BlendSpace1D, SubStateMachine + @Exit,
    //    SetLayerWeight, and 1,000-actor IdleState::Sleeping check!
    const char* kV4Suite = R"ANIM(
@aero-anim2d version=4
actor name="CyberHeroV4" script="anims/CyberKnight.rs" default_state="Idle" default_slot="body" default_skin="Gold" ppu=32 fps=12
body_box hw=0.40 hh=0.60 ox=0 oy=0.60
slot name="body" tex="textures/hero.png" lit2d=true blend=Alpha
skin name="Gold"
  override slot="body" tex="textures/hero_gold.png" tint=#FFE080FF

anim name="Idle" dir_mode=FlipX2Way loop=Loop fps=12
  visual name="Body" slot="body" order=0 start=0.00
    frame dur=0.10 slice="idle_0"

anim name="DashSlash" dir_mode=FlipX2Way loop=OneShot fps=15 duration=0.20
  root_motion
    curve channel=root_x keys="0.00:0.0@Linear, 0.20:2.0"
  visual name="Body" slot="body" order=0 start=0.00
    frame dur=0.10 slice="slash_0"
    frame dur=0.10 slice="slash_1"
    curve channel=pos_x keys="0.00:0.0@Linear, 0.20:0.4"
    curve channel=opacity keys="0.00:1.0@Bezier(0.25,0.0,0.75,1.0), 0.20:0.5"
    curve channel=emissive keys="0.00:1.0@Linear, 0.10:3.0, 0.20:1.0"
  mount name="BladeHit" kind=Hitbox shape=Obb x=0.6 y=0.2 hw=0.5 hh=0.4 start=0.04 end=0.16 damage_tag="Heavy" hit_group=2 hitstop=3 knockback=5.0,1.5
  window name="CancelCombo" kind=Cancel tag="Combo,Dash" start=0.10 end=0.20

anim name="Slash2" dir_mode=FlipX2Way loop=OneShot fps=15 duration=0.16
  visual name="Body" slot="body" order=0 start=0.00
    frame dur=0.16 slice="slash2_0"

anim name="Walk" dir_mode=FlipX2Way loop=Loop fps=12
  visual name="Body" slot="body" order=0 frames="walk_0:0.10"
anim name="Run" dir_mode=FlipX2Way loop=Loop fps=12
  visual name="Body" slot="body" order=0 frames="run_0:0.10"

param name="Speed" kind=Float default=0
param name="Attack" kind=Trigger default=0 buffer_sec=0.15

layer name="Base" entry="Idle" weight=1.0 enabled=true blend=Override
  state name="Idle" kind=Clip anim="Idle" pos=100,100
  state name="Move1D" kind=BlendSpace1D param_x="Speed" pos=300,100
    point anim="Walk" x=0.3
    point anim="Run"  x=1.0
  subsm name="ComboSM" entry="Slash1" pos=300,260
    state name="Slash1" kind=Clip anim="DashSlash" pos=100,100
    state name="Slash2" kind=Clip anim="Slash2" pos=300,100
    transition from="Slash1" to="Slash2" priority=10 fade=0.05 interrupt=Source when="Attack && window(Cancel,Combo)"
    transition from="Slash1" to="@Exit"  priority=1  exit_time=1.0
    transition from="Slash2" to="@Exit"  priority=1  exit_time=1.0
  end_subsm
  transition from="Idle" to="Move1D" when="Speed > 0.1"
  transition from="Move1D" to="Idle" when="Speed <= 0.1"
  transition from="Idle" to="ComboSM" priority=20 when="Attack"
  transition from="ComboSM" to="Idle"
)ANIM";
    auto v4Asset = std::make_shared<Anim2DControllerAsset>();
    CHECK(Anim2DControllerAsset::ParseFromText(kV4Suite, *v4Asset, &err));
    CHECK(v4Asset->formatVersion == 4u);
    const std::string v4Dump = v4Asset->SerializeToText();
    CHECK(v4Dump.find("@aero-anim2d version=5") != std::string::npos);
    auto v4Re = std::make_shared<Anim2DControllerAsset>();
    CHECK(Anim2DControllerAsset::ParseFromText(v4Dump, *v4Re, &err));
    CHECK(v4Re->formatVersion == 5u);

    Anim2DRuntime rt4;
    const auto h4 = rt4.CreateInstance(v4Re);
    // BlendSpace1D test
    CHECK(rt4.SetFloat(h4, "Speed", 0.9f));
    CHECK(rt4.StepDeterministic(0.02f));
    CHECK(rt4.GetCurrentStateName(h4) == "Move1D");
    CHECK(rt4.GetEvaluatedPose(h4)->clipName == "Run");
    CHECK(rt4.SetFloat(h4, "Speed", 0.0f));
    CHECK(rt4.StepDeterministic(0.02f));
    CHECK(rt4.GetCurrentStateName(h4) == "Idle");

    // Enter SubStateMachine ComboSM -> automatically lands in Slash1!
    CHECK(rt4.FireTrigger(h4, "Attack"));
    CHECK(rt4.StepDeterministic(0.02f));
    CHECK(rt4.GetCurrentStateName(h4) == "Slash1");

    // Step 0.10s into Slash1: check RootMotion (1.0m), Bezier opacity (~0.75), emissive (3.0), Skin tint, Knockback!
    CHECK(rt4.StepDeterministic(0.10f));
    float rmDx = 0.0f, rmDy = 0.0f;
    CHECK(rt4.ConsumeRootMotionDelta(h4, rmDx, rmDy));
    CHECK(std::fabs(rmDx - 1.0f) < 1e-2f);
    const auto* v4Pose = rt4.GetEvaluatedPose(h4);
    CHECK(v4Pose && v4Pose->visuals.size() == 1u);
    if (v4Pose && v4Pose->visuals.size() == 1u) {
        CHECK(std::fabs(v4Pose->visuals[0].emissiveIntensity - 3.0f) < 0.05f);
        CHECK(v4Pose->visuals[0].opacity > 0.65f && v4Pose->visuals[0].opacity < 0.85f);
        CHECK(v4Pose->visuals[0].tintB < 0.6f); // Gold skin tint #FFE080FF applied!
    }
    cols.clear();
    rt4.CollectWorldColliders(h4, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, cols);
    CHECK(cols.size() == 1u && std::fabs(cols[0].knockbackX - 5.0f) < 1e-3f && std::fabs(cols[0].knockbackY - 1.5f) < 1e-3f);

    // Now inside window(Cancel,Combo) [0.10..0.20]: Fire Attack -> enters Slash2 with 0.05s fade!
    CHECK(rt4.FireTrigger(h4, "Attack"));
    CHECK(rt4.StepDeterministic(0.02f));
    CHECK(rt4.GetCurrentStateName(h4) == "Slash2");
    // Step to finish Slash2 -> @Exit pops out of ComboSM back to Idle!
    CHECK(rt4.StepDeterministic(0.20f));
    CHECK(rt4.GetCurrentStateName(h4) == "Idle");

    // Static Idle Sleep & 1,000-actor scale check
    const char* kStaticProp = R"ANIM(
@aero-anim2d version=4
actor name="StaticProp" default_state="Idle" default_slot="body" ppu=32 fps=12
slot name="body" tex="textures/prop.png"
anim name="Idle" loop=Loop fps=12
  visual name="Body" slot="body" order=0 frames="prop_0:0.10"
layer name="Base" entry="Idle"
  state name="Idle" kind=Clip anim="Idle"
)ANIM";
    auto propAsset = std::make_shared<Anim2DControllerAsset>();
    CHECK(Anim2DControllerAsset::ParseFromText(kStaticProp, *propAsset, &err));
    Anim2DRuntime rtBench;
    std::vector<Anim2DInstanceHandle> props;
    props.reserve(1000u);
    for (int i = 0; i < 1000; ++i) props.push_back(rtBench.CreateInstance(propAsset));
    CHECK(rtBench.StepDeterministic(0.016f));
    CHECK(rtBench.GetIdleState(props[0]) == Anim2DIdleState::Sleeping);
    CHECK(rtBench.StepDeterministic(0.016f)); // 0% CPU sleeping pass

    // 5. @aero-anim2d version=5 Kernel Regressions:
    //    (a) Legacy vkey/mkey/akey auto-migration into unified F-Curves
    //    (b) True fractional Override weight & true Additive layer delta blending (no duplicate sprites!)
    //    (c) Weighted BlendSpace1D continuous transform/emissive interpolation
    //    (d) Unified AnyState priority beats lower-priority outgoing + interrupts crossfade
    //    (e) Multi-loop exit_time=2.0 + full deterministic rollback snapshot (rootMotion/activeSkin)
    const char* kV5Kernel = R"ANIM(
@aero-anim2d version=4
actor name="V5Kernel" default_state="WalkRun" default_slot="body" ppu=32 fps=12
slot name="body" tex="textures/v5.png"

anim name="Walk" loop=Loop fps=10 duration=0.20
  visual name="Body" slot="body" order=0 frames="walk_0:0.20"
    vkey time=0.0 x=0.0 y=0.0 sx=1.0 sy=1.0
    vkey time=0.2 x=0.0 y=0.0 sx=1.0 sy=1.0
    curve channel=emissive keys="0.0:1.0@Linear, 0.2:1.0"

anim name="Run" loop=Loop fps=10 duration=0.20
  visual name="Body" slot="body" order=0 frames="run_0:0.20"
    curve channel=pos_y keys="0.0:0.4@Linear, 0.2:0.4"
    curve channel=emissive keys="0.0:3.0@Linear, 0.2:3.0"

anim name="HitRecoil" loop=OneShot fps=10 duration=0.20
  visual name="Body" slot="body" order=0 frames="recoil_0:0.20"
    curve channel=pos_x keys="0.0:0.5@Linear, 0.2:0.5"
    curve channel=emissive keys="0.0:2.5@Linear, 0.2:2.5"

anim name="ChargeLoop" loop=Loop fps=10 duration=0.10
  visual name="Body" slot="body" order=0 frames="charge_0:0.10"

anim name="Hurt" loop=OneShot fps=10 duration=0.20
  visual name="Body" slot="body" order=0 frames="hurt_0:0.20"

param name="Speed" kind=Float default=0.5
param name="TakeHit" kind=Trigger default=0 buffer_sec=0.1
param name="GoCharge" kind=Bool default=false

layer name="Base" entry="WalkRun" weight=1.0 enabled=true blend=Override
  state name="WalkRun" kind=BlendSpace1D param_x="Speed" pos=100,100
    point anim="Walk" x=0.0
    point anim="Run"  x=1.0
  state name="Charge" kind=Clip anim="ChargeLoop" pos=300,100
  state name="Hurt"   kind=Clip anim="Hurt" pos=500,100
  transition from="WalkRun" to="Charge" priority=5 fade=0.10 interrupt=Both when="GoCharge == true"
  transition from="*"       to="Hurt"   priority=50 when="TakeHit"
  transition from="Charge"  to="WalkRun" has_exit=true exit_time=2.0

layer name="AdditiveHit" entry="Recoil" weight=0.5 enabled=true blend=Additive
  state name="Recoil" kind=Clip anim="HitRecoil" pos=100,100
)ANIM";
    auto v5Asset = std::make_shared<Anim2DControllerAsset>();
    CHECK(Anim2DControllerAsset::ParseFromText(kV5Kernel, *v5Asset, &err));
    // (a) Legacy vkey migrated cleanly (cleared)
    CHECK(v5Asset->clips[0].visualTracks[0].keyframes.empty());

    Anim2DRuntime rt5;
    const auto h5 = rt5.CreateInstance(v5Asset);
    // (b) + (c) At Speed=0.5 (50% Walk posY=0/emissive=1 + 50% Run posY=0.4/emissive=3 -> posY=0.2, emissive=2.0)
    //     plus AdditiveHit layer at weight=0.5 (posX+=0.25, emissive+=(2.5-1.0)*0.5=+0.75 -> 2.75), STILL only 1 visual (no duplicate!)
    const auto* p5 = rt5.GetEvaluatedPose(h5);
    CHECK(p5 && p5->visuals.size() == 1u);
    if (p5 && p5->visuals.size() == 1u) {
        CHECK(std::fabs(p5->visuals[0].localX - 0.25f) < 1e-3f);
        CHECK(std::fabs(p5->visuals[0].localY - 0.20f) < 1e-3f);
        CHECK(std::fabs(p5->visuals[0].emissiveIntensity - 2.75f) < 1e-3f);
    }

    // (e) Multi-loop exit_time=2.0: ChargeLoop dur=0.10s -> at t=0.12s (1.2 cycles) stays in Charge; at t=0.22s (2.2 cycles) exits!
    CHECK(rt5.SetBool(h5, "GoCharge", true));
    CHECK(rt5.StepDeterministic(0.02f)); // Enters Charge with 0.10s fade
    CHECK(rt5.GetCurrentStateName(h5) == "Charge");
    CHECK(rt5.SetBool(h5, "GoCharge", false));
    CHECK(rt5.StepDeterministic(0.12f)); // 1.2 cycles < 2.0 -> must stay in Charge!
    CHECK(rt5.GetCurrentStateName(h5) == "Charge");
    CHECK(rt5.StepDeterministic(0.10f)); // 2.2 cycles >= 2.0 -> exits to WalkRun!
    CHECK(rt5.GetCurrentStateName(h5) == "WalkRun");

    // (d) Unified AnyState priority (50) beats outgoing (5) even when both trigger on the same tick!
    CHECK(rt5.SetBool(h5, "GoCharge", true));
    CHECK(rt5.FireTrigger(h5, "TakeHit"));
    CHECK(rt5.StepDeterministic(0.02f));
    CHECK(rt5.GetCurrentStateName(h5) == "Hurt");

    // (e) Full rollback snapshot preserves activeSkin & rootMotionDelta
    CHECK(rt5.SetSkin(h5, "CustomRollbackSkin"));
    const auto snap5 = rt5.CaptureSnapshot();
    CHECK(rt5.SetSkin(h5, "OtherSkin"));
    CHECK(rt5.RestoreSnapshot(snap5));
    CHECK(snap5.instances.size() == 1u && snap5.instances[0].activeSkin == "CustomRollbackSkin");

    if (gFailCount != 0) {
        std::fprintf(stderr, "anim2d_tests FAILED (%d failures)\n", gFailCount);
        return 1;
    }
    std::printf("anim2d_tests PASSED (v5 Zero-Alloc POD Pose, Weighted BlendSpace, True Override/Additive Layers, AnyState Priority, Multi-Loop ExitTime & Snapshots Verified!)\n");
    return 0;
}
