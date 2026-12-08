#include "aero_engine/anim2d/Anim2DAsset.hpp"
#include "aero_engine/anim2d/Anim2DRuntime.hpp"

#include <cmath>
#include <cstdio>
#include <memory>
#include <string>

using namespace aero_engine::anim2d;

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
    const char* kTankText = R"ANIM(
@aero-anim2d version=1
actor name="TerranTankChassis" default_state="Tank_Idle" ppu=100 default_fps=12
material name="chassis" base="textures/units/terran_tank_body/T_TerranTankBody_BaseColor_A.png" packed_maps=true lit2d=true use_mask_tint=true blend=Alpha

socket_default name="turret" x=0.04 y=0.12 rot=0.0 order=5 visible=true inherit_flipx=true

param name="Speed" kind=Float default=0.0
param name="Siege" kind=Bool default=false

clip name="Tank_Idle" dir_mode=Way17FlipX loop=Loop fps=10 material="chassis"
  dir_row frame=0 slices="t_d0,t_d1,t_d2,t_d3,t_d4,t_d5,t_d6,t_d7,t_d8,t_d9,t_d10,t_d11,t_d12,t_d13,t_d14,t_d15,t_d16"

clip name="Tank_Move" dir_mode=Way17FlipX loop=Loop fps=12 material="chassis"
  dir_row frame=0 dur=0.1 slices="m0_d0,m0_d1,m0_d2,m0_d3,m0_d4,m0_d5,m0_d6,m0_d7,m0_d8,m0_d9,m0_d10,m0_d11,m0_d12,m0_d13,m0_d14,m0_d15,m0_d16"
  dir_row frame=1 dur=0.2 slices="m1_d0,m1_d1,m1_d2,m1_d3,m1_d4,m1_d5,m1_d6,m1_d7,m1_d8,m1_d9,m1_d10,m1_d11,m1_d12,m1_d13,m1_d14,m1_d15,m1_d16"
  socket name="turret" frame=1 x=0.06 y=0.15 visible=true order=6

clip name="Deploy" dir_mode=Way17FlipX loop=OneShot fps=10 material="chassis"
  dir_row frame=0 dur=0.1 slices="dp0_d0,dp0_d1,dp0_d2,dp0_d3,dp0_d4,dp0_d5,dp0_d6,dp0_d7,dp0_d8,dp0_d9,dp0_d10,dp0_d11,dp0_d12,dp0_d13,dp0_d14,dp0_d15,dp0_d16"
  dir_row frame=1 dur=0.1 slices="dp1_d0,dp1_d1,dp1_d2,dp1_d3,dp1_d4,dp1_d5,dp1_d6,dp1_d7,dp1_d8,dp1_d9,dp1_d10,dp1_d11,dp1_d12,dp1_d13,dp1_d14,dp1_d15,dp1_d16"
  event time=0.12 name="SiegeClamps" int=1 float=0.5 str="clamped"

clip name="Siege_Idle" dir_mode=Way17FlipX loop=Loop fps=8 material="chassis"
  dir_row frame=0 slices="sg_d0,sg_d1,sg_d2,sg_d3,sg_d4,sg_d5,sg_d6,sg_d7,sg_d8,sg_d9,sg_d10,sg_d11,sg_d12,sg_d13,sg_d14,sg_d15,sg_d16"
  socket name="turret" x=0.00 y=0.22 visible=true order=7

layer name="Base" entry="Tank_Idle"
  state name="Tank_Idle" kind=Clip clip="Tank_Idle" pos="100,100"
  state name="Tank_Move" kind=Clip clip="Tank_Move" pos="300,100"
  state name="Deploying" kind=Clip clip="Deploy" pos="200,250"
  state name="Siege_Idle" kind=Clip clip="Siege_Idle" pos="200,400"
  transition from="Tank_Idle" to="Tank_Move" cond="Speed>0.1"
  transition from="Tank_Move" to="Tank_Idle" cond="Speed<=0.1"
  transition from="*" to="Deploying" cond="Siege==true"
  transition from="Deploying" to="Siege_Idle" has_exit=true exit_time=1.0
)ANIM";

    auto tankAsset = std::make_shared<Anim2DControllerAsset>();
    std::string err;
    CHECK(Anim2DControllerAsset::ParseFromText(kTankText, *tankAsset, &err));

    const std::string dumped = tankAsset->SerializeToText();
    Anim2DControllerAsset reparsed;
    CHECK(Anim2DControllerAsset::ParseFromText(dumped, reparsed, &err));
    CHECK(reparsed.clips.size() == 4u);
    CHECK(reparsed.layers.size() == 1u);

    Anim2DRuntime rt;
    const auto h = rt.CreateInstance(tankAsset);
    CHECK(h.IsValid());
    CHECK(rt.GetCurrentStateName(h) == "Tank_Idle");

    // Check Way17FlipX dir=24 -> slot 8, flipX = true, socket X mirrored to -0.04
    CHECK(rt.SetDirectionIndex(h, 24));
    const auto* pose0 = rt.GetEvaluatedPose(h);
    CHECK(pose0 != nullptr);
    if (pose0) {
        CHECK(pose0->dirSlotIndex == 8u);
        CHECK(pose0->flipX == true);
        CHECK(pose0->sliceName == "t_d8");
    }
    Anim2DEvaluatedSocket skTurret{};
    CHECK(rt.FindEvaluatedSocket(h, "turret", skTurret));
    CHECK(std::fabs(skTurret.localX - (-0.04f)) < 1e-4f);
    CHECK(skTurret.flipX == true);

    // Move right (dir=8) -> Tank_Move -> frame 1 duration 0.2 and frame socket override
    CHECK(rt.SetDirectionIndex(h, 8));
    CHECK(rt.SetFloat(h, "Speed", 3.5f));
    CHECK(rt.StepDeterministic(0.05f));
    CHECK(rt.GetCurrentStateName(h) == "Tank_Move");
    CHECK(rt.StepDeterministic(0.12f));
    CHECK(rt.GetEvaluatedPose(h) && rt.GetEvaluatedPose(h)->frameIndex == 1u);
    CHECK(rt.GetEvaluatedPose(h) && rt.GetEvaluatedPose(h)->sliceName == "m1_d8");
    CHECK(rt.FindEvaluatedSocket(h, "turret", skTurret));
    CHECK(std::fabs(skTurret.localX - 0.06f) < 1e-4f);
    CHECK(std::fabs(skTurret.localY - 0.15f) < 1e-4f);

    // Trigger Siege deploy -> AnyState -> Deploying -> event fired -> Siege_Idle
    CHECK(rt.SetBool(h, "Siege", true));
    CHECK(rt.StepDeterministic(0.01f));
    CHECK(rt.GetCurrentStateName(h) == "Deploying");
    CHECK(rt.StepDeterministic(0.25f));
    bool sawClampEvent = false;
    for (std::size_t i = 0u; i < rt.EventCount(); ++i) {
        if (rt.EventsData()[i].name == "SiegeClamps") sawClampEvent = true;
    }
    CHECK(sawClampEvent);
    CHECK(rt.GetCurrentStateName(h) == "Siege_Idle");
    CHECK(rt.FindEvaluatedSocket(h, "turret", skTurret));
    CHECK(std::fabs(skTurret.localY - 0.22f) < 1e-4f);

    // Verify new Overlays & FX, time-ranged Hitboxes, defaultColliders, and ScriptAction roundtrip
    const char* kRichText = R"ANIM(
@aero-anim2d version=1
actor name="TerranSCV" default_state="Attack" controller="scripts/SCVController.rs" ppu=100 default_fps=12
material name="body" base="textures/scv.png"
socket_default name="muzzle" x=0.3 y=0.2 rot=0 order=3 visible=true inherit_flipx=true
hitbox_default name="hitbox_hurt" role=Hurtbox shape=Aabb x=0 y=0 hw=0.4 hh=0.45 rot=0 mask=1
clip name="Attack" dir_mode=Single loop=OneShot fps=12 material="body"
  dir_row frame=0 dur=0.1 w=1.35 h=1.35 slices="scv_0"
  dir_row frame=1 dur=0.2 w=1.35 h=1.35 slices="scv_1"
  overlay name="muzzle_flash" socket="muzzle" tex="textures/fx.png" start=0.08 end=0.25 x=0.05 y=0.0 w=0.5 h=0.5 order=4 blend=Additive
  hitbox name="hitbox_collision" role=Hitbox shape=Aabb x=0.3 y=0 hw=0.25 hh=0.25 start=0.10 end=0.25
  event time=0.05 name="OnFire" str="scv_attack"
  script time=0.05 kind=PlaySound name="PlaySound" target="audio/scv_mine.wav" event="OnFire" x=0.9
)ANIM";
    Anim2DControllerAsset richAsset;
    CHECK(Anim2DControllerAsset::ParseFromText(kRichText, richAsset, &err));
    CHECK(richAsset.controllerScript == "scripts/SCVController.rs");
    CHECK(richAsset.defaultColliders.size() == 1u);
    CHECK(richAsset.clips.size() == 1u);
    CHECK(richAsset.clips[0].overlays.size() == 1u);
    CHECK(richAsset.clips[0].scriptActions.size() == 1u);
    CHECK(std::fabs(richAsset.clips[0].colliders[0].startTimeSec - 0.10f) < 1e-4f);

    const std::string richDump = richAsset.SerializeToText();
    auto richReparsed = std::make_shared<Anim2DControllerAsset>();
    CHECK(Anim2DControllerAsset::ParseFromText(richDump, *richReparsed, &err));
    CHECK(richReparsed->controllerScript == "scripts/SCVController.rs");
    CHECK(richReparsed->defaultColliders.size() == 1u);
    CHECK(richReparsed->clips[0].overlays.size() == 1u);
    CHECK(richReparsed->clips[0].scriptActions.size() == 1u);

    Anim2DRuntime rt2;
    const auto h2 = rt2.CreateInstance(richReparsed);
    CHECK(h2.IsValid());
    std::vector<Anim2DWorldCollider> cols;
    rt2.CollectWorldColliders(h2, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, cols);
    CHECK(cols.size() == 1u); // Only default hitbox_hurt at t=0
    CHECK(rt2.GetEvaluatedPose(h2)->activeOverlays.empty());
    CHECK(rt2.StepDeterministic(0.12f));
    CHECK(rt2.ScriptActionCount() == 1u);
    CHECK(rt2.GetEvaluatedPose(h2)->activeOverlays.size() == 1u);
    cols.clear();
    rt2.CollectWorldColliders(h2, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, cols);
    CHECK(cols.size() == 2u); // Both hitbox_hurt + ranged hitbox_collision at t=0.12

    // Verify BlendSpace2D + 2-Layer (Base + Overlay Additive & Override)
    const char* kTreeText = R"ANIM(
@aero-anim2d version=1
actor name="TreeHero" default_state="Locomotion" ppu=100 default_fps=12
material name="atlas" base="textures/hero.png"
param name="MoveX" kind=Float default=0
param name="MoveY" kind=Float default=-1
param name="Attack" kind=Trigger default=0

clip name="Walk_N" loop=Loop fps=12 material="atlas"
  dir_row frame=0 slices="walk_n0"
clip name="Walk_S" loop=Loop fps=12 material="atlas"
  dir_row frame=0 slices="walk_s0"
clip name="Walk_E" loop=Loop fps=12 material="atlas"
  dir_row frame=0 slices="walk_e0"
clip name="Slash_FX" loop=OneShot fps=15 material="atlas"
  dir_row frame=0 dur=0.15 slices="slash0"
  overlay name="arc_fx" tex="textures/fx.png" slice="arc0" start=0.0 end=0.15 w=1.0 h=1.0 order=3 blend=Additive
  hitbox name="SwordHit" role=Hitbox shape=Aabb x=0.6 y=0 hw=0.4 hh=0.4 start=0.0 end=0.15
  event time=0.05 name="OnSlashHit"

layer name="Base" entry="Locomotion" weight=1 enabled=true blend=Override
  state name="Locomotion" kind=BlendSpace2D param_x="MoveX" param_y="MoveY" pos="120,120"
    blend_point clip="Walk_N" x=0 y=1
    blend_point clip="Walk_S" x=0 y=-1
    blend_point clip="Walk_E" x=1 y=0
    blend_point clip="Walk_E" x=-1 y=0 flipx=true

layer name="Overlay" entry="Empty" weight=1 enabled=true blend=Additive
  state name="Empty" kind=Empty pos="120,120"
  state name="Slash" kind=Clip clip="Slash_FX" pos="340,120"
  transition from="Empty" to="Slash" cond="Attack"
  transition from="Slash" to="Empty" has_exit=true exit_time=1
)ANIM";
    Anim2DControllerAsset treeAsset;
    CHECK(Anim2DControllerAsset::ParseFromText(kTreeText, treeAsset, &err));
    const std::string treeDump = treeAsset.SerializeToText();
    auto treeReparsed = std::make_shared<Anim2DControllerAsset>();
    CHECK(Anim2DControllerAsset::ParseFromText(treeDump, *treeReparsed, &err));
    CHECK(treeReparsed->layers.size() == 2u);
    CHECK(treeReparsed->layers[0].states[0].kind == Anim2DSmStateKind::BlendSpace2D);
    CHECK(treeReparsed->layers[0].states[0].blendPoints.size() == 4u);
    CHECK(treeReparsed->layers[1].blendMode == Anim2DLayerBlendMode::Additive);

    Anim2DRuntime rt3;
    const auto h3 = rt3.CreateInstance(treeReparsed);
    CHECK(h3.IsValid());
    CHECK(rt3.GetEvaluatedPose(h3)->sliceName == "walk_s0");
    CHECK(rt3.GetEvaluatedPose(h3)->overlayActive == false);
    CHECK(rt3.SetFloat(h3, "MoveX", -1.0f));
    CHECK(rt3.SetFloat(h3, "MoveY", 0.0f));
    CHECK(rt3.GetEvaluatedPose(h3)->sliceName == "walk_e0");
    CHECK(rt3.GetEvaluatedPose(h3)->flipX == true);

    // Fire Attack trigger -> Overlay transitions to Slash while Base stays Locomotion
    CHECK(rt3.FireTrigger(h3, "Attack"));
    CHECK(rt3.StepDeterministic(0.01f)); // Transition Empty -> Slash (Slash at t=0)
    CHECK(rt3.StepDeterministic(0.06f)); // Advance Slash to t=0.06 (fires OnSlashHit @ 0.05)
    const auto* p3 = rt3.GetEvaluatedPose(h3);
    CHECK(p3 != nullptr);
    if (p3) {
        CHECK(p3->sliceName == "walk_e0");
        CHECK(p3->overlayActive == true);
        CHECK(p3->overlayStateName == "Slash");
        CHECK(p3->activeOverlays.size() == 1u);
    }
    cols.clear();
    rt3.CollectWorldColliders(h3, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, cols);
    CHECK(cols.size() == 1u); // SwordHit from Overlay layer!
    bool sawSlashEv = false;
    for (std::size_t i = 0u; i < rt3.EventCount(); ++i) {
        if (rt3.EventsData()[i].name == "OnSlashHit") sawSlashEv = true;
    }
    CHECK(sawSlashEv);
    CHECK(rt3.StepDeterministic(0.12f));
    CHECK(rt3.GetEvaluatedPose(h3)->overlayActive == false); // Returned to Empty via ExitTime!

    // Verify Part Tree, dir_anchor half-circle interpolation/mirror, part_track/part_key, and N-layer Part Mask (SCV + Siege Tank)
    const char* kScvPartTreeText = R"ANIM(
@aero-anim2d version=1
actor name="TerranSCV_Tree" default_state="Idle" ppu=100 default_fps=12
material name="scv_mat" base="textures/scv.png"
param name="State" kind=Int default=0
param name="HasCargo" kind=Bool default=false

part name="SCVRoot" kind=Root
part name="Hull" parent="SCVRoot" kind=AnimatedSprite mat="scv_mat" dir_mode=Way17FlipX seq="idle" order=0
  sprite_seq name="idle" loop=Loop fps=12
    dir_row frame=0 slices="h_idle_0,h_idle_8,h_idle_16"
  sprite_seq name="weld_pose" loop=Loop fps=12
    dir_row frame=0 slices="h_weld_0,h_weld_8,h_weld_16"
part name="WeldSocket" parent="Hull" kind=Socket x=0.20 y=0.10 order=2
  dir_anchor dir=0 x=0.00 y=0.20 rot=0 order=1
  dir_anchor dir=8 x=0.40 y=0.00 rot=90 order=3
  dir_anchor dir=16 x=0.00 y=-0.20 rot=180 order=5
part name="WeldSparks" parent="WeldSocket" kind=AnimatedSprite mat="scv_mat" dir_mode=Single visible=false seq="spark_loop"
  sprite_seq name="spark_loop" loop=Loop fps=10
    dir_row frame=0 dur=0.10 slices="spark_0"
    dir_row frame=1 dur=0.10 slices="spark_1"
part name="CargoSocket" parent="Hull" kind=Socket x=0.00 y=-0.12 order=3
part name="MineralChunk" parent="CargoSocket" kind=Sprite mat="scv_mat" slice="mineral_off" visible=false

clip name="SCV_Idle" loop=Loop fps=12
  part_track part="Hull" seq="idle"
  part_track part="WeldSparks" visible=false

clip name="SCV_Weld" loop=Loop fps=12
  part_track part="Hull" seq="weld_pose"
  part_track part="WeldSparks" seq="spark_loop" visible=false
    part_key part="WeldSparks" t=0.05 visible=true seq="spark_loop"
    part_key part="WeldSparks" t=0.25 visible=false

clip name="Cargo_Hidden" loop=Loop fps=12
  part_track part="MineralChunk" visible=false

clip name="Cargo_Mineral" loop=Loop fps=12
  part_track part="MineralChunk" visible=true

layer name="Base" entry="Idle" weight=1 enabled=true blend=Override mask="SCVRoot,Hull,WeldSocket,WeldSparks"
  state name="Idle" kind=Clip clip="SCV_Idle"
  state name="Weld" kind=Clip clip="SCV_Weld"
  transition from="Idle" to="Weld" cond="State==1"
  transition from="Weld" to="Idle" cond="State==0"

layer name="Cargo" entry="EmptyCargo" weight=1 enabled=true blend=Override mask="CargoSocket,MineralChunk"
  state name="EmptyCargo" kind=Clip clip="Cargo_Hidden"
  state name="CarryMineral" kind=Clip clip="Cargo_Mineral"
  transition from="EmptyCargo" to="CarryMineral" cond="HasCargo==true"
  transition from="CarryMineral" to="EmptyCargo" cond="HasCargo==false"
)ANIM";
    Anim2DControllerAsset scvTreeAsset;
    CHECK(Anim2DControllerAsset::ParseFromText(kScvPartTreeText, scvTreeAsset, &err));
    const std::string scvDump = scvTreeAsset.SerializeToText();
    auto scvReparsed = std::make_shared<Anim2DControllerAsset>();
    CHECK(Anim2DControllerAsset::ParseFromText(scvDump, *scvReparsed, &err));
    CHECK(scvReparsed->parts.size() == 6u);
    CHECK(scvReparsed->layers.size() == 2u);
    CHECK(scvReparsed->LayerAffectsPart(0u, "Hull"));
    CHECK(!scvReparsed->LayerAffectsPart(0u, "MineralChunk"));
    CHECK(scvReparsed->LayerAffectsPart(1u, "MineralChunk"));
    CHECK(!scvReparsed->LayerAffectsPart(1u, "Hull"));

    Anim2DRuntime rtPart;
    const auto hScv = rtPart.CreateInstance(scvReparsed);
    CHECK(hScv.IsValid());

    Anim2DEvaluatedPart evalSock{};
    Anim2DEvaluatedPart evalSparks{};
    Anim2DEvaluatedPart evalCargo{};
    // dir=0 -> dir_anchor(0) = (0.0, 0.2), rot=0
    CHECK(rtPart.SetDirectionIndex(hScv, 0));
    CHECK(rtPart.FindEvaluatedPart(hScv, "WeldSocket", evalSock));
    CHECK(std::fabs(evalSock.worldX - 0.0f) < 1e-4f && std::fabs(evalSock.worldY - 0.2f) < 1e-4f);
    // dir=4 -> halfway between dir=0 (0, 0.2) and dir=8 (0.4, 0) => (0.2, 0.1)
    CHECK(rtPart.SetDirectionIndex(hScv, 4));
    CHECK(rtPart.FindEvaluatedPart(hScv, "WeldSocket", evalSock));
    CHECK(std::fabs(evalSock.worldX - 0.2f) < 1e-4f && std::fabs(evalSock.worldY - 0.1f) < 1e-4f);
    // dir=24 -> mirrored from dir=8 (0.4, 0) => mirrorX flips localX to -0.4
    CHECK(rtPart.SetDirectionIndex(hScv, 24));
    CHECK(rtPart.FindEvaluatedPart(hScv, "WeldSocket", evalSock));
    CHECK(evalSock.mirrorX == true);
    CHECK(std::fabs(evalSock.worldX - (-0.4f)) < 1e-4f && std::fabs(evalSock.worldY - 0.0f) < 1e-4f);

    // Toggle HasCargo on Cargo layer without disrupting Base layer
    CHECK(rtPart.FindEvaluatedPart(hScv, "MineralChunk", evalCargo));
    CHECK(evalCargo.visible == false);
    CHECK(rtPart.SetBool(hScv, "HasCargo", true));
    CHECK(rtPart.StepDeterministic(0.01f));
    CHECK(rtPart.FindEvaluatedPart(hScv, "MineralChunk", evalCargo));
    CHECK(evalCargo.visible == true);

    // Switch Base layer to Weld -> part_key toggles WeldSparks at t>=0.05 and steps spark_loop frames
    CHECK(rtPart.SetInt(hScv, "State", 1));
    CHECK(rtPart.StepDeterministic(0.01f)); // Transition Idle -> Weld (Weld at t=0)
    CHECK(rtPart.StepDeterministic(0.02f)); // t=0.02 < 0.05 -> WeldSparks hidden
    CHECK(rtPart.FindEvaluatedPart(hScv, "WeldSparks", evalSparks));
    CHECK(evalSparks.visible == false);
    CHECK(rtPart.StepDeterministic(0.04f)); // t=0.06 >= 0.05 -> WeldSparks visible, frame 0
    CHECK(rtPart.FindEvaluatedPart(hScv, "WeldSparks", evalSparks));
    CHECK(evalSparks.visible == true);
    CHECK(evalSparks.sliceName == "spark_0");

    // Verify Siege Tank unified part tree: Chassis (actor dir32) + independent Turret (dir_param="TurretDir") + parent-child propagation
    const char* kTankPartTreeText = R"ANIM(
@aero-anim2d version=1
actor name="TerranSiegeTank_Tree" default_state="TankIdle" ppu=100 default_fps=12
material name="chassis_mat" base="textures/tank_chassis.png"
material name="turret_mat" base="textures/tank_turret.png"
param name="Sieged" kind=Bool default=false
param name="TurretDir" kind=Float default=16
param name="Fire" kind=Trigger default=0

part name="TankRoot" kind=Root
part name="Chassis" parent="TankRoot" kind=AnimatedSprite mat="chassis_mat" dir_mode=Way17FlipX seq="tank_idle" order=0
  sprite_seq name="tank_idle" loop=Loop fps=12
    dir_row frame=0 slices="ch_0,ch_8,ch_16"
  sprite_seq name="tank_deploy" loop=OneShot fps=12
    dir_row frame=0 slices="ch_dep_0,ch_dep_8,ch_dep_16"
part name="TurretSocket" parent="Chassis" kind=Socket x=0 y=0.05 order=2
  dir_anchor dir=0 x=0 y=0.05
  dir_anchor dir=16 x=0 y=0.05
part name="Turret" parent="TurretSocket" kind=AnimatedSprite mat="turret_mat" dir_mode=Way17FlipX dir_param="TurretDir" seq="turret_idle" order=4
  sprite_seq name="turret_idle" loop=Loop fps=12
    dir_row frame=0 slices="tur_0,tur_8,tur_16"
  sprite_seq name="turret_fire" loop=OneShot fps=15
    dir_row frame=0 dur=0.12 slices="tur_fire_0,tur_fire_8,tur_fire_16"
part name="MuzzleSocket" parent="Turret" kind=Socket x=0 y=0.35 order=5

clip name="Tank_Idle" loop=Loop fps=12
  part_track part="Chassis" seq="tank_idle"
  part_track part="TurretSocket" x=0 y=0

clip name="Tank_Deploy" loop=OneShot fps=12
  part_track part="Chassis" seq="tank_deploy"
  part_track part="TurretSocket" x=0.10 y=0.17

clip name="Turret_Idle" loop=Loop fps=12
  part_track part="Turret" seq="turret_idle"

clip name="Turret_Fire" loop=OneShot fps=15
  part_track part="Turret" seq="turret_fire"

layer name="ChassisLayer" entry="TankIdle" weight=1 enabled=true blend=Override mask="TankRoot,Chassis,TurretSocket"
  state name="TankIdle" kind=Clip clip="Tank_Idle"
  state name="TankDeploy" kind=Clip clip="Tank_Deploy"
  transition from="TankIdle" to="TankDeploy" cond="Sieged==true"

layer name="TurretLayer" entry="TurretIdle" weight=1 enabled=true blend=Override mask="Turret,MuzzleSocket"
  state name="TurretIdle" kind=Clip clip="Turret_Idle"
  state name="TurretFire" kind=Clip clip="Turret_Fire"
  transition from="TurretIdle" to="TurretFire" cond="Fire"
  transition from="TurretFire" to="TurretIdle" has_exit=true exit_time=1
)ANIM";
    Anim2DControllerAsset tankTreeAsset;
    CHECK(Anim2DControllerAsset::ParseFromText(kTankPartTreeText, tankTreeAsset, &err));
    const std::string tankDump = tankTreeAsset.SerializeToText();
    auto tankReparsed = std::make_shared<Anim2DControllerAsset>();
    CHECK(Anim2DControllerAsset::ParseFromText(tankDump, *tankReparsed, &err));

    Anim2DRuntime rtTank;
    const auto hTank = rtTank.CreateInstance(tankReparsed);
    CHECK(hTank.IsValid());
    CHECK(rtTank.SetDirectionIndex(hTank, 0)); // Chassis faces dir=0
    Anim2DEvaluatedPart evalChassis{}, evalTurret{}, evalMuzzle{};
    CHECK(rtTank.FindEvaluatedPart(hTank, "Chassis", evalChassis));
    CHECK(rtTank.FindEvaluatedPart(hTank, "Turret", evalTurret));
    CHECK(rtTank.FindEvaluatedPart(hTank, "MuzzleSocket", evalMuzzle));
    // Chassis dir=0 -> ch_0; Turret uses TurretDir=16 -> tur_16
    CHECK(evalChassis.dir32 == 0 && evalChassis.sliceName == "ch_0");
    CHECK(evalTurret.dir32 == 16 && evalTurret.sliceName == "tur_16");
    // Child propagation: TurretSocket (0, 0.05) -> Turret (0, 0.05) -> MuzzleSocket (0, 0.40)
    CHECK(std::fabs(evalMuzzle.worldX - 0.0f) < 1e-4f && std::fabs(evalMuzzle.worldY - 0.40f) < 1e-4f);

    // Sieged=true moves TurretSocket to (0.10, 0.22), propagating to MuzzleSocket -> (0.10, 0.57), while TurretLayer fires independently
    CHECK(rtTank.SetBool(hTank, "Sieged", true));
    CHECK(rtTank.FireTrigger(hTank, "Fire"));
    CHECK(rtTank.StepDeterministic(0.02f));
    CHECK(rtTank.FindEvaluatedPart(hTank, "Chassis", evalChassis));
    CHECK(rtTank.FindEvaluatedPart(hTank, "Turret", evalTurret));
    CHECK(rtTank.FindEvaluatedPart(hTank, "MuzzleSocket", evalMuzzle));
    CHECK(evalChassis.sliceName == "ch_dep_0");
    CHECK(evalTurret.sliceName == "tur_fire_16");
    CHECK(std::fabs(evalMuzzle.worldX - 0.10f) < 1e-4f && std::fabs(evalMuzzle.worldY - 0.57f) < 1e-4f);

    if (gFailCount != 0) {
        std::fprintf(stderr, "anim2d_tests FAILED (%d failures)\n", gFailCount);
        return 1;
    }
    std::printf("anim2d_tests passed.\n");
    return 0;
}
