#pragma once

#include "aero_engine/assets/TileSetAsset.hpp"
#include "aero_engine/audio/AudioEngine.hpp"
#include "aero_engine/navigation/NavMesh3D.hpp"
#include "aero_engine/physics/DeterministicPhysics.hpp"
#include "aero_engine/render/WorldRenderer.hpp"
#include "aero_engine/world/SceneDocument.hpp"
#include "aero/visual/UnifiedMotionRuntime.hpp"
#include "aero_engine/anim2d/Anim2DAsset.hpp"
#include "aero_engine/anim2d/Anim2DRuntime.hpp"
#include "realscript/game/GameBindings.h"
#include "realscript/game/GameScripting.h"
#include "realscript/game/GameplayMetadata.h"
#include "realscript/game/GameplayScripting.h"
#if defined(AERO_ENGINE_HAS_GAMEPACK_BRIDGE)
#include "aero/bridge/GamePackBridge.hpp"
#endif

#include <cstdint>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace aero_engine {

class SequencerClip;
class SequencerPlayer;

namespace InputKey {
inline constexpr std::uint32_t None = 0u;
inline constexpr std::uint32_t Tab = 9u;
inline constexpr std::uint32_t Enter = 13u;
inline constexpr std::uint32_t Shift = 16u;
inline constexpr std::uint32_t Ctrl = 17u;
inline constexpr std::uint32_t Alt = 18u;
inline constexpr std::uint32_t Escape = 27u;
inline constexpr std::uint32_t Space = 32u;
inline constexpr std::uint32_t Left = 37u;
inline constexpr std::uint32_t Up = 38u;
inline constexpr std::uint32_t Right = 39u;
inline constexpr std::uint32_t Down = 40u;
inline constexpr std::uint32_t D0 = '0';
inline constexpr std::uint32_t D1 = '1';
inline constexpr std::uint32_t D2 = '2';
inline constexpr std::uint32_t D3 = '3';
inline constexpr std::uint32_t D4 = '4';
inline constexpr std::uint32_t D5 = '5';
inline constexpr std::uint32_t D6 = '6';
inline constexpr std::uint32_t D7 = '7';
inline constexpr std::uint32_t D8 = '8';
inline constexpr std::uint32_t D9 = '9';
inline constexpr std::uint32_t A = 'A';
inline constexpr std::uint32_t B = 'B';
inline constexpr std::uint32_t C = 'C';
inline constexpr std::uint32_t D = 'D';
inline constexpr std::uint32_t E = 'E';
inline constexpr std::uint32_t F = 'F';
inline constexpr std::uint32_t G = 'G';
inline constexpr std::uint32_t H = 'H';
inline constexpr std::uint32_t I = 'I';
inline constexpr std::uint32_t J = 'J';
inline constexpr std::uint32_t K = 'K';
inline constexpr std::uint32_t L = 'L';
inline constexpr std::uint32_t M = 'M';
inline constexpr std::uint32_t N = 'N';
inline constexpr std::uint32_t O = 'O';
inline constexpr std::uint32_t P = 'P';
inline constexpr std::uint32_t Q = 'Q';
inline constexpr std::uint32_t R = 'R';
inline constexpr std::uint32_t S = 'S';
inline constexpr std::uint32_t T = 'T';
inline constexpr std::uint32_t U = 'U';
inline constexpr std::uint32_t V = 'V';
inline constexpr std::uint32_t W = 'W';
inline constexpr std::uint32_t X = 'X';
inline constexpr std::uint32_t Y = 'Y';
inline constexpr std::uint32_t Z = 'Z';
} // namespace InputKey

struct InputAxis2DBinding {
    std::uint32_t negX = 0u;
    std::uint32_t posX = 0u;
    std::uint32_t negY = 0u;
    std::uint32_t posY = 0u;
};

struct InputActionAxisContribution {
    std::string actionName;
    double scaleX = 0.0;
    double scaleY = 0.0;
};

class InputMap {
public:
    InputMap();

    void ResetDefaultBindings();
    void ClearState() noexcept;

    void BindKey(const std::string& action, std::uint32_t keyCode);
    bool UnbindKey(const std::string& action, std::uint32_t keyCode);
    void BindMouseButton(const std::string& action, int btn);
    void ClearActionBindings(const std::string& action);

    void BindAxis2D(
        const std::string& axisName,
        std::uint32_t negX,
        std::uint32_t posX,
        std::uint32_t negY,
        std::uint32_t posY);
    void BindActionToAxis2D(
        const std::string& axisName,
        const std::string& actionName,
        double scaleX,
        double scaleY = 0.0);
    void ClearAxis2DBindings(const std::string& axisName);

    // Parses "inputActions" array (actionName, keys, mouseButtons, axisName, axisScale) from project.aeroproj JSON
    bool ApplyProjectJsonBindings(std::string_view aeroprojJson);

    void FeedKeyState(std::uint32_t keyCode, bool down);
    void FeedMouseButton(int btn, bool down);
    void FeedMouseDelta(double dx, double dy) noexcept;
    void FeedMousePos(double normX, double normY) noexcept;
    void FeedMouseWheel(double delta) noexcept;
    void SetMouseOverHud(bool over) noexcept { mouseOverHud_ = over; }
    void SetActionOverride(const std::string& action, bool pressed);
    void SetAxis2DOverride(const std::string& axisName, PhysicsVec2 value);
    void ClearAxis2DOverride(const std::string& axisName);

    void AdvanceFrame();

    [[nodiscard]] bool IsKeyDown(std::uint32_t keyCode) const noexcept;
    [[nodiscard]] bool IsMouseButtonDown(int btn) const noexcept;
    [[nodiscard]] double GetMouseDeltaX() const noexcept { return mouseDeltaX_; }
    [[nodiscard]] double GetMouseDeltaY() const noexcept { return mouseDeltaY_; }
    [[nodiscard]] double GetMouseNormX() const noexcept { return mouseNormX_; }
    [[nodiscard]] double GetMouseNormY() const noexcept { return mouseNormY_; }
    [[nodiscard]] double GetMouseWheelDelta() const noexcept { return mouseWheelDelta_; }
    [[nodiscard]] bool IsMouseOverHud() const noexcept { return mouseOverHud_; }
    [[nodiscard]] bool IsActionPressed(const std::string& action) const noexcept;
    [[nodiscard]] bool IsActionJustPressed(const std::string& action) const noexcept;
    [[nodiscard]] bool IsActionJustReleased(const std::string& action) const noexcept;
    [[nodiscard]] PhysicsVec2 GetAxis2D(const std::string& axisName) const noexcept;

    void SyncToSceneRuntime(realscript::game::SceneScriptRuntime& sceneRt) const;

    // Converts AeroGUI2 aero::KeyCode integer value or string key name to InputKey code
    [[nodiscard]] static std::uint32_t FromAeroKeyCode(std::uint16_t aeroKeyCode) noexcept;
    [[nodiscard]] static std::uint32_t ParseKeyName(std::string_view keyName) noexcept;
    [[nodiscard]] static int ParseMouseButtonName(std::string_view btnName) noexcept;
    [[nodiscard]] static std::uint32_t NormalizeKeyCode(std::uint32_t keyCode) noexcept;

private:
    std::map<std::string, std::vector<std::uint32_t>> actionKeyBindings_;
    std::map<std::string, std::vector<int>> actionMouseBindings_;
    std::map<std::string, std::vector<InputAxis2DBinding>> axisBindings_;
    std::map<std::string, std::vector<InputActionAxisContribution>> actionAxisBindings_;
    std::unordered_map<std::uint32_t, bool> keyStates_;
    std::unordered_map<int, bool> mouseButtonStates_;
    double mouseDeltaX_ = 0.0;
    double mouseDeltaY_ = 0.0;
    double mouseNormX_ = 0.5;
    double mouseNormY_ = 0.5;
    double mouseWheelDelta_ = 0.0;
    bool mouseOverHud_ = false;
    std::map<std::string, bool> manualActionStates_;
    std::map<std::string, PhysicsVec2> manualAxisStates_;
    std::map<std::string, bool> previousActionStates_;
};

struct HudElementRuntimeState {
    std::string text;
    bool hasText = false;
    bool visible = true;
    bool hasVisible = false;
    double progress = 0.0;
    bool hasProgress = false;
    FloatVec4 viewbox{0.0f, 0.0f, 1.0f, 1.0f};
    bool hasViewbox = false;
};

enum class EngineLogLevel : std::uint8_t {
    Info = 0,
    Warning = 1,
    Error = 2,
};

struct EngineLogEntry {
    EngineLogLevel level = EngineLogLevel::Info;
    std::uint64_t frame = 0u;
    std::string message;
};

struct AudioSourceBinding {
    std::string clipPath;
    float volume = 1.0f;
    float pitch = 1.0f;
    float maxDistance = 25.0f;
    bool loop = false;
    bool spatial3D = true;
    bool playOnStart = false;
    AudioBus bus = AudioBus::SFX;
    AudioVoiceId activeVoice = 0u;
};

class EngineWorld {
public:
    // Pure /GR- static runtime hooks invoked by script bindings (zero std::function in /GR- .cpp!)
    // --- Existing 8 backwards-compatible hooks ---
    static void ScriptHookLog(std::string message);
    static double ScriptHookGetDeltaTime() noexcept;
    static bool ScriptHookIsActionPressed(const std::string& action) noexcept;
    static bool ScriptHookTranslateEntity(std::int64_t docEntityId, double dx, double dy, double dz);
    static bool ScriptHookSetEntityPosition(std::int64_t docEntityId, double x, double y, double z);
    static double ScriptHookGetEntityPositionX(std::int64_t docEntityId) noexcept;
    static double ScriptHookGetEntityPositionY(std::int64_t docEntityId) noexcept;
    static double ScriptHookGetEntityPositionZ(std::int64_t docEntityId) noexcept;

    // --- Entities & Hierarchy ---
    static std::int64_t ScriptHookSpawnEntity(std::string name);
    static bool ScriptHookDestroyEntity(std::int64_t id);
    static bool ScriptHookIsEntityAlive(std::int64_t id) noexcept;
    static std::int64_t ScriptHookFindEntityByName(const std::string& name) noexcept;
    static std::int64_t ScriptHookFindEntityByUniqueName(const std::string& uniqueName) noexcept;
    static bool ScriptHookSetEntityActive(std::int64_t id, bool active);
    static bool ScriptHookIsEntityActive(std::int64_t id) noexcept;
    static bool ScriptHookSetParent(std::int64_t childId, std::int64_t parentId);
    static std::int64_t ScriptHookGetParent(std::int64_t id) noexcept;
    static bool ScriptHookAddToGroup(std::int64_t id, const std::string& group);
    static bool ScriptHookIsInGroup(std::int64_t id, const std::string& group) noexcept;
    static std::int32_t ScriptHookGetGroupCount(const std::string& group) noexcept;
    static std::int64_t ScriptHookFindChild(std::int64_t parentId, const std::string& childName) noexcept;
    static std::int64_t ScriptHookGetNode(std::int64_t fromId, const std::string& nodePath) noexcept;
    static std::int32_t ScriptHookGetChildCount(std::int64_t parentId) noexcept;
    static std::int64_t ScriptHookGetChild(std::int64_t parentId, std::int32_t index) noexcept;

    static bool ScriptHookSetCollisionDisabled2D(std::int64_t id, bool disabled);
    static bool ScriptHookIsCollisionDisabled2D(std::int64_t id) noexcept;
    static bool ScriptHookSetCollisionSize2D(std::int64_t id, double halfW, double halfH);
    static bool ScriptHookSetCollisionOffset2D(std::int64_t id, double offX, double offY);
    static bool ScriptHookSetCollisionLayer2D(std::int64_t id, std::int32_t layerMask);

    // --- Transform ---
    static double ScriptHookGetEntityRotationX(std::int64_t id) noexcept;
    static double ScriptHookGetEntityRotationY(std::int64_t id) noexcept;
    static double ScriptHookGetEntityRotationZ(std::int64_t id) noexcept;
    static bool ScriptHookSetEntityRotation(std::int64_t id, double rx, double ry, double rz);
    static bool ScriptHookSetEntityRotationZ(std::int64_t id, double degZ);
    static bool ScriptHookSetEntityScale(std::int64_t id, double sx, double sy, double sz);
    static bool ScriptHookLookAt3D(std::int64_t id, double tx, double ty, double tz);

    // --- 2D Sprite, Physics & Raycast ---
    static bool ScriptHookSetSpriteFlip2D(std::int64_t entityId, bool flipX, bool flipY);
    static bool ScriptHookSetSpriteSlice2D(std::int64_t entityId, const std::string& sliceName);
    static bool ScriptHookSetSpriteColor2D(std::int64_t entityId, double r, double g, double b, double a);
    static bool ScriptHookSetSpriteTexture2D(std::int64_t entityId, const std::string& texturePath);
    static bool ScriptHookSetSpriteUvRect2D(std::int64_t entityId, double u0, double v0, double u1, double v1);
    static bool ScriptHookSetSpriteSize2D(std::int64_t entityId, double width, double height);
    static bool ScriptHookSetSpriteSortingOrder2D(std::int64_t entityId, std::int32_t sortingOrder);
    static bool ScriptHookSetSpriteYSort2D(std::int64_t entityId, bool enabled);
    static bool ScriptHookSetSpriteSecondaryTextures2D(
        std::int64_t entityId,
        const std::string& normalMapPath,
        const std::string& emissiveMapPath);
    static bool ScriptHookSetSpriteMaskTint2D(
        std::int64_t entityId,
        double r,
        double g,
        double b,
        double weight);
    static bool ScriptHookSetSpriteTeamColor2D(std::int64_t entityId, double r, double g, double b);
    static std::int32_t ScriptHookSetEntitiesPosition2DBatch(
        const std::vector<std::int64_t>& entityIds,
        const std::vector<double>& xs,
        const std::vector<double>& ys,
        std::int32_t count);
    static std::int32_t ScriptHookSetSpritesUvFlip2DBatch(
        const std::vector<std::int64_t>& entityIds,
        const std::vector<double>& u0s,
        const std::vector<double>& v0s,
        const std::vector<double>& u1s,
        const std::vector<double>& v1s,
        const std::vector<bool>& flipXs,
        std::int32_t count);
    static bool ScriptHookSetScriptInstructionBudget(std::int64_t budget);
    static void ScriptHookDrawOverlayRect2D(
        double x, double y, double w, double h,
        double r, double g, double b, double a,
        bool filled, std::int32_t sortOrder);
    static void ScriptHookDrawOverlayLine2D(
        double x1, double y1, double x2, double y2,
        double thickness, double r, double g, double b, double a,
        std::int32_t sortOrder);
    static void ScriptHookDrawOverlayCircle2D(
        double cx, double cy, double rx, double ry,
        double thickness, double r, double g, double b, double a,
        std::int32_t sortOrder);
    static double ScriptHookGetMouseNormX() noexcept;
    static double ScriptHookGetMouseNormY() noexcept;
    static double ScriptHookGetMouseWheelDelta() noexcept;
    static bool ScriptHookIsMouseOverHud() noexcept;
    static double ScriptHookScreenToWorld2DX(double normX, double normY) noexcept;
    static double ScriptHookScreenToWorld2DY(double normX, double normY) noexcept;
    static double ScriptHookGetCameraOrthoHeight(std::int64_t camId) noexcept;
    static bool ScriptHookSetCameraOrthoHeight(std::int64_t camId, double halfHeight);
    static std::int64_t ScriptHookOverlapBox2DFirst(
        double cx,
        double cy,
        double hx,
        double hy,
        std::int64_t ignoreEntityId) noexcept;
    static bool ScriptHookSetHudText(const std::string& elementName, const std::string& text);
    static std::string ScriptHookGetHudText(const std::string& elementName);
    static bool ScriptHookSetHudVisible(const std::string& elementName, bool visible);
    static bool ScriptHookSetHudState(const std::string& stateName);
    static bool ScriptHookSetHudProgress(const std::string& elementName, double value01);
    static bool ScriptHookSetHudImageViewbox(const std::string& elementName, double vx, double vy, double vw, double vh);
    static bool ScriptHookSetHudData(const std::string& key, const std::string& payload);
    static std::string ScriptHookPollHudCommand();
    static bool ScriptHookSetVelocity2D(std::int64_t id, double vx, double vy) noexcept;
    static double ScriptHookGetVelocity2DX(std::int64_t id) noexcept;
    static double ScriptHookGetVelocity2DY(std::int64_t id) noexcept;
    static bool ScriptHookAddImpulse2D(std::int64_t id, double ix, double iy) noexcept;
    static bool ScriptHookMoveAndSlide2D(std::int64_t id, double velX, double velY, double dt);
    static bool ScriptHookIsOnFloor2D(std::int64_t id) noexcept;
    static bool ScriptHookIsOnWall2D(std::int64_t id) noexcept;
    static bool ScriptHookIsOnCeiling2D(std::int64_t id) noexcept;
    static double ScriptHookGetFloorNormalX2D(std::int64_t id) noexcept;
    static double ScriptHookGetFloorNormalY2D(std::int64_t id) noexcept;
    static bool ScriptHookMotionSetFloat(std::int64_t id, const std::string& name, double val);
    static bool ScriptHookMotionSetInt(std::int64_t id, const std::string& name, std::int32_t val);
    static bool ScriptHookMotionSetBool(std::int64_t id, const std::string& name, bool val);
    static bool ScriptHookMotionFireTrigger(std::int64_t id, const std::string& name);
    static bool ScriptHookMotionPlayState(std::int64_t id, const std::string& stateOrClipName);
    static bool ScriptHookAnimSetFloat(std::int64_t id, const std::string& name, double val);
    static bool ScriptHookAnimSetInt(std::int64_t id, const std::string& name, std::int32_t val);
    static bool ScriptHookAnimSetBool(std::int64_t id, const std::string& name, bool val);
    static bool ScriptHookAnimFireTrigger(std::int64_t id, const std::string& name);
    static bool ScriptHookAnimPlayState(std::int64_t id, const std::string& stateOrClipName);
    static std::string ScriptHookAnimGetCurrentState(std::int64_t id);
    static bool ScriptHookAnimSetDirectionIndex(std::int64_t id, std::int32_t dir32);
    static bool ScriptHookAnimSetDirectionAngleDeg(std::int64_t id, double angleDeg);
    static bool ScriptHookAnimSetDirectionVector(std::int64_t id, double dx, double dy);
    static bool ScriptHookAnimSetSpeed(std::int64_t id, double speed);
    static bool ScriptHookAnimForceFrame(std::int64_t id, const std::string& clipName, std::int32_t frameIdx);
    static bool ScriptHookAnimSetSkin(std::int64_t id, const std::string& skinName);
    static bool ScriptHookAnimSetSlotTexture(std::int64_t id, const std::string& slotName, const std::string& texturePath);
    static bool ScriptHookAnimSetTrackVisible(std::int64_t id, const std::string& trackName, bool visible);
    static bool ScriptHookAnimEquip(std::int64_t id, const std::string& mountName, const std::string& assetPath, const std::string& sliceName);
    static bool ScriptHookAnimClearEquip(std::int64_t id, const std::string& mountName);
    static bool ScriptHookAnimSetHitstop(std::int64_t id, std::int32_t ticks);
    static bool ScriptHookAnimIsInWindow(std::int64_t id, const std::string& kindOrName, const std::string& tag);
    static bool ScriptHookAnimResetTrigger(std::int64_t id, const std::string& name);
    static bool ScriptHookAnimSetLayerWeight(std::int64_t id, std::int32_t layerIdx, double weight);
    static double ScriptHookAnimGetRootMotionDeltaX(std::int64_t id);
    static double ScriptHookAnimGetRootMotionDeltaY(std::int64_t id);
    static bool ScriptHookAnimClearRootMotion(std::int64_t id);
    static double ScriptHookGetSocketWorldX(std::int64_t id, const std::string& socketName);
    static double ScriptHookGetSocketWorldY(std::int64_t id, const std::string& socketName);
    static double ScriptHookGetSocketWorldRotDeg(std::int64_t id, const std::string& socketName);
    static bool ScriptHookAttachToSocket(std::int64_t childId, std::int64_t parentId, const std::string& socketName);
    static bool ScriptHookUnmountFromSocket(std::int64_t childId);
    static bool ScriptHookSetSpriteMaskTint(std::int64_t id, double r, double g, double b, double a);
    static bool ScriptHookParticleEmitBurst(std::int64_t id, std::int32_t count);
    static bool ScriptHookSetParticleEmitting2D(std::int64_t id, bool emitting);
    static bool ScriptHookAddAnimator2D(
        std::int64_t id,
        const std::string& controllerPath,
        const std::string& initialState,
        bool autoPlay,
        double pixelsPerUnit);
    static std::int64_t ScriptHookInstantiateAnim2D(const std::string& controllerPath, double x, double y, double z);
    static std::int64_t ScriptHookSpawnAtSocket(std::int64_t entityId, const std::string& socketName, const std::string& assetPath);
    static bool ScriptHookAddSpriteRenderer2D(
        std::int64_t id,
        const std::string& texturePath,
        const std::string& sliceName,
        double width,
        double height,
        std::int32_t sortingOrder,
        bool ySort);
    static bool ScriptHookAddMotionScene(
        std::int64_t id,
        const std::string& sourcePath,
        const std::string& stateMachine,
        bool autoPlay,
        double pixelsPerUnit);
    static bool ScriptHookAttachScript(std::int64_t id, const std::string& typeName);
    static bool ScriptHookSetScriptInt(
        std::int64_t id,
        const std::string& typeName,
        const std::string& propName,
        std::int32_t val);
    static bool ScriptHookSetScriptFloat(
        std::int64_t id,
        const std::string& typeName,
        const std::string& propName,
        double val);
    static void ScriptHookAddCameraTrauma(double amount) noexcept;
    static bool ScriptHookSetVelocity3D(std::int64_t id, double vx, double vy, double vz) noexcept;
    static double ScriptHookGetVelocity3DX(std::int64_t id) noexcept;
    static double ScriptHookGetVelocity3DY(std::int64_t id) noexcept;
    static double ScriptHookGetVelocity3DZ(std::int64_t id) noexcept;
    static bool ScriptHookAddImpulse3D(std::int64_t id, double ix, double iy, double iz) noexcept;
    static bool ScriptHookMoveAndSlide3D(std::int64_t id, double vx, double vy, double vz, double dt);
    static bool ScriptHookIsOnFloor3D(std::int64_t id) noexcept;
    static bool ScriptHookIsOnWall3D(std::int64_t id) noexcept;
    static std::int64_t ScriptHookBakeNavMesh3D(double cellSize, double agentRadius);
    static bool ScriptHookSetNavAgentTarget3D(std::int64_t id, double tx, double ty, double tz);
    static bool ScriptHookPlayAnim3D(std::int64_t id, const std::string& clipName, bool loop);
    static bool ScriptHookCrossFadeAnim3D(std::int64_t id, const std::string& clipName, double fadeSec, bool loop);
    static std::int64_t ScriptHookRaycast2DHitEntity(double ox, double oy, double dx, double dy, double maxDist) noexcept;
    static std::int64_t ScriptHookRaycast3DHitEntity(double ox, double oy, double oz, double dx, double dy, double dz, double maxDist) noexcept;
    static double ScriptHookRaycast3DDistance(double ox, double oy, double oz, double dx, double dy, double dz, double maxDist) noexcept;
    static std::int64_t ScriptHookOverlapSphere3DFirst(double cx, double cy, double cz, double r, std::int64_t ignoreEntityId) noexcept;
    static bool ScriptHookSetLightIntensity3D(std::int64_t id, double intensity);
    static bool ScriptHookSetLightColor3D(std::int64_t id, double r, double g, double b);
    static bool ScriptHookSetParticleEmitting3D(std::int64_t id, bool emitting);

    // --- 2D Tilemap, Derived/Override Layers, Grid A* & FlowField ---
    static std::int32_t ScriptHookTilemapWorldToCellX(std::int64_t gridOrLayerId, double wx, double wy) noexcept;
    static std::int32_t ScriptHookTilemapWorldToCellY(std::int64_t gridOrLayerId, double wx, double wy) noexcept;
    static double ScriptHookTilemapCellToWorldX(std::int64_t gridOrLayerId, std::int32_t tx, std::int32_t ty) noexcept;
    static double ScriptHookTilemapCellToWorldY(std::int64_t gridOrLayerId, std::int32_t tx, std::int32_t ty) noexcept;
    static std::int32_t ScriptHookTilemapGetTile(std::int64_t layerId, std::int32_t tx, std::int32_t ty) noexcept;
    static bool ScriptHookTilemapSetTile(std::int64_t layerId, std::int32_t tx, std::int32_t ty, std::int32_t tileId);
    static std::int32_t ScriptHookTilemapGetTileElevation(std::int64_t layerId, std::int32_t tx, std::int32_t ty) noexcept;
    static bool ScriptHookTilemapSetTileElevation(std::int64_t layerId, std::int32_t tx, std::int32_t ty, std::int32_t elevation);
    static bool ScriptHookTilemapIsWalkable(std::int64_t gridOrLayerId, std::int32_t tx, std::int32_t ty) noexcept;
    static bool ScriptHookTilemapIsWorldPosWalkable(std::int64_t gridOrLayerId, double wx, double wy) noexcept;
    static bool ScriptHookTilemapIsBuildable(std::int64_t gridOrLayerId, std::int32_t tx, std::int32_t ty) noexcept;
    static bool ScriptHookTilemapBlocksVision(std::int64_t gridOrLayerId, std::int32_t tx, std::int32_t ty) noexcept;
    static double ScriptHookTilemapGetMoveCost(std::int64_t gridOrLayerId, std::int32_t tx, std::int32_t ty) noexcept;
    static bool ScriptHookTilemapCanPlaceFootprint(
        std::int64_t gridOrLayerId, std::int32_t tx, std::int32_t ty, std::int32_t w, std::int32_t h) noexcept;
    static std::int32_t ScriptHookFindPathGrid2D(
        std::int64_t gridOrLayerId, std::int32_t sx, std::int32_t sy, std::int32_t gx, std::int32_t gy);
    static std::int32_t ScriptHookGetPathPointCount2D() noexcept;
    static double ScriptHookGetPathPointX2D(std::int32_t idx) noexcept;
    static double ScriptHookGetPathPointY2D(std::int32_t idx) noexcept;
    static bool ScriptHookBuildFlowField2D(std::int64_t gridOrLayerId, std::int32_t gx, std::int32_t gy);
    static double ScriptHookSampleFlowFieldX2D(double wx, double wy) noexcept;
    static double ScriptHookSampleFlowFieldY2D(double wx, double wy) noexcept;
    static bool ScriptHookTilemapPaintDynamicMask(
        std::int64_t layerId, std::int32_t cx, std::int32_t cy, std::int32_t radius, std::int32_t value);

    // --- Input & Signals ---
    static double ScriptHookGetMouseDeltaX() noexcept;
    static double ScriptHookGetMouseDeltaY() noexcept;
    static bool ScriptHookIsActionJustPressed(const std::string& action) noexcept;
    static bool ScriptHookIsActionJustReleased(const std::string& action) noexcept;
    static double ScriptHookGetAxis2DX(const std::string& axis) noexcept;
    static double ScriptHookGetAxis2DY(const std::string& axis) noexcept;
    static bool ScriptHookEmitSignal(std::int64_t entityId, const std::string& signalName);
    static bool ScriptHookConnectSignal(
        std::int64_t srcId,
        const std::string& srcComp,
        const std::string& signalName,
        std::int64_t dstId,
        const std::string& dstComp,
        const std::string& dstMethod);

    // --- Audio ---
    static std::int64_t ScriptHookPlayAudio(const std::string& clipPath, double volume, bool loop);
    static std::int64_t ScriptHookPlayAudio3D(const std::string& clipPath, double x, double y, double z, double volume, double maxDist);
    static bool ScriptHookStopAudio(std::int64_t voiceId);
    static bool ScriptHookSetBusVolume(const std::string& busName, double volume) noexcept;

    // --- Utilities ---
    static void ScriptHookLogWarning(std::string message);
    static void ScriptHookLogError(std::string message);
    static double ScriptHookGetElapsedTime() noexcept;
    static bool ScriptHookSaveSlot(const std::string& key, const std::string& val);
    static std::string ScriptHookLoadSlot(const std::string& key);

    // --- Behavior OOP & GameplayHost Hooks ---
    static std::int64_t ScriptHookGetCurrentEntityId() noexcept;
    static std::int64_t ScriptHookResolveExternalEntityId(std::int64_t runtimeOrDocId) noexcept;
    static std::int64_t ScriptHookInstantiatePrefab(const std::string& prefabPath, double x, double y, double z);
    static std::int64_t ScriptHookScheduleTimer(
        std::int64_t entityId,
        const std::string& callbackMethod,
        double delaySec,
        bool repeat);
    static bool ScriptHookCancelTimer(std::int64_t timerId);

    EngineWorld();
    ~EngineWorld() noexcept;
    EngineWorld(const EngineWorld&) = delete;
    EngineWorld& operator=(const EngineWorld&) = delete;

    bool InitializeFromProgram(
        const realscript::game::GameProgram& program,
        const SceneDocument& sceneDoc,
        realscript::game::SceneExecutionMode mode,
        const PrefabResolverFn& resolver = nullptr,
        std::string* outError = nullptr);

    void SetPrefabResolver(PrefabResolver resolver) noexcept { prefabResolver_ = resolver; }
    void SetAssetRootDir(std::filesystem::path dir) { assetRootDir_ = std::move(dir); }
    [[nodiscard]] const std::filesystem::path& AssetRootDir() const noexcept { return assetRootDir_; }
    void RegisterMotionDocumentMemory(
        const std::string& virtualPath,
        std::shared_ptr<const aero::motion::MotionDocumentOwner> doc);
    void SetAotDescriptor(const realscript::aot::ProgramDescriptor* descriptor) noexcept {
        aotDescriptor_ = descriptor;
    }
    [[nodiscard]] std::int64_t InstantiateSceneDocument(
        const SceneDocument& prefabDoc,
        double x,
        double y,
        double z);
    [[nodiscard]] realscript::game::GameplayHost* Gameplay() noexcept { return gameplayHost_.get(); }
    [[nodiscard]] const realscript::game::GameplayHost* Gameplay() const noexcept { return gameplayHost_.get(); }

    void Shutdown() noexcept;

    void StepPlayFrame(double deltaTime);
    void SyncFromRestoredSnapshot();

    // Executes [ExecuteInEditMode] tool callbacks with a strict per-frame instruction budget
    bool StepEditorTools(
        double deltaTime,
        const realscript::game::ScriptMetadataRegistry& metadata,
        std::uint64_t instructionBudget,
        std::string* outBudgetTrapError = nullptr);

    [[nodiscard]] realscript::game::SceneHotReloadReport HotReloadScripts(
        const realscript::game::GameProgram& newProgram,
        const realscript::game::ScriptMetadataRegistry* metadata = nullptr);

    bool SetLiveScriptProperty(
        std::uint64_t documentEntityId,
        const std::string& canonicalTypeName,
        const std::string& memberName,
        const ScenePropertyValue& value);

    [[nodiscard]] bool ReadLiveScriptProperty(
        std::uint64_t documentEntityId,
        const std::string& canonicalTypeName,
        const std::string& memberName,
        ScenePropertyValue& outValue) const;

    bool SetLiveTransformProperty(
        std::uint64_t documentEntityId,
        std::string_view propSubPath,
        const ScenePropertyValue& value);

    bool SetLiveEntityProperty(
        std::uint64_t documentEntityId,
        std::string_view propPath,
        const ScenePropertyValue& value);

    void RebuildTilemapColliderStrips();
    void AddCameraTrauma(float amount) noexcept;
    [[nodiscard]] bool ResolveActivePlayCamera(float aspect, ViewportCamera& ioCamera) const noexcept;
    [[nodiscard]] SceneDocument ExportLiveSceneDocument(std::string_view sceneName = "LiveScene") const;
    [[nodiscard]] bool IsRuntimeSpawnedEntity(std::uint64_t externalId) const noexcept {
        return initialDocEntityIds_.find(externalId) == initialDocEntityIds_.end();
    }
    [[nodiscard]] const aero::motion::UnifiedMotionRuntime& MotionRuntime() const noexcept { return motionRuntime_; }
    [[nodiscard]] aero::motion::UnifiedMotionRuntime& MotionRuntime() noexcept { return motionRuntime_; }
    [[nodiscard]] const std::unordered_map<std::uint64_t, aero::motion::MotionInstanceHandle>& MotionInstances() const noexcept {
        return motionInstances_;
    }
    [[nodiscard]] const anim2d::Anim2DRuntime& Anim2DRuntime() const noexcept { return anim2dRuntime_; }
    [[nodiscard]] anim2d::Anim2DRuntime& Anim2DRuntime() noexcept { return anim2dRuntime_; }
    [[nodiscard]] const std::unordered_map<std::uint64_t, anim2d::Anim2DInstanceHandle>& Anim2DInstances() const noexcept {
        return anim2dInstances_;
    }
    [[nodiscard]] const std::unordered_map<std::uint64_t, std::vector<float>>& LiveParticleBursts2D() const noexcept {
        return particleBursts2D_;
    }

    // Component & Signal Registration Hooks (ready for SceneDocument component wiring)
    bool RegisterRigidBody2D(
        std::uint64_t entityId,
        const RigidBodySpec2D& spec,
        bool useEntityTransform = true);
    bool RegisterRigidBody3D(
        std::uint64_t entityId,
        const RigidBodySpec3D& spec,
        bool useEntityTransform = true);
    bool RegisterAudioSource(
        std::uint64_t entityId,
        const AudioSourceBinding& spec);
    bool ConnectSceneSignal(
        std::uint64_t srcEntityId,
        const std::string& srcComp,
        const std::string& signalName,
        std::uint64_t dstEntityId,
        const std::string& dstComp,
        const std::string& dstMethod);
    std::size_t EmitSceneSignal(
        std::uint64_t srcEntityId,
        const std::string& signalName);

    // InputMap & Input Actions
    void BindInputKey(const std::string& action, std::uint32_t keyCode);
    void FeedKeyState(std::uint32_t keyCode, bool down);
    void SetInputAction(const std::string& action, bool pressed);
    void SetInputAxis2D(const std::string& axisName, double x, double y);
    [[nodiscard]] bool IsInputActionPressed(const std::string& action) const noexcept;
    [[nodiscard]] bool IsInputActionJustPressed(const std::string& action) const noexcept;
    [[nodiscard]] bool IsInputActionJustReleased(const std::string& action) const noexcept;
    [[nodiscard]] PhysicsVec2 GetInputAxis2D(const std::string& axisName) const noexcept;
    [[nodiscard]] InputMap& Input() noexcept { return inputMap_; }
    [[nodiscard]] const InputMap& Input() const noexcept { return inputMap_; }

    // Physics & Audio Subsystems
    [[nodiscard]] DeterministicPhysicsWorld& Physics() noexcept { return physicsWorld_; }
    [[nodiscard]] const DeterministicPhysicsWorld& Physics() const noexcept { return physicsWorld_; }
    [[nodiscard]] AudioEngine& Audio() noexcept { return audioEngine_; }
    [[nodiscard]] const AudioEngine& Audio() const noexcept { return audioEngine_; }
    [[nodiscard]] const NavMesh3D& ActiveNavMesh3D() const noexcept { return navMesh3D_; }
    [[nodiscard]] const std::unordered_map<std::uint64_t, Animator3DRenderOverride>& LiveAnimator3DOverrides() const noexcept {
        return animator3DOverrides_;
    }

    // M4 3D Character Controller, Navigation & Skeletal Animation Runtime APIs
    bool MoveAndSlide3D(std::uint64_t entityId, PhysicsVec3 velocity, double dt);
    [[nodiscard]] bool IsCharacterOnFloor3D(std::uint64_t entityId) const noexcept;
    [[nodiscard]] bool IsCharacterOnWall3D(std::uint64_t entityId) const noexcept;
    [[nodiscard]] bool DidCharacterStepUp3D(std::uint64_t entityId) const noexcept;
    [[nodiscard]] PhysicsVec3 GetCharacterFloorNormal3D(std::uint64_t entityId) const noexcept;

    std::size_t BakeNavMesh3D(const NavMeshBakeSettings& settings = {});
    bool FindNavPath3D(const FloatVec3& start, const FloatVec3& goal, std::vector<FloatVec3>& outWaypoints);
    bool SetNavAgentTarget3D(std::uint64_t entityId, const FloatVec3& targetPos);

    bool PlayAnimation3D(std::uint64_t entityId, std::string_view clipName, bool loop = true);
    bool CrossFadeAnimation3D(std::uint64_t entityId, std::string_view clipName, float fadeDurationSec, bool loop = true);
    [[nodiscard]] bool GetBoneWorldPosition3D(std::uint64_t entityId, std::string_view boneName, FloatVec3& outWorldPos);

    void SetMaxPhysicsSubStep(double maxSubStepSeconds) noexcept {
        fixedPhysicsMaxSubStep_ = maxSubStepSeconds > 1e-4 ? maxSubStepSeconds : (1.0 / 60.0);
    }
    [[nodiscard]] std::vector<std::uint8_t> CapturePhysicsState() const { return physicsWorld_.CaptureState(); }
    bool RestorePhysicsState(const std::vector<std::uint8_t>& bytes);
    [[nodiscard]] std::uint64_t PhysicsStateHash() const noexcept { return physicsWorld_.StateHash(); }

    // Spatial Queries resolving canonical EngineWorld entity IDs
    [[nodiscard]] std::optional<PhysicsRaycastHit2D> Raycast2D(
        PhysicsVec2 origin,
        PhysicsVec2 direction,
        double maxDistance,
        std::uint32_t layerMask = 0xFFFFFFFFu) const;
    [[nodiscard]] std::optional<PhysicsRaycastHit3D> Raycast3D(
        PhysicsVec3 origin,
        PhysicsVec3 direction,
        double maxDistance,
        std::uint32_t layerMask = 0xFFFFFFFFu) const;

    // Save/Load Slots & Live HUD State
    bool SaveSlot(const std::string& key, const std::string& value);
    [[nodiscard]] std::string LoadSlot(const std::string& key) const;

    bool SetHudText(const std::string& elementName, const std::string& text);
    [[nodiscard]] std::string GetHudText(const std::string& elementName) const;
    bool SetHudVisible(const std::string& elementName, bool visible);
    [[nodiscard]] bool IsHudVisible(const std::string& elementName) const noexcept;
    bool SetHudState(const std::string& stateName);
    bool SetHudProgress(const std::string& elementName, double value01);
    bool SetHudImageViewbox(const std::string& elementName, double vx, double vy, double vw, double vh);
    bool SetHudData(const std::string& key, const std::string& payload);
    void PushHudCommand(std::string cmd);
    [[nodiscard]] std::string PollHudCommand();
    [[nodiscard]] const std::map<std::string, std::string>& HudDataMap() const noexcept { return hudDataMap_; }
    void SetViewportDimensions(std::uint32_t width, std::uint32_t height) noexcept {
        if (width > 0u) viewportWidth_ = width;
        if (height > 0u) viewportHeight_ = height;
    }
    [[nodiscard]] std::uint32_t ViewportWidth() const noexcept { return viewportWidth_; }
    [[nodiscard]] std::uint32_t ViewportHeight() const noexcept { return viewportHeight_; }
    [[nodiscard]] const std::vector<OverlayQuad2D>& LiveOverlayQuads2D() const noexcept { return overlayQuads2D_; }
    void ClearOverlayQuads2D() noexcept { overlayQuads2D_.clear(); }
    [[nodiscard]] const std::string& HudState() const noexcept { return hudVisualState_; }
    [[nodiscard]] const std::map<std::string, HudElementRuntimeState>& HudElements() const noexcept { return hudElements_; }
    [[nodiscard]] std::uint64_t HudStateRevision() const noexcept { return hudStateRevision_; }
    void CompositeHudOverlayRgba(
        std::vector<std::uint8_t>& ioRgba,
        std::uint32_t width,
        std::uint32_t height) const;

    // Entity Lookup & Timing
    [[nodiscard]] realscript::game::SceneEntityId LookupRuntimeEntity(std::uint64_t documentEntityId) const noexcept;
    [[nodiscard]] std::uint64_t ExternalIdForRuntime(realscript::game::SceneEntityId runtimeEntityId) const noexcept;
    [[nodiscard]] std::uint64_t NormalizeEntityId(std::uint64_t anyEntityId) const noexcept;
    [[nodiscard]] std::uint64_t FindEntityByUniqueName(std::string_view uniqueName) const noexcept;
    [[nodiscard]] const std::vector<FlattenedEntity>& LiveEntities() const noexcept { return liveEntities_; }
    [[nodiscard]] realscript::game::SceneScriptRuntime* SceneRuntime() noexcept { return sceneRuntime_.get(); }
    [[nodiscard]] const realscript::game::SceneScriptRuntime* SceneRuntime() const noexcept { return sceneRuntime_.get(); }
    [[nodiscard]] realscript::game::ScriptRuntime* ScriptVm() noexcept { return scriptRuntime_.get(); }
    [[nodiscard]] double ElapsedTime() const noexcept { return elapsedTime_; }
    [[nodiscard]] std::uint64_t FrameCount() const noexcept { return frameCount_; }

#if defined(AERO_ENGINE_HAS_GAMEPACK_BRIDGE)
    // First-class zero-RTTI AeroGUI2 IView <-> SceneScriptRuntime bridge (SimState, SimCommand, Track-B ECS)
    bool BindHudView(
        aero::IView& view,
        const aero::GamePackBridgeConfig& config = aero::GamePackBridgeConfig{});
    void UnbindHudView() noexcept;
    [[nodiscard]] aero::GamePackBridge* HudBridge() noexcept { return hudBridge_.get(); }
    [[nodiscard]] const aero::GamePackBridge* HudBridge() const noexcept { return hudBridge_.get(); }
#endif

    void SetScriptInstructionBudget(std::uint64_t budget) noexcept;
    [[nodiscard]] std::uint64_t ScriptInstructionBudget() const noexcept { return scriptInstructionBudget_; }

    // Console & Structured Logs (backwards-compatible ConsoleLogs() + structured EngineLogEntry)
    [[nodiscard]] const std::vector<std::string>& ConsoleLogs() const noexcept { return consoleLogs_; }
    [[nodiscard]] const std::vector<EngineLogEntry>& StructuredLogs() const noexcept { return structuredLogs_; }
    void AppendConsoleLog(std::string msg, EngineLogLevel level = EngineLogLevel::Info);
    void ClearConsoleLogs() noexcept {
        consoleLogs_.clear();
        structuredLogs_.clear();
    }

    [[nodiscard]] static realscript::runtime::Value ToRuntimeValue(const ScenePropertyValue& prop);
    [[nodiscard]] static ScenePropertyValue FromRuntimeValue(const realscript::runtime::Value& val);

private:
    void SyncPhysicsPositionsToSceneRuntime();
    void SyncRuntimeTransformsToLiveEntities();
    void SyncAudioSourcesAndListener();
    void DispatchSolidPhysicsCallbacks();
    void AttachEntityMotionInstance(std::uint64_t extId, const MotionSceneData& ms);
    void AttachEntityAnimator2D(std::uint64_t extId, const Animator2DData& a2d);
    void SyncAnimator2DEntity(std::uint64_t extId);
    void SyncSocketMountedChildren(double deltaTime);
    void StepMotionAndDispatchHitboxes(double deltaTime);
    void StepNavAgents3D(double deltaTime);
    void StepAnimators3D(double deltaTime);
    void StepSpringArmCameras3D(double deltaTime);
    void StepSequencers(double deltaTime);
    void AttachEntitySequencerInstance(std::uint64_t extId, const SequencerPlayerData& sp);
    [[nodiscard]] EntityRecord* FindLiveEntityMutable(std::int64_t entityId) noexcept;
    static bool ApplyDynamicScriptProperty(
        std::int64_t id,
        const std::string& typeName,
        const std::string& propName,
        const ScenePropertyValue& val);
    [[nodiscard]] std::string ResolveRuntimeAssetPath(const std::string& relOrAbs) const;
    [[nodiscard]] const GltfSceneAsset* GetOrLoadRuntimeGltf(const std::string& relPath);
    [[nodiscard]] const TileSetAsset* GetOrLoadRuntimeTileSet(const std::string& relPath);
    void RebuildDerivedTilemapLayers();

    struct CharacterRuntimeState2D {
        CharacterSlideSettings2D settings{};
        double coyoteTimeSec = 0.10;
        bool isOnFloor = false;
        bool isOnWall = false;
        bool isOnCeiling = false;
        PhysicsVec2 floorNormal{0.0, 1.0};
        double coyoteTimer = 0.0;
    };

    struct CharacterRuntimeState3D {
        CharacterSlideSettings3D settings{};
        double coyoteTimeSec = 0.10;
        double coyoteTimer = 0.0;
        bool isOnFloor = false;
        bool isOnWall = false;
        bool isOnCeiling = false;
        bool steppedUp = false;
        PhysicsVec3 floorNormal{0.0, 1.0, 0.0};
        PhysicsVec3 wallNormal{0.0, 0.0, 0.0};
    };

    struct AnimatorRuntimeState3D {
        std::string meshPath;
        std::string clipName;
        float currentTimeSec = 0.0f;
        float speed = 1.0f;
        bool loop = true;
        bool playing = true;
        std::string prevClipName;
        float prevTimeSec = 0.0f;
        bool prevLoop = true;
        float blendElapsed = 0.0f;
        float blendDuration = 0.0f;
        std::string attachBoneName;
        std::uint64_t attachChildEntityId = 0u;
    };

    struct NavAgentRuntimeState3D {
        FloatVec3 targetPosition{0.0f, 0.0f, 0.0f};
        FloatVec3 lastPathedGoal{1e9f, 1e9f, 1e9f};
        std::vector<FloatVec3> waypoints;
        std::size_t waypointIndex = 0u;
        FloatVec3 velocity{0.0f, 0.0f, 0.0f};
        float moveSpeed = 4.5f;
        float acceleration = 16.0f;
        float stoppingDistance = 0.25f;
        float avoidanceRadius = 0.50f;
        bool autoRepath = true;
        bool enabled = true;
    };

    double lastDeltaTime_ = 0.016;
    double elapsedTime_ = 0.0;
    std::uint64_t frameCount_ = 0u;
    double fixedPhysicsMaxSubStep_ = 1.0 / 60.0;
    std::uint64_t scriptInstructionBudget_ = 0u;
    std::filesystem::path assetRootDir_;
    mutable FloatVec3 smoothedCamPos_{0.0f, 0.0f, 10.0f};
    mutable bool camSmoothInitialized_ = false;
    float cameraTrauma_ = 0.0f;

    std::unique_ptr<realscript::game::ScriptRuntime> scriptRuntime_;
    std::unique_ptr<realscript::game::SceneScriptRuntime> sceneRuntime_;
    std::shared_ptr<realscript::game::GameplayHost> gameplayHost_;
    std::unique_ptr<realscript::game::SceneGameplayDriver> gameplayDriver_;
    PrefabResolver prefabResolver_{};
    const realscript::aot::ProgramDescriptor* aotDescriptor_ = nullptr;
#if defined(AERO_ENGINE_HAS_GAMEPACK_BRIDGE)
    std::unique_ptr<aero::GamePackBridge> hudBridge_;
#endif
    DeterministicPhysicsWorld physicsWorld_;
    AudioEngine audioEngine_;
    InputMap inputMap_;

    std::vector<FlattenedEntity> liveEntities_;
    std::unordered_map<std::uint64_t, realscript::game::SceneEntityId> docOrFlatIdToRuntime_;
    std::unordered_map<realscript::game::SceneEntityId, std::uint64_t> runtimeToExternalId_;
    std::unordered_map<realscript::game::SceneEntityId, std::size_t> runtimeToLiveIndex_;
    std::unordered_map<std::string, std::uint64_t> uniqueNameToExternalId_;
    std::unordered_set<std::uint64_t> initialDocEntityIds_;
    std::unordered_set<std::uint64_t> pendingDestroyedExternalIds_;
    std::uint64_t nextExternalEntityId_ = 1u;
    std::unordered_map<std::uint64_t, CharacterRuntimeState2D> characterStates2D_;
    std::unordered_map<std::uint64_t, CharacterRuntimeState3D> characterStates3D_;
    std::unordered_map<std::uint64_t, AnimatorRuntimeState3D> animatorStates3D_;
    std::unordered_map<std::uint64_t, Animator3DRenderOverride> animator3DOverrides_;
    std::unordered_map<std::uint64_t, NavAgentRuntimeState3D> navAgentStates3D_;
    std::unordered_map<std::string, GltfSceneAsset> gltfRuntimeCache_;
    std::unordered_map<std::string, TileSetAsset> tileSetRuntimeCache_;
    std::vector<FloatVec2> lastGridPath2D_;
    struct FlowFieldCache2D {
        bool valid = false;
        std::int64_t gridEntityId = 0;
        int minTx = 0;
        int minTy = 0;
        int width = 0;
        int height = 0;
        float cellW = 1.0f;
        float cellH = 1.0f;
        float originX = 0.0f;
        float originY = 0.0f;
        std::vector<float> dirX;
        std::vector<float> dirY;
    } flowField2D_;
    NavMesh3D navMesh3D_;
    aero::motion::UnifiedMotionRuntime motionRuntime_;
    std::unordered_map<std::string, std::shared_ptr<const aero::motion::MotionDocumentOwner>> motionDocCache_;
    std::unordered_map<std::uint64_t, aero::motion::MotionInstanceHandle> motionInstances_;
    anim2d::Anim2DRuntime anim2dRuntime_;
    std::unordered_map<std::string, std::shared_ptr<const anim2d::Anim2DControllerAsset>> anim2dAssetCache_;
    std::unordered_map<std::uint64_t, anim2d::Anim2DInstanceHandle> anim2dInstances_;
    std::unordered_map<std::uint64_t, std::uint64_t> anim2dHandleToExtId_;
    std::unordered_map<std::uint64_t, std::vector<float>> particleBursts2D_;
    struct HitboxOverlapKey {
        std::uint64_t attackerExtId = 0u;
        std::uint64_t targetExtId = 0u;
        std::string hitboxName;

        [[nodiscard]] bool operator<(const HitboxOverlapKey& o) const noexcept {
            if (attackerExtId != o.attackerExtId) return attackerExtId < o.attackerExtId;
            if (targetExtId != o.targetExtId) return targetExtId < o.targetExtId;
            return hitboxName < o.hitboxName;
        }
    };
    struct HitboxGroupKey {
        std::uint64_t attackerExtId = 0u;
        std::uint64_t targetExtId = 0u;
        std::uint32_t attackEpoch = 0u;
        std::int32_t hitGroup = 0;

        [[nodiscard]] bool operator<(const HitboxGroupKey& o) const noexcept {
            if (attackerExtId != o.attackerExtId) return attackerExtId < o.attackerExtId;
            if (targetExtId != o.targetExtId) return targetExtId < o.targetExtId;
            if (attackEpoch != o.attackEpoch) return attackEpoch < o.attackEpoch;
            return hitGroup < o.hitGroup;
        }
    };
    std::set<HitboxOverlapKey> prevMotionHitboxOverlaps_;
    std::set<HitboxOverlapKey> prevAnimTriggerOverlaps_;
    std::set<HitboxGroupKey> firedAnimHitGroups_;

    struct DynamicSignalConnection {
        std::uint64_t srcEntityId = 0u;
        std::string srcComp;
        std::string signalName;
        std::uint64_t dstEntityId = 0u;
        std::string dstComp;
        std::string dstMethod;
    };

    struct ActiveSequencerRuntime {
        std::unique_ptr<SequencerClip> clip;
        std::unique_ptr<SequencerPlayer> player;
        float speed = 1.0f;
    };

    std::unordered_map<std::uint64_t, AudioSourceBinding> audioSources_;
    std::uint64_t audioListenerEntityId_ = 0u;
    std::unordered_map<std::uint64_t, ActiveSequencerRuntime> sequencerStates_;
    std::vector<DynamicSignalConnection> dynamicSignals_;
    std::unordered_map<std::string, std::string> saveSlots_;
    std::map<std::string, HudElementRuntimeState> hudElements_;
    std::map<std::string, std::string> hudDataMap_;
    std::vector<std::string> hudCommandQueue_;
    std::vector<OverlayQuad2D> overlayQuads2D_;
    std::uint32_t viewportWidth_ = 1280u;
    std::uint32_t viewportHeight_ = 720u;
    std::string hudVisualState_;
    std::uint64_t hudStateRevision_ = 0u;
    std::set<std::pair<std::uint64_t, std::uint64_t>> prevSolidContacts2D_;
    std::set<std::pair<std::uint64_t, std::uint64_t>> prevTriggerOverlaps2D_;
    std::set<std::pair<std::uint64_t, std::uint64_t>> prevSolidContacts3D_;

    std::vector<std::string> consoleLogs_;
    std::vector<EngineLogEntry> structuredLogs_;
};

// Inline in caller's translation unit so std::function / std::shared_ptr inside HostApi
// always matches the caller's RTTI configuration on MSVC (/GR vs /GR-).
inline void RegisterEngineScriptBindings(realscript::game::GameApi& api) {
    // --- Existing 8 Backwards-Compatible Bindings ---
    api.function("Aero.Engine", "Log", [](std::string message) {
        EngineWorld::ScriptHookLog(std::move(message));
    });
    api.function("Aero.Engine", "GetDeltaTime", []() -> double {
        return EngineWorld::ScriptHookGetDeltaTime();
    });
    api.function("Aero.Engine", "IsActionPressed", [](std::string action) -> bool {
        return EngineWorld::ScriptHookIsActionPressed(action);
    });
    api.function("Aero.Engine", "TranslateEntity", [](std::int64_t docEntityId, double dx, double dy, double dz) -> bool {
        return EngineWorld::ScriptHookTranslateEntity(docEntityId, dx, dy, dz);
    });
    api.function("Aero.Engine", "SetEntityPosition", [](std::int64_t docEntityId, double x, double y, double z) -> bool {
        return EngineWorld::ScriptHookSetEntityPosition(docEntityId, x, y, z);
    });
    api.function("Aero.Engine", "GetEntityPositionX", [](std::int64_t docEntityId) -> double {
        return EngineWorld::ScriptHookGetEntityPositionX(docEntityId);
    });
    api.function("Aero.Engine", "GetEntityPositionY", [](std::int64_t docEntityId) -> double {
        return EngineWorld::ScriptHookGetEntityPositionY(docEntityId);
    });
    api.function("Aero.Engine", "GetEntityPositionZ", [](std::int64_t docEntityId) -> double {
        return EngineWorld::ScriptHookGetEntityPositionZ(docEntityId);
    });

    // --- Entities & Hierarchy ---
    api.function("Aero.Engine", "SpawnEntity", [](std::string name) -> std::int64_t {
        return EngineWorld::ScriptHookSpawnEntity(std::move(name));
    });
    api.function("Aero.Engine", "DestroyEntity", [](std::int64_t id) -> bool {
        return EngineWorld::ScriptHookDestroyEntity(id);
    });
    api.function("Aero.Engine", "IsEntityAlive", [](std::int64_t id) -> bool {
        return EngineWorld::ScriptHookIsEntityAlive(id);
    });
    api.function("Aero.Engine", "FindEntityByName", [](std::string name) -> std::int64_t {
        return EngineWorld::ScriptHookFindEntityByName(name);
    });
    api.function("Aero.Engine", "FindEntityByUniqueName", [](std::string uniqueName) -> std::int64_t {
        return EngineWorld::ScriptHookFindEntityByUniqueName(uniqueName);
    });
    api.function("Aero.Engine", "SetEntityActive", [](std::int64_t id, bool active) -> bool {
        return EngineWorld::ScriptHookSetEntityActive(id, active);
    });
    api.function("Aero.Engine", "IsEntityActive", [](std::int64_t id) -> bool {
        return EngineWorld::ScriptHookIsEntityActive(id);
    });
    api.function("Aero.Engine", "SetParent", [](std::int64_t childId, std::int64_t parentId) -> bool {
        return EngineWorld::ScriptHookSetParent(childId, parentId);
    });
    api.function("Aero.Engine", "GetParent", [](std::int64_t id) -> std::int64_t {
        return EngineWorld::ScriptHookGetParent(id);
    });
    api.function("Aero.Engine", "AddToGroup", [](std::int64_t id, std::string group) -> bool {
        return EngineWorld::ScriptHookAddToGroup(id, group);
    });
    api.function("Aero.Engine", "IsInGroup", [](std::int64_t id, std::string group) -> bool {
        return EngineWorld::ScriptHookIsInGroup(id, group);
    });
    api.function("Aero.Engine", "GetGroupCount", [](std::string group) -> std::int32_t {
        return EngineWorld::ScriptHookGetGroupCount(group);
    });
    api.function("Aero.Engine", "FindChild", [](std::int64_t parentId, std::string childName) -> std::int64_t {
        return EngineWorld::ScriptHookFindChild(parentId, childName);
    });
    api.function("Aero.Engine", "GetNode", [](std::int64_t fromId, std::string nodePath) -> std::int64_t {
        return EngineWorld::ScriptHookGetNode(fromId, nodePath);
    });
    api.function("Aero.Engine", "GetChildCount", [](std::int64_t parentId) -> std::int32_t {
        return EngineWorld::ScriptHookGetChildCount(parentId);
    });
    api.function("Aero.Engine", "GetChild", [](std::int64_t parentId, std::int32_t index) -> std::int64_t {
        return EngineWorld::ScriptHookGetChild(parentId, index);
    });

    api.function("Aero.Engine", "SetCollisionDisabled2D", [](std::int64_t id, bool disabled) -> bool {
        return EngineWorld::ScriptHookSetCollisionDisabled2D(id, disabled);
    });
    api.function("Aero.Engine", "IsCollisionDisabled2D", [](std::int64_t id) -> bool {
        return EngineWorld::ScriptHookIsCollisionDisabled2D(id);
    });
    api.function("Aero.Engine", "SetCollisionSize2D", [](std::int64_t id, double halfW, double halfH) -> bool {
        return EngineWorld::ScriptHookSetCollisionSize2D(id, halfW, halfH);
    });
    api.function("Aero.Engine", "SetCollisionOffset2D", [](std::int64_t id, double offX, double offY) -> bool {
        return EngineWorld::ScriptHookSetCollisionOffset2D(id, offX, offY);
    });
    api.function("Aero.Engine", "SetCollisionLayer2D", [](std::int64_t id, std::int32_t layerMask) -> bool {
        return EngineWorld::ScriptHookSetCollisionLayer2D(id, layerMask);
    });

    // --- Transform ---
    api.function("Aero.Engine", "GetEntityRotationX", [](std::int64_t id) -> double {
        return EngineWorld::ScriptHookGetEntityRotationX(id);
    });
    api.function("Aero.Engine", "GetEntityRotationY", [](std::int64_t id) -> double {
        return EngineWorld::ScriptHookGetEntityRotationY(id);
    });
    api.function("Aero.Engine", "GetEntityRotationZ", [](std::int64_t id) -> double {
        return EngineWorld::ScriptHookGetEntityRotationZ(id);
    });
    api.function("Aero.Engine", "SetEntityRotation", [](std::int64_t id, double rx, double ry, double rz) -> bool {
        return EngineWorld::ScriptHookSetEntityRotation(id, rx, ry, rz);
    });
    api.function("Aero.Engine", "SetEntityRotationZ", [](std::int64_t id, double degZ) -> bool {
        return EngineWorld::ScriptHookSetEntityRotationZ(id, degZ);
    });
    api.function("Aero.Engine", "SetEntityScale", [](std::int64_t id, double sx, double sy, double sz) -> bool {
        return EngineWorld::ScriptHookSetEntityScale(id, sx, sy, sz);
    });
    api.function("Aero.Engine", "LookAt3D", [](std::int64_t id, double tx, double ty, double tz) -> bool {
        return EngineWorld::ScriptHookLookAt3D(id, tx, ty, tz);
    });

    // --- 2D Sprite, Physics & Raycast ---
    api.function("Aero.Engine", "SetSpriteFlip2D", [](std::int64_t entityId, bool flipX, bool flipY) -> bool {
        return EngineWorld::ScriptHookSetSpriteFlip2D(entityId, flipX, flipY);
    });
    api.function("Aero.Engine", "SetSpriteSlice2D", [](std::int64_t entityId, std::string sliceName) -> bool {
        return EngineWorld::ScriptHookSetSpriteSlice2D(entityId, sliceName);
    });
    api.function("Aero.Engine", "SetSpriteColor2D", [](std::int64_t entityId, double r, double g, double b, double a) -> bool {
        return EngineWorld::ScriptHookSetSpriteColor2D(entityId, r, g, b, a);
    });
    api.function("Aero.Engine", "OverlapBox2DFirst", [](double cx, double cy, double hx, double hy, std::int64_t ignoreEntityId) -> std::int64_t {
        return EngineWorld::ScriptHookOverlapBox2DFirst(cx, cy, hx, hy, ignoreEntityId);
    });
    api.function("Aero.Engine", "SetVelocity2D", [](std::int64_t id, double vx, double vy) -> bool {
        return EngineWorld::ScriptHookSetVelocity2D(id, vx, vy);
    });
    api.function("Aero.Engine", "GetVelocity2DX", [](std::int64_t id) -> double {
        return EngineWorld::ScriptHookGetVelocity2DX(id);
    });
    api.function("Aero.Engine", "GetVelocity2DY", [](std::int64_t id) -> double {
        return EngineWorld::ScriptHookGetVelocity2DY(id);
    });
    api.function("Aero.Engine", "AddImpulse2D", [](std::int64_t id, double ix, double iy) -> bool {
        return EngineWorld::ScriptHookAddImpulse2D(id, ix, iy);
    });
    api.function("Aero.Engine", "MoveAndSlide2D", [](std::int64_t id, double vx, double vy, double dt) -> bool {
        return EngineWorld::ScriptHookMoveAndSlide2D(id, vx, vy, dt);
    });
    api.function("Aero.Engine", "IsOnFloor2D", [](std::int64_t id) -> bool {
        return EngineWorld::ScriptHookIsOnFloor2D(id);
    });
    api.function("Aero.Engine", "IsOnWall2D", [](std::int64_t id) -> bool {
        return EngineWorld::ScriptHookIsOnWall2D(id);
    });
    api.function("Aero.Engine", "IsOnCeiling2D", [](std::int64_t id) -> bool {
        return EngineWorld::ScriptHookIsOnCeiling2D(id);
    });
    api.function("Aero.Engine", "GetFloorNormalX2D", [](std::int64_t id) -> double {
        return EngineWorld::ScriptHookGetFloorNormalX2D(id);
    });
    api.function("Aero.Engine", "GetFloorNormalY2D", [](std::int64_t id) -> double {
        return EngineWorld::ScriptHookGetFloorNormalY2D(id);
    });
    api.function("Aero.Engine", "MotionSetFloat", [](std::int64_t id, std::string name, double val) -> bool {
        return EngineWorld::ScriptHookMotionSetFloat(id, name, val);
    });
    api.function("Aero.Engine", "MotionSetInt", [](std::int64_t id, std::string name, std::int32_t val) -> bool {
        return EngineWorld::ScriptHookMotionSetInt(id, name, val);
    });
    api.function("Aero.Engine", "MotionSetBool", [](std::int64_t id, std::string name, bool val) -> bool {
        return EngineWorld::ScriptHookMotionSetBool(id, name, val);
    });
    api.function("Aero.Engine", "MotionFireTrigger", [](std::int64_t id, std::string name) -> bool {
        return EngineWorld::ScriptHookMotionFireTrigger(id, name);
    });
    api.function("Aero.Engine", "MotionPlayState", [](std::int64_t id, std::string stateOrClipName) -> bool {
        return EngineWorld::ScriptHookMotionPlayState(id, stateOrClipName);
    });
    api.function("Aero.Engine", "AnimSetFloat", [](std::int64_t id, std::string name, double val) -> bool {
        return EngineWorld::ScriptHookAnimSetFloat(id, name, val);
    });
    api.function("Aero.Engine", "AnimSetInt", [](std::int64_t id, std::string name, std::int32_t val) -> bool {
        return EngineWorld::ScriptHookAnimSetInt(id, name, val);
    });
    api.function("Aero.Engine", "AnimSetBool", [](std::int64_t id, std::string name, bool val) -> bool {
        return EngineWorld::ScriptHookAnimSetBool(id, name, val);
    });
    api.function("Aero.Engine", "AnimFireTrigger", [](std::int64_t id, std::string name) -> bool {
        return EngineWorld::ScriptHookAnimFireTrigger(id, name);
    });
    api.function("Aero.Engine", "AnimPlayState", [](std::int64_t id, std::string stateOrClipName) -> bool {
        return EngineWorld::ScriptHookAnimPlayState(id, stateOrClipName);
    });
    api.function("Aero.Engine", "AnimGetCurrentState", [](std::int64_t id) -> std::string {
        return EngineWorld::ScriptHookAnimGetCurrentState(id);
    });
    api.function("Aero.Engine", "AnimSetDirectionIndex", [](std::int64_t id, std::int32_t dir32) -> bool {
        return EngineWorld::ScriptHookAnimSetDirectionIndex(id, dir32);
    });
    api.function("Aero.Engine", "AnimSetDirectionAngleDeg", [](std::int64_t id, double angleDeg) -> bool {
        return EngineWorld::ScriptHookAnimSetDirectionAngleDeg(id, angleDeg);
    });
    api.function("Aero.Engine", "AnimSetDirectionVector", [](std::int64_t id, double dx, double dy) -> bool {
        return EngineWorld::ScriptHookAnimSetDirectionVector(id, dx, dy);
    });
    api.function("Aero.Engine", "AnimSetSpeed", [](std::int64_t id, double speed) -> bool {
        return EngineWorld::ScriptHookAnimSetSpeed(id, speed);
    });
    api.function("Aero.Engine", "AnimForceFrame", [](std::int64_t id, std::string clipName, std::int32_t frameIdx) -> bool {
        return EngineWorld::ScriptHookAnimForceFrame(id, clipName, frameIdx);
    });
    api.function("Aero.Engine", "AnimSetSkin", [](std::int64_t id, std::string skinName) -> bool {
        return EngineWorld::ScriptHookAnimSetSkin(id, skinName);
    });
    api.function("Aero.Engine", "AnimSetSlotTexture", [](std::int64_t id, std::string slotName, std::string texturePath) -> bool {
        return EngineWorld::ScriptHookAnimSetSlotTexture(id, slotName, texturePath);
    });
    api.function("Aero.Engine", "AnimSetTrackVisible", [](std::int64_t id, std::string trackName, bool visible) -> bool {
        return EngineWorld::ScriptHookAnimSetTrackVisible(id, trackName, visible);
    });
    api.function("Aero.Engine", "AnimEquip", [](std::int64_t id, std::string mountName, std::string assetPath, std::string sliceName) -> bool {
        return EngineWorld::ScriptHookAnimEquip(id, mountName, assetPath, sliceName);
    });
    api.function("Aero.Engine", "AnimClearEquip", [](std::int64_t id, std::string mountName) -> bool {
        return EngineWorld::ScriptHookAnimClearEquip(id, mountName);
    });
    api.function("Aero.Engine", "AnimSetHitstop", [](std::int64_t id, std::int32_t ticks) -> bool {
        return EngineWorld::ScriptHookAnimSetHitstop(id, ticks);
    });
    api.function("Aero.Engine", "AnimIsInWindow", [](std::int64_t id, std::string kindOrName, std::string tag) -> bool {
        return EngineWorld::ScriptHookAnimIsInWindow(id, kindOrName, tag);
    });
    api.function("Aero.Engine", "AnimResetTrigger", [](std::int64_t id, std::string name) -> bool {
        return EngineWorld::ScriptHookAnimResetTrigger(id, name);
    });
    api.function("Aero.Engine", "AnimSetLayerWeight", [](std::int64_t id, std::int32_t layerIdx, double weight) -> bool {
        return EngineWorld::ScriptHookAnimSetLayerWeight(id, layerIdx, weight);
    });
    api.function("Aero.Engine", "AnimGetRootMotionDeltaX", [](std::int64_t id) -> double {
        return EngineWorld::ScriptHookAnimGetRootMotionDeltaX(id);
    });
    api.function("Aero.Engine", "AnimGetRootMotionDeltaY", [](std::int64_t id) -> double {
        return EngineWorld::ScriptHookAnimGetRootMotionDeltaY(id);
    });
    api.function("Aero.Engine", "AnimClearRootMotion", [](std::int64_t id) -> bool {
        return EngineWorld::ScriptHookAnimClearRootMotion(id);
    });
    api.function("Aero.Engine", "GetSocketWorldX", [](std::int64_t id, std::string socketName) -> double {
        return EngineWorld::ScriptHookGetSocketWorldX(id, socketName);
    });
    api.function("Aero.Engine", "GetSocketWorldY", [](std::int64_t id, std::string socketName) -> double {
        return EngineWorld::ScriptHookGetSocketWorldY(id, socketName);
    });
    api.function("Aero.Engine", "GetSocketWorldRotDeg", [](std::int64_t id, std::string socketName) -> double {
        return EngineWorld::ScriptHookGetSocketWorldRotDeg(id, socketName);
    });
    api.function("Aero.Engine", "AttachToSocket", [](std::int64_t childId, std::int64_t parentId, std::string socketName) -> bool {
        return EngineWorld::ScriptHookAttachToSocket(childId, parentId, socketName);
    });
    api.function("Aero.Engine", "UnmountFromSocket", [](std::int64_t childId) -> bool {
        return EngineWorld::ScriptHookUnmountFromSocket(childId);
    });
    api.function("Aero.Engine", "SetSpriteMaskTint", [](std::int64_t id, double r, double g, double b, double a) -> bool {
        return EngineWorld::ScriptHookSetSpriteMaskTint(id, r, g, b, a);
    });
    api.function("Aero.Engine", "ParticleEmitBurst", [](std::int64_t id, std::int32_t count) -> bool {
        return EngineWorld::ScriptHookParticleEmitBurst(id, count);
    });
    api.function("Aero.Engine", "SetParticleEmitting2D", [](std::int64_t id, bool emitting) -> bool {
        return EngineWorld::ScriptHookSetParticleEmitting2D(id, emitting);
    });
    api.function("Aero.Engine", "AddAnimator2D", [](std::int64_t id, std::string controllerPath, std::string initialState, bool autoPlay, double pixelsPerUnit) -> bool {
        return EngineWorld::ScriptHookAddAnimator2D(id, controllerPath, initialState, autoPlay, pixelsPerUnit);
    });
    api.function("Aero.Engine", "InstantiateAnim2D", [](std::string controllerPath, double x, double y, double z) -> std::int64_t {
        return EngineWorld::ScriptHookInstantiateAnim2D(controllerPath, x, y, z);
    });
    api.function("Aero.Engine", "SpawnAtSocket", [](std::int64_t entityId, std::string socketName, std::string assetPath) -> std::int64_t {
        return EngineWorld::ScriptHookSpawnAtSocket(entityId, socketName, assetPath);
    });
    api.function("Aero.Engine", "AddSpriteRenderer2D", [](std::int64_t id, std::string texturePath, std::string sliceName, double width, double height, std::int32_t sortingOrder, bool ySort) -> bool {
        return EngineWorld::ScriptHookAddSpriteRenderer2D(id, texturePath, sliceName, width, height, sortingOrder, ySort);
    });
    api.function("Aero.Engine", "AddMotionScene", [](std::int64_t id, std::string sourcePath, std::string stateMachine, bool autoPlay, double pixelsPerUnit) -> bool {
        return EngineWorld::ScriptHookAddMotionScene(id, sourcePath, stateMachine, autoPlay, pixelsPerUnit);
    });
    api.function("Aero.Engine", "AttachScript", [](std::int64_t id, std::string typeName) -> bool {
        return EngineWorld::ScriptHookAttachScript(id, typeName);
    });
    api.function("Aero.Engine", "SetScriptInt", [](std::int64_t id, std::string typeName, std::string propName, std::int32_t val) -> bool {
        return EngineWorld::ScriptHookSetScriptInt(id, typeName, propName, val);
    });
    api.function("Aero.Engine", "SetScriptFloat", [](std::int64_t id, std::string typeName, std::string propName, double val) -> bool {
        return EngineWorld::ScriptHookSetScriptFloat(id, typeName, propName, val);
    });
    api.function("Aero.Engine", "AddCameraTrauma", [](double amount) {
        EngineWorld::ScriptHookAddCameraTrauma(amount);
    });
    api.function("Aero.Engine", "SetVelocity3D", [](std::int64_t id, double vx, double vy, double vz) -> bool {
        return EngineWorld::ScriptHookSetVelocity3D(id, vx, vy, vz);
    });
    api.function("Aero.Engine", "GetVelocity3DX", [](std::int64_t id) -> double {
        return EngineWorld::ScriptHookGetVelocity3DX(id);
    });
    api.function("Aero.Engine", "GetVelocity3DY", [](std::int64_t id) -> double {
        return EngineWorld::ScriptHookGetVelocity3DY(id);
    });
    api.function("Aero.Engine", "GetVelocity3DZ", [](std::int64_t id) -> double {
        return EngineWorld::ScriptHookGetVelocity3DZ(id);
    });
    api.function("Aero.Engine", "AddImpulse3D", [](std::int64_t id, double ix, double iy, double iz) -> bool {
        return EngineWorld::ScriptHookAddImpulse3D(id, ix, iy, iz);
    });
    api.function("Aero.Engine", "Raycast2DHitEntity", [](double ox, double oy, double dx, double dy, double maxDist) -> std::int64_t {
        return EngineWorld::ScriptHookRaycast2DHitEntity(ox, oy, dx, dy, maxDist);
    });
    api.function("Aero.Engine", "Raycast3DHitEntity", [](double ox, double oy, double oz, double dx, double dy, double dz, double maxDist) -> std::int64_t {
        return EngineWorld::ScriptHookRaycast3DHitEntity(ox, oy, oz, dx, dy, dz, maxDist);
    });
    api.function("Aero.Engine", "Raycast3DDistance", [](double ox, double oy, double oz, double dx, double dy, double dz, double maxDist) -> double {
        return EngineWorld::ScriptHookRaycast3DDistance(ox, oy, oz, dx, dy, dz, maxDist);
    });
    api.function("Aero.Engine", "OverlapSphere3DFirst", [](double cx, double cy, double cz, double r, std::int64_t ignoreId) -> std::int64_t {
        return EngineWorld::ScriptHookOverlapSphere3DFirst(cx, cy, cz, r, ignoreId);
    });
    api.function("Aero.Engine", "SetLightIntensity3D", [](std::int64_t id, double intensity) -> bool {
        return EngineWorld::ScriptHookSetLightIntensity3D(id, intensity);
    });
    api.function("Aero.Engine", "SetLightColor3D", [](std::int64_t id, double r, double g, double b) -> bool {
        return EngineWorld::ScriptHookSetLightColor3D(id, r, g, b);
    });
    api.function("Aero.Engine", "SetParticleEmitting3D", [](std::int64_t id, bool emitting) -> bool {
        return EngineWorld::ScriptHookSetParticleEmitting3D(id, emitting);
    });

    // --- Input & Signals ---
    api.function("Aero.Engine", "GetMouseDeltaX", []() -> double {
        return EngineWorld::ScriptHookGetMouseDeltaX();
    });
    api.function("Aero.Engine", "GetMouseDeltaY", []() -> double {
        return EngineWorld::ScriptHookGetMouseDeltaY();
    });
    api.function("Aero.Engine", "IsActionJustPressed", [](std::string action) -> bool {
        return EngineWorld::ScriptHookIsActionJustPressed(action);
    });
    api.function("Aero.Engine", "IsActionJustReleased", [](std::string action) -> bool {
        return EngineWorld::ScriptHookIsActionJustReleased(action);
    });
    api.function("Aero.Engine", "GetAxis2DX", [](std::string axis) -> double {
        return EngineWorld::ScriptHookGetAxis2DX(axis);
    });
    api.function("Aero.Engine", "GetAxis2DY", [](std::string axis) -> double {
        return EngineWorld::ScriptHookGetAxis2DY(axis);
    });
    api.function("Aero.Engine", "EmitSignal", [](std::int64_t entityId, std::string signalName) -> bool {
        return EngineWorld::ScriptHookEmitSignal(entityId, signalName);
    });
    api.function("Aero.Engine", "ConnectSignal", [](std::int64_t srcId, std::string srcComp, std::string signalName, std::int64_t dstId, std::string dstComp, std::string dstMethod) -> bool {
        return EngineWorld::ScriptHookConnectSignal(srcId, srcComp, signalName, dstId, dstComp, dstMethod);
    });

    // --- Audio ---
    api.function("Aero.Engine", "PlayAudio", [](std::string clipPath, double volume, bool loop) -> std::int64_t {
        return EngineWorld::ScriptHookPlayAudio(clipPath, volume, loop);
    });
    api.function("Aero.Engine", "PlayAudio3D", [](std::string clipPath, double x, double y, double z, double volume, double maxDist) -> std::int64_t {
        return EngineWorld::ScriptHookPlayAudio3D(clipPath, x, y, z, volume, maxDist);
    });
    api.function("Aero.Engine", "StopAudio", [](std::int64_t voiceId) -> bool {
        return EngineWorld::ScriptHookStopAudio(voiceId);
    });
    api.function("Aero.Engine", "SetBusVolume", [](std::string busName, double volume) -> bool {
        return EngineWorld::ScriptHookSetBusVolume(busName, volume);
    });

    // --- Utilities ---
    api.function("Aero.Engine", "LogWarning", [](std::string message) {
        EngineWorld::ScriptHookLogWarning(std::move(message));
    });
    api.function("Aero.Engine", "LogError", [](std::string message) {
        EngineWorld::ScriptHookLogError(std::move(message));
    });
    api.function("Aero.Engine", "GetElapsedTime", []() -> double {
        return EngineWorld::ScriptHookGetElapsedTime();
    });
    api.function("Aero.Engine", "SaveSlot", [](std::string key, std::string val) -> bool {
        return EngineWorld::ScriptHookSaveSlot(key, val);
    });
    api.function("Aero.Engine", "LoadSlot", [](std::string key) -> std::string {
        return EngineWorld::ScriptHookLoadSlot(key);
    });

    // --- Behavior OOP & GameplayHost ---
    api.function("Aero.Engine", "GetCurrentEntityId", []() -> std::int64_t {
        return EngineWorld::ScriptHookGetCurrentEntityId();
    });
    api.function("Aero.Engine", "ResolveExternalEntityId", [](std::int64_t id) -> std::int64_t {
        return EngineWorld::ScriptHookResolveExternalEntityId(id);
    });
    api.function("Aero.Engine", "InstantiatePrefab", [](std::string prefabPath, double x, double y, double z) -> std::int64_t {
        return EngineWorld::ScriptHookInstantiatePrefab(prefabPath, x, y, z);
    });
    api.function("Aero.Engine", "ScheduleTimer", [](std::int64_t entityId, std::string callbackMethod, double delaySec, bool repeat) -> std::int64_t {
        return EngineWorld::ScriptHookScheduleTimer(entityId, callbackMethod, delaySec, repeat);
    });
    api.function("Aero.Engine", "CancelTimer", [](std::int64_t timerId) -> bool {
        return EngineWorld::ScriptHookCancelTimer(timerId);
    });
    api.function("Aero.Engine", "MoveAndSlide3D", [](std::int64_t id, double vx, double vy, double vz, double dt) -> bool {
        return EngineWorld::ScriptHookMoveAndSlide3D(id, vx, vy, vz, dt);
    });
    api.function("Aero.Engine", "IsOnFloor3D", [](std::int64_t id) -> bool {
        return EngineWorld::ScriptHookIsOnFloor3D(id);
    });
    api.function("Aero.Engine", "IsOnWall3D", [](std::int64_t id) -> bool {
        return EngineWorld::ScriptHookIsOnWall3D(id);
    });
    api.function("Aero.Engine", "BakeNavMesh3D", [](double cellSize, double agentRadius) -> std::int64_t {
        return EngineWorld::ScriptHookBakeNavMesh3D(cellSize, agentRadius);
    });
    api.function("Aero.Engine", "SetNavAgentTarget3D", [](std::int64_t id, double tx, double ty, double tz) -> bool {
        return EngineWorld::ScriptHookSetNavAgentTarget3D(id, tx, ty, tz);
    });
    api.function("Aero.Engine", "PlayAnim3D", [](std::int64_t id, std::string clipName, bool loop) -> bool {
        return EngineWorld::ScriptHookPlayAnim3D(id, clipName, loop);
    });
    api.function("Aero.Engine", "CrossFadeAnim3D", [](std::int64_t id, std::string clipName, double fadeSec, bool loop) -> bool {
        return EngineWorld::ScriptHookCrossFadeAnim3D(id, clipName, fadeSec, loop);
    });

    // --- Live HUD Bridge ---
    api.function("Aero.Engine", "SetHudText", [](std::string elementName, std::string text) -> bool {
        return EngineWorld::ScriptHookSetHudText(elementName, text);
    });
    api.function("Aero.Engine", "GetHudText", [](std::string elementName) -> std::string {
        return EngineWorld::ScriptHookGetHudText(elementName);
    });
    api.function("Aero.Engine", "SetHudVisible", [](std::string elementName, bool visible) -> bool {
        return EngineWorld::ScriptHookSetHudVisible(elementName, visible);
    });
    api.function("Aero.Engine", "SetHudState", [](std::string stateName) -> bool {
        return EngineWorld::ScriptHookSetHudState(stateName);
    });
    api.function("Aero.Engine", "SetHudProgress", [](std::string elementName, double value01) -> bool {
        return EngineWorld::ScriptHookSetHudProgress(elementName, value01);
    });
    api.function("Aero.Engine", "SetHudImageViewbox", [](std::string elementName, double vx, double vy, double vw, double vh) -> bool {
        return EngineWorld::ScriptHookSetHudImageViewbox(elementName, vx, vy, vw, vh);
    });
    api.function("Aero.Engine", "SetHudData", [](std::string key, std::string payload) -> bool {
        return EngineWorld::ScriptHookSetHudData(key, payload);
    });
    api.function("Aero.Engine", "PollHudCommand", []() -> std::string {
        return EngineWorld::ScriptHookPollHudCommand();
    });

    // --- RTS Mouse, Camera2D, Dynamic Sprite & Overlay2D ---
    api.function("Aero.Engine", "GetMouseNormX", []() -> double {
        return EngineWorld::ScriptHookGetMouseNormX();
    });
    api.function("Aero.Engine", "GetMouseNormY", []() -> double {
        return EngineWorld::ScriptHookGetMouseNormY();
    });
    api.function("Aero.Engine", "GetMouseWheelDelta", []() -> double {
        return EngineWorld::ScriptHookGetMouseWheelDelta();
    });
    api.function("Aero.Engine", "IsMouseOverHud", []() -> bool {
        return EngineWorld::ScriptHookIsMouseOverHud();
    });
    api.function("Aero.Engine", "ScreenToWorld2DX", [](double normX, double normY) -> double {
        return EngineWorld::ScriptHookScreenToWorld2DX(normX, normY);
    });
    api.function("Aero.Engine", "ScreenToWorld2DY", [](double normX, double normY) -> double {
        return EngineWorld::ScriptHookScreenToWorld2DY(normX, normY);
    });
    api.function("Aero.Engine", "GetCameraOrthoHeight", [](std::int64_t camId) -> double {
        return EngineWorld::ScriptHookGetCameraOrthoHeight(camId);
    });
    api.function("Aero.Engine", "SetCameraOrthoHeight", [](std::int64_t camId, double halfHeight) -> bool {
        return EngineWorld::ScriptHookSetCameraOrthoHeight(camId, halfHeight);
    });
    api.function("Aero.Engine", "SetSpriteTexture2D", [](std::int64_t entityId, std::string texturePath) -> bool {
        return EngineWorld::ScriptHookSetSpriteTexture2D(entityId, texturePath);
    });
    api.function("Aero.Engine", "SetSpriteUvRect2D", [](std::int64_t entityId, double u0, double v0, double u1, double v1) -> bool {
        return EngineWorld::ScriptHookSetSpriteUvRect2D(entityId, u0, v0, u1, v1);
    });
    api.function("Aero.Engine", "SetSpriteSize2D", [](std::int64_t entityId, double width, double height) -> bool {
        return EngineWorld::ScriptHookSetSpriteSize2D(entityId, width, height);
    });
    api.function("Aero.Engine", "SetSpriteSortingOrder2D", [](std::int64_t entityId, std::int32_t sortingOrder) -> bool {
        return EngineWorld::ScriptHookSetSpriteSortingOrder2D(entityId, sortingOrder);
    });
    api.function("Aero.Engine", "SetSpriteYSort2D", [](std::int64_t entityId, bool enabled) -> bool {
        return EngineWorld::ScriptHookSetSpriteYSort2D(entityId, enabled);
    });
    api.function("Aero.Engine", "SetSpriteSecondaryTextures2D", [](std::int64_t entityId, std::string normalMapPath, std::string emissiveMapPath) -> bool {
        return EngineWorld::ScriptHookSetSpriteSecondaryTextures2D(entityId, normalMapPath, emissiveMapPath);
    });
    api.function("Aero.Engine", "SetSpriteMaskTint2D", [](std::int64_t entityId, double r, double g, double b, double weight) -> bool {
        return EngineWorld::ScriptHookSetSpriteMaskTint2D(entityId, r, g, b, weight);
    });
    api.function("Aero.Engine", "SetSpriteTeamColor2D", [](std::int64_t entityId, double r, double g, double b) -> bool {
        return EngineWorld::ScriptHookSetSpriteTeamColor2D(entityId, r, g, b);
    });
    api.function("Aero.Engine", "SetEntitiesPosition2DBatch", [](std::vector<std::int64_t> entityIds, std::vector<double> xs, std::vector<double> ys, std::int32_t count) -> std::int32_t {
        return EngineWorld::ScriptHookSetEntitiesPosition2DBatch(entityIds, xs, ys, count);
    });
    api.function("Aero.Engine", "SetSpritesUvFlip2DBatch", [](std::vector<std::int64_t> entityIds, std::vector<double> u0s, std::vector<double> v0s, std::vector<double> u1s, std::vector<double> v1s, std::vector<bool> flipXs, std::int32_t count) -> std::int32_t {
        return EngineWorld::ScriptHookSetSpritesUvFlip2DBatch(entityIds, u0s, v0s, u1s, v1s, flipXs, count);
    });
    api.function("Aero.Engine", "SetScriptInstructionBudget", [](std::int64_t budget) -> bool {
        return EngineWorld::ScriptHookSetScriptInstructionBudget(budget);
    });
    api.function("Aero.Engine", "DrawOverlayRect2D", [](double x, double y, double w, double h, double r, double g, double b, double a, bool filled, std::int32_t sortOrder) {
        EngineWorld::ScriptHookDrawOverlayRect2D(x, y, w, h, r, g, b, a, filled, sortOrder);
    });
    api.function("Aero.Engine", "DrawOverlayLine2D", [](double x1, double y1, double x2, double y2, double thickness, double r, double g, double b, double a, std::int32_t sortOrder) {
        EngineWorld::ScriptHookDrawOverlayLine2D(x1, y1, x2, y2, thickness, r, g, b, a, sortOrder);
    });
    api.function("Aero.Engine", "DrawOverlayCircle2D", [](double cx, double cy, double rx, double ry, double thickness, double r, double g, double b, double a, std::int32_t sortOrder) {
        EngineWorld::ScriptHookDrawOverlayCircle2D(cx, cy, rx, ry, thickness, r, g, b, a, sortOrder);
    });

    // --- 2D Tilemap, Derived/Override Layers, Grid A* & FlowField ---
    api.function("Aero.Engine", "TilemapWorldToCellX", [](std::int64_t id, double wx, double wy) -> std::int32_t {
        return EngineWorld::ScriptHookTilemapWorldToCellX(id, wx, wy);
    });
    api.function("Aero.Engine", "TilemapWorldToCellY", [](std::int64_t id, double wx, double wy) -> std::int32_t {
        return EngineWorld::ScriptHookTilemapWorldToCellY(id, wx, wy);
    });
    api.function("Aero.Engine", "TilemapCellToWorldX", [](std::int64_t id, std::int32_t tx, std::int32_t ty) -> double {
        return EngineWorld::ScriptHookTilemapCellToWorldX(id, tx, ty);
    });
    api.function("Aero.Engine", "TilemapCellToWorldY", [](std::int64_t id, std::int32_t tx, std::int32_t ty) -> double {
        return EngineWorld::ScriptHookTilemapCellToWorldY(id, tx, ty);
    });
    api.function("Aero.Engine", "TilemapGetTile", [](std::int64_t layerId, std::int32_t tx, std::int32_t ty) -> std::int32_t {
        return EngineWorld::ScriptHookTilemapGetTile(layerId, tx, ty);
    });
    api.function("Aero.Engine", "TilemapSetTile", [](std::int64_t layerId, std::int32_t tx, std::int32_t ty, std::int32_t tileId) -> bool {
        return EngineWorld::ScriptHookTilemapSetTile(layerId, tx, ty, tileId);
    });
    api.function("Aero.Engine", "TilemapGetTileElevation", [](std::int64_t layerId, std::int32_t tx, std::int32_t ty) -> std::int32_t {
        return EngineWorld::ScriptHookTilemapGetTileElevation(layerId, tx, ty);
    });
    api.function("Aero.Engine", "TilemapSetTileElevation", [](std::int64_t layerId, std::int32_t tx, std::int32_t ty, std::int32_t elev) -> bool {
        return EngineWorld::ScriptHookTilemapSetTileElevation(layerId, tx, ty, elev);
    });
    api.function("Aero.Engine", "TilemapIsWalkable", [](std::int64_t id, std::int32_t tx, std::int32_t ty) -> bool {
        return EngineWorld::ScriptHookTilemapIsWalkable(id, tx, ty);
    });
    api.function("Aero.Engine", "TilemapIsWorldPosWalkable", [](std::int64_t id, double wx, double wy) -> bool {
        return EngineWorld::ScriptHookTilemapIsWorldPosWalkable(id, wx, wy);
    });
    api.function("Aero.Engine", "TilemapIsBuildable", [](std::int64_t id, std::int32_t tx, std::int32_t ty) -> bool {
        return EngineWorld::ScriptHookTilemapIsBuildable(id, tx, ty);
    });
    api.function("Aero.Engine", "TilemapBlocksVision", [](std::int64_t id, std::int32_t tx, std::int32_t ty) -> bool {
        return EngineWorld::ScriptHookTilemapBlocksVision(id, tx, ty);
    });
    api.function("Aero.Engine", "TilemapGetMoveCost", [](std::int64_t id, std::int32_t tx, std::int32_t ty) -> double {
        return EngineWorld::ScriptHookTilemapGetMoveCost(id, tx, ty);
    });
    api.function("Aero.Engine", "TilemapCanPlaceFootprint", [](std::int64_t id, std::int32_t tx, std::int32_t ty, std::int32_t w, std::int32_t h) -> bool {
        return EngineWorld::ScriptHookTilemapCanPlaceFootprint(id, tx, ty, w, h);
    });
    api.function("Aero.Engine", "FindPathGrid2D", [](std::int64_t id, std::int32_t sx, std::int32_t sy, std::int32_t gx, std::int32_t gy) -> std::int32_t {
        return EngineWorld::ScriptHookFindPathGrid2D(id, sx, sy, gx, gy);
    });
    api.function("Aero.Engine", "GetPathPointCount2D", []() -> std::int32_t {
        return EngineWorld::ScriptHookGetPathPointCount2D();
    });
    api.function("Aero.Engine", "GetPathPointX2D", [](std::int32_t idx) -> double {
        return EngineWorld::ScriptHookGetPathPointX2D(idx);
    });
    api.function("Aero.Engine", "GetPathPointY2D", [](std::int32_t idx) -> double {
        return EngineWorld::ScriptHookGetPathPointY2D(idx);
    });
    api.function("Aero.Engine", "BuildFlowField2D", [](std::int64_t id, std::int32_t gx, std::int32_t gy) -> bool {
        return EngineWorld::ScriptHookBuildFlowField2D(id, gx, gy);
    });
    api.function("Aero.Engine", "SampleFlowFieldX2D", [](double wx, double wy) -> double {
        return EngineWorld::ScriptHookSampleFlowFieldX2D(wx, wy);
    });
    api.function("Aero.Engine", "SampleFlowFieldY2D", [](double wx, double wy) -> double {
        return EngineWorld::ScriptHookSampleFlowFieldY2D(wx, wy);
    });
    api.function("Aero.Engine", "TilemapPaintDynamicMask", [](std::int64_t layerId, std::int32_t cx, std::int32_t cy, std::int32_t r, std::int32_t val) -> bool {
        return EngineWorld::ScriptHookTilemapPaintDynamicMask(layerId, cx, cy, r, val);
    });
}

// Pure RealScript SDK source module providing ergonomic OOP `Behavior` base class.
// Compiles identically under Interpreter, StencilJIT, and `/GR-` C++17 AOT!
[[nodiscard]] inline std::vector<realscript::compiler::SourceFile> BuildEngineSdkSources() {
    realscript::compiler::SourceFile sf;
    sf.path = "__aero_behavior_sdk.rs";
    sf.content =
        "module Aero.Behavior;\n"
        "import Aero.Engine;\n\n"
        "bool __aeSetVel2D(long id, double vx, double vy) { return SetVelocity2D(id, vx, vy); }\n"
        "bool __aeAddImp2D(long id, double ix, double iy) { return AddImpulse2D(id, ix, iy); }\n"
        "bool __aeSlide2D(long id, double vx, double vy, double dt) { return MoveAndSlide2D(id, vx, vy, dt); }\n"
        "bool __aeSetVel3D(long id, double vx, double vy, double vz) { return SetVelocity3D(id, vx, vy, vz); }\n"
        "bool __aeAddImp3D(long id, double ix, double iy, double iz) { return AddImpulse3D(id, ix, iy, iz); }\n"
        "bool __aeSlide3D(long id, double vx, double vy, double vz, double dt) { return MoveAndSlide3D(id, vx, vy, vz, dt); }\n"
        "bool __aePlayAnim3D(long id, string clipName, bool loop) { return PlayAnim3D(id, clipName, loop); }\n"
        "bool __aeCrossFadeAnim3D(long id, string clipName, double fadeSec, bool loop) { return CrossFadeAnim3D(id, clipName, fadeSec, loop); }\n"
        "bool __aeLookAt3D(long id, double tx, double ty, double tz) { return LookAt3D(id, tx, ty, tz); }\n"
        "bool __aeSetParticleEmitting3D(long id, bool emitting) { return SetParticleEmitting3D(id, emitting); }\n\n"
        "public class Behavior {\n"
        "    private long __entityId;\n\n"
        "    public void OnCreate(long ownerEntityId) {\n"
        "        this.__entityId = ResolveExternalEntityId(ownerEntityId);\n"
        "        this.OnAwake();\n"
        "    }\n\n"
        "    public void OnCreate() {\n"
        "        this.__entityId = GetCurrentEntityId();\n"
        "        this.OnAwake();\n"
        "    }\n\n"
        "    public virtual void OnAwake() {}\n\n"
        "    public long GetEntityId() {\n"
        "        if (this.__entityId == 0) {\n"
        "            this.__entityId = GetCurrentEntityId();\n"
        "        }\n"
        "        return this.__entityId;\n"
        "    }\n\n"
        "    public bool Translate(double dx, double dy, double dz) {\n"
        "        return TranslateEntity(this.GetEntityId(), dx, dy, dz);\n"
        "    }\n\n"
        "    public bool Translate2D(double dx, double dy) {\n"
        "        return TranslateEntity(this.GetEntityId(), dx, dy, 0.0);\n"
        "    }\n\n"
        "    public bool SetPosition(double x, double y, double z) {\n"
        "        return SetEntityPosition(this.GetEntityId(), x, y, z);\n"
        "    }\n\n"
        "    public double PosX() { return GetEntityPositionX(this.GetEntityId()); }\n"
        "    public double PosY() { return GetEntityPositionY(this.GetEntityId()); }\n"
        "    public double PosZ() { return GetEntityPositionZ(this.GetEntityId()); }\n"
        "    public double RotationX() { return GetEntityRotationX(this.GetEntityId()); }\n"
        "    public double RotationY() { return GetEntityRotationY(this.GetEntityId()); }\n"
        "    public double RotationZ() { return GetEntityRotationZ(this.GetEntityId()); }\n"
        "    public bool SetRotationZ(double degZ) { return SetEntityRotationZ(this.GetEntityId(), degZ); }\n"
        "    public bool LookAt3D(double tx, double ty, double tz) { return __aeLookAt3D(this.GetEntityId(), tx, ty, tz); }\n"
        "    public bool SetParticleEmitting3D(bool emitting) { return __aeSetParticleEmitting3D(this.GetEntityId(), emitting); }\n"
        "    public double Velocity2DX() { return GetVelocity2DX(this.GetEntityId()); }\n"
        "    public double Velocity2DY() { return GetVelocity2DY(this.GetEntityId()); }\n"
        "    public double FloorNormalX2D() { return GetFloorNormalX2D(this.GetEntityId()); }\n"
        "    public double FloorNormalY2D() { return GetFloorNormalY2D(this.GetEntityId()); }\n"
        "    public bool SetFlip2D(bool flipX, bool flipY) { return SetSpriteFlip2D(this.GetEntityId(), flipX, flipY); }\n"
        "    public bool SetSpriteSlice(string sliceName) { return SetSpriteSlice2D(this.GetEntityId(), sliceName); }\n"
        "    public bool SetSpriteColor(double r, double g, double b, double a) { return SetSpriteColor2D(this.GetEntityId(), r, g, b, a); }\n\n"
        "    public bool SetVelocity2D(double vx, double vy) {\n"
        "        return __aeSetVel2D(this.GetEntityId(), vx, vy);\n"
        "    }\n\n"
        "    public bool AddImpulse2D(double ix, double iy) {\n"
        "        return __aeAddImp2D(this.GetEntityId(), ix, iy);\n"
        "    }\n\n"
        "    public bool MoveAndSlide2D(double vx, double vy, double dt) {\n"
        "        return __aeSlide2D(this.GetEntityId(), vx, vy, dt);\n"
        "    }\n\n"
        "    public bool IsOnFloor2D() { return IsOnFloor2D(this.GetEntityId()); }\n"
        "    public bool IsOnWall2D() { return IsOnWall2D(this.GetEntityId()); }\n"
        "    public bool IsOnCeiling2D() { return IsOnCeiling2D(this.GetEntityId()); }\n"
        "    public bool SetMotionFloat(string name, double val) { return MotionSetFloat(this.GetEntityId(), name, val); }\n"
        "    public bool SetMotionInt(string name, int val) { return MotionSetInt(this.GetEntityId(), name, val); }\n"
        "    public bool SetMotionBool(string name, bool val) { return MotionSetBool(this.GetEntityId(), name, val); }\n"
        "    public bool FireMotionTrigger(string name) { return MotionFireTrigger(this.GetEntityId(), name); }\n"
        "    public bool AnimSetFloat(string name, double val) { return AnimSetFloat(this.GetEntityId(), name, val); }\n"
        "    public bool AnimSetInt(string name, int val) { return AnimSetInt(this.GetEntityId(), name, val); }\n"
        "    public bool AnimSetBool(string name, bool val) { return AnimSetBool(this.GetEntityId(), name, val); }\n"
        "    public bool AnimFireTrigger(string name) { return AnimFireTrigger(this.GetEntityId(), name); }\n"
        "    public bool AnimPlayState(string stateOrClip) { return AnimPlayState(this.GetEntityId(), stateOrClip); }\n"
        "    public string AnimGetState() { return AnimGetCurrentState(this.GetEntityId()); }\n"
        "    public bool AnimSetDirection(int dir32) { return AnimSetDirectionIndex(this.GetEntityId(), dir32); }\n"
        "    public bool AnimSetDirectionAngle(double deg) { return AnimSetDirectionAngleDeg(this.GetEntityId(), deg); }\n"
        "    public bool AnimSetDirectionVector(double dx, double dy) { return AnimSetDirectionVector(this.GetEntityId(), dx, dy); }\n"
        "    public bool AnimSetSpeed(double speed) { return AnimSetSpeed(this.GetEntityId(), speed); }\n"
        "    public bool AnimForceFrame(string clipName, int frameIdx) { return AnimForceFrame(this.GetEntityId(), clipName, frameIdx); }\n"
        "    public bool AnimSetSkin(string skinName) { return AnimSetSkin(this.GetEntityId(), skinName); }\n"
        "    public bool AnimSetSlotTexture(string slotName, string texPath) { return AnimSetSlotTexture(this.GetEntityId(), slotName, texPath); }\n"
        "    public bool AnimSetTrackVisible(string trackName, bool visible) { return AnimSetTrackVisible(this.GetEntityId(), trackName, visible); }\n"
        "    public bool AnimEquip(string mountName, string assetPath, string sliceName) { return AnimEquip(this.GetEntityId(), mountName, assetPath, sliceName); }\n"
        "    public bool AnimClearEquip(string mountName) { return AnimClearEquip(this.GetEntityId(), mountName); }\n"
        "    public bool AnimSetHitstop(int ticks) { return AnimSetHitstop(this.GetEntityId(), ticks); }\n"
        "    public bool AnimIsInWindow(string kindOrName, string tag) { return AnimIsInWindow(this.GetEntityId(), kindOrName, tag); }\n"
        "    public double GetSocketX(string socketName) { return GetSocketWorldX(this.GetEntityId(), socketName); }\n"
        "    public double GetSocketY(string socketName) { return GetSocketWorldY(this.GetEntityId(), socketName); }\n"
        "    public double GetSocketRotDeg(string socketName) { return GetSocketWorldRotDeg(this.GetEntityId(), socketName); }\n"
        "    public bool MountToSocket(long parentId, string socketName) { return AttachToSocket(this.GetEntityId(), parentId, socketName); }\n"
        "    public bool UnmountFromSocket() { return UnmountFromSocket(this.GetEntityId()); }\n"
        "    public bool SetTeamTint(double r, double g, double b, double a) { return SetSpriteMaskTint(this.GetEntityId(), r, g, b, a); }\n"
        "    public bool EmitParticles2D(int count) { return ParticleEmitBurst(this.GetEntityId(), count); }\n"
        "    public bool SetParticlesEmitting2D(bool emitting) { return SetParticleEmitting2D(this.GetEntityId(), emitting); }\n\n"
        "    public bool SetVelocity3D(double vx, double vy, double vz) {\n"
        "        return __aeSetVel3D(this.GetEntityId(), vx, vy, vz);\n"
        "    }\n\n"
        "    public bool AddImpulse3D(double ix, double iy, double iz) {\n"
        "        return __aeAddImp3D(this.GetEntityId(), ix, iy, iz);\n"
        "    }\n\n"
        "    public bool MoveAndSlide3D(double vx, double vy, double vz, double dt) {\n"
        "        return __aeSlide3D(this.GetEntityId(), vx, vy, vz, dt);\n"
        "    }\n\n"
        "    public bool IsOnFloor3D() { return IsOnFloor3D(this.GetEntityId()); }\n"
        "    public bool IsOnWall3D() { return IsOnWall3D(this.GetEntityId()); }\n"
        "    public bool SetNavTarget3D(double tx, double ty, double tz) { return SetNavAgentTarget3D(this.GetEntityId(), tx, ty, tz); }\n"
        "    public bool PlayAnim3D(string clipName, bool loop) { return __aePlayAnim3D(this.GetEntityId(), clipName, loop); }\n"
        "    public bool CrossFadeAnim3D(string clipName, double fadeSec, bool loop) { return __aeCrossFadeAnim3D(this.GetEntityId(), clipName, fadeSec, loop); }\n\n"
        "    public long Instantiate(string prefabPath, double x, double y, double z) {\n"
        "        return InstantiatePrefab(prefabPath, x, y, z);\n"
        "    }\n\n"
        "    public long InstantiateActor2D(string anim2dPath, double x, double y, double z) {\n"
        "        return InstantiateAnim2D(anim2dPath, x, y, z);\n"
        "    }\n\n"
        "    public long SpawnAtSocket(string socketName, string assetPath) {\n"
        "        return SpawnAtSocket(this.GetEntityId(), socketName, assetPath);\n"
        "    }\n\n"
        "    public bool AddSprite2D(string texPath, string sliceName, double w, double h, int sortOrder, bool ySort) {\n"
        "        return AddSpriteRenderer2D(this.GetEntityId(), texPath, sliceName, w, h, sortOrder, ySort);\n"
        "    }\n\n"
        "    public bool AddMotion(string amobPath, string smName, bool autoPlay, double ppu) {\n"
        "        return AddMotionScene(this.GetEntityId(), amobPath, smName, autoPlay, ppu);\n"
        "    }\n\n"
        "    public bool AddScript(string typeName) {\n"
        "        return AttachScript(this.GetEntityId(), typeName);\n"
        "    }\n\n"
        "    public long StartTimer(string callbackMethod, double delaySec, bool repeat) {\n"
        "        return ScheduleTimer(this.GetEntityId(), callbackMethod, delaySec, repeat);\n"
        "    }\n\n"
        "    public bool StopTimer(long timerId) {\n"
        "        return CancelTimer(timerId);\n"
        "    }\n\n"
        "    public bool InGroup(string groupName) {\n"
        "        return IsInGroup(this.GetEntityId(), groupName);\n"
        "    }\n\n"
        "    public bool Emit(string signalName) {\n"
        "        return EmitSignal(this.GetEntityId(), signalName);\n"
        "    }\n\n"
        "    public long GetNode(string nodePath) { return GetNode(this.GetEntityId(), nodePath); }\n"
        "    public long FindChild(string childName) { return FindChild(this.GetEntityId(), childName); }\n"
        "    public int GetChildCount() { return GetChildCount(this.GetEntityId()); }\n"
        "    public long GetChild(int index) { return GetChild(this.GetEntityId(), index); }\n"
        "    public bool SetSkin(string skinName) { return AnimSetSkin(this.GetEntityId(), skinName); }\n"
        "    public bool SetSlotTexture(string slotName, string texPath) { return AnimSetSlotTexture(this.GetEntityId(), slotName, texPath); }\n"
        "    public bool SetTrackVisible(string trackName, bool visible) { return AnimSetTrackVisible(this.GetEntityId(), trackName, visible); }\n"
        "    public bool Equip(string mountName, string assetPath) { return AnimEquip(this.GetEntityId(), mountName, assetPath, \"\"); }\n"
        "    public bool ClearEquip(string mountName) { return AnimClearEquip(this.GetEntityId(), mountName); }\n"
        "    public bool SetHitstop(int ticks) { return AnimSetHitstop(this.GetEntityId(), ticks); }\n"
        "    public bool IsInWindow(string windowName) { return AnimIsInWindow(this.GetEntityId(), windowName, \"\"); }\n"
        "    public bool SetCollisionDisabled(bool disabled) { return SetCollisionDisabled2D(this.GetEntityId(), disabled); }\n\n"
        "    public bool DestroySelf() {\n"
        "        return DestroyEntity(this.GetEntityId());\n"
        "    }\n"
        "}\n";
    return {std::move(sf)};
}

} // namespace aero_engine
