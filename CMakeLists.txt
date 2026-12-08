cmake_minimum_required(VERSION 3.20)

project(AeroEngine VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(AEROENGINE_BUILD_HOST "Build aero_runtime_host IPC/DXGI shared-texture executable" ON)
option(AEROENGINE_BUILD_PLAYER "Build aero_player_main and aero_player prebuilt game runner" ON)
option(AEROENGINE_BUILD_TESTS "Build AeroEngine zero-RTTI and IPC host test suites" ON)

set(REALSCRIPT_BUILD_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../RealScript/build"
    CACHE PATH "Path to prebuilt RealScript build directory")
set(REALSCRIPT_GAMEPACK_BUILD_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../RealScript-GamePack/build"
    CACHE PATH "Path to prebuilt RealScript-GamePack build directory")
set(AEROGUI2_BUILD_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../AeroGUI2/build"
    CACHE PATH "Path to prebuilt AeroGUI2 build directory")

find_package(RealScript CONFIG REQUIRED HINTS "${REALSCRIPT_BUILD_DIR}")
find_package(RealScriptGamePack CONFIG REQUIRED HINTS "${REALSCRIPT_GAMEPACK_BUILD_DIR}")
find_package(AeroGUI2 CONFIG REQUIRED HINTS "${AEROGUI2_BUILD_DIR}")

function(aeroengine_apply_common_warnings target)
    if(MSVC)
        target_compile_options(${target} PRIVATE /utf-8 /W4 /wd4100 /wd4324 /wd4458 /permissive-)
        target_compile_definitions(${target} PRIVATE _CRT_SECURE_NO_WARNINGS NOMINMAX WIN32_LEAN_AND_MEAN)
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wno-unused-parameter)
    endif()
endfunction()

function(aeroengine_apply_no_rtti target)
    if(MSVC)
        target_compile_options(${target} PRIVATE /GR-)
    else()
        target_compile_options(${target} PRIVATE -fno-rtti)
    endif()
endfunction()

function(aeroengine_apply_rtti target)
    if(MSVC)
        target_compile_options(${target} PRIVATE /GR)
    else()
        target_compile_options(${target} PRIVATE -frtti)
    endif()
endfunction()

if(MSVC)
    add_link_options(/STACK:8388608)
endif()

# ============================================================================
# Embedded Zero-RTTI Industrial Backends (Box2D v3.1, Jolt Physics, Vorbis/QOA)
# ============================================================================
file(GLOB AERO_BOX2D_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/third_party/box2d/src/*.c")
add_library(aero_tp_box2d OBJECT ${AERO_BOX2D_SOURCES})
set_target_properties(aero_tp_box2d PROPERTIES C_STANDARD 17 C_STANDARD_REQUIRED ON)
target_include_directories(aero_tp_box2d PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/third_party/box2d/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/third_party/box2d/src"
)
if(MSVC)
    target_compile_options(aero_tp_box2d PRIVATE /W0 /utf-8)
    target_compile_definitions(aero_tp_box2d PRIVATE _CRT_SECURE_NO_WARNINGS)
else()
    target_compile_options(aero_tp_box2d PRIVATE -w)
endif()

add_library(aero_tp_jolt OBJECT
    third_party/jolt_physics/Jolt/RegisterTypes.cpp
    third_party/jolt_physics/Jolt/AABBTree/AABBTreeBuilder.cpp
    third_party/jolt_physics/Jolt/Core/Color.cpp
    third_party/jolt_physics/Jolt/Core/Factory.cpp
    third_party/jolt_physics/Jolt/Core/IssueReporting.cpp
    third_party/jolt_physics/Jolt/Core/JobSystemSingleThreaded.cpp
    third_party/jolt_physics/Jolt/Core/JobSystemThreadPool.cpp
    third_party/jolt_physics/Jolt/Core/JobSystemWithBarrier.cpp
    third_party/jolt_physics/Jolt/Core/LinearCurve.cpp
    third_party/jolt_physics/Jolt/Core/Memory.cpp
    third_party/jolt_physics/Jolt/Core/Profiler.cpp
    third_party/jolt_physics/Jolt/Core/RTTI.cpp
    third_party/jolt_physics/Jolt/Core/Semaphore.cpp
    third_party/jolt_physics/Jolt/Core/StringTools.cpp
    third_party/jolt_physics/Jolt/Core/TickCounter.cpp
    third_party/jolt_physics/Jolt/Geometry/ConvexHullBuilder.cpp
    third_party/jolt_physics/Jolt/Geometry/ConvexHullBuilder2D.cpp
    third_party/jolt_physics/Jolt/Geometry/Indexify.cpp
    third_party/jolt_physics/Jolt/Geometry/OrientedBox.cpp
    third_party/jolt_physics/Jolt/Math/Vec3.cpp
    third_party/jolt_physics/Jolt/ObjectStream/SerializableObject.cpp
    third_party/jolt_physics/Jolt/Physics/DeterminismLog.cpp
    third_party/jolt_physics/Jolt/Physics/IslandBuilder.cpp
    third_party/jolt_physics/Jolt/Physics/LargeIslandSplitter.cpp
    third_party/jolt_physics/Jolt/Physics/PhysicsScene.cpp
    third_party/jolt_physics/Jolt/Physics/PhysicsSystem.cpp
    third_party/jolt_physics/Jolt/Physics/PhysicsUpdateContext.cpp
    third_party/jolt_physics/Jolt/Physics/StateRecorderImpl.cpp
    third_party/jolt_physics/Jolt/Physics/Body/Body.cpp
    third_party/jolt_physics/Jolt/Physics/Body/BodyCreationSettings.cpp
    third_party/jolt_physics/Jolt/Physics/Body/BodyInterface.cpp
    third_party/jolt_physics/Jolt/Physics/Body/BodyManager.cpp
    third_party/jolt_physics/Jolt/Physics/Body/MassProperties.cpp
    third_party/jolt_physics/Jolt/Physics/Body/MotionProperties.cpp
    third_party/jolt_physics/Jolt/Physics/Character/Character.cpp
    third_party/jolt_physics/Jolt/Physics/Character/CharacterBase.cpp
    third_party/jolt_physics/Jolt/Physics/Character/CharacterVirtual.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/CastConvexVsTriangles.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/CastSphereVsTriangles.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/CollideConvexVsTriangles.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/CollideSphereVsTriangles.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/CollisionDispatch.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/CollisionGroup.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/EstimateCollisionResponse.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/GroupFilter.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/GroupFilterTable.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/ManifoldBetweenTwoFaces.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/NarrowPhaseQuery.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/NarrowPhaseStats.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/PhysicsMaterial.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/PhysicsMaterialSimple.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/TransformedShape.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/BroadPhase/BroadPhase.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/BroadPhase/BroadPhaseBruteForce.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/BroadPhase/BroadPhaseQuadTree.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/BroadPhase/QuadTree.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/Shape/BoxShape.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/Shape/CapsuleShape.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/Shape/CompoundShape.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/Shape/ConvexHullShape.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/Shape/ConvexShape.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/Shape/CylinderShape.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/Shape/DecoratedShape.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/Shape/EmptyShape.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/Shape/HeightFieldShape.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/Shape/MeshShape.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/Shape/MutableCompoundShape.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/Shape/PlaneShape.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/Shape/RotatedTranslatedShape.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/Shape/ScaledShape.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/Shape/Shape.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/Shape/SphereShape.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/Shape/StaticCompoundShape.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/Shape/TaperedCapsuleShape.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/Shape/TaperedCylinderShape.cpp
    third_party/jolt_physics/Jolt/Physics/Collision/Shape/TriangleShape.cpp
    third_party/jolt_physics/Jolt/Physics/Constraints/ConeConstraint.cpp
    third_party/jolt_physics/Jolt/Physics/Constraints/Constraint.cpp
    third_party/jolt_physics/Jolt/Physics/Constraints/ConstraintManager.cpp
    third_party/jolt_physics/Jolt/Physics/Constraints/ContactConstraintManager.cpp
    third_party/jolt_physics/Jolt/Physics/Constraints/DistanceConstraint.cpp
    third_party/jolt_physics/Jolt/Physics/Constraints/FixedConstraint.cpp
    third_party/jolt_physics/Jolt/Physics/Constraints/GearConstraint.cpp
    third_party/jolt_physics/Jolt/Physics/Constraints/HingeConstraint.cpp
    third_party/jolt_physics/Jolt/Physics/Constraints/MotorSettings.cpp
    third_party/jolt_physics/Jolt/Physics/Constraints/PathConstraint.cpp
    third_party/jolt_physics/Jolt/Physics/Constraints/PathConstraintPath.cpp
    third_party/jolt_physics/Jolt/Physics/Constraints/PathConstraintPathHermite.cpp
    third_party/jolt_physics/Jolt/Physics/Constraints/PointConstraint.cpp
    third_party/jolt_physics/Jolt/Physics/Constraints/PulleyConstraint.cpp
    third_party/jolt_physics/Jolt/Physics/Constraints/RackAndPinionConstraint.cpp
    third_party/jolt_physics/Jolt/Physics/Constraints/SixDOFConstraint.cpp
    third_party/jolt_physics/Jolt/Physics/Constraints/SliderConstraint.cpp
    third_party/jolt_physics/Jolt/Physics/Constraints/SpringSettings.cpp
    third_party/jolt_physics/Jolt/Physics/Constraints/SwingTwistConstraint.cpp
    third_party/jolt_physics/Jolt/Physics/Constraints/TwoBodyConstraint.cpp
    third_party/jolt_physics/Jolt/Physics/Ragdoll/Ragdoll.cpp
    third_party/jolt_physics/Jolt/Physics/SoftBody/SoftBodyCreationSettings.cpp
    third_party/jolt_physics/Jolt/Physics/SoftBody/SoftBodyMotionProperties.cpp
    third_party/jolt_physics/Jolt/Physics/SoftBody/SoftBodyShape.cpp
    third_party/jolt_physics/Jolt/Physics/SoftBody/SoftBodySharedSettings.cpp
    third_party/jolt_physics/Jolt/Physics/Vehicle/MotorcycleController.cpp
    third_party/jolt_physics/Jolt/Physics/Vehicle/TrackedVehicleController.cpp
    third_party/jolt_physics/Jolt/Physics/Vehicle/VehicleAntiRollBar.cpp
    third_party/jolt_physics/Jolt/Physics/Vehicle/VehicleCollisionTester.cpp
    third_party/jolt_physics/Jolt/Physics/Vehicle/VehicleConstraint.cpp
    third_party/jolt_physics/Jolt/Physics/Vehicle/VehicleController.cpp
    third_party/jolt_physics/Jolt/Physics/Vehicle/VehicleDifferential.cpp
    third_party/jolt_physics/Jolt/Physics/Vehicle/VehicleEngine.cpp
    third_party/jolt_physics/Jolt/Physics/Vehicle/VehicleTrack.cpp
    third_party/jolt_physics/Jolt/Physics/Vehicle/VehicleTransmission.cpp
    third_party/jolt_physics/Jolt/Physics/Vehicle/Wheel.cpp
    third_party/jolt_physics/Jolt/Physics/Vehicle/WheeledVehicleController.cpp
    third_party/jolt_physics/Jolt/Skeleton/SkeletalAnimation.cpp
    third_party/jolt_physics/Jolt/Skeleton/Skeleton.cpp
    third_party/jolt_physics/Jolt/Skeleton/SkeletonMapper.cpp
    third_party/jolt_physics/Jolt/Skeleton/SkeletonPose.cpp
    third_party/jolt_physics/Jolt/TriangleSplitter/TriangleSplitter.cpp
    third_party/jolt_physics/Jolt/TriangleSplitter/TriangleSplitterBinning.cpp
    third_party/jolt_physics/Jolt/TriangleSplitter/TriangleSplitterMean.cpp
)
target_include_directories(aero_tp_jolt PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/third_party/jolt_physics")
aeroengine_apply_no_rtti(aero_tp_jolt)
if(MSVC)
    target_compile_options(aero_tp_jolt PRIVATE /W0 /utf-8)
    target_compile_definitions(aero_tp_jolt PRIVATE _CRT_SECURE_NO_WARNINGS NOMINMAX WIN32_LEAN_AND_MEAN)
else()
    target_compile_options(aero_tp_jolt PRIVATE -w)
endif()

add_library(aero_tp_audio_codecs OBJECT
    third_party/libogg/bitwise.c
    third_party/libogg/framing.c
    third_party/libvorbis/analysis.c
    third_party/libvorbis/bitrate.c
    third_party/libvorbis/block.c
    third_party/libvorbis/codebook.c
    third_party/libvorbis/envelope.c
    third_party/libvorbis/floor0.c
    third_party/libvorbis/floor1.c
    third_party/libvorbis/info.c
    third_party/libvorbis/lookup.c
    third_party/libvorbis/lpc.c
    third_party/libvorbis/lsp.c
    third_party/libvorbis/mapping0.c
    third_party/libvorbis/mdct.c
    third_party/libvorbis/psy.c
    third_party/libvorbis/registry.c
    third_party/libvorbis/res0.c
    third_party/libvorbis/sharedbook.c
    third_party/libvorbis/smallft.c
    third_party/libvorbis/synthesis.c
    third_party/libvorbis/vorbisenc.c
    third_party/libvorbis/vorbisfile.c
    third_party/libvorbis/window.c
    third_party/qoa/qoa.c
)
target_include_directories(aero_tp_audio_codecs PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/third_party/libogg"
    "${CMAKE_CURRENT_SOURCE_DIR}/third_party/libvorbis"
    "${CMAKE_CURRENT_SOURCE_DIR}/third_party/qoa"
)
if(MSVC)
    target_compile_options(aero_tp_audio_codecs PRIVATE /W0 /utf-8)
    target_compile_definitions(aero_tp_audio_codecs PRIVATE _CRT_SECURE_NO_WARNINGS)
else()
    target_compile_options(aero_tp_audio_codecs PRIVATE -w)
endif()

# ============================================================================
# Target 0: aero_anim2d (Zero-RTTI, Engine-Free Native 2D Animation Core)
# ============================================================================
add_library(aero_anim2d STATIC
    src/anim2d/Anim2DAsset.cpp
    src/anim2d/Anim2DRuntime.cpp
)
add_library(AeroEngine::Anim2D ALIAS aero_anim2d)
target_include_directories(aero_anim2d
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)
aeroengine_apply_common_warnings(aero_anim2d)
aeroengine_apply_no_rtti(aero_anim2d)

# ============================================================================
# Target 1: aero_engine (Zero-RTTI Shippable 2D/3D Engine Kernel)
# ============================================================================
add_library(aero_engine STATIC
    src/engine/rhi/LightRhi.cpp
    src/engine/rhi/LightRhiD3D11.cpp
    src/engine/assets/GltfLoader.cpp
    src/engine/assets/TextureLoader.cpp
    src/engine/assets/TileSetAsset.cpp
    src/engine/assets/MaterialAsset.cpp
    src/engine/ecs/ComponentRegistry.cpp
    src/engine/ecs/SparseSetWorld.cpp
    src/engine/world/SceneDocument.cpp
    src/engine/render/SpriteBatch2D.cpp
    src/engine/render/WorldRenderer.cpp
    src/engine/physics/DeterministicPhysics.cpp
    src/engine/physics/Box2DBackend2D.cpp
    src/engine/physics/JoltBackend3D.cpp
    src/engine/navigation/NavMesh3D.cpp
    src/engine/audio/AudioEngine.cpp
    src/engine/audio/WasapiAudioBackend.cpp
    src/engine/runtime/EngineWorld.cpp
    src/engine/anim/Sequencer.cpp
    $<TARGET_OBJECTS:aero_tp_box2d>
    $<TARGET_OBJECTS:aero_tp_jolt>
    $<TARGET_OBJECTS:aero_tp_audio_codecs>
)
add_library(AeroEngine::Engine ALIAS aero_engine)
add_library(AeroStudio::Engine ALIAS aero_engine)
target_include_directories(aero_engine
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/third_party/box2d/include"
        "${CMAKE_CURRENT_SOURCE_DIR}/third_party/jolt_physics"
        "${CMAKE_CURRENT_SOURCE_DIR}/third_party/libogg"
        "${CMAKE_CURRENT_SOURCE_DIR}/third_party/libvorbis"
        "${CMAKE_CURRENT_SOURCE_DIR}/third_party/qoa"
)
target_link_libraries(aero_engine
    PUBLIC
        aero_anim2d
        RealScript::GameRuntime
        AeroGUI::aerogui_host
)
if(TARGET AeroGUI::aerogui_gamepack_bridge)
    target_link_libraries(aero_engine PUBLIC AeroGUI::aerogui_gamepack_bridge)
    target_compile_definitions(aero_engine PUBLIC AERO_ENGINE_HAS_GAMEPACK_BRIDGE=1)
endif()
if(WIN32)
    target_link_libraries(aero_engine PUBLIC opengl32 gdi32 user32 d3d11 dxgi d3dcompiler ole32 winmm)
endif()
target_compile_definitions(aero_engine PUBLIC AERO_ENGINE_KERNEL=1)
aeroengine_apply_common_warnings(aero_engine)
aeroengine_apply_no_rtti(aero_engine)

# ============================================================================
# Target 2: aero_runtime_host (Cross-Process IPC JSON-RPC + DXGI Shared Texture Host)
# ============================================================================
if(AEROENGINE_BUILD_HOST)
    add_executable(aero_runtime_host
        apps/aero_runtime_host/main.cpp
    )
    target_link_libraries(aero_runtime_host
        PRIVATE
            aero_engine
            RealScript::GameSdk
            RealScript::Tooling
            AeroGUI::aerogui_app
            AeroGUI::aerogui_compiler
    )
    target_compile_definitions(aero_runtime_host PRIVATE
        AEROENGINE_ROOT_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
        AEROGUI_STDLIB_DLL_PATH="$<TARGET_FILE:AeroGUI::aerogui_stdlib>"
    )
    aeroengine_apply_common_warnings(aero_runtime_host)
    aeroengine_apply_rtti(aero_runtime_host)

    add_custom_command(TARGET aero_runtime_host POST_BUILD
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "$<TARGET_FILE:AeroGUI::aerogui_stdlib>"
            "$<TARGET_FILE_DIR:aero_runtime_host>"
        COMMENT "Staging aerogui_stdlib.dll next to aero_runtime_host"
    )
endif()

# ============================================================================
# Target 2b: aero_player_main & aero_player (Zero-RTTI Shippable Game Runner)
# ============================================================================
add_library(aero_player_main STATIC
    src/engine/runtime/PlayerMain.cpp
)
add_library(AeroEngine::PlayerMain ALIAS aero_player_main)
target_include_directories(aero_player_main
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)
target_link_libraries(aero_player_main
    PUBLIC
        aero_engine
        AeroGUI::aerogui_app_runtime
        RealScript::AotRuntime
)
aeroengine_apply_common_warnings(aero_player_main)
aeroengine_apply_no_rtti(aero_player_main)

if(AEROENGINE_BUILD_PLAYER)
    add_executable(aero_player
        apps/aero_player/main.cpp
    )
    target_link_libraries(aero_player PRIVATE aero_player_main)
    aeroengine_apply_common_warnings(aero_player)
    aeroengine_apply_no_rtti(aero_player)

    add_custom_command(TARGET aero_player POST_BUILD
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "$<TARGET_FILE:AeroGUI::aerogui_stdlib>"
            "$<TARGET_FILE_DIR:aero_player>"
        COMMENT "Staging aerogui_stdlib.dll next to aero_player"
    )
endif()

# ============================================================================
# Package Export (AeroEngineConfig.cmake in build tree)
# ============================================================================
include(CMakePackageConfigHelpers)
export(TARGETS aero_anim2d aero_engine aero_player_main NAMESPACE AeroEngine:: FILE "${CMAKE_CURRENT_BINARY_DIR}/AeroEngineTargets.cmake")
configure_package_config_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/AeroEngineConfig.cmake.in"
    "${CMAKE_CURRENT_BINARY_DIR}/AeroEngineConfig.cmake"
    INSTALL_DESTINATION lib/cmake/AeroEngine
)
write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/AeroEngineConfigVersion.cmake"
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)

# ============================================================================
# Test Suites
# ============================================================================
if(AEROENGINE_BUILD_TESTS)
    enable_testing()

    add_executable(anim2d_tests
        tests/anim2d_tests.cpp
    )
    target_link_libraries(anim2d_tests PRIVATE aero_anim2d)
    aeroengine_apply_common_warnings(anim2d_tests)
    aeroengine_apply_no_rtti(anim2d_tests)
    add_test(NAME anim2d_tests COMMAND anim2d_tests)

    add_executable(engine_slim_no_rtti_tests
        tests/engine_slim_no_rtti_tests.cpp
    )
    target_link_libraries(engine_slim_no_rtti_tests PRIVATE aero_engine aero_player_main)
    target_compile_definitions(engine_slim_no_rtti_tests PRIVATE
        AEROSTUDIO_ROOT_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )
    aeroengine_apply_common_warnings(engine_slim_no_rtti_tests)
    aeroengine_apply_no_rtti(engine_slim_no_rtti_tests)
    add_test(NAME engine_slim_no_rtti_tests COMMAND engine_slim_no_rtti_tests)

    add_executable(engine_runtime_physics_audio_tests
        tests/engine_runtime_physics_audio_tests.cpp
    )
    target_link_libraries(engine_runtime_physics_audio_tests PRIVATE aero_engine)
    aeroengine_apply_common_warnings(engine_runtime_physics_audio_tests)
    aeroengine_apply_no_rtti(engine_runtime_physics_audio_tests)
    add_test(NAME engine_runtime_physics_audio_tests COMMAND engine_runtime_physics_audio_tests)

    if(AEROENGINE_BUILD_HOST)
        add_executable(engine_ipc_host_tests
            tests/engine_ipc_host_tests.cpp
        )
        target_link_libraries(engine_ipc_host_tests PRIVATE aero_engine RealScript::GameSdk)
        target_compile_definitions(engine_ipc_host_tests PRIVATE
            AEROENGINE_ROOT_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
            AERO_RUNTIME_HOST_EXE="$<TARGET_FILE:aero_runtime_host>"
        )
        add_dependencies(engine_ipc_host_tests aero_runtime_host)
        aeroengine_apply_common_warnings(engine_ipc_host_tests)
        aeroengine_apply_rtti(engine_ipc_host_tests)
        add_test(NAME engine_ipc_host_tests COMMAND engine_ipc_host_tests)
    endif()
endif()
