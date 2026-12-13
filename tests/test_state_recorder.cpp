// Copyright (c) Amer Koleci and Contributors.
// Licensed under the MIT License (MIT). See LICENSE in the repository root for more information.

#include <gtest/gtest.h>
#include "joltc.h"
#include <cstring>
#include <vector>

namespace StateRecorderLayers {
    static constexpr JPH_BroadPhaseLayer NON_MOVING = 0;
    static constexpr JPH_BroadPhaseLayer MOVING = 1;
    static constexpr uint32_t NUM_BROAD_PHASE_LAYERS = 2;

    static constexpr JPH_ObjectLayer OBJECT_NON_MOVING = 0;
    static constexpr JPH_ObjectLayer OBJECT_MOVING = 1;
    static constexpr uint32_t NUM_OBJECT_LAYERS = 2;
}

// A floor and a stack of boxes with a sphere falling onto it, stepped into contact.
class StateRecorderTest : public ::testing::Test {
protected:
    JPH_TempAllocator* tempAllocator = nullptr;
    JPH_JobSystem* jobSystem = nullptr;
    JPH_BroadPhaseLayerInterface* broadPhaseLayerInterface = nullptr;
    JPH_ObjectVsBroadPhaseLayerFilter* objectVsBroadPhaseLayerFilter = nullptr;
    JPH_ObjectLayerPairFilter* objectLayerPairFilter = nullptr;
    JPH_PhysicsSystem* physicsSystem = nullptr;
    JPH_BodyInterface* bodyInterface = nullptr;
    std::vector<JPH_BodyID> bodies;
    JPH_BodyID sphere = 0;

    void SetUp() override
    {
        using namespace StateRecorderLayers;

        JPH_RegisterDefaultAllocator();
        JPH_CreateFactory();
        JPH_RegisterTypes();

        tempAllocator = JPH_TempAllocator_CreateDefault();
        jobSystem = JPH_JobSystemThreadPool_Create(nullptr);

        broadPhaseLayerInterface = JPH_BroadPhaseLayerInterfaceTable_Create(NUM_OBJECT_LAYERS, NUM_BROAD_PHASE_LAYERS);
        JPH_BroadPhaseLayerInterfaceTable_MapObjectToBroadPhaseLayer(broadPhaseLayerInterface, OBJECT_NON_MOVING, NON_MOVING);
        JPH_BroadPhaseLayerInterfaceTable_MapObjectToBroadPhaseLayer(broadPhaseLayerInterface, OBJECT_MOVING, MOVING);

        objectLayerPairFilter = JPH_ObjectLayerPairFilterTable_Create(NUM_OBJECT_LAYERS);
        JPH_ObjectLayerPairFilterTable_EnableCollision(objectLayerPairFilter, OBJECT_NON_MOVING, OBJECT_MOVING);
        JPH_ObjectLayerPairFilterTable_EnableCollision(objectLayerPairFilter, OBJECT_MOVING, OBJECT_MOVING);

        objectVsBroadPhaseLayerFilter = JPH_ObjectVsBroadPhaseLayerFilterTable_Create(
            broadPhaseLayerInterface, NUM_BROAD_PHASE_LAYERS, objectLayerPairFilter, NUM_OBJECT_LAYERS);

        JPH_PhysicsSystemSettings settings = {};
        settings.maxBodies = 64;
        settings.maxBodyPairs = 1024;
        settings.maxContactConstraints = 1024;
        settings.broadPhaseLayerInterface = broadPhaseLayerInterface;
        settings.objectVsBroadPhaseLayerFilter = objectVsBroadPhaseLayerFilter;
        settings.objectLayerPairFilter = objectLayerPairFilter;
        physicsSystem = JPH_PhysicsSystem_Create(&settings);
        ASSERT_NE(physicsSystem, nullptr);
        bodyInterface = JPH_PhysicsSystem_GetBodyInterface(physicsSystem);

        JPH_Quat identity = { 0.0f, 0.0f, 0.0f, 1.0f };

        JPH_Vec3 floorHalfExtent = { 20.0f, 0.5f, 20.0f };
        JPH_RVec3 floorPosition = { 0.0f, -0.5f, 0.0f };
        AddBody((JPH_Shape*)JPH_BoxShape_Create(&floorHalfExtent, JPH_DEFAULT_CONVEX_RADIUS), floorPosition, identity, JPH_MotionType_Static, OBJECT_NON_MOVING);

        JPH_Vec3 boxHalfExtent = { 0.5f, 0.5f, 0.5f };
        for (int i = 0; i < 3; ++i)
        {
            JPH_RVec3 position = { 0.0f, 0.5f + 1.0f * i, 0.0f };
            AddBody((JPH_Shape*)JPH_BoxShape_Create(&boxHalfExtent, JPH_DEFAULT_CONVEX_RADIUS), position, identity, JPH_MotionType_Dynamic, OBJECT_MOVING);
        }

        JPH_RVec3 spherePosition = { 0.3f, 6.0f, 0.1f };
        sphere = AddBody((JPH_Shape*)JPH_SphereShape_Create(0.5f), spherePosition, identity, JPH_MotionType_Dynamic, OBJECT_MOVING);

        JPH_PhysicsSystem_OptimizeBroadPhase(physicsSystem);
        Step(60);
    }

    void TearDown() override
    {
        for (JPH_BodyID body : bodies)
            JPH_BodyInterface_RemoveAndDestroyBody(bodyInterface, body);

        JPH_PhysicsSystem_Destroy(physicsSystem);
        JPH_ObjectLayerPairFilter_Destroy(objectLayerPairFilter);
        JPH_BroadPhaseLayerInterface_Destroy(broadPhaseLayerInterface);
        JPH_ObjectVsBroadPhaseLayerFilter_Destroy(objectVsBroadPhaseLayerFilter);
        JPH_JobSystem_Destroy(jobSystem);
        JPH_TempAllocator_Destroy(tempAllocator);
        JPH_UnregisterTypes();
        JPH_DestroyFactory();
    }

    JPH_BodyID AddBody(JPH_Shape* shape, JPH_RVec3 position, JPH_Quat rotation, JPH_MotionType motionType, JPH_ObjectLayer layer)
    {
        JPH_BodyCreationSettings* settings = JPH_BodyCreationSettings_Create3(shape, &position, &rotation, motionType, layer);
        JPH_BodyID id = JPH_BodyInterface_CreateAndAddBody(bodyInterface, settings,
            motionType == JPH_MotionType_Static ? JPH_Activation_DontActivate : JPH_Activation_Activate);
        JPH_BodyCreationSettings_Destroy(settings);
        bodies.push_back(id);
        return id;
    }

    void Step(int ticks)
    {
        for (int i = 0; i < ticks; ++i)
            ASSERT_EQ(JPH_PhysicsSystem_Update(physicsSystem, 1.0f / 60.0f, 1, tempAllocator, jobSystem), JPH_PhysicsUpdateError_None);
    }

    std::vector<uint8_t> Save(JPH_StateRecorderState state = JPH_StateRecorderState_All)
    {
        JPH_StateRecorder* recorder = JPH_StateRecorder_Create();
        JPH_PhysicsSystem_SaveState(physicsSystem, recorder, state);
        std::vector<uint8_t> bytes((size_t)JPH_StateRecorder_GetSize(recorder));
        EXPECT_TRUE(JPH_StateRecorder_CopyTo(recorder, bytes.data(), bytes.size()));
        JPH_StateRecorder_Destroy(recorder);
        return bytes;
    }

    // Every body's position, rotation and velocities, as bits.
    std::vector<uint8_t> Snapshot()
    {
        std::vector<uint8_t> out;
        for (JPH_BodyID body : bodies)
        {
            JPH_RVec3 position;
            JPH_Quat rotation;
            JPH_Vec3 linear, angular;
            JPH_BodyInterface_GetPosition(bodyInterface, body, &position);
            JPH_BodyInterface_GetRotation(bodyInterface, body, &rotation);
            JPH_BodyInterface_GetLinearVelocity(bodyInterface, body, &linear);
            JPH_BodyInterface_GetAngularVelocity(bodyInterface, body, &angular);
            const uint8_t* parts[] = { (const uint8_t*)&position, (const uint8_t*)&rotation, (const uint8_t*)&linear, (const uint8_t*)&angular };
            const size_t sizes[] = { sizeof(position), sizeof(rotation), sizeof(linear), sizeof(angular) };
            for (int i = 0; i < 4; ++i)
                out.insert(out.end(), parts[i], parts[i] + sizes[i]);
        }
        return out;
    }
};

TEST_F(StateRecorderTest, Recorder_HoldsCopiesAndRefusesBadCopies) {
    JPH_StateRecorder* recorder = JPH_StateRecorder_Create();
    ASSERT_NE(recorder, nullptr);
    EXPECT_EQ(JPH_StateRecorder_GetSize(recorder), 0u);
    EXPECT_TRUE(JPH_StateRecorder_IsEOF(recorder));
    EXPECT_FALSE(JPH_StateRecorder_IsFailed(recorder));

    const uint8_t data[] = { 1, 2, 3, 4 };
    JPH_StateRecorder_SetData(recorder, data, sizeof(data));
    EXPECT_EQ(JPH_StateRecorder_GetSize(recorder), 4u);
    EXPECT_FALSE(JPH_StateRecorder_IsEOF(recorder));

    uint8_t copy[4] = {};
    EXPECT_FALSE(JPH_StateRecorder_CopyTo(recorder, nullptr, 4));
    EXPECT_FALSE(JPH_StateRecorder_CopyTo(recorder, copy, 3));
    EXPECT_FALSE(JPH_StateRecorder_CopyTo(recorder, copy, 5));
    EXPECT_EQ(copy[0], 0);
    EXPECT_TRUE(JPH_StateRecorder_CopyTo(recorder, copy, 4));
    EXPECT_EQ(memcmp(copy, data, 4), 0);

    JPH_StateRecorder_SetData(recorder, nullptr, 4);
    EXPECT_EQ(JPH_StateRecorder_GetSize(recorder), 0u);

    JPH_StateRecorder_Destroy(recorder);
}

TEST_F(StateRecorderTest, SaveRestore_RoundTripsTheBytes_AndTheSimulation) {
    std::vector<uint8_t> saved = Save();
    ASSERT_GT(saved.size(), 0u);
    EXPECT_EQ(Save(), saved); // saving is deterministic

    Step(60);
    std::vector<uint8_t> expected = Snapshot();

    JPH_StateRecorder* recorder = JPH_StateRecorder_Create();
    JPH_StateRecorder_SetData(recorder, saved.data(), saved.size());
    EXPECT_TRUE(JPH_PhysicsSystem_RestoreState(physicsSystem, recorder));
    EXPECT_FALSE(JPH_StateRecorder_IsFailed(recorder));
    EXPECT_TRUE(JPH_StateRecorder_IsEOF(recorder));
    JPH_StateRecorder_Destroy(recorder);

    EXPECT_EQ(Save(), saved);
    Step(60);
    EXPECT_EQ(Snapshot(), expected);
}

TEST_F(StateRecorderTest, Restore_LeftoverBytes_AreNotEOF) {
    std::vector<uint8_t> saved = Save();
    saved.push_back(0);

    JPH_StateRecorder* recorder = JPH_StateRecorder_Create();
    JPH_StateRecorder_SetData(recorder, saved.data(), saved.size());
    EXPECT_TRUE(JPH_PhysicsSystem_RestoreState(physicsSystem, recorder));
    EXPECT_FALSE(JPH_StateRecorder_IsFailed(recorder));
    EXPECT_FALSE(JPH_StateRecorder_IsEOF(recorder));
    JPH_StateRecorder_Destroy(recorder);
}

TEST_F(StateRecorderTest, Restore_TruncatedBytes_Fail_AndSetDataClearsTheFailure) {
    std::vector<uint8_t> saved = Save();
    std::vector<uint8_t> truncated(saved.begin(), saved.end() - 4);

    JPH_StateRecorder* recorder = JPH_StateRecorder_Create();
    JPH_StateRecorder_SetData(recorder, truncated.data(), truncated.size());
    JPH_PhysicsSystem_RestoreState(physicsSystem, recorder);
    EXPECT_TRUE(JPH_StateRecorder_IsFailed(recorder));

    JPH_StateRecorder_SetData(recorder, saved.data(), saved.size());
    EXPECT_FALSE(JPH_StateRecorder_IsFailed(recorder));
    EXPECT_TRUE(JPH_PhysicsSystem_RestoreState(physicsSystem, recorder));
    EXPECT_TRUE(JPH_StateRecorder_IsEOF(recorder));
    JPH_StateRecorder_Destroy(recorder);
}

TEST_F(StateRecorderTest, Restore_ABodyThatNoLongerExists_IsRefused) {
    std::vector<uint8_t> saved = Save();
    JPH_BodyInterface_RemoveAndDestroyBody(bodyInterface, sphere);
    bodies.pop_back();

    JPH_StateRecorder* recorder = JPH_StateRecorder_Create();
    JPH_StateRecorder_SetData(recorder, saved.data(), saved.size());
    EXPECT_FALSE(JPH_PhysicsSystem_RestoreState(physicsSystem, recorder));
    JPH_StateRecorder_Destroy(recorder);
}

TEST_F(StateRecorderTest, Save_BodiesOnly_IsSmallerThanAll) {
    EXPECT_LT(Save(JPH_StateRecorderState_Bodies).size(), Save().size());
}
