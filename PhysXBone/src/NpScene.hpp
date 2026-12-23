// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2008-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// PhysXBone 教学改写，保留 PhysX 5.13 CPU 离散碰撞路径，简化类型和实现。

#pragma once

#include "PxcNpBatch.hpp"
#include <map>
#include <set>
#include <tuple>
#include <vector>

namespace physx
{
struct PxPairFlag
{
    enum Enum
    {
        eNOTIFY_TOUCH_FOUND      = 1 << 2,
        eNOTIFY_TOUCH_PERSISTS   = 1 << 3,
        eNOTIFY_TOUCH_LOST       = 1 << 4,
        eNOTIFY_CONTACT_POINTS   = 1 << 9,
        eDETECT_DISCRETE_CONTACT = 1 << 10
    };
};

using PxPairFlags = unsigned;

struct PxFilterFlag
{
    enum Enum { eDEFAULT, eSUPPRESS = 1 << 1 };
};

using PxSimulationFilterShader = PxFilterFlag::Enum (*)(const PxRigidActor&, const PxRigidActor&,
                                                        PxPairFlags&);

struct PxContactPair
{
    const PxRigidActor* actors[2];
    PxPairFlags events;
    PxContactBuffer contacts;
};

struct PxSimulationEventCallback
{
    void (*onContact)(const PxContactPair&);
};

namespace Bp
{
struct BroadPhasePair
{
    std::size_t mVolA, mVolB;

    bool operator<(const BroadPhasePair& other) const
    {
        return std::tie(mVolA, mVolB) < std::tie(other.mVolA, other.mVolB);
    }
};

struct AABBManager
{
    void updateBPFirstPass(const std::vector<const PxRigidActor*>& actors);
    void updateBPSecondPass(const std::vector<const PxRigidActor*>& actors);
    void postBroadPhase();

    std::vector<BroadPhasePair> mCreatedOverlaps, mDestroyedOverlaps;

private:
    std::vector<PxBounds3> mBoundsArray;
    std::set<BroadPhasePair> mPairs, mPreviousPairs;
};
}

namespace Sc
{
struct ShapeInteraction
{
    PxPairFlags mPairFlags;
    PxsContactManager mManager;
    bool mHasTouch = false;
};

using ShapeInteractions = std::map<Bp::BroadPhasePair, ShapeInteraction>;

struct NPhaseCore
{
    void runOverlapFilters(const Bp::BroadPhasePair& pair, const PxRigidActor& a, const PxRigidActor& b,
                           PxSimulationFilterShader filterShader);
    void createShapeInteraction(const Bp::BroadPhasePair& pair, const PxRigidActor& a,
                                const PxRigidActor& b, PxPairFlags pairFlags);

    ShapeInteractions mNarrowPhasePairs, mNewNarrowPhasePairs;
};

struct Scene
{
    void simulate(PxSimulationFilterShader filterShader);
    void fireQueuedContactCallbacks(PxSimulationEventCallback callback);

    std::vector<const PxRigidActor*> mActors;

private:
    void collideStep(PxSimulationFilterShader filterShader);
    void advanceStep();
    void processNarrowPhaseTouchEvents();

    Bp::AABBManager mAABBManager;
    NPhaseCore mNPhaseCore;
    std::vector<PxContactPair> mContactReports;
};
}

class NpScene
{
public:
    NpScene(PxSimulationFilterShader filterShader, PxSimulationEventCallback callback)
        : mFilterShader(filterShader), mSimulationEventCallback(callback) {}

    // 场景借用 actor，调用者保证其地址和生命周期覆盖检测与回调。
    void addActor(PxRigidActor& actor);
    void simulate(float elapsedTime);
    void fetchResults();

private:
    Sc::Scene mScene;
    PxSimulationFilterShader mFilterShader;
    PxSimulationEventCallback mSimulationEventCallback;
    bool mResultsPending = false;
};
}
