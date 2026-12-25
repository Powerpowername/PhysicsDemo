// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2008-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// PhysXBone 教学改写，保留 PhysX 5.13 CPU 离散碰撞路径，简化类型和实现。

#pragma once

#include "ScNPhaseCore.hpp"
#include <vector>

namespace physx::Sc
{
// Sc::Scene 是一帧模拟的流程编排者。
// 它拥有 broadphase、NPhaseCore 和回调报告队列，但不实现具体几何公式。
class Scene
{
public:
    void simulate(float elapsedTime, PxSimulationFilterShader filterShader);
    void fireQueuedContactCallbacks(PxSimulationEventCallback callback);

    // NpScene 借用 actor 的地址。actor 由应用层创建和持有。
    std::vector<PxRigidActor*> mActors;

private:
    void integrateBodies(float elapsedTime);
    void collideStep(PxSimulationFilterShader filterShader);
    void advanceStep();
    void processNarrowPhaseTouchEvents();

    Bp::AABBManager mAABBManager;
    NPhaseCore mNPhaseCore;
    std::vector<PxContactPair> mContactReports;
};
}
