// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2008-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// PhysXBone 教学改写，保留 PhysX 5.13 CPU 离散碰撞路径，简化类型和实现。

#include "NpScene.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace physx
{
void NpScene::addActor(PxRigidActor& actor)
{
    if (mResultsPending)
        throw std::logic_error("Call fetchResults before adding an actor");
    if (std::find(mScene.mActors.begin(), mScene.mActors.end(), &actor) != mScene.mActors.end())
        throw std::logic_error("Actor already added to the scene");
    mScene.mActors.push_back(&actor);
}

void NpScene::simulate(float elapsedTime)
{
    if (mResultsPending)
        throw std::logic_error("Call fetchResults before the next simulate");
    if (!std::isfinite(elapsedTime) || elapsedTime <= 0)
        throw std::invalid_argument("simulate requires a positive finite time step");
    // 保留 SDK 的时间步检查。离散检测只需要当前位姿，时间步用于后续动力学。
    mResultsPending = true;
    mScene.simulate(mFilterShader);
}

void NpScene::fetchResults()
{
    if (!mResultsPending)
        throw std::logic_error("Call simulate before fetchResults");
    mScene.fireQueuedContactCallbacks(mSimulationEventCallback);
    mResultsPending = false;
}

namespace Sc
{
void Scene::simulate(PxSimulationFilterShader filterShader)
{
    // 原版用 setContinuation 表达任务依赖。这里沿依赖顺序同步执行。
    collideStep(filterShader);
    advanceStep();
}

static void processContactManagers(ShapeInteractions& pairs)
{
    for (auto& [pair, interaction] : pairs)
    {
        auto& manager = interaction.mManager;
        PxcDiscreteNarrowPhasePCM(manager.mWorkUnit, manager.mCache, manager.mOutput);
    }
}

void Scene::collideStep(PxSimulationFilterShader filterShader)
{
    // 原版 rigidBodyNarrowPhase 中，已有 manager 的窄相可以与宽相并行。
    mAABBManager.updateBPFirstPass(mActors);
    processContactManagers(mNPhaseCore.mNarrowPhasePairs);
    mAABBManager.updateBPSecondPass(mActors);
    mAABBManager.postBroadPhase();

    for (const auto& pair : mAABBManager.mCreatedOverlaps)
        mNPhaseCore.runOverlapFilters(pair, *mActors[pair.mVolA], *mActors[pair.mVolB], filterShader);
}

void NPhaseCore::runOverlapFilters(const Bp::BroadPhasePair& pair, const PxRigidActor& a,
                                   const PxRigidActor& b, PxSimulationFilterShader filterShader)
{
    PxPairFlags pairFlags = 0;
    if (filterShader(a, b, pairFlags) == PxFilterFlag::eSUPPRESS)
        return;
    if (pairFlags & PxPairFlag::eDETECT_DISCRETE_CONTACT)
        createShapeInteraction(pair, a, b, pairFlags);
}

void NPhaseCore::createShapeInteraction(const Bp::BroadPhasePair& pair, const PxRigidActor& a,
                                       const PxRigidActor& b, PxPairFlags pairFlags)
{
    // ScNPhaseCore.cpp 的 shouldSwapBodies 让静态体排在后面。
    PxcNpWorkUnit unit{&a, &b};
    if (a.type == PxActorType::eRIGID_STATIC)
        std::swap(unit.actor0, unit.actor1);

    PxsContactManager manager{unit, {}, {}};
    mNewNarrowPhasePairs.emplace(pair, ShapeInteraction{pairFlags, std::move(manager)});
}

void Scene::advanceStep()
{
    // secondPassNarrowPhase 仅补算本帧刚注册的 manager，避免新接触晚一帧。
    processContactManagers(mNPhaseCore.mNewNarrowPhasePairs);
    mNPhaseCore.mNarrowPhasePairs.merge(mNPhaseCore.mNewNarrowPhasePairs);

    // PhysX 在销毁仍有接触的 manager 时会排入 lost-touch 报告。这里先清空
    // 该 pair 的输出，让 processNarrowPhaseTouchEvents 走同一条 LOST 路径。
    for (const auto& pair : mAABBManager.mDestroyedOverlaps)
    {
        const auto interaction = mNPhaseCore.mNarrowPhasePairs.find(pair);
        if (interaction != mNPhaseCore.mNarrowPhasePairs.end())
            interaction->second.mManager.mOutput.contactPoints.clear();
    }
    processNarrowPhaseTouchEvents();
    // 旧对在第一趟已按当前位姿检测过。先报告 LOST，再销毁缓存。
    for (const auto& pair : mAABBManager.mDestroyedOverlaps)
        mNPhaseCore.mNarrowPhasePairs.erase(pair);
}

void Scene::processNarrowPhaseTouchEvents()
{
    for (auto& [pair, interaction] : mNPhaseCore.mNarrowPhasePairs)
    {
        const auto& manager = interaction.mManager;
        const auto& contacts = manager.mOutput.contactPoints;
        const bool oldTouch = interaction.mHasTouch;
        const bool newTouch = !contacts.empty();
        interaction.mHasTouch = newTouch;
        if (!oldTouch && !newTouch)
            continue;

        PxPairFlag::Enum event = PxPairFlag::eNOTIFY_TOUCH_PERSISTS;
        if (!oldTouch)
            event = PxPairFlag::eNOTIFY_TOUCH_FOUND;
        else if (!newTouch)
            event = PxPairFlag::eNOTIFY_TOUCH_LOST;

        if (!(interaction.mPairFlags & event))
            continue;

        const auto& unit = manager.mWorkUnit;
        PxContactPair report{{unit.actor0, unit.actor1}, event, {}};
        if (interaction.mPairFlags & PxPairFlag::eNOTIFY_CONTACT_POINTS)
            report.contacts = contacts;
        mContactReports.push_back(std::move(report));
    }
}

void Scene::fireQueuedContactCallbacks(PxSimulationEventCallback callback)
{
    for (const auto& report : mContactReports)
        callback.onContact(report);
    mContactReports.clear();
}
}
}
