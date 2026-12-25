// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// PhysXBone 教学改写，保留 PhysX 5.13 CPU 离散碰撞路径，简化类型和实现。

#include "ScScene.hpp"
#include <utility>

namespace physx::Sc
{
namespace
{
void processContactManagers(ShapeInteractions& pairs)
{
    for (auto& [pair, interaction] : pairs)
    {
        // pair 是“哪两个对象”，manager 是“怎样检测这两个对象”。
        // PxcDiscreteNarrowPhasePCM 会清空本帧 mOutput，再使用 mCache 生成新的点。
        auto& manager = interaction.mManager;
        PxcDiscreteNarrowPhasePCM(manager.mWorkUnit, manager.mCache, manager.mOutput);
    }
}
}

void Scene::simulate(float elapsedTime, PxSimulationFilterShader filterShader)
{
    // 真实 Sc::Scene::simulate 会把动力学、collide 和 advance 接到 task graph。
    // 这里先用固定步长推进最小线性状态，再按依赖顺序同步执行碰撞阶段。
    integrateBodies(elapsedTime);
    collideStep(filterShader);
    advanceStep();
}

void Scene::integrateBodies(float elapsedTime)
{
    // 这是半隐式 Euler 的最小形式。先更新速度，再用新速度更新位置。
    // 当前骨架没有 solver，所以接触检测不会把 Box 停在 Ground 上，
    // 这个函数只用于让 elapsedTime 真正改变下一帧的 pose。
    constexpr PxVec3 gravity{0.0f, -9.81f, 0.0f};
    for (auto* actor : mActors)
    {
        if (actor->type != PxActorType::eRIGID_DYNAMIC)
            continue;

        actor->linearVelocity = actor->linearVelocity + gravity * elapsedTime;
        actor->globalPose.p = actor->globalPose.p + actor->linearVelocity * elapsedTime;
    }
}

void Scene::collideStep(PxSimulationFilterShader filterShader)
{


    // 第一步，处理已经创建过 manager 的 pair。
    // “已经创建过”描述的是 manager 的生命周期，不是上一帧的 contact 结果。
    // integrateBodies 已经把 actor 移到本帧位置；下面的窄相会清空 mOutput，
    // 再用这个新位置重新计算本帧 contact。mCache 只作为跨帧复用的 PCM 缓存。
    processContactManagers(mNPhaseCore.mNarrowPhasePairs);

    // 第二步，把所有 actor 的当前 pose 变成当前帧 AABB。
    mAABBManager.updateBPFirstPass(mActors);
    // 第三步，重新计算当前帧的 AABB overlap 集合，并和上一帧的集合做差分。
    mAABBManager.updateBPSecondPass(mActors);
    mAABBManager.postBroadPhase();

    // 第四步，只对本帧新进入 AABB 的 pair 执行 filter。
    // 注意：created overlap 仍然只是候选，filter 通过后才创建 interaction。
    for (const auto& pair : mAABBManager.mCreatedOverlaps)
        mNPhaseCore.runOverlapFilters(pair, *mActors[pair.mVolA], *mActors[pair.mVolB], filterShader);
}

void Scene::advanceStep()
{
    // 新 pair 在 collideStep 的最后才刚刚创建，不能等到下一帧。
    // 这就是 PhysX 中 secondPassNarrowPhase 的意义。
    processContactManagers(mNPhaseCore.mNewNarrowPhasePairs);
    mNPhaseCore.mNarrowPhasePairs.merge(mNPhaseCore.mNewNarrowPhasePairs);

    // 如果 pair 离开了 AABB，但上一帧有接触，先清空输出，让状态判断得到
    // oldTouch=true、newTouch=false，从而生成 LOST。然后才能删除 interaction。
    for (const auto& pair : mAABBManager.mDestroyedOverlaps)
    {
        const auto interaction = mNPhaseCore.mNarrowPhasePairs.find(pair);
        if (interaction != mNPhaseCore.mNarrowPhasePairs.end())
            interaction->second.mManager.mOutput.contactPoints.clear();
    }

    processNarrowPhaseTouchEvents();

    for (const auto& pair : mAABBManager.mDestroyedOverlaps)
        mNPhaseCore.mNarrowPhasePairs.erase(pair);
}

void Scene::processNarrowPhaseTouchEvents()
{
    for (auto& [pair, interaction] : mNPhaseCore.mNarrowPhasePairs)
    {
        const auto& manager = interaction.mManager;
        const auto& contacts = manager.mOutput.contactPoints;

        // oldTouch 是上一帧的结果，newTouch 是当前窄相输出是否为空。
        // 事件不是几何算法直接返回的，而是由这两个状态的变化推导出来。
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

        // pairFlags 决定是否报告该事件，eNOTIFY_CONTACT_POINTS 另外决定
        // 是否把当前 contact buffer 复制给应用回调。
        const auto& unit = manager.mWorkUnit;
        PxContactPair report{{unit.actor0, unit.actor1}, event, {}};
        if (interaction.mPairFlags & PxPairFlag::eNOTIFY_CONTACT_POINTS)
            report.contacts = contacts;
        mContactReports.push_back(std::move(report));
    }
}

void Scene::fireQueuedContactCallbacks(PxSimulationEventCallback callback)
{
    // 这一步对应真实 NpSceneFetchResults.cpp / Sc::Scene::fireQueuedContactCallbacks。
    // 窄相只写内部报告队列，不直接进入用户代码，避免在模拟任务中重入应用 API。
    for (const auto& report : mContactReports)
        callback.onContact(report);
    mContactReports.clear();
}
}
