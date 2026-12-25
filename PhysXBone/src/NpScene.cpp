// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// PhysXBone 教学改写，保留 PhysX 5.13 CPU 离散碰撞路径，简化类型和实现。

#include "NpScene.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace physx
{
void NpScene::addActor(PxRigidActor& actor)
{
    // NpScene 只保存地址，不复制 actor。simulation 期间禁止增删 actor，
    // 因为 broadphase 的索引和 interaction 的生命周期正在被使用。
    if (mResultsPending)
        throw std::logic_error("Call fetchResults before adding an actor");
    if (std::find(mScene.mActors.begin(), mScene.mActors.end(), &actor) != mScene.mActors.end())
        throw std::logic_error("Actor already added to the scene");
    mScene.mActors.push_back(&actor);
}

void NpScene::simulate(float elapsedTime)
{
    // 应用层的一帧入口。真实 PxScene::simulate 会启动 task graph，
    // 这里直接调用同步的 Sc::Scene::simulate，便于逐函数阅读。
    if (mResultsPending)
        throw std::logic_error("Call fetchResults before the next simulate");
    if (!std::isfinite(elapsedTime) || elapsedTime <= 0)
        throw std::invalid_argument("simulate requires a positive finite time step");

    // elapsedTime 会传入 Sc::Scene，用于推进动态 actor 的线速度和 pose。
    // 碰撞检测随后读取推进后的当前 pose。
    mResultsPending = true;
    mScene.simulate(elapsedTime, mFilterShader);
}

void NpScene::fetchResults()
{
    // simulate 阶段把报告放入 Scene::mContactReports。
    // fetchResults 阶段才把这些报告送到应用的 onContact，并结束本帧生命周期。
    if (!mResultsPending)
        throw std::logic_error("Call simulate before fetchResults");
    mScene.fireQueuedContactCallbacks(mSimulationEventCallback);
    mResultsPending = false;
}
}
