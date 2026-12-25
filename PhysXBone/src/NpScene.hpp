// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2008-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// PhysXBone 教学改写，保留 PhysX 5.13 CPU 离散碰撞路径，简化类型和实现。

#pragma once

#include "ScScene.hpp"
#include <stdexcept>

namespace physx
{
// NpScene 是应用看到的 public facade。
// 它负责 simulate/fetchResults 的生命周期检查，并把一帧交给 Sc::Scene。
class NpScene
{
public:
    NpScene(PxSimulationFilterShader filterShader, PxSimulationEventCallback callback)
        : mFilterShader(filterShader), mSimulationEventCallback(callback) {}

    // 场景只保存 actor 地址，不复制 actor。调用方必须保证 actor 的生命周期。
    void addActor(PxRigidActor& actor);

    // elapsedTime 是固定物理步长。它会传入 Sc::Scene 推进动态 actor 的 pose。
    void simulate(float elapsedTime);

    // 发送当前帧的 contact reports，然后允许下一帧 simulate。
    void fetchResults();

private:
    Sc::Scene mScene;
    PxSimulationFilterShader mFilterShader;
    PxSimulationEventCallback mSimulationEventCallback;
    bool mResultsPending = false;
};
}
