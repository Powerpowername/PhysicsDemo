// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2008-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// PhysXBone 教学改写，保留 PhysX 5.13 CPU 离散碰撞路径，简化类型和实现。

#pragma once

#include "BpAABBManager.hpp"
#include "PxcNpBatch.hpp"
#include "PxFiltering.hpp"
#include <map>

namespace physx::Sc
{
// AABB pair 通过 filter 后，才会有一个 ShapeInteraction。
// 它把 pair 的通知配置、窄相 manager 和上一帧接触状态放在一起。
struct ShapeInteraction
{
    PxPairFlags mPairFlags = 0;
    PxsContactManager mManager{};
    bool mHasTouch = false;
};

using ShapeInteractions = std::map<Bp::BroadPhasePair, ShapeInteraction>;

class NPhaseCore
{
public:
    // 读取一个 broadphase created overlap，执行 filterShader。
    void runOverlapFilters(const Bp::BroadPhasePair& pair, const PxRigidActor& a,
                           const PxRigidActor& b, PxSimulationFilterShader filterShader);

    // filter 允许离散检测时，建立一个新的窄相 interaction。
    void createShapeInteraction(const Bp::BroadPhasePair& pair, const PxRigidActor& a,
                                const PxRigidActor& b, PxPairFlags pairFlags);

    // 旧 pair 已经在场景中有 manager。新 pair 等待 Scene 的第二趟窄相。
    ShapeInteractions mNarrowPhasePairs;
    ShapeInteractions mNewNarrowPhasePairs;
};
}
