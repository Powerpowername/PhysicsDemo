// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2008-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// PhysXBone 教学改写，保留 PhysX 5.13 CPU 离散碰撞路径，简化类型和实现。

#include "ScNPhaseCore.hpp"
#include <utility>

namespace physx::Sc
{
void NPhaseCore::runOverlapFilters(const Bp::BroadPhasePair& pair, const PxRigidActor& a,
                                   const PxRigidActor& b, PxSimulationFilterShader filterShader)
{
    // 进入这里的 pair 只说明 AABB 重叠。filterShader 还要决定是否创建
    // ShapeInteraction。它本身不计算 contact point。
    PxPairFlags pairFlags = 0;
    if (filterShader(a, b, pairFlags) == PxFilterFlag::eSUPPRESS)
        return;

    // 没有 eDETECT_DISCRETE_CONTACT 时，这个 pair 不会进入离散窄相。
    if (pairFlags & PxPairFlag::eDETECT_DISCRETE_CONTACT)
        createShapeInteraction(pair, a, b, pairFlags);
}

void NPhaseCore::createShapeInteraction(const Bp::BroadPhasePair& pair, const PxRigidActor& a,
                                        const PxRigidActor& b, PxPairFlags pairFlags)
{
    // PhysX 的 shouldSwapBodies 会调整 pair 顺序，让静态体通常排在 shape1。
    // 这个顺序会影响 normal 的方向。PhysXBone 约定 normal 从 shape1 指向 shape0。
    PxcNpWorkUnit unit{&a, &b};
    if (a.type == PxActorType::eRIGID_STATIC)
        std::swap(unit.actor0, unit.actor1);

    // 这里创建的是“窄相状态”，还不是 contact point。
    // mCache 为空，mOutput 为空。当前 Scene::simulate 还没有结束，
    // advanceStep 会在同一帧立刻消费 mNewNarrowPhasePairs 并生成 contact。
    PxsContactManager manager{unit, {}, {}};
    mNewNarrowPhasePairs.emplace(pair, ShapeInteraction{pairFlags, std::move(manager)});
}
}
