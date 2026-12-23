// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2008-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// PhysXBone 教学改写，保留 PhysX 5.13 CPU 离散碰撞路径，简化类型和实现。

#include "NpScene.hpp"
#include <algorithm>
#include <iterator>
#include <numeric>

namespace physx
{
namespace Gu
{
static PxBounds3 computeBounds(const PxShape& shape, const PxTransform& pose)
{
    PxVec3 extents;
    if (const auto* sphere = std::get_if<PxSphereGeometry>(&shape.geometry))
        extents = {sphere->radius, sphere->radius, sphere->radius};
    else
        extents = std::get<PxBoxGeometry>(shape.geometry).halfExtents;

    // 各自扩张一次。窄相用原始几何，再把两个 contactOffset 相加。
    const float offset = shape.contactOffset;
    extents = extents + PxVec3{offset, offset, offset};
    return {pose.p - extents, pose.p + extents};
}
}

void Bp::AABBManager::updateBPFirstPass(const std::vector<const PxRigidActor*>& actors)
{
    // 原版由 ShapeSimBase::updateCached 等维护脏形状。这里每帧直接重算。
    mBoundsArray.clear();
    for (const auto* actor : actors)
        mBoundsArray.push_back(Gu::computeBounds(actor->shape, actor->globalPose));
}

void Bp::AABBManager::updateBPSecondPass(const std::vector<const PxRigidActor*>& actors)
{
    // 把 ABP::findOverlaps 简化成一组盒子的扫描。排序只改变遍历顺序。
    std::vector<std::size_t> order(actors.size());
    std::iota(order.begin(), order.end(), std::size_t{0});
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b)
    {
        return mBoundsArray[a].minimum.x < mBoundsArray[b].minimum.x;
    });

    mPreviousPairs.swap(mPairs);
    mPairs.clear();
    for (std::size_t i = 0; i < order.size(); ++i)
    {
        const auto a = order[i];
        const auto& boxA = mBoundsArray[a];
        for (std::size_t j = i + 1; j < order.size(); ++j)
        {
            const auto b = order[j];
            const auto& boxB = mBoundsArray[b];
            if (boxB.minimum.x > boxA.maximum.x)
                break;
            if (actors[a]->type == PxActorType::eRIGID_STATIC && actors[b]->type == PxActorType::eRIGID_STATIC)
                continue;
            if (boxA.maximum.y < boxB.minimum.y || boxB.maximum.y < boxA.minimum.y ||
                boxA.maximum.z < boxB.minimum.z || boxB.maximum.z < boxA.minimum.z)
                continue;

            // 同一对形状互相越过后，仍然用同一个键找上一帧的 interaction。
            mPairs.insert({std::min(a, b), std::max(a, b)});
        }
    }
}

void Bp::AABBManager::postBroadPhase()
{
    mCreatedOverlaps.clear();
    mDestroyedOverlaps.clear();
    std::set_difference(mPairs.begin(), mPairs.end(), mPreviousPairs.begin(), mPreviousPairs.end(),
                        std::back_inserter(mCreatedOverlaps));
    std::set_difference(mPreviousPairs.begin(), mPreviousPairs.end(), mPairs.begin(), mPairs.end(),
                        std::back_inserter(mDestroyedOverlaps));
}
}
