// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2008-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// PhysXBone 教学改写，保留 PhysX 5.13 CPU 离散碰撞路径，简化类型和实现。

#include "BpAABBManager.hpp"
#include <algorithm>
#include <iterator>
#include <numeric>

namespace physx::Bp
{
namespace
{
PxBounds3 computeBounds(const PxShape& shape, const PxTransform& pose)
{
    // broadphase 只需要一个便宜的包围盒，不需要知道球面或盒面是否真的
    // 相交。对于球，三个方向都用 radius。对于轴对齐盒，直接使用 halfExtents。
    PxVec3 extents;
    if (const auto* sphere = std::get_if<PxSphereGeometry>(&shape.geometry))
        extents = {sphere->radius, sphere->radius, sphere->radius};
    else
        extents = std::get<PxBoxGeometry>(shape.geometry).halfExtents;

    // Ground 的盒子 halfExtents.y = 0.5，中心 y = -0.5。
    // 不加 contactOffset 时，它的顶面是 -0.5 + 0.5 = 0。
    // 这里每个 shape 扩大 0.02，所以 broadphase 会在实际接触前发现候选。
    // 注意，这一步只扩大 AABB，不能证明两个真实几何体相交。
    const float offset = shape.contactOffset;
    extents = extents + PxVec3{offset, offset, offset};
    return {pose.p - extents, pose.p + extents};
}
}

void AABBManager::updateBPFirstPass(const std::vector<const PxRigidActor*>& actors)
{
    // 真实 PhysX 在这里消费 dirty shapes，把 ShapeSim 的 pose 写进
    // transform cache 和 BoundsArray。教学版本没有 dirty-list，直接遍历全部 actor。
    mBoundsArray.clear();
    for (const auto* actor : actors)
        mBoundsArray.push_back(computeBounds(actor->shape, actor->globalPose));
}

void AABBManager::updateBPSecondPass(const std::vector<const PxRigidActor*>& actors)
{
    // 真实默认 broadphase 是 ABP。这里用“按 minimum.x 排序，再扫描”的方式
    // 替代复杂的空间数据结构，保留它最重要的输出，也就是 AABB overlap pair。
    std::vector<std::size_t> order(actors.size());
    std::iota(order.begin(), order.end(), std::size_t{0});
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b)
    {
        return mBoundsArray[a].minimum.x < mBoundsArray[b].minimum.x;
    });

    // mPairs 现在代表上一帧，接下来重新填成当前帧。
    // 例如 Box 从 y=0.53 移到 y=0.51，Ground/Box 仍会存在于两个集合中，
    // 所以它既不是 created，也不是 destroyed，而是一个已有 pair。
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

            // 因为 order 按 minimum.x 排序，如果 boxB 已经在 boxA 的右侧，
            // 后面所有 box 的 minimum.x 只会更大，可以停止本轮扫描。
            if (boxB.minimum.x > boxA.maximum.x)
                break;

            // 两个静态体都不会积分。本骨架没有需要处理它们的动力学状态，
            // 所以不把 static-static pair 送入后续流程。
            if (actors[a]->type == PxActorType::eRIGID_STATIC &&
                actors[b]->type == PxActorType::eRIGID_STATIC)
                continue;

            // X 轴的提前退出已经做过。这里补 Y/Z 轴检查。
            // 三个轴都重叠，才得到 AABB 候选。它仍然不是窄相接触。
            if (boxA.maximum.y < boxB.minimum.y || boxB.maximum.y < boxA.minimum.y ||
                boxA.maximum.z < boxB.minimum.z || boxB.maximum.z < boxA.minimum.z)
                continue;

            // 用有序索引保存 pair。这样 broadphase 的遍历顺序变化时，
            // 仍然能用同一个 key 找到上一帧的 interaction。
            mPairs.insert({std::min(a, b), std::max(a, b)});
        }
    }
}

void AABBManager::postBroadPhase()
{
    // 当前集合 - 上一帧集合 = created overlaps。
    // 上一帧集合 - 当前集合 = destroyed overlaps。
    // created overlap 下一步进入 filter，destroyed overlap 下一步会产生 LOST。
    mCreatedOverlaps.clear();
    mDestroyedOverlaps.clear();
    std::set_difference(mPairs.begin(), mPairs.end(), mPreviousPairs.begin(), mPreviousPairs.end(),
                        std::back_inserter(mCreatedOverlaps));
    std::set_difference(mPreviousPairs.begin(), mPreviousPairs.end(), mPairs.begin(), mPairs.end(),
                        std::back_inserter(mDestroyedOverlaps));
}
}
