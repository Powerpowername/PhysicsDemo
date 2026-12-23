// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2008-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// PhysXBone 教学改写，保留 PhysX 5.13 CPU 离散碰撞路径，简化类型和实现。

#pragma once

#include "PxGeometry.hpp"
#include <set>
#include <tuple>
#include <vector>

namespace physx::Bp
{
// broadphase 只输出两个 volume 的稳定索引。它还没有接触点，也没有
// 通过 filter 的 ShapeInteraction。
struct BroadPhasePair
{
    std::size_t mVolA, mVolB;

    bool operator<(const BroadPhasePair& other) const
    {
        return std::tie(mVolA, mVolB) < std::tie(other.mVolA, other.mVolB);
    }
};

class AABBManager
{
public:
    // 把 actor 的 shape 和 pose 转成当前帧的 bounds。
    void updateBPFirstPass(const std::vector<const PxRigidActor*>& actors);

    // 根据当前 bounds 计算 AABB 候选集合。
    void updateBPSecondPass(const std::vector<const PxRigidActor*>& actors);

    // 把当前集合和上一帧集合做差分。
    void postBroadPhase();

    // 新进入和离开 AABB 的 pair，供 Sc::Scene 后续处理。
    std::vector<BroadPhasePair> mCreatedOverlaps;
    std::vector<BroadPhasePair> mDestroyedOverlaps;

private:
    std::vector<PxBounds3> mBoundsArray;
    std::set<BroadPhasePair> mPairs;
    std::set<BroadPhasePair> mPreviousPairs;
};
}
