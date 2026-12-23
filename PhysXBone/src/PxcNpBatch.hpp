// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2008-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// PhysXBone 教学改写，保留 PhysX 5.13 CPU 离散碰撞路径，简化类型和实现。

#pragma once

#include "PxGeometry.hpp"
#include <vector>

namespace physx
{
// 真实 PhysX 会把接触点写入压缩 contact stream，再由 contact preparation
// 读取。为了方便调试，这里直接用 vector 保存世界坐标接触点。
using PxContactBuffer = std::vector<PxContactPoint>;

namespace Gu
{
struct PersistentContact
{
    // PCM manifold 保存的是两个 shape 上的局部锚点。
    // 下一帧用新的相对位姿把它们重新投影，决定能否复用上一帧的接触。
    PxVec3 mLocalPointA, mLocalPointB;
    float separation;
};

struct PersistentContactManifold
{
    // 一个平面接触通常会有多个点。保留这些点可以减少每一帧重新做几何
    // 接触生成的工作，这就是 Persistent Contact Manifold 的核心目的。
    std::vector<PersistentContact> mContactPoints;
    // 上一次生成 manifold 时 shape0 相对 shape1 的位置。
    PxVec3 mRelativeTransform;
    // 以 shape1 局部坐标保存的接触法线。本例没有旋转，所以它也等于世界轴。
    PxVec3 mLocalNormal;

    bool refreshContactPoints(PxVec3 aToB, float projectBreakingThreshold);
    bool invalidate_BoxConvex(PxVec3 aToB, PxVec3 extentSum, float minMargin) const;
    void addManifoldContactsToContactBuffer(PxContactBuffer& contacts, PxVec3 positionB,
                                            float contactDist) const;
};

void pcmContactBoxBox(const PxRigidActor& shape0, const PxRigidActor& shape1,
                      float contactDist, PersistentContactManifold& manifold, PxContactBuffer& contacts);
}

struct PxcNpWorkUnit
{
    // 真实 PxcNpWorkUnit 还带 transform cache、材质和状态位。
    // 这里保留窄相真正需要的两个 actor 指针。
    const PxRigidActor* actor0;
    const PxRigidActor* actor1;
};

struct PxsContactManagerOutput
{
    // 窄相的输出。空表示当前没有几何接触。
    PxContactBuffer contactPoints;
};

struct PxsContactManager
{
    // 一个持久化 contact manager 对应一对形状。
    // mCache 跨帧保留，mOutput 每帧重新生成。
    PxcNpWorkUnit mWorkUnit;
    Gu::PersistentContactManifold mCache;
    PxsContactManagerOutput mOutput;
};

void PxcDiscreteNarrowPhasePCM(const PxcNpWorkUnit& input, Gu::PersistentContactManifold& cache,
                               PxsContactManagerOutput& output);
}
