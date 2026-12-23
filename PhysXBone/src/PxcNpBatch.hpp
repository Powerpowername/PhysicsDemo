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
// 省去接触流的压缩与解压，点直接保留世界坐标。
using PxContactBuffer = std::vector<PxContactPoint>;

namespace Gu
{
struct PersistentContact
{
    PxVec3 mLocalPointA, mLocalPointB;
    float separation;
};

struct PersistentContactManifold
{
    std::vector<PersistentContact> mContactPoints;
    PxVec3 mRelativeTransform;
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
    const PxRigidActor* actor0;
    const PxRigidActor* actor1;
};

struct PxsContactManagerOutput
{
    PxContactBuffer contactPoints;
};

struct PxsContactManager
{
    PxcNpWorkUnit mWorkUnit;
    Gu::PersistentContactManifold mCache;
    PxsContactManagerOutput mOutput;
};

void PxcDiscreteNarrowPhasePCM(const PxcNpWorkUnit& input, Gu::PersistentContactManifold& cache,
                               PxsContactManagerOutput& output);
}
