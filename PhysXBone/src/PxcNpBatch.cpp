// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2008-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// PhysXBone 教学改写，保留 PhysX 5.13 CPU 离散碰撞路径，简化类型和实现。

#include "PxcNpBatch.hpp"
#include <algorithm>
#include <cmath>

namespace physx
{
namespace Gu
{
// 球相关的 PCM 方法每次只产生一个点，原版也不需要持久流形。
static void pcmContactSphereSphere(const PxRigidActor& a, const PxRigidActor& b, float contactDist,
                                   PersistentContactManifold&, PxContactBuffer& contacts)
{
    const float radius0 = std::get<PxSphereGeometry>(a.shape.geometry).radius;
    const float radius1 = std::get<PxSphereGeometry>(b.shape.geometry).radius;
    const PxVec3 delta = a.globalPose.p - b.globalPose.p;
    const float distanceSq = delta.dot(delta);
    const float inflatedSum = radius0 + radius1 + contactDist;
    if (distanceSq >= inflatedSum * inflatedSum)
        return;

    // 球心重合时法向不唯一，沿用 GuPCMContactSphereSphere.cpp 的 +X。
    const float distance = std::sqrt(distanceSq);
    const float separation = distance - (radius0 + radius1);
    const PxVec3 normal = distance <= 1e-5f ? PxVec3{1, 0, 0} : delta * (1.0f / distance);
    contacts.push_back({b.globalPose.p + normal * radius1, normal, separation});
}

static void pcmContactSphereBox(const PxRigidActor& sphere, const PxRigidActor& box, float contactDist,
                                PersistentContactManifold&, PxContactBuffer& contacts)
{
    const float radius = std::get<PxSphereGeometry>(sphere.shape.geometry).radius;
    const PxVec3 extents = std::get<PxBoxGeometry>(box.shape.geometry).halfExtents;
    const PxVec3 center = sphere.globalPose.p - box.globalPose.p;
    PxVec3 closest;
    for (int i = 0; i < 3; ++i)
        closest[i] = std::clamp(center[i], -extents[i], extents[i]);

    const PxVec3 delta = center - closest;
    const float distanceSq = delta.dot(delta);
    const float inflatedSum = radius + contactDist;
    if (distanceSq >= inflatedSum * inflatedSum)
        return;
    if (distanceSq > 0)
    {
        const float distance = std::sqrt(distanceSq);
        contacts.push_back({box.globalPose.p + closest, delta * (1.0f / distance), distance - radius});
        return;
    }

    // 球心在盒内或表面，clamp 得到球心本身。改用最近的面确定推出方向。
    const PxVec3 gap{extents.x - std::abs(center.x), extents.y - std::abs(center.y),
                     extents.z - std::abs(center.z)};
    int axis = gap.x <= gap.y ? 0 : 1;
    if (gap.z <= gap[axis])
        axis = 2;
    PxVec3 normal;
    normal[axis] = center[axis] < 0 ? -1.0f : 1.0f;
    contacts.push_back({sphere.globalPose.p + normal * gap[axis], normal, -gap[axis] - radius});
}
}

// PxcContactMethodImpl.cpp 只填上三角，每种形状组合只需要一个算法。
using PxcContactMethod = decltype(&Gu::pcmContactBoxBox);
static constexpr PxcContactMethod g_PCMContactMethodTable[][PxGeometryType::eGEOMETRY_COUNT] = {
    {Gu::pcmContactSphereSphere, Gu::pcmContactSphereBox},
    {nullptr,                    Gu::pcmContactBoxBox}
};

void PxcDiscreteNarrowPhasePCM(const PxcNpWorkUnit& input, Gu::PersistentContactManifold& cache,
                               PxsContactManagerOutput& output)
{
    const auto* shape0 = input.actor0;
    const auto* shape1 = input.actor1;
    const bool flip = shape1->shape.getGeometryType() < shape0->shape.getGeometryType();
    if (flip)
        std::swap(shape0, shape1);

    const auto type0 = shape0->shape.getGeometryType();
    const auto type1 = shape1->shape.getGeometryType();
    const float contactDist = shape0->shape.contactOffset + shape1->shape.contactOffset;

    // 清掉本帧输出，保留跨帧的 cache。
    PxContactBuffer& contactBuffer = output.contactPoints;
    contactBuffer.clear();
    const PxcContactMethod conMethod = g_PCMContactMethodTable[type0][type1];
    conMethod(*shape0, *shape1, contactDist, cache, contactBuffer);

    // flipContacts 将法线恢复到 interaction 的顺序，点的世界坐标不变。
    if (flip)
        for (auto& contact : contactBuffer)
            contact.normal = contact.normal * -1.0f;
}
}
