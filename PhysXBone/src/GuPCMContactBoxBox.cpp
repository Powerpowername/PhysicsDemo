// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2008-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// PhysXBone 教学改写，保留 PhysX 5.13 CPU 离散碰撞路径，简化类型和实现。

#include "PxcNpBatch.hpp"
#include <algorithm>
#include <cmath>

namespace physx::Gu
{
static float CalculatePCMBoxMargin(PxVec3 extents)
{
    // GuVecBox.h 中 BOX_MARGIN_RATIO = 0.15，长度标度取 1 m。
    return 0.15f * std::min({extents.x, extents.y, extents.z, 1.0f});
}

bool PersistentContactManifold::refreshContactPoints(PxVec3 aToB, float projectBreakingThreshold)
{
    for (auto& point : mContactPoints)
    {
        // 在 B 的局部坐标系中重新比较两个锚点。法向分量是新间距。
        const PxVec3 delta = aToB + point.mLocalPointA - point.mLocalPointB;
        point.separation = delta.dot(mLocalNormal);
        const PxVec3 tangent = delta - mLocalNormal * point.separation;
        if (tangent.dot(tangent) > projectBreakingThreshold * projectBreakingThreshold)
            return false;
    }
    return true;
}

bool PersistentContactManifold::invalidate_BoxConvex(PxVec3 aToB, PxVec3 extentSum, float minMargin) const
{
    // 只复用完整的面接触。边角的法线可能随很小的位移而改变。
    if (mContactPoints.size() != 4)
        return true;

    // 即使只滑动一点，也可能刚好越过盒边。此时必须重算最近点距离。
    for (int i = 0; i < 3; ++i)
        if (mLocalNormal[i] == 0 && std::abs(aToB[i]) >= extentSum[i])
            return true;

    const PxVec3 delta = aToB - mRelativeTransform;
    const float travel = std::max({std::abs(delta.x), std::abs(delta.y), std::abs(delta.z)});
    return travel > 0.375f * minMargin; // invalidateThresholds[4]
}

void PersistentContactManifold::addManifoldContactsToContactBuffer(PxContactBuffer& contacts,
                                                                   PxVec3 positionB, float contactDist) const
{
    for (const auto& point : mContactPoints)
    {
        if (point.separation <= contactDist)
            contacts.push_back({positionB + point.mLocalPointB, mLocalNormal, point.separation});
    }
}

static void calculateContacts(PxVec3 lower, PxVec3 upper, int axis, float separation,
                              PersistentContactManifold& manifold)
{
    // 在另外两条轴上沿矩形绕一圈。退化成线段或点时只存不同的顶点。
    const int u = (axis + 1) % 3;
    const int v = (axis + 2) % 3;
    auto addContact = [&](float coordU, float coordV)
    {
        PxVec3 pointB = upper;
        pointB[u] = coordU;
        pointB[v] = coordV;
        const PxVec3 pointA = pointB + manifold.mLocalNormal * separation - manifold.mRelativeTransform;
        manifold.mContactPoints.push_back({pointA, pointB, separation});
    };

    addContact(upper[u], upper[v]);
    if (lower[u] != upper[u])
        addContact(lower[u], upper[v]);
    if (lower[v] != upper[v])
    {
        addContact(lower[u], lower[v]);
        if (lower[u] != upper[u])
            addContact(upper[u], lower[v]);
    }
}

static void doBoxBoxGenerateContacts(PxVec3 aToB, PxVec3 extentA, PxVec3 extentB,
                                     float contactDist, PersistentContactManifold& manifold)
{
    // 轴对齐时，两个盒子的分离轴只剩 X、Y、Z。所有计算都在 B 的局部空间。
    PxVec3 gap;
    PxVec3 closestDelta;
    int axis = 0;
    int separatedAxes = 0;
    for (int i = 0; i < 3; ++i)
    {
        gap[i] = std::abs(aToB[i]) - (extentA[i] + extentB[i]);
        if (gap[i] > gap[axis])
            axis = i;
        if (gap[i] > 0)
        {
            closestDelta[i] = std::copysign(gap[i], aToB[i]);
            ++separatedAxes;
        }
    }

    // 有间隙时用最近点距离，避免把对角线上的 AABB 重叠误判为接触。
    // 已穿透时选穿透最浅的轴，沿它将 A 推出 B。
    float separation = gap[axis];
    PxVec3 normal;
    if (separatedAxes >= 2)
    {
        separation = std::sqrt(closestDelta.dot(closestDelta));
        if (separation > contactDist)
            return;
        normal = closestDelta * (1.0f / separation);

        // 两个轴都分离时，接触是两个角点之间的最近点，不能按面接触
        // 的矩形交集处理。
        PxVec3 pointB;
        PxVec3 pointAInB;
        for (int i = 0; i < 3; ++i)
        {
            pointB[i] = std::clamp(aToB[i], -extentB[i], extentB[i]);
            pointAInB[i] = std::clamp(pointB[i], aToB[i] - extentA[i],
                                      aToB[i] + extentA[i]);
        }
        manifold.mLocalNormal = normal;
        manifold.mContactPoints.push_back({pointAInB - aToB, pointB, separation});
        return;
    }

    // 只有一条轴分离时仍是两个平行面的接近，保持面上的 contact manifold。
    if (separatedAxes == 1)
        separation = gap[axis];
    normal[axis] = aToB[axis] < 0 ? -1.0f : 1.0f;

    // 法线方向取 B 的表面，切向取两盒投影的交集。矩形、线段、点分别给出 4、2、1 个点。
    PxVec3 lower, upper;
    for (int i = 0; i < 3; ++i)
    {
        if (normal[i] != 0)
            lower[i] = upper[i] = std::copysign(extentB[i], normal[i]);
        else
        {
            lower[i] = std::max(-extentB[i], aToB[i] - extentA[i]);
            upper[i] = std::min(extentB[i], aToB[i] + extentA[i]);
        }
    }

    manifold.mLocalNormal = normal;
    calculateContacts(lower, upper, axis, separation, manifold);
}

void pcmContactBoxBox(const PxRigidActor& shape0, const PxRigidActor& shape1, float contactDist,
                      PersistentContactManifold& manifold, PxContactBuffer& contacts)
{
    const PxVec3 extents0 = std::get<PxBoxGeometry>(shape0.shape.geometry).halfExtents;
    const PxVec3 extents1 = std::get<PxBoxGeometry>(shape1.shape.geometry).halfExtents;
    const PxVec3 aToB = shape0.globalPose.p - shape1.globalPose.p;
    const float minMargin = std::min(CalculatePCMBoxMargin(extents0), CalculatePCMBoxMargin(extents1));

    const bool valid = manifold.refreshContactPoints(aToB, 0.8f * minMargin);
    if (!valid || manifold.invalidate_BoxConvex(aToB, extents0 + extents1, minMargin))
    {
        manifold.mContactPoints.clear();
        manifold.mRelativeTransform = aToB;
        doBoxBoxGenerateContacts(aToB, extents0, extents1, contactDist, manifold);
    }
    manifold.addManifoldContactsToContactBuffer(contacts, shape1.globalPose.p, contactDist);
}
}
