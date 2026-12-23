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
    // 真实 GuVecBox.h 用 BOX_MARGIN_RATIO 给 manifold 一个“可以复用”的
    // 位移尺度。这个教学版本固定使用 0.15，并以最短半边和 1 m 取较小值。
    return 0.15f * std::min({extents.x, extents.y, extents.z, 1.0f});
}

bool PersistentContactManifold::refreshContactPoints(PxVec3 aToB, float projectBreakingThreshold)
{
    for (auto& point : mContactPoints)
    {
        // mLocalPointA 和 mLocalPointB 都在 shape1 的局部坐标系表达。
        // aToB = poseA.p - poseB.p，所以把 A 的锚点平移到 B 的坐标系后，
        // 就可以和 B 的锚点比较。
        const PxVec3 delta = aToB + point.mLocalPointA - point.mLocalPointB;

        // 沿旧法线的投影是新的 separation。切向残差越大，说明接触点已经
        // 从原来的接触面滑走，不能继续复用。
        point.separation = delta.dot(mLocalNormal);
        const PxVec3 tangent = delta - mLocalNormal * point.separation;
        if (tangent.dot(tangent) > projectBreakingThreshold * projectBreakingThreshold)
            return false;
    }
    return true;
}

bool PersistentContactManifold::invalidate_BoxConvex(PxVec3 aToB, PxVec3 extentSum, float minMargin) const
{
    // 这里的简化实现只复用完整的四点面接触。真实 PCM 还会根据点数、
    // 旋转四元数和凸体半径使用更完整的 invalidate 阈值表。
    if (mContactPoints.size() != 4)
        return true;

    // 即使只滑动一点，也可能刚好越过盒边。切向投影失效时必须重新算
    // 最近点距离，否则 manifold 可能继续报告已经离开的旧接触。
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
    // 法线轴已经确定，另外两条轴上的 [lower, upper] 是两个盒子的投影
    // 交集。取这个矩形的四个角，就得到一个面接触的候选 manifold。
    // 如果交集退化成线段或点，只保留不重复的顶点。
    const int u = (axis + 1) % 3;
    const int v = (axis + 2) % 3;
    auto addContact = [&](float coordU, float coordV)
    {
        // pointB 在 shape1 的局部坐标中。沿法线反推 separation 后得到
        // shape0 上对应的局部锚点 pointA。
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
    // 轴对齐时，SAT 的候选分离轴只剩 X、Y、Z。所有计算都在 shape1
    // 的局部空间，aToB 是 shape0 中心相对 shape1 中心的位置。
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

    // AABB 可能在角部重叠，但两个盒子的真实表面仍有距离。记录有间隙的
    // 轴数量，两个或三个轴有 gap 时要走最近角点分支。
    float separation = gap[axis];
    PxVec3 normal;
    if (separatedAxes >= 2)
    {
        // 最近点距离是各分离轴 gap 的欧氏长度。它小于 contactDist 时才
        // 生成一个角-角接触点。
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

    // 只有一条轴分离，或者已经穿透时，使用最浅的轴作为法线，继续生成
    // 两个平行面投影的交集。穿透时 separation 为负，这正是接触约束要
    // 处理的位置误差。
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
    // 这是 GuPCMContactBoxBox.cpp 的教学版入口。先尝试刷新旧 manifold，
    // 只有接触点失效时才重新做几何生成。
    const PxVec3 extents0 = std::get<PxBoxGeometry>(shape0.shape.geometry).halfExtents;
    const PxVec3 extents1 = std::get<PxBoxGeometry>(shape1.shape.geometry).halfExtents;
    const PxVec3 aToB = shape0.globalPose.p - shape1.globalPose.p;
    const float minMargin = std::min(CalculatePCMBoxMargin(extents0), CalculatePCMBoxMargin(extents1));

    const bool valid = manifold.refreshContactPoints(aToB, 0.8f * minMargin);
    if (!valid || manifold.invalidate_BoxConvex(aToB, extents0 + extents1, minMargin))
    {
        // 重新生成前清除旧锚点，并记录这次生成时的相对位置。
        manifold.mContactPoints.clear();
        manifold.mRelativeTransform = aToB;
        doBoxBoxGenerateContacts(aToB, extents0, extents1, contactDist, manifold);
    }
    manifold.addManifoldContactsToContactBuffer(contacts, shape1.globalPose.p, contactDist);
}
}
