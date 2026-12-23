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
    // 这里的 a 是 shape0，b 是 shape1。delta 因此决定了从 shape1 指向
    // shape0 的法线方向。
    const float radius0 = std::get<PxSphereGeometry>(a.shape.geometry).radius;
    const float radius1 = std::get<PxSphereGeometry>(b.shape.geometry).radius;
    const PxVec3 delta = a.globalPose.p - b.globalPose.p;
    const float distanceSq = delta.dot(delta);
    // contactDist 是两个 shape 的 contactOffset 之和。先用平方距离比较，
    // 可以避免为了“是否接触”而提前开平方。
    const float inflatedSum = radius0 + radius1 + contactDist;
    if (distanceSq >= inflatedSum * inflatedSum)
        return;

    // 球心重合时法向不唯一，沿用 GuPCMContactSphereSphere.cpp 的 +X。
    const float distance = std::sqrt(distanceSq);
    // 这是真实表面间距。它和 contactDist 是不同概念，只有 separation < 0
    // 才表示两个球已经互相穿透。
    const float separation = distance - (radius0 + radius1);
    const PxVec3 normal = distance <= 1e-5f ? PxVec3{1, 0, 0} : delta * (1.0f / distance);
    contacts.push_back({b.globalPose.p + normal * radius1, normal, separation});
}

static void pcmContactSphereBox(const PxRigidActor& sphere, const PxRigidActor& box, float contactDist,
                                PersistentContactManifold&, PxContactBuffer& contacts)
{
    // 这个函数要求第一个参数是球，第二个参数是盒。公共分派函数会在
    // 几何类型顺序不对时交换指针，最后再把法线翻回 interaction 顺序。
    const float radius = std::get<PxSphereGeometry>(sphere.shape.geometry).radius;
    const PxVec3 extents = std::get<PxBoxGeometry>(box.shape.geometry).halfExtents;
    // 本例盒子没有旋转，所以减去盒中心就完成了 world → box local。
    // 真实 PhysX 还会用 transformInv 处理盒子的旋转。
    const PxVec3 center = sphere.globalPose.p - box.globalPose.p;
    PxVec3 closest;
    for (int i = 0; i < 3; ++i)
        closest[i] = std::clamp(center[i], -extents[i], extents[i]);

    // closest 是盒子上离球心最近的点。delta 是球心到这个点的向量。
    const PxVec3 delta = center - closest;
    const float distanceSq = delta.dot(delta);
    const float inflatedSum = radius + contactDist;
    if (distanceSq >= inflatedSum * inflatedSum)
        return;
    if (distanceSq > 0)
    {
        // 球心在盒外，法线就是最近点方向，接触点取盒面上的 closest。
        const float distance = std::sqrt(distanceSq);
        contacts.push_back({box.globalPose.p + closest, delta * (1.0f / distance), distance - radius});
        return;
    }

    // 球心在盒内或表面，clamp 得到球心本身，无法由 delta 得到法线。
    // 改用离球心最近的盒面确定推出方向。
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

// 真实 PxcContactMethodImpl.cpp 用几何类型二维表选择接触函数。
// 这里的表只实现 sphere/box 两种类型，nullptr 表示没有对应的组合入口。
using PxcContactMethod = decltype(&Gu::pcmContactBoxBox);
static constexpr PxcContactMethod g_PCMContactMethodTable[][PxGeometryType::eGEOMETRY_COUNT] = {
    {Gu::pcmContactSphereSphere, Gu::pcmContactSphereBox},
    {nullptr,                    Gu::pcmContactBoxBox}
};

void PxcDiscreteNarrowPhasePCM(const PxcNpWorkUnit& input, Gu::PersistentContactManifold& cache,
                               PxsContactManagerOutput& output)
{
    // 这是窄相的统一入口。它不关心 actor 是从 broadphase 还是第二趟
    // narrowphase 进来的，只处理一对已经通过 filter 的 shape。
    const auto* shape0 = input.actor0;
    const auto* shape1 = input.actor1;
    // 让方法表只需要实现一种方向，例如 sphere-box，而不是同时实现
    // sphere-box 和 box-sphere 两套算法。
    const bool flip = shape1->shape.getGeometryType() < shape0->shape.getGeometryType();
    if (flip)
        std::swap(shape0, shape1);

    const auto type0 = shape0->shape.getGeometryType();
    const auto type1 = shape1->shape.getGeometryType();
    // contactOffset 在窄相再次合并。宽相扩张 AABB 只用于筛选候选，不能
    // 直接拿 AABB 的交叠当成几何接触。
    const float contactDist = shape0->shape.contactOffset + shape1->shape.contactOffset;

    // 输出只代表当前帧，所以先清掉。cache 不能清，它保存 PCM manifold
    // 用来复用上一帧的接触锚点。
    PxContactBuffer& contactBuffer = output.contactPoints;
    contactBuffer.clear();
    const PxcContactMethod conMethod = g_PCMContactMethodTable[type0][type1];
    conMethod(*shape0, *shape1, contactDist, cache, contactBuffer);

    // 几何函数内部可能使用了交换后的 shape 顺序。翻转法线后，输出重新
    // 遵循 shape1 → shape0 的公共约定，世界接触点本身不需要改变。
    if (flip)
        for (auto& contact : contactBuffer)
            contact.normal = contact.normal * -1.0f;
}
}
