// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2008-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// PhysXBone 教学改写，保留 PhysX 5.13 CPU 离散碰撞路径，简化类型和实现。

#pragma once

#include <variant>

namespace physx
{
// PhysX 里的 PxVec3 是最常见的跨模块值类型。
// 这里保留 x/y/z、下标访问、加减、缩放和点积，刚好够本例的 AABB
// 和窄相公式使用。真实 SDK 还提供 SIMD 版本、长度、归一化等更多运算。
struct PxVec3
{
    float x = 0, y = 0, z = 0;

    float& operator[](int i) { return i == 0 ? x : (i == 1 ? y : z); }
    float operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }

    PxVec3 operator+(PxVec3 v) const { return {x + v.x, y + v.y, z + v.z}; }
    PxVec3 operator-(PxVec3 v) const { return {x - v.x, y - v.y, z - v.z}; }
    PxVec3 operator*(float s) const { return {x * s, y * s, z * s}; }
    float dot(PxVec3 v) const { return x * v.x + y * v.y + z * v.z; }
};

// 只保留平移，所有盒子的局部轴与世界轴一致。
// 真实 PxTransform 还包含四元数 q。旋转会影响 AABB 计算和盒-盒窄相，
// 所以本骨架明确把它排除，让你先看清位置如何沿碰撞管线传递。
struct PxTransform
{
    PxVec3 p;
};

struct PxBounds3
{
    PxVec3 minimum, maximum;
};

struct PxSphereGeometry { float radius; };
struct PxBoxGeometry { PxVec3 halfExtents; };

// 几何类型是窄相分派的索引。
// 真实 PhysX 的枚举还包含 capsule、convex mesh、triangle mesh 等类型。
struct PxGeometryType
{
    enum Enum { eSPHERE, eBOX, eGEOMETRY_COUNT };
};

struct PxShape
{
    // 为了让示例保持小，一个 shape 直接保存一种几何。
    // 真实 PxShape 还引用 PxMaterial，并由 PxRigidActor 通过 getShapes() 管理。
    std::variant<PxSphereGeometry, PxBoxGeometry> geometry;

    // 接触偏移是“提前生成接触”的距离范围，不是穿透深度。
    // 两个 shape 的 contactOffset 会在窄相中相加。
    float contactOffset = 0.02f;

    PxGeometryType::Enum getGeometryType() const
    {
        return std::holds_alternative<PxSphereGeometry>(geometry)
            ? PxGeometryType::eSPHERE : PxGeometryType::eBOX;
    }
};

struct PxActorType
{
    enum Enum { eRIGID_STATIC, eRIGID_DYNAMIC };
};

struct PxRigidActor
{
    // PhysXBone 让一个 actor 直接内嵌一个 shape，真实 PhysX 则通过 shape
    // interaction 把 actor、shape 和内部 simulation 对象连接起来。
    const char* name;
    PxActorType::Enum type;
    PxShape shape;
    PxTransform globalPose;
    // 最小动力学状态。PhysXBone 只用线速度演示时间步如何推进 pose，
    // 暂不加入角速度、质量、力和 solver。
    PxVec3 linearVelocity{};
};

struct PxContactPoint
{
    PxVec3 point;
    // 约定法线从 shape1 指向 shape0。后续 solver 会使用这个方向建立约束。
    // 本骨架只生成检测结果，不执行 solver。
    PxVec3 normal;
    // separation > 0 表示两表面还有间隙，separation < 0 表示已经穿透。
    float separation;
};
}
