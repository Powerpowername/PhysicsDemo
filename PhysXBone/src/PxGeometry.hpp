// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2008-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// PhysXBone 教学改写，保留 PhysX 5.13 CPU 离散碰撞路径，简化类型和实现。

#pragma once

#include <variant>

namespace physx
{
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

// 只允许平移，所有盒子的局部轴与世界轴一致。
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

struct PxGeometryType
{
    enum Enum { eSPHERE, eBOX, eGEOMETRY_COUNT };
};

struct PxShape
{
    std::variant<PxSphereGeometry, PxBoxGeometry> geometry;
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
    const char* name;
    PxActorType::Enum type;
    PxShape shape;
    PxTransform globalPose;
};

struct PxContactPoint
{
    PxVec3 point;
    PxVec3 normal;  // 从 shape1 指向 shape0
    float separation;
};
}
