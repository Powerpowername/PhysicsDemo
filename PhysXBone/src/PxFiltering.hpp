// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2008-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// PhysXBone 教学改写，保留 PhysX 5.13 CPU 离散碰撞路径，简化类型和实现。

#pragma once

#include "PxGeometry.hpp"

namespace physx
{
// filterShader 给一对候选 shape 写入 pair flags。
// 这些位分别控制离散检测、状态通知和 contact point 是否复制到回调。
struct PxPairFlag
{
    enum Enum
    {
        eNOTIFY_TOUCH_FOUND      = 1 << 2,
        eNOTIFY_TOUCH_PERSISTS   = 1 << 3,
        eNOTIFY_TOUCH_LOST       = 1 << 4,
        eNOTIFY_CONTACT_POINTS   = 1 << 9,
        eDETECT_DISCRETE_CONTACT = 1 << 10
    };
};

using PxPairFlags = unsigned;

struct PxFilterFlag
{
    enum Enum { eDEFAULT, eSUPPRESS = 1 << 1 };
};

using PxSimulationFilterShader = PxFilterFlag::Enum (*)(const PxRigidActor&, const PxRigidActor&,
                                                        PxPairFlags&);

// 为了保持示例小，回调一次只收到一个 actor pair 和一个状态事件。
// 真实 PhysX 将 PxContactPair 和 PxContactPairHeader 分开组织。
struct PxContactPair
{
    const PxRigidActor* actors[2];
    PxPairFlags events;
    PxContactBuffer contacts;
};

struct PxSimulationEventCallback
{
    void (*onContact)(const PxContactPair&);
};
}
