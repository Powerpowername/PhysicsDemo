# PhysXBone 架构说明

你现在看到的代码不是把 PhysX 的所有类堆在一起，而是把一帧碰撞拆成七层。每层只回答一个问题。

```text
main.cpp
  应用层：创建 actor，设置 filterShader 和 onContact
      ↓
NpScene
  public facade：管理 simulate/fetchResults 生命周期
      ↓
Sc::Scene
  场景编排：先推进时间，再安排一帧的 collideStep 和 advanceStep
      ├──────────────→ integrateBodies
      │                 gravity + elapsedTime → 当前 pose
      ├──────────────→ Bp::AABBManager
      │                 宽相：pose → AABB → candidate pairs
      │
      └──────────────→ Sc::NPhaseCore
                        过滤：candidate pair → ShapeInteraction
                            ↓
                        PxsContactManager
                        保存一对形状的窄相输入、缓存和输出
                            ↓
                        PxcDiscreteNarrowPhasePCM
                        分派：几何类型 → 具体接触函数
                            ↓
                        Gu::pcmContact...
                        几何：计算 contact point / normal / separation
```

`fetchResults()` 之后还有一条向上的报告路径。

```text
contact buffer
    ↓
processNarrowPhaseTouchEvents
    ↓  根据 oldTouch/newTouch 推导 FOUND、PERSISTS、LOST
Scene::mContactReports
    ↓
fetchResults → fireQueuedContactCallbacks → main.cpp::onContact
```

## 文件职责

| 文件 | 只负责什么 | 关键对象 |
| --- | --- | --- |
| `main.cpp` | 构造输入和观察输出 | `PxRigidActor`、`filterShader`、`onContact` |
| `PxGeometry.hpp` | 最小物理数据类型 | `PxVec3`、`PxTransform`、`PxShape`、`PxContactPoint` |
| `PxFiltering.hpp` | 过滤和回调类型 | `PxPairFlag`、`PxContactPair` |
| `NpScene.hpp/.cpp` | public 生命周期 | `NpScene::simulate/fetchResults` |
| `ScScene.hpp/.cpp` | 一帧流程编排 | `Sc::Scene::collideStep/advanceStep` |
| `ScNPhaseCore.hpp/.cpp` | overlap 过滤和 interaction 创建 | `NPhaseCore`、`ShapeInteraction` |
| `BpAABBManager.hpp/.cpp` | broadphase 候选 | `AABBManager`、`BroadPhasePair` |
| `PxcNpBatch.hpp/.cpp` | 窄相入口和几何分派 | `PxcNpWorkUnit`、`PxsContactManager`、`g_PCMContactMethodTable` |
| `GuPCMContactBoxBox.cpp` | PCM 缓存和轴对齐盒接触 | `PersistentContactManifold`、`pcmContactBoxBox` |

读代码时不要从 `PxsContactManager` 跳到 `GuPCMContactBoxBox.cpp`。正确顺序是应用输入、场景入口、宽相 pair、filter、窄相分派、几何函数、事件报告。

## 谁拥有谁

```text
NpScene
└── Sc::Scene mScene
    ├── vector<PxRigidActor*> mActors
    ├── Bp::AABBManager mAABBManager
    │   ├── mBoundsArray
    │   ├── mPreviousPairs
    │   └── mPairs
    ├── Sc::NPhaseCore mNPhaseCore
    │   ├── mNarrowPhasePairs       已存在的 pair
    │   └── mNewNarrowPhasePairs    本帧刚通过 filter 的 pair
    └── mContactReports
```

有两个重要的生命周期。

- actor 由 `main.cpp` 创建，`NpScene` 只保存它们的地址
- `ShapeInteraction` 由 filter 创建，里面的 `PxsContactManager::mCache` 跨帧保存 PCM 接触锚点

## 一帧的真实数据变化

下面用 `Box.y = 0.53` 做一个单步几何算例。当前 `main.cpp` 从 `y = 2.0` 释放 Box，积分到接近这个高度时会走同一套计算。

### 1. 应用给出 pose

```text
Ground center = (0, -0.5, 0)
Ground halfExtents = (2, 0.5, 2)
Box center = (0, 0.53, 0)
Box halfExtents = (0.5, 0.5, 0.5)
contactOffset = 0.02 for each shape
```

### 2. broadphase 计算 AABB

`Ground` 的 y 范围是。

```text
-0.5 - 0.5 - 0.02 = -1.02
-0.5 + 0.5 + 0.02 =  0.02
```

`Box` 的 y 范围是。

```text
0.53 - 0.5 - 0.02 = 0.01
0.53 + 0.5 + 0.02 = 1.05
```

两个 y AABB 在 `[0.01, 0.02]` 有重叠，x/z 也有重叠，所以 `mPairs` 得到 `Ground/Box`。

### 3. created overlap 进入 filter

第一帧里 `mPreviousPairs` 为空，所以 `Ground/Box` 出现在 `mCreatedOverlaps`。`Sc::NPhaseCore::runOverlapFilters` 调用 `filterShader`，它返回 `eDETECT_DISCRETE_CONTACT`，于是创建。

```text
mCreatedOverlaps
    Ground/Box
        ↓
runOverlapFilters
        ↓
ShapeInteraction
        ↓
mNewNarrowPhasePairs
```

`mCreatedOverlaps` 是 broadphase 的结果。`mNewNarrowPhasePairs` 是 filter 通过后创建的窄相状态。这两个容器不能混为一谈。

### 4. 第二趟窄相生成 contact

Ground 的真实顶面是 `y = 0`，Box 的真实底面是 `y = 0.53 - 0.5 = 0.03`。

```text
separation = Box bottom - Ground top
           = 0.03 - 0
           = 0.03 m
contactDist = 0.02 + 0.02 = 0.04 m
```

`0.03 <= 0.04`，所以 `Gu::pcmContactBoxBox` 生成接触点。这个 contact 仍然有正 separation，表示两个表面有 3 cm 间隙，只是已经进入 PhysX 的接触生成范围。

```text
contact point = (±0.5, 0, ±0.5)
normal       = (0, 1, 0)
separation   = 0.03
```

### 5. 事件状态

新 interaction 的 `mHasTouch` 初始是 `false`，刚生成的 contact buffer 非空，所以。

```text
oldTouch = false
newTouch = true
→ FOUND
```

报告先放进 `mContactReports`，下一行 `fetchResults()` 才调用 `onContact`。

## 为什么分成两趟窄相

已有 pair 和新 pair 的生命周期不同。

```text
本帧开始
  mNarrowPhasePairs       已有 pair，先检测
  mNewNarrowPhasePairs    还没有

broadphase + filter
  新 pair 创建到 mNewNarrowPhasePairs

advanceStep
  立即检测 mNewNarrowPhasePairs
  merge 到 mNarrowPhasePairs
```

如果不做第二趟，新进入的 `Ground/Box` 要等到下一帧才有 contact，`FOUND` 会晚一帧出现。真实 PhysX 对应的函数是 `Sc::Scene::secondPassNarrowPhase` 和 `PxsNphaseImplementationContext::secondPassUpdateContactManager`。

### 第 33 帧不会把同一个 pair 算两次

假设第 32 帧结束时状态是。

```text
mNarrowPhasePairs    = { Ground/Box }
mNewNarrowPhasePairs = { }
```

第 33 帧先执行。

```cpp
processContactManagers(mNPhaseCore.mNarrowPhasePairs);
```

这一次只处理 `Ground/Box` 一次。随后 broadphase 发现它仍然是当前 AABB pair，所以。

```text
mCreatedOverlaps   = { }
mDestroyedOverlaps = { }
mNewNarrowPhasePairs = { }
```

因此后面的。

```cpp
processContactManagers(mNPhaseCore.mNewNarrowPhasePairs);
```

循环次数为零。第 33 帧的旧 pair 只做了一次窄相、一次宽相，没有再次窄相。

### 为什么已有 manager 可以先做窄相

已有 manager 的窄相读取当前 actor 的 `globalPose` 和 PCM cache。它不读取当前帧的 AABB 结果。`integrateBodies` 完成后，已有 manager 就可以使用当前 pose 重新生成当前帧 contact。

真实 PhysX 会把下面两类工作放入 task graph，让它们重叠执行。

```text
任务 A  已有 manager 的窄相
任务 B  当前帧 dirty shape、AABB 和 broadphase
```

任务 B 完成后，只有新创建的 manager 需要进入第二批窄相。已有 pair 不会在第二批重新处理。

### 先宽相再统一窄相也能成立

一个同步教学实现可以改成下面的顺序。

```text
integrate
    ↓
当前帧 broadphase
    ↓
filter 并创建新 manager
    ↓
遍历当前所有 manager，统一做一次窄相
```

这种写法更容易阅读，也可以得到正确的碰撞结果。PhysX 保留当前的分批方式，主要为了让已有 manager 的窄相不必等待 broadphase 完成。PhysXBone 保留这个结构，是为了帮助你把源码中的任务调度和 pair 生命周期对应起来。

## 这套架构和真实 PhysX 的对应

| PhysXBone | 真实 PhysX 入口 |
| --- | --- |
| `NpScene::simulate` | `physx/src/NpScene.cpp` 的 `NpScene::simulate` / `simulateOrCollide` |
| `Sc::Scene::simulate` | `simulationcontroller/src/ScPipeline.cpp` 的 `Sc::Scene::simulate` |
| `Sc::Scene::collideStep` | `ScPipeline.cpp` 的 `collideStep`、`rigidBodyNarrowPhase` |
| `AABBManager` | `lowlevelaabb/src/BpAABBManager.cpp`、`BpBroadPhaseABP.cpp` |
| `NPhaseCore` | `simulationcontroller/src/ScFiltering.cpp`、`ScNPhaseCore.cpp` |
| `PxcDiscreteNarrowPhasePCM` | `lowlevel/common/src/pipeline/PxcNpBatch.cpp` |
| `g_PCMContactMethodTable` | `lowlevel/common/src/pipeline/PxcContactMethodImpl.cpp` |
| `pcmContactBoxBox` | `geomutils/src/pcm/GuPCMContactBoxBox.cpp` |
| `fetchResults` | `physx/src/NpSceneFetchResults.cpp` |

## 当前边界

`Sc::Scene::integrateBodies` 在碰撞阶段前做最小的线性时间推进。它让 `elapsedTime` 真正改变动态 actor 的 pose，但不负责接触后的速度修正。

这次拆分改善的是阅读边界，不是把 PhysX 的全部实现复制过来。PhysXBone 仍然明确省略。

- solver、contact preparation、island、冲量响应和 active actor 写回
- 旋转盒、capsule、convex、mesh、heightfield
- trigger、CCD、sleep、filter data 和完整 pair filtering
- SIMD、压缩 contact stream、并行 task graph 和 GPU pipeline
- 一个 actor 挂多个 shape 的真实对象层次

所以读到 `contactBuffer` 和 `onContact` 时，碰撞检测教学链已经结束。不要继续在这个骨架里寻找 `DyDynamics`，它不在这里。
