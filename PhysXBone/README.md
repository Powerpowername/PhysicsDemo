# PhysXBone

这是一个可单步阅读的 CPU 离散刚体碰撞检测骨架。它按 PhysX 5.13 的名字组织代码，把 `simulate → broadphase → filter → narrowphase → touch event → fetchResults` 这条路径压缩成几百行同步 C++。实现使用自己的小型数据结构，不链接 PhysX 库，也不包含 GPU、task graph、序列化或渲染代码。

## 运行

```sh
cmake -S . -B build
cmake --build build --target PhysXBone
./build/PhysXBone/PhysXBone
```

程序从高度 `2 m` 的位置释放动态 `Box`，每帧用 `1 / 60 s` 做一次最小的重力和线性位姿积分，然后打印 AABB 过滤、接触事件以及新的高度。旁边的 `Sphere` 用来展示 broadphase 的 AABB 候选不等于几何接触。这个骨架没有 solver，所以 `Box` 产生接触后仍会继续穿过 `Ground`，这段代码只演示时间推进如何让下一帧使用新的 pose。

## 架构说明

先读 [ARCHITECTURE.md](ARCHITECTURE.md)，它解释每个文件的职责、对象拥有关系，以及 `Ground / Box` 从 pose 到 contact point 的具体数值变化。

## 带读教程

完整的逐步阅读教程见 [READING_GUIDE.md](READING_GUIDE.md)。它包含调用链、调试断点、变量观察清单、真实 PhysX 源码对应位置和练习。

## 建议阅读顺序

1. `main.cpp` 创建三个 actor，设置 `filterShader` 和 `onContact`，然后调用 `scene.simulate(fixedStep)` 与 `scene.fetchResults()`。
2. `NpScene.cpp` 查看 `NpScene::simulate`，再到 `ScScene.cpp` 查看 `Sc::Scene::simulate`。前者管理 public 生命周期，后者编排 `collideStep` 和 `advanceStep`。
3. `BpAABBManager.cpp` 查看 `updateBPFirstPass`、`updateBPSecondPass` 和 `postBroadPhase`。这里把 shape 变成 AABB，并输出 `mCreatedOverlaps` / `mDestroyedOverlaps`。
4. `ScNPhaseCore.cpp` 查看 `NPhaseCore::runOverlapFilters` 和 `createShapeInteraction`。过滤通过后会建立 `ShapeInteraction` 与 `PxsContactManager`。
5. `PxcNpBatch.cpp` 查看 `PxcDiscreteNarrowPhasePCM`。它按 `PxGeometryType` 查 `g_PCMContactMethodTable`，再进入 `Gu::pcmContactSphereSphere`、`Gu::pcmContactSphereBox` 或 `Gu::pcmContactBoxBox`。
6. `GuPCMContactBoxBox.cpp` 查看 `PersistentContactManifold`、`refreshContactPoints` 和 `doBoxBoxGenerateContacts`。接触点写入简化的 `PxContactBuffer`。
7. 回到 `ScScene.cpp` 的 `processNarrowPhaseTouchEvents`，最后在 `NpScene.cpp` 的 `fetchResults` 中调用 `PxSimulationEventCallback::onContact`。

## 与 PhysX 源码的对照

本目录的函数名对应相邻 PhysX 源码中的这些入口。

| PhysXBone | PhysX 5.13 源码 |
| --- | --- |
| `NpScene::simulate` | `physx/source/physx/src/NpScene.cpp` 的 `NpScene::simulate` / `simulateOrCollide` |
| `Sc::Scene::simulate`、`collideStep` | `physx/source/simulationcontroller/src/ScPipeline.cpp` |
| `Bp::AABBManager` | `physx/source/lowlevelaabb/src/BpAABBManager.cpp` 与 `BpBroadPhaseABP.cpp` |
| `NPhaseCore::runOverlapFilters` | `physx/source/simulationcontroller/src/ScFiltering.cpp` 的 overlap filter |
| `PxcDiscreteNarrowPhasePCM` | `physx/source/lowlevel/common/src/pipeline/PxcNpBatch.cpp` |
| `g_PCMContactMethodTable` | `physx/source/lowlevel/common/src/pipeline/PxcContactMethodImpl.cpp` |
| `Gu::pcmContactSphereBox` | `physx/source/geomutils/src/pcm/GuPCMContactSphereBox.cpp` |
| `Gu::pcmContactBoxBox` | `physx/source/geomutils/src/pcm/GuPCMContactBoxBox.cpp` |
| `fetchResults` / `onContact` | `physx/source/physx/src/NpSceneFetchResults.cpp` 与 `Sc::Scene::fireQueuedContactCallbacks` |

## 有意保留的简化

- 只支持一个 actor 一个 shape，`PxRigidActor` 内嵌一个 `PxShape`。真实 PhysX 的 actor 可以挂多个 `PxShape`，回调传递的是 shape pair。
- 只支持 sphere 和轴对齐 box。没有旋转四元数、capsule、convex、mesh、heightfield 或 CCD。
- AABB broadphase 用排序后的简单扫描替代 ABP 的并行实现。
- `PxsContactManager` 保留跨帧 `PersistentContactManifold` 的概念，但省略 SIMD、contact stream 压缩、材质 patch 和完整缓存淘汰。
- `setContinuation` 任务依赖改成同步函数调用。真实 CPU 流程中已有 pair 的窄相和 broadphase 可以由 task graph 并行。
- `Sc::Scene::simulate` 包含最小的半隐式 Euler 线性积分，但没有 `DyContactPrep`、island、solver、冲量和 active actor 写回。因此接触不会产生反作用力，动态 `Box` 会穿过 `Ground`，它仍然是碰撞检测教学骨架，不是可替代 PhysX 的物理引擎。
- 只实现离散 contact filter 和 FOUND/PERSISTS/LOST 三种简化事件，没有 trigger、CCD filter、filter data、sleep、kill/suppress 的完整规则。

当你能从 `mCreatedOverlaps` 跟到 `PxContactBuffer`，再去读真实 PhysX 的 `ScPipeline.cpp` 和 `PxcNpBatch.cpp`，会看到同一条数据流，只是生产代码把它拆成了更多任务、缓存和并行分支。
