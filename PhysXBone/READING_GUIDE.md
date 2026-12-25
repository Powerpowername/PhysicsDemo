# PhysXBone 阅读指南

这份文档带你从一个最小例子读懂 PhysX 的 CPU 离散刚体碰撞检测。阅读目标是能够回答下面这句话。

> 一对形状从位姿进入场景后，怎样经过 AABB、过滤、窄相接触生成、接触状态和回调，最后回到应用代码。

PhysXBone 现在按职责拆成多个文件。先读 [ARCHITECTURE.md](ARCHITECTURE.md)，再按本教程逐个文件阅读。

PhysXBone 只保留这条碰撞检测主链，并加入了一个最小的重力和线性位姿积分。它没有实现求解器、旋转、CCD、GPU 和并行任务图。读懂这份代码以后，再去看真实 PhysX 的同名函数，会更容易区分主流程和工程细节。

---

## 1. 先建立一张总图

先记住这一条调用链。后面的每一节只解释其中一个箭头。

```text
main.cpp
  │
  ├─ scene.addActor(actor)
  ├─ scene.simulate(fixedStep)
  │    │
  │    └─ NpScene::simulate
  │         └─ Sc::Scene::simulate
  │              ├─ integrateBodies(elapsedTime)      先更新动态 actor 的 pose
  │              ├─ collideStep
  │              │    ├─ processContactManagers       已有 manager 的当前帧窄相
  │              │    ├─ AABBManager::updateBPFirstPass
  │              │    ├─ AABBManager::updateBPSecondPass
  │              │    ├─ AABBManager::postBroadPhase
  │              │    └─ NPhaseCore::runOverlapFilters
  │              │         └─ createShapeInteraction
  │              │
  │              └─ advanceStep
  │                   ├─ processContactManagers       新 pair 的第二趟窄相
  │                   ├─ processNarrowPhaseTouchEvents
  │                   └─ 删除离开 AABB 的 pair
  │
  └─ scene.fetchResults
       └─ Scene::fireQueuedContactCallbacks
            └─ PxSimulationEventCallback::onContact
```

在真实 PhysX 中，这条链由 `Cm::Task` 和多个任务对象连接起来。PhysXBone 把任务图改成了同步函数调用，顺序仍然保留了碰撞检测所需的依赖关系。

---

## 2. 准备阅读环境

在仓库根目录执行下面的命令。

```sh
cmake -S . -B build
cmake --build build --target PhysXBone
./build/PhysXBone/PhysXBone
```

你会看到类似下面的结果。

```text
frame = 0  Box.y(before simulate) = 2.000 m
  Box.y(after  simulate) = 1.997 m, velocity.y = -0.164 m/s

...

frame = 32  Box.y(before simulate) = 0.561 m
  onContact     Box / Ground  FOUND  points=4
  Box.y(after  simulate) = 0.471 m, velocity.y = -5.396 m/s
```

建议同时打开三个窗口。

- 一个窗口运行程序
- 一个窗口打开 `PhysXBone/src`
- 一个窗口打开真实 SDK 的 `physx/source`

真实 SDK 位于这个相邻目录。

```text
/home/a/Proj/PhysX/physx
```

如果使用编辑器，先把下面四个文件加入最近文件列表。

```text
PhysXBone/src/main.cpp
PhysXBone/src/NpScene.cpp
PhysXBone/src/ScScene.cpp
PhysXBone/src/BpAABBManager.cpp
PhysXBone/src/ScNPhaseCore.cpp
PhysXBone/src/PxcNpBatch.cpp
```

暂时不要从真实 PhysX 的 GPU、task、solver 和序列化目录开始。先跟完一对 shape。

---

## 3. 第一步，读 `main.cpp`

文件位置是 `PhysXBone/src/main.cpp`。

只看 `main()`，先不要看几何算法。这里创建了三个 actor。

```cpp
PxRigidActor ground{... PxActorType::eRIGID_STATIC ...};
PxRigidActor box{... PxActorType::eRIGID_DYNAMIC ...};
PxRigidActor sphere{... PxActorType::eRIGID_STATIC ...};
```

它们的作用如下。

| actor | 类型 | 作用 | 初始位置 |
| --- | --- | --- | --- |
| `Ground` | `eRIGID_STATIC` | 地面盒子 | `y = -0.5` |
| `Box` | `eRIGID_DYNAMIC` | 被检测的动态盒子 | `y = 2.0` |
| `Sphere` | `eRIGID_STATIC` | AABB 候选示例 | `(0.75, 0.30, 0.75)` |

注意，`PxRigidActor` 在 PhysXBone 里直接内嵌了一个 `PxShape`。真实 PhysX 允许一个 actor 挂多个 shape，所以这里的对象关系是教学简化。

接着看过滤器。

```cpp
pairFlags = PxPairFlag::eDETECT_DISCRETE_CONTACT
          | PxPairFlag::eNOTIFY_TOUCH_FOUND
          | PxPairFlag::eNOTIFY_TOUCH_PERSISTS
          | PxPairFlag::eNOTIFY_TOUCH_LOST
          | PxPairFlag::eNOTIFY_CONTACT_POINTS;
```

这段代码决定两件事。

1. 这对形状要不要做离散碰撞检测
2. 检测结果要不要产生接触事件和接触点

它没有打开 `eSOLVE_CONTACT`，因为 PhysXBone 没有实现 solver。真实 PhysX 中，`eCONTACT_DEFAULT` 同时包含 `eSOLVE_CONTACT` 和 `eDETECT_DISCRETE_CONTACT`。

再看循环。

```cpp
for (int frame = 0; frame < 50; ++frame)
{
    scene.simulate(fixedStep);
    scene.fetchResults();
}
```

这里有一个重要判断。

- `simulate()` 接收固定步长
- `Sc::Scene::integrateBodies` 用这个步长先更新动态 actor 的速度和 pose
- 后面的 AABB 和窄相都读取这个更新后的当前 pose
- 因为没有 solver，接触只会被报告，不会把盒子停住

读到这里时，先观察 `main.cpp` 打印的 `before simulate`、`after simulate` 和 `velocity.y`。下面的高度表是几何状态练习，不是当前 `main.cpp` 手动设置的一组高度。

| 高度 | 几何状态 | 预期事件 |
| --- | --- | --- |
| `0.56` | 离地，可能只有 AABB 候选 | 没有 `Ground / Box` 接触 |
| `0.53` | 进入 contact offset 范围 | `FOUND` |
| `0.51` | 仍然接触 | `PERSISTS` |
| `0.49` | 有少量穿透 | `PERSISTS`，分离量为负 |
| `0.56` | 离开 AABB | `LOST` |

---

## 4. 第二步，读 `NpScene::simulate`

打开 `PhysXBone/src/NpScene.cpp`，从 `NpScene::simulate` 开始。

```cpp
void NpScene::simulate(float elapsedTime)
{
    if (mResultsPending)
        throw std::logic_error(...);
    if (!std::isfinite(elapsedTime) || elapsedTime <= 0)
        throw std::invalid_argument(...);
    mResultsPending = true;
    mScene.simulate(elapsedTime, mFilterShader);
}
```

逐行理解。

### `mResultsPending`

它模仿真实 `PxScene` 的生命周期约束。

```text
simulate → 任务运行中 → fetchResults → 可以开始下一帧
```

连续调用两次 `simulate()` 会抛出异常。没有调用 `simulate()` 就调用 `fetchResults()` 也会抛出异常。

### `elapsedTime`

PhysX API 需要时间步。PhysXBone 检查这个值是正数且有限，然后把它交给场景入口。`Sc::Scene::integrateBodies` 用它执行半隐式 Euler 的最小积分。

```cpp
actor->linearVelocity = actor->linearVelocity + gravity * elapsedTime;
actor->globalPose.p = actor->globalPose.p + actor->linearVelocity * elapsedTime;
```

所以这一帧的流程是先产生新的当前 pose，再用这个 pose 计算 AABB 和 contact。这里没有 solver，接触点不会反过来修改速度。

### 对应真实源码

```text
physx/source/physx/src/NpScene.cpp
  NpScene::simulate
  NpScene::simulateOrCollide
```

真实代码在这里设置 simulation stage，禁止不安全的 API 访问，并启动任务管理器。你第一次读真实源码时，先只找 `mScene.simulate(...)` 和 `SimulationStage::eADVANCE`，先跳过错误检查和 GPU 分支。

---

## 5. 第三步，读 `Sc::Scene::simulate`

打开 `PhysXBone/src/ScScene.cpp`，查看 `Sc::Scene::simulate`。

```cpp
void Scene::simulate(float elapsedTime, PxSimulationFilterShader filterShader)
{
    integrateBodies(elapsedTime);
    collideStep(filterShader);
    advanceStep();
}
```

这两行是整个教学骨架的总开关。

### `collideStep`

它负责对已经有 manager 的 pair 做一次窄相，并根据本帧新计算的 AABB 找到新候选 pair。这里的“已有 pair”是已有的 manager 对象，不是上一帧的 contact 点。

### `advanceStep`

它负责对本帧 filter 后新注册的 pair 做一次窄相，更新接触状态，并排入回调。

这里的 `advanceStep` 名字来自 PhysX 的阶段命名。PhysXBone 没有实现真实的 `DyDynamics`、constraint preparation 和 solver，所以不要把它理解成“已经推进了刚体速度”。

### 对应真实源码

```text
physx/source/simulationcontroller/src/ScPipeline.cpp
  Sc::Scene::simulate
  Sc::Scene::collideStep
  Sc::Scene::rigidBodyNarrowPhase
  Sc::Scene::advanceStep
```

真实 PhysX 的 `collideStep` 会建立任务依赖。CPU 的已有 contact manager 和 broadphase 任务可能并行执行。PhysXBone 选择同步顺序，方便逐行跟踪。

---

## 6. 第四步，读 broadphase

打开 `PhysXBone/src/BpAABBManager.cpp`。

### 6.1 `updateBPFirstPass`

```cpp
mBoundsArray.clear();
for (const auto* actor : actors)
    mBoundsArray.push_back(Gu::computeBounds(actor->shape, actor->globalPose));
```

它把每个 shape 转成 AABB。

对于一个轴对齐盒，计算式是。

```text
minimum = position - halfExtents - contactOffset
maximum = position + halfExtents + contactOffset
```

对于球体，`halfExtents` 换成半径在三个轴上的复制值。

真实 PhysX 会通过 `ShapeSimBase::updateCached`、transform cache 和 bounds array 更新脏 shape。PhysXBone 每帧直接重算，这样你可以直接看到输入和输出。

### 6.2 `updateBPSecondPass`

这里用排序后的简单扫描代替真实 ABP broadphase。

它检查三件事。

1. X 轴 AABB 是否有交叠
2. Y 轴 AABB 是否有交叠
3. Z 轴 AABB 是否有交叠

三个轴都通过以后，pair 被放进 `mPairs`。

```cpp
mPairs.insert({std::min(a, b), std::max(a, b)});
```

这个 pair 只有两个 actor 的索引，它还不是接触点，也不是最终碰撞。

### 6.3 `postBroadPhase`

```cpp
std::set_difference(mPairs.begin(), mPairs.end(),
                    mPreviousPairs.begin(), mPreviousPairs.end(),
                    std::back_inserter(mCreatedOverlaps));
```

这里把当前帧和上一帧的 AABB 候选集合比较。这个比较只用于得到 created/destroyed overlap，不代表窄相结果被延迟到下一帧。

| 容器 | 含义 |
| --- | --- |
| `mPairs` | 当前帧的 AABB 候选 |
| `mPreviousPairs` | 上一帧的 AABB 候选 |
| `mCreatedOverlaps` | 本帧新进入 AABB 的 pair |
| `mDestroyedOverlaps` | 本帧离开 AABB 的 pair |

到这里为止，只能说两个 AABB 有重叠。球靠近盒角的例子会经过这里，但几何窄相可能不给出接触点。

### 对应真实源码

```text
physx/source/simulationcontroller/src/ScPipeline.cpp
  Sc::Scene::updateDirtyShapes
  Sc::Scene::broadPhase
  Sc::Scene::broadPhaseFirstPass
  Sc::Scene::updateBroadPhase
  Sc::Scene::postBroadPhase

physx/source/lowlevelaabb/src/BpAABBManager.cpp
physx/source/lowlevelaabb/src/BpBroadPhaseABP.cpp
```

真实 ABP 使用专门的数据结构寻找 AABB overlap。先不要试图读完整的 ABP 类。你只要确认它最后产生了 created pairs 和 deleted pairs。

---

## 7. 第五步，读 filter 和 interaction

打开 `PhysXBone/src/ScNPhaseCore.cpp`，看 `NPhaseCore::runOverlapFilters`。

```cpp
PxPairFlags pairFlags = 0;
if (filterShader(a, b, pairFlags) == PxFilterFlag::eSUPPRESS)
    return;
if (pairFlags & PxPairFlag::eDETECT_DISCRETE_CONTACT)
    createShapeInteraction(pair, a, b, pairFlags);
```

过滤器收到的是 AABB 候选 pair。它可以让 pair 结束，也可以让 pair 继续进入窄相。

### `createShapeInteraction`

```cpp
PxcNpWorkUnit unit{&a, &b};
if (a.type == PxActorType::eRIGID_STATIC)
    std::swap(unit.actor0, unit.actor1);

PxsContactManager manager{unit, {}, {}};
mNewNarrowPhasePairs.emplace(pair, ShapeInteraction{pairFlags, std::move(manager)});
```

这里出现了三个值得记住的对象。

| 对象 | 作用 |
| --- | --- |
| `PxcNpWorkUnit` | 把两个 shape 和本帧检测所需的信息放在一起 |
| `PxsContactManager` | 保存这对 shape 的窄相输出和跨帧缓存 |
| `ShapeInteraction` | 保存 pair flags、manager 和上一帧是否接触 |

真实 PhysX 会按照 solver 需要调整 shape 顺序，通常把静态体放在 pair 的后面。PhysXBone 保留了这个容易观察的规则。

### 对应真实源码

```text
physx/source/simulationcontroller/src/ScFiltering.cpp
  NPhaseCore::runOverlapFilters
  filterRbCollisionPairAllTests

physx/source/simulationcontroller/src/ScNPhaseCore.cpp
  NPhaseCore::createShapeInteraction
  shouldSwapBodies
```

真实 filter 还处理 filter data、trigger、kinematic 规则、pair kill 和更多 actor 类型。PhysXBone 只保留教学所需的 suppress 和 discrete contact 分支。

---

## 8. 第六步，读第二趟窄相

在 `Sc::Scene::advanceStep` 中找到下面两行。

```cpp
processContactManagers(mNPhaseCore.mNewNarrowPhasePairs);
mNPhaseCore.mNarrowPhasePairs.merge(mNPhaseCore.mNewNarrowPhasePairs);
```

为什么新 pair 要再检测一次？

因为这个 pair 是本帧 broadphase 才发现并通过过滤的。在 broadphase 之前，它还不存在于 `mNarrowPhasePairs`，所以不可能被第一批 manager 遍历到。`advanceStep` 立刻对 `mNewNarrowPhasePairs` 做第一次窄相，保证 `FOUND` 在本帧产生。真实 PhysX 也有对应的第二趟窄相。

这里的“第二趟”是两批 pair 的调度名称，不是同一个 pair 的 contact 被无意义地算两遍。

```text
已有 manager 的 pair
    使用本帧 integrate 后的 pose，计算一次本帧 contact

本帧 broadphase 新发现的 pair
    filter 创建 manager
    使用同一个本帧 pose，计算一次本帧 contact
```

因此 `mNarrowPhasePairs` 里保存的是可复用的 manager 和 PCM cache，不是上一帧冻结的接触点。`PxcDiscreteNarrowPhasePCM` 每次调用都会重新写当前帧的 `mOutput`。

### 第 33 帧不会重复处理 Ground/Box

假设第 32 帧结束时。

```text
mNarrowPhasePairs    = { Ground/Box }
mNewNarrowPhasePairs = { }
```

第 33 帧的执行顺序是。

```text
1. processContactManagers(mNarrowPhasePairs)
   处理 Ground/Box 一次

2. updateBPFirstPass / updateBPSecondPass / postBroadPhase
   重新计算当前 AABB

3. mCreatedOverlaps 为空
   不创建新 manager

4. processContactManagers(mNewNarrowPhasePairs)
   mNewNarrowPhasePairs 为空，循环次数为零
```

所以第 33 帧的 Ground/Box 只做了一次窄相。第二个 `processContactManagers` 只服务于本帧刚刚创建的 manager。

### 为什么不用当前 AABB 先筛掉已有 manager

已有 manager 的窄相和当前 broadphase 都使用 `integrateBodies` 之后的 actor pose。窄相读取几何和 PCM cache，broadphase 读取 shape 的 AABB。两项工作可以由真实 PhysX 的 task graph 同时启动。

如果把它们改成同步教学流程，下面的写法也成立。

```text
integrate
    ↓
broadphase
    ↓
filter 并创建新 manager
    ↓
遍历当前所有 manager，统一做一次窄相
```

这种写法能减少对本帧已经离开 AABB 的 manager 做窄相，阅读起来也更直接。PhysX 使用分批方式的主要原因是让已有 manager 的窄相不等待 broadphase。这个差异属于任务调度，两个方案的 pair 生命周期和当前帧 contact 逻辑仍然相同。

真实源码中可以搜索。

```text
Sc::Scene::secondPassNarrowPhase
PxsNphaseImplementationContext::secondPassUpdateContactManager
```

位置如下。

```text
physx/source/simulationcontroller/src/ScPipeline.cpp
physx/source/lowlevel/software/src/PxsNphaseImplementationContext.cpp
```

这是读 PhysX 时很重要的一个分叉。你看到 `mNarrowPhasePairs` 和 `mNewNarrowPhasePairs` 时，不要把它们当成两个完全不同的碰撞系统。它们表示已有 pair 和本帧新建 pair。

---

## 9. 第七步，读窄相分派

打开 `PhysXBone/src/PxcNpBatch.cpp`，从 `PxcDiscreteNarrowPhasePCM` 开始。

### 9.1 先确定几何类型

```cpp
const auto type0 = shape0->shape.getGeometryType();
const auto type1 = shape1->shape.getGeometryType();
```

支持的类型只有。

```text
eSPHERE
eBOX
```

### 9.2 计算 contact distance

```cpp
const float contactDist = shape0->shape.contactOffset
                        + shape1->shape.contactOffset;
```

这解释了示例中盒子离地 `0.03 m` 就收到 `FOUND`。两个 shape 的默认 `contactOffset` 各为 `0.02 m`，它们相加后是 `0.04 m`。

这里的 `separation` 仍然可以是正数。它表示两个表面之间的距离。进入 contact distance 范围以后，窄相会把它输出为接触候选。

### 9.3 查方法表

```cpp
const PxcContactMethod conMethod = g_PCMContactMethodTable[type0][type1];
conMethod(*shape0, *shape1, contactDist, cache, contactBuffer);
```

这个表模仿真实 PhysX 的 `g_PCMContactMethodTable`。它把形状组合映射到具体的几何接触算法。

如果为了统一顺序交换过 shape，最后会执行 `flipContacts`，让法线回到 interaction 的顺序。

### 对应真实源码

```text
physx/source/lowlevel/common/src/pipeline/PxcNpBatch.cpp
  discreteNarrowPhase
  PxcDiscreteNarrowPhasePCM

physx/source/lowlevel/common/src/pipeline/PxcContactMethodImpl.cpp
  g_PCMContactMethodTable
```

真实代码还会处理 contact cache、PCM manifold、material method、contact patch 和压缩流。第一次阅读时只跟 `conMethod` 调用。

---

## 10. 第八步，读三个几何算法

### 10.1 球和球

函数在 `PxcNpBatch.cpp` 的 `pcmContactSphereSphere`。

主要步骤如下。

```text
centerDelta = center0 - center1
distanceSq = dot(centerDelta, centerDelta)
inflatedSum = radius0 + radius1 + contactDist
```

如果 `distanceSq` 大于等于 `inflatedSum²`，不输出接触。

否则计算。

```text
normal = centerDelta / distance
separation = distance - radius0 - radius1
point = center1 + normal * radius1
```

球心重合时，法线没有唯一答案。实现沿用了 PhysX PCM 的 `+X` 选择。

### 10.2 球和盒

函数在 `PxcNpBatch.cpp` 的 `pcmContactSphereBox`。

先把球心放到盒子的局部空间，再把球心 clamp 到盒子表面。

```text
closest = clamp(sphereCenter, -boxHalfExtents, boxHalfExtents)
delta = sphereCenter - closest
```

球心在盒子外部时。

```text
distance = length(delta)
normal = delta / distance
point = boxCenter + closest
separation = distance - radius
```

球心在盒子内部时，closest 会落在球心本身，代码改用离球心最近的盒面确定法线。

### 10.3 盒和盒

函数在 `GuPCMContactBoxBox.cpp` 的 `doBoxBoxGenerateContacts`。

PhysXBone 只支持轴对齐盒，所以这里不需要真实 PhysX 中的旋转矩阵、叉乘分离轴和 GJK/EPA。

对每个轴计算。

```text
gap[i] = abs(centerDelta[i]) - (extent0[i] + extent1[i])
```

如果两个轴都分离，代码使用最近角点距离。这样可以保留“两个 AABB 重叠，但两个盒子的真实角点距离太远”的情况。

如果形状在某一条轴上已经穿透，代码选择最浅的穿透轴作为接触法线，然后计算接触面的矩形交集。

接触点会写入 `PersistentContactManifold::mContactPoints`，之后再转换到简化的 `PxContactBuffer`。

对应真实几何实现。

```text
physx/source/geomutils/src/pcm/GuPCMContactSphereSphere.cpp
physx/source/geomutils/src/pcm/GuPCMContactSphereBox.cpp
physx/source/geomutils/src/pcm/GuPCMContactBoxBox.cpp
```

---

## 11. 第九步，读 persistent contact manifold

打开 `PhysXBone/src/GuPCMContactBoxBox.cpp`。

`PersistentContactManifold` 的意义是跨帧保留上一帧的接触锚点。它的目标是让物体小幅运动时可以复用接触，而不必从零生成所有点。

### 第一帧

```text
mContactPoints 为空
refreshContactPoints 没有可刷新内容
invalidate_BoxConvex 返回需要重算
doBoxBoxGenerateContacts 生成接触点
```

### 后续帧

```text
refreshContactPoints
invalidate_BoxConvex
addManifoldContactsToContactBuffer
```

如果位移很小，代码会尝试沿用 manifold。如果移动超过阈值，或者投影接触面失效，就清空并重新生成。

真实 PhysX 的 `PersistentContactManifold` 会逐点刷新、移除失效点，并使用旋转阈值、接触缓存和 manifold reduction。PhysXBone 保留了名字和主要意图，几何范围限制为轴对齐盒。

建议在这里观察三个值。

```text
mContactPoints.size()
mRelativeTransform
mLocalNormal
```

它们分别告诉你当前缓存里有多少点、上一次生成时的相对位置和缓存法线。

---

## 12. 第十步，读接触事件

回到 `ScScene.cpp` 的 `processNarrowPhaseTouchEvents`。

核心判断如下。

```cpp
const bool oldTouch = interaction.mHasTouch;
const bool newTouch = !contacts.empty();
interaction.mHasTouch = newTouch;
```

`oldTouch` 来自上一帧，`newTouch` 来自当前帧窄相输出。

| `oldTouch` | `newTouch` | 事件 |
| --- | --- | --- |
| `false` | `true` | `FOUND` |
| `true` | `true` | `PERSISTS` |
| `true` | `false` | `LOST` |
| `false` | `false` | 没有事件 |

如果 pair 离开了 broadphase，代码会先清空它的 contact output，让它走 `LOST` 分支，然后删除 interaction。

这一步把几何算法的结果转换成应用层能观察到的状态变化。它仍然没有改变任何刚体速度。

### 对应真实源码

```text
physx/source/simulationcontroller/src/ScPipeline.cpp
  Sc::Scene::processNarrowPhaseTouchEvents

physx/source/simulationcontroller/src/ScShapeInteraction.cpp
  ShapeInteraction::managerNewTouch
  ShapeInteraction::managerLostTouch
```

真实 PhysX 会把触摸变化写进 contact report stream，然后在 fetch 阶段统一触发回调。

---

## 13. 第十一步，读 `fetchResults`

`NpScene::fetchResults` 很短。

```cpp
mScene.fireQueuedContactCallbacks(mSimulationEventCallback);
mResultsPending = false;
```

这说明回调不是窄相函数直接调用的。

```text
窄相生成接触
  → 记录 touch event
  → fetchResults
  → fireQueuedContactCallbacks
  → onContact
```

这也是调试 PhysX 时常见的时间差来源。你在窄相阶段看到 contact，并不代表此刻已经进入应用回调。

真实源码位于。

```text
physx/source/physx/src/NpSceneFetchResults.cpp
  NpScene::fetchResults
  fetchResultsPreContactCallbacks
  fetchResultsPostContactCallbacks

physx/source/simulationcontroller/src/ScScene.cpp
  Sc::Scene::fireQueuedContactCallbacks
```

真实 PhysX 的 `fetchResults` 还会等待任务完成、处理错误状态、同步报告和清理临时数据。PhysXBone 只保留回调时机。

---

## 14. 建议设置的断点

第一次调试只设置下面这些断点。

```text
PhysXBone/src/NpScene.cpp: NpScene::simulate
PhysXBone/src/BpAABBManager.cpp: updateBPSecondPass
PhysXBone/src/ScNPhaseCore.cpp: NPhaseCore::runOverlapFilters
PhysXBone/src/PxcNpBatch.cpp: PxcDiscreteNarrowPhasePCM
PhysXBone/src/GuPCMContactBoxBox.cpp: doBoxBoxGenerateContacts
PhysXBone/src/ScScene.cpp: processNarrowPhaseTouchEvents
PhysXBone/src/NpScene.cpp: NpScene::fetchResults
```

每次停下时只问四个问题。

1. 当前处理的是哪个 actor pair
2. 当前是 AABB 候选还是几何接触
3. 当前是否有 contact point
4. 当前事件状态是上一帧还是这一帧

### 推荐观察的变量

```text
actor->name
actor->globalPose.p
mBoundsArray
mCreatedOverlaps
mDestroyedOverlaps
pairFlags
mNarrowPhasePairs
mNewNarrowPhasePairs
contactDist
contactBuffer
mHasTouch
mContactReports
```

不要一上来观察所有局部变量。先跟踪这组数据从一个函数传到下一个函数。

---

## 15. 用三个小实验确认自己读懂了

### 实验 A，AABB 有候选但没有接触

修改 `main.cpp` 里的 `Sphere` 位置，让它靠近 `Box` 的角。

你应该看到 `filterShader` 被调用，但不一定看到 `Box / Sphere FOUND`。这说明 broadphase 只是候选筛选。

### 实验 B，关闭 contact detection

把过滤器里的这一位暂时删除。

```cpp
eDETECT_DISCRETE_CONTACT
```

重新运行后，pair 可以通过 AABB，但不会建立用于离散接触的 interaction。

### 实验 C，关闭 contact point 通知

保留 `eNOTIFY_TOUCH_FOUND`，删除。

```cpp
eNOTIFY_CONTACT_POINTS
```

你仍然可以收到 FOUND 事件，回调里的 contact points 会为空。这说明事件通知和接触点数据是两种独立选项。

---

## 16. 读真实 PhysX 的顺序

当 PhysXBone 读通以后，再按下面顺序进入真实源码。

### 第一天，读 API 入口

```text
physx/source/physx/src/NpScene.cpp
  NpScene::simulate
  NpScene::simulateOrCollide
```

目标是找到 `mScene.simulate`，并理解 `eADVANCE` 表示完整模拟阶段。

### 第二天，读任务总装配

```text
physx/source/simulationcontroller/src/ScPipeline.cpp
  Sc::Scene::simulate
  collideStep
  rigidBodyNarrowPhase
```

目标是看清 `preRigidBodyNarrowPhase`、broadphase 和 narrowphase 任务之间的依赖。

### 第三天，读 broadphase 输出

```text
physx/source/lowlevelaabb/src/BpAABBManager.cpp
physx/source/lowlevelaabb/src/BpBroadPhaseABP.cpp
```

目标是找到 created overlaps 和 destroyed overlaps。先不读 ABP 的全部排序和并行细节。

### 第四天，读过滤和 interaction

```text
physx/source/simulationcontroller/src/ScFiltering.cpp
physx/source/simulationcontroller/src/ScNPhaseCore.cpp
physx/source/simulationcontroller/src/ScShapeInteraction.cpp
```

目标是理解 AABB overlap 怎样变成 `ShapeInteraction` 和 `PxsContactManager`。

### 第五天，读窄相方法表

```text
physx/source/lowlevel/software/src/PxsNphaseImplementationContext.cpp
physx/source/lowlevel/common/src/pipeline/PxcNpBatch.cpp
physx/source/lowlevel/common/src/pipeline/PxcContactMethodImpl.cpp
```

目标是跟着一个 `PxsContactManager` 进入 `PxcDiscreteNarrowPhasePCM`，再进入一个几何算法。

### 第六天，读一个几何对

推荐从球和球开始，再读球和盒，最后读盒和盒。

```text
physx/source/geomutils/src/pcm/GuPCMContactSphereSphere.cpp
physx/source/geomutils/src/pcm/GuPCMContactSphereBox.cpp
physx/source/geomutils/src/pcm/GuPCMContactBoxBox.cpp
```

### 第七天，读回调

```text
physx/source/physx/src/NpSceneFetchResults.cpp
physx/source/simulationcontroller/src/ScScene.cpp
```

目标是理解接触报告为什么在 `fetchResults()` 之后才到达应用层。

---

## 17. 常见误区

### 把 AABB overlap 当成碰撞

AABB 只产生候选 pair。真实几何是否接触要看 narrowphase。

### 把接触点当成求解结果

接触点包含位置、法线和分离量。它还没有经过 contact preparation 和 solver。

### 把 `simulate()` 当成回调时机

`simulate()` 启动或执行检测阶段。回调在 `fetchResults()` 中触发。

### 把 `contactOffset` 当成穿透量

`contactOffset` 是接触生成的距离范围。`separation < 0` 才表示几何表面已经穿透。

### 把 PhysXBone 的类当成真实继承层次

这里的类名用于对照源码。真实 PhysX 还有 `PxShape`、`ShapeSim`、`BodySim`、`PxsContactManager` 和 public object 之间的多层关系。

### 先读 GPU 代码

GPU broadphase、GPU narrowphase 和 CUDA task 会增加大量实现细节。先读 CPU 离散路径，理解相同的数据流以后再去看 GPU 分支。

---

## 18. 最后的自测题

不用看答案，尝试回答下面的问题。

1. 为什么 `Box` 还在 `Ground` 上方时，只有 AABB overlap，却没有 `Ground / Box FOUND`？
2. `mCreatedOverlaps` 和 `mNewNarrowPhasePairs` 有什么区别？
3. 为什么新 pair 要在 `advanceStep` 再做一次窄相？为什么已有 pair 不会在同一帧被第二次窄相？
4. `contactDist` 是怎样计算的？
5. `separation = -0.01` 表示什么？
6. `FOUND` 和 `PERSISTS` 是由哪个变量的前后状态决定的？
7. 为什么接触点生成函数不会直接调用 `onContact`？
8. 如果只看到 filter，没有看到 contact point，应该检查哪两层？

如果你能按调用链回答这八题，就可以开始阅读真实 PhysX 的 `ScScene.cpp` 和 `PxcNpBatch.cpp` 了。
