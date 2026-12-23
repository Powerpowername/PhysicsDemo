#include "NpScene.hpp"
#include <iomanip>
#include <iostream>

using namespace physx;

namespace
{
// fixedStep 是应用传给 PxScene::simulate 的时间单位。
// PhysXBone 不用它做重力或积分，盒子的位姿由下面的 height 直接给出。
constexpr float fixedStep = 1.0f / 60.0f;

PxFilterFlag::Enum filterShader(const PxRigidActor& a, const PxRigidActor& b, PxPairFlags& pairFlags)
{
    // broadphase 找到 AABB 候选后，才会调用 filterShader。
    // 这个函数不计算接触点，只决定这对形状是否继续进入窄相，以及需要哪些通知。
    std::cout << "  filterShader  " << a.name << " / " << b.name << "  新增 AABB 重叠\n";
    pairFlags = PxPairFlag::eDETECT_DISCRETE_CONTACT
              // 第一次有接触、持续接触、离开接触时通知应用。
              | PxPairFlag::eNOTIFY_TOUCH_FOUND
              | PxPairFlag::eNOTIFY_TOUCH_PERSISTS
              | PxPairFlag::eNOTIFY_TOUCH_LOST
              // 让回调携带窄相生成的 contact point。
              | PxPairFlag::eNOTIFY_CONTACT_POINTS;
    return PxFilterFlag::eDEFAULT;
}

std::ostream& operator<<(std::ostream& out, const PxVec3& v)
{
    return out << '(' << v.x << ", " << v.y << ", " << v.z << ')';
}

void onContact(const PxContactPair& pair)
{
    // 这个回调由 fetchResults 阶段触发，而不是由窄相函数直接调用。
    // 因此它代表的是“本帧碰撞报告已经准备好”。
    std::cout << "  onContact     " << pair.actors[0]->name << " / " << pair.actors[1]->name;
    switch (pair.events)
    {
    case PxPairFlag::eNOTIFY_TOUCH_FOUND:    std::cout << "  FOUND"; break;
    case PxPairFlag::eNOTIFY_TOUCH_PERSISTS: std::cout << "  PERSISTS"; break;
    case PxPairFlag::eNOTIFY_TOUCH_LOST:     std::cout << "  LOST"; break;
    default: break;
    }
    std::cout << "  points=" << pair.contacts.size() << '\n';
    if (!pair.contacts.empty())
    {
        // 一个盒-盒面接触通常有多个点。这里只打印第一个点，points 数量
        // 仍然保留给你观察 manifold 的规模。
        const auto& p = pair.contacts.front();
        std::cout << "    point[0]=" << p.point << "  normal=" << p.normal
                  << "  separation=" << p.separation << " m\n";
    }
}
}

int main()
{
    // 为了读懂流程，三个 actor 直接放在栈上。NpScene 只借用它们的地址，
    // 直到所有 simulate/fetchResults 完成前它们都必须保持存活。
    PxRigidActor ground{"Ground", PxActorType::eRIGID_STATIC,
                        {PxBoxGeometry{{2, 0.5f, 2}}}, {{0, -0.5f, 0}}};
    PxRigidActor box{"Box", PxActorType::eRIGID_DYNAMIC,
                     {PxBoxGeometry{{0.5f, 0.5f, 0.5f}}}, {{0, 0.56f, 0}}};
    // 球靠近方块的角，两个方向各相距 0.25 m。它的 AABB 可能与 Box 重叠，
    // 但窄相会按球面到盒角的真实距离决定是否生成接触。
    PxRigidActor sphere{"Sphere", PxActorType::eRIGID_STATIC,
                        {PxSphereGeometry{0.25f}}, {{0.75f, 0.30f, 0.75f}}};

    NpScene scene(filterShader, {onContact});
    scene.addActor(ground);
    scene.addActor(box);
    scene.addActor(sphere);

    // 给定每帧检测开始时的位姿，专看几何接触随高度如何变化。
    // 真实完整示例会在 simulate 内部由 gravity、solver 和 integrate 更新 pose。
    std::cout << std::fixed << std::setprecision(3);
    for (float height : {0.56f, 0.53f, 0.51f, 0.49f, 0.51f, 0.56f})
    {
        box.globalPose.p.y = height;
        std::cout << "\nBox.y = " << height << " m\n";
        scene.simulate(fixedStep);
        scene.fetchResults();
    }
}
