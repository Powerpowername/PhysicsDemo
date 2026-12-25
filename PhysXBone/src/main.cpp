#include "NpScene.hpp"
#include <iomanip>
#include <iostream>

using namespace physx;

namespace
{
// fixedStep 是应用传给 PxScene::simulate 的物理时间单位。
// Sc::Scene 会用它推进动态 Box 的线速度和位姿。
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
                     {PxBoxGeometry{{0.5f, 0.5f, 0.5f}}}, {{0, 2.0f, 0}}};
    // 球靠近方块的角，两个方向各相距 0.25 m。它的 AABB 可能与 Box 重叠，
    // 但窄相会按球面到盒角的真实距离决定是否生成接触。
    PxRigidActor sphere{"Sphere", PxActorType::eRIGID_STATIC,
                        {PxSphereGeometry{0.25f}}, {{0.75f, 0.30f, 0.75f}}};

    NpScene scene(filterShader, {onContact});
    scene.addActor(ground);
    scene.addActor(box);
    scene.addActor(sphere);

    // 不再由 main 直接改 Box 的高度。每一帧的 pose 由 simulate(fixedStep)
    // 中的 gravity 和线性积分推进。由于没有 solver，Box 穿过 Ground 后会继续下落。
    std::cout << std::fixed << std::setprecision(3);
    for (int frame = 0; frame < 50; ++frame)
    {
        std::cout << "\nframe = " << frame << "  Box.y(before simulate) = "
                  << box.globalPose.p.y << " m\n";
        scene.simulate(fixedStep);
        scene.fetchResults();
        std::cout << "  Box.y(after  simulate) = " << box.globalPose.p.y
                  << " m, velocity.y = " << box.linearVelocity.y << " m/s\n";
    }
}
