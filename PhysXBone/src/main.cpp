#include "NpScene.hpp"
#include <iomanip>
#include <iostream>

using namespace physx;

namespace
{
constexpr float fixedStep = 1.0f / 60.0f;

PxFilterFlag::Enum filterShader(const PxRigidActor& a, const PxRigidActor& b, PxPairFlags& pairFlags)
{
    std::cout << "  filterShader  " << a.name << " / " << b.name << "  新增 AABB 重叠\n";
    pairFlags = PxPairFlag::eDETECT_DISCRETE_CONTACT
              | PxPairFlag::eNOTIFY_TOUCH_FOUND
              | PxPairFlag::eNOTIFY_TOUCH_PERSISTS
              | PxPairFlag::eNOTIFY_TOUCH_LOST
              | PxPairFlag::eNOTIFY_CONTACT_POINTS;
    return PxFilterFlag::eDEFAULT;
}

std::ostream& operator<<(std::ostream& out, const PxVec3& v)
{
    return out << '(' << v.x << ", " << v.y << ", " << v.z << ')';
}

void onContact(const PxContactPair& pair)
{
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
        const auto& p = pair.contacts.front();
        std::cout << "    point[0]=" << p.point << "  normal=" << p.normal
                  << "  separation=" << p.separation << " m\n";
    }
}
}

int main()
{
    PxRigidActor ground{"Ground", PxActorType::eRIGID_STATIC,
                        {PxBoxGeometry{{2, 0.5f, 2}}}, {{0, -0.5f, 0}}};
    PxRigidActor box{"Box", PxActorType::eRIGID_DYNAMIC,
                     {PxBoxGeometry{{0.5f, 0.5f, 0.5f}}}, {{0, 0.56f, 0}}};
    // 球靠近方块的角，两个方向各相距 0.25 m。AABB 重叠，但球面够不到盒角。
    PxRigidActor sphere{"Sphere", PxActorType::eRIGID_STATIC,
                        {PxSphereGeometry{0.25f}}, {{0.75f, 0.30f, 0.75f}}};

    NpScene scene(filterShader, {onContact});
    scene.addActor(ground);
    scene.addActor(box);
    scene.addActor(sphere);

    // 给定每帧检测开始时的位姿，专看几何接触随高度如何变化。
    std::cout << std::fixed << std::setprecision(3);
    for (float height : {0.56f, 0.53f, 0.51f, 0.49f, 0.51f, 0.56f})
    {
        box.globalPose.p.y = height;
        std::cout << "\nBox.y = " << height << " m\n";
        scene.simulate(fixedStep);
        scene.fetchResults();
    }
}
