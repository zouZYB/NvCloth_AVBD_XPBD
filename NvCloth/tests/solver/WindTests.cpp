#include "TestSupport.h"
#include <foundation/PxQuat.h>
#include <cmath>

using namespace nvtest;
using nv::cloth::Cloth;
using physx::PxVec3;
using physx::PxVec4;

namespace
{
Cloth& freeTriangle(World& world)
{
    FabricSpec spec;
    spec.triangles = {0, 1, 2};
    Cloth& cloth = world.addCloth({PxVec4(0, 0, 0, 1), PxVec4(1, 0, 0, 1), PxVec4(0, 1, 0, 1)}, spec);
    cloth.setPhaseConfig({});
    cloth.setFluidDensity(1.0f);
    return cloth;
}
}

TEST_CASE(PbdObliqueWindProducesTransverseLift)
{
    // For area 1/2, unit density and inverse mass, Cl=1/2 and dt=1/60,
    // a 45-degree wind (6,0,6) gives equal opposite x,z components of 0.075.
    // At (3,0,-4), sin(theta)*|cos(theta)| = 12/25 and the transverse
    // direction is (-4,0,-3)/5. Flow along the plane gives zero lift.
    struct Sample { PxVec3 wind; double dx, dz; };
    const Sample samples[] = {
        {PxVec3(6, 0, 6), -0.075, 0.075},
        {PxVec3(3, 0, -4), -0.024, -0.018},
        {PxVec3(6, 0, 0), 0, 0}
    };
    for (const Sample& sample : samples)
    {
        World world;
        Cloth& cloth = freeTriangle(world);
        cloth.setDragCoefficient(0);
        cloth.setLiftCoefficient(0.5f);
        cloth.setWindVelocity(sample.wind);
        world.step();
        for (unsigned i = 0; i < 3; ++i)
        {
            const PxVec3 delta = current(cloth, i).getXYZ() - previous(cloth, i).getXYZ();
            near(delta.x, sample.dx, 1e-4, "lift along x");
            near(delta.y, 0, 1e-6, "lift outside the incidence plane");
            near(delta.z, sample.dz, 1e-4, "lift along the triangle normal");
        }
    }
}

TEST_CASE(PbdWindDragRespondsToReversalAndStillAir)
{
    World world;
    Cloth& cloth = freeTriangle(world);
    cloth.setDragCoefficient(0.5f);
    cloth.setLiftCoefficient(0);

    // All three particles translate together, so the normal and area stay
    // fixed. For normal flow the SDK adds A*rho*Cd*u*|u| to vertex velocity,
    // with u = air velocity minus vertex velocity. After the wind stops the
    // moving triangle still feels drag. Integrate the scalar reference in double.
    double velocity = 0;
    double position = 0;
    for (float windZ : {2.0f, 2.0f, -2.0f, 0.0f, 0.0f})
    {
        cloth.setWindVelocity(PxVec3(0, 0, windZ));
        world.step();
        const double relativeWind = windZ - velocity;
        velocity += 0.5 * 1.0 * 0.5 * relativeWind * std::abs(relativeWind);
        position += velocity / 60.0;
        for (unsigned i = 0; i < 3; ++i)
            near(current(cloth, i).z, position, 5e-5, "normal position during gust, reversal and still air");
    }
}

TEST_CASE(RotatingTheScenePreservesWindAndGravityResponse)
{
    World world;
    Cloth& reference = freeTriangle(world);
    Cloth& rotated = freeTriangle(world);
    const PxVec3 wind(0, 0, 6);
    const PxVec3 gravity(0, -8, 0);
    // This unit quaternion cycles X -> Y -> Z -> X. Both scenes have the
    // same local inputs because the cloth frame and both global fields turn together.
    const physx::PxQuat rotation(0.5f, 0.5f, 0.5f, 0.5f);
    rotated.teleportToLocation(PxVec3(0), rotation);
    reference.setGravity(gravity);
    rotated.setGravity(rotation.rotate(gravity));
    reference.setWindVelocity(wind);
    rotated.setWindVelocity(rotation.rotate(wind));
    for (Cloth* cloth : {&reference, &rotated})
        cloth->setDragCoefficient(0.125f);

    for (int frame = 0; frame < 4; ++frame)
    {
        world.step();
        for (unsigned i = 0; i < 3; ++i)
        {
            const PxVec3 difference = current(rotated, i).getXYZ() - current(reference, i).getXYZ();
            near(difference.magnitude(), 0, 1e-5, "local trajectory under rotated world forces");
        }
    }
    require(current(reference, 0).y < -0.001f, "gravity must deflect the triangle");
    require(current(reference, 0).z > 0.01f, "wind must displace the triangle downstream");
}
