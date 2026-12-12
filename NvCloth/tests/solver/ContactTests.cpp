#include "TestSupport.h"

using namespace nvtest;
using nv::cloth::Cloth;
using physx::PxVec3;
using physx::PxVec4;

namespace
{
Cloth& probes(World& world, const std::vector<PxVec4>& particles)
{
    Cloth& cloth = world.addCloth(particles);
    cloth.setPhaseConfig({});
    return cloth;
}

void setGround(Cloth& cloth)
{
    const PxVec4 plane(0, 1, 0, 0);
    const uint32_t mask = 1;
    cloth.setPlanes({&plane, &plane + 1}, 0, 0);
    cloth.setConvexes({&mask, &mask + 1}, 0, 0);
}
}

TEST_CASE(SphereContactProjectsAlongRadius)
{
    World world;
    Cloth& cloth = probes(world, {{0.3f, 0.4f, 0, 1}, {2, 0, 0, 1}});
    const PxVec4 sphere(0, 0, 0, 1);
    cloth.setSpheres({&sphere, &sphere + 1}, 0, 0);
    world.step();
    near(current(cloth, 0).x, 0.6, 1e-3, "sphere normal x");
    near(current(cloth, 0).y, 0.8, 1e-3, "sphere normal y");
    near(current(cloth, 1).x, 2.0, 1e-6, "exterior probe");
}

TEST_CASE(CapsuleContactBetweenEndSpheres)
{
    World world;
    Cloth& cloth = probes(world, {{0, 0.25f, 0, 1}, {0, 2, 0, 1}});
    const PxVec4 ends[] = {{-2, 0, 0, 1}, {2, 0, 0, 1}};
    const uint32_t pair[] = {0, 1};
    cloth.setSpheres({ends, ends + 2}, 0, 0);
    cloth.setCapsules({pair, pair + 2}, 0, 0);
    world.step();
    near(current(cloth, 0).x, 0, 1e-6, "capsule axial displacement");
    near(current(cloth, 0).y, 1.0, 1.5e-3, "capsule body radius");
    near(current(cloth, 1).y, 2.0, 1e-6, "outside capsule");
}

TEST_CASE(GroundContactAndTangentialFriction)
{
    World world;
    const std::vector<PxVec4> points = {{0, -0.5f, 0, 1}, {0, 1, 0, 1}};
    Cloth& smooth = probes(world, points);
    Cloth& rough = probes(world, points);
    for (Cloth* cloth : {&smooth, &rough})
    {
        setGround(*cloth);
        cloth->getPreviousParticles()[0].x = -0.125f;
    }
    rough.setFriction(1.0f);
    world.step();
    near(current(smooth, 0).y, 0, 1e-3, "ground penetration");
    near(current(rough, 0).y, 0, 1e-3, "rough ground penetration");
    near(current(rough, 1).y, 1, 1e-6, "above ground");
    world.step();
    near(current(smooth, 0).x, 0.25, 1e-4, "frictionless tangential travel");
    near(current(rough, 0).x, 0.125, 1e-3, "tangential velocity removed during contact");
}

TEST_CASE(TriangleContactRespectsWinding)
{
    World world;
    Cloth& cloth = probes(world, {{0, 0, -0.25f, 1}, {0, 0, 0.25f, 1}});
    const PxVec3 tri[] = {{-2, -2, 0}, {2, -2, 0}, {0, 2, 0}};
    cloth.setTriangles({tri, tri + 3}, 0, 0);
    world.step();
    near(current(cloth, 0).z, 0, 1e-3, "back-side projection");
    near(current(cloth, 1).z, 0.25, 1e-6, "front-side probe");
}

TEST_CASE(MovingSphereCatchesPassThroughWithCCD)
{
    World world;
    const std::vector<PxVec4> points = {{0, 0, 0, 1}, {0, 4, 0, 1}};
    Cloth& discrete = probes(world, points);
    Cloth& continuous = probes(world, points);
    continuous.enableContinuousCollision(true);
    const PxVec4 start(-2, 0, 0, 1), end(2, 0, 0, 1);
    for (Cloth* cloth : {&discrete, &continuous})
        cloth->setSpheres({&start, &start + 1}, 0, 0);
    world.step();
    for (Cloth* cloth : {&discrete, &continuous})
        cloth->setSpheres({&end, &end + 1}, 0, 1);
    world.step();
    near(current(discrete, 0).x, 0, 1e-6, "discrete pass-through control");
    near(current(continuous, 0).x, 3, 3e-3, "probe stays on leading side of swept sphere");
    near(current(continuous, 1).y, 4, 1e-6, "probe outside swept volume");
}

TEST_CASE(MovingCapsuleCatchesPassThroughWithCCD)
{
    World world;
    Cloth& cloth = probes(world, {{0, 0, 0, 1}, {0, 4, 0, 1}});
    cloth.enableContinuousCollision(true);
    // The probe misses both endpoint spheres and meets only the swept cylinder.
    const PxVec4 start[] = {{-2, -2, 0, 1}, {-2, 2, 0, 1}};
    const PxVec4 end[] = {{2, -2, 0, 1}, {2, 2, 0, 1}};
    const uint32_t pair[] = {0, 1};
    cloth.setSpheres({start, start + 2}, 0, 0);
    cloth.setCapsules({pair, pair + 2}, 0, 0);
    world.step();
    cloth.setSpheres({end, end + 2}, 0, 2);
    world.step();
    near(current(cloth, 0).x, 3, 3e-3, "probe stays on leading side of swept capsule");
    near(current(cloth, 0).y, 0, 1e-5, "capsule preserves axial position");
    near(current(cloth, 1).x, 0, 1e-6, "probe outside swept capsule");
}

TEST_CASE(InterCollisionHonorsPairFilter)
{
    for (bool allowed : {false, true})
    {
        World world;
        Cloth& a = probes(world, {{0, 0, 0, 1}, {0, 2, 0, 1}});
        Cloth& b = probes(world, {{0.25f, 0, 0, 1}, {0.25f, 2, 0, 1}});
        a.setUserData(&allowed);
        b.setUserData(&allowed);
        world.solver.setInterCollisionDistance(1);
        world.solver.setInterCollisionStiffness(1);
        world.solver.setInterCollisionNbIterations(2);
        world.solver.setInterCollisionFilter([](void* x, void* y) { return x == y && *static_cast<bool*>(x); });
        world.step();
        for (unsigned p = 0; p < 2; ++p)
        {
            near(current(b, p).x - current(a, p).x, allowed ? 1.0 : 0.25, 2e-3, "filtered inter-cloth distance");
            near(current(b, p).x + current(a, p).x, 0.25, 1e-4, "inter-cloth pair center drift");
        }
    }
}

TEST_CASE(CloneContinuesWithIndependentState)
{
    World world;
    const std::vector<PxVec4> points = {{0, 0, 0, 1}, {1, 0, 0, 1}};
    Cloth& original = probes(world, points);
    Cloth& reference = probes(world, points);
    original.setGravity(PxVec3(0, -8, 0));
    reference.setGravity(PxVec3(0, -8, 0));
    for (int frame = 0; frame < 8; ++frame)
        world.step();
    Cloth& copy = world.adopt(world.factory.clone(original));
    world.step();
    near(current(copy, 0).y, current(original, 0).y, 1e-6, "clone position after continuation");
    near(previous(copy, 0).y, previous(original, 0).y, 1e-6, "clone history after continuation");
    copy.setGravity(PxVec3(0, 8, 0));
    world.step();
    near(current(original, 0).y, current(reference, 0).y, 1e-6, "clone change affected original trajectory");
    require(current(copy, 0).y > current(original, 0).y + 1e-4, "clone did not respond to independent gravity");
}
