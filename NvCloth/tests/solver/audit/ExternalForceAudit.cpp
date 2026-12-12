#include "../TestSupport.h"

using namespace nvtest;
using nv::cloth::Cloth;
using physx::PxVec3;
using physx::PxVec4;

TEST_CASE(CollapsingTriangleRemainsFiniteInWind)
{
    World world;
    FabricSpec fabric;
    fabric.triangles = {0, 1, 2};
    Cloth& cloth = world.addCloth({{0, 0, 0, 1}, {1, 0, 0, 1}, {0, 1, 0, 1}}, fabric);
    cloth.setPhaseConfig({});
    world.step();

    // Vertex 2 reaches (0.5, 0, 0) at the next prediction. The three distinct
    // points then span zero area and cannot produce an aerodynamic impulse.
    cloth.getPreviousParticles()[2] = PxVec4(-0.5f, 2, 0, 1);
    cloth.setWindVelocity(PxVec3(0, 0, 2));
    cloth.setDragCoefficient(0.25f);
    world.step();
    for (unsigned i = 0; i < 3; ++i)
        near(current(cloth, i).z, 0, 1e-6, "wind displacement of a zero-area triangle");
}

TEST_CASE(UniformWindPreservesSharedFaceSymmetry)
{
    World world;
    const std::vector<PxVec4> square = {{0, 0, 0, 1}, {1, 0, 0, 1}, {0, 1, 0, 1}, {1, 1, 0, 1}};
    FabricSpec fabric;
    fabric.triangles = {0, 1, 2, 1, 3, 2};
    Cloth& forward = world.addCloth(square, fabric);
    fabric.triangles = {1, 3, 2, 0, 1, 2};
    Cloth& reversed = world.addCloth(square, fabric);
    for (Cloth* cloth : {&forward, &reversed})
    {
        cloth->setPhaseConfig({});
        cloth->setFluidDensity(1);
        cloth->setDragCoefficient(0.25f);
        cloth->setWindVelocity(PxVec3(0, 0, 2));
    }
    world.step();
    // Corners 0 and 3 each belong to one triangle of equal exposed area.
    near(current(forward, 0).z, current(forward, 3).z, 1e-5, "mirror-symmetric corner displacements");
    near(current(forward, 0).z, current(reversed, 0).z, 1e-5, "corner displacement after reordering faces");
}

TEST_CASE(EqualGravityAndParticleAccelerationAcrossVariableSteps)
{
    World world;
    const std::vector<PxVec4> points = {{0, 0, 0, 1}, {1, 0, 0, 1}};
    Cloth& gravity = world.addCloth(points);
    Cloth& local = world.addCloth(points);
    for (Cloth* cloth : {&gravity, &local})
    {
        cloth->setPhaseConfig({});
        cloth->setSolverFrequency(16); // One substep in each of the two frames.
        cloth->setAcceleationFilterWidth(4);
    }
    gravity.setGravity(PxVec3(0, -8, 0));
    {
        auto accelerations = local.getParticleAccelerations();
        accelerations[0] = accelerations[1] = PxVec4(0, -8, 0, 0);
    }
    // The filter-width API describes the same dt filter for both inputs.
    for (float dt : {1.0f / 64, 1.0f / 32})
    {
        world.step(dt);
        near(current(local, 0).y, current(gravity, 0).y, 1e-6, "equal accelerations in a stationary frame");
    }
}
