#include "TestSupport.h"
#include <foundation/PxQuat.h>
#include <cmath>

using namespace nvtest;
using nv::cloth::Cloth;
using physx::PxVec3;
using physx::PxVec4;

namespace
{
// The two points form a valid fabric but have no active constraint in these
// integration tests. This isolates the predictor from approximate edge projections.
Cloth& freePair(World& world)
{
    Cloth& cloth = world.addCloth({PxVec4(0, 0, 0, 1), PxVec4(1, 0, 0, 0.25f)});
    cloth.setPhaseConfig({});
    return cloth;
}

double dropAfterOneSecond(int frames, float frequency)
{
    World world;
    Cloth& cloth = freePair(world);
    cloth.setSolverFrequency(frequency);
    cloth.setGravity(PxVec3(0, -8, 0));
    for (int i = 0; i < frames; ++i)
        world.step(1.0f / frames);
    return -current(cloth, 0).y;
}
}

TEST_CASE(PbdFreeFallDiscreteTrajectory)
{
    World world;
    Cloth& cloth = freePair(world);
    cloth.setGravity(PxVec3(0, -8, 0));
    cloth.setSolverFrequency(128);
    // Binary-exact h keeps floating point cancellation out of the reference.
    const double h = 1.0 / 128;
    for (int frame = 1; frame <= 32; ++frame)
    {
        world.step(1.0f / 32);
        int n = 4 * frame;
        near(cloth.getPreviousIterationDt(), h, 1e-9, "internal step size");
        for (unsigned p = 0; p < 2; ++p)
        {
            near(current(cloth, p).y, -4 * h * h * n * (n + 1), 2e-5, "current height");
            near(previous(cloth, p).y, -4 * h * h * n * (n - 1), 2e-5, "previous substep height");
            near(current(cloth, p).x, p, 1e-6, "horizontal drift");
        }
    }
}

TEST_CASE(FreeFallConvergesUnderRefinement)
{
    const double exactDrop = 4.0; // |g| * t^2 / 2 at t=1.
    double allowed = 0.13;
    double previousError = 1.0;
    for (int frequency : {32, 64, 128})
    {
        double error = std::abs(dropAfterOneSecond(32, static_cast<float>(frequency)) - exactDrop);
        require(error <= allowed, "free fall exceeded the first-order error budget");
        require(error <= 2e-5 || error <= 0.6 * previousError, "free fall error did not decrease under refinement");
        previousError = error;
        allowed *= 0.5;
    }
}

TEST_CASE(UniformVelocityAcrossVariableFrames)
{
    World world;
    Cloth& cloth = freePair(world);
    // One substep per frame. The previous buffer encodes v=(2,0,-1).
    cloth.setSolverFrequency(16);
    const float initialDt = 1.0f / 32;
    {
        auto prev = cloth.getPreviousParticles();
        for (unsigned p = 0; p < 2; ++p)
        {
            prev[p].x -= 2 * initialDt;
            prev[p].z += initialDt;
        }
    }
    double t = 0;
    for (float dt : {initialDt, 1.0f / 64, 1.0f / 16, initialDt, 1.0f / 64})
    {
        world.step(dt);
        t += dt;
        for (unsigned p = 0; p < 2; ++p)
        {
            near(current(cloth, p).x, p + 2 * t, 2e-5, "x under changing frame length");
            near(current(cloth, p).z, -t, 2e-5, "z under changing frame length");
        }
    }
}

TEST_CASE(PbdPerParticleAcceleration)
{
    World world;
    Cloth& passive = freePair(world);
    Cloth& cloth = freePair(world);
    auto acceleration = cloth.getParticleAccelerations();
    acceleration[0] = PxVec4(0, 0, 12, 0);
    acceleration[1] = PxVec4(0, -6, 0, 0);
    world.step();
    near(current(cloth, 0).z, 12.0 / 3600, 1e-6, "first acceleration");
    near(current(cloth, 1).y, -6.0 / 3600, 1e-6, "second acceleration");
    near(current(cloth, 1).z, 0, 1e-7, "accelerations leaked between particles");
    near(current(passive, 0).z, 0, 1e-7, "acceleration leaked to another cloth");
    near(current(passive, 1).y, 0, 1e-7, "acceleration leaked to another cloth");
    cloth.clearParticleAccelerations();
    cloth.setDamping(PxVec3(1.0f));
    world.step();
    near(current(cloth, 0).z, 12.0 / 3600, 1e-6, "cleared acceleration still active");
    near(current(cloth, 1).y, -6.0 / 3600, 1e-6, "cleared acceleration still active");
}

TEST_CASE(PbdWindDragOnTriangle)
{
    FabricSpec spec;
    spec.triangles = {0, 1, 2};
    World world;
    Cloth& cloth = world.addCloth({PxVec4(0, 0, 0, 1), PxVec4(1, 0, 0, 1), PxVec4(0, 1, 0, 1)}, spec);
    cloth.setPhaseConfig({});
    cloth.setDragCoefficient(0.5f);
    cloth.setWindVelocity(PxVec3(0, 0, 6));
    world.step();
    const double movement = current(cloth, 0).z;
    // NvCloth's drag displacement at normal incidence is A * rho * Cd * v^2 * h * invMass.
    near(movement, 0.5 * 1.0 * 0.5 * 36.0 / 60.0, 2e-4, "downwind displacement");
    near(current(cloth, 1).z, movement, 1e-6, "uniform drag on second vertex");
    near(current(cloth, 2).z, movement, 1e-6, "uniform drag on third vertex");
    near(current(cloth, 1).x, 1.0, 1e-6, "lateral drift");
}

TEST_CASE(TeleportPreservesLocalState)
{
    World world;
    Cloth& cloth = freePair(world);
    world.step();
    const PxVec3 target(40, -5, 20);
    const physx::PxQuat rotation(physx::PxHalfPi, PxVec3(0, 0, 1));
    cloth.teleportToLocation(target, rotation);
    world.step();
    near((cloth.getTranslation() - target).magnitude(), 0, 1e-6, "teleport target translation");
    near((cloth.getRotation().rotate(PxVec3(1, 0, 0)) - PxVec3(0, 1, 0)).magnitude(), 0, 1e-6,
         "teleport target rotation");
    for (unsigned p = 0; p < 2; ++p)
    {
        near(current(cloth, p).x, p, 1e-6, "local x after teleport");
        near(current(cloth, p).y, 0, 1e-6, "local y after teleport");
        near(current(cloth, p).z, 0, 1e-6, "local z after teleport");
    }
}
