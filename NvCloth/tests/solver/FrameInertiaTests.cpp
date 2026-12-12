#include "TestSupport.h"
#include <foundation/PxQuat.h>

using namespace nvtest;
using nv::cloth::Cloth;
using physx::PxQuat;
using physx::PxVec3;

namespace
{
// One free particle on the rotation axis and one a unit radius away.
const PxVec3 probe(1, 0, 0.5f);
Cloth& freeProbes(World& world)
{
    Cloth& cloth = world.addCloth({{0, 0, 0, 1}, {probe, 1}});
    cloth.setPhaseConfig({});
    return cloth;
}
}

TEST_CASE(TranslatingFrameTransfersLinearInertiaPerAxis)
{
    // Start, coast, stop, then reverse. With no external force, full inertia
    // preserves the initial world position. Zero inertia preserves local position.
    const PxVec3 targets[] = {{1, -1, 0.5f}, {2, -2, 1}, {2, -2, 1}, {-1, 1, -0.5f}};
    for (float frequency : {60.0f, 240.0f})
    {
        World world;
        Cloth& cloth = freeProbes(world);
        cloth.setSolverFrequency(frequency);
        cloth.setLinearInertia(PxVec3(1, 0.5f, 0));
        for (const PxVec3& target : targets)
        {
            cloth.setTranslation(target);
            world.step();
            const PxVec3 local = current(cloth, 1).getXYZ();
            near(local.x + target.x, probe.x, 2e-5, "full linear inertia, world x");
            near(local.y, probe.y - 0.5 * target.y, 2e-5, "half linear inertia, local y");
            near(local.z, probe.z, 2e-5, "zero linear inertia, local z");
        }
    }
}

TEST_CASE(RotatingFramePreservesFreeParticleWorldPosition)
{
    World world;
    Cloth& inertial = freeProbes(world);
    Cloth& carried = freeProbes(world);
    inertial.setAngularInertia(PxVec3(1));
    inertial.setCentrifugalInertia(PxVec3(1));
    carried.setAngularInertia(PxVec3(0));
    carried.setCentrifugalInertia(PxVec3(0));

    // One substep per frame. Include a reversal so the previous frame's
    // angular velocity contributes. Compare against a fixed point in space.
    for (float angle : {0.4f, 0.15f, -0.3f})
    {
        const PxQuat rotation(angle, PxVec3(0, 0, 1));
        inertial.setRotation(rotation);
        carried.setRotation(rotation);
        world.step();
        const PxVec3 global = rotation.rotate(current(inertial, 1).getXYZ());
        near((global - probe).magnitude(), 0, 1e-3, "free particle moved in world space");
        near((current(carried, 1).getXYZ() - probe).magnitude(), 0, 1e-3, "carried particle moved in local space");
    }
}

TEST_CASE(CentrifugalInertiaActsOutwardForEitherTurnDirection)
{
    World world;
    Cloth& forward = freeProbes(world);
    Cloth& reverse = freeProbes(world);
    Cloth& slower = freeProbes(world);
    for (Cloth* cloth : {&forward, &reverse, &slower})
    {
        cloth->setAngularInertia(PxVec3(0));
        cloth->setCentrifugalInertia(PxVec3(1));
    }
    forward.setRotation(PxQuat(0.4f, PxVec3(0, 0, 1)));
    reverse.setRotation(PxQuat(-0.4f, PxVec3(0, 0, 1)));
    slower.setRotation(PxQuat(0.2f, PxVec3(0, 0, 1)));
    world.step();

    // Centrifugal acceleration points away from the axis and scales with
    // squared angular speed. All three rotations last one frame of equal duration.
    const float radialShift = current(forward, 1).x - probe.x;
    require(radialShift > 1e-3f, "missing outward centrifugal displacement");
    near(current(reverse, 1).x - probe.x, radialShift, 1e-4, "radial shift after opposite turn");
    near(current(slower, 1).x - probe.x, radialShift / 4, 1e-4, "radial shift at half speed");
    for (const Cloth* cloth : {&forward, &reverse, &slower})
    {
        near(current(*cloth, 1).y, probe.y, 1e-4, "tangential centrifugal displacement");
        near(current(*cloth, 1).z, probe.z, 1e-4, "centrifugal displacement along rotation axis");
        near(current(*cloth, 0).getXYZ().magnitude(), 0, 1e-5, "centrifugal motion at rotation center");
    }
}
