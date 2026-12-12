#include "TestSupport.h"

using namespace nvtest;
using nv::cloth::Cloth;
using physx::PxVec3;
using physx::PxVec4;

TEST_CASE(FabricTriangleIndicesRoundTrip)
{
    World world;
    // A second fabric shares the GPU buffer at a nonzero offset. Exercise both
    // a partial final word (one triangle) and complete words (two triangles).
    const std::vector<PxVec4> vertices = {{0, 0, 0, 1}, {1, 0, 0, 1}, {0, 1, 0, 1}, {1, 1, 0, 1}};
    for (const auto& indices : {std::vector<uint32_t>{1, 3, 2}, std::vector<uint32_t>{0, 1, 2, 1, 3, 2}})
    {
        FabricSpec spec;
        spec.triangles = indices;
        auto& fabric = world.addCloth(vertices, spec).getFabric();
        require(fabric.getNumTriangles() == indices.size() / 3, "fabric triangle count");
        std::vector<uint32_t> result(indices.size(), ~0u);
        world.factory.extractFabricData(fabric, {}, {}, {}, {}, {}, {}, {}, {result.data(), result.data() + result.size()});
        require(result == indices, "triangle index extraction lost vertex order or the last index");
    }
}

TEST_CASE(SleepCounterAndWakeOnForceChange)
{
    World world;
    Cloth& cloth = world.addCloth({PxVec4(0, 0, 0, 1), PxVec4(1, 0, 0, 1)});
    cloth.setPhaseConfig({});
    cloth.setSleepThreshold(0.01f);
    cloth.setSleepTestInterval(16);
    cloth.setSleepAfterCount(2);
    world.step();
    require(!cloth.isAsleep(), "resting cloth slept before its second sample");
    world.step();
    require(cloth.isAsleep(), "resting cloth did not enter sleep");
    cloth.setGravity(PxVec3(0, -9, 0));
    require(!cloth.isAsleep(), "gravity change did not wake cloth");
    world.step();
    require(current(cloth, 0).y < -1e-4, "woken cloth did not respond to gravity");
}

TEST_CASE(SelfCollisionFiltersRestNeighbors)
{
    const std::vector<PxVec4> particles = {
        {0, 0, 0, 1}, {0.25f, 0, 0, 1}, {0, 3, 0, 1}, {0.25f, 3, 0, 1}
    };
    World world;
    Cloth& cloth = world.addCloth(particles);
    cloth.setPhaseConfig({});
    cloth.setSelfCollisionDistance(1);
    cloth.setSelfCollisionStiffness(1);
    // Both pairs currently overlap. Only the bottom pair was far apart at rest.
    auto rest = particles;
    rest[1].x = 2;
    cloth.setRestPositions({rest.data(), rest.data() + rest.size()});
    world.step();
    near(current(cloth, 1).x - current(cloth, 0).x, 1.0, 1.5e-3, "self collision separation");
    near(current(cloth, 1).x + current(cloth, 0).x, 0.25, 1e-5, "pair center drift");
    near(current(cloth, 2).x, 0, 1e-6, "filtered left rest neighbor");
    near(current(cloth, 3).x, 0.25, 1e-6, "filtered right rest neighbor");
}

TEST_CASE(HighMassRatioShortEdgeRemainsBounded)
{
    FabricSpec spec;
    spec.restvalues = {1.0f / 64};
    World world;
    Cloth& cloth = world.addCloth({PxVec4(0, 0, 0, 1.0f / 4096), PxVec4(0.125f, 0, 0, 1)}, spec);
    cloth.setDamping(PxVec3(1));
    // Total mass and the 7/64 stretch determine each displacement.
    world.step();
    const double shift = (7.0 / 64) / 4097;
    near(current(cloth, 0).x, shift, 4e-8, "heavy endpoint correction");
    near(current(cloth, 1).x, shift + 1.0 / 64, 1.5e-4, "light endpoint correction");
    for (int i = 0; i < 1024; ++i)
        world.step();
    near(current(cloth, 1).x - current(cloth, 0).x, 1.0 / 64, 3e-5, "long-run rest length");
    near(current(cloth, 0).x, shift, 1e-7, "long-run heavy endpoint drift");
}
