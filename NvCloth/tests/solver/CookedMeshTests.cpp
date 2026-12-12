#include "TestSupport.h"
#include <NvClothExt/ClothFabricCooker.h>

using namespace nvtest;
using namespace nv::cloth;
using physx::PxVec3;
using physx::PxVec4;

TEST_CASE(CookedPatchRelaxesToInputMeshLengths)
{
    // Both meshes describe the same square in metres. Start 25% stretched in
    // both axes. Recovering its original shape activates every edge direction.
    for (uint32_t width : {3u, 5u})
    {
        std::vector<PxVec3> rest;
        std::vector<PxVec4> particles;
        std::vector<uint32_t> triangles;
        for (uint32_t y = 0; y < width; ++y)
        {
            for (uint32_t x = 0; x < width; ++x)
            {
                const float side = static_cast<float>(width - 1);
                const PxVec3 p(x / side - 0.5f, y / side - 0.5f, 0.0f);
                rest.push_back(p);
                particles.emplace_back(p * 1.25f, 1.0f);
                if (x + 1 < width && y + 1 < width)
                {
                    uint32_t a = y * width + x;
                    triangles.insert(triangles.end(), {a, a + 1, a + width, a + 1, a + width + 1, a + width});
                }
            }
        }
        ClothMeshDesc mesh;
        mesh.points.count = static_cast<uint32_t>(rest.size());
        mesh.points.data = rest.data();
        mesh.points.stride = sizeof(PxVec3);
        mesh.triangles.count = static_cast<uint32_t>(triangles.size() / 3);
        mesh.triangles.data = triangles.data();
        mesh.triangles.stride = 3 * sizeof(uint32_t);

        World world;
        Fabric* fabric = NvClothCookFabricFromMesh(&world.factory, mesh, PxVec3(0, -1, 0), nullptr, false);
        require(fabric != nullptr, "cooking the planar patch failed");
        Cloth* instance = world.factory.createCloth({particles.data(), particles.data() + particles.size()}, *fabric);
        fabric->decRefCount();
        Cloth& cloth = world.adopt(instance);
        Fabric& cooked = cloth.getFabric();
        std::vector<PhaseConfig> phases;
        for (uint32_t i = 0; i < cooked.getNumPhases(); ++i)
            phases.emplace_back(static_cast<uint16_t>(i));
        require(!phases.empty(), "cooker produced no active phases");
        cloth.setPhaseConfig({phases.data(), phases.data() + phases.size()});
        cloth.setDamping(PxVec3(1));
        cloth.setSolverFrequency(60);
        cloth.setStiffnessFrequency(60);

        std::vector<uint32_t> edges(cooked.getNumIndices());
        std::vector<float> lengths(cooked.getNumRestvalues());
        require(!lengths.empty() && edges.size() == 2 * lengths.size(), "cooked constraint topology");
        world.factory.extractFabricData(cooked, {}, {}, {lengths.data(), lengths.data() + lengths.size()},
            {}, {edges.data(), edges.data() + edges.size()}, {}, {}, {});
        for (int i = 0; i < 120; ++i)
            world.step();

        for (size_t e = 0; e < lengths.size(); ++e)
        {
            const uint32_t a = edges[2 * e], b = edges[2 * e + 1];
            require(a < rest.size() && b < rest.size() && a != b, "cooked edge index out of range");
            const double reference = (rest[a] - rest[b]).magnitude();
            near(lengths[e], reference, 1e-6, "cooked rest length vs source geometry");
            const double measured = (current(cloth, a).getXYZ() - current(cloth, b).getXYZ()).magnitude();
            near(measured / reference, 1.0, 5e-3, "settled relative edge length");
        }
        // The square has two material axes even if a cooker omits an entire
        // family of constraints. Probe both independently of its edge list.
        auto widthOf = [&](unsigned a, unsigned b) {
            return (current(cloth, a).getXYZ() - current(cloth, b).getXYZ()).magnitude();
        };
        near(widthOf(0, width - 1), 1.0, 5e-3, "settled patch width");
        near(widthOf(0, width * (width - 1)), 1.0, 5e-3, "settled patch height");
    }
}
