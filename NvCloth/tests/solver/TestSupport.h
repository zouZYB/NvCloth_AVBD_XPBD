#pragma once

#include <NvCloth/Cloth.h>
#include <NvCloth/Fabric.h>
#include <NvCloth/Factory.h>
#include <NvCloth/Solver.h>
#include <vector>

namespace nvtest
{
struct TestCase
{
    TestCase(const char* name, void (*run)());
    const char* name;
    void (*run)();
};

#define TEST_CASE(name) \
    static void name(); \
    static const nvtest::TestCase register_##name(#name, &name); \
    static void name()

void require(bool condition, const char* label);
void near(double observed, double expected, double absTolerance, const char* label);

struct FabricSpec
{
    std::vector<uint32_t> phaseIndices{0};
    std::vector<uint32_t> sets{1};
    std::vector<float> restvalues{1.0f};
    std::vector<uint32_t> indices{0, 1};
    std::vector<float> stiffnessValues;
    std::vector<uint32_t> anchors;
    std::vector<float> tetherLengths;
    std::vector<uint32_t> triangles;
};

class World
{
public:
    World();
    ~World();
    World(const World&) = delete;
    World& operator=(const World&) = delete;

    nv::cloth::Cloth& addCloth(const std::vector<physx::PxVec4>& particles,
                               const FabricSpec& spec = FabricSpec());
    nv::cloth::Cloth& adopt(nv::cloth::Cloth* cloth);
    void step(float dt = 1.0f / 60.0f);
    nv::cloth::Factory& factory;
    nv::cloth::Solver& solver;

private:
    std::vector<nv::cloth::Cloth*> cloths;
    unsigned frame = 0;
};

physx::PxVec4 current(const nv::cloth::Cloth& cloth, unsigned i);
physx::PxVec4 previous(const nv::cloth::Cloth& cloth, unsigned i);
}
