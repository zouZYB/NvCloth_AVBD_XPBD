#include "TestSupport.h"
#include "Backend.h"
#include <foundation/PxErrorCallback.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#ifdef _MSC_VER
#include <malloc.h>
#endif

using namespace nv::cloth;
using namespace nvtest;
using physx::PxVec3;
using physx::PxVec4;

namespace
{
std::vector<const TestCase*>& cases()
{
    static std::vector<const TestCase*> registered;
    return registered;
}

struct Allocator : physx::PxAllocatorCallback
{
    void* allocate(size_t bytes, const char*, const char*, int) override
    {
#ifdef _MSC_VER
        return _aligned_malloc(bytes, 16);
#else
        void* ptr = nullptr;
        return posix_memalign(&ptr, 16, bytes) == 0 ? ptr : nullptr;
#endif
    }
    void deallocate(void* ptr) override
    {
#ifdef _MSC_VER
        _aligned_free(ptr);
#else
        std::free(ptr);
#endif
    }
};

struct Diagnostics : nv::cloth::PxAssertHandler, physx::PxErrorCallback
{
    void operator()(const char* expression, const char* file, int line, bool&) override
    {
        std::fprintf(stderr, "%s:%d: SDK assertion: %s\n", file, line, expression);
        std::abort();
    }
    void reportError(physx::PxErrorCode::Enum code, const char* message, const char* file, int line) override
    {
        std::fprintf(stderr, "%s:%d: %s\n", file, line, message);
        if (code != physx::PxErrorCode::eDEBUG_INFO && code != physx::PxErrorCode::eDEBUG_WARNING)
            std::abort();
    }
};

template<class T>
Range<const T> rangeOf(const std::vector<T>& items)
{
    return items.empty() ? Range<const T>() : Range<const T>(items.data(), items.data() + items.size());
}
}

TestCase::TestCase(const char* testName, void (*test)()) : name(testName), run(test)
{
    cases().push_back(this);
}

void nvtest::require(bool condition, const char* label)
{
    if (!condition)
        throw std::runtime_error(label);
}

void nvtest::near(double observed, double expected, double absTolerance, const char* label)
{
    if (std::isfinite(observed) && std::abs(observed - expected) <= absTolerance)
        return;
    std::ostringstream out;
    out << std::setprecision(12) << label << ": observed " << observed << ", expected "
        << expected << ", tolerance " << absTolerance;
    throw std::runtime_error(out.str());
}

World::World() : factory(*createTestFactory()), solver(*factory.createSolver())
{
}

World::~World()
{
    for (Cloth* cloth : cloths)
    {
        solver.removeCloth(cloth);
        delete cloth;
    }
    delete &solver;
    NvClothDestroyFactory(&factory);
}

Cloth& World::adopt(Cloth* cloth)
{
    require(cloth != nullptr, "creating cloth failed");
    cloths.push_back(cloth);
    solver.addCloth(cloth);
    return *cloth;
}

Cloth& World::addCloth(const std::vector<PxVec4>& particles, const FabricSpec& spec)
{
    Fabric* fabric = factory.createFabric(static_cast<uint32_t>(particles.size()), rangeOf(spec.phaseIndices),
        rangeOf(spec.sets), rangeOf(spec.restvalues), rangeOf(spec.stiffnessValues), rangeOf(spec.indices),
        rangeOf(spec.anchors), rangeOf(spec.tetherLengths), rangeOf(spec.triangles));
    require(fabric != nullptr, "creating fabric failed");
    Cloth* created = factory.createCloth(rangeOf(particles), *fabric);
    fabric->decRefCount(); // The cloth retains its own reference.
    Cloth& cloth = adopt(created);
    cloth.setGravity(PxVec3(0.0f));
    cloth.setDamping(PxVec3(0.0f));
    cloth.setSleepAfterCount(std::numeric_limits<uint32_t>::max());
    cloth.setSolverFrequency(60.0f);
    cloth.setStiffnessFrequency(60.0f);
    std::vector<PhaseConfig> phases;
    for (uint32_t i = 0; i < cloth.getFabric().getNumPhases(); ++i)
        phases.emplace_back(static_cast<uint16_t>(i));
    cloth.setPhaseConfig(rangeOf(phases));
    return cloth;
}

void World::step(float dt)
{
    require(solver.beginSimulation(dt), "beginSimulation failed");
    const int chunks = solver.getSimulationChunkCount();
    for (int i = 0; i < chunks; ++i)
        solver.simulateChunk(i);
    solver.endSimulation();
    require(!solver.hasError(), "solver reported an error");
    ++frame;
    for (size_t i = 0; i < cloths.size(); ++i)
    {
        const Cloth& cloth = *cloths[i];
        auto cur = cloth.getCurrentParticles();
        auto prev = cloth.getPreviousParticles();
        require(cur.size() == cloth.getNumParticles() && prev.size() == cur.size(),
                "mapped particle count differs from cloth");
        for (uint32_t p = 0; p < cur.size(); ++p)
        {
            if (cur[p].isFinite() && prev[p].isFinite())
                continue;
            std::ostringstream out;
            out << "non-finite particle state at frame " << frame << ", cloth " << i << ", particle " << p;
            throw std::runtime_error(out.str());
        }
    }
}

PxVec4 nvtest::current(const Cloth& cloth, unsigned i) { return cloth.getCurrentParticles()[i]; }
PxVec4 nvtest::previous(const Cloth& cloth, unsigned i) { return cloth.getPreviousParticles()[i]; }

int main(int argc, char** argv)
{
    if (argc != 2 && argc != 3)
    {
        std::fprintf(stderr, "Usage: nvcloth_solver_tests <case name> [cpu|dx11]\n");
        return 2;
    }
    Allocator allocator;
    Diagnostics diagnostics;
    InitializeNvCloth(&allocator, &diagnostics, &diagnostics, nullptr);
    for (const TestCase* test : cases())
    {
        if (std::strcmp(argv[1], test->name) != 0)
            continue;
        try
        {
            selectBackend(argc == 3 ? argv[2] : "cpu");
            test->run();
            return 0;
        }
        catch (const std::exception& error)
        {
            std::fprintf(stderr, "%s: %s\n", test->name, error.what());
            return 1;
        }
    }
    std::fprintf(stderr, "Unknown test: %s\n", argv[1]);
    return 2;
}
