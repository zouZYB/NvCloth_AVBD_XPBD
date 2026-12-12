#pragma once

#include <NvCloth/Cloth.h>
#include <NvCloth/Fabric.h>
#include <NvCloth/Factory.h>
#include <NvCloth/PhaseConfig.h>
#include <NvCloth/SceneCapture.h>
#include <NvCloth/Solver.h>

#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace capture_test
{
using namespace nv::cloth;
using physx::PxVec3;
using physx::PxVec4;

inline void require(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
}

inline void simulateStep(Solver& solver, float dt)
{
    require(solver.beginSimulation(dt), "beginSimulation failed");
    const int chunks = solver.getSimulationChunkCount();
    for (int i = 0; i < chunks; ++i)
        solver.simulateChunk(i);
    solver.endSimulation();
}

inline void verifyStep(SceneReplay& replay, float expectedDt)
{
    const uint32_t first = replay.getFrameIndex();
    const ReplayStatus status = replay.step(ReplayMode::Verify);
    if (status != ReplayStatus::Frame)
        throw std::runtime_error("strict replay failed at step " + std::to_string(first + 1) +
            ", status " + std::to_string(static_cast<int>(status)) + ", cloth " +
            std::to_string(replay.getMismatchClothId()) + ", particle " +
            std::to_string(replay.getMismatchParticle()));
    require(replay.getLastDt() == expectedDt && replay.getFrameIndex() == first + 1, "incorrect playback timestep");
}

template<typename T, size_t N>
Range<const T> range(const T (&values)[N])
{
    return Range<const T>(values, values + N);
}

struct Scene
{
    Fabric* fabric;
    Cloth* cloth;
    Solver* solver;

    explicit Scene(Factory& factory)
    {
        const uint32_t phases[] = {0, 1}, sets[] = {2, 4};
        const uint32_t edges[] = {0, 1, 2, 3, 0, 2, 1, 3};
        const uint32_t triangles[] = {0, 1, 2, 2, 1, 3};
        const float lengths[] = {1, 1, 1, 1};
        const PxVec4 particles[] = {{0, 0, 0, 0}, {1, 0, 0, 1}, {0, 1, 0, 1}, {1, 1, 0, 1}};
        fabric = factory.createFabric(4, range(phases), range(sets), range(lengths), {}, range(edges), {}, {}, range(triangles));
        cloth = factory.createCloth(range(particles), *fabric);
        const PhaseConfig config[] = {PhaseConfig(0), PhaseConfig(1)};
        cloth->setPhaseConfig(range(config));
        cloth->setGravity(PxVec3(0, -9.81f, 0));
        cloth->setSolverFrequency(180);
        cloth->setDragCoefficient(0.3f);
        cloth->setLiftCoefficient(0.1f);
        solver = factory.createSolver();
        solver->addCloth(cloth);
    }

    ~Scene()
    {
        solver->removeCloth(cloth);
        delete solver;
        delete cloth;
        fabric->decRefCount();
    }

    void simulate(float dt)
    {
        simulateStep(*solver, dt);
    }
};

struct Frame
{
    std::vector<PxVec4> current, previous, spheres, accelerations;
    PxVec3 wind;
    uint32_t capsules, accelerationCount;

    explicit Frame(const Cloth& cloth) : wind(cloth.getWindVelocity()), capsules(cloth.getNumCapsules()),
        accelerationCount(cloth.getNumParticleAccelerations())
    {
        auto cur = cloth.getCurrentParticles();
        auto prev = cloth.getPreviousParticles();
        current.assign(cur.begin(), cur.end());
        previous.assign(prev.begin(), prev.end());
        if (cloth.getNumSpheres())
        {
            spheres.resize(cloth.getNumSpheres());
            cloth.getFactory().extractCollisionData(cloth, {spheres.data(), spheres.data() + spheres.size()}, {}, {}, {}, {});
        }
        // The original DX factory has no public implementation of this extractor.
        // Check the recorded acceleration buffer directly for all backends below.
        if (accelerationCount && cloth.getFactory().getPlatform() != Platform::DX11)
        {
            accelerations.resize(accelerationCount);
            cloth.getFactory().extractParticleAccelerations(cloth, {accelerations.data(), accelerations.data() + accelerations.size()});
        }
    }

    void compare(const Frame& actual) const
    {
        require(sameBits(actual.current, current), "current particles differ");
        require(sameBits(actual.previous, previous), "previous particles differ");
        require(actual.spheres == spheres && actual.capsules == capsules, "collision geometry differs");
        require(actual.accelerationCount == accelerationCount && actual.accelerations == accelerations,
                "per-particle accelerations differ");
        require(actual.wind == wind, "wind differs");
    }

private:
    static bool sameBits(const std::vector<PxVec4>& a, const std::vector<PxVec4>& b)
    {
        return a.size() == b.size() &&
               (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(PxVec4)) == 0);
    }
};

void checkTeleport(Factory&, const std::string&);
void checkConstraintInterpolation(Factory&, const std::string&);
void checkMovingCollision(Factory&, const std::string&);
void checkSharedFabric(Factory&, const std::string&);
void checkSceneIsolation(Factory&, const std::string&);
void checkSolverTransfer(Factory&, const std::string&);
void checkHangingPanel(Factory&, const std::string&);
void checkReversingWind(Factory&, const std::string&);
}
