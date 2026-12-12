#include "SceneCaptureTestSupport.h"
#include <NvClothExt/ClothFabricCooker.h>
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace capture_test
{
namespace
{
const uint32_t width = 17, height = 13;

std::unique_ptr<Cloth> makePanel(Factory& factory, const PxVec3& rowDirection)
{
    std::vector<PxVec4> points;
    std::vector<uint32_t> triangles;
    for (uint32_t row = 0; row < height; ++row)
        for (uint32_t col = 0; col < width; ++col)
        {
            const PxVec3 position = PxVec3(col * 0.06f, 0, 0) + rowDirection * (row * 0.06f);
            points.emplace_back(position, row ? 1.0f : 0.0f);
            if (row + 1 < height && col + 1 < width)
            {
                const uint32_t a = row * width + col;
                triangles.insert(triangles.end(), {a, a + width, a + 1, a + 1, a + width, a + width + 1});
            }
        }
    ClothMeshDesc mesh;
    mesh.points.data = points.data();
    mesh.points.count = width * height;
    mesh.points.stride = sizeof(PxVec4);
    mesh.invMasses.data = &points.front().w;
    mesh.invMasses.count = mesh.points.count;
    mesh.invMasses.stride = sizeof(PxVec4);
    mesh.triangles.data = triangles.data();
    mesh.triangles.count = static_cast<uint32_t>(triangles.size() / 3);
    mesh.triangles.stride = 3 * sizeof(uint32_t);

    Fabric* fabric = NvClothCookFabricFromMesh(&factory, mesh, PxVec3(0, -1, 0), nullptr, false);
    require(fabric != nullptr, "panel cooking failed");
    std::unique_ptr<Cloth> cloth(factory.createCloth({points.data(), points.data() + points.size()}, *fabric));
    fabric->decRefCount();
    require(cloth && cloth->getFabric().getNumTethers() > 0, "panel has no cooked tethers");
    std::vector<PhaseConfig> phases;
    for (uint32_t i = 0; i < cloth->getFabric().getNumPhases(); ++i)
        phases.emplace_back(static_cast<uint16_t>(i));
    cloth->setPhaseConfig({phases.data(), phases.data() + phases.size()});
    cloth->setGravity(PxVec3(0, -9.81f, 0));
    cloth->setSolverFrequency(180);
    cloth->setDamping(PxVec3(0.1f));
    return cloth;
}

struct PanelSolver
{
    std::unique_ptr<Solver> solver;
    Cloth& cloth;

    PanelSolver(Factory& factory, Cloth& c) : solver(factory.createSolver()), cloth(c)
    {
        require(solver != nullptr, "could not create panel solver");
        solver->addCloth(&cloth);
    }
    ~PanelSolver() { solver->removeCloth(&cloth); }
};

float maxPositionError(const std::vector<PxVec4>& expected, const std::vector<PxVec4>& actual)
{
    require(expected.size() == actual.size(), "wind replay particle count differs");
    float error = 0;
    for (size_t i = 0; i < expected.size(); ++i)
    {
        require(actual[i].isFinite() && actual[i].w == expected[i].w, "invalid wind replay particle");
        error = std::max(error, (actual[i].getXYZ() - expected[i].getXYZ()).magnitude());
    }
    return error;
}
}

void checkHangingPanel(Factory& factory, const std::string& path)
{
    std::unique_ptr<Cloth> cloth = makePanel(factory, PxVec3(0, 0, 1));
    PanelSolver scene(factory, *cloth);
    Solver& solver = *scene.solver;
    const float dt[] = {1.0f/30, 1.0f/120, 1.0f/60, 1.0f/75, 1.0f/50};
    for (uint32_t i = 0; i < 35; ++i) simulateStep(solver, dt[i % 5]);
    const Frame initial(*cloth);
    require(initial.current.back().y < -0.1f, "gravity did not deflect the free edge");

    std::unique_ptr<SceneCapture> capture(startSceneCapture(solver, path.c_str()));
    require(capture.get() != nullptr, "could not start panel capture");
    std::vector<Frame> expected;
    const uint32_t frames = 120;
    for (uint32_t i = 0; i < frames; ++i)
    {
        const float anchorY = 0.08f * std::sin(float(i) * 0.09f);
        {
            auto current = cloth->getCurrentParticles();
            auto previous = cloth->getPreviousParticles();
            for (uint32_t col = 0; col < width; ++col)
                current[col].y = previous[col].y = anchorY;
        }
        simulateStep(solver, dt[i % 5]);
        expected.emplace_back(*cloth);
        const auto& result = expected.back().current;
        for (uint32_t col = 0; col < width; ++col)
            require(result[col].w == 0 && result[col].y == anchorY, "panel anchor drifted");
        for (const PxVec4& p : result) require(p.isFinite(), "non-finite panel particle");
    }
    require(capture->stop(), "could not finish panel capture");

    std::unique_ptr<SceneReplay> replay(openSceneReplay(factory, path.c_str()));
    require(replay && replay->getSolver().getNumCloths() == 1, "could not open panel recording");
    const Cloth& played = *replay->getSolver().getClothList()[0];
    initial.compare(Frame(played));
    for (uint32_t i = 0; i < frames; ++i)
    {
        verifyStep(*replay, dt[i % 5]);
        expected[i].compare(Frame(played));
    }
    require(replay->step() == ReplayStatus::End, "unexpected extra panel step");
    require(replay->getStats().particleSteps == frames * width * height, "wrong panel particle-step count");
}

void checkReversingWind(Factory& factory, const std::string& path)
{
    {
        // Both triangles have zero area. Wind should impart no impulse to the free particles.
        Scene strip(factory);
        Cloth& c = *strip.cloth;
        c.setGravity(PxVec3(0));
        c.setPhaseConfig({});
        c.setWindVelocity(PxVec3(0, 0, 5));
        {
            auto current = c.getCurrentParticles();
            auto previous = c.getPreviousParticles();
            for (uint32_t i = 0; i < c.getNumParticles(); ++i)
                current[i] = previous[i] = PxVec4(float(i), 0, 0, 1);
        }
        strip.simulate(1.0f / 60);
        const Frame frame(c);
        for (uint32_t i = 0; i < c.getNumParticles(); ++i)
            require(frame.current[i] == PxVec4(float(i), 0, 0, 1) && frame.previous[i] == frame.current[i],
                    "wind displaced a stationary particle of a zero-area triangle");
    }
    // In still air, gravity and all constraints act in the XY plane.
    auto cloth = makePanel(factory, PxVec3(0, -1, 0));
    PanelSolver scene(factory, *cloth);
    cloth->setDragCoefficient(0.3f);
    cloth->setLiftCoefficient(0.15f);
    const float dt[] = {1.0f/60, 1.0f/72, 1.0f/45};
    simulateStep(*scene.solver, dt[0]);
    std::unique_ptr<SceneCapture> capture(startSceneCapture(*scene.solver, path.c_str()));
    require(capture != nullptr, "could not start wind capture");
    std::vector<Frame> expected;
    const uint32_t frames = 48, gustStart = 4;
    for (uint32_t i = 0; i < frames; ++i)
    {
        if (i == gustStart) cloth->setWindVelocity(PxVec3(0.5f, 0, 6));
        if (i == 24) cloth->setWindVelocity(PxVec3(-0.5f, 0, -6));
        if (i == 40) cloth->setWindVelocity(PxVec3(0));
        simulateStep(*scene.solver, dt[i % 3]);
        expected.emplace_back(*cloth);
        for (const PxVec4& p : expected.back().current) require(p.isFinite(), "non-finite wind response");
    }
    require(capture->stop(), "could not finish wind capture");
    require(std::fabs(expected[gustStart-1].current.back().z) < 1e-6f &&
            std::fabs(expected[23].current.back().z) > 1e-3f, "wind did not displace the panel");

    // GPU wind accumulates floating-point impulses from adjacent triangles with atomics.
    // Measure uncompensated drift separately, then verify exact recorded-result playback.
    std::unique_ptr<SceneReplay> replay(openSceneReplay(factory, path.c_str()));
    require(replay != nullptr, "could not open wind recording");
    uint32_t strictFrames = 0;
    float firstError = 0;
    for (; strictFrames < frames; ++strictFrames)
    {
        const ReplayStatus status = replay->step(ReplayMode::Verify);
        if (status == ReplayStatus::Mismatch)
        {
            const Cloth& played = *replay->getSolver().getClothList()[0];
            require(factory.getPlatform() != Platform::CPU && strictFrames >= gustStart &&
                    replay->getLastDt() == dt[strictFrames % 3] && replay->getMismatchClothId() == replay->getClothId(played) &&
                    replay->getMismatchParticle() < width * height, "unexpected strict wind divergence");
            const Frame actual(played);
            const Frame& recorded = expected[strictFrames];
            firstError = std::max(maxPositionError(recorded.current, actual.current),
                                  maxPositionError(recorded.previous, actual.previous));
            // Grid spacing is 0.06. An appreciable change in the shape on the first different step is a failure.
            require(firstError < 0.0001f, "wind replay diverged beyond floating-point drift");
            break;
        }
        require(status == ReplayStatus::Frame && replay->getLastDt() == dt[strictFrames % 3],
                "wind strict replay failed");
        expected[strictFrames].compare(Frame(*replay->getSolver().getClothList()[0]));
    }
    if (strictFrames == frames) require(replay->step() == ReplayStatus::End, "unexpected extra wind step");

    replay.reset(openSceneReplay(factory, path.c_str()));
    require(replay != nullptr, "could not reopen wind recording");
    uint32_t corrected = 0;
    for (uint32_t i = 0; i < frames; ++i)
    {
        const ReplayStatus status = replay->step(ReplayMode::RecordedResults);
        require(status == ReplayStatus::Frame || status == ReplayStatus::Corrected, "wind playback stopped early");
        if (status == ReplayStatus::Corrected)
        {
            require(factory.getPlatform() != Platform::CPU && i >= gustStart &&
                    replay->getMismatchParticle() < width * height, "unexpected wind correction");
            ++corrected;
        }
        require(replay->getLastDt() == dt[i % 3], "wind playback used a different dt");
        expected[i].compare(Frame(*replay->getSolver().getClothList()[0]));
    }
    require(replay->step() == ReplayStatus::End && replay->getStats().frameCount == frames,
            "wind playback length differs");
    std::printf("Wind replay: %u/%u consecutive strict steps, first max position error %.8g, "
                "%u/%u corrected on independent playback\n", strictFrames, frames, firstError, corrected, frames);
}
}
